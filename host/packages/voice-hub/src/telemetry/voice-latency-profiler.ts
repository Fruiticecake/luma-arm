import { EventEmitter } from 'node:events';
import type {
  VoiceLatencyMetricKind,
  VoiceLatencyMetricsSnapshot,
  VoiceLatencyPercentileSummary,
  VoiceLatencySlowAlert,
} from '@luma/contracts';

export interface VoiceLatencyProfilerOptions {
  /** Sliding window sample capacity per metric (default: `50`). */
  windowSize?: number;
  /** Slow-turn warning threshold for turn TTFB in milliseconds (default: `1200`). */
  ttfbWarnMs?: number;
  /** Slow-turn warning threshold for tool execution RTT in milliseconds (default: `1500`). */
  toolRttWarnMs?: number;
  /** Warning threshold for barge-in playback queue flush in milliseconds (default: `20`). */
  bargeInClearWarnMs?: number;
  /** Injectable monotonic clock in milliseconds (defaults to `() => performance.now()`). */
  nowFn?: () => number;
  /** Injectable wall-clock timestamp in milliseconds (defaults to `() => Date.now()`). */
  wallClockFn?: () => number;
}

export interface VoiceLatencyMetricUpdate {
  metricUpdated: VoiceLatencyMetricKind;
  sampleMs: number;
  label?: string;
  slowTurn: boolean;
  snapshot: VoiceLatencyMetricsSnapshot;
}

interface InFlightToolEntry {
  toolName: string;
  startMonoMs: number;
}

function roundMs(val: number): number {
  return Math.round(Math.max(0, val) * 100) / 100;
}

function nearestRankPercentile(sortedAsc: readonly number[], p: number): number {
  if (sortedAsc.length === 0) return 0;
  const idx = Math.min(
    sortedAsc.length - 1,
    Math.max(0, Math.ceil((p / 100) * sortedAsc.length) - 1),
  );
  return sortedAsc[idx]!;
}

/**
 * End-to-end monotonic voice turn latency profiler (`F24`).
 *
 * Tracks bounded sliding windows and computes real-time `P50` / `P95` statistics for:
 *  - `ttfb_ms`: speech end / user turn submission -> first assistant response packet
 *  - `tool_rtt_ms`: embodied / ORCH tool call dispatch -> tool handler completion
 *  - `barge_in_clear_ms`: double-talk barge-in / override trigger -> downlink queue flushed
 */
export class VoiceLatencyProfiler extends EventEmitter {
  public readonly windowSize: number;
  public readonly ttfbWarnMs: number;
  public readonly toolRttWarnMs: number;
  public readonly bargeInClearWarnMs: number;

  private readonly nowFn: () => number;
  private readonly wallClockFn: () => number;

  private readonly ttfbSamples: number[] = [];
  private readonly toolRttSamples: number[] = [];
  private readonly bargeInClearSamples: number[] = [];

  private pendingTurnSubmittedMonoMs: number | null = null;
  private pendingTurnSource = 'voice';
  private awaitingFirstResponse = false;

  private pendingBargeInStartMonoMs: number | null = null;
  private readonly inFlightTools = new Map<string, InFlightToolEntry>();
  private lastSlowAlert: VoiceLatencySlowAlert | null = null;

  constructor(opts: VoiceLatencyProfilerOptions = {}) {
    super();
    this.windowSize = Math.max(2, Math.floor(opts.windowSize ?? 50));
    this.ttfbWarnMs = Math.max(1, opts.ttfbWarnMs ?? 1200);
    this.toolRttWarnMs = Math.max(1, opts.toolRttWarnMs ?? 1500);
    this.bargeInClearWarnMs = Math.max(0.5, opts.bargeInClearWarnMs ?? 20);
    this.nowFn = opts.nowFn ?? (() => performance.now());
    this.wallClockFn = opts.wallClockFn ?? (() => Date.now());
  }

  /**
   * Marks user speech-end / turn submission (`t0` for TTFB).
   */
  public markTurnSubmitted(source = 'voice'): void {
    this.pendingTurnSubmittedMonoMs = this.nowFn();
    this.pendingTurnSource = source;
    this.awaitingFirstResponse = true;
  }

  /**
   * Marks arrival of the first response packet (audio chunk, assistant transcript, or tool call)
   * for the currently awaiting user turn (`t1` for TTFB). Subsequent packets in the same turn are ignored.
   */
  public markFirstResponsePacket(
    packetKind: 'audio_chunk' | 'assistant_transcript' | 'tool_call' = 'audio_chunk',
  ): number | null {
    if (!this.awaitingFirstResponse || this.pendingTurnSubmittedMonoMs === null) {
      return null;
    }
    const elapsedMs = roundMs(this.nowFn() - this.pendingTurnSubmittedMonoMs);
    this.awaitingFirstResponse = false;
    this.pendingTurnSubmittedMonoMs = null;
    this.recordSample('ttfb_ms', elapsedMs, `${this.pendingTurnSource}->${packetKind}`);
    return elapsedMs;
  }

  /**
   * Marks the start of an embodied or ORCH tool invocation (`t0` for `tool_rtt_ms`).
   */
  public markToolStart(callId: string, toolName: string): void {
    if (!callId) return;
    this.inFlightTools.set(callId, {
      toolName,
      startMonoMs: this.nowFn(),
    });
  }

  /**
   * Marks completion of a previously started tool invocation (`t1` for `tool_rtt_ms`).
   */
  public markToolEnd(
    callId: string,
    outcome: 'ok' | 'blocked' | 'error' = 'ok',
  ): number | null {
    const entry = this.inFlightTools.get(callId);
    if (!entry) return null;
    this.inFlightTools.delete(callId);
    const rttMs = roundMs(this.nowFn() - entry.startMonoMs);
    this.recordSample('tool_rtt_ms', rttMs, `${entry.toolName}:${outcome}`);
    return rttMs;
  }

  /**
   * Marks start of a barge-in / playback flush sequence.
   */
  public markBargeInStart(): void {
    this.pendingBargeInStartMonoMs = this.nowFn();
  }

  /**
   * Completes a previously marked barge-in flush sequence and records `barge_in_clear_ms`.
   */
  public markBargeInFlushed(reason = 'barge_in'): number | null {
    if (this.pendingBargeInStartMonoMs === null) {
      return null;
    }
    const clearMs = roundMs(this.nowFn() - this.pendingBargeInStartMonoMs);
    this.pendingBargeInStartMonoMs = null;
    this.recordSample('barge_in_clear_ms', clearMs, reason);
    return clearMs;
  }

  /**
   * Measures a synchronous playback flush action using the monotonic clock and records `barge_in_clear_ms`.
   */
  public measureFlush<T>(fn: () => T, reason = 'barge_in'): { result: T; clearMs: number } {
    const t0 = this.nowFn();
    const result = fn();
    const clearMs = roundMs(this.nowFn() - t0);
    this.pendingBargeInStartMonoMs = null;
    this.recordSample('barge_in_clear_ms', clearMs, reason);
    return { result, clearMs };
  }

  /**
   * Directly records a latency sample into the specified metric's bounded sliding window.
   */
  public recordSample(
    metric: VoiceLatencyMetricKind,
    rawSampleMs: number,
    label?: string,
  ): VoiceLatencyMetricUpdate {
    const sampleMs = roundMs(rawSampleMs);
    const bucket = this.getBucket(metric);
    bucket.push(sampleMs);
    while (bucket.length > this.windowSize) {
      bucket.shift();
    }

    const thresholdMs = this.getThreshold(metric);
    const slowTurn = sampleMs > thresholdMs;
    if (slowTurn) {
      this.lastSlowAlert = {
        metric,
        valueMs: sampleMs,
        thresholdMs,
        label,
        timestampMs: this.wallClockFn(),
      };
    }

    const snapshot = this.snapshot();
    const update: VoiceLatencyMetricUpdate = {
      metricUpdated: metric,
      sampleMs,
      label,
      slowTurn,
      snapshot,
    };
    this.emit('metrics', update);
    return update;
  }

  public snapshot(): VoiceLatencyMetricsSnapshot {
    const ttfb = this.summarizeBucket(this.ttfbSamples, this.ttfbWarnMs);
    const toolRtt = this.summarizeBucket(this.toolRttSamples, this.toolRttWarnMs);
    const bargeInClear = this.summarizeBucket(
      this.bargeInClearSamples,
      this.bargeInClearWarnMs,
    );

    let health: 'ok' | 'warn' | 'danger' = 'ok';
    const summaries = [ttfb, toolRtt, bargeInClear];
    if (
      summaries.some(
        (s) =>
          (s.lastMs !== null && s.lastMs > s.warnThresholdMs * 2) ||
          (s.p95Ms !== null && s.p95Ms > s.warnThresholdMs * 2),
      )
    ) {
      health = 'danger';
    } else if (summaries.some((s) => s.exceededWarn)) {
      health = 'warn';
    }

    return {
      windowSize: this.windowSize,
      ttfb,
      toolRtt,
      bargeInClear,
      lastSlowAlert: this.lastSlowAlert ? { ...this.lastSlowAlert } : null,
      health,
      timestampMs: this.wallClockFn(),
    };
  }

  public reset(): void {
    this.ttfbSamples.length = 0;
    this.toolRttSamples.length = 0;
    this.bargeInClearSamples.length = 0;
    this.pendingTurnSubmittedMonoMs = null;
    this.awaitingFirstResponse = false;
    this.pendingBargeInStartMonoMs = null;
    this.inFlightTools.clear();
    this.lastSlowAlert = null;
  }

  private getBucket(metric: VoiceLatencyMetricKind): number[] {
    switch (metric) {
      case 'ttfb_ms':
        return this.ttfbSamples;
      case 'tool_rtt_ms':
        return this.toolRttSamples;
      case 'barge_in_clear_ms':
        return this.bargeInClearSamples;
    }
  }

  private getThreshold(metric: VoiceLatencyMetricKind): number {
    switch (metric) {
      case 'ttfb_ms':
        return this.ttfbWarnMs;
      case 'tool_rtt_ms':
        return this.toolRttWarnMs;
      case 'barge_in_clear_ms':
        return this.bargeInClearWarnMs;
    }
  }

  private summarizeBucket(
    samples: readonly number[],
    warnThresholdMs: number,
  ): VoiceLatencyPercentileSummary {
    if (samples.length === 0) {
      return {
        count: 0,
        lastMs: null,
        p50Ms: null,
        p95Ms: null,
        minMs: null,
        maxMs: null,
        warnThresholdMs,
        exceededWarn: false,
      };
    }

    const sorted = [...samples].sort((a, b) => a - b);
    const lastMs = samples[samples.length - 1]!;
    const p50Ms = nearestRankPercentile(sorted, 50);
    const p95Ms = nearestRankPercentile(sorted, 95);
    const minMs = sorted[0]!;
    const maxMs = sorted[sorted.length - 1]!;

    return {
      count: samples.length,
      lastMs,
      p50Ms,
      p95Ms,
      minMs,
      maxMs,
      warnThresholdMs,
      exceededWarn: lastMs > warnThresholdMs || p95Ms > warnThresholdMs,
    };
  }
}
