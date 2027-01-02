import { EventEmitter } from 'node:events';
import { describe, expect, it } from 'vitest';
import { LUMA_MOSS_TOOLS } from '@luma/contracts';
import {
  AudioRouter,
  VoiceHubController,
  VoiceLatencyProfiler,
  type IVoiceSessionProvider,
  type VoiceLatencyMetricUpdate,
  type VoiceSessionConfig,
  type VoiceSessionEvents,
  type VoiceSessionInfo,
} from '../index.js';

class MockRealtimeProvider extends EventEmitter implements IVoiceSessionProvider {
  public readonly kind = 'moss-live' as const;
  public isConnected = false;
  public sessionInfo: VoiceSessionInfo | null = null;
  public readonly toolResults: Array<{ callId: string; output: unknown }> = [];
  private readonly router: AudioRouter;

  constructor(router: AudioRouter) {
    super();
    this.router = router;
  }

  public override on<K extends keyof VoiceSessionEvents>(
    event: K,
    listener: VoiceSessionEvents[K],
  ): this {
    return super.on(event, listener);
  }

  public override off<K extends keyof VoiceSessionEvents>(
    event: K,
    listener: VoiceSessionEvents[K],
  ): this {
    return super.off(event, listener);
  }

  public async connect(_config: VoiceSessionConfig): Promise<VoiceSessionInfo> {
    this.isConnected = true;
    this.sessionInfo = {
      provider: 'moss-live',
      sessionId: 'sess_f24',
      modelId: 'moss-mock',
      handshakeMs: 12,
    };
    this.emit('ready', this.sessionInfo);
    return this.sessionInfo;
  }

  public async disconnect(): Promise<void> {
    this.isConnected = false;
  }

  public sendUplinkPcm20ms(_frame640: Uint8Array): void {}

  public submitToolResult(callId: string, output: unknown): void {
    this.toolResults.push({ callId, output });
  }

  public injectSystemNotification(_text: string): void {}

  public injectImageJpeg(_base64Jpeg: string, _caption?: string): void {}

  public sendUserText(_text: string): void {}

  public flushPlayback(reason = 'barge_in') {
    const flushed = this.router.flushPlayback();
    const evt = {
      runId: flushed.runId || 'run_1',
      turnId: flushed.turnId || 'turn_1',
      playedAudioMs: flushed.playedAudioMs,
      reason,
    };
    this.emit('barge_in', evt);
    return evt;
  }
}

describe('F24 VoiceLatencyProfiler (per-turn TTFB, tool RTT, barge-in clear & sliding window P50/P95)', () => {
  it('measures monotonic ttfb_ms, tool_rtt_ms, and barge_in_clear_ms accurately and computes exact P50/P95', () => {
    let monoNow = 1000;
    let wallNow = 1_700_000_000_000;
    const profiler = new VoiceLatencyProfiler({
      windowSize: 20,
      ttfbWarnMs: 800,
      toolRttWarnMs: 1000,
      bargeInClearWarnMs: 20,
      nowFn: () => monoNow,
      wallClockFn: () => wallNow,
    });

    // Feed 20 turns with TTFB = 100, 200, ..., 2000 ms
    for (let i = 1; i <= 20; i += 1) {
      profiler.markTurnSubmitted('voice');
      monoNow += i * 100;
      wallNow += 1000;
      const ttfb = profiler.markFirstResponsePacket('audio_chunk');
      expect(ttfb).toBe(i * 100);
      // Subsequent packets within the same response turn must not re-record TTFB
      monoNow += 25;
      expect(profiler.markFirstResponsePacket('audio_chunk')).toBeNull();
    }

    // Tool call RTT instrumentation
    profiler.markToolStart('call_1', 'query_desk_memory');
    monoNow += 38;
    expect(profiler.markToolEnd('call_1', 'ok')).toBe(38);

    profiler.markToolStart('call_2', 'orch_dispatch');
    monoNow += 145;
    expect(profiler.markToolEnd('call_2', 'ok')).toBe(145);

    // Barge-in clear instrumentation
    const { clearMs } = profiler.measureFlush(() => {
      monoNow += 4.5;
      return 'flushed';
    }, 'double_talk');
    expect(clearMs).toBe(4.5);

    const snap = profiler.snapshot();
    // Sorted [100..2000], N=20 -> P50 = index 9 = 1000ms, P95 = index 18 = 1900ms
    expect(snap.ttfb.count).toBe(20);
    expect(snap.ttfb.p50Ms).toBe(1000);
    expect(snap.ttfb.p95Ms).toBe(1900);
    expect(snap.ttfb.minMs).toBe(100);
    expect(snap.ttfb.maxMs).toBe(2000);
    expect(snap.ttfb.exceededWarn).toBe(true);
    // 2000ms > 800ms * 2 (1600ms) -> danger health
    expect(snap.health).toBe('danger');
    expect(snap.lastSlowAlert?.metric).toBe('ttfb_ms');
    expect(snap.lastSlowAlert?.valueMs).toBe(2000);

    expect(snap.toolRtt.count).toBe(2);
    expect(snap.toolRtt.p50Ms).toBe(38);
    expect(snap.toolRtt.p95Ms).toBe(145);
    expect(snap.toolRtt.exceededWarn).toBe(false);

    expect(snap.bargeInClear.count).toBe(1);
    expect(snap.bargeInClear.p50Ms).toBe(4.5);
    expect(snap.bargeInClear.p95Ms).toBe(4.5);
    expect(snap.bargeInClear.exceededWarn).toBe(false);
  });

  it('evicts oldest samples beyond sliding windowSize and recovers health status once slow spikes age out', () => {
    let monoNow = 500;
    const profiler = new VoiceLatencyProfiler({
      windowSize: 4,
      ttfbWarnMs: 500,
      nowFn: () => monoNow,
    });

    // Spike turn: 900ms (> 500ms warn)
    profiler.recordSample('ttfb_ms', 900, 'spike_turn');
    expect(profiler.snapshot().health).toBe('warn');
    expect(profiler.snapshot().ttfb.exceededWarn).toBe(true);

    // Push 4 fast turns (120, 140, 160, 180 ms) -> evicts the 900ms spike from windowSize=4
    for (const fastMs of [120, 140, 160, 180]) {
      monoNow += 100;
      const upd = profiler.recordSample('ttfb_ms', fastMs, 'fast_turn');
      expect(upd.slowTurn).toBe(false);
    }

    const snap = profiler.snapshot();
    expect(snap.ttfb.count).toBe(4);
    expect(snap.ttfb.minMs).toBe(120);
    expect(snap.ttfb.maxMs).toBe(180);
    expect(snap.ttfb.p50Ms).toBe(140);
    expect(snap.ttfb.p95Ms).toBe(180);
    expect(snap.ttfb.exceededWarn).toBe(false);
    expect(snap.health).toBe('ok');
  });

  it('instruments VoiceHubController end-to-end across user turns, async tool calls, and barge-in flushes without duplicate counts', async () => {
    let monoNow = 2000;
    const profiler = new VoiceLatencyProfiler({
      windowSize: 10,
      ttfbWarnMs: 1000,
      toolRttWarnMs: 500,
      bargeInClearWarnMs: 20,
      nowFn: () => monoNow,
    });

    const router = new AudioRouter({ initialMode: 'stage-headset' });
    const provider = new MockRealtimeProvider(router);
    const hub = new VoiceHubController({
      primary: provider,
      audioRouter: router,
      latencyProfiler: profiler,
    });

    const updates: VoiceLatencyMetricUpdate[] = [];
    hub.on('latency_metrics', (u: VoiceLatencyMetricUpdate) => updates.push(u));

    hub.registerToolHandler('spotlight_point', async () => {
      monoNow += 64;
      return { accepted: true };
    });

    await hub.connect({
      persona: { name: '露玛', prompt: 'test' },
      instructions: 'test',
      tools: LUMA_MOSS_TOOLS,
    });

    // 1. User voice transcript arrives -> 240ms later first audio chunk arrives -> TTFB = 240ms
    provider.emit('transcript', { role: 'user', text: '把聚光灯打到水瓶上' });
    monoNow += 240;
    provider.emit('audio_chunk', {
      runId: 'r1',
      turnId: 't1',
      chunkId: 'c1',
      durationMs: 20,
      sampleRate: 24000,
      pcm: new Uint8Array(960),
    });

    // 2. Tool call dispatched -> handler advances monoNow by 64ms -> tool_rtt_ms = 64ms
    provider.emit('tool_call', {
      callId: 'tc_spot_1',
      name: 'spotlight_point',
      args: { x_mm: 240, y_mm: 15, light_pct: 80, ttl_ms: 5000 },
      rawArgs: '{}',
    });
    await new Promise((r) => setTimeout(r, 10));

    // 3. Direct barge-in flushPlayback -> must record exactly 1 barge_in_clear_ms sample (no double count)
    hub.flushPlayback('human_barge_in');

    const snap = profiler.snapshot();
    expect(snap.ttfb.count).toBe(1);
    expect(snap.ttfb.lastMs).toBe(240);
    expect(snap.toolRtt.count).toBe(1);
    expect(snap.toolRtt.lastMs).toBe(64);
    expect(snap.bargeInClear.count).toBe(1);
    expect(updates.map((u) => u.metricUpdated)).toEqual([
      'ttfb_ms',
      'tool_rtt_ms',
      'barge_in_clear_ms',
    ]);

    await hub.disconnect();
  });
});
