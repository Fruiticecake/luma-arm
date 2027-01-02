import { EventEmitter } from 'node:events';
import type {
  AudioRouter,
  DownlinkChunkMeta,
  IAudioSink,
} from '../audio-router.js';

export interface SilentNullAudioSinkOptions {
  /** Monotonic tick interval in ms when running real-time pacing (default: 20ms). */
  tickIntervalMs?: number;
  /** Automatically start the real-time 20ms monotonic consumption loop on construction (default: false). */
  autoStartRealtime?: boolean;
  /** Optional AudioRouter to drive `router.markNextChunkPlayed()` as each chunk's duration elapses. */
  audioRouter?: AudioRouter;
  /** Optional callback fired each time a chunk finishes simulated silent playback. */
  onChunkCompleted?: (meta: DownlinkChunkMeta, completedAtMs: number) => void;
}

interface ScheduledSilentChunk {
  meta: DownlinkChunkMeta;
  byteLength: number;
  durationMs: number;
  remainingMs: number;
}

/**
 * Hardware-free, 0 dB silent downlink audio sink (`SilentNullAudioSink`):
 *  - NEVER opens any host or board audio output device.
 *  - Consumes queued PCM chunks strictly according to their sample duration (`20ms` monotonic clock)
 *    and drives `AudioRouter.markNextChunkPlayed()` / `playback.chunk.completed` ACKs identically
 *    to a physical soundcard.
 *  - Instantaneously flushes pending chunks on barge-in (`clear()`), guaranteeing zero stale ACKs.
 */
export class SilentNullAudioSink extends EventEmitter implements IAudioSink {
  private readonly tickIntervalMs: number;
  private audioRouter?: AudioRouter;
  private readonly onChunkCompleted?: (
    meta: DownlinkChunkMeta,
    completedAtMs: number,
  ) => void;

  private readonly queue: ScheduledSilentChunk[] = [];
  private virtualNowMs = 0;
  private totalConsumedAudioMs = 0;
  private completedChunks = 0;
  private flushedChunks = 0;
  private clearCalls = 0;

  private realtimeTimer: NodeJS.Timeout | null = null;
  private lastRealtimeMonoMs = 0;

  constructor(opts: SilentNullAudioSinkOptions = {}) {
    super();
    this.tickIntervalMs = Math.max(5, opts.tickIntervalMs ?? 20);
    this.audioRouter = opts.audioRouter;
    this.onChunkCompleted = opts.onChunkCompleted;

    if (opts.autoStartRealtime) {
      this.startRealtimeClock();
    }
  }

  public attachRouter(router: AudioRouter): void {
    this.audioRouter = router;
  }

  public get pendingChunkCount(): number {
    return this.queue.length;
  }

  public get pendingDurationMs(): number {
    return this.queue.reduce((acc, item) => acc + item.remainingMs, 0);
  }

  public get consumedAudioMs(): number {
    return Math.round(this.totalConsumedAudioMs);
  }

  public get completedChunkCount(): number {
    return this.completedChunks;
  }

  public get flushedChunkCount(): number {
    return this.flushedChunks;
  }

  public get clearCount(): number {
    return this.clearCalls;
  }

  public get clockMs(): number {
    return Math.round(this.virtualNowMs);
  }

  public writeChunk(pcm: Uint8Array, meta: DownlinkChunkMeta): void {
    const sampleRate = meta.sampleRate > 0 ? meta.sampleRate : 24000;
    const computedMs =
      pcm.byteLength > 0
        ? Math.round((pcm.byteLength / 2 / sampleRate) * 1000)
        : 20;
    const durationMs = Math.max(
      1,
      meta.durationMs > 0 ? meta.durationMs : computedMs,
    );

    this.queue.push({
      meta,
      byteLength: pcm.byteLength,
      durationMs,
      remainingMs: durationMs,
    });
  }

  /**
   * Advances simulated playback time by `deltaMs` and emits chunk completions for all
   * chunks whose playback duration has elapsed.
   */
  public advanceByMs(deltaMs: number): DownlinkChunkMeta[] {
    if (deltaMs <= 0) return [];
    this.virtualNowMs += deltaMs;

    let budgetMs = deltaMs;
    const finished: DownlinkChunkMeta[] = [];

    while (budgetMs > 0 && this.queue.length > 0) {
      const head = this.queue[0]!;
      if (budgetMs >= head.remainingMs) {
        budgetMs -= head.remainingMs;
        this.totalConsumedAudioMs += head.remainingMs;
        head.remainingMs = 0;
        this.queue.shift();

        this.completedChunks += 1;
        finished.push(head.meta);
        this.audioRouter?.markNextChunkPlayed();
        this.onChunkCompleted?.(head.meta, Math.round(this.virtualNowMs - budgetMs));
        this.emit('chunk_completed', {
          meta: head.meta,
          completedAtMs: Math.round(this.virtualNowMs - budgetMs),
        });
      } else {
        head.remainingMs -= budgetMs;
        this.totalConsumedAudioMs += budgetMs;
        budgetMs = 0;
      }
    }

    return finished;
  }

  /**
   * Starts a drift-compensated monotonic `performance.now()` timer that consumes queued
   * downlink audio at 1.0x real-time cadence without opening any audio hardware.
   */
  public startRealtimeClock(): void {
    if (this.realtimeTimer) return;
    this.lastRealtimeMonoMs = performance.now();
    this.realtimeTimer = setInterval(() => {
      const now = performance.now();
      const elapsed = Math.max(0, now - this.lastRealtimeMonoMs);
      this.lastRealtimeMonoMs = now;
      if (elapsed > 0) {
        this.advanceByMs(elapsed);
      }
    }, this.tickIntervalMs);
    this.realtimeTimer.unref();
  }

  public stopRealtimeClock(): void {
    if (this.realtimeTimer) {
      clearInterval(this.realtimeTimer);
      this.realtimeTimer = null;
    }
  }

  /**
   * Immediately flushes all unplayed chunks on barge-in / emergency stop.
   * Guarantees zero trailing `chunk_completed` callbacks for flushed chunks.
   */
  public clear(): void {
    this.flushedChunks += this.queue.length;
    this.queue.length = 0;
    this.clearCalls += 1;
    this.emit('cleared', {
      clearedAtMs: Math.round(this.virtualNowMs),
      clearCount: this.clearCalls,
    });
  }

  public dispose(): void {
    this.stopRealtimeClock();
    this.queue.length = 0;
    this.removeAllListeners();
  }
}
