import { EventEmitter } from 'node:events';
import type { AudioSourceMode } from '@luma/contracts';

/** 16kHz mono S16LE @ 20ms = 320 samples * 2 bytes = 640 bytes. */
export const UPLINK_FRAME_BYTES_20MS = 640;
export const UPLINK_SAMPLE_RATE = 16000;
export const ZERO_SILENCE_FRAME_20MS = new Uint8Array(UPLINK_FRAME_BYTES_20MS);

export interface IAudioSource {
  readFrame20ms(): Uint8Array | null;
  onActivated?(): void;
  onDeactivated?(): void;
}

export interface IAudioSink {
  writeChunk(pcm: Uint8Array, meta: DownlinkChunkMeta): void;
  clear(): void;
}

export interface DownlinkChunkMeta {
  runId: string;
  turnId: string;
  chunkId: string;
  durationMs: number;
  sampleRate: number;
}

export interface FlushPlaybackResult {
  runId: string;
  turnId: string;
  playedAudioMs: number;
  flushedChunks: number;
  flushDurationMs?: number;
}

/**
 * Simple in-memory source/sink used for unit tests, dry-runs, and headless harnesses.
 */
export class InMemoryAudioEndpoint implements IAudioSource, IAudioSink {
  public readonly uplinkQueue: Uint8Array[] = [];
  public readonly downlinkChunks: Array<{ meta: DownlinkChunkMeta; pcm: Uint8Array }> = [];
  public clearedCount = 0;

  public pushUplink(frame: Uint8Array): void {
    this.uplinkQueue.push(frame);
  }

  public readFrame20ms(): Uint8Array | null {
    return this.uplinkQueue.shift() ?? null;
  }

  public writeChunk(pcm: Uint8Array, meta: DownlinkChunkMeta): void {
    this.downlinkChunks.push({ meta, pcm });
  }

  public clear(): void {
    this.downlinkChunks.length = 0;
    this.clearedCount += 1;
  }
}

export interface AudioRouterOptions {
  initialMode: AudioSourceMode;
  sources?: Partial<Record<AudioSourceMode, IAudioSource>>;
  sinks?: Partial<Record<AudioSourceMode, IAudioSink>>;
  defaultSink?: IAudioSink;
  /** Callback invoked when a buffered downlink chunk finishes simulated/real playback. */
  onChunkPlayed?: (meta: DownlinkChunkMeta) => void;
}

/**
 * Runtime hot-switchable audio router supporting:
 *  - embodied-farfield (RK3588 R1 6-mic + AEC3 over UDP)
 *  - stage-headset     (laptop wireless lavalier / BT headset)
 *  - stage-ptt         (Push-to-Talk gate; emits 640B zero-PCM while released)
 *
 * Switching modes NEVER disconnects or restarts the upstream voice session.
 */
export class AudioRouter extends EventEmitter {
  private mode: AudioSourceMode;
  private pttPressed = false;
  private readonly sources = new Map<AudioSourceMode, IAudioSource>();
  private readonly sinks = new Map<AudioSourceMode, IAudioSink>();
  private readonly defaultSink: IAudioSink;
  private readonly onChunkPlayed?: (meta: DownlinkChunkMeta) => void;

  private activeRunId = '';
  private activeTurnId = '';
  private playedAudioMs = 0;
  private wakeWindowUntilMs = 0;
  private bufferedChunks: Array<{ meta: DownlinkChunkMeta; pcm: Uint8Array }> = [];
  private latestFlushDurationMs = 0;

  constructor(opts: AudioRouterOptions) {
    super();
    this.mode = opts.initialMode;
    this.defaultSink = opts.defaultSink ?? new InMemoryAudioEndpoint();
    this.onChunkPlayed = opts.onChunkPlayed;

    if (opts.sources) {
      for (const [k, v] of Object.entries(opts.sources)) {
        if (v) this.sources.set(k as AudioSourceMode, v);
      }
    }
    if (opts.sinks) {
      for (const [k, v] of Object.entries(opts.sinks)) {
        if (v) this.sinks.set(k as AudioSourceMode, v);
      }
    }
  }

  public get currentMode(): AudioSourceMode {
    return this.mode;
  }

  public get isPttPressed(): boolean {
    return this.pttPressed;
  }

  public hasSource(mode: AudioSourceMode): boolean {
    return this.sources.has(mode);
  }

  public hasSink(mode: AudioSourceMode): boolean {
    return this.sinks.has(mode);
  }

  public setSource(mode: AudioSourceMode, source: IAudioSource): void {
    this.sources.set(mode, source);
  }

  public setSink(mode: AudioSourceMode, sink: IAudioSink): void {
    this.sinks.set(mode, sink);
  }

  public switchMode(nextMode: AudioSourceMode): void {
    if (this.mode === nextMode) return;
    const prevSource = this.sources.get(this.mode);
    prevSource?.onDeactivated?.();
    this.mode = nextMode;
    if (nextMode !== 'stage-ptt') {
      this.pttPressed = false;
    }
    const nextSource = this.sources.get(nextMode);
    nextSource?.onActivated?.();
    this.emit('mode_changed', nextMode);
  }

  public setPttPressed(pressed: boolean): void {
    this.pttPressed = pressed;
    this.emit('ptt_changed', pressed);
  }

  /**
   * Temporarily opens the stage-ptt uplink gate for `durationMs` (e.g. when R1 hardware
   * wake-word "你好露玛" triggers), returning to zero-PCM silence automatically once expired.
   */
  public openWakeWindow(durationMs: number): void {
    if (durationMs <= 0) {
      this.wakeWindowUntilMs = 0;
      return;
    }
    const wasOpen = this.isUplinkGateOpen;
    this.wakeWindowUntilMs = Math.max(this.wakeWindowUntilMs, Date.now() + durationMs);
    this.emit('wake_window_opened', durationMs, wasOpen);
  }

  public get isWakeWindowOpen(): boolean {
    return this.wakeWindowUntilMs > Date.now();
  }

  public get isUplinkGateOpen(): boolean {
    return this.mode !== 'stage-ptt' || this.pttPressed || this.isWakeWindowOpen;
  }

  /**
   * ALWAYS returns exactly 640 bytes (16kHz mono S16LE @ 20ms).
   * Returns zero-PCM silence during idle pauses or when stage-ptt is released and no wake window is active.
   */
  public readUplinkFrame20ms(): Uint8Array {
    if (!this.isUplinkGateOpen) {
      return ZERO_SILENCE_FRAME_20MS;
    }
    const source = this.sources.get(this.mode);
    const frame = source?.readFrame20ms() ?? null;
    if (!frame || frame.byteLength === 0) {
      return ZERO_SILENCE_FRAME_20MS;
    }
    if (frame.byteLength === UPLINK_FRAME_BYTES_20MS) {
      return frame;
    }
    // Pad short frames or clamp oversized frames to exact 640-byte wire contract.
    const normalized = new Uint8Array(UPLINK_FRAME_BYTES_20MS);
    normalized.set(frame.subarray(0, UPLINK_FRAME_BYTES_20MS));
    return normalized;
  }

  public enqueueDownlinkChunk(meta: DownlinkChunkMeta, pcm: Uint8Array): void {
    if (meta.runId !== this.activeRunId || meta.turnId !== this.activeTurnId) {
      this.activeRunId = meta.runId;
      this.activeTurnId = meta.turnId;
      this.playedAudioMs = 0;
    }
    this.bufferedChunks.push({ meta, pcm });
    const sink = this.sinks.get(this.mode) ?? this.defaultSink;
    sink.writeChunk(pcm, meta);
  }

  /** Marks the oldest buffered chunk as actually played out to speakers. */
  public markNextChunkPlayed(): DownlinkChunkMeta | null {
    const next = this.bufferedChunks.shift();
    if (!next) return null;
    this.playedAudioMs += next.meta.durationMs;
    this.onChunkPlayed?.(next.meta);
    this.emit('chunk_played', next.meta);
    return next.meta;
  }

  public markTurnDrained(): void {
    this.bufferedChunks.length = 0;
  }

  public get bufferedChunkCount(): number {
    return this.bufferedChunks.length;
  }

  public get currentPlayedAudioMs(): number {
    return this.playedAudioMs;
  }

  public get lastFlushDurationMs(): number {
    return this.latestFlushDurationMs;
  }

  /**
   * Immediately flushes buffered downlink audio (< 20ms) on semantic barge-in or emergency stop.
   */
  public flushPlayback(): FlushPlaybackResult {
    const t0 = performance.now();
    const flushedChunks = this.bufferedChunks.length;
    this.bufferedChunks.length = 0;
    const sink = this.sinks.get(this.mode) ?? this.defaultSink;
    sink.clear();
    const flushDurationMs = Math.round(Math.max(0, performance.now() - t0) * 100) / 100;
    this.latestFlushDurationMs = flushDurationMs;
    const result: FlushPlaybackResult = {
      runId: this.activeRunId,
      turnId: this.activeTurnId,
      playedAudioMs: Math.round(this.playedAudioMs),
      flushedChunks,
      flushDurationMs,
    };
    this.emit('flushed', result);
    return result;
  }
}
