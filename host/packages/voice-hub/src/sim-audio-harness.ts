import type { AudioSourceMode } from '@luma/contracts';
import { AudioRouter } from './audio-router.js';
import type { IVoiceSessionProvider } from './provider.js';
import type { VoiceHubController } from './voice-hub-controller.js';
import {
  SilentNullAudioSink,
  type SilentNullAudioSinkOptions,
} from './audio/silent-null-audio-sink.js';
import {
  SimulatedAudioSource,
  UPLINK_FRAME_DURATION_MS,
  type SimAudioTimelineStep,
  type SimulatedAudioSourceOptions,
} from './audio/simulated-audio-source.js';

export * from './audio/silent-null-audio-sink.js';
export * from './audio/simulated-audio-source.js';

export interface SimAudioHarnessOptions {
  mode?: AudioSourceMode;
  steps?: readonly SimAudioTimelineStep[];
  sourceOptions?: Omit<SimulatedAudioSourceOptions, 'steps'>;
  sinkOptions?: Omit<SilentNullAudioSinkOptions, 'audioRouter'>;
  /** Optional provider or VoiceHubController to receive `sendUplinkPcm20ms` on every 20ms tick. */
  uplinkTarget?: Pick<IVoiceSessionProvider, 'sendUplinkPcm20ms'> | VoiceHubController;
  /** Automatically pump 20ms uplink frames into `uplinkTarget` on each tick (default: true when `uplinkTarget` is set). */
  pumpUplinkToTarget?: boolean;
}

/**
 * Deterministic 20ms monotonic audio test harness wiring `SimulatedAudioSource` +
 * `SilentNullAudioSink` + `AudioRouter` for 0 dB multi-turn and double-talk barge-in verification.
 */
export class SimAudioHarness {
  public readonly source: SimulatedAudioSource;
  public readonly sink: SilentNullAudioSink;
  public readonly router: AudioRouter;
  private uplinkTarget?: Pick<IVoiceSessionProvider, 'sendUplinkPcm20ms'>;
  private pumpUplink: boolean;

  private tickCount = 0;
  private realtimeTimer: NodeJS.Timeout | null = null;
  private nextMonotonicDeadlineMs = 0;

  constructor(opts: SimAudioHarnessOptions = {}) {
    const mode: AudioSourceMode = opts.mode ?? 'stage-headset';
    this.source = new SimulatedAudioSource({
      ...opts.sourceOptions,
      steps: opts.steps,
    });
    this.sink = new SilentNullAudioSink({
      ...opts.sinkOptions,
      autoStartRealtime: false,
    });

    this.router = new AudioRouter({
      initialMode: mode,
      sources: {
        'embodied-farfield': this.source,
        'stage-headset': this.source,
        'stage-ptt': this.source,
      },
      defaultSink: this.sink,
    });
    this.sink.attachRouter(this.router);

    this.uplinkTarget = opts.uplinkTarget;
    this.pumpUplink = opts.pumpUplinkToTarget ?? Boolean(opts.uplinkTarget);
  }

  public attachUplinkTarget(
    target: Pick<IVoiceSessionProvider, 'sendUplinkPcm20ms'>,
  ): void {
    this.uplinkTarget = target;
    this.pumpUplink = true;
  }

  public get elapsedMs(): number {
    return this.tickCount * UPLINK_FRAME_DURATION_MS;
  }

  public get totalTicks(): number {
    return this.tickCount;
  }

  /**
   * Executes one exact 20ms monotonic tick:
   *  1. Pulls one 640-byte 16kHz uplink frame through `AudioRouter` (and forwards to `uplinkTarget` if attached).
   *  2. Advances `SilentNullAudioSink` by 20ms to emit due `playback.chunk.completed` ACKs.
   */
  public step20ms(): Uint8Array {
    const frame = this.router.readUplinkFrame20ms();
    if (this.pumpUplink && this.uplinkTarget) {
      this.uplinkTarget.sendUplinkPcm20ms(frame);
    }
    this.sink.advanceByMs(UPLINK_FRAME_DURATION_MS);
    this.tickCount += 1;
    return frame;
  }

  /**
   * Advances the virtual 20ms monotonic clock by `durationMs` deterministically.
   */
  public advanceMs(durationMs: number): Uint8Array[] {
    const steps = Math.max(0, Math.floor(durationMs / UPLINK_FRAME_DURATION_MS));
    const frames: Uint8Array[] = [];
    for (let i = 0; i < steps; i += 1) {
      frames.push(this.step20ms());
    }
    return frames;
  }

  /**
   * Starts a drift-compensated real-time 20ms monotonic loop (`performance.now()`).
   */
  public startRealtime(): void {
    if (this.realtimeTimer) return;
    this.nextMonotonicDeadlineMs = performance.now() + UPLINK_FRAME_DURATION_MS;

    const loop = () => {
      if (!this.realtimeTimer) return;
      const now = performance.now();
      let catchup = 0;
      while (now >= this.nextMonotonicDeadlineMs && catchup < 5) {
        this.step20ms();
        this.nextMonotonicDeadlineMs += UPLINK_FRAME_DURATION_MS;
        catchup += 1;
      }
      if (now > this.nextMonotonicDeadlineMs + 100) {
        this.nextMonotonicDeadlineMs = now + UPLINK_FRAME_DURATION_MS;
      }
    };

    this.realtimeTimer = setInterval(loop, 5);
    this.realtimeTimer.unref();
  }

  public stopRealtime(): void {
    if (this.realtimeTimer) {
      clearInterval(this.realtimeTimer);
      this.realtimeTimer = null;
    }
  }

  public dispose(): void {
    this.stopRealtime();
    this.sink.dispose();
    this.source.reset();
  }
}
