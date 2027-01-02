import { EventEmitter } from 'node:events';
import type { AudioSourceMode } from '@luma/contracts';
import type { AudioRouter } from './audio-router.js';
import type {
  IVoiceSessionProvider,
  VoiceSessionConfig,
  VoiceSessionInfo,
  VoiceToolCallEvent,
} from './provider.js';
import {
  VoiceLatencyProfiler,
  type VoiceLatencyMetricUpdate,
  type VoiceLatencyProfilerOptions,
} from './telemetry/voice-latency-profiler.js';

export type ToolHandlerFn = (args: Record<string, unknown>, call: VoiceToolCallEvent) => Promise<unknown> | unknown;

export interface ToolGuardVerdict {
  allowed: boolean;
  rejection?: unknown;
  reason?: string;
}

export type ToolCallGuardFn = (
  call: VoiceToolCallEvent,
) => Promise<ToolGuardVerdict> | ToolGuardVerdict;

export interface VoiceHubControllerOptions {
  primary: IVoiceSessionProvider;
  fallback?: IVoiceSessionProvider;
  audioRouter: AudioRouter;
  /** Number of consecutive primary failures before tripping circuit breaker to fallback. */
  maxPrimaryFailures?: number;
  /** Optional periodic interval (ms) to probe primary recovery while running on fallback. */
  recoveryProbeIntervalMs?: number;
  /** Optional end-to-end voice latency profiler instance or options. */
  latencyProfiler?: VoiceLatencyProfiler;
  latencyProfilerOptions?: VoiceLatencyProfilerOptions;
}

/**
 * Coordinates the primary full-duplex provider (MOSS-Live), automatic circuit-breaker
 * failover to CascadedVoiceProvider, runtime audio mode hot-switching, and non-blocking
 * tool invocation routing.
 */
export class VoiceHubController extends EventEmitter {
  public readonly audioRouter: AudioRouter;
  public readonly latencyProfiler: VoiceLatencyProfiler;
  private readonly primary: IVoiceSessionProvider;
  private readonly fallback?: IVoiceSessionProvider;
  private readonly maxPrimaryFailures: number;
  private readonly recoveryProbeIntervalMs: number;
  private readonly toolHandlers = new Map<string, ToolHandlerFn>();
  private toolGuard?: ToolCallGuardFn;

  private active: IVoiceSessionProvider;
  private primaryFailures = 0;
  private usingFallback = false;
  private lastConfig: VoiceSessionConfig | null = null;
  private manualDisconnect = false;
  private failoverInFlight: Promise<void> | null = null;
  private recoveryTimer: NodeJS.Timeout | null = null;
  private measuringDirectFlush = false;

  constructor(opts: VoiceHubControllerOptions) {
    super();
    this.primary = opts.primary;
    this.fallback = opts.fallback;
    this.audioRouter = opts.audioRouter;
    this.latencyProfiler =
      opts.latencyProfiler ?? new VoiceLatencyProfiler(opts.latencyProfilerOptions);
    this.maxPrimaryFailures = opts.maxPrimaryFailures ?? 1;
    this.recoveryProbeIntervalMs = opts.recoveryProbeIntervalMs ?? 0;
    this.active = opts.primary;

    this.latencyProfiler.on('metrics', (update: VoiceLatencyMetricUpdate) => {
      this.emit('latency_metrics', update);
    });

    this.attachListeners(this.primary);
    if (this.fallback) {
      this.attachListeners(this.fallback);
    }
  }

  public get activeProvider(): IVoiceSessionProvider {
    return this.active;
  }

  public get isUsingFallback(): boolean {
    return this.usingFallback;
  }

  public registerToolHandler(name: string, handler: ToolHandlerFn): void {
    this.toolHandlers.set(name, handler);
  }

  public setToolGuard(guard?: ToolCallGuardFn): void {
    this.toolGuard = guard;
  }

  private attachListeners(provider: IVoiceSessionProvider): void {
    provider.on('ready', (info) => {
      if (provider === this.active) this.emit('ready', info);
    });
    provider.on('speech_started', () => {
      if (provider === this.active) this.emit('speech_started');
    });
    provider.on('transcript', (evt) => {
      if (provider !== this.active) return;
      if (evt.role === 'user') {
        this.latencyProfiler.markTurnSubmitted('voice_transcript');
      } else {
        this.latencyProfiler.markFirstResponsePacket('assistant_transcript');
      }
      this.emit('transcript', evt);
    });
    provider.on('audio_chunk', (evt) => {
      if (provider !== this.active) return;
      this.latencyProfiler.markFirstResponsePacket('audio_chunk');
      this.emit('audio_chunk', evt);
    });
    provider.on('audio_done', (evt) => {
      if (provider === this.active) this.emit('audio_done', evt);
    });
    provider.on('barge_in', (evt) => {
      if (provider !== this.active) return;
      if (!this.measuringDirectFlush) {
        this.latencyProfiler.recordSample(
          'barge_in_clear_ms',
          this.audioRouter.lastFlushDurationMs,
          evt.reason || 'barge_in',
        );
      }
      this.emit('barge_in', evt);
    });
    provider.on('rotated', (info) => {
      if (provider === this.active) this.emit('rotated', info);
    });
    provider.on('tool_call', (call) => {
      if (provider !== this.active) return;
      this.latencyProfiler.markFirstResponsePacket('tool_call');
      void this.dispatchToolCall(call);
    });
    provider.on('error', (err) => {
      if (provider === this.primary && !this.usingFallback && !this.manualDisconnect) {
        this.emit('error', err);
        void this.handleMidSessionPrimaryFailure(err.message);
        return;
      }
      if (provider === this.active) this.emit('error', err);
    });
    provider.on('closed', (reason) => {
      if (
        provider === this.primary &&
        this.active === this.primary &&
        !this.usingFallback &&
        !this.manualDisconnect
      ) {
        void this.handleMidSessionPrimaryFailure(reason ?? 'primary_closed');
        return;
      }
      if (provider === this.active) this.emit('closed', reason);
    });
  }

  private async handleMidSessionPrimaryFailure(reason: string): Promise<void> {
    if (this.usingFallback || this.manualDisconnect || !this.fallback || !this.lastConfig) {
      this.emit('closed', reason);
      return;
    }
    if (this.failoverInFlight) {
      return this.failoverInFlight;
    }

    this.primaryFailures += 1;
    if (this.primaryFailures < this.maxPrimaryFailures) {
      return;
    }

    this.failoverInFlight = (async () => {
      try {
        await this.primary.disconnect().catch(() => {});
        this.active = this.fallback!;
        this.usingFallback = true;
        await this.fallback!.connect(this.lastConfig!);
        this.startRecoveryTimerIfConfigured();
        this.emit('fallback_activated', {
          reason,
          failures: this.primaryFailures,
          midSession: true,
        });
      } catch (fallbackErr) {
        const err =
          fallbackErr instanceof Error ? fallbackErr : new Error(String(fallbackErr));
        this.emit('error', err);
      } finally {
        this.failoverInFlight = null;
      }
    })();

    return this.failoverInFlight;
  }

  private startRecoveryTimerIfConfigured(): void {
    if (this.recoveryProbeIntervalMs <= 0 || this.recoveryTimer) return;
    this.recoveryTimer = setInterval(() => {
      if (!this.usingFallback || this.manualDisconnect) {
        this.stopRecoveryTimer();
        return;
      }
      void this.tryRecoverPrimary();
    }, this.recoveryProbeIntervalMs);
    this.recoveryTimer.unref();
  }

  private stopRecoveryTimer(): void {
    if (this.recoveryTimer) {
      clearInterval(this.recoveryTimer);
      this.recoveryTimer = null;
    }
  }

  /**
   * Probes whether the primary full-duplex provider (`MOSS-Live`) has recovered and,
   * if healthy, seamlessly switches active traffic back from `CascadedVoiceProvider`.
   */
  public async tryRecoverPrimary(): Promise<boolean> {
    if (!this.usingFallback || !this.lastConfig || this.manualDisconnect) {
      return !this.usingFallback;
    }

    try {
      const info = await this.primary.connect(this.lastConfig);
      const prevFallback = this.fallback;
      this.active = this.primary;
      this.usingFallback = false;
      this.primaryFailures = 0;
      this.stopRecoveryTimer();
      await prevFallback?.disconnect().catch(() => {});
      this.emit('primary_recovered', info);
      return true;
    } catch {
      return false;
    }
  }

  private async dispatchToolCall(call: VoiceToolCallEvent): Promise<void> {
    this.latencyProfiler.markToolStart(call.callId, call.name);
    if (this.toolGuard) {
      const verdict = await this.toolGuard(call);
      if (!verdict.allowed) {
        const rejection = verdict.rejection ?? {
          ok: false,
          error: verdict.reason ?? `Tool "${call.name}" blocked by policy guard`,
        };
        this.latencyProfiler.markToolEnd(call.callId, 'blocked');
        this.active.submitToolResult(call.callId, rejection);
        this.emit('tool_blocked', { call, rejection, reason: verdict.reason });
        return;
      }
    }

    const handler = this.toolHandlers.get(call.name);
    if (!handler) {
      this.latencyProfiler.markToolEnd(call.callId, 'error');
      this.active.submitToolResult(call.callId, {
        ok: false,
        error: `No handler registered for tool "${call.name}"`,
      });
      return;
    }

    try {
      const result = await handler(call.args, call);
      this.latencyProfiler.markToolEnd(call.callId, 'ok');
      this.active.submitToolResult(call.callId, result);
      this.emit('tool_handled', { call, result });
    } catch (err) {
      this.latencyProfiler.markToolEnd(call.callId, 'error');
      const message = err instanceof Error ? err.message : String(err);
      this.active.submitToolResult(call.callId, { ok: false, error: message });
      this.emit('tool_error', { call, error: message });
    }
  }

  public async connect(config: VoiceSessionConfig): Promise<VoiceSessionInfo> {
    this.lastConfig = config;
    this.manualDisconnect = false;
    try {
      this.active = this.primary;
      this.usingFallback = false;
      const info = await this.primary.connect(config);
      this.primaryFailures = 0;
      this.stopRecoveryTimer();
      return info;
    } catch (err) {
      this.primaryFailures += 1;
      if (this.fallback && this.primaryFailures >= this.maxPrimaryFailures) {
        this.active = this.fallback;
        this.usingFallback = true;
        this.startRecoveryTimerIfConfigured();
        this.emit('fallback_activated', {
          reason: err instanceof Error ? err.message : String(err),
          failures: this.primaryFailures,
          midSession: false,
        });
        return this.fallback.connect(config);
      }
      throw err;
    }
  }

  /** Smooth runtime audio mode switch — zero reconnect on active voice session. */
  public switchAudioMode(mode: AudioSourceMode): void {
    this.audioRouter.switchMode(mode);
    this.emit('audio_mode_changed', mode);
  }

  public setPttPressed(pressed: boolean): void {
    this.audioRouter.setPttPressed(pressed);
  }

  public injectSystemNotification(text: string): void {
    this.active.injectSystemNotification(text);
  }

  public injectImageJpeg(base64Jpeg: string, caption?: string): void {
    this.active.injectImageJpeg(base64Jpeg, caption);
  }

  public sendUplinkPcm20ms(frame640: Uint8Array): void {
    this.active.sendUplinkPcm20ms(frame640);
  }

  public sendUserText(text: string): void {
    const clean = text.trim();
    if (!clean) return;
    this.latencyProfiler.markTurnSubmitted('user_text');
    if (typeof this.active.sendUserText === 'function') {
      this.active.sendUserText(clean);
      // CascadedVoiceProvider emits its own user transcript inside handleUserText;
      // realtime providers (e.g. MOSS-Live) do not echo client-created user text items back as input.transcript.
      if (this.active.kind !== 'cascaded') {
        this.emit('transcript', { role: 'user', text: clean });
      }
    } else {
      this.active.injectSystemNotification(`[user_text] ${clean}`);
      this.emit('transcript', { role: 'user', text: clean });
    }
  }

  public flushPlayback(reason = 'barge_in') {
    this.measuringDirectFlush = true;
    try {
      const { result } = this.latencyProfiler.measureFlush(
        () => this.active.flushPlayback(reason),
        reason,
      );
      return result;
    } finally {
      this.measuringDirectFlush = false;
    }
  }

  public async disconnect(): Promise<void> {
    this.manualDisconnect = true;
    this.stopRecoveryTimer();
    await this.active.disconnect();
  }
}
