import { EventEmitter } from 'node:events';
import type { AudioSourceMode } from '@luma/contracts';
import type { AudioRouter } from './audio-router.js';
import type {
  IVoiceSessionProvider,
  VoiceSessionConfig,
  VoiceSessionInfo,
  VoiceToolCallEvent,
} from './provider.js';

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
}

/**
 * Coordinates the primary full-duplex provider (MOSS-Live), automatic circuit-breaker
 * failover to CascadedVoiceProvider, runtime audio mode hot-switching, and non-blocking
 * tool invocation routing.
 */
export class VoiceHubController extends EventEmitter {
  public readonly audioRouter: AudioRouter;
  private readonly primary: IVoiceSessionProvider;
  private readonly fallback?: IVoiceSessionProvider;
  private readonly maxPrimaryFailures: number;
  private readonly toolHandlers = new Map<string, ToolHandlerFn>();
  private toolGuard?: ToolCallGuardFn;

  private active: IVoiceSessionProvider;
  private primaryFailures = 0;
  private usingFallback = false;

  constructor(opts: VoiceHubControllerOptions) {
    super();
    this.primary = opts.primary;
    this.fallback = opts.fallback;
    this.audioRouter = opts.audioRouter;
    this.maxPrimaryFailures = opts.maxPrimaryFailures ?? 1;
    this.active = opts.primary;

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
      if (provider === this.active) this.emit('transcript', evt);
    });
    provider.on('audio_chunk', (evt) => {
      if (provider === this.active) this.emit('audio_chunk', evt);
    });
    provider.on('audio_done', (evt) => {
      if (provider === this.active) this.emit('audio_done', evt);
    });
    provider.on('barge_in', (evt) => {
      if (provider === this.active) this.emit('barge_in', evt);
    });
    provider.on('rotated', (info) => {
      if (provider === this.active) this.emit('rotated', info);
    });
    provider.on('tool_call', (call) => {
      if (provider === this.active) void this.dispatchToolCall(call);
    });
    provider.on('error', (err) => {
      if (provider === this.active) this.emit('error', err);
    });
    provider.on('closed', (reason) => {
      if (provider === this.active) this.emit('closed', reason);
    });
  }

  private async dispatchToolCall(call: VoiceToolCallEvent): Promise<void> {
    if (this.toolGuard) {
      const verdict = await this.toolGuard(call);
      if (!verdict.allowed) {
        const rejection = verdict.rejection ?? {
          ok: false,
          error: verdict.reason ?? `Tool "${call.name}" blocked by policy guard`,
        };
        this.active.submitToolResult(call.callId, rejection);
        this.emit('tool_blocked', { call, rejection, reason: verdict.reason });
        return;
      }
    }

    const handler = this.toolHandlers.get(call.name);
    if (!handler) {
      this.active.submitToolResult(call.callId, {
        ok: false,
        error: `No handler registered for tool "${call.name}"`,
      });
      return;
    }

    try {
      const result = await handler(call.args, call);
      this.active.submitToolResult(call.callId, result);
      this.emit('tool_handled', { call, result });
    } catch (err) {
      const message = err instanceof Error ? err.message : String(err);
      this.active.submitToolResult(call.callId, { ok: false, error: message });
      this.emit('tool_error', { call, error: message });
    }
  }

  public async connect(config: VoiceSessionConfig): Promise<VoiceSessionInfo> {
    try {
      this.active = this.primary;
      this.usingFallback = false;
      const info = await this.primary.connect(config);
      this.primaryFailures = 0;
      return info;
    } catch (err) {
      this.primaryFailures += 1;
      if (this.fallback && this.primaryFailures >= this.maxPrimaryFailures) {
        this.active = this.fallback;
        this.usingFallback = true;
        this.emit('fallback_activated', {
          reason: err instanceof Error ? err.message : String(err),
          failures: this.primaryFailures,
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

  public async disconnect(): Promise<void> {
    await this.active.disconnect();
  }
}
