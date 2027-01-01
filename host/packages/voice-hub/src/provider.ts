import type { MossToolDefinition } from '@luma/contracts';

export type VoiceProviderKind =
  | 'moss-live'
  | 'cascaded'
  | 'doubao-realtime'
  | 'openai-realtime'
  | 'gemini-live';

export interface VoicePersonaConfig {
  name: string;
  aliases?: string[];
  prompt: string;
}

export interface VoiceSessionConfig {
  persona: VoicePersonaConfig;
  instructions: string;
  tools: readonly MossToolDefinition[];
  voiceName?: string;
  replyLanguage?: string;
  timeZone?: string;
  idleTimeoutS?: number;
  sessionId?: string | null;
}

export interface VoiceToolCallEvent {
  callId: string;
  name: string;
  args: Record<string, unknown>;
  rawArgs: string;
}

export interface VoiceAudioChunkEvent {
  runId: string;
  turnId: string;
  chunkId: string;
  durationMs: number;
  sampleRate: number;
  pcm: Uint8Array;
}

export interface VoiceBargeInEvent {
  runId: string;
  turnId: string;
  playedAudioMs: number;
  reason: string;
}

export interface VoiceSessionInfo {
  provider: VoiceProviderKind;
  sessionId: string;
  modelId: string;
  handshakeMs: number;
  endpoint?: string;
}

export interface VoiceSessionEvents {
  ready: (info: VoiceSessionInfo) => void;
  speech_started: () => void;
  transcript: (evt: { role: 'user' | 'assistant'; text: string }) => void;
  audio_chunk: (evt: VoiceAudioChunkEvent) => void;
  audio_done: (evt: { runId: string; turnId: string }) => void;
  barge_in: (evt: VoiceBargeInEvent) => void;
  tool_call: (evt: VoiceToolCallEvent) => void;
  rotated: (info: VoiceSessionInfo) => void;
  error: (err: Error) => void;
  closed: (reason?: string) => void;
}

export interface IVoiceSessionProvider {
  readonly kind: VoiceProviderKind;
  readonly isConnected: boolean;
  readonly sessionInfo: VoiceSessionInfo | null;

  connect(config: VoiceSessionConfig): Promise<VoiceSessionInfo>;
  disconnect(): Promise<void>;
  sendUplinkPcm20ms(frame640: Uint8Array): void;
  submitToolResult(callId: string, output: unknown): void;
  injectSystemNotification(text: string): void;
  injectImageJpeg(base64Jpeg: string, caption?: string): void;
  sendUserText?(text: string): void;
  flushPlayback(reason?: string): VoiceBargeInEvent | null;

  on<K extends keyof VoiceSessionEvents>(event: K, listener: VoiceSessionEvents[K]): this;
  off<K extends keyof VoiceSessionEvents>(event: K, listener: VoiceSessionEvents[K]): this;
}

export type VoiceProviderFactory = () => IVoiceSessionProvider;

/**
 * Registry holding live voice providers plus reserved adapter slots for
 * Doubao Realtime, OpenAI Realtime, and Gemini Live.
 */
export class VoiceProviderRegistry {
  private readonly factories = new Map<VoiceProviderKind, VoiceProviderFactory>();

  public register(kind: VoiceProviderKind, factory: VoiceProviderFactory): void {
    this.factories.set(kind, factory);
  }

  public has(kind: VoiceProviderKind): boolean {
    return this.factories.has(kind);
  }

  public listKinds(): VoiceProviderKind[] {
    return [...this.factories.keys()];
  }

  public create(kind: VoiceProviderKind): IVoiceSessionProvider {
    const factory = this.factories.get(kind);
    if (!factory) {
      throw new Error(
        `Voice provider "${kind}" is not configured in this build (available slots: ${this.listKinds().join(', ') || 'none'})`,
      );
    }
    return factory();
  }
}
