import { EventEmitter } from 'node:events';
import type {
  IVoiceSessionProvider,
  VoiceBargeInEvent,
  VoiceSessionConfig,
  VoiceSessionEvents,
  VoiceSessionInfo,
} from './provider.js';

export interface IAsrAdapter {
  transcribe(pcmFrameOrBuffer: Uint8Array): Promise<string | null>;
}

export interface IChatLlmAdapter {
  chat(input: {
    systemPrompt: string;
    userText: string;
  }): Promise<{ text: string; toolCalls?: Array<{ callId: string; name: string; args: Record<string, unknown> }> }>;
}

export interface ITtsAdapter {
  synthesize(text: string): Promise<Uint8Array>;
}

export interface CascadedVoiceProviderOptions {
  asr?: IAsrAdapter;
  llm?: IChatLlmAdapter;
  tts?: ITtsAdapter;
  modelName?: string;
}

/**
 * Fallback cascaded voice pipeline (SenseVoice ASR -> streaming REST LLM -> local/cloud TTS)
 * activated when the cloud full-duplex MOSS-Live session trips the circuit breaker.
 */
export class CascadedVoiceProvider extends EventEmitter implements IVoiceSessionProvider {
  public readonly kind = 'cascaded' as const;

  private readonly asr?: IAsrAdapter;
  private readonly llm?: IChatLlmAdapter;
  private readonly tts?: ITtsAdapter;
  private readonly modelName: string;

  private connected = false;
  private config: VoiceSessionConfig | null = null;
  private info: VoiceSessionInfo | null = null;
  private systemNotes: string[] = [];

  constructor(opts: CascadedVoiceProviderOptions = {}) {
    super();
    this.asr = opts.asr;
    this.llm = opts.llm;
    this.tts = opts.tts;
    this.modelName = opts.modelName ?? 'sensevoice+nex-n2.6+moss-tts-1.5-flash';
  }

  public get isConnected(): boolean {
    return this.connected;
  }

  public get sessionInfo(): VoiceSessionInfo | null {
    return this.info;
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

  public async connect(config: VoiceSessionConfig): Promise<VoiceSessionInfo> {
    this.config = config;
    this.connected = true;
    this.info = {
      provider: 'cascaded',
      sessionId: `cascaded_${Date.now()}`,
      modelId: this.modelName,
      handshakeMs: 0,
    };
    this.emit('ready', this.info);
    return this.info;
  }

  public async disconnect(): Promise<void> {
    this.connected = false;
    this.emit('closed', 'disconnected');
  }

  public sendUplinkPcm20ms(_frame640: Uint8Array): void {
    // Cascaded mode typically buffers utterance frames before ASR inference.
  }

  public async processUtterance(pcmBuffer: Uint8Array): Promise<void> {
    if (!this.connected || !this.asr || !this.llm) return;
    const text = await this.asr.transcribe(pcmBuffer);
    if (!text) return;
    await this.handleUserText(text);
  }

  public sendUserText(text: string): void {
    void this.handleUserText(text);
  }

  private async handleUserText(userText: string): Promise<void> {
    if (!this.connected || !this.config || !this.llm) return;
    this.emit('transcript', { role: 'user', text: userText });

    const sysPrompt = [this.config.persona.prompt, this.config.instructions, ...this.systemNotes]
      .filter(Boolean)
      .join('\n\n');
    this.systemNotes.length = 0;

    const reply = await this.llm.chat({ systemPrompt: sysPrompt, userText });
    if (reply.toolCalls?.length) {
      for (const tc of reply.toolCalls) {
        this.emit('tool_call', {
          callId: tc.callId,
          name: tc.name,
          args: tc.args,
          rawArgs: JSON.stringify(tc.args),
        });
      }
    }
    if (reply.text) {
      this.emit('transcript', { role: 'assistant', text: reply.text });
      if (this.tts) {
        const pcm = await this.tts.synthesize(reply.text);
        this.emit('audio_chunk', {
          runId: 'cascaded',
          turnId: `turn_${Date.now()}`,
          chunkId: 'chunk_0',
          durationMs: Math.round((pcm.byteLength / 2 / 24000) * 1000),
          sampleRate: 24000,
          pcm,
        });
      }
    }
  }

  public submitToolResult(callId: string, output: unknown): void {
    this.systemNotes.push(`[tool_result:${callId}] ${JSON.stringify(output)}`);
  }

  public injectSystemNotification(text: string): void {
    this.systemNotes.push(`[system] ${text}`);
  }

  public injectImageJpeg(_base64Jpeg: string, caption?: string): void {
    if (caption) {
      this.systemNotes.push(`[camera_snapshot] ${caption}`);
    }
  }

  public flushPlayback(reason = 'barge_in'): VoiceBargeInEvent | null {
    const evt: VoiceBargeInEvent = {
      runId: 'cascaded',
      turnId: '',
      playedAudioMs: 0,
      reason,
    };
    this.emit('barge_in', evt);
    return evt;
  }
}
