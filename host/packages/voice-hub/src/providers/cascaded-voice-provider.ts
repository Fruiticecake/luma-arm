import { EventEmitter } from 'node:events';
import type { MossToolDefinition } from '@luma/contracts';
import type { AudioRouter } from '../audio-router.js';
import type {
  IVoiceSessionProvider,
  VoiceBargeInEvent,
  VoiceSessionConfig,
  VoiceSessionEvents,
  VoiceSessionInfo,
} from '../provider.js';

export interface PcmFrameEnergyMetrics {
  rms: number;
  rmsDb: number;
  zcr: number;
  sampleCount: number;
}

/**
 * Computes normalized RMS energy [0, 1], dBFS, and zero-crossing rate [0, 1]
 * for a 16-bit signed little-endian (S16LE) mono PCM frame.
 */
export function computePcmFrameEnergyMetrics(pcmS16Le: Uint8Array): PcmFrameEnergyMetrics {
  const sampleCount = Math.floor(pcmS16Le.byteLength / 2);
  if (sampleCount <= 0) {
    return { rms: 0, rmsDb: -100, zcr: 0, sampleCount: 0 };
  }

  const view = new DataView(
    pcmS16Le.buffer,
    pcmS16Le.byteOffset,
    sampleCount * 2,
  );

  let sumSq = 0;
  let zeroCrossings = 0;
  let prevSample = view.getInt16(0, true);

  for (let i = 0; i < sampleCount; i += 1) {
    const sample = view.getInt16(i * 2, true);
    const norm = sample / 32768;
    sumSq += norm * norm;
    if (i > 0 && ((sample >= 0 && prevSample < 0) || (sample < 0 && prevSample >= 0))) {
      zeroCrossings += 1;
    }
    prevSample = sample;
  }

  const rms = Math.sqrt(sumSq / sampleCount);
  const rmsDb = 20 * Math.log10(Math.max(rms, 1e-5));
  const zcr = sampleCount > 1 ? zeroCrossings / (sampleCount - 1) : 0;

  return { rms, rmsDb, zcr, sampleCount };
}

export interface EnergyVadOptions {
  /** Frame duration in milliseconds (default: 20ms for 640B @ 16kHz S16LE). */
  frameDurationMs?: number;
  /** RMS onset threshold in [0, 1] to start speech detection (default: 0.025). */
  startRmsThreshold?: number;
  /** RMS sustain threshold in [0, 1] while speaking (default: 0.015). */
  endRmsThreshold?: number;
  /** Optional upper ZCR cap to reject pure high-frequency hiss spikes (default: 0.85). */
  maxSpeechZcr?: number;
  /** Minimum consecutive active speech duration to confirm onset & filter transient noise spikes (default: 80ms). */
  minSpeechMs?: number;
  /** Trailing silence duration required to close an utterance segment (default: 320ms). */
  endSilenceMs?: number;
  /** Hard cap on a single utterance duration before forced cut (default: 12000ms). */
  maxUtteranceMs?: number;
  /** Number of leading pre-roll frames retained before onset confirmation (default: 3 frames = 60ms). */
  preRollFrames?: number;
  /** Optional callback fired when onset is confirmed. */
  onSpeechStarted?: () => void;
}

export type VadSegmentCutReason = 'silence_end' | 'max_duration' | 'manual_flush';

export interface VadUtteranceSegment {
  pcm: Uint8Array;
  durationMs: number;
  frameCount: number;
  peakRms: number;
  reason: VadSegmentCutReason;
}

/**
 * Lightweight 16kHz S16LE energy + ZCR Voice Activity Detector (VAD) segmenter:
 *  - Filters short impulsive noise glitches (< `minSpeechMs`)
 *  - Preserves leading pre-roll frames so initial consonants are not clipped
 *  - Enforces `maxUtteranceMs` maximum utterance length protection
 */
export class EnergyVadSegmenter {
  private readonly frameDurationMs: number;
  private readonly startRmsThreshold: number;
  private readonly endRmsThreshold: number;
  private readonly maxSpeechZcr: number;
  private readonly minSpeechFrames: number;
  private readonly endSilenceFrames: number;
  private readonly maxUtteranceFrames: number;
  private readonly preRollCapacity: number;
  private readonly onSpeechStarted?: () => void;

  private state: 'idle' | 'onset' | 'speaking' = 'idle';
  private preRoll: Uint8Array[] = [];
  private activeFrames: Uint8Array[] = [];
  private onsetSpeechCount = 0;
  private trailingSilenceCount = 0;
  private speechFrameCount = 0;
  private peakRms = 0;

  constructor(opts: EnergyVadOptions = {}) {
    this.frameDurationMs = opts.frameDurationMs ?? 20;
    this.startRmsThreshold = opts.startRmsThreshold ?? 0.025;
    this.endRmsThreshold = opts.endRmsThreshold ?? Math.min(0.015, this.startRmsThreshold * 0.7);
    this.maxSpeechZcr = opts.maxSpeechZcr ?? 0.85;
    this.minSpeechFrames = Math.max(
      1,
      Math.round((opts.minSpeechMs ?? 80) / this.frameDurationMs),
    );
    this.endSilenceFrames = Math.max(
      1,
      Math.round((opts.endSilenceMs ?? 320) / this.frameDurationMs),
    );
    this.maxUtteranceFrames = Math.max(
      this.minSpeechFrames + 1,
      Math.round((opts.maxUtteranceMs ?? 12_000) / this.frameDurationMs),
    );
    this.preRollCapacity = Math.max(0, opts.preRollFrames ?? 3);
    this.onSpeechStarted = opts.onSpeechStarted;
  }

  public get isSpeaking(): boolean {
    return this.state === 'speaking';
  }

  public reset(): void {
    this.state = 'idle';
    this.preRoll = [];
    this.activeFrames = [];
    this.onsetSpeechCount = 0;
    this.trailingSilenceCount = 0;
    this.speechFrameCount = 0;
    this.peakRms = 0;
  }

  private pushPreRoll(frameCopy: Uint8Array): void {
    if (this.preRollCapacity <= 0) return;
    this.preRoll.push(frameCopy);
    if (this.preRoll.length > this.preRollCapacity) {
      this.preRoll.shift();
    }
  }

  private finalizeSegment(reason: VadSegmentCutReason): VadUtteranceSegment {
    const totalBytes = this.activeFrames.reduce((acc, f) => acc + f.byteLength, 0);
    const merged = new Uint8Array(totalBytes);
    let offset = 0;
    for (const frame of this.activeFrames) {
      merged.set(frame, offset);
      offset += frame.byteLength;
    }
    const frameCount = this.activeFrames.length;
    const peakRms = this.peakRms;

    this.state = 'idle';
    this.preRoll = [];
    this.activeFrames = [];
    this.onsetSpeechCount = 0;
    this.trailingSilenceCount = 0;
    this.speechFrameCount = 0;
    this.peakRms = 0;

    return {
      pcm: merged,
      durationMs: frameCount * this.frameDurationMs,
      frameCount,
      peakRms,
      reason,
    };
  }

  /**
   * Feeds one 20ms S16LE PCM frame into the VAD state machine.
   * Returns a completed `VadUtteranceSegment` when an utterance finishes or hits `maxUtteranceMs`.
   */
  public pushFrame(pcmFrame: Uint8Array): VadUtteranceSegment | null {
    if (pcmFrame.byteLength === 0) return null;
    const copy = new Uint8Array(pcmFrame.byteLength);
    copy.set(pcmFrame);

    const metrics = computePcmFrameEnergyMetrics(copy);
    const threshold =
      this.state === 'speaking' ? this.endRmsThreshold : this.startRmsThreshold;
    const isVoice = metrics.rms >= threshold && metrics.zcr <= this.maxSpeechZcr;

    if (this.state === 'idle') {
      if (!isVoice) {
        this.pushPreRoll(copy);
        return null;
      }

      this.activeFrames = [...this.preRoll, copy];
      this.preRoll = [];
      this.onsetSpeechCount = 1;
      this.speechFrameCount = 1;
      this.trailingSilenceCount = 0;
      this.peakRms = metrics.rms;

      if (this.onsetSpeechCount >= this.minSpeechFrames) {
        this.state = 'speaking';
        this.onSpeechStarted?.();
      } else {
        this.state = 'onset';
      }
      return null;
    }

    if (this.state === 'onset') {
      this.activeFrames.push(copy);
      if (isVoice) {
        this.onsetSpeechCount += 1;
        this.speechFrameCount += 1;
        if (metrics.rms > this.peakRms) this.peakRms = metrics.rms;

        if (this.onsetSpeechCount >= this.minSpeechFrames) {
          this.state = 'speaking';
          this.onSpeechStarted?.();
          if (this.activeFrames.length >= this.maxUtteranceFrames) {
            return this.finalizeSegment('max_duration');
          }
        }
        return null;
      }

      // Noise spike shorter than minSpeechFrames -> discard without triggering ASR!
      const tailToKeep = this.activeFrames.slice(-this.preRollCapacity);
      this.reset();
      this.preRoll = tailToKeep;
      return null;
    }

    // state === 'speaking'
    this.activeFrames.push(copy);
    if (metrics.rms > this.peakRms) {
      this.peakRms = metrics.rms;
    }

    if (isVoice) {
      this.speechFrameCount += 1;
      this.trailingSilenceCount = 0;
    } else {
      this.trailingSilenceCount += 1;
      if (this.trailingSilenceCount >= this.endSilenceFrames) {
        return this.finalizeSegment('silence_end');
      }
    }

    if (this.activeFrames.length >= this.maxUtteranceFrames) {
      return this.finalizeSegment('max_duration');
    }

    return null;
  }

  /** Flushes an active `speaking` segment immediately (e.g. PTT release or session end). */
  public flush(): VadUtteranceSegment | null {
    if (this.state === 'speaking' && this.speechFrameCount >= this.minSpeechFrames) {
      return this.finalizeSegment('manual_flush');
    }
    this.reset();
    return null;
  }
}

export interface CascadedToolCallSpec {
  callId: string;
  name: string;
  args: Record<string, unknown>;
}

export interface CascadedChatMessage {
  role: 'system' | 'user' | 'assistant' | 'tool';
  content: string | null;
  tool_calls?: Array<{
    id: string;
    type: 'function';
    function: {
      name: string;
      arguments: string;
    };
  }>;
  tool_call_id?: string;
  name?: string;
}

export interface IAsrAdapter {
  transcribe(pcmFrameOrBuffer: Uint8Array): Promise<string | null>;
}

export interface IChatLlmAdapter {
  chat(input: {
    systemPrompt: string;
    userText: string;
    messages?: readonly CascadedChatMessage[];
    tools?: readonly MossToolDefinition[];
  }): Promise<{
    text: string;
    toolCalls?: CascadedToolCallSpec[];
  }>;
}

export interface ITtsAdapter {
  synthesize(text: string): Promise<Uint8Array>;
}

export interface OpenAiCompatibleClientOptions {
  /** Full `/v1/chat/completions` URL or base API URL (e.g. `http://127.0.0.1:8080/v1`). */
  endpoint: string;
  apiKey?: string;
  model?: string;
  temperature?: number;
  timeoutMs?: number;
  fetchFn?: typeof fetch;
}

interface OpenAiChatCompletionResponse {
  choices?: Array<{
    message?: {
      role?: string;
      content?: string | null;
      tool_calls?: Array<{
        id?: string;
        type?: string;
        function?: {
          name?: string;
          arguments?: string;
        };
      }>;
    };
  }>;
}

/**
 * OpenAI-compatible `/v1/chat/completions` adapter supporting multi-step function `tool_calls`
 * for full embodied (`run_skill`, `spotlight_point`) & `ORCH` (`orch_dispatch`) fallback parity.
 */
export class OpenAiCompatibleChatAdapter implements IChatLlmAdapter {
  private readonly url: string;
  private readonly apiKey?: string;
  private readonly model: string;
  private readonly temperature: number;
  private readonly timeoutMs: number;
  private readonly fetchFn: typeof fetch;

  constructor(opts: OpenAiCompatibleClientOptions) {
    const trimmed = opts.endpoint.trim().replace(/\/+$/, '');
    this.url = trimmed.endsWith('/chat/completions')
      ? trimmed
      : trimmed.endsWith('/v1')
        ? `${trimmed}/chat/completions`
        : `${trimmed}/v1/chat/completions`;
    this.apiKey = opts.apiKey;
    this.model = opts.model ?? 'gpt-4o-mini';
    this.temperature = opts.temperature ?? 0.2;
    this.timeoutMs = opts.timeoutMs ?? 15_000;
    this.fetchFn = opts.fetchFn ?? globalThis.fetch;
  }

  public async chat(input: {
    systemPrompt: string;
    userText: string;
    messages?: readonly CascadedChatMessage[];
    tools?: readonly MossToolDefinition[];
  }): Promise<{ text: string; toolCalls?: CascadedToolCallSpec[] }> {
    const messages: CascadedChatMessage[] = input.messages?.length
      ? [{ role: 'system', content: input.systemPrompt }, ...input.messages]
      : [
          { role: 'system', content: input.systemPrompt },
          { role: 'user', content: input.userText },
        ];

    const openAiTools = input.tools?.length
      ? input.tools.map((t) => ({
          type: 'function' as const,
          function: {
            name: t.name,
            description: t.description,
            parameters: t.parameters,
          },
        }))
      : undefined;

    const controller = new AbortController();
    const timer = setTimeout(
      () => controller.abort(new Error(`OpenAI fallback chat timed out after ${this.timeoutMs}ms`)),
      this.timeoutMs,
    );

    try {
      const headers: Record<string, string> = {
        'Content-Type': 'application/json',
      };
      if (this.apiKey) {
        headers.Authorization = `Bearer ${this.apiKey}`;
      }

      const res = await this.fetchFn(this.url, {
        method: 'POST',
        headers,
        body: JSON.stringify({
          model: this.model,
          temperature: this.temperature,
          messages,
          ...(openAiTools ? { tools: openAiTools, tool_choice: 'auto' } : {}),
        }),
        signal: controller.signal,
      });

      if (!res.ok) {
        const errBody = (await res.text()).slice(0, 300);
        throw new Error(`Cascaded OpenAI chat failed with HTTP ${res.status}: ${errBody}`);
      }

      const payload = (await res.json()) as OpenAiChatCompletionResponse;
      const msg = payload.choices?.[0]?.message;
      const text = (msg?.content ?? '').trim();

      const toolCalls: CascadedToolCallSpec[] = [];
      for (let i = 0; i < (msg?.tool_calls?.length ?? 0); i += 1) {
        const rawTc = msg!.tool_calls![i]!;
        const fnName = rawTc.function?.name?.trim();
        if (!fnName) continue;
        const rawArgs = rawTc.function?.arguments ?? '{}';
        let parsedArgs: Record<string, unknown> = {};
        try {
          const parsed = JSON.parse(rawArgs) as unknown;
          if (parsed && typeof parsed === 'object' && !Array.isArray(parsed)) {
            parsedArgs = parsed as Record<string, unknown>;
          }
        } catch {
          parsedArgs = {};
        }
        toolCalls.push({
          callId: rawTc.id?.trim() || `cascaded_call_${Date.now()}_${i}`,
          name: fnName,
          args: parsedArgs,
        });
      }

      return {
        text,
        toolCalls: toolCalls.length > 0 ? toolCalls : undefined,
      };
    } finally {
      clearTimeout(timer);
    }
  }
}

export interface CascadedVoiceProviderOptions {
  asr?: IAsrAdapter;
  llm?: IChatLlmAdapter;
  /** Convenience config to instantiate a built-in `OpenAiCompatibleChatAdapter`. */
  openAi?: OpenAiCompatibleClientOptions;
  tts?: ITtsAdapter;
  vadOptions?: EnergyVadOptions;
  audioRouter?: AudioRouter;
  /** Optional 20ms AudioRouter polling interval when `audioRouter` is attached (default: 0 / manual push). */
  uplinkPollIntervalMs?: number;
  /** Maximum chained tool-calling rounds per user turn (default: 5). */
  maxToolRounds?: number;
  /** Maximum wait time for `submitToolResult` per tool call in ms (default: 10000ms). */
  toolResultTimeoutMs?: number;
  /** Maximum retained conversation messages in rolling window (default: 40). */
  maxHistoryMessages?: number;
  modelName?: string;
}

interface PendingToolWaiter {
  resolve: (output: unknown) => void;
  timer: NodeJS.Timeout;
}

/**
 * Fallback cascaded voice pipeline (Energy VAD -> ASR -> OpenAI-compatible Tool-Calling LLM -> TTS)
 * activated when the cloud full-duplex MOSS-Live session trips the circuit breaker.
 */
export class CascadedVoiceProvider extends EventEmitter implements IVoiceSessionProvider {
  public readonly kind = 'cascaded' as const;

  private readonly asr?: IAsrAdapter;
  private readonly llm?: IChatLlmAdapter;
  private readonly tts?: ITtsAdapter;
  private readonly audioRouter?: AudioRouter;
  private readonly uplinkPollIntervalMs: number;
  private readonly maxToolRounds: number;
  private readonly toolResultTimeoutMs: number;
  private readonly maxHistoryMessages: number;
  private readonly modelName: string;
  public readonly vad: EnergyVadSegmenter;

  private connected = false;
  private config: VoiceSessionConfig | null = null;
  private info: VoiceSessionInfo | null = null;
  private systemNotes: string[] = [];
  private history: CascadedChatMessage[] = [];
  private pendingTools = new Map<string, PendingToolWaiter>();
  private uplinkTimer: NodeJS.Timeout | null = null;
  private turnChain: Promise<void> = Promise.resolve();
  private turnCounter = 0;
  private activeTurnId = '';

  constructor(opts: CascadedVoiceProviderOptions = {}) {
    super();
    this.asr = opts.asr;
    this.llm =
      opts.llm ??
      (opts.openAi ? new OpenAiCompatibleChatAdapter(opts.openAi) : undefined);
    this.tts = opts.tts;
    this.audioRouter = opts.audioRouter;
    this.uplinkPollIntervalMs = opts.uplinkPollIntervalMs ?? 0;
    this.maxToolRounds = opts.maxToolRounds ?? 5;
    this.toolResultTimeoutMs = opts.toolResultTimeoutMs ?? 10_000;
    this.maxHistoryMessages = opts.maxHistoryMessages ?? 40;
    this.modelName =
      opts.modelName ??
      (opts.openAi?.model
        ? `cascaded+${opts.openAi.model}`
        : 'sensevoice+nex-n2.6+moss-tts-1.5-flash');

    this.vad = new EnergyVadSegmenter({
      ...opts.vadOptions,
      onSpeechStarted: () => {
        opts.vadOptions?.onSpeechStarted?.();
        if (this.connected) {
          this.emit('speech_started');
        }
      },
    });
  }

  public get isConnected(): boolean {
    return this.connected;
  }

  public get sessionInfo(): VoiceSessionInfo | null {
    return this.info;
  }

  public getConversationHistory(): readonly CascadedChatMessage[] {
    return this.history;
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
    this.vad.reset();
    this.info = {
      provider: 'cascaded',
      sessionId: config.sessionId ?? `cascaded_${Date.now()}`,
      modelId: this.modelName,
      handshakeMs: 0,
    };

    if (this.audioRouter && this.uplinkPollIntervalMs > 0 && !this.uplinkTimer) {
      this.uplinkTimer = setInterval(() => {
        if (!this.connected || !this.audioRouter) return;
        const frame = this.audioRouter.readUplinkFrame20ms();
        this.sendUplinkPcm20ms(frame);
      }, this.uplinkPollIntervalMs);
      this.uplinkTimer.unref();
    }

    this.emit('ready', this.info);
    return this.info;
  }

  public async disconnect(): Promise<void> {
    this.connected = false;
    if (this.uplinkTimer) {
      clearInterval(this.uplinkTimer);
      this.uplinkTimer = null;
    }
    this.vad.reset();
    for (const [callId, waiter] of this.pendingTools.entries()) {
      clearTimeout(waiter.timer);
      waiter.resolve({ ok: false, error: 'Provider disconnected' });
      this.pendingTools.delete(callId);
    }
    this.emit('closed', 'disconnected');
  }

  /**
   * Feeds 20ms 16kHz S16LE frames into the Energy VAD segmenter, automatically
   * dispatching completed speech utterances through ASR -> Tool-Calling LLM -> TTS.
   */
  public sendUplinkPcm20ms(frame640: Uint8Array): void {
    if (!this.connected) return;
    const segment = this.vad.pushFrame(frame640);
    if (segment) {
      this.enqueueTurn(() => this.processUtterance(segment.pcm));
    }
  }

  /** Forces an immediate VAD flush for any in-flight spoken utterance. */
  public flushVadUtterance(): Promise<void> {
    if (!this.connected) return Promise.resolve();
    const segment = this.vad.flush();
    if (segment) {
      return this.enqueueTurn(() => this.processUtterance(segment.pcm));
    }
    return this.turnChain;
  }

  private enqueueTurn(task: () => Promise<void>): Promise<void> {
    const next = this.turnChain.then(task, task).catch((err) => {
      const error = err instanceof Error ? err : new Error(String(err));
      this.emit('error', error);
    });
    this.turnChain = next;
    return next;
  }

  public async processUtterance(pcmBuffer: Uint8Array): Promise<void> {
    if (!this.connected || !this.asr) return;
    const text = (await this.asr.transcribe(pcmBuffer))?.trim();
    if (!text) return;
    await this.handleUserText(text);
  }

  public sendUserText(text: string): void {
    const clean = text.trim();
    if (!clean) return;
    void this.enqueueTurn(() => this.handleUserText(clean));
  }

  /** Async helper for deterministic tests awaiting completion of a text turn + chained tools. */
  public submitUserTextAsync(text: string): Promise<void> {
    const clean = text.trim();
    if (!clean) return Promise.resolve();
    return this.enqueueTurn(() => this.handleUserText(clean));
  }

  private trimHistory(): void {
    if (this.history.length <= this.maxHistoryMessages) return;
    this.history = this.history.slice(-this.maxHistoryMessages);
  }

  private buildSystemPrompt(): string {
    if (!this.config) return '';
    return [
      this.config.persona.prompt,
      this.config.instructions,
      ...this.systemNotes,
    ]
      .filter(Boolean)
      .join('\n\n');
  }

  private waitForToolResult(callId: string): Promise<unknown> {
    if (this.listenerCount('tool_call') === 0) {
      return Promise.resolve({
        ok: false,
        error: 'No tool_call listener attached',
      });
    }

    return new Promise<unknown>((resolve) => {
      const timer = setTimeout(() => {
        this.pendingTools.delete(callId);
        resolve({
          ok: false,
          error: `Tool result timed out after ${this.toolResultTimeoutMs}ms`,
        });
      }, this.toolResultTimeoutMs);
      timer.unref();
      this.pendingTools.set(callId, { resolve, timer });
    });
  }

  private async handleUserText(userText: string): Promise<void> {
    if (!this.connected || !this.config || !this.llm) return;
    this.emit('transcript', { role: 'user', text: userText });

    this.history.push({ role: 'user', content: userText });
    this.trimHistory();

    const turnId = `turn_${++this.turnCounter}_${Date.now()}`;
    this.activeTurnId = turnId;

    for (let round = 0; round < this.maxToolRounds; round += 1) {
      if (!this.connected) return;

      const sysPrompt = this.buildSystemPrompt();
      this.systemNotes.length = 0;

      const reply = await this.llm.chat({
        systemPrompt: sysPrompt,
        userText,
        messages: this.history,
        tools: this.config.tools,
      });

      if (!reply.toolCalls?.length) {
        if (reply.text) {
          this.history.push({ role: 'assistant', content: reply.text });
          this.trimHistory();
          this.emit('transcript', { role: 'assistant', text: reply.text });

          if (this.tts) {
            const pcm = await this.tts.synthesize(reply.text);
            const chunkMeta = {
              runId: 'cascaded',
              turnId,
              chunkId: 'chunk_0',
              durationMs: Math.max(20, Math.round((pcm.byteLength / 2 / 24000) * 1000)),
              sampleRate: 24000,
            };
            this.audioRouter?.enqueueDownlinkChunk(chunkMeta, pcm);
            this.emit('audio_chunk', {
              ...chunkMeta,
              pcm,
            });
            this.emit('audio_done', { runId: 'cascaded', turnId });
          }
        }
        return;
      }

      // Record assistant tool_calls message in history
      this.history.push({
        role: 'assistant',
        content: reply.text || null,
        tool_calls: reply.toolCalls.map((tc) => ({
          id: tc.callId,
          type: 'function' as const,
          function: {
            name: tc.name,
            arguments: JSON.stringify(tc.args),
          },
        })),
      });

      // Emit all tool calls and await their receipts from VoiceHubController
      const resultPromises = reply.toolCalls.map((tc) => {
        const waitPromise = this.waitForToolResult(tc.callId);
        this.emit('tool_call', {
          callId: tc.callId,
          name: tc.name,
          args: tc.args,
          rawArgs: JSON.stringify(tc.args),
        });
        return waitPromise.then((output) => ({ tc, output }));
      });

      const resolvedResults = await Promise.all(resultPromises);
      for (const { tc, output } of resolvedResults) {
        this.history.push({
          role: 'tool',
          tool_call_id: tc.callId,
          name: tc.name,
          content:
            typeof output === 'string' ? output : JSON.stringify(output ?? null),
        });
      }
      this.trimHistory();

      // If this was the final allowed round and reply already had text, emit it
      if (round === this.maxToolRounds - 1 && reply.text) {
        this.emit('transcript', { role: 'assistant', text: reply.text });
      }
    }
  }

  public submitToolResult(callId: string, output: unknown): void {
    const waiter = this.pendingTools.get(callId);
    if (waiter) {
      clearTimeout(waiter.timer);
      this.pendingTools.delete(callId);
      waiter.resolve(output);
      return;
    }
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
    const routerFlush = this.audioRouter?.flushPlayback();
    const evt: VoiceBargeInEvent = {
      runId: routerFlush?.runId || 'cascaded',
      turnId: routerFlush?.turnId || this.activeTurnId,
      playedAudioMs: routerFlush?.playedAudioMs ?? 0,
      reason,
    };
    this.emit('barge_in', evt);
    return evt;
  }
}
