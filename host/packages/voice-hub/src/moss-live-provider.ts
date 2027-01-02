import { EventEmitter } from 'node:events';
import WebSocket from 'ws';
import { validateMossTools } from '@luma/contracts';
import {
  ZERO_SILENCE_FRAME_20MS,
  type AudioRouter,
  type DownlinkChunkMeta,
} from './audio-router.js';
import { PlaybackAckController, type AudioContextFrame } from './playback-ack.js';
import type {
  IVoiceSessionProvider,
  VoiceBargeInEvent,
  VoiceSessionConfig,
  VoiceSessionEvents,
  VoiceSessionInfo,
} from './provider.js';

export const MOSS_PRIMARY_ENDPOINT = 'wss://api.moss.cn/v1/realtime?model=moss-live-1.1';
export const MOSS_FALLBACK_ENDPOINT = 'wss://api.mosi.cn/v1/realtime?model=moss-live-1.1';
export const DEFAULT_MOSS_VOICE_NAME = '6c3152b1-1d4f-4e49-ade3-09f447712fec'; // 暖暖

export interface MossLiveVoiceProviderOptions {
  apiKey: string;
  endpoints?: readonly string[];
  outputSampleRate?: 16000 | 24000;
  deliveryLeadMs?: number;
  voiceName?: string;
  handshakeTimeoutMs?: number;
  pingIntervalMs?: number;
  uplinkIntervalMs?: number;
  /** Rotate WS session before the 60-minute server cap (default 55 minutes). */
  rotateAfterMs?: number;
  /** Auto-send playback.chunk.completed immediately on receipt (for headless smoke tests). */
  autoAckChunks?: boolean;
  /** Optional AudioRouter to drive 20ms uplink and flush downlink on response.audio.stop. */
  audioRouter?: AudioRouter;
  /** Bound size of the call_id deduplication set. */
  maxSeenCallIds?: number;
}

interface MossEnvelope {
  action?: string;
  data?: Record<string, unknown>;
  error?: string;
  [key: string]: unknown;
}

export class MossLiveVoiceProvider extends EventEmitter implements IVoiceSessionProvider {
  public readonly kind = 'moss-live' as const;

  private readonly apiKey: string;
  private readonly endpoints: readonly string[];
  private readonly outputSampleRate: 16000 | 24000;
  private readonly deliveryLeadMs: number;
  private readonly defaultVoiceName: string;
  private readonly handshakeTimeoutMs: number;
  private readonly pingIntervalMs: number;
  private readonly uplinkIntervalMs: number;
  private readonly rotateAfterMs: number;
  private readonly autoAckChunks: boolean;
  private readonly audioRouter?: AudioRouter;
  private readonly maxSeenCallIds: number;

  private ws: WebSocket | null = null;
  private connected = false;
  private closing = false;
  private info: VoiceSessionInfo | null = null;
  private lastConfig: VoiceSessionConfig | null = null;
  private lastSessionId: string | null = null;

  private readonly ackController: PlaybackAckController;
  private readonly seenCallIds: string[] = [];
  private readonly seenCallIdSet = new Set<string>();
  private readonly pendingToolCallOutputs = new Set<string>();
  private readonly systemNotifications: string[] = [];
  private readonly lastUserTranscriptByTurn = new Map<string, string>();
  private readonly latestAssistantTextByRun = new Map<string, string>();
  private readonly emittedAssistantRuns = new Set<string>();
  private lastActiveRunId = '';
  private lastActiveTurnId = '1';
  private readonly actionWaiters = new Map<
    string,
    Array<{ resolve: (msg: MossEnvelope) => void; reject: (err: Error) => void; timer: NodeJS.Timeout }>
  >();

  private uplinkTimer: NodeJS.Timeout | null = null;
  private nextUplinkAt = 0;
  private pingTimer: NodeJS.Timeout | null = null;
  private rotateTimer: NodeJS.Timeout | null = null;
  private rotating = false;
  private activeRotation: Promise<VoiceSessionInfo | null> | null = null;
  private readonly onRouterChunkPlayed?: (meta: DownlinkChunkMeta) => void;

  constructor(opts: MossLiveVoiceProviderOptions) {
    super();
    if (!opts.apiKey || !opts.apiKey.trim()) {
      throw new Error('MossLiveVoiceProvider requires a non-empty apiKey');
    }
    this.apiKey = opts.apiKey.trim();
    this.endpoints = opts.endpoints?.length
      ? [...opts.endpoints]
      : [MOSS_PRIMARY_ENDPOINT, MOSS_FALLBACK_ENDPOINT];
    this.outputSampleRate = opts.outputSampleRate ?? 24000;
    this.deliveryLeadMs = opts.deliveryLeadMs ?? 1200;
    this.defaultVoiceName = opts.voiceName ?? DEFAULT_MOSS_VOICE_NAME;
    this.handshakeTimeoutMs = opts.handshakeTimeoutMs ?? 10000;
    this.pingIntervalMs = opts.pingIntervalMs ?? 15000;
    this.uplinkIntervalMs = opts.uplinkIntervalMs ?? 20;
    this.rotateAfterMs = opts.rotateAfterMs ?? 55 * 60 * 1000;
    this.autoAckChunks = opts.autoAckChunks ?? false;
    this.audioRouter = opts.audioRouter;
    this.maxSeenCallIds = opts.maxSeenCallIds ?? 512;

    this.ackController = new PlaybackAckController((pkt) => {
      this.sendJson(pkt);
    }, this.outputSampleRate);

    if (this.audioRouter && !this.autoAckChunks) {
      this.onRouterChunkPlayed = (meta: DownlinkChunkMeta) => {
        if (this.connected && !this.closing) {
          this.reportChunkPlaybackCompleted(meta.runId, meta.turnId, meta.chunkId, meta.durationMs);
        }
      };
      this.audioRouter.on('chunk_played', this.onRouterChunkPlayed);
    }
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
    validateMossTools(config.tools);
    this.lastConfig = config;
    this.closing = false;

    let lastError: Error | null = null;
    for (const endpoint of this.endpoints) {
      try {
        const info = await this.connectToEndpoint(endpoint, config, config.sessionId ?? null);
        this.info = info;
        this.lastSessionId = info.sessionId;
        this.connected = true;
        this.startBackgroundLoops();
        this.emit('ready', info);
        return info;
      } catch (err) {
        lastError = err instanceof Error ? err : new Error(String(err));
        this.teardownSocketOnly();
      }
    }

    throw lastError ?? new Error('Failed to connect to any MOSS-Live endpoint');
  }

  private async connectToEndpoint(
    endpoint: string,
    config: VoiceSessionConfig,
    resumeSessionId: string | null,
  ): Promise<VoiceSessionInfo> {
    const startMs = performance.now();

    // Step 1: WebSocket Upgrade — auth strictly via Authorization HTTP header.
    const ws = new WebSocket(endpoint, {
      headers: {
        Authorization: `Bearer ${this.apiKey}`,
      },
      handshakeTimeout: this.handshakeTimeoutMs,
    });
    this.ws = ws;

    await new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => {
        ws.terminate();
        reject(new Error(`WebSocket connect timeout for ${endpoint}`));
      }, this.handshakeTimeoutMs);

      ws.once('open', () => {
        clearTimeout(timer);
        resolve();
      });
      ws.once('error', (err) => {
        clearTimeout(timer);
        reject(err instanceof Error ? err : new Error(String(err)));
      });
      ws.once('unexpected-response', (_req, res) => {
        clearTimeout(timer);
        reject(new Error(`Unexpected HTTP status ${res.statusCode} connecting to ${endpoint}`));
      });
    });

    ws.on('message', (data, isBinary) => {
      if (this.ws !== ws) return;
      this.handleIncoming(data, isBinary);
    });
    ws.on('error', (err) => {
      if (this.ws !== ws) return;
      if (!this.closing && !this.rotating) {
        this.emit('error', err instanceof Error ? err : new Error(String(err)));
      }
    });
    ws.on('close', (_code, reasonBuf) => {
      if (this.ws !== ws) return;
      this.rejectAllWaiters(new Error('WebSocket closed'));
      if (!this.rotating) {
        const wasConnected = this.connected;
        this.stopBackgroundLoops();
        this.connected = false;
        if (wasConnected || !this.closing) {
          this.emit('closed', reasonBuf?.toString('utf8') || undefined);
        }
      }
    });

    // Step 2: attach_session MUST be the very first frame.
    const attachedPromise = this.waitForAction('session_attached');
    this.sendJson({
      action: 'attach_session',
      session_id: resumeSessionId,
      memory_scope: 'session',
      delegation: { type: 'none' },
    });
    const attached = await attachedPromise;
    const attachedData = attached.data ?? {};
    const sessionId = String(attachedData.session_id ?? resumeSessionId ?? '');
    const modelId = String(attachedData.actual_model_id ?? 'moss-live-1.1');

    // Step 3: media.configure (playback: "client") -> media.output.configure.
    const configuredPromise = this.waitForAction('media.configured');
    this.sendJson({
      action: 'media.configure',
      output_audio: {
        format: 'pcm16',
        sample_rate: this.outputSampleRate,
      },
      playback: 'client',
    });
    const configured = await configuredPromise;
    const cfgError = String(configured.data?.error ?? configured.error ?? '');
    if (cfgError) {
      throw new Error(`media.configure failed: ${cfgError}`);
    }
    this.sendJson({
      action: 'media.output.configure',
      delivery_lead_ms: this.deliveryLeadMs,
    });

    // Step 4: change_voice.
    this.sendJson({
      action: 'change_voice',
      voice_name: config.voiceName ?? this.defaultVoiceName,
    });

    // Step 5: client_context.update.
    this.sendJson({
      action: 'client_context.update',
      context: {
        time_zone: config.timeZone ?? 'Asia/Shanghai',
      },
    });

    // Step 6: session.update (reply_language MUST be "zh", never "zh-CN").
    const replyLang = (config.replyLanguage ?? 'zh').toLowerCase() === 'zh-cn'
      ? 'zh'
      : (config.replyLanguage ?? 'zh');
    const updatedPromise = this.waitForAction('session.updated');
    this.sendJson({
      action: 'session.update',
      session: {
        reply_language: replyLang,
        persona: config.persona,
        instructions: config.instructions,
        idle_timeout_s: config.idleTimeoutS ?? 180,
        wake_policy: { type: 'speech' },
        tools: config.tools,
      },
    });
    const updated = await updatedPromise;
    const updError = String(updated.data?.error ?? updated.error ?? '');
    if (updError) {
      throw new Error(`session.update failed: ${updError}`);
    }

    // Step 7: enable microphone.
    this.sendJson({ action: 'mic_state', enabled: true });

    return {
      provider: 'moss-live',
      sessionId,
      modelId,
      handshakeMs: Math.round((performance.now() - startMs) * 10) / 10,
      endpoint,
    };
  }

  private startBackgroundLoops(): void {
    this.stopBackgroundLoops();

    // Drift-compensated 20ms uplink frame pacer (always sends 640B S16LE, silence when idle).
    // Uses a bounded catch-up loop so Windows ~15.6ms timer quantum never falls behind 50Hz ALSA.
    this.nextUplinkAt = performance.now() + this.uplinkIntervalMs;
    const tickUplink = () => {
      if (!this.connected || this.closing || !this.ws || this.ws.readyState !== WebSocket.OPEN) {
        return;
      }
      const now = performance.now();
      let steps = 0;
      do {
        const frame = this.audioRouter ? this.audioRouter.readUplinkFrame20ms() : ZERO_SILENCE_FRAME_20MS;
        this.sendUplinkPcm20ms(frame);
        this.nextUplinkAt += this.uplinkIntervalMs;
        steps += 1;
      } while (this.nextUplinkAt <= now && steps < 4);

      if (now - this.nextUplinkAt > this.uplinkIntervalMs * 4) {
        this.nextUplinkAt = now + this.uplinkIntervalMs;
      }
      const delay = Math.max(2, this.nextUplinkAt - performance.now());
      this.uplinkTimer = setTimeout(tickUplink, delay);
      this.uplinkTimer.unref?.();
    };
    this.uplinkTimer = setTimeout(tickUplink, this.uplinkIntervalMs);
    this.uplinkTimer.unref?.();

    // 15s keepalive ping.
    this.pingTimer = setInterval(() => {
      if (this.connected && this.ws?.readyState === WebSocket.OPEN) {
        this.sendJson({ action: 'ping', timestamp: Date.now() });
      }
    }, this.pingIntervalMs);
    this.pingTimer.unref?.();

    // Graceful session rotation before 60-minute cap.
    if (this.rotateAfterMs > 0) {
      this.rotateTimer = setTimeout(() => {
        this.activeRotation = this.rotateSession().finally(() => {
          this.activeRotation = null;
        });
      }, this.rotateAfterMs);
      this.rotateTimer.unref?.();
    }
  }

  private stopBackgroundLoops(): void {
    if (this.uplinkTimer) {
      clearTimeout(this.uplinkTimer);
      this.uplinkTimer = null;
    }
    if (this.pingTimer) {
      clearInterval(this.pingTimer);
      this.pingTimer = null;
    }
    if (this.rotateTimer) {
      clearTimeout(this.rotateTimer);
      this.rotateTimer = null;
    }
  }

  public async rotateSession(): Promise<VoiceSessionInfo | null> {
    if (!this.lastConfig || this.closing || this.rotating) return null;
    this.rotating = true;
    const prevWs = this.ws;
    const resumeId = this.lastSessionId;
    try {
      this.stopBackgroundLoops();
      this.ackController.reset();
      if (prevWs) {
        prevWs.removeAllListeners();
        prevWs.on('error', () => {});
        if (prevWs.readyState === WebSocket.OPEN) {
          prevWs.send(JSON.stringify({ action: 'session.close' }));
          prevWs.close();
        } else if (prevWs.readyState === WebSocket.CONNECTING) {
          prevWs.terminate();
        }
      }
      this.ws = null;
      const nextInfo = await this.connectToEndpoint(
        this.info?.endpoint ?? this.endpoints[0],
        this.lastConfig,
        resumeId,
      );
      this.info = nextInfo;
      this.lastSessionId = nextInfo.sessionId;
      this.connected = true;
      this.rotating = false;
      this.startBackgroundLoops();
      this.emit('rotated', nextInfo);
      return nextInfo;
    } catch (err) {
      this.rotating = false;
      this.connected = false;
      this.emit('error', err instanceof Error ? err : new Error(String(err)));
      return null;
    }
  }

  public sendUplinkPcm20ms(frame640: Uint8Array): void {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    if (frame640.byteLength === 640) {
      this.ws.send(frame640, { binary: true });
      return;
    }
    const normalized = new Uint8Array(640);
    normalized.set(frame640.subarray(0, 640));
    this.ws.send(normalized, { binary: true });
  }

  public reportChunkPlaybackCompleted(
    runId: string,
    turnId: string,
    chunkId: string,
    durationMs: number,
  ): void {
    this.ackController.onChunkCompleted(runId, turnId, chunkId, durationMs);
  }

  public submitToolResult(callId: string, output: unknown): void {
    const serialized = typeof output === 'string' ? output : JSON.stringify(output);
    if (callId) {
      this.pendingToolCallOutputs.add(callId);
      if (this.pendingToolCallOutputs.size > this.maxSeenCallIds) {
        const first = this.pendingToolCallOutputs.values().next().value;
        if (first !== undefined) this.pendingToolCallOutputs.delete(first);
      }
    }
    this.sendJson({
      action: 'conversation.item.create',
      item: {
        type: 'function_call_output',
        call_id: callId,
        output: serialized,
      },
    });
  }

  public injectSystemNotification(text: string): void {
    const trimmed = text.trim();
    if (!trimmed) return;
    this.systemNotifications.push(trimmed);
    if (this.systemNotifications.length > 6) {
      this.systemNotifications.shift();
    }
    const baseInstructions = this.lastConfig?.instructions ?? '';
    const mergedInstructions = [
      baseInstructions,
      '',
      '【后台编排器实时状态通知】',
      ...this.systemNotifications.map((n, idx) => `${idx + 1}. ${n}`),
    ]
      .join('\n')
      .slice(0, 15500);

    const replyLang =
      (this.lastConfig?.replyLanguage ?? 'zh').toLowerCase() === 'zh-cn'
        ? 'zh'
        : (this.lastConfig?.replyLanguage ?? 'zh');

    this.sendJson({
      action: 'session.update',
      session: {
        reply_language: replyLang,
        persona: this.lastConfig?.persona,
        instructions: mergedInstructions,
        idle_timeout_s: this.lastConfig?.idleTimeoutS ?? 180,
        wake_policy: { type: 'speech' },
        tools: this.lastConfig?.tools,
      },
    });
  }

  public injectImageJpeg(base64Jpeg: string, caption?: string): void {
    const cleaned = base64Jpeg.replace(/^data:image\/jpeg;base64,/i, '');
    const content: Array<Record<string, unknown>> = [
      {
        type: 'input_image',
        image_url: `data:image/jpeg;base64,${cleaned}`,
      },
    ];
    if (caption) {
      content.push({ type: 'input_text', text: caption });
    }
    this.sendJson({
      action: 'conversation.item.create',
      item: {
        type: 'message',
        role: 'user',
        content,
      },
    });
  }

  public sendUserText(text: string): void {
    this.sendJson({
      action: 'conversation.item.create',
      item: {
        type: 'message',
        role: 'user',
        content: [{ type: 'input_text', text }],
      },
    });
  }

  public flushPlayback(
    reason = 'barge_in',
    serverRunId?: string,
    serverTurnId?: string,
  ): VoiceBargeInEvent | null {
    const flushed = this.audioRouter?.flushPlayback();
    const resolvedRunId = serverRunId || flushed?.runId || this.lastActiveRunId || undefined;
    const resolvedTurnId = serverTurnId || flushed?.turnId || this.lastActiveTurnId || undefined;
    const acked = this.ackController.onPlaybackStopped(
      resolvedRunId,
      resolvedTurnId,
      flushed?.playedAudioMs,
      reason,
    );
    const evt: VoiceBargeInEvent = {
      runId: acked.runId,
      turnId: acked.turnId,
      playedAudioMs: acked.playedAudioMs,
      reason,
    };
    this.emit('barge_in', evt);
    return evt;
  }

  public async disconnect(): Promise<void> {
    if (this.closing) return;
    this.closing = true;
    this.stopBackgroundLoops();
    this.connected = false;
    if (this.audioRouter && this.onRouterChunkPlayed) {
      this.audioRouter.off('chunk_played', this.onRouterChunkPlayed);
    }

    if (this.activeRotation) {
      await this.activeRotation.catch(() => null);
    }

    const ws = this.ws;
    if (ws && ws.readyState === WebSocket.OPEN) {
      const closedPromise = this.waitForAction('session.closed', 1500).catch(() => null);
      this.sendJson({ action: 'session.close' });
      await closedPromise;
      ws.close();
    }
    this.teardownSocketOnly();
    this.ackController.reset();
    this.pendingToolCallOutputs.clear();
    this.systemNotifications.length = 0;
    this.lastUserTranscriptByTurn.clear();
    this.latestAssistantTextByRun.clear();
    this.emittedAssistantRuns.clear();
  }

  private teardownSocketOnly(): void {
    this.rejectAllWaiters(new Error('Connection torn down'));
    if (this.ws) {
      const ws = this.ws;
      this.ws = null;
      try {
        ws.removeAllListeners();
        // Swallow asynchronous close/abort errors so teardown never throws uncaughtException.
        ws.on('error', () => {});
        if (ws.readyState === WebSocket.OPEN) {
          ws.close();
        } else if (ws.readyState === WebSocket.CONNECTING) {
          ws.terminate();
        }
      } catch {
        // Ignore close errors during cleanup.
      }
    }
  }

  private sendJson(payload: object): void {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify(payload));
  }

  private waitForAction(action: string, timeoutMs = this.handshakeTimeoutMs): Promise<MossEnvelope> {
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this.removeWaiter(action, entry);
        reject(new Error(`Timed out waiting for "${action}" after ${timeoutMs}ms`));
      }, timeoutMs);
      const entry = { resolve, reject, timer };
      const list = this.actionWaiters.get(action) ?? [];
      list.push(entry);
      this.actionWaiters.set(action, list);
    });
  }

  private removeWaiter(
    action: string,
    target: { resolve: (msg: MossEnvelope) => void; reject: (err: Error) => void; timer: NodeJS.Timeout },
  ): void {
    const list = this.actionWaiters.get(action);
    if (!list) return;
    const idx = list.indexOf(target);
    if (idx !== -1) list.splice(idx, 1);
    if (list.length === 0) this.actionWaiters.delete(action);
  }

  private resolveWaiters(action: string, msg: MossEnvelope): void {
    const list = this.actionWaiters.get(action);
    if (!list?.length) return;
    this.actionWaiters.delete(action);
    for (const waiter of list) {
      clearTimeout(waiter.timer);
      waiter.resolve(msg);
    }
  }

  private rejectAllWaiters(err: Error): void {
    for (const [, list] of this.actionWaiters.entries()) {
      for (const waiter of list) {
        clearTimeout(waiter.timer);
        waiter.reject(err);
      }
    }
    this.actionWaiters.clear();
  }

  private recordCallId(callId: string): boolean {
    if (!callId) return true;
    if (this.seenCallIdSet.has(callId)) return false;
    this.seenCallIdSet.add(callId);
    this.seenCallIds.push(callId);
    if (this.seenCallIds.length > this.maxSeenCallIds) {
      const oldest = this.seenCallIds.shift();
      if (oldest) this.seenCallIdSet.delete(oldest);
    }
    return true;
  }

  private handleIncoming(data: WebSocket.RawData, isBinary: boolean): void {
    if (isBinary) {
      const pcm = Buffer.isBuffer(data)
        ? new Uint8Array(data.buffer, data.byteOffset, data.byteLength)
        : Array.isArray(data)
          ? new Uint8Array(Buffer.concat(data))
          : new Uint8Array(data);
      const meta = this.ackController.consumeNextContext(pcm.byteLength);
      this.audioRouter?.enqueueDownlinkChunk(meta, pcm);
      this.emit('audio_chunk', { ...meta, pcm });
      if (this.autoAckChunks) {
        this.reportChunkPlaybackCompleted(meta.runId, meta.turnId, meta.chunkId, meta.durationMs);
      }
      return;
    }

    let msg: MossEnvelope;
    try {
      const text = typeof data === 'string' ? data : data.toString('utf8');
      msg = JSON.parse(text) as MossEnvelope;
    } catch {
      return;
    }

    const action = typeof msg.action === 'string' ? msg.action : '';
    if (action) {
      this.resolveWaiters(action, msg);
    }

    switch (action) {
      case 'response.created':
      case 'response.audio.started': {
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        if (payload.run_id) this.lastActiveRunId = String(payload.run_id);
        if (payload.turn_id) this.lastActiveTurnId = String(payload.turn_id);
        break;
      }

      case 'input.speech.started':
        // CRITICAL: UI waveform indicator ONLY — NEVER flush playback here!
        this.emit('speech_started');
        break;

      case 'response.audio.context': {
        const payload = (msg.data ?? msg) as unknown as AudioContextFrame;
        if (payload.run_id && payload.turn_id && payload.chunk_id) {
          this.lastActiveRunId = String(payload.run_id);
          this.lastActiveTurnId = String(payload.turn_id);
          this.ackController.onAudioContext({
            run_id: String(payload.run_id),
            turn_id: String(payload.turn_id),
            chunk_id: String(payload.chunk_id),
            duration_ms: Number(payload.duration_ms ?? 0),
            sample_rate: this.outputSampleRate,
          });
        }
        break;
      }

      case 'response.audio.done': {
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        const runId = String(payload.run_id ?? this.lastActiveRunId);
        const turnId = String(payload.turn_id ?? this.lastActiveTurnId);
        this.ackController.onAudioDone(runId, turnId);
        this.emit('audio_done', { runId, turnId });
        break;
      }

      case 'response.done': {
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        const resp = (payload.response ?? {}) as Record<string, unknown>;
        const runId = String(resp.id ?? payload.run_id ?? this.lastActiveRunId);
        const turnId = String(payload.turn_id ?? this.lastActiveTurnId);

        const finalOutText = this.latestAssistantTextByRun.get(runId);
        if (finalOutText && !this.emittedAssistantRuns.has(runId)) {
          this.emittedAssistantRuns.add(runId);
          this.emit('transcript', { role: 'assistant', text: finalOutText });
        }

        // Inspect response.output for any function_call entries not yet emitted.
        if (Array.isArray(resp.output)) {
          for (const entry of resp.output) {
            if (entry && typeof entry === 'object') {
              const fc = entry as Record<string, unknown>;
              if (fc.type === 'function_call') {
                this.emitFunctionCallPayload(fc);
              }
            }
          }
        }

        // MOSS-Live production gateway terminates audio turns with `response.done`
        // rather than `response.audio.done`; mark finished so `playback.completed` drains!
        if (runId) {
          this.ackController.onAudioDone(runId, turnId);
          this.emit('audio_done', { runId, turnId });
        }
        break;
      }

      case 'conversation.item.created': {
        // Official MOSS-Live tool-continuation contract (per PublicSession):
        // once `function_call_output` item creation is acknowledged, trigger `response.create`
        // scoped to `call_ids: [call_id]` so the model speaks/chains the next tool call.
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        const item = (payload.item ?? {}) as Record<string, unknown>;
        const callId = typeof item.call_id === 'string' ? item.call_id : '';
        if (callId && this.pendingToolCallOutputs.has(callId)) {
          this.pendingToolCallOutputs.delete(callId);
          this.sendJson({
            action: 'response.create',
            response: { call_ids: [callId] },
          });
        }
        break;
      }

      case 'response.audio.stop': {
        // Semantic barge-in confirmed by server — flush playback immediately (< 20ms)
        // and ALWAYS pass server run_id/turn_id so `playback.stopped` never drops when chunk 1 hasn't arrived yet!
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        const stopRunId = payload.run_id ? String(payload.run_id) : undefined;
        const stopTurnId = payload.turn_id ? String(payload.turn_id) : undefined;
        const stopReason = typeof payload.reason === 'string' && payload.reason ? payload.reason : 'barge_in';
        this.flushPlayback(stopReason, stopRunId, stopTurnId);
        break;
      }

      case 'response.function_call_arguments.done': {
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        this.emitFunctionCallPayload(payload);
        break;
      }

      case 'input.transcript.done':
      case 'input.transcript.revised': {
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        const text = String(payload.text ?? payload.transcript ?? '').trim();
        const turnKey = String(payload.turn ?? payload.turn_id ?? '');
        if (text) {
          if (turnKey && this.lastUserTranscriptByTurn.get(turnKey) === text) {
            break;
          }
          if (turnKey) {
            this.lastUserTranscriptByTurn.set(turnKey, text);
          }
          this.emit('transcript', { role: 'user', text });
        }
        break;
      }

      case 'output.transcript.updated': {
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        const runId = String(payload.run_id ?? this.lastActiveRunId ?? 'current');
        const text = String(payload.text ?? '');
        if (text) {
          this.latestAssistantTextByRun.set(runId, text);
        }
        break;
      }

      case 'output.transcript.done': {
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        const runId = String(payload.run_id ?? this.lastActiveRunId ?? 'current');
        const text = String(payload.text ?? this.latestAssistantTextByRun.get(runId) ?? '').trim();
        if (text && !this.emittedAssistantRuns.has(runId)) {
          this.emittedAssistantRuns.add(runId);
          this.emit('transcript', { role: 'assistant', text });
        }
        break;
      }

      case 'conversation.item.transcript':
      case 'response.text.done':
      case 'input.transcript': {
        const payload = (msg.data ?? msg) as Record<string, unknown>;
        const text = String(payload.text ?? payload.transcript ?? '');
        if (text) {
          const role =
            action === 'input.transcript' || payload.role === 'user' ? 'user' : 'assistant';
          this.emit('transcript', { role, text });
        }
        break;
      }

      case 'error': {
        const errObj = (msg.data?.error ?? msg.data ?? msg) as Record<string, unknown>;
        const errMsg = String(errObj.message ?? msg.error ?? 'Unknown MOSS-Live error');
        this.emit('error', new Error(errMsg));
        break;
      }

      default:
        break;
    }
  }

  private emitFunctionCallPayload(payload: Record<string, unknown>): void {
    const callId = String(payload.call_id ?? '');
    if (!this.recordCallId(callId)) return;

    const name = String(payload.name ?? '');
    const rawArgs =
      typeof payload.arguments === 'string'
        ? payload.arguments
        : JSON.stringify(payload.arguments ?? {});
    let args: Record<string, unknown> = {};
    try {
      const parsed = JSON.parse(rawArgs);
      if (parsed && typeof parsed === 'object') {
        args = parsed as Record<string, unknown>;
      }
    } catch {
      args = {};
    }
    this.emit('tool_call', { callId, name, args, rawArgs });
  }
}
