import { EventEmitter } from 'node:events';
import type http from 'node:http';
import type { Duplex } from 'node:stream';
import { WebSocketServer, WebSocket as WsSocket, type WebSocket } from 'ws';
import {
  UPLINK_FRAME_BYTES_20MS,
  UPLINK_SAMPLE_RATE,
  type DownlinkChunkMeta,
  type IAudioSink,
  type IAudioSource,
} from '../audio-router.js';
import { downsamplePcm16Mono } from '../pcm-resampler.js';

export interface BrowserHeadsetAudioStats {
  muted: boolean;
  activeClients: number;
  packetsReceived: number;
  framesEnqueued: number;
  framesRead: number;
  mutedDroppedPackets: number;
  invalidPackets: number;
  overflowDroppedFrames: number;
  silentDownlinkChunksConsumed: number;
}

export interface BrowserHeadsetAudioEndpointOptions {
  /** Strictly muted by default (`true`) to guarantee zero unintended mic capture or noise. */
  initialMuted?: boolean;
  /** Maximum queued 20ms (640B) uplink frames before dropping oldest (default: `50` = 1.0s). */
  maxQueuedFrames?: number;
  /** Maximum binary WS frame byte length accepted (default: `16384` bytes). */
  maxPacketBytes?: number;
  /** Allow automatic anti-aliased resampling from 24kHz/44.1kHz/48kHz to 16kHz (default: `true`). */
  allowAutoResample?: boolean;
  /** Optional standalone port if hosting its own WebSocketServer. */
  port?: number;
  host?: string;
  path?: string;
}

interface ClientAudioFormat {
  sampleRate: number;
  channels: number;
}

const SUPPORTED_RESAMPLE_RATES = new Set<number>([16000, 24000, 32000, 44100, 48000]);

/**
 * Zero-native-driver WebSocket `16kHz` mono S16LE headset/lavalier audio endpoint (`stage-headset`).
 *
 * Design & Silent-Night guarantees:
 *   - `muted = true` by default: drops incoming PCM and outputs `null` (silence) until explicitly unmuted.
 *   - Downlink `writeChunk` acts as a 0 dB silent null sink (never triggers speaker or WebAudio autoplay).
 *   - Validates sample rate, channel count (`1`), and S16LE even-byte frame alignment, re-framing arbitrary
 *     valid PCM chunks into exact `640`-byte (`20ms @ 16kHz`) uplink frames.
 *   - Flushes residual partial/queued bytes on `onDeactivated()` so runtime mode switches never leak stale audio.
 */
export class BrowserHeadsetAudioEndpoint
  extends EventEmitter
  implements IAudioSource, IAudioSink
{
  private muted: boolean;
  private activeInRouter = true;
  private readonly maxQueuedFrames: number;
  private readonly maxPacketBytes: number;
  private readonly allowAutoResample: boolean;
  private readonly host: string;
  private readonly port: number;
  public readonly wsPath: string;

  private wss: WebSocketServer | null = null;
  private ownsHttpListening = false;
  private readonly clients = new Map<WebSocket, ClientAudioFormat>();
  private readonly frameQueue: Uint8Array[] = [];
  private residualBytes = new Uint8Array(0);

  private packetsReceived = 0;
  private framesEnqueued = 0;
  private framesRead = 0;
  private mutedDroppedPackets = 0;
  private invalidPackets = 0;
  private overflowDroppedFrames = 0;
  private silentDownlinkChunksConsumed = 0;

  constructor(opts: BrowserHeadsetAudioEndpointOptions = {}) {
    super();
    this.muted = opts.initialMuted ?? true;
    this.maxQueuedFrames = Math.max(4, opts.maxQueuedFrames ?? 50);
    this.maxPacketBytes = Math.max(UPLINK_FRAME_BYTES_20MS, opts.maxPacketBytes ?? 16384);
    this.allowAutoResample = opts.allowAutoResample ?? true;
    this.host = opts.host ?? '127.0.0.1';
    this.port = opts.port ?? 0;
    this.wsPath = opts.path ?? '/ws/headset-audio';
  }

  public get isMuted(): boolean {
    return this.muted;
  }

  public setMuted(nextMuted: boolean): void {
    const changed = this.muted !== nextMuted;
    this.muted = nextMuted;
    if (nextMuted) {
      this.flushUplinkBuffer();
    }
    if (changed) {
      this.emit('mute_changed', this.muted);
      this.broadcastJson({
        type: 'headset.state',
        muted: this.muted,
        sampleRate: UPLINK_SAMPLE_RATE,
        channels: 1,
      });
    }
  }

  public flushUplinkBuffer(): void {
    this.frameQueue.length = 0;
    this.residualBytes = new Uint8Array(0);
  }

  public onActivated(): void {
    this.activeInRouter = true;
    this.flushUplinkBuffer();
  }

  public onDeactivated(): void {
    this.activeInRouter = false;
    this.flushUplinkBuffer();
  }

  public stats(): BrowserHeadsetAudioStats {
    return {
      muted: this.muted,
      activeClients: this.clients.size,
      packetsReceived: this.packetsReceived,
      framesEnqueued: this.framesEnqueued,
      framesRead: this.framesRead,
      mutedDroppedPackets: this.mutedDroppedPackets,
      invalidPackets: this.invalidPackets,
      overflowDroppedFrames: this.overflowDroppedFrames,
      silentDownlinkChunksConsumed: this.silentDownlinkChunksConsumed,
    };
  }

  /**
   * Starts a standalone WebSocket server for headless/browser headset clients.
   */
  public async startStandaloneServer(): Promise<{ wsUrl: string; port: number }> {
    if (this.wss) {
      const addr = this.wss.address() as { port: number };
      return {
        wsUrl: `ws://${this.host}:${addr.port}${this.wsPath}`,
        port: addr.port,
      };
    }

    const wss = new WebSocketServer({
      host: this.host,
      port: this.port,
      path: this.wsPath,
    });
    this.wss = wss;
    this.ownsHttpListening = true;

    await new Promise<void>((resolve, reject) => {
      wss.once('listening', () => resolve());
      wss.once('error', reject);
    });

    wss.on('connection', (ws) => this.attachSocket(ws));
    const addr = wss.address() as { port: number };
    return {
      wsUrl: `ws://${this.host}:${addr.port}${this.wsPath}`,
      port: addr.port,
    };
  }

  /**
   * Creates a `noServer` WebSocketServer handler so an existing `http.Server` (such as `StageConsoleServer`)
   * can forward HTTP `upgrade` requests matching `wsPath` onto this endpoint.
   */
  public handleUpgrade(req: http.IncomingMessage, socket: Duplex, head: Buffer): void {
    if (!this.wss) {
      this.wss = new WebSocketServer({ noServer: true });
      this.ownsHttpListening = false;
      this.wss.on('connection', (ws) => this.attachSocket(ws));
    }
    this.wss.handleUpgrade(req, socket, head, (ws) => {
      this.wss?.emit('connection', ws, req);
    });
  }

  public attachSocket(ws: WebSocket): void {
    this.clients.set(ws, { sampleRate: UPLINK_SAMPLE_RATE, channels: 1 });
    this.sendJson(ws, {
      type: 'headset.ready',
      muted: this.muted,
      expectedSampleRate: UPLINK_SAMPLE_RATE,
      channels: 1,
      frameBytes20ms: UPLINK_FRAME_BYTES_20MS,
    });

    ws.on('message', (data, isBinary) => {
      if (isBinary) {
        const bytes = Buffer.isBuffer(data)
          ? new Uint8Array(data.buffer, data.byteOffset, data.byteLength)
          : Array.isArray(data)
            ? new Uint8Array(Buffer.concat(data))
            : new Uint8Array(data);
        this.handleBinaryPcm(ws, bytes);
      } else {
        const text = typeof data === 'string' ? data : data.toString('utf8');
        this.handleControlJson(ws, text);
      }
    });

    ws.on('close', () => {
      this.clients.delete(ws);
      if (this.clients.size === 0) {
        this.flushUplinkBuffer();
      }
    });

    ws.on('error', () => {
      this.clients.delete(ws);
    });
  }

  private handleControlJson(ws: WebSocket, rawText: string): void {
    let msg: Record<string, unknown>;
    try {
      msg = JSON.parse(rawText) as Record<string, unknown>;
    } catch {
      this.invalidPackets += 1;
      this.sendJson(ws, {
        type: 'headset.error',
        code: 'INVALID_JSON',
        message: 'Control message must be valid JSON',
      });
      return;
    }

    if (msg.type === 'headset.mute' && typeof msg.muted === 'boolean') {
      this.setMuted(msg.muted);
      return;
    }

    if (msg.type === 'headset.config') {
      const sr = Number(msg.sampleRate ?? UPLINK_SAMPLE_RATE);
      const ch = Number(msg.channels ?? 1);
      const srAllowed =
        sr === UPLINK_SAMPLE_RATE ||
        (this.allowAutoResample && SUPPORTED_RESAMPLE_RATES.has(sr));
      if (!Number.isInteger(sr) || !srAllowed || ch !== 1) {
        this.invalidPackets += 1;
        this.sendJson(ws, {
          type: 'headset.error',
          code: 'INVALID_AUDIO_FORMAT',
          message: `Unsupported headset audio format (sampleRate=${String(msg.sampleRate)}, channels=${String(msg.channels)}); expected 16000Hz (or resamplable 24k/44.1k/48k) mono S16LE`,
        });
        return;
      }
      this.clients.set(ws, { sampleRate: sr, channels: 1 });
      this.sendJson(ws, {
        type: 'headset.configured',
        sampleRate: sr,
        targetSampleRate: UPLINK_SAMPLE_RATE,
        channels: 1,
        muted: this.muted,
      });
    }
  }

  private handleBinaryPcm(ws: WebSocket, bytes: Uint8Array): void {
    this.packetsReceived += 1;

    // Validate non-empty, bounded size, and 16-bit S16LE even byte alignment
    if (
      bytes.byteLength === 0 ||
      bytes.byteLength > this.maxPacketBytes ||
      bytes.byteLength % 2 !== 0
    ) {
      this.invalidPackets += 1;
      this.sendJson(ws, {
        type: 'headset.error',
        code: 'INVALID_FRAME_LENGTH',
        message: `Invalid PCM16 byteLength=${bytes.byteLength} (must be even and in [2..${this.maxPacketBytes}])`,
      });
      return;
    }

    if (this.muted || !this.activeInRouter) {
      this.mutedDroppedPackets += 1;
      return;
    }

    const fmt = this.clients.get(ws) ?? { sampleRate: UPLINK_SAMPLE_RATE, channels: 1 };
    const pcm16k =
      fmt.sampleRate === UPLINK_SAMPLE_RATE
        ? bytes
        : downsamplePcm16Mono(bytes, fmt.sampleRate, UPLINK_SAMPLE_RATE);

    if (pcm16k.byteLength === 0) return;
    this.enqueuePcm16kBytes(pcm16k);
  }

  /**
   * Direct programmatic 16kHz PCM16 injection helper for deterministic headless tests.
   */
  public pushPcm16k(bytes: Uint8Array): boolean {
    this.packetsReceived += 1;
    if (
      bytes.byteLength === 0 ||
      bytes.byteLength > this.maxPacketBytes ||
      bytes.byteLength % 2 !== 0
    ) {
      this.invalidPackets += 1;
      return false;
    }
    if (this.muted || !this.activeInRouter) {
      this.mutedDroppedPackets += 1;
      return false;
    }
    this.enqueuePcm16kBytes(bytes);
    return true;
  }

  private enqueuePcm16kBytes(pcm16k: Uint8Array): void {
    let combined: Uint8Array;
    if (this.residualBytes.byteLength === 0) {
      combined = pcm16k;
    } else {
      combined = new Uint8Array(this.residualBytes.byteLength + pcm16k.byteLength);
      combined.set(this.residualBytes, 0);
      combined.set(pcm16k, this.residualBytes.byteLength);
    }

    let offset = 0;
    while (offset + UPLINK_FRAME_BYTES_20MS <= combined.byteLength) {
      const frame = new Uint8Array(UPLINK_FRAME_BYTES_20MS);
      frame.set(combined.subarray(offset, offset + UPLINK_FRAME_BYTES_20MS));
      if (this.frameQueue.length >= this.maxQueuedFrames) {
        this.frameQueue.shift();
        this.overflowDroppedFrames += 1;
      }
      this.frameQueue.push(frame);
      this.framesEnqueued += 1;
      offset += UPLINK_FRAME_BYTES_20MS;
    }

    const rem = combined.byteLength - offset;
    if (rem > 0) {
      this.residualBytes = new Uint8Array(rem);
      this.residualBytes.set(combined.subarray(offset));
    } else {
      this.residualBytes = new Uint8Array(0);
    }
  }

  public readFrame20ms(): Uint8Array | null {
    if (this.muted || !this.activeInRouter) {
      return null;
    }
    const next = this.frameQueue.shift() ?? null;
    if (next) {
      this.framesRead += 1;
    }
    return next;
  }

  public writeChunk(_pcm: Uint8Array, _meta: DownlinkChunkMeta): void {
    // Strictly silent null sink on host — zero speaker/WebAudio autoplay!
    this.silentDownlinkChunksConsumed += 1;
  }

  public clear(): void {
    // Downlink buffer is zero-retained (silent null sink).
  }

  private sendJson(ws: WebSocket, payload: Record<string, unknown>): void {
    if (ws.readyState === WsSocket.OPEN) {
      ws.send(JSON.stringify(payload));
    }
  }

  private broadcastJson(payload: Record<string, unknown>): void {
    const encoded = JSON.stringify(payload);
    for (const ws of this.clients.keys()) {
      if (ws.readyState === WsSocket.OPEN) {
        ws.send(encoded);
      }
    }
  }

  public async close(): Promise<void> {
    this.flushUplinkBuffer();
    for (const ws of this.clients.keys()) {
      try {
        ws.close();
      } catch {
        // Ignore close errors.
      }
    }
    this.clients.clear();

    if (this.wss) {
      const wss = this.wss;
      this.wss = null;
      if (this.ownsHttpListening) {
        await new Promise<void>((resolve) => wss.close(() => resolve()));
      } else {
        wss.close();
      }
    }
  }
}
