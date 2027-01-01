import net from 'node:net';
import type { ToolQueryRequest, ToolQueryResponse } from '@luma/contracts';
import {
  matchKeyExpr,
  type ITransportAdapter,
  type TelemetryHandler,
  type TelemetryPacket,
} from './luma-client.js';

export const TCP_BRIDGE_DEFAULT_PORT = 17447;

const DEFAULT_CONNECT_TIMEOUT_MS = 5000;
const MAX_LINE_BUFFER_BYTES = 8 * 1024 * 1024; // 8 MiB (accommodates base64 JPEG camera snaps)

const VALID_REPLY_CODES = new Set<ToolQueryResponse['code']>([
  'ok',
  'invalid_arg',
  'safety_violation',
  'busy',
  'cancelled',
  'timeout',
  'not_found',
  'not_connected',
  'error',
]);

export interface TcpJsonLineBridgeAdapterOptions {
  host: string;
  port?: number;
  connectTimeoutMs?: number;
}

interface PendingQuery {
  timer: NodeJS.Timeout;
  resolve: (resp: ToolQueryResponse) => void;
}

interface WireTelemetryMessage {
  type: 'telemetry';
  key?: unknown;
  ts_ms?: unknown;
  data?: unknown;
}

interface WireReplyMessage {
  type: 'reply';
  id?: unknown;
  code?: unknown;
  deduplicated?: unknown;
  message?: unknown;
  result?: unknown;
}

/**
 * Node `node:net` TCP JSON-line adapter matching RK3588 C++17 `TcpJsonBridge`
 * (`include/luma/core/tcp_json_bridge.hpp`, default port 17447).
 *
 * Shared UTF-8 `\n`-delimited wire contract:
 *  - Board -> Host telemetry: {"type":"telemetry","key":"luma/v3/telemetry/...","ts_ms":123,"data":{...}}\n
 *  - Host -> Board RPC query: {"type":"query","id":"...","epoch":1,"cmd_seq":1,"key":"luma/v3/agent/tool/...","tool":"...","args":{...},"issued_ms":123}\n
 *  - Board -> Host RPC reply: {"type":"reply","id":"...","code":"ok|...","deduplicated":false,"message":"...","result":{...}}\n
 */
export class TcpJsonLineBridgeAdapter implements ITransportAdapter {
  public readonly host: string;
  public readonly port: number;
  private readonly connectTimeoutMs: number;
  private readonly encoder = new TextEncoder();
  private readonly subs: Array<{ pattern: string; handler: TelemetryHandler }> = [];
  private readonly pending = new Map<string, PendingQuery>();

  private socket: net.Socket | null = null;
  private connected = false;
  private rxBuffer = '';
  private reqNonce = 0;

  constructor(opts: TcpJsonLineBridgeAdapterOptions) {
    if (!opts.host || !opts.host.trim()) {
      throw new Error('TcpJsonLineBridgeAdapter requires a non-empty host');
    }
    this.host = opts.host.trim();
    this.port = opts.port ?? TCP_BRIDGE_DEFAULT_PORT;
    this.connectTimeoutMs = opts.connectTimeoutMs ?? DEFAULT_CONNECT_TIMEOUT_MS;
  }

  public get isConnected(): boolean {
    return this.connected && this.socket !== null && !this.socket.destroyed;
  }

  public get endpoint(): string {
    return `tcp://${this.host}:${this.port}`;
  }

  public async connect(): Promise<void> {
    if (this.isConnected) return;

    await new Promise<void>((resolve, reject) => {
      const sock = net.createConnection({ host: this.host, port: this.port });
      sock.setNoDelay(true);
      sock.setEncoding('utf8');

      let settled = false;
      const timer = setTimeout(() => {
        if (settled) return;
        settled = true;
        sock.destroy();
        reject(new Error(`TCP bridge connect timed out after ${this.connectTimeoutMs}ms (${this.endpoint})`));
      }, this.connectTimeoutMs);

      const onError = (err: Error) => {
        if (settled) return;
        settled = true;
        clearTimeout(timer);
        sock.destroy();
        reject(err);
      };

      sock.once('error', onError);
      sock.once('connect', () => {
        if (settled) return;
        settled = true;
        clearTimeout(timer);
        sock.off('error', onError);

        this.socket = sock;
        this.connected = true;
        this.rxBuffer = '';

        sock.on('data', (chunk: string | Buffer) => {
          this.onData(typeof chunk === 'string' ? chunk : chunk.toString('utf8'));
        });
        sock.on('error', () => {
          // Close event immediately follows and rejects pending RPCs cleanly.
        });
        sock.on('close', () => {
          this.handleClosed();
        });

        resolve();
      });
    });
  }

  public async disconnect(): Promise<void> {
    const sock = this.socket;
    this.connected = false;
    this.socket = null;
    this.rejectAllPending('Disconnected from TCP JSON bridge');

    if (!sock || sock.destroyed) return;
    await new Promise<void>((resolve) => {
      const done = () => resolve();
      sock.once('close', done);
      sock.end();
      const killTimer = setTimeout(() => {
        sock.destroy();
        resolve();
      }, 1000);
      killTimer.unref();
    });
  }

  public async publish(keyExpr: string, payload: Uint8Array): Promise<void> {
    if (!this.isConnected || !this.socket) {
      throw new Error('TcpJsonLineBridgeAdapter is not connected');
    }
    const text = Buffer.from(payload.buffer, payload.byteOffset, payload.byteLength).toString('utf8');
    let data: unknown = text;
    try {
      data = JSON.parse(text);
    } catch {
      // Keep raw string when payload is not JSON.
    }
    await this.writeJsonLine({
      type: 'telemetry',
      key: keyExpr,
      ts_ms: Date.now(),
      data,
    });
  }

  public subscribe(keyExpr: string, handler: TelemetryHandler): () => void {
    const entry = { pattern: keyExpr, handler };
    this.subs.push(entry);
    return () => {
      const idx = this.subs.indexOf(entry);
      if (idx !== -1) this.subs.splice(idx, 1);
    };
  }

  public async query(req: ToolQueryRequest, timeoutMs: number): Promise<ToolQueryResponse> {
    if (!this.isConnected || !this.socket) {
      return {
        code: 'not_connected',
        deduplicated: false,
        message: 'TcpJsonLineBridgeAdapter is not connected',
        result_json: '{}',
      };
    }

    let argsObj: Record<string, unknown> = {};
    if (req.args_json && req.args_json.trim().length > 0) {
      try {
        const parsed = JSON.parse(req.args_json) as unknown;
        if (parsed && typeof parsed === 'object' && !Array.isArray(parsed)) {
          argsObj = parsed as Record<string, unknown>;
        } else {
          return {
            code: 'invalid_arg',
            deduplicated: false,
            message: 'args_json must encode a JSON object',
            result_json: '{}',
          };
        }
      } catch (err) {
        return {
          code: 'invalid_arg',
          deduplicated: false,
          message: `Invalid args_json: ${err instanceof Error ? err.message : String(err)}`,
          result_json: '{}',
        };
      }
    }

    const id = `${req.epoch}:${req.cmd_seq}:${++this.reqNonce}`;
    const effectiveTimeoutMs = Math.max(50, timeoutMs || 2000);

    const responsePromise = new Promise<ToolQueryResponse>((resolve) => {
      const timer = setTimeout(() => {
        if (!this.pending.delete(id)) return;
        resolve({
          code: 'timeout',
          deduplicated: false,
          message: `TCP RPC timed out after ${effectiveTimeoutMs}ms (${req.tool_name})`,
          result_json: '{}',
        });
      }, effectiveTimeoutMs);

      this.pending.set(id, { timer, resolve });
    });

    try {
      await this.writeJsonLine({
        type: 'query',
        id,
        epoch: req.epoch,
        cmd_seq: req.cmd_seq,
        key: req.key_expr,
        tool: req.tool_name,
        args: argsObj,
        issued_ms: req.issued_ms,
      });
    } catch (err) {
      const entry = this.pending.get(id);
      if (entry) {
        clearTimeout(entry.timer);
        this.pending.delete(id);
      }
      return {
        code: 'not_connected',
        deduplicated: false,
        message: err instanceof Error ? err.message : String(err),
        result_json: '{}',
      };
    }

    return responsePromise;
  }

  private async writeJsonLine(msg: Record<string, unknown>): Promise<void> {
    const sock = this.socket;
    if (!sock || sock.destroyed || !this.connected) {
      throw new Error('TCP bridge socket is closed');
    }
    const line = `${JSON.stringify(msg)}\n`;
    await new Promise<void>((resolve, reject) => {
      sock.write(line, 'utf8', (err) => {
        if (err) reject(err);
        else resolve();
      });
    });
  }

  private onData(chunk: string): void {
    this.rxBuffer += chunk;
    if (Buffer.byteLength(this.rxBuffer, 'utf8') > MAX_LINE_BUFFER_BYTES && !this.rxBuffer.includes('\n')) {
      this.rxBuffer = '';
      return;
    }

    let newlineIdx = this.rxBuffer.indexOf('\n');
    while (newlineIdx !== -1) {
      const rawLine = this.rxBuffer.slice(0, newlineIdx).trim();
      this.rxBuffer = this.rxBuffer.slice(newlineIdx + 1);
      if (rawLine.length > 0) {
        this.handleLine(rawLine);
      }
      newlineIdx = this.rxBuffer.indexOf('\n');
    }
  }

  private handleLine(rawLine: string): void {
    let parsed: unknown;
    try {
      parsed = JSON.parse(rawLine);
    } catch {
      return;
    }
    if (!parsed || typeof parsed !== 'object') return;

    const msg = parsed as { type?: unknown };
    if (msg.type === 'telemetry') {
      this.handleTelemetry(parsed as WireTelemetryMessage);
    } else if (msg.type === 'reply') {
      this.handleReply(parsed as WireReplyMessage);
    }
  }

  private handleTelemetry(msg: WireTelemetryMessage): void {
    const keyExpr = typeof msg.key === 'string' ? msg.key : '';
    if (!keyExpr) return;
    const timestampMs = typeof msg.ts_ms === 'number' && Number.isFinite(msg.ts_ms) ? msg.ts_ms : Date.now();
    const dataObj = msg.data !== undefined ? msg.data : {};
    const payload = this.encoder.encode(JSON.stringify(dataObj));

    const pkt: TelemetryPacket = { keyExpr, timestampMs, payload };
    for (const sub of this.subs) {
      if (matchKeyExpr(sub.pattern, keyExpr)) {
        sub.handler(pkt);
      }
    }
  }

  private handleReply(msg: WireReplyMessage): void {
    const id = typeof msg.id === 'string' ? msg.id : '';
    const entry = this.pending.get(id);
    if (!entry) return;

    clearTimeout(entry.timer);
    this.pending.delete(id);

    const rawCode = typeof msg.code === 'string' ? msg.code : 'error';
    const code = VALID_REPLY_CODES.has(rawCode as ToolQueryResponse['code'])
      ? (rawCode as ToolQueryResponse['code'])
      : 'error';
    const resultValue = msg.result !== undefined && msg.result !== null ? msg.result : {};

    entry.resolve({
      code,
      deduplicated: Boolean(msg.deduplicated),
      message: typeof msg.message === 'string' ? msg.message : '',
      result_json: typeof resultValue === 'string' ? resultValue : JSON.stringify(resultValue),
    });
  }

  private handleClosed(): void {
    this.connected = false;
    this.socket = null;
    this.rxBuffer = '';
    this.rejectAllPending('TCP bridge connection closed');
  }

  private rejectAllPending(message: string): void {
    for (const [id, entry] of this.pending.entries()) {
      clearTimeout(entry.timer);
      entry.resolve({
        code: 'not_connected',
        deduplicated: false,
        message,
        result_json: '{}',
      });
      this.pending.delete(id);
    }
  }
}
