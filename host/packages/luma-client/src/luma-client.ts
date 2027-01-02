import {
  ZENOH_KEYS,
  type EmbodiedCueCommand,
  type ToolQueryRequest,
  type ToolQueryResponse,
} from '@luma/contracts';

export interface TelemetryPacket {
  keyExpr: string;
  timestampMs: number;
  payload: Uint8Array;
}

export type TelemetryHandler = (pkt: TelemetryPacket) => void;
export type QueryHandler = (req: ToolQueryRequest) => Promise<ToolQueryResponse> | ToolQueryResponse;

export interface ITransportAdapter {
  connect(): Promise<void>;
  disconnect(): Promise<void>;
  readonly isConnected: boolean;
  publish(keyExpr: string, payload: Uint8Array): Promise<void>;
  subscribe(keyExpr: string, handler: TelemetryHandler): () => void;
  query(req: ToolQueryRequest, timeoutMs: number): Promise<ToolQueryResponse>;
}

export function matchKeyExpr(pattern: string, keyExpr: string): boolean {
  if (!pattern || !keyExpr) return false;
  if (pattern === keyExpr || pattern === '**') return true;
  if (pattern.endsWith('/**')) {
    const prefix = pattern.slice(0, -3);
    return keyExpr === prefix || keyExpr.startsWith(prefix + '/');
  }
  return false;
}

/**
 * Deterministic loopback adapter for offline unit tests and stage dry-runs.
 * Implements identical ABA epoch guard and bounded (epoch, cmd_seq) dedup semantics.
 */
export class InMemoryBridgeAdapter implements ITransportAdapter {
  private connected = false;
  private activeEpoch = 1;
  private readonly subs: Array<{ pattern: string; handler: TelemetryHandler }> = [];
  private readonly queryables = new Map<string, QueryHandler>();
  private readonly dedup = new Map<string, ToolQueryResponse>();

  public get isConnected(): boolean {
    return this.connected;
  }

  public setActiveEpoch(epoch: number): void {
    this.activeEpoch = epoch;
  }

  public async connect(): Promise<void> {
    this.connected = true;
  }

  public async disconnect(): Promise<void> {
    this.connected = false;
  }

  public registerQueryable(keyExpr: string, handler: QueryHandler): void {
    this.queryables.set(keyExpr, handler);
  }

  public async publish(keyExpr: string, payload: Uint8Array): Promise<void> {
    if (!this.connected) throw new Error('InMemoryBridgeAdapter is not connected');
    const pkt: TelemetryPacket = { keyExpr, timestampMs: Date.now(), payload };
    for (const sub of this.subs) {
      if (matchKeyExpr(sub.pattern, keyExpr)) {
        sub.handler(pkt);
      }
    }
  }

  public subscribe(keyExpr: string, handler: TelemetryHandler): () => void {
    const entry = { pattern: keyExpr, handler };
    this.subs.push(entry);
    return () => {
      const idx = this.subs.indexOf(entry);
      if (idx !== -1) this.subs.splice(idx, 1);
    };
  }

  public async query(req: ToolQueryRequest): Promise<ToolQueryResponse> {
    if (!this.connected) {
      return { code: 'not_connected', deduplicated: false, message: 'Not connected', result_json: '' };
    }
    if (req.epoch < this.activeEpoch) {
      return {
        code: 'safety_violation',
        deduplicated: false,
        message: 'Stale epoch rejected by ABA guard',
        result_json: '',
      };
    }
    const dedupKey = `${req.epoch}:${req.cmd_seq}`;
    if (req.cmd_seq !== 0 && this.dedup.has(dedupKey)) {
      const prev = this.dedup.get(dedupKey)!;
      return { ...prev, deduplicated: true };
    }

    let handler: QueryHandler | undefined;
    for (const [pattern, h] of this.queryables.entries()) {
      if (matchKeyExpr(pattern, req.key_expr)) {
        handler = h;
        break;
      }
    }
    if (!handler) {
      return { code: 'error', deduplicated: false, message: `No queryable for ${req.key_expr}`, result_json: '' };
    }
    const resp = await handler(req);
    if (req.cmd_seq !== 0) {
      this.dedup.set(dedupKey, resp);
    }
    return resp;
  }
}

export interface LumaBridgeClientOptions {
  adapter: ITransportAdapter;
  initialEpoch?: number;
  rpcTimeoutMs?: number;
  maxRetries?: number;
}

/**
 * Strongly typed Host client for communicating with RK3588 `luma-arm` over
 * Zenoh / loopback ITransportBridge. Automatically stamps monotonic (epoch, cmd_seq).
 */
export class LumaBridgeClient {
  private readonly adapter: ITransportAdapter;
  private epoch: number;
  private cmdSeq = 1;
  private readonly rpcTimeoutMs: number;
  private readonly maxRetries: number;

  constructor(opts: LumaBridgeClientOptions) {
    this.adapter = opts.adapter;
    this.epoch = opts.initialEpoch ?? 1;
    this.rpcTimeoutMs = opts.rpcTimeoutMs ?? 2000;
    this.maxRetries = opts.maxRetries ?? 1;
  }

  public get currentEpoch(): number {
    return this.epoch;
  }

  public get nextCmdSeq(): number {
    return this.cmdSeq;
  }

  public advanceEpoch(nextEpoch?: number): number {
    this.epoch = typeof nextEpoch === 'number' ? Math.max(this.epoch, nextEpoch) : this.epoch + 1;
    return this.epoch;
  }

  public async connect(): Promise<void> {
    await this.adapter.connect();
  }

  public async disconnect(): Promise<void> {
    await this.adapter.disconnect();
  }

  public subscribeTelemetry(keyExpr: string, handler: TelemetryHandler): () => void {
    return this.adapter.subscribe(keyExpr, handler);
  }

  public subscribeJsonTelemetry<T>(keyExpr: string, handler: (data: T, timestampMs: number) => void): () => void {
    const decoder = new TextDecoder();
    return this.adapter.subscribe(keyExpr, (pkt) => {
      try {
        const parsed = JSON.parse(decoder.decode(pkt.payload)) as T;
        handler(parsed, pkt.timestampMs);
      } catch {
        // Ignore malformed telemetry payload.
      }
    });
  }

  public async callTool(
    keyExpr: string,
    toolName: string,
    args: Record<string, unknown>,
  ): Promise<ToolQueryResponse> {
    const req: ToolQueryRequest = {
      epoch: this.epoch,
      cmd_seq: this.cmdSeq++,
      key_expr: keyExpr,
      tool_name: toolName,
      args_json: JSON.stringify(args),
      issued_ms: Date.now(),
    };

    let lastErr: ToolQueryResponse | null = null;
    for (let attempt = 0; attempt <= this.maxRetries; attempt++) {
      try {
        const resp = await this.adapter.query(req, this.rpcTimeoutMs);
        if (resp.code !== 'timeout') return resp;
        lastErr = resp;
      } catch (err) {
        lastErr = {
          code: 'error',
          deduplicated: false,
          message: err instanceof Error ? err.message : String(err),
          result_json: '',
        };
      }
    }
    return lastErr ?? { code: 'timeout', deduplicated: false, message: 'RPC timed out', result_json: '' };
  }

  public expressState(cmd: EmbodiedCueCommand): Promise<ToolQueryResponse> {
    return this.callTool(ZENOH_KEYS.toolExpressState, 'express_state', { ...cmd });
  }

  public snapCamera(camera: 'global' | 'wrist'): Promise<ToolQueryResponse> {
    return this.callTool(ZENOH_KEYS.toolSnapCamera, 'snap_camera', { camera });
  }

  public spotlightPoint(args: {
    x_mm: number;
    y_mm: number;
    z_mm?: number;
    light_pct?: number;
    ttl_ms?: number;
  }): Promise<ToolQueryResponse> {
    return this.callTool(ZENOH_KEYS.toolSpotlightPoint, 'spotlight_point', { ...args });
  }

  public runSkill(
    skill: 'tidy_desk' | 'reading_assist' | 'home' | 'stop',
    options?: { preserve_claw?: boolean; hold_current_pose?: boolean; reason?: string },
  ): Promise<ToolQueryResponse> {
    return this.callTool(ZENOH_KEYS.toolRunSkill, 'run_skill', { skill, ...options });
  }
}
