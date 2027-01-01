import { zstdCompressSync, zstdDecompressSync } from 'node:zlib';
import type { RuntimeProfile } from '@luma/contracts';

export type FlightEventKind = 'telemetry' | 'tool_rpc' | 'orch' | 'voice' | 'safety' | 'cue';

export interface FlightEventRecord {
  seq: number;
  ts_ms: number;
  kind: FlightEventKind;
  key?: string;
  payload: Record<string, unknown>;
}

export interface FlightArchive {
  format: 'lumarec-v1';
  profile: RuntimeProfile;
  created_ms: number;
  start_ms: number;
  end_ms: number;
  event_count: number;
  events: FlightEventRecord[];
}

export interface FlightRecorderOptions {
  profile: RuntimeProfile;
  /** Default 5 minutes (300,000 ms). */
  maxWindowMs?: number;
  /** Default 16 MiB (16 * 1024 * 1024 bytes). */
  maxBytes?: number;
  /** Optional text redactor (e.g. WorkspaceProfileGuard.redactText). */
  redactFn?: (text: string) => string;
}

const DEFAULT_MAX_WINDOW_MS = 5 * 60 * 1000;
const DEFAULT_MAX_BYTES = 16 * 1024 * 1024;

function redactObject(value: unknown, redactFn: (s: string) => string): unknown {
  if (typeof value === 'string') return redactFn(value);
  if (Array.isArray(value)) return value.map((item) => redactObject(item, redactFn));
  if (value && typeof value === 'object') {
    const out: Record<string, unknown> = {};
    for (const [k, v] of Object.entries(value as Record<string, unknown>)) {
      if (k === 'body' || k === 'raw_content' || k === 'apiKey') {
        out[k] = '[REDACTED]';
      } else {
        out[k] = redactObject(v, redactFn);
      }
    }
    return out;
  }
  return value;
}

/**
 * Bounded 5-minute / 16 MiB sliding-window flight recorder using Node 24 native
 * `node:zlib` Zstd compression (`.lumarec.zst`). Zero native addons required.
 */
export class FlightRecorder {
  public readonly profile: RuntimeProfile;
  private readonly maxWindowMs: number;
  private readonly maxBytes: number;
  private readonly redactFn?: (text: string) => string;

  private events: FlightEventRecord[] = [];
  private byteSizes: number[] = [];
  private headIdx = 0;
  private totalBytes = 0;
  private nextSeq = 1;
  private evictedCount = 0;

  constructor(opts: FlightRecorderOptions) {
    this.profile = opts.profile;
    this.maxWindowMs = opts.maxWindowMs ?? DEFAULT_MAX_WINDOW_MS;
    this.maxBytes = opts.maxBytes ?? DEFAULT_MAX_BYTES;
    this.redactFn = opts.redactFn;
  }

  public record(
    kind: FlightEventKind,
    payload: Record<string, unknown>,
    opts?: { tsMs?: number; key?: string },
  ): FlightEventRecord {
    const ts_ms = opts?.tsMs ?? Date.now();
    const sanitizedPayload =
      this.profile === 'home' && this.redactFn
        ? (redactObject(payload, this.redactFn) as Record<string, unknown>)
        : payload;

    const entry: FlightEventRecord = {
      seq: this.nextSeq++,
      ts_ms,
      kind,
      key: opts?.key,
      payload: sanitizedPayload,
    };

    const estBytes = Buffer.byteLength(JSON.stringify(entry), 'utf8') + 16;
    this.events.push(entry);
    this.byteSizes.push(estBytes);
    this.totalBytes += estBytes;

    this.evictOld(ts_ms);
    return entry;
  }

  private evictOld(latestTsMs: number): void {
    const minTs = latestTsMs - this.maxWindowMs;
    while (this.headIdx < this.events.length) {
      const oldest = this.events[this.headIdx];
      const overTime = oldest.ts_ms < minTs;
      const overBytes = this.totalBytes > this.maxBytes;
      if (!overTime && !overBytes) break;

      this.totalBytes -= this.byteSizes[this.headIdx];
      this.headIdx += 1;
      this.evictedCount += 1;
    }

    // Compact backing arrays periodically so shifted slots never leak memory.
    if (this.headIdx > 256 && this.headIdx * 2 >= this.events.length) {
      this.events = this.events.slice(this.headIdx);
      this.byteSizes = this.byteSizes.slice(this.headIdx);
      this.headIdx = 0;
    }
  }

  public getActiveEvents(): FlightEventRecord[] {
    return this.events.slice(this.headIdx);
  }

  public stats(): {
    count: number;
    byteSize: number;
    evictedCount: number;
    spanMs: number;
    maxBytes: number;
    maxWindowMs: number;
  } {
    const count = this.events.length - this.headIdx;
    const spanMs =
      count >= 2 ? this.events[this.events.length - 1].ts_ms - this.events[this.headIdx].ts_ms : 0;
    return {
      count,
      byteSize: this.totalBytes,
      evictedCount: this.evictedCount,
      spanMs,
      maxBytes: this.maxBytes,
      maxWindowMs: this.maxWindowMs,
    };
  }

  public buildArchive(): FlightArchive {
    const active = this.getActiveEvents();
    return {
      format: 'lumarec-v1',
      profile: this.profile,
      created_ms: Date.now(),
      start_ms: active.length ? active[0].ts_ms : 0,
      end_ms: active.length ? active[active.length - 1].ts_ms : 0,
      event_count: active.length,
      events: active,
    };
  }

  /** Exports a Zstd-compressed `.lumarec.zst` Buffer using Node 24 native `node:zlib`. */
  public exportZst(): Buffer {
    const jsonBytes = Buffer.from(JSON.stringify(this.buildArchive()), 'utf8');
    return zstdCompressSync(jsonBytes);
  }

  public clear(): void {
    this.events = [];
    this.byteSizes = [];
    this.headIdx = 0;
    this.totalBytes = 0;
  }
}

export function decodeFlightArchiveZst(zstBytes: Uint8Array): FlightArchive {
  const raw = zstdDecompressSync(zstBytes);
  const parsed = JSON.parse(raw.toString('utf8')) as FlightArchive;
  if (parsed.format !== 'lumarec-v1' || !Array.isArray(parsed.events)) {
    throw new Error('Invalid .lumarec.zst archive header');
  }
  return parsed;
}
