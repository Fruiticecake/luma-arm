import { EventEmitter } from 'node:events';
import type {
  SkydiveAnnotationColor,
  SkydiveAnnotationItem,
  SkydiveAnnotationShape,
  SkydiveAnnotationSurface,
} from '@luma/contracts';

export interface DeskProjectionBounds {
  xMinMm: number;
  xMaxMm: number;
  yMinMm: number;
  yMaxMm: number;
}

export const DEFAULT_DESK_PROJECTION_BOUNDS: DeskProjectionBounds = {
  xMinMm: 80,
  xMaxMm: 420,
  yMinMm: -260,
  yMaxMm: 260,
};

export interface SkydiveAnnotationEngineOptions {
  maxActive?: number;
  defaultTtlMs?: number;
  minTtlMs?: number;
  maxTtlMs?: number;
  deskBounds?: DeskProjectionBounds;
}

export type AnnotateViewToolOutcome =
  | {
      action: 'upserted';
      annotation: SkydiveAnnotationItem;
      activeCount: number;
    }
  | {
      action: 'cleared';
      surface?: SkydiveAnnotationSurface;
      clearedCount: number;
      activeCount: number;
    };

export function clampNormalized01(value: unknown, fallback = 0.5): number {
  const num = typeof value === 'number' ? value : Number(value);
  if (!Number.isFinite(num)) {
    return Math.min(1, Math.max(0, fallback));
  }
  return Math.min(1, Math.max(0, Math.round(num * 10000) / 10000));
}

/**
 * Projects physical desktop coordinates `(x_mm, y_mm)` in the NexArm base frame into
 * normalized `[0, 1]^2` HUD coordinates matching `stage-console` Q3 desk canvas
 * (`x: [80..420] -> u: [0..1]`, `y: [+260..-260] -> v: [0..1]`), with safe `[0, 1]` clamping.
 */
export function projectDeskMmToNormalized(
  xMm: number,
  yMm: number,
  bounds: DeskProjectionBounds = DEFAULT_DESK_PROJECTION_BOUNDS,
): { u_norm: number; v_norm: number } {
  const spanX = Math.max(1, bounds.xMaxMm - bounds.xMinMm);
  const spanY = Math.max(1, bounds.yMaxMm - bounds.yMinMm);
  const rawU = (xMm - bounds.xMinMm) / spanX;
  // +Y is upper half of top-down desk radar; -Y is lower half
  const rawV = 1 - (yMm - bounds.yMinMm) / spanY;
  return {
    u_norm: clampNormalized01(rawU, 0.5),
    v_norm: clampNormalized01(rawV, 0.5),
  };
}

function parseFiniteNumber(val: unknown): number | undefined {
  if (typeof val === 'number' && Number.isFinite(val)) return val;
  if (typeof val === 'string' && val.trim() !== '') {
    const n = Number(val);
    if (Number.isFinite(n)) return n;
  }
  return undefined;
}

function sanitizeColor(raw: unknown): SkydiveAnnotationColor {
  if (raw === 'ok' || raw === 'warn' || raw === 'danger' || raw === 'accent') {
    return raw;
  }
  return 'accent';
}

function sanitizeSurface(raw: unknown): SkydiveAnnotationSurface {
  return raw === 'code' ? 'code' : 'desk';
}

function sanitizeShape(raw: unknown): SkydiveAnnotationShape {
  if (raw === 'arrow' || raw === 'bbox' || raw === 'step_card' || raw === 'circle') {
    return raw;
  }
  return 'circle';
}

/**
 * Spatial & Workspace AR annotation manager for `annotate_view` + `stage-console` HUD.
 * Handles coordinate clamping, `(x_mm, y_mm)` -> `[0..1]` projection, TTL expiration,
 * bounded active set eviction, and deterministic clear operations.
 */
export class SkydiveAnnotationEngine extends EventEmitter {
  private readonly maxActive: number;
  private readonly defaultTtlMs: number;
  private readonly minTtlMs: number;
  private readonly maxTtlMs: number;
  private readonly deskBounds: DeskProjectionBounds;
  private readonly items = new Map<string, SkydiveAnnotationItem>();
  private nextSeq = 1;

  constructor(opts: SkydiveAnnotationEngineOptions = {}) {
    super();
    this.maxActive = Math.max(1, opts.maxActive ?? 24);
    this.defaultTtlMs = opts.defaultTtlMs ?? 10_000;
    this.minTtlMs = opts.minTtlMs ?? 500;
    this.maxTtlMs = opts.maxTtlMs ?? 120_000;
    this.deskBounds = opts.deskBounds ?? DEFAULT_DESK_PROJECTION_BOUNDS;
  }

  public pruneExpired(nowMs = Date.now()): number {
    let removed = 0;
    for (const [id, item] of this.items.entries()) {
      if (item.expiresAtMs <= nowMs) {
        this.items.delete(id);
        removed += 1;
      }
    }
    return removed;
  }

  public listActive(
    nowMs = Date.now(),
    surface?: SkydiveAnnotationSurface,
  ): SkydiveAnnotationItem[] {
    this.pruneExpired(nowMs);
    const out: SkydiveAnnotationItem[] = [];
    for (const item of this.items.values()) {
      if (!surface || item.surface === surface) {
        out.push({ ...item });
      }
    }
    return out;
  }

  public clear(
    opts: { surface?: SkydiveAnnotationSurface; reason?: string; nowMs?: number } = {},
  ): { clearedCount: number; activeCount: number; surface?: SkydiveAnnotationSurface } {
    const nowMs = opts.nowMs ?? Date.now();
    this.pruneExpired(nowMs);

    let clearedCount = 0;
    if (!opts.surface) {
      clearedCount = this.items.size;
      this.items.clear();
    } else {
      for (const [id, item] of this.items.entries()) {
        if (item.surface === opts.surface) {
          this.items.delete(id);
          clearedCount += 1;
        }
      }
    }

    const payload = {
      surface: opts.surface,
      clearedCount,
      activeCount: this.items.size,
      reason: opts.reason ?? 'manual_clear',
      timestampMs: nowMs,
    };
    this.emit('cleared', payload);
    return {
      surface: opts.surface,
      clearedCount,
      activeCount: this.items.size,
    };
  }

  public applyToolCall(
    args: Record<string, unknown>,
    opts: { nowMs?: number; redactFn?: (text: string) => string } = {},
  ): AnnotateViewToolOutcome {
    const nowMs = opts.nowMs ?? Date.now();
    const redact = opts.redactFn ?? ((s: string) => s);
    this.pruneExpired(nowMs);

    const action = typeof args.action === 'string' ? args.action.trim().toLowerCase() : '';
    const rawShape = typeof args.shape === 'string' ? args.shape.trim().toLowerCase() : '';
    const hasOptionalSurface = args.surface === 'desk' || args.surface === 'code';

    if (action === 'clear' || rawShape === 'clear') {
      const targetSurface = hasOptionalSurface ? sanitizeSurface(args.surface) : undefined;
      const res = this.clear({
        surface: targetSurface,
        reason: 'annotate_view_tool_clear',
        nowMs,
      });
      return {
        action: 'cleared',
        surface: res.surface,
        clearedCount: res.clearedCount,
        activeCount: res.activeCount,
      };
    }

    const shape = sanitizeShape(rawShape);
    const surface = sanitizeSurface(args.surface);
    const color = sanitizeColor(args.color);

    const rawTtl = parseFiniteNumber(args.ttl_ms) ?? this.defaultTtlMs;
    const ttl_ms = Math.round(Math.min(this.maxTtlMs, Math.max(this.minTtlMs, rawTtl)));

    const x_mm = parseFiniteNumber(args.x_mm);
    const y_mm = parseFiniteNumber(args.y_mm);
    const to_x_mm = parseFiniteNumber(args.to_x_mm);
    const to_y_mm = parseFiniteNumber(args.to_y_mm);

    let u_norm: number;
    let v_norm: number;
    if (args.u_norm !== undefined || args.v_norm !== undefined) {
      u_norm = clampNormalized01(args.u_norm, 0.5);
      v_norm = clampNormalized01(args.v_norm, 0.5);
    } else if (x_mm !== undefined && y_mm !== undefined) {
      const proj = projectDeskMmToNormalized(x_mm, y_mm, this.deskBounds);
      u_norm = proj.u_norm;
      v_norm = proj.v_norm;
    } else {
      u_norm = 0.5;
      v_norm = 0.5;
    }

    let to_u_norm: number | undefined;
    let to_v_norm: number | undefined;
    if (args.to_u_norm !== undefined || args.to_v_norm !== undefined) {
      to_u_norm = clampNormalized01(args.to_u_norm, Math.min(1, u_norm + 0.15));
      to_v_norm = clampNormalized01(args.to_v_norm, Math.min(1, v_norm + 0.15));
    } else if (to_x_mm !== undefined && to_y_mm !== undefined) {
      const projTo = projectDeskMmToNormalized(to_x_mm, to_y_mm, this.deskBounds);
      to_u_norm = projTo.u_norm;
      to_v_norm = projTo.v_norm;
    } else if (shape === 'arrow') {
      to_u_norm = clampNormalized01(u_norm + 0.12, 0.62);
      to_v_norm = clampNormalized01(v_norm - 0.08, 0.42);
    }

    let width_norm: number | undefined;
    let height_norm: number | undefined;
    if (shape === 'bbox') {
      if (args.width_norm !== undefined || args.height_norm !== undefined) {
        width_norm = Math.min(1 - u_norm, Math.max(0.03, clampNormalized01(args.width_norm, 0.18)));
        height_norm = Math.min(
          1 - v_norm,
          Math.max(0.03, clampNormalized01(args.height_norm, 0.18)),
        );
      } else if (to_u_norm !== undefined && to_v_norm !== undefined) {
        const left = Math.min(u_norm, to_u_norm);
        const top = Math.min(v_norm, to_v_norm);
        width_norm = Math.min(1 - left, Math.max(0.03, Math.abs(to_u_norm - u_norm)));
        height_norm = Math.min(1 - top, Math.max(0.03, Math.abs(to_v_norm - v_norm)));
        u_norm = left;
        v_norm = top;
      } else {
        const halfW = 0.09;
        const halfH = 0.09;
        const left = clampNormalized01(u_norm - halfW, 0.4);
        const top = clampNormalized01(v_norm - halfH, 0.4);
        width_norm = Math.min(1 - left, halfW * 2);
        height_norm = Math.min(1 - top, halfH * 2);
        u_norm = left;
        v_norm = top;
      }
    }

    let radius_norm: number | undefined;
    if (shape === 'circle') {
      const rawR = parseFiniteNumber(args.radius_norm) ?? 0.075;
      radius_norm = Math.min(0.45, Math.max(0.02, Math.round(rawR * 10000) / 10000));
    }

    const rawId = typeof args.annotation_id === 'string' ? args.annotation_id.trim() : '';
    const id = rawId || `ann_${this.nextSeq++}`;

    const rawLabel = typeof args.label === 'string' ? args.label.trim() : '';
    const rawDetail = typeof args.detail === 'string' ? args.detail.trim() : '';
    const rawStep = parseFiniteNumber(args.step);
    const step = rawStep !== undefined && rawStep >= 1 ? Math.floor(rawStep) : undefined;

    const item: SkydiveAnnotationItem = {
      id,
      shape,
      surface,
      u_norm,
      v_norm,
      ...(to_u_norm !== undefined ? { to_u_norm } : {}),
      ...(to_v_norm !== undefined ? { to_v_norm } : {}),
      ...(width_norm !== undefined ? { width_norm } : {}),
      ...(height_norm !== undefined ? { height_norm } : {}),
      ...(radius_norm !== undefined ? { radius_norm } : {}),
      ...(x_mm !== undefined ? { x_mm } : {}),
      ...(y_mm !== undefined ? { y_mm } : {}),
      ...(to_x_mm !== undefined ? { to_x_mm } : {}),
      ...(to_y_mm !== undefined ? { to_y_mm } : {}),
      ...(rawLabel ? { label: redact(rawLabel).slice(0, 120) } : {}),
      ...(rawDetail ? { detail: redact(rawDetail).slice(0, 280) } : {}),
      ...(step !== undefined ? { step } : {}),
      color,
      ttl_ms,
      createdAtMs: nowMs,
      expiresAtMs: nowMs + ttl_ms,
    };

    if (this.items.has(id)) {
      this.items.delete(id);
    }
    this.items.set(id, item);
    while (this.items.size > this.maxActive) {
      const oldestKey = this.items.keys().next().value;
      if (oldestKey !== undefined) {
        this.items.delete(oldestKey);
      } else {
        break;
      }
    }

    const activeCount = this.items.size;
    this.emit('upserted', { annotation: item, activeCount, timestampMs: nowMs });
    return {
      action: 'upserted',
      annotation: { ...item },
      activeCount,
    };
  }
}
