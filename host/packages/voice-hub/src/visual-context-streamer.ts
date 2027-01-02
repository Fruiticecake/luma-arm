import { EventEmitter } from 'node:events';
import type {
  DeskObjectEntry,
  DeskObjectsMsg,
  SkillDomainEvent,
  VisualDeltaTriggerReason,
} from '@luma/contracts';

export interface VisualKeyframePayload {
  base64Jpeg: string;
  jpegBytes: number;
  camera: 'global' | 'wrist';
  reason: VisualDeltaTriggerReason;
  summary: string;
  maxDisplacementMm?: number;
  objectCount: number;
  skillState?: string;
  timestampMs: number;
}

export interface VisualContextStreamerStats {
  framesEvaluated: number;
  keyframesPushed: number;
  suppressedStaticCount: number;
  suppressedCooldownCount: number;
  droppedOversizedCount: number;
  droppedMissingImageCount: number;
  droppedSessionNotReadyCount: number;
  lastPushTimestampMs: number;
}

export interface VisualContextStreamerOptions {
  /** On-demand camera capture callback (e.g. `embodiedSink.snapCamera`). */
  captureFrame: (
    camera: 'global' | 'wrist',
  ) => Promise<{ base64Jpeg?: string; message?: string }> | { base64Jpeg?: string; message?: string };
  /** Callback delivering the validated JPEG keyframe + delta summary to the live voice brain. */
  pushKeyframe: (payload: VisualKeyframePayload) => Promise<void> | void;
  /** Optional readiness predicate (e.g. `voiceHub.activeProvider.isConnected`). Defaults to `true`. */
  isSessionReady?: () => boolean;
  /** Minimum planar displacement in mm required to trigger a motion keyframe (default: `30` mm). */
  displacementThresholdMm?: number;
  /** Fallback normalized `[0..1]` displacement threshold when `x_mm`/`y_mm` are absent (default: `0.08`). */
  normalizedDisplacementThreshold?: number;
  /** Minimum cooldown window between consecutive keyframe pushes (default: `2500` ms). */
  minIntervalMs?: number;
  /** Maximum decoded JPEG payload bytes allowed per push (default: `256 * 1024` = 256 KiB). */
  maxJpegBytes?: number;
  /** Whether the very first observed desk frame should also push an initial baseline keyframe (default: `false`). */
  pushInitialBaseline?: boolean;
  /** Explicit set of key skill states that trigger a keyframe on transition. */
  keySkillStates?: readonly string[];
}

const DEFAULT_KEY_SKILL_STATES = new Set<string>([
  'grasped',
  'holding_object',
  'lifting',
  'placing',
  'verifying_place',
  'tidy_completed',
  'tidy_failed',
  'tidy_aborted',
  'toppled_bottle_skipped',
  'safety_trip',
]);

interface TrackedObjectSnapshot {
  label: string;
  x_mm?: number;
  y_mm?: number;
  u_norm: number;
  v_norm: number;
}

function estimateBase64DecodedBytes(b64: string): number {
  const cleaned = b64.replace(/^data:image\/[a-zA-Z0-9.+-]+;base64,/i, '').trim();
  if (!cleaned) return 0;
  let padding = 0;
  if (cleaned.endsWith('==')) padding = 2;
  else if (cleaned.endsWith('=')) padding = 1;
  return Math.max(0, Math.floor((cleaned.length * 3) / 4) - padding);
}

function cloneTrackedObjects(items: readonly DeskObjectEntry[]): TrackedObjectSnapshot[] {
  return items.map((item) => ({
    label: item.label,
    x_mm: typeof item.x_mm === 'number' && Number.isFinite(item.x_mm) ? item.x_mm : undefined,
    y_mm: typeof item.y_mm === 'number' && Number.isFinite(item.y_mm) ? item.y_mm : undefined,
    u_norm: Number.isFinite(item.u_norm) ? item.u_norm : 0.5,
    v_norm: Number.isFinite(item.v_norm) ? item.v_norm : 0.5,
  }));
}

function groupCountsByLabel(items: readonly TrackedObjectSnapshot[]): Map<string, number> {
  const map = new Map<string, number>();
  for (const it of items) {
    map.set(it.label, (map.get(it.label) ?? 0) + 1);
  }
  return map;
}

/**
 * Adaptive Desktop Visual Delta Keyframe Streamer (`F17`).
 *
 * Suppresses 100% of redundant visual frames while the desktop is stationary, and automatically
 * captures & pushes a rate-limited JPEG keyframe + semantic summary ONLY when:
 *   1. Any tracked object displaces by `> displacementThresholdMm` (`30mm` default) relative to the last baseline;
 *   2. An object appears or disappears on the desktop;
 *   3. An embodied skill transitions into a key state (e.g. grasped, verifying_place, safety_trip).
 */
export class VisualContextStreamer extends EventEmitter {
  private readonly captureFrame: VisualContextStreamerOptions['captureFrame'];
  private readonly pushKeyframeFn: VisualContextStreamerOptions['pushKeyframe'];
  private readonly isSessionReady: () => boolean;
  private readonly displacementThresholdMm: number;
  private readonly normalizedDisplacementThreshold: number;
  private readonly minIntervalMs: number;
  private readonly maxJpegBytes: number;
  private readonly pushInitialBaseline: boolean;
  private readonly keySkillStates: Set<string>;

  private hasBaseline = false;
  private baselineObjects: TrackedObjectSnapshot[] = [];
  private latestObservedCount = 0;
  private lastSkillKey = '';
  private inFlight = false;

  private readonly statsState: VisualContextStreamerStats = {
    framesEvaluated: 0,
    keyframesPushed: 0,
    suppressedStaticCount: 0,
    suppressedCooldownCount: 0,
    droppedOversizedCount: 0,
    droppedMissingImageCount: 0,
    droppedSessionNotReadyCount: 0,
    lastPushTimestampMs: 0,
  };

  constructor(opts: VisualContextStreamerOptions) {
    super();
    this.captureFrame = opts.captureFrame;
    this.pushKeyframeFn = opts.pushKeyframe;
    this.isSessionReady = opts.isSessionReady ?? (() => true);
    this.displacementThresholdMm = Math.max(1, opts.displacementThresholdMm ?? 30);
    this.normalizedDisplacementThreshold = Math.max(
      0.005,
      opts.normalizedDisplacementThreshold ?? 0.08,
    );
    this.minIntervalMs = Math.max(0, opts.minIntervalMs ?? 2500);
    this.maxJpegBytes = Math.max(256, opts.maxJpegBytes ?? 256 * 1024);
    this.pushInitialBaseline = opts.pushInitialBaseline ?? false;
    this.keySkillStates = new Set(opts.keySkillStates ?? DEFAULT_KEY_SKILL_STATES);
  }

  public get stats(): Readonly<VisualContextStreamerStats> {
    return { ...this.statsState };
  }

  public reset(): void {
    this.hasBaseline = false;
    this.baselineObjects = [];
    this.latestObservedCount = 0;
    this.lastSkillKey = '';
  }

  /**
   * Evaluates an incoming desktop object detection frame against the last pushed baseline.
   */
  public async ingestDeskObjects(
    msg: DeskObjectsMsg,
    nowMs = Date.now(),
  ): Promise<VisualKeyframePayload | null> {
    this.statsState.framesEvaluated += 1;
    const current = cloneTrackedObjects(Array.isArray(msg.items) ? msg.items : []);
    this.latestObservedCount = current.length;

    if (!this.hasBaseline) {
      this.hasBaseline = true;
      this.baselineObjects = current;
      if (!this.pushInitialBaseline) {
        this.statsState.suppressedStaticCount += 1;
        return null;
      }
      return this.tryCaptureAndPush({
        reason: 'initial_baseline',
        camera: 'global',
        summary: this.formatObjectsSummary('initial_baseline', current),
        objectCount: current.length,
        nextBaseline: current,
        nowMs,
      });
    }

    const delta = this.computeSemanticDelta(this.baselineObjects, current);
    if (!delta) {
      this.statsState.suppressedStaticCount += 1;
      return null;
    }

    return this.tryCaptureAndPush({
      reason: delta.reason,
      camera: 'global',
      summary: delta.summary,
      maxDisplacementMm: delta.maxDisplacementMm,
      objectCount: current.length,
      nextBaseline: current,
      nowMs,
    });
  }

  /**
   * Evaluates an explicit skill state transition (e.g. `'grasped'`, `'verifying_place'`, `'safety_trip'`).
   */
  public async ingestSkillState(
    skillState: string,
    opts: {
      detail?: string;
      camera?: 'global' | 'wrist';
      nowMs?: number;
    } = {},
  ): Promise<VisualKeyframePayload | null> {
    const normalized = skillState.trim().toLowerCase();
    if (!normalized || !this.keySkillStates.has(normalized)) {
      return null;
    }
    if (normalized === this.lastSkillKey) {
      this.statsState.suppressedStaticCount += 1;
      return null;
    }

    const nowMs = opts.nowMs ?? Date.now();
    const camera =
      opts.camera ?? (normalized === 'verifying_place' ? 'global' : 'global');
    const summary =
      `[视觉增量关键帧: skill_key_state] 技能进入关键态 "${normalized}"` +
      (opts.detail ? ` (${opts.detail})` : '') +
      ` | 当前桌面跟踪目标 ${this.latestObservedCount} 件`;

    const pushed = await this.tryCaptureAndPush({
      reason: 'skill_key_state',
      camera,
      summary,
      objectCount: this.latestObservedCount,
      skillState: normalized,
      nowMs,
    });
    if (pushed) {
      this.lastSkillKey = normalized;
    }
    return pushed;
  }

  /**
   * Adapter translating `@luma/contracts` `SkillDomainEvent` messages into key-state evaluations.
   */
  public async ingestSkillEvent(
    evt: SkillDomainEvent,
    nowMs = Date.now(),
  ): Promise<VisualKeyframePayload | null> {
    if (evt.kind === 'holding_object') {
      if (!evt.holding) {
        this.lastSkillKey = 'released_object';
        return null;
      }
      return this.ingestSkillState('holding_object', {
        detail: evt.label ? `已抓起 ${evt.label}` : '已闭合夹爪持物',
        nowMs,
      });
    }
    if (evt.kind === 'tidy_desk') {
      const stateKey = `tidy_${evt.status}`;
      return this.ingestSkillState(stateKey, {
        detail: `moved=${evt.items_moved}${evt.detail ? `, ${evt.detail}` : ''}`,
        nowMs,
      });
    }
    if (evt.kind === 'safety_trip') {
      return this.ingestSkillState('safety_trip', {
        detail: `${evt.code}${evt.detail ? `: ${evt.detail}` : ''}`,
        nowMs,
      });
    }
    return null;
  }

  private computeSemanticDelta(
    prev: readonly TrackedObjectSnapshot[],
    curr: readonly TrackedObjectSnapshot[],
  ): {
    reason: 'object_appeared' | 'object_disappeared' | 'object_displacement';
    summary: string;
    maxDisplacementMm?: number;
  } | null {
    const prevCounts = groupCountsByLabel(prev);
    const currCounts = groupCountsByLabel(curr);

    // 1. Check object appearance / disappearance by total count or per-label count delta
    for (const [label, currCount] of currCounts.entries()) {
      const prevCount = prevCounts.get(label) ?? 0;
      if (currCount > prevCount) {
        return {
          reason: 'object_appeared',
          summary: `${this.formatObjectsSummary('object_appeared', curr, `新增目标 ${label} (${prevCount}->${currCount})`)}`,
        };
      }
    }
    for (const [label, prevCount] of prevCounts.entries()) {
      const currCount = currCounts.get(label) ?? 0;
      if (currCount < prevCount) {
        return {
          reason: 'object_disappeared',
          summary: `${this.formatObjectsSummary('object_disappeared', curr, `目标消失/拿走 ${label} (${prevCount}->${currCount})`)}`,
        };
      }
    }

    // 2. Same per-label object counts: match nearest neighbor within each label and check displacement
    const usedPrev = new Set<number>();
    let maxDispMm = 0;
    let maxNormDisp = 0;
    let movedLabel = '';
    let movedTarget: TrackedObjectSnapshot | null = null;

    for (const item of curr) {
      let bestIdx = -1;
      let bestDist = Number.POSITIVE_INFINITY;
      let bestIsMm = false;

      for (let i = 0; i < prev.length; i += 1) {
        if (usedPrev.has(i) || prev[i]!.label !== item.label) continue;
        const p = prev[i]!;
        if (
          item.x_mm !== undefined &&
          item.y_mm !== undefined &&
          p.x_mm !== undefined &&
          p.y_mm !== undefined
        ) {
          const dMm = Math.hypot(item.x_mm - p.x_mm, item.y_mm - p.y_mm);
          if (dMm < bestDist) {
            bestDist = dMm;
            bestIdx = i;
            bestIsMm = true;
          }
        } else {
          const dNorm = Math.hypot(item.u_norm - p.u_norm, item.v_norm - p.v_norm);
          if (dNorm < bestDist) {
            bestDist = dNorm;
            bestIdx = i;
            bestIsMm = false;
          }
        }
      }

      if (bestIdx !== -1) {
        usedPrev.add(bestIdx);
        if (bestIsMm && bestDist > maxDispMm) {
          maxDispMm = bestDist;
          movedLabel = item.label;
          movedTarget = item;
        } else if (!bestIsMm && bestDist > maxNormDisp) {
          maxNormDisp = bestDist;
          movedLabel = item.label;
          movedTarget = item;
        }
      }
    }

    if (maxDispMm > this.displacementThresholdMm) {
      const roundedMm = Math.round(maxDispMm * 10) / 10;
      const coordNote =
        movedTarget?.x_mm !== undefined && movedTarget?.y_mm !== undefined
          ? ` -> (${Math.round(movedTarget.x_mm)}, ${Math.round(movedTarget.y_mm)})mm`
          : '';
      return {
        reason: 'object_displacement',
        maxDisplacementMm: roundedMm,
        summary: this.formatObjectsSummary(
          'object_displacement',
          curr,
          `${movedLabel} 位移 ${roundedMm}mm${coordNote}`,
        ),
      };
    }

    if (maxNormDisp > this.normalizedDisplacementThreshold) {
      return {
        reason: 'object_displacement',
        summary: this.formatObjectsSummary(
          'object_displacement',
          curr,
          `${movedLabel} 画面相对位移 ${(maxNormDisp * 100).toFixed(1)}%`,
        ),
      };
    }

    return null;
  }

  private formatObjectsSummary(
    reason: VisualDeltaTriggerReason,
    items: readonly TrackedObjectSnapshot[],
    lead?: string,
  ): string {
    const listText =
      items.length === 0
        ? '桌面当前无检出目标'
        : items
            .map((it) =>
              it.x_mm !== undefined && it.y_mm !== undefined
                ? `${it.label}@(${Math.round(it.x_mm)},${Math.round(it.y_mm)})mm`
                : `${it.label}@(u=${it.u_norm.toFixed(2)},v=${it.v_norm.toFixed(2)})`,
            )
            .join(', ');
    return `[视觉增量关键帧: ${reason}] ${lead ? `${lead} | ` : ''}桌面目标(${items.length}): ${listText}`;
  }

  private async tryCaptureAndPush(params: {
    reason: VisualDeltaTriggerReason;
    camera: 'global' | 'wrist';
    summary: string;
    maxDisplacementMm?: number;
    objectCount: number;
    skillState?: string;
    nextBaseline?: TrackedObjectSnapshot[];
    nowMs: number;
  }): Promise<VisualKeyframePayload | null> {
    if (!this.isSessionReady()) {
      this.statsState.droppedSessionNotReadyCount += 1;
      return null;
    }

    if (
      this.statsState.lastPushTimestampMs > 0 &&
      params.nowMs - this.statsState.lastPushTimestampMs < this.minIntervalMs
    ) {
      this.statsState.suppressedCooldownCount += 1;
      return null;
    }

    if (this.inFlight) {
      this.statsState.suppressedCooldownCount += 1;
      return null;
    }

    this.inFlight = true;
    try {
      const snap = await this.captureFrame(params.camera);
      const rawB64 = snap?.base64Jpeg?.trim() ?? '';
      if (!rawB64) {
        this.statsState.droppedMissingImageCount += 1;
        return null;
      }

      const cleanedB64 = rawB64.replace(/^data:image\/[a-zA-Z0-9.+-]+;base64,/i, '');
      const jpegBytes = estimateBase64DecodedBytes(cleanedB64);
      if (jpegBytes <= 0 || jpegBytes > this.maxJpegBytes) {
        this.statsState.droppedOversizedCount += 1;
        return null;
      }

      if (params.nextBaseline) {
        this.baselineObjects = params.nextBaseline;
      }
      this.statsState.lastPushTimestampMs = params.nowMs;
      this.statsState.keyframesPushed += 1;

      const payload: VisualKeyframePayload = {
        base64Jpeg: cleanedB64,
        jpegBytes,
        camera: params.camera,
        reason: params.reason,
        summary: params.summary,
        ...(params.maxDisplacementMm !== undefined
          ? { maxDisplacementMm: params.maxDisplacementMm }
          : {}),
        objectCount: params.objectCount,
        ...(params.skillState ? { skillState: params.skillState } : {}),
        timestampMs: params.nowMs,
      };

      await this.pushKeyframeFn(payload);
      this.emit('keyframe_pushed', payload);
      return payload;
    } finally {
      this.inFlight = false;
    }
  }
}
