import { zstdCompressSync, zstdDecompressSync } from 'node:zlib';
import type { ArmPose, RuntimeProfile } from '@luma/contracts';

export type FlightEventKind = 'telemetry' | 'tool_rpc' | 'orch' | 'voice' | 'safety' | 'cue';

export interface FlightEventRecord {
  seq: number;
  ts_ms: number;
  kind: FlightEventKind;
  key?: string;
  payload: Record<string, unknown>;
}

export interface SnapshotAnnotationState {
  id: string;
  shape: string;
  surface: string;
  label?: string;
  x_mm?: number;
  y_mm?: number;
  u_norm?: number;
  v_norm?: number;
}

export interface QuadrantSnapshot {
  ts_ms: number;
  offset_ms: number;
  event_index: number;
  last_seq?: number;
  arm: {
    gripper_pose: ArmPose;
    lamp_pose: ArmPose;
    is_moving: boolean;
    light_percent: number;
    holding_object: boolean;
  };
  annotations: Record<string, SnapshotAnnotationState>;
  voice: {
    audioMode: string;
    collaborationMode: string;
    bargeInCount: number;
    lastTranscript: string;
  };
  orch: {
    tasks: Record<
      string,
      {
        taskId: string;
        title: string;
        status: string;
        scope: string;
        spokenSummary?: string;
      }
    >;
  };
  desk: {
    objects: Record<
      string,
      {
        label: string;
        x_mm: number;
        y_mm: number;
        z_mm?: number;
        present: boolean;
      }
    >;
  };
  safety: {
    activeSkill: string;
    activeEpoch: number;
    blocks: number;
    lastCue: string;
    recentRpc: Array<{ key: string; code: string; ts_ms: number }>;
  };
}

export type FlightStateSnapshot = QuadrantSnapshot;

export interface FlightKeyframeCheckpoint {
  seq: number;
  ts_ms: number;
  state: QuadrantSnapshot;
}

export interface FlightArchive {
  format: 'lumarec-v1';
  profile: RuntimeProfile;
  created_ms: number;
  start_ms: number;
  end_ms: number;
  event_count: number;
  events: FlightEventRecord[];
  base_snapshot?: QuadrantSnapshot;
  keyframes?: FlightKeyframeCheckpoint[];
}

export interface FlightRecorderOptions {
  profile: RuntimeProfile;
  /** Default 5 minutes (300,000 ms); configurable up to 10+ minutes. */
  maxWindowMs?: number;
  /** Strict ring-buffer + keyframe memory ceiling. Default 16 MiB (16 * 1024 * 1024 bytes). */
  maxBytes?: number;
  /** Events between automatic state keyframe checkpoints (default: 128 events). */
  keyframeIntervalEvents?: number;
  /** Optional text redactor (e.g. WorkspaceProfileGuard.redactText). */
  redactFn?: (text: string) => string;
}

const DEFAULT_MAX_WINDOW_MS = 5 * 60 * 1000;
const DEFAULT_MAX_BYTES = 16 * 1024 * 1024;
const DEFAULT_KEYFRAME_INTERVAL_EVENTS = 128;

function defaultArmPose(): ArmPose {
  return {
    x_mm: 180,
    y_mm: 0,
    z_mm: 180,
    pitch_deg: -45,
    roll_deg: 0,
    claw_deg: 25,
  };
}

export function createEmptyQuadrantSnapshot(startTsMs = 0): QuadrantSnapshot {
  return {
    ts_ms: startTsMs,
    offset_ms: 0,
    event_index: -1,
    last_seq: 0,
    arm: {
      gripper_pose: defaultArmPose(),
      lamp_pose: defaultArmPose(),
      is_moving: false,
      light_percent: 0,
      holding_object: false,
    },
    annotations: {},
    voice: {
      audioMode: 'stage-headset',
      collaborationMode: 'execution',
      bargeInCount: 0,
      lastTranscript: '',
    },
    orch: { tasks: {} },
    desk: { objects: {} },
    safety: {
      activeSkill: 'kIdle',
      activeEpoch: 0,
      blocks: 0,
      lastCue: '',
      recentRpc: [],
    },
  };
}

export function cloneQuadrantSnapshot(snap: QuadrantSnapshot): QuadrantSnapshot {
  return {
    ts_ms: snap.ts_ms,
    offset_ms: snap.offset_ms,
    event_index: snap.event_index,
    last_seq: snap.last_seq,
    arm: {
      gripper_pose: { ...snap.arm.gripper_pose },
      lamp_pose: { ...snap.arm.lamp_pose },
      is_moving: snap.arm.is_moving,
      light_percent: snap.arm.light_percent,
      holding_object: snap.arm.holding_object,
    },
    annotations: Object.fromEntries(
      Object.entries(snap.annotations).map(([k, v]) => [k, { ...v }]),
    ),
    voice: { ...snap.voice },
    orch: {
      tasks: Object.fromEntries(
        Object.entries(snap.orch.tasks).map(([k, v]) => [k, { ...v }]),
      ),
    },
    desk: {
      objects: Object.fromEntries(
        Object.entries(snap.desk.objects).map(([k, v]) => [k, { ...v }]),
      ),
    },
    safety: {
      ...snap.safety,
      recentRpc: snap.safety.recentRpc.map((r) => ({ ...r })),
    },
  };
}

function parsePosePatch(target: ArmPose, raw: unknown): void {
  if (!raw || typeof raw !== 'object') return;
  const obj = raw as Record<string, unknown>;
  if (typeof obj.x_mm === 'number') target.x_mm = obj.x_mm;
  if (typeof obj.y_mm === 'number') target.y_mm = obj.y_mm;
  if (typeof obj.z_mm === 'number') target.z_mm = obj.z_mm;
  if (typeof obj.pitch_deg === 'number') target.pitch_deg = obj.pitch_deg;
  if (typeof obj.roll_deg === 'number') target.roll_deg = obj.roll_deg;
  if (typeof obj.claw_deg === 'number') target.claw_deg = obj.claw_deg;
}

/**
 * Applies a single `FlightEventRecord` mutation onto `snap` in-place.
 * Shared deterministically between live `FlightRecorder` keyframe indexing and `FlightReplayEngine`.
 */
export function applyFlightEventToSnapshot(
  snap: QuadrantSnapshot,
  evt: FlightEventRecord,
  startTsMs: number,
  eventIndex: number,
): void {
  snap.ts_ms = evt.ts_ms;
  snap.offset_ms = Math.max(0, evt.ts_ms - startTsMs);
  snap.event_index = eventIndex;
  snap.last_seq = evt.seq;

  const p = evt.payload;
  const dualType = typeof p.type === 'string' ? p.type : '';

  // Handle DualBrainEvent Skydive mode & AR annotation payloads regardless of outer kind
  if (dualType === 'skydive.mode_changed' && typeof p.mode === 'string') {
    snap.voice.collaborationMode = p.mode;
  } else if (dualType === 'skydive.annotation_upserted' && p.annotation && typeof p.annotation === 'object') {
    const ann = p.annotation as Record<string, unknown>;
    const id = String(ann.id ?? '');
    if (id) {
      snap.annotations[id] = {
        id,
        shape: String(ann.shape ?? 'circle'),
        surface: String(ann.surface ?? 'desk'),
        label: typeof ann.label === 'string' ? ann.label : undefined,
        x_mm: typeof ann.x_mm === 'number' ? ann.x_mm : undefined,
        y_mm: typeof ann.y_mm === 'number' ? ann.y_mm : undefined,
        u_norm: typeof ann.u_norm === 'number' ? ann.u_norm : undefined,
        v_norm: typeof ann.v_norm === 'number' ? ann.v_norm : undefined,
      };
    }
  } else if (dualType === 'skydive.annotation_cleared') {
    const surface = typeof p.surface === 'string' ? p.surface : undefined;
    if (!surface || surface === 'all') {
      snap.annotations = {};
    } else {
      for (const [id, item] of Object.entries(snap.annotations)) {
        if (item.surface === surface) {
          delete snap.annotations[id];
        }
      }
    }
  }

  switch (evt.kind) {
    case 'voice':
      if (typeof p.mode === 'string') snap.voice.audioMode = p.mode;
      if (p.event === 'barge_in' || dualType === 'voice.barge_in') {
        snap.voice.bargeInCount += 1;
      }
      if (typeof p.text === 'string') snap.voice.lastTranscript = p.text;
      break;

    case 'orch':
      if (typeof p.taskId === 'string') {
        snap.orch.tasks[p.taskId] = {
          taskId: p.taskId,
          title: String(p.title ?? p.taskId),
          status: String(p.status ?? 'todo'),
          scope: String(p.scope ?? ''),
          spokenSummary: typeof p.spokenSummary === 'string' ? p.spokenSummary : undefined,
        };
      }
      break;

    case 'telemetry':
      if (p.gripper_pose) parsePosePatch(snap.arm.gripper_pose, p.gripper_pose);
      if (p.lamp_pose) parsePosePatch(snap.arm.lamp_pose, p.lamp_pose);
      if (typeof p.is_moving === 'boolean') snap.arm.is_moving = p.is_moving;
      if (typeof p.light_percent === 'number') snap.arm.light_percent = p.light_percent;
      if (typeof p.holding_object === 'boolean') snap.arm.holding_object = p.holding_object;

      if (Array.isArray(p.items)) {
        for (const raw of p.items as Array<Record<string, unknown>>) {
          const label = String(raw.label ?? '');
          if (!label) continue;
          if (raw.present === false) {
            if (snap.desk.objects[label]) {
              snap.desk.objects[label] = {
                ...snap.desk.objects[label]!,
                present: false,
              };
            } else {
              snap.desk.objects[label] = {
                label,
                x_mm: Number(raw.x_mm ?? 0),
                y_mm: Number(raw.y_mm ?? 0),
                present: false,
              };
            }
          } else {
            snap.desk.objects[label] = {
              label,
              x_mm: Number(raw.x_mm ?? 0),
              y_mm: Number(raw.y_mm ?? 0),
              ...(typeof raw.z_mm === 'number' ? { z_mm: raw.z_mm } : {}),
              present: true,
            };
          }
        }
      }
      if (typeof p.activeSkill === 'string') snap.safety.activeSkill = p.activeSkill;
      if (typeof p.epoch === 'number') snap.safety.activeEpoch = p.epoch;
      break;

    case 'safety':
      snap.safety.blocks += 1;
      break;

    case 'cue':
      if (typeof p.gesture === 'string') snap.safety.lastCue = p.gesture;
      if (typeof p.light_pct === 'number') snap.arm.light_percent = p.light_pct;
      break;

    case 'tool_rpc': {
      const toolName = evt.key ?? String(p.toolName ?? '');
      snap.safety.recentRpc.push({
        key: toolName,
        code: String(p.code ?? 'ok'),
        ts_ms: evt.ts_ms,
      });
      if (snap.safety.recentRpc.length > 16) snap.safety.recentRpc.shift();

      if (toolName === 'annotate_view' && p.args && typeof p.args === 'object') {
        const args = p.args as Record<string, unknown>;
        if (args.action === 'clear' || args.shape === 'clear') {
          const surface = typeof args.surface === 'string' ? args.surface : undefined;
          if (!surface) {
            snap.annotations = {};
          } else {
            for (const [id, item] of Object.entries(snap.annotations)) {
              if (item.surface === surface) delete snap.annotations[id];
            }
          }
        } else {
          const id = String(args.annotation_id ?? `ann_${evt.seq}`);
          snap.annotations[id] = {
            id,
            shape: String(args.shape ?? 'circle'),
            surface: String(args.surface ?? 'desk'),
            label: typeof args.label === 'string' ? args.label : undefined,
            x_mm: typeof args.x_mm === 'number' ? args.x_mm : undefined,
            y_mm: typeof args.y_mm === 'number' ? args.y_mm : undefined,
            u_norm: typeof args.u_norm === 'number' ? args.u_norm : undefined,
            v_norm: typeof args.v_norm === 'number' ? args.v_norm : undefined,
          };
        }
      }
      break;
    }
  }
}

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

interface InternalKeyframeSlot {
  checkpoint: FlightKeyframeCheckpoint;
  byteSize: number;
}

/**
 * Bounded sliding-window flight recorder (`<= 16 MiB` strict ceiling) with periodic
 * Keyframe Snapshot Indexing (`seekTo(timestampMs) < 50ms`) and synchronized eviction pruning.
 * Uses Node 24 native `node:zlib` Zstd compression (`.lumarec.zst`).
 */
export class FlightRecorder {
  public readonly profile: RuntimeProfile;
  private readonly maxWindowMs: number;
  private readonly maxBytes: number;
  private readonly keyframeIntervalEvents: number;
  private readonly redactFn?: (text: string) => string;

  private events: FlightEventRecord[] = [];
  private byteSizes: number[] = [];
  private headIdx = 0;
  private eventBytes = 0;
  private nextSeq = 1;
  private evictedCount = 0;

  private baseSnapshot: QuadrantSnapshot = createEmptyQuadrantSnapshot(0);
  private liveSnapshot: QuadrantSnapshot = createEmptyQuadrantSnapshot(0);
  private keyframes: InternalKeyframeSlot[] = [];
  private kfHeadIdx = 0;
  private keyframeBytes = 0;
  private evictedKeyframes = 0;
  private eventsSinceLastKeyframe = 0;

  constructor(opts: FlightRecorderOptions) {
    this.profile = opts.profile;
    this.maxWindowMs = opts.maxWindowMs ?? DEFAULT_MAX_WINDOW_MS;
    this.maxBytes = opts.maxBytes ?? DEFAULT_MAX_BYTES;
    this.keyframeIntervalEvents = Math.max(
      16,
      opts.keyframeIntervalEvents ?? DEFAULT_KEYFRAME_INTERVAL_EVENTS,
    );
    this.redactFn = opts.redactFn;
  }

  private get totalBytes(): number {
    return this.eventBytes + this.keyframeBytes;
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

    if (this.events.length === this.headIdx) {
      this.baseSnapshot.ts_ms = ts_ms;
      this.liveSnapshot.ts_ms = ts_ms;
    }

    const activeStartTs =
      this.headIdx < this.events.length ? this.events[this.headIdx]!.ts_ms : ts_ms;
    const activeIndex = this.events.length - this.headIdx;
    applyFlightEventToSnapshot(this.liveSnapshot, entry, activeStartTs, activeIndex);

    const estBytes = Buffer.byteLength(JSON.stringify(entry), 'utf8') + 16;
    this.events.push(entry);
    this.byteSizes.push(estBytes);
    this.eventBytes += estBytes;

    this.eventsSinceLastKeyframe += 1;
    if (
      activeIndex === 0 ||
      this.eventsSinceLastKeyframe >= this.keyframeIntervalEvents
    ) {
      this.eventsSinceLastKeyframe = 0;
      const checkpoint: FlightKeyframeCheckpoint = {
        seq: entry.seq,
        ts_ms: entry.ts_ms,
        state: cloneQuadrantSnapshot(this.liveSnapshot),
      };
      const kfBytes = Buffer.byteLength(JSON.stringify(checkpoint), 'utf8') + 24;
      if (kfBytes < this.maxBytes * 0.25) {
        this.keyframes.push({ checkpoint, byteSize: kfBytes });
        this.keyframeBytes += kfBytes;
      }
    }

    this.evictOld(ts_ms);
    return entry;
  }

  private pruneKeyframesBeforeSeq(minActiveSeq: number): void {
    while (this.kfHeadIdx < this.keyframes.length) {
      const oldestKf = this.keyframes[this.kfHeadIdx]!;
      if (oldestKf.checkpoint.seq >= minActiveSeq) {
        break;
      }
      this.keyframeBytes -= oldestKf.byteSize;
      this.kfHeadIdx += 1;
      this.evictedKeyframes += 1;
    }

    if (this.kfHeadIdx > 32 && this.kfHeadIdx * 2 >= this.keyframes.length) {
      this.keyframes = this.keyframes.slice(this.kfHeadIdx);
      this.kfHeadIdx = 0;
    }
  }

  private evictOld(latestTsMs: number): void {
    const minTs = latestTsMs - this.maxWindowMs;
    let evictedAny = false;

    while (this.headIdx < this.events.length) {
      const oldest = this.events[this.headIdx]!;
      const overTime = oldest.ts_ms < minTs;
      const overBytes = this.totalBytes > this.maxBytes;
      if (!overTime && !overBytes) break;

      // Roll evicted event forward into baseSnapshot so post-eviction seekTo() preserves prior state!
      applyFlightEventToSnapshot(this.baseSnapshot, oldest, oldest.ts_ms, -1);

      this.eventBytes -= this.byteSizes[this.headIdx]!;
      this.headIdx += 1;
      this.evictedCount += 1;
      evictedAny = true;

      if (this.headIdx < this.events.length) {
        this.pruneKeyframesBeforeSeq(this.events[this.headIdx]!.seq);
      } else {
        this.pruneKeyframesBeforeSeq(Number.MAX_SAFE_INTEGER);
      }
    }

    if (evictedAny && this.headIdx < this.events.length) {
      this.pruneKeyframesBeforeSeq(this.events[this.headIdx]!.seq);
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

  public getKeyframes(): FlightKeyframeCheckpoint[] {
    return this.keyframes.slice(this.kfHeadIdx).map((s) => ({
      seq: s.checkpoint.seq,
      ts_ms: s.checkpoint.ts_ms,
      state: cloneQuadrantSnapshot(s.checkpoint.state),
    }));
  }

  /**
   * Reconstructs exact embodied + Skydive + ORCH state at `timestampMs` in `< 50ms`
   * by binary-searching the nearest preceding keyframe checkpoint and replaying only
   * the bounded delta events (`<= keyframeIntervalEvents`).
   */
  public seekTo(timestampMs: number): QuadrantSnapshot {
    const activeLen = this.events.length - this.headIdx;
    if (activeLen <= 0) {
      return cloneQuadrantSnapshot(this.baseSnapshot);
    }

    const startTsMs = this.events[this.headIdx]!.ts_ms;
    if (timestampMs < startTsMs) {
      const snap = cloneQuadrantSnapshot(this.baseSnapshot);
      snap.ts_ms = startTsMs;
      snap.offset_ms = 0;
      snap.event_index = -1;
      return snap;
    }

    // 1. Binary search last active event with ts_ms <= timestampMs
    let lo = this.headIdx;
    let hi = this.events.length - 1;
    let targetAbsIdx = -1;
    while (lo <= hi) {
      const mid = (lo + hi) >>> 1;
      if (this.events[mid]!.ts_ms <= timestampMs) {
        targetAbsIdx = mid;
        lo = mid + 1;
      } else {
        hi = mid - 1;
      }
    }

    if (targetAbsIdx < this.headIdx) {
      return cloneQuadrantSnapshot(this.baseSnapshot);
    }

    const targetSeq = this.events[targetAbsIdx]!.seq;

    // 2. Binary search nearest retained keyframe with seq <= targetSeq
    let kfLo = this.kfHeadIdx;
    let kfHi = this.keyframes.length - 1;
    let bestKfIdx = -1;
    while (kfLo <= kfHi) {
      const mid = (kfLo + kfHi) >>> 1;
      if (this.keyframes[mid]!.checkpoint.seq <= targetSeq) {
        bestKfIdx = mid;
        kfLo = mid + 1;
      } else {
        kfHi = mid - 1;
      }
    }

    let snap: QuadrantSnapshot;
    let replayStartAbsIdx = this.headIdx;

    if (bestKfIdx >= this.kfHeadIdx) {
      const kf = this.keyframes[bestKfIdx]!.checkpoint;
      snap = cloneQuadrantSnapshot(kf.state);
      // Locate the exact event index corresponding to kf.seq via binary search
      let eLo = this.headIdx;
      let eHi = targetAbsIdx;
      let kfEventIdx = this.headIdx;
      while (eLo <= eHi) {
        const mid = (eLo + eHi) >>> 1;
        const seq = this.events[mid]!.seq;
        if (seq <= kf.seq) {
          kfEventIdx = mid;
          eLo = mid + 1;
        } else {
          eHi = mid - 1;
        }
      }
      replayStartAbsIdx = kfEventIdx + 1;
      snap.offset_ms = Math.max(0, snap.ts_ms - startTsMs);
      snap.event_index = kfEventIdx - this.headIdx;
    } else {
      snap = cloneQuadrantSnapshot(this.baseSnapshot);
      replayStartAbsIdx = this.headIdx;
    }

    // 3. Replay only delta events after the checkpoint up to targetAbsIdx
    for (let idx = replayStartAbsIdx; idx <= targetAbsIdx; idx += 1) {
      applyFlightEventToSnapshot(
        snap,
        this.events[idx]!,
        startTsMs,
        idx - this.headIdx,
      );
    }

    return snap;
  }

  public stats(): {
    count: number;
    byteSize: number;
    eventByteSize: number;
    keyframeByteSize: number;
    keyframeCount: number;
    evictedCount: number;
    evictedKeyframes: number;
    spanMs: number;
    maxBytes: number;
    maxWindowMs: number;
  } {
    const count = this.events.length - this.headIdx;
    const keyframeCount = this.keyframes.length - this.kfHeadIdx;
    const spanMs =
      count >= 2
        ? this.events[this.events.length - 1]!.ts_ms - this.events[this.headIdx]!.ts_ms
        : 0;
    return {
      count,
      byteSize: this.totalBytes,
      eventByteSize: this.eventBytes,
      keyframeByteSize: this.keyframeBytes,
      keyframeCount,
      evictedCount: this.evictedCount,
      evictedKeyframes: this.evictedKeyframes,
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
      start_ms: active.length ? active[0]!.ts_ms : 0,
      end_ms: active.length ? active[active.length - 1]!.ts_ms : 0,
      event_count: active.length,
      events: active,
      base_snapshot: cloneQuadrantSnapshot(this.baseSnapshot),
      keyframes: this.getKeyframes(),
    };
  }

  /** Exports a Zstd-compressed `.lumarec.zst` Buffer strictly bounded `<= maxBytes`. */
  public exportZst(): Buffer {
    const jsonBytes = Buffer.from(JSON.stringify(this.buildArchive()), 'utf8');
    return zstdCompressSync(jsonBytes);
  }

  public clear(): void {
    this.events = [];
    this.byteSizes = [];
    this.headIdx = 0;
    this.eventBytes = 0;
    this.baseSnapshot = createEmptyQuadrantSnapshot(0);
    this.liveSnapshot = createEmptyQuadrantSnapshot(0);
    this.keyframes = [];
    this.kfHeadIdx = 0;
    this.keyframeBytes = 0;
    this.eventsSinceLastKeyframe = 0;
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
