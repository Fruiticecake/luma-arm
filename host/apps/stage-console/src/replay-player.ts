import { EventEmitter } from 'node:events';
import {
  applyFlightEventToSnapshot,
  cloneQuadrantSnapshot,
  createEmptyQuadrantSnapshot,
  decodeFlightArchiveZst,
  FlightReplayEngine,
  type FlightArchive,
  type FlightEventRecord,
  type QuadrantSnapshot,
} from '@luma/flight-recorder';

export const REPLAY_SPEEDS = [0.5, 1, 2, 4] as const;
export type ReplaySpeed = (typeof REPLAY_SPEEDS)[number];

export type ReplayMarkerCategory =
  | 'tool_rpc'
  | 'safety_block'
  | 'human_override'
  | 'emergency_stop';

export type ReplayMarkerSeverity = 'accent' | 'warn' | 'danger';

export interface ReplayTimelineMarker {
  id: string;
  seq: number;
  eventIndex: number;
  tsMs: number;
  offsetMs: number;
  /** Normalized `[0..1]` timeline position for scrubber pin placement. */
  progressRatio: number;
  category: ReplayMarkerCategory;
  severity: ReplayMarkerSeverity;
  label: string;
  detail?: string;
}

export interface ReplayFrameState {
  isReplayActive: boolean;
  isControlQuarantined: boolean;
  isPlaying: boolean;
  speed: ReplaySpeed;
  currentOffsetMs: number;
  durationMs: number;
  currentEventIndex: number;
  totalEvents: number;
  currentEvent: FlightEventRecord | null;
  snapshot: QuadrantSnapshot;
}

export interface OutboundControlGuardResult {
  allowed: boolean;
  reason?: 'REPLAY_MODE_CONTROL_QUARANTINED';
}

export interface ReplayPlayerControllerOptions {
  archive?: FlightArchive;
  zstBytes?: Uint8Array;
  initialSpeed?: ReplaySpeed;
  /** When true, enforces outbound control quarantine even before an archive is loaded. */
  forceOfflineQuarantine?: boolean;
}

const SAFETY_HIGHLIGHT_CATEGORIES = new Set<ReplayMarkerCategory>([
  'safety_block',
  'human_override',
  'emergency_stop',
]);

function isValidReplaySpeed(val: number): val is ReplaySpeed {
  return (REPLAY_SPEEDS as readonly number[]).includes(val);
}

/**
 * Inspects a `FlightArchive` and extracts navigable timeline anchor markers for:
 *  - `emergency_stop` (`run_skill('stop')`, `kws_stop`, `estop`)
 *  - `human_override` (`skydive.human_override`, `human_override` tool)
 *  - `safety_block` (`SafetyGuard`, `kBusy`/`busy`, `stale_epoch`, `keep_out_zone`, `skydive.tool_blocked`)
 *  - `tool_rpc` (normal embodied/ORCH tool invocations)
 */
export function extractReplayMarkers(archive: FlightArchive): ReplayTimelineMarker[] {
  const sortedEvents = [...archive.events].sort(
    (a, b) => a.ts_ms - b.ts_ms || a.seq - b.seq,
  );
  if (sortedEvents.length === 0) return [];

  const startMs = sortedEvents[0]!.ts_ms;
  const endMs = sortedEvents[sortedEvents.length - 1]!.ts_ms;
  const durationMs = Math.max(0, endMs - startMs);

  const markers: ReplayTimelineMarker[] = [];

  for (let i = 0; i < sortedEvents.length; i += 1) {
    const evt = sortedEvents[i]!;
    const p = evt.payload ?? {};
    const dualType = typeof p.type === 'string' ? p.type : '';
    const toolName = String(evt.key ?? p.toolName ?? p.tool ?? '');
    const args =
      p.args && typeof p.args === 'object'
        ? (p.args as Record<string, unknown>)
        : {};
    const code = typeof p.code === 'string' ? p.code : '';
    const offsetMs = Math.max(0, evt.ts_ms - startMs);
    const progressRatio =
      durationMs > 0
        ? Math.min(1, Math.max(0, offsetMs / durationMs))
        : sortedEvents.length > 1
          ? i / (sortedEvents.length - 1)
          : 0;

    // 1. Emergency stop anchor
    const isStopSkill =
      toolName === 'run_skill' && (args.skill === 'stop' || p.skill === 'stop');
    const isEstopEvent =
      code === 'estop' ||
      p.event === 'kws_stop' ||
      p.reason === 'emergency_stop' ||
      p.skill === 'stop';
    if (isStopSkill || isEstopEvent) {
      markers.push({
        id: `mkr_${evt.seq}`,
        seq: evt.seq,
        eventIndex: i,
        tsMs: evt.ts_ms,
        offsetMs,
        progressRatio,
        category: 'emergency_stop',
        severity: 'danger',
        label: 'E-STOP 急停',
        detail: String(p.reason ?? args.reason ?? p.event ?? 'run_skill(stop)'),
      });
      continue;
    }

    // 2. Skydive Anti-Fight human_override anchor
    if (dualType === 'skydive.human_override' || toolName === 'human_override') {
      markers.push({
        id: `mkr_${evt.seq}`,
        seq: evt.seq,
        eventIndex: i,
        tsMs: evt.ts_ms,
        offsetMs,
        progressRatio,
        category: 'human_override',
        severity: 'danger',
        label: `HUMAN OVERRIDE (${String(p.source ?? 'esc')})`,
        detail:
          typeof p.elapsedMs === 'number'
            ? `${p.elapsedMs}ms`
            : String(p.reason ?? 'override'),
      });
      continue;
    }

    // 3. Safety customs / Guidance gate / kBusy block anchor
    const isSafetyKind =
      evt.kind === 'safety' && dualType !== 'skydive.human_override_resumed';
    const isGuidanceBlock = dualType === 'skydive.tool_blocked';
    const isRpcRejected =
      evt.kind === 'tool_rpc' &&
      ((code !== '' && code !== 'ok') || p.ok === false || p.blocked === true);

    if (isSafetyKind || isGuidanceBlock || isRpcRejected) {
      const reasonText = String(
        p.reason ?? (code || p.error || p.violation || dualType || 'safety_intercept'),
      );
      const isDanger =
        code === 'safety_blocked' ||
        code === 'keep_out_zone' ||
        reasonText.toLowerCase().includes('z_floor') ||
        reasonText.toLowerCase().includes('yaw') ||
        reasonText.toLowerCase().includes('keep_out');
      markers.push({
        id: `mkr_${evt.seq}`,
        seq: evt.seq,
        eventIndex: i,
        tsMs: evt.ts_ms,
        offsetMs,
        progressRatio,
        category: 'safety_block',
        severity: isDanger ? 'danger' : 'warn',
        label: toolName
          ? `INTERCEPT [${toolName}]`
          : code
            ? `SAFETY [${code}]`
            : 'SAFETY BLOCK',
        detail: reasonText,
      });
      continue;
    }

    // 4. Standard Tool RPC anchor
    if (evt.kind === 'tool_rpc' || dualType === 'embodied.tool_invoked') {
      markers.push({
        id: `mkr_${evt.seq}`,
        seq: evt.seq,
        eventIndex: i,
        tsMs: evt.ts_ms,
        offsetMs,
        progressRatio,
        category: 'tool_rpc',
        severity: 'accent',
        label: `TOOL ${toolName || 'rpc'}`,
        detail: code || 'ok',
      });
    }
  }

  return markers;
}

/**
 * Zero-internet offline `.lumarec.zst` blackbox replay controller (`F32`).
 *
 * Capabilities:
 *  - Loads `FlightArchive` or `.lumarec.zst` bytes cleanly with `< 50ms` keyframe-indexed seeking.
 *  - `0.5x / 1x / 2x / 4x` multi-speed virtual clock advancement (`tick(deltaWallMs)`).
 *  - Exact single-step forward/backward event inspection (`stepForward()`, `stepBackward()`),
 *    preserving deterministic 1-by-1 stepping even when multiple events share identical millisecond timestamps.
 *  - Automatic extraction & one-click jump to `tool_rpc`, `safety_block` (`SafetyGuard`/`kBusy`),
 *    `human_override`, and `emergency_stop` timeline markers.
 *  - Hard outbound control quarantine (`guardOutboundControl`) guaranteeing `0` live physical/network
 *    control RPC leaks while in replay mode.
 */
export class ReplayPlayerController extends EventEmitter {
  private engine: FlightReplayEngine | null = null;
  private markersList: ReplayTimelineMarker[] = [];
  private readonly markerById = new Map<string, ReplayTimelineMarker>();
  private readonly indexCheckpoints = new Map<number, QuadrantSnapshot>();
  private readonly indexCheckpointStride = 64;

  private playing = false;
  private currentSpeed: ReplaySpeed;
  private offsetMs = 0;
  private eventIdx = -1;
  private currentSnap: QuadrantSnapshot = createEmptyQuadrantSnapshot(0);
  private readonly forceOfflineQuarantine: boolean;
  private quarantinedAttempts = 0;

  constructor(opts: ReplayPlayerControllerOptions = {}) {
    super();
    const initSpeed = opts.initialSpeed ?? 1;
    if (!isValidReplaySpeed(initSpeed)) {
      throw new Error(`Unsupported replay speed: ${String(initSpeed)}`);
    }
    this.currentSpeed = initSpeed;
    this.forceOfflineQuarantine = opts.forceOfflineQuarantine ?? false;

    if (opts.zstBytes) {
      this.loadZst(opts.zstBytes);
    } else if (opts.archive) {
      this.loadArchive(opts.archive);
    }
  }

  public static fromArchive(
    archive: FlightArchive,
    opts?: Omit<ReplayPlayerControllerOptions, 'archive' | 'zstBytes'>,
  ): ReplayPlayerController {
    return new ReplayPlayerController({ ...opts, archive });
  }

  public static fromZst(
    zstBytes: Uint8Array,
    opts?: Omit<ReplayPlayerControllerOptions, 'archive' | 'zstBytes'>,
  ): ReplayPlayerController {
    return new ReplayPlayerController({ ...opts, zstBytes });
  }

  public loadZst(zstBytes: Uint8Array): ReplayFrameState {
    const archive = decodeFlightArchiveZst(zstBytes);
    return this.loadArchive(archive);
  }

  public loadArchive(archive: FlightArchive): ReplayFrameState {
    this.playing = false;
    this.engine = new FlightReplayEngine(archive);
    this.markersList = extractReplayMarkers(this.engine.archive);
    this.markerById.clear();
    for (const m of this.markersList) {
      this.markerById.set(m.id, m);
    }
    this.indexCheckpoints.clear();

    // Hydrate archive keyframe checkpoints by event index for < 50ms exact-index stepping too
    const sorted = this.engine.archive.events;
    if (this.engine.archive.keyframes?.length && sorted.length > 0) {
      const seqToIdx = new Map<number, number>();
      for (let i = 0; i < sorted.length; i += 1) {
        seqToIdx.set(sorted[i]!.seq, i);
      }
      for (const kf of this.engine.archive.keyframes) {
        const idx = seqToIdx.get(kf.seq);
        if (idx !== undefined) {
          const cloned = cloneQuadrantSnapshot(kf.state);
          cloned.offset_ms = Math.max(0, cloned.ts_ms - this.engine.archive.start_ms);
          cloned.event_index = idx;
          this.indexCheckpoints.set(idx, cloned);
        }
      }
    }

    this.offsetMs = 0;
    this.eventIdx = -1;
    this.currentSnap = this.reconstructAtEventIndex(-1);
    const frame = this.getState();
    this.emit('archive_loaded', {
      archive: this.engine.archive,
      markers: this.markers,
      state: frame,
    });
    this.emit('frame', frame);
    return frame;
  }

  public unloadArchive(): void {
    this.playing = false;
    this.engine = null;
    this.markersList = [];
    this.markerById.clear();
    this.indexCheckpoints.clear();
    this.offsetMs = 0;
    this.eventIdx = -1;
    this.currentSnap = createEmptyQuadrantSnapshot(0);
    this.emit('archive_unloaded');
  }

  public get isReplayActive(): boolean {
    return this.engine !== null || this.forceOfflineQuarantine;
  }

  /**
   * True whenever replay / offline mode is active: outbound live physical or ORCH
   * control RPCs MUST be blocked.
   */
  public get isControlQuarantined(): boolean {
    return this.isReplayActive;
  }

  public get quarantinedControlAttempts(): number {
    return this.quarantinedAttempts;
  }

  /**
   * Hard isolation gate preventing any accidental live physical arm, relay, audio, or ORCH
   * control command from leaking onto live transports while inspecting a replay archive.
   */
  public guardOutboundControl(command: unknown): OutboundControlGuardResult {
    if (this.isControlQuarantined) {
      this.quarantinedAttempts += 1;
      this.emit('control_quarantined', {
        command,
        attempts: this.quarantinedAttempts,
      });
      return {
        allowed: false,
        reason: 'REPLAY_MODE_CONTROL_QUARANTINED',
      };
    }
    return { allowed: true };
  }

  public get isPlaying(): boolean {
    return this.playing;
  }

  public get speed(): ReplaySpeed {
    return this.currentSpeed;
  }

  public get durationMs(): number {
    return this.engine?.durationMs ?? 0;
  }

  public get currentOffsetMs(): number {
    return this.offsetMs;
  }

  public get currentEventIndex(): number {
    return this.eventIdx;
  }

  public get totalEvents(): number {
    return this.engine?.archive.events.length ?? 0;
  }

  public get markers(): readonly ReplayTimelineMarker[] {
    return this.markersList;
  }

  public get safetyMarkers(): ReplayTimelineMarker[] {
    return this.markersList.filter((m) => SAFETY_HIGHLIGHT_CATEGORIES.has(m.category));
  }

  public setSpeed(nextSpeed: ReplaySpeed): ReplaySpeed {
    if (!isValidReplaySpeed(nextSpeed)) {
      throw new Error(
        `Invalid replay speed ${String(nextSpeed)}; supported speeds: ${REPLAY_SPEEDS.join(', ')}`,
      );
    }
    this.currentSpeed = nextSpeed;
    this.emit('speed_changed', this.currentSpeed);
    return this.currentSpeed;
  }

  public play(): ReplayFrameState {
    if (!this.engine) {
      return this.getState();
    }
    // If already sitting at the end of the timeline, restart from 0ms automatically
    if (
      this.totalEvents > 0 &&
      this.offsetMs >= this.durationMs &&
      this.eventIdx >= this.totalEvents - 1
    ) {
      this.seek(0);
    }
    this.playing = true;
    const state = this.getState();
    this.emit('play_state_changed', { isPlaying: true, speed: this.currentSpeed });
    return state;
  }

  public pause(): ReplayFrameState {
    if (this.playing) {
      this.playing = false;
      this.emit('play_state_changed', { isPlaying: false, speed: this.currentSpeed });
    }
    return this.getState();
  }

  public togglePlay(): ReplayFrameState {
    return this.playing ? this.pause() : this.play();
  }

  /**
   * Advances the virtual replay clock by `deltaWallMs * speed`.
   * Automatically pauses and emits `'ended'` upon reaching `durationMs`.
   */
  public tick(deltaWallMs: number): ReplayFrameState {
    if (!this.playing || !this.engine) {
      return this.getState();
    }
    const safeDelta = Math.max(0, deltaWallMs);
    const dur = this.durationMs;

    if (dur === 0 && this.totalEvents > 0) {
      // Zero-span archive: advance directly to final event and finish
      const state = this.seekToEventIndex(this.totalEvents - 1, true);
      this.playing = false;
      this.emit('ended', this.getState());
      return state;
    }

    const nextOffset = Math.min(dur, this.offsetMs + safeDelta * this.currentSpeed);
    this.applySeekOffset(nextOffset);

    if (nextOffset >= dur) {
      this.playing = false;
      this.emit('play_state_changed', { isPlaying: false, speed: this.currentSpeed });
      this.emit('ended', this.getState());
    }

    const state = this.getState();
    this.emit('frame', state);
    return state;
  }

  /**
   * Random-access timeline scrubber seek (`0 .. durationMs`) backed by `< 50ms` keyframe checkpoints.
   */
  public seek(targetOffsetMs: number): ReplayFrameState {
    if (!this.engine) {
      return this.getState();
    }
    this.applySeekOffset(targetOffsetMs);
    const state = this.getState();
    this.emit('frame', state);
    return state;
  }

  /**
   * Steps forward by exactly 1 recorded event (pausing continuous playback).
   */
  public stepForward(): ReplayFrameState {
    this.pause();
    if (!this.engine || this.totalEvents === 0) {
      return this.getState();
    }
    const nextIdx = Math.min(this.totalEvents - 1, this.eventIdx + 1);
    return this.seekToEventIndex(nextIdx);
  }

  /**
   * Steps backward by exactly 1 recorded event (down to `-1` initial base snapshot, pausing playback).
   */
  public stepBackward(): ReplayFrameState {
    this.pause();
    if (!this.engine) {
      return this.getState();
    }
    const prevIdx = Math.max(-1, this.eventIdx - 1);
    return this.seekToEventIndex(prevIdx);
  }

  /**
   * Jumps directly to a specific recorded event index (`-1 .. totalEvents - 1`).
   */
  public seekToEventIndex(
    targetIdx: number,
    keepPlaying = false,
  ): ReplayFrameState {
    if (!keepPlaying) {
      this.pause();
    }
    if (!this.engine) {
      return this.getState();
    }
    const clampedIdx = Math.max(-1, Math.min(this.totalEvents - 1, Math.floor(targetIdx)));
    this.currentSnap = this.reconstructAtEventIndex(clampedIdx);
    this.eventIdx = clampedIdx;
    this.offsetMs =
      clampedIdx >= 0
        ? Math.max(
            0,
            this.engine.archive.events[clampedIdx]!.ts_ms - this.engine.archive.start_ms,
          )
        : 0;
    const state = this.getState();
    this.emit('frame', state);
    return state;
  }

  /**
   * Jumps directly to a timeline marker by `markerId`.
   */
  public jumpToMarker(markerId: string): ReplayFrameState | null {
    const marker = this.markerById.get(markerId);
    if (!marker || !this.engine) return null;
    const state = this.seekToEventIndex(marker.eventIndex);
    this.emit('marker_selected', marker);
    return state;
  }

  /**
   * Jumps to the next safety / `human_override` / `emergency_stop` marker after the current event
   * (wrapping around to the first safety marker once past the last one).
   */
  public jumpToNextSafetyMarker(): {
    marker: ReplayTimelineMarker;
    state: ReplayFrameState;
  } | null {
    const safety = this.safetyMarkers;
    if (safety.length === 0 || !this.engine) return null;
    const next =
      safety.find((m) => m.eventIndex > this.eventIdx) ?? safety[0]!;
    const state = this.seekToEventIndex(next.eventIndex);
    this.emit('marker_selected', next);
    return { marker: next, state };
  }

  public getState(): ReplayFrameState {
    const evs = this.engine?.archive.events ?? [];
    const currentEvent =
      this.eventIdx >= 0 && this.eventIdx < evs.length ? evs[this.eventIdx]! : null;
    return {
      isReplayActive: this.isReplayActive,
      isControlQuarantined: this.isControlQuarantined,
      isPlaying: this.playing,
      speed: this.currentSpeed,
      currentOffsetMs: this.offsetMs,
      durationMs: this.durationMs,
      currentEventIndex: this.eventIdx,
      totalEvents: evs.length,
      currentEvent,
      snapshot: cloneQuadrantSnapshot(this.currentSnap),
    };
  }

  private applySeekOffset(rawOffsetMs: number): void {
    if (!this.engine) return;
    const clamped = Math.max(0, Math.min(this.durationMs, rawOffsetMs));
    const snap = this.engine.seek(clamped);
    this.offsetMs = clamped;
    this.eventIdx = snap.event_index;
    this.currentSnap = snap;
  }

  private reconstructAtEventIndex(targetIdx: number): QuadrantSnapshot {
    if (!this.engine) {
      return createEmptyQuadrantSnapshot(0);
    }
    const arch = this.engine.archive;
    const base = arch.base_snapshot
      ? cloneQuadrantSnapshot(arch.base_snapshot)
      : createEmptyQuadrantSnapshot(arch.start_ms);

    if (targetIdx < 0 || arch.events.length === 0) {
      base.ts_ms = arch.start_ms;
      base.offset_ms = 0;
      base.event_index = -1;
      return base;
    }

    let bestIdx = -1;
    let bestSnap: QuadrantSnapshot | null = null;
    for (const [idx, snap] of this.indexCheckpoints.entries()) {
      if (idx <= targetIdx && idx > bestIdx) {
        bestIdx = idx;
        bestSnap = snap;
      }
    }

    const work = bestSnap ? cloneQuadrantSnapshot(bestSnap) : base;
    const startIdx = bestSnap ? bestIdx + 1 : 0;

    for (let i = startIdx; i <= targetIdx; i += 1) {
      applyFlightEventToSnapshot(work, arch.events[i]!, arch.start_ms, i);
      if (
        i > 0 &&
        i % this.indexCheckpointStride === 0 &&
        !this.indexCheckpoints.has(i)
      ) {
        this.indexCheckpoints.set(i, cloneQuadrantSnapshot(work));
      }
    }
    return work;
  }
}
