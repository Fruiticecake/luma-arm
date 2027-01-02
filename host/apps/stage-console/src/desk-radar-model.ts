import type { ArmPose, SkydiveAnnotationItem } from '@luma/contracts';

export interface DeskRadarSafetyLimits {
  lowTorqueRadiusMm: number;
  maxReachRadiusMm: number;
  yawMinDeg: number;
  yawMaxDeg: number;
  yawWarnMarginDeg: number;
  zMinFloorMm: number;
  xMinMm: number;
  xMaxMm: number;
  yMinMm: number;
  yMaxMm: number;
  maxTrailPoints: number;
  minTrailStepMm: number;
}

export const DEFAULT_DESK_RADAR_LIMITS: Readonly<DeskRadarSafetyLimits> = {
  lowTorqueRadiusMm: 250,
  maxReachRadiusMm: 420,
  yawMinDeg: -115,
  yawMaxDeg: 28,
  yawWarnMarginDeg: 4,
  zMinFloorMm: 60,
  xMinMm: 80,
  xMaxMm: 400,
  yMinMm: -260,
  yMaxMm: 400,
  maxTrailPoints: 120,
  minTrailStepMm: 1.5,
};

export interface DeskRadarWorldBounds {
  /** Minimum X shown behind base so `-115°` yaw wall is visible (default: `-135` mm). */
  viewXMinMm: number;
  /** Maximum X shown forward on desk (default: `445` mm). */
  viewXMaxMm: number;
  /** Minimum Y shown on right (`+yaw`) side (default: `-300` mm). */
  viewYMinMm: number;
  /** Maximum Y shown on left (`-yaw`) side (default: `380` mm). */
  viewYMaxMm: number;
  paddingPx: number;
}

export const DEFAULT_DESK_RADAR_BOUNDS: Readonly<DeskRadarWorldBounds> = {
  viewXMinMm: -135,
  viewXMaxMm: 445,
  viewYMinMm: -300,
  viewYMaxMm: 380,
  paddingPx: 16,
};

export interface DeskRadarViewport {
  widthPx: number;
  heightPx: number;
  /** Strictly isotropic pixels-per-millimeter scale (`scaleX === scaleY`). */
  pxPerMm: number;
  /** Pixel coordinates of NexArm base origin `(x_mm = 0, y_mm = 0)`. */
  originPx: { x: number; y: number };
  bounds: DeskRadarWorldBounds;
}

export type DeskKeepOutZone =
  | {
      id: string;
      kind: 'circle';
      x_mm: number;
      y_mm: number;
      radius_mm: number;
      label?: string;
    }
  | {
      id: string;
      kind: 'rect';
      x_min_mm: number;
      x_max_mm: number;
      y_min_mm: number;
      y_max_mm: number;
      label?: string;
    };

export interface DeskRadarObjectItem {
  label: string;
  x_mm: number;
  y_mm: number;
  z_mm?: number;
  radius_mm?: number;
  present: boolean;
  toppled?: boolean;
}

export interface DeskRadarDropSlot {
  id: string;
  label: string;
  x_mm: number;
  y_mm: number;
  radius_mm: number;
}

export const DEFAULT_DESK_DROP_SLOTS: readonly DeskRadarDropSlot[] = [
  { id: 'slot_0', label: 'Slot A', x_mm: 300, y_mm: -20, radius_mm: 35 },
  { id: 'slot_1', label: 'Slot B', x_mm: 300, y_mm: 70, radius_mm: 35 },
];

export interface DeskRadarSpotlightState {
  active: boolean;
  x_mm: number;
  y_mm: number;
  light_pct: number;
  cone_radius_mm: number;
}

export interface TcpTrailPoint {
  x_mm: number;
  y_mm: number;
  z_mm: number;
  ts_ms: number;
  holding_object: boolean;
}

export interface YawWallSectorGeometry {
  originPx: { x: number; y: number };
  lowTorqueRadiusPx: number;
  maxReachRadiusPx: number;
  /** Canvas clockwise start angle (radians) for allowed yaw sector (`yawMinDeg = -115°`). */
  allowedStartRad: number;
  /** Canvas clockwise end angle (radians) for allowed yaw sector (`yawMaxDeg = +28°`). */
  allowedEndRad: number;
  /** Ray endpoint on max-reach circle for `yawMinDeg` (`-115°`). */
  minWallEndPx: { x: number; y: number };
  /** Ray endpoint on max-reach circle for `yawMaxDeg` (`+28°`). */
  maxWallEndPx: { x: number; y: number };
}

export interface SpotlightConeGeometry {
  sourcePx: { x: number; y: number };
  targetPx: { x: number; y: number };
  targetRadiusPx: number;
  leftEdgePx: { x: number; y: number };
  rightEdgePx: { x: number; y: number };
  lightPct: number;
}

export interface PoseSafetyEvaluation {
  level: 'ok' | 'warn' | 'danger';
  radiusMm: number;
  yawDeg: number;
  inLowTorqueComfort: boolean;
  violatedKeepOutZoneId: string | null;
  reasons: string[];
}

/**
 * Computes an isotropic 2D top-down radar viewport mapping NexArm world coordinates (`mm`)
 * into canvas pixels:
 *  - `+X` (forward on desk) maps to UP on canvas (`-py`)
 *  - `+Y` (left side, `-yaw`) maps to LEFT on canvas (`-px`)
 *  - `-Y` (right side, `+yaw`, `+28°` wall) maps to RIGHT on canvas (`+px`)
 */
export function createRadarViewport(
  widthPx: number,
  heightPx: number,
  partialBounds: Partial<DeskRadarWorldBounds> = {},
): DeskRadarViewport {
  const bounds: DeskRadarWorldBounds = {
    ...DEFAULT_DESK_RADAR_BOUNDS,
    ...partialBounds,
  };
  const safeW = Math.max(64, widthPx);
  const safeH = Math.max(64, heightPx);
  const xSpanMm = Math.max(100, bounds.viewXMaxMm - bounds.viewXMinMm);
  const ySpanMm = Math.max(100, bounds.viewYMaxMm - bounds.viewYMinMm);

  const usableW = Math.max(32, safeW - bounds.paddingPx * 2);
  const usableH = Math.max(32, safeH - bounds.paddingPx * 2);
  const pxPerMm = Math.min(usableW / ySpanMm, usableH / xSpanMm);

  const renderedWorldW = ySpanMm * pxPerMm;
  const renderedWorldH = xSpanMm * pxPerMm;
  const leftMarginPx = (safeW - renderedWorldW) * 0.5;
  const topMarginPx = (safeH - renderedWorldH) * 0.5;

  // Top of rendered box corresponds to x = viewXMaxMm; left corresponds to y = viewYMaxMm (+Y left)
  const originX = leftMarginPx + bounds.viewYMaxMm * pxPerMm;
  const originY = topMarginPx + bounds.viewXMaxMm * pxPerMm;

  return {
    widthPx: safeW,
    heightPx: safeH,
    pxPerMm,
    originPx: { x: originX, y: originY },
    bounds,
  };
}

export function worldMmToRadarPx(
  vp: DeskRadarViewport,
  x_mm: number,
  y_mm: number,
): { x: number; y: number } {
  return {
    x: vp.originPx.x - y_mm * vp.pxPerMm,
    y: vp.originPx.y - x_mm * vp.pxPerMm,
  };
}

export function radarPxToWorldMm(
  vp: DeskRadarViewport,
  px: number,
  py: number,
): { x_mm: number; y_mm: number } {
  return {
    x_mm: (vp.originPx.y - py) / vp.pxPerMm,
    y_mm: (vp.originPx.x - px) / vp.pxPerMm,
  };
}

/**
 * Matches C++ `luma::safety::SafetyGuard::computeBaseYawDeg`:
 * `Y < 0` is positive yaw (`+deg`), formula `atan2(-y_mm, x_mm) * 180 / pi`.
 */
export function computeBaseYawDeg(x_mm: number, y_mm: number): number {
  if (Math.abs(x_mm) < 1e-6 && Math.abs(y_mm) < 1e-6) {
    return 0;
  }
  return (Math.atan2(-y_mm, x_mm) * 180) / Math.PI;
}

export function computeHorizontalRadiusMm(x_mm: number, y_mm: number): number {
  return Math.hypot(x_mm, y_mm);
}

/**
 * Converts NexArm base yaw (`0°` = `+X` up, `+deg` = `-Y` clockwise right) into HTML5 Canvas
 * `ctx.arc` angle in radians (`0 rad` = `+px` 3 o'clock, clockwise positive).
 */
export function yawDegToCanvasRad(yawDeg: number): number {
  return (yawDeg * Math.PI) / 180 - Math.PI * 0.5;
}

export function polarYawRadiusToWorldMm(
  yawDeg: number,
  radiusMm: number,
): { x_mm: number; y_mm: number } {
  const rad = (yawDeg * Math.PI) / 180;
  return {
    x_mm: radiusMm * Math.cos(rad),
    y_mm: -radiusMm * Math.sin(rad),
  };
}

export function polarYawRadiusToRadarPx(
  vp: DeskRadarViewport,
  yawDeg: number,
  radiusMm: number,
): { x: number; y: number } {
  const w = polarYawRadiusToWorldMm(yawDeg, radiusMm);
  return worldMmToRadarPx(vp, w.x_mm, w.y_mm);
}

export function computeYawWallSector(
  vp: DeskRadarViewport,
  limits: Pick<
    DeskRadarSafetyLimits,
    'lowTorqueRadiusMm' | 'maxReachRadiusMm' | 'yawMinDeg' | 'yawMaxDeg'
  > = DEFAULT_DESK_RADAR_LIMITS,
): YawWallSectorGeometry {
  return {
    originPx: { ...vp.originPx },
    lowTorqueRadiusPx: limits.lowTorqueRadiusMm * vp.pxPerMm,
    maxReachRadiusPx: limits.maxReachRadiusMm * vp.pxPerMm,
    allowedStartRad: yawDegToCanvasRad(limits.yawMinDeg),
    allowedEndRad: yawDegToCanvasRad(limits.yawMaxDeg),
    minWallEndPx: polarYawRadiusToRadarPx(vp, limits.yawMinDeg, limits.maxReachRadiusMm),
    maxWallEndPx: polarYawRadiusToRadarPx(vp, limits.yawMaxDeg, limits.maxReachRadiusMm),
  };
}

export function isPointInKeepOutZone(
  x_mm: number,
  y_mm: number,
  zone: DeskKeepOutZone,
): boolean {
  if (zone.kind === 'circle') {
    return Math.hypot(x_mm - zone.x_mm, y_mm - zone.y_mm) <= zone.radius_mm;
  }
  const minX = Math.min(zone.x_min_mm, zone.x_max_mm);
  const maxX = Math.max(zone.x_min_mm, zone.x_max_mm);
  const minY = Math.min(zone.y_min_mm, zone.y_max_mm);
  const maxY = Math.max(zone.y_min_mm, zone.y_max_mm);
  return x_mm >= minX && x_mm <= maxX && y_mm >= minY && y_mm <= maxY;
}

export function evaluatePoseSafetyStatus(
  pose: Pick<ArmPose, 'x_mm' | 'y_mm' | 'z_mm'>,
  keepOutZones: readonly DeskKeepOutZone[] = [],
  limits: DeskRadarSafetyLimits = DEFAULT_DESK_RADAR_LIMITS,
): PoseSafetyEvaluation {
  const radiusMm = Math.round(computeHorizontalRadiusMm(pose.x_mm, pose.y_mm) * 100) / 100;
  const yawDeg = Math.round(computeBaseYawDeg(pose.x_mm, pose.y_mm) * 100) / 100;
  const inLowTorqueComfort = radiusMm <= limits.lowTorqueRadiusMm;

  const reasons: string[] = [];
  let level: 'ok' | 'warn' | 'danger' = 'ok';
  let violatedKeepOutZoneId: string | null = null;

  const promote = (next: 'warn' | 'danger') => {
    if (next === 'danger') level = 'danger';
    else if (level === 'ok') level = 'warn';
  };

  if (radiusMm > limits.maxReachRadiusMm) {
    promote('danger');
    reasons.push(`reach_exceeded(${radiusMm}mm>${limits.maxReachRadiusMm}mm)`);
  } else if (!inLowTorqueComfort) {
    promote('warn');
    reasons.push(`high_torque_ring(${radiusMm}mm>${limits.lowTorqueRadiusMm}mm)`);
  }

  if (radiusMm > 1e-3) {
    if (yawDeg > limits.yawMaxDeg || yawDeg < limits.yawMinDeg) {
      promote('danger');
      reasons.push(
        `yaw_wall_violation(${yawDeg}° outside [${limits.yawMinDeg}°, +${limits.yawMaxDeg}°])`,
      );
    } else if (
      yawDeg >= limits.yawMaxDeg - limits.yawWarnMarginDeg ||
      yawDeg <= limits.yawMinDeg + limits.yawWarnMarginDeg
    ) {
      promote('warn');
      reasons.push(`yaw_wall_near(${yawDeg}°)`);
    }
  }

  if (pose.z_mm < limits.zMinFloorMm) {
    promote('danger');
    reasons.push(`z_floor_violation(${pose.z_mm}mm<${limits.zMinFloorMm}mm)`);
  } else if (pose.z_mm < limits.zMinFloorMm + 15) {
    promote('warn');
    reasons.push(`z_floor_near(${pose.z_mm}mm)`);
  }

  for (const zone of keepOutZones) {
    if (isPointInKeepOutZone(pose.x_mm, pose.y_mm, zone)) {
      promote('danger');
      violatedKeepOutZoneId = zone.id;
      reasons.push(`keep_out_zone(${zone.label ?? zone.id})`);
      break;
    }
  }

  return {
    level,
    radiusMm,
    yawDeg,
    inLowTorqueComfort,
    violatedKeepOutZoneId,
    reasons,
  };
}

/**
 * Appends a new gripper TCP sample to the historical trajectory trail if it moved by at least
 * `minStepMm`, trimming oldest samples so the ring buffer never exceeds `maxPoints`.
 */
export function appendTcpTrailPoint(
  existing: readonly TcpTrailPoint[],
  nextPoint: TcpTrailPoint,
  maxPoints = DEFAULT_DESK_RADAR_LIMITS.maxTrailPoints,
  minStepMm = DEFAULT_DESK_RADAR_LIMITS.minTrailStepMm,
): TcpTrailPoint[] {
  const cap = Math.max(2, Math.floor(maxPoints));
  if (existing.length > 0) {
    const prev = existing[existing.length - 1]!;
    const distMm = Math.hypot(
      nextPoint.x_mm - prev.x_mm,
      nextPoint.y_mm - prev.y_mm,
      nextPoint.z_mm - prev.z_mm,
    );
    if (distMm < minStepMm && prev.holding_object === nextPoint.holding_object) {
      return [...existing];
    }
  }
  const updated = [...existing, { ...nextPoint }];
  if (updated.length > cap) {
    return updated.slice(updated.length - cap);
  }
  return updated;
}

export function computeSpotlightConeGeometry(
  vp: DeskRadarViewport,
  lampSourceMm: { x_mm: number; y_mm: number },
  spotlight: DeskRadarSpotlightState,
): SpotlightConeGeometry | null {
  if (!spotlight.active || spotlight.light_pct <= 0) {
    return null;
  }
  const sourcePx = worldMmToRadarPx(vp, lampSourceMm.x_mm, lampSourceMm.y_mm);
  const targetPx = worldMmToRadarPx(vp, spotlight.x_mm, spotlight.y_mm);
  const targetRadiusPx = Math.max(8, spotlight.cone_radius_mm * vp.pxPerMm);

  const dx = targetPx.x - sourcePx.x;
  const dy = targetPx.y - sourcePx.y;
  const angle = Math.atan2(dy, dx);
  const perp = angle + Math.PI * 0.5;

  return {
    sourcePx,
    targetPx,
    targetRadiusPx,
    leftEdgePx: {
      x: targetPx.x + Math.cos(perp) * targetRadiusPx,
      y: targetPx.y + Math.sin(perp) * targetRadiusPx,
    },
    rightEdgePx: {
      x: targetPx.x - Math.cos(perp) * targetRadiusPx,
      y: targetPx.y - Math.sin(perp) * targetRadiusPx,
    },
    lightPct: spotlight.light_pct,
  };
}

/**
 * Parses a dynamic keep-out zone mutation from `F29` `define_desk_zone` tool args or telemetry.
 */
export function applyKeepOutZoneMutation(
  zones: Map<string, DeskKeepOutZone>,
  rawArgs: Record<string, unknown>,
): void {
  const action = String(rawArgs.action ?? 'add').toLowerCase();
  if (action === 'clear' || action === 'clear_all') {
    zones.clear();
    return;
  }
  const id = String(rawArgs.zone_id ?? rawArgs.id ?? rawArgs.name ?? `zone_${zones.size + 1}`);
  if (action === 'remove' || action === 'delete') {
    zones.delete(id);
    return;
  }

  const shape = String(rawArgs.shape ?? rawArgs.kind ?? '').toLowerCase();
  const label = typeof rawArgs.label === 'string' ? rawArgs.label : id;

  if (
    shape === 'rect' ||
    shape === 'rectangle' ||
    typeof rawArgs.x_min_mm === 'number' ||
    typeof rawArgs.width_mm === 'number'
  ) {
    if (typeof rawArgs.x_min_mm === 'number' && typeof rawArgs.x_max_mm === 'number') {
      zones.set(id, {
        id,
        kind: 'rect',
        x_min_mm: Number(rawArgs.x_min_mm),
        x_max_mm: Number(rawArgs.x_max_mm),
        y_min_mm: Number(rawArgs.y_min_mm ?? -50),
        y_max_mm: Number(rawArgs.y_max_mm ?? 50),
        label,
      });
    } else {
      const cx = Number(rawArgs.x_mm ?? rawArgs.center_x_mm ?? 240);
      const cy = Number(rawArgs.y_mm ?? rawArgs.center_y_mm ?? 0);
      const halfW = Math.abs(Number(rawArgs.width_mm ?? rawArgs.length_mm ?? 80)) * 0.5;
      const halfH = Math.abs(Number(rawArgs.height_mm ?? rawArgs.depth_mm ?? 80)) * 0.5;
      zones.set(id, {
        id,
        kind: 'rect',
        x_min_mm: cx - halfW,
        x_max_mm: cx + halfW,
        y_min_mm: cy - halfH,
        y_max_mm: cy + halfH,
        label,
      });
    }
    return;
  }

  zones.set(id, {
    id,
    kind: 'circle',
    x_mm: Number(rawArgs.x_mm ?? rawArgs.center_x_mm ?? 240),
    y_mm: Number(rawArgs.y_mm ?? rawArgs.center_y_mm ?? 0),
    radius_mm: Math.max(5, Number(rawArgs.radius_mm ?? 45)),
    label,
  });
}

/**
 * Unified Desk Twin Radar state reducer supporting both real-time WebSocket streams
 * and `F32` offline `.lumarec.zst` blackbox replay frames.
 */
export class DeskRadarStateModel {
  public readonly limits: DeskRadarSafetyLimits;
  public gripperPose: ArmPose = {
    x_mm: 180,
    y_mm: 0,
    z_mm: 180,
    pitch_deg: -45,
    roll_deg: 0,
    claw_deg: 25,
  };
  public lampPose: ArmPose = {
    x_mm: 120,
    y_mm: 0,
    z_mm: 240,
    pitch_deg: -45,
    roll_deg: 0,
    claw_deg: 25,
  };
  public holdingObject = false;
  public isMoving = false;
  public spotlight: DeskRadarSpotlightState = {
    active: false,
    x_mm: 220,
    y_mm: 0,
    light_pct: 0,
    cone_radius_mm: 70,
  };
  public tcpTrail: TcpTrailPoint[] = [];
  public readonly objects = new Map<string, DeskRadarObjectItem>();
  public readonly keepOutZones = new Map<string, DeskKeepOutZone>();
  public readonly annotations = new Map<string, SkydiveAnnotationItem>();
  public dropSlots: DeskRadarDropSlot[] = [...DEFAULT_DESK_DROP_SLOTS];

  constructor(limits: Partial<DeskRadarSafetyLimits> = {}) {
    this.limits = { ...DEFAULT_DESK_RADAR_LIMITS, ...limits };
  }

  public reset(): void {
    this.gripperPose = {
      x_mm: 180,
      y_mm: 0,
      z_mm: 180,
      pitch_deg: -45,
      roll_deg: 0,
      claw_deg: 25,
    };
    this.lampPose = {
      x_mm: 120,
      y_mm: 0,
      z_mm: 240,
      pitch_deg: -45,
      roll_deg: 0,
      claw_deg: 25,
    };
    this.holdingObject = false;
    this.isMoving = false;
    this.spotlight = {
      active: false,
      x_mm: 220,
      y_mm: 0,
      light_pct: 0,
      cone_radius_mm: 70,
    };
    this.tcpTrail = [];
    this.objects.clear();
    this.keepOutZones.clear();
    this.annotations.clear();
    this.dropSlots = [...DEFAULT_DESK_DROP_SLOTS];
  }

  public evaluateSafety(): PoseSafetyEvaluation {
    return evaluatePoseSafetyStatus(
      this.gripperPose,
      [...this.keepOutZones.values()],
      this.limits,
    );
  }

  public ingestEvent(rawEvt: Record<string, unknown>): void {
    const tsMs = typeof rawEvt.ts_ms === 'number' ? rawEvt.ts_ms : Date.now();
    const p =
      rawEvt.payload && typeof rawEvt.payload === 'object'
        ? (rawEvt.payload as Record<string, unknown>)
        : rawEvt;
    const dualType = typeof p.type === 'string' ? p.type : '';
    const toolName = String(rawEvt.key ?? p.toolName ?? p.tool ?? '');
    const args =
      p.args && typeof p.args === 'object' ? (p.args as Record<string, unknown>) : {};

    if (p.gripper_pose && typeof p.gripper_pose === 'object') {
      const gp = p.gripper_pose as Record<string, unknown>;
      this.gripperPose = {
        x_mm: Number(gp.x_mm ?? this.gripperPose.x_mm),
        y_mm: Number(gp.y_mm ?? this.gripperPose.y_mm),
        z_mm: Number(gp.z_mm ?? this.gripperPose.z_mm),
        pitch_deg: Number(gp.pitch_deg ?? this.gripperPose.pitch_deg),
        roll_deg: Number(gp.roll_deg ?? this.gripperPose.roll_deg),
        claw_deg: Number(gp.claw_deg ?? this.gripperPose.claw_deg),
      };
      if (typeof p.holding_object === 'boolean') {
        this.holdingObject = p.holding_object;
      }
      if (typeof p.is_moving === 'boolean') {
        this.isMoving = p.is_moving;
      }
      this.tcpTrail = appendTcpTrailPoint(
        this.tcpTrail,
        {
          x_mm: this.gripperPose.x_mm,
          y_mm: this.gripperPose.y_mm,
          z_mm: this.gripperPose.z_mm,
          ts_ms: tsMs,
          holding_object: this.holdingObject,
        },
        this.limits.maxTrailPoints,
        this.limits.minTrailStepMm,
      );
    }

    if (p.lamp_pose && typeof p.lamp_pose === 'object') {
      const lp = p.lamp_pose as Record<string, unknown>;
      this.lampPose = {
        x_mm: Number(lp.x_mm ?? this.lampPose.x_mm),
        y_mm: Number(lp.y_mm ?? this.lampPose.y_mm),
        z_mm: Number(lp.z_mm ?? this.lampPose.z_mm),
        pitch_deg: Number(lp.pitch_deg ?? this.lampPose.pitch_deg),
        roll_deg: Number(lp.roll_deg ?? this.lampPose.roll_deg),
        claw_deg: Number(lp.claw_deg ?? this.lampPose.claw_deg),
      };
    }

    if (typeof p.light_percent === 'number') {
      this.spotlight.light_pct = p.light_percent;
      this.spotlight.active = p.light_percent > 0;
    }

    if (Array.isArray(p.items)) {
      for (const rawItem of p.items as Array<Record<string, unknown>>) {
        const label = String(rawItem.label ?? '');
        if (!label) continue;
        this.objects.set(label, {
          label,
          x_mm: Number(rawItem.x_mm ?? 0),
          y_mm: Number(rawItem.y_mm ?? 0),
          z_mm: typeof rawItem.z_mm === 'number' ? rawItem.z_mm : undefined,
          radius_mm: typeof rawItem.radius_mm === 'number' ? rawItem.radius_mm : 28,
          present: rawItem.present !== false,
          toppled: Boolean(rawItem.toppled),
        });
      }
    }

    if (Array.isArray(p.keep_out_zones)) {
      this.keepOutZones.clear();
      for (const z of p.keep_out_zones as Array<Record<string, unknown>>) {
        applyKeepOutZoneMutation(this.keepOutZones, { ...z, action: 'add' });
      }
    }

    if (toolName === 'define_desk_zone') {
      applyKeepOutZoneMutation(
        this.keepOutZones,
        Object.keys(args).length > 0 ? args : p,
      );
    }

    if (toolName === 'spotlight_point' || p.kind === 'spotlight_point') {
      const src = Object.keys(args).length > 0 ? args : p;
      const pct = Number(src.light_pct ?? 85);
      this.spotlight = {
        active: pct > 0,
        x_mm: Number(src.x_mm ?? this.spotlight.x_mm),
        y_mm: Number(src.y_mm ?? this.spotlight.y_mm),
        light_pct: pct,
        cone_radius_mm: Number(src.cone_radius_mm ?? 70),
      };
    }

    if (
      dualType === 'embodied.cue' &&
      p.gesture === 'lamp_set' &&
      typeof p.light_pct === 'number'
    ) {
      this.spotlight.light_pct = p.light_pct;
      this.spotlight.active = p.light_pct > 0;
    }

    if (dualType === 'skydive.human_override') {
      this.spotlight.light_pct = 0;
      this.spotlight.active = false;
    }

    if (
      dualType === 'skydive.annotation_upserted' &&
      p.annotation &&
      typeof p.annotation === 'object'
    ) {
      const ann = p.annotation as SkydiveAnnotationItem;
      if (ann.id) {
        this.annotations.set(ann.id, ann);
      }
    } else if (dualType === 'skydive.annotations_cleared') {
      const surface = typeof p.surface === 'string' ? p.surface : undefined;
      if (!surface) {
        this.annotations.clear();
      } else {
        for (const [id, item] of this.annotations.entries()) {
          if (item.surface === surface) this.annotations.delete(id);
        }
      }
    }
  }
}
