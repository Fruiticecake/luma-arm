import { describe, expect, it } from 'vitest';
import { FlightRecorder } from '@luma/flight-recorder';
import {
  appendTcpTrailPoint,
  computeBaseYawDeg,
  computeHorizontalRadiusMm,
  computeSpotlightConeGeometry,
  computeYawWallSector,
  createRadarViewport,
  DEFAULT_DESK_RADAR_LIMITS,
  DeskRadarStateModel,
  evaluatePoseSafetyStatus,
  polarYawRadiusToRadarPx,
  polarYawRadiusToWorldMm,
  radarPxToWorldMm,
  renderStageConsoleHtml,
  ReplayPlayerController,
  worldMmToRadarPx,
  type TcpTrailPoint,
} from '@luma/stage-console';

describe('F33 Desk Twin 2D Radar Model & stage-console Quadrant-3 Canvas', () => {
  it('maps millimeter desk coordinates and polar (yaw, R) isotropically with exact inverse round-trip', () => {
    const vp = createRadarViewport(560, 300);
    expect(vp.pxPerMm).toBeGreaterThan(0.35);

    // Base origin (0, 0) maps to originPx
    const orig = worldMmToRadarPx(vp, 0, 0);
    expect(orig.x).toBeCloseTo(vp.originPx.x, 6);
    expect(orig.y).toBeCloseTo(vp.originPx.y, 6);

    // +X forward maps UP (-py); +Y left maps LEFT (-px); -Y right (+28 deg wall) maps RIGHT (+px)
    const forward250 = worldMmToRadarPx(vp, 250, 0);
    expect(forward250.x).toBeCloseTo(vp.originPx.x, 6);
    expect(forward250.y).toBeCloseTo(vp.originPx.y - 250 * vp.pxPerMm, 6);

    const right100 = worldMmToRadarPx(vp, 200, -100);
    expect(right100.x).toBeGreaterThan(vp.originPx.x);
    const left100 = worldMmToRadarPx(vp, 200, 100);
    expect(left100.x).toBeLessThan(vp.originPx.x);

    // Isotropic circle preservation: Euclidean pixel distance from origin equals R_mm * pxPerMm at every yaw angle
    for (const yawDeg of [-115, -60, 0, 15, 28]) {
      const worldPt = polarYawRadiusToWorldMm(yawDeg, 250);
      expect(computeHorizontalRadiusMm(worldPt.x_mm, worldPt.y_mm)).toBeCloseTo(250, 5);
      expect(computeBaseYawDeg(worldPt.x_mm, worldPt.y_mm)).toBeCloseTo(yawDeg, 5);

      const pxPt = polarYawRadiusToRadarPx(vp, yawDeg, 250);
      const pxDist = Math.hypot(pxPt.x - vp.originPx.x, pxPt.y - vp.originPx.y);
      expect(pxDist).toBeCloseTo(250 * vp.pxPerMm, 5);

      const roundTrip = radarPxToWorldMm(vp, pxPt.x, pxPt.y);
      expect(roundTrip.x_mm).toBeCloseTo(worldPt.x_mm, 5);
      expect(roundTrip.y_mm).toBeCloseTo(worldPt.y_mm, 5);
    }
  });

  it('computes [-115°, +28°] yaw wall sector envelope and flags low-torque, yaw wall, Z-floor, and F29 keep-out violations', () => {
    const vp = createRadarViewport(560, 300);
    const sector = computeYawWallSector(vp);

    // Allowed angular sweep from -115° to +28° is exactly 143° (143 * pi / 180 rad)
    const sweepDeg = ((sector.allowedEndRad - sector.allowedStartRad) * 180) / Math.PI;
    expect(sweepDeg).toBeCloseTo(143, 6);
    expect(sector.lowTorqueRadiusPx).toBeCloseTo(
      DEFAULT_DESK_RADAR_LIMITS.lowTorqueRadiusMm * vp.pxPerMm,
      6,
    );
    expect(sector.maxReachRadiusPx).toBeCloseTo(
      DEFAULT_DESK_RADAR_LIMITS.maxReachRadiusMm * vp.pxPerMm,
      6,
    );

    // 1. Safe comfort pose inside R <= 250mm and far from walls
    const okEval = evaluatePoseSafetyStatus({ x_mm: 200, y_mm: 0, z_mm: 150 });
    expect(okEval.level).toBe('ok');
    expect(okEval.inLowTorqueComfort).toBe(true);

    // 2. High-torque cantilever pose (250mm < R <= 420mm) -> warn
    const highTorque = evaluatePoseSafetyStatus({ x_mm: 320, y_mm: 0, z_mm: 150 });
    expect(highTorque.level).toBe('warn');
    expect(highTorque.inLowTorqueComfort).toBe(false);

    // 3. Exceeding +28° physical right-side yaw wall (e.g. X=200, Y=-140 -> yaw = +35°) -> danger
    const yawViolation = evaluatePoseSafetyStatus({ x_mm: 200, y_mm: -140, z_mm: 150 });
    expect(yawViolation.yawDeg).toBeGreaterThan(28);
    expect(yawViolation.level).toBe('danger');
    expect(yawViolation.reasons.some((r) => r.startsWith('yaw_wall_violation'))).toBe(true);

    // 4. Desk collision floor Z < 60mm -> danger
    const zViolation = evaluatePoseSafetyStatus({ x_mm: 180, y_mm: 0, z_mm: 35 });
    expect(zViolation.level).toBe('danger');
    expect(zViolation.reasons.some((r) => r.startsWith('z_floor_violation'))).toBe(true);

    // 5. F29 circular & rectangular virtual keep-out zones -> danger
    const zones = [
      { id: 'laptop_zone', kind: 'rect' as const, x_min_mm: 180, x_max_mm: 260, y_min_mm: 40, y_max_mm: 140, label: 'Laptop' },
      { id: 'mug_zone', kind: 'circle' as const, x_mm: 220, y_mm: -50, radius_mm: 40, label: 'Hot Mug' },
    ];
    const hitRect = evaluatePoseSafetyStatus({ x_mm: 210, y_mm: 90, z_mm: 160 }, zones);
    expect(hitRect.level).toBe('danger');
    expect(hitRect.violatedKeepOutZoneId).toBe('laptop_zone');

    const hitCircle = evaluatePoseSafetyStatus({ x_mm: 230, y_mm: -40, z_mm: 160 }, zones);
    expect(hitCircle.level).toBe('danger');
    expect(hitCircle.violatedKeepOutZoneId).toBe('mug_zone');
  });

  it('trims TCP motion trail in a bounded ring buffer and drives DeskRadarStateModel from both live streams and F32 replay', () => {
    // 1. Ring-buffer trimming & sub-millimeter jitter deduplication
    let trail: TcpTrailPoint[] = [];
    for (let i = 0; i < 25; i += 1) {
      trail = appendTcpTrailPoint(
        trail,
        {
          x_mm: 150 + i * 5,
          y_mm: i * 2,
          z_mm: 140,
          ts_ms: 1000 + i * 50,
          holding_object: i >= 10,
        },
        10, // maxPoints = 10
        1.5,
      );
    }
    expect(trail).toHaveLength(10);
    expect(trail[0]!.x_mm).toBe(150 + 15 * 5);
    expect(trail[9]!.x_mm).toBe(150 + 24 * 5);

    // Sub-step jitter (< 1.5mm) with identical holding_object is deduplicated
    const afterJitter = appendTcpTrailPoint(
      trail,
      {
        x_mm: trail[9]!.x_mm + 0.3,
        y_mm: trail[9]!.y_mm - 0.2,
        z_mm: 140,
        ts_ms: 3000,
        holding_object: true,
      },
      10,
      1.5,
    );
    expect(afterJitter).toHaveLength(10);
    expect(afterJitter[9]!.ts_ms).toBe(trail[9]!.ts_ms);

    // 2. Unified DeskRadarStateModel driven by F32 ReplayPlayerController over a .lumarec.zst blackbox
    const rec = new FlightRecorder({ profile: 'stage-demo' });
    const t0 = 1_700_000_100_000;
    rec.record(
      'telemetry',
      {
        items: [
          { label: 'bottle_orange', x_mm: 245, y_mm: 15, present: true },
          { label: 'bottle_blue', x_mm: 286, y_mm: -78, present: true, toppled: true },
        ],
        gripper_pose: { x_mm: 185, y_mm: 0, z_mm: 180, pitch_deg: -45, roll_deg: 0, claw_deg: 25 },
      },
      { tsMs: t0 },
    );
    rec.record(
      'tool_rpc',
      {
        toolName: 'define_desk_zone',
        args: { action: 'add', zone_id: 'kb_1', shape: 'circle', x_mm: 240, y_mm: 10, radius_mm: 35, label: 'Keyboard' },
      },
      { tsMs: t0 + 400, key: 'define_desk_zone' },
    );
    rec.record(
      'tool_rpc',
      {
        toolName: 'spotlight_point',
        args: { x_mm: 245, y_mm: 15, light_pct: 85, ttl_ms: 6000 },
      },
      { tsMs: t0 + 800, key: 'spotlight_point' },
    );
    rec.record(
      'telemetry',
      {
        holding_object: true,
        gripper_pose: { x_mm: 245, y_mm: 15, z_mm: 110, pitch_deg: -60, roll_deg: 0, claw_deg: -10 },
      },
      { tsMs: t0 + 1200 },
    );

    const player = ReplayPlayerController.fromZst(rec.exportZst());
    const radar = new DeskRadarStateModel();
    const vp = createRadarViewport(560, 300);

    for (let step = 0; step < player.totalEvents; step += 1) {
      const frame = player.stepForward();
      if (frame.currentEvent) {
        radar.ingestEvent(frame.currentEvent as unknown as Record<string, unknown>);
      }
    }

    expect(radar.objects.get('bottle_orange')?.x_mm).toBe(245);
    expect(radar.objects.get('bottle_blue')?.toppled).toBe(true);
    expect(radar.keepOutZones.has('kb_1')).toBe(true);
    expect(radar.spotlight.active).toBe(true);
    expect(radar.holdingObject).toBe(true);
    expect(radar.tcpTrail).toHaveLength(2);

    const cone = computeSpotlightConeGeometry(vp, radar.lampPose, radar.spotlight);
    expect(cone).not.toBeNull();
    expect(cone!.lightPct).toBe(85);

    // TCP at (245, 15) sits inside kb_1 keep-out circle at (240, 10, R=35) -> flagged danger!
    const evalStatus = radar.evaluateSafety();
    expect(evalStatus.level).toBe('danger');
    expect(evalStatus.violatedKeepOutZoneId).toBe('kb_1');

    // Stage Console HTML includes the upgraded 2D radar badges and canvas
    const html = renderStageConsoleHtml({ offline: true, embeddedArchive: rec.buildArchive() });
    expect(html).toContain('3. Desk Twin 2D Radar &amp; AR HUD');
    expect(html).toContain('id="radarSafetyBadge"');
    expect(html).toContain('id="keepOutBadge"');
    expect(html).toContain('R<=250mm 低力矩圈');
  });
});
