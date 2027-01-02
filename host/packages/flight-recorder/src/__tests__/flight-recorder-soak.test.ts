import { describe, expect, it } from 'vitest';
import {
  cloneQuadrantSnapshot,
  FlightRecorder,
  FlightReplayEngine,
  type QuadrantSnapshot,
} from '@luma/flight-recorder';

const MAX_BYTES_16_MIB = 16 * 1024 * 1024;

describe('FlightRecorder 10-minute <= 16 MiB soak & < 50ms keyframe seek index (F31)', () => {
  it('sustains 10 minutes of 20Hz telemetry (12,000 frames) + high-rate RPC + AR annotations within <= 16 MiB and executes 50 random seekTo() calls in < 50ms each with exact state parity', () => {
    const tenMinutesMs = 10 * 60 * 1000;
    const rec = new FlightRecorder({
      profile: 'stage-demo',
      maxWindowMs: tenMinutesMs,
      maxBytes: MAX_BYTES_16_MIB,
      keyframeIntervalEvents: 120,
    });

    const baseTs = 1_735_000_000_000;
    const oracleBySampleIdx = new Map<number, { tsMs: number; expected: QuadrantSnapshot }>();

    const skills = ['kIdle', 'tidy_desk', 'reading_assist', 'home'] as const;

    // 10 minutes * 60s * 20Hz = 12,000 telemetry frames (50ms apart) + interleaved RPCs & AR annotations
    for (let frame = 0; frame < 12_000; frame += 1) {
      const tsMs = baseTs + frame * 50;
      const activeSkill = skills[Math.floor(frame / 1500) % skills.length]!;
      const poseX = 160 + (frame % 90);
      const poseY = -50 + (frame % 100);
      const poseZ = 100 + (frame % 120);
      const holding = activeSkill === 'tidy_desk' && frame % 200 >= 40 && frame % 200 < 150;
      const bottleX = 210 + Math.floor(frame / 400);
      const bottleY = -30 + (frame % 25);

      rec.record(
        'telemetry',
        {
          seq: frame,
          gripper_pose: {
            x_mm: poseX,
            y_mm: poseY,
            z_mm: poseZ,
            pitch_deg: -45,
            roll_deg: 0,
            claw_deg: holding ? -10 : 25,
          },
          is_moving: frame % 5 !== 0,
          light_percent: activeSkill === 'reading_assist' ? 85 : 20,
          holding_object: holding,
          activeSkill,
          epoch: 1 + Math.floor(frame / 3000),
          items: [
            { label: 'orange_bottle', x_mm: bottleX, y_mm: bottleY, present: true },
            { label: 'blue_bottle', x_mm: 195, y_mm: 45, present: frame < 9000 },
          ],
        },
        { tsMs, key: 'luma/v3/telemetry/arm_state' },
      );

      // High-rate tool RPC every 10 frames (1,200 RPCs total)
      if (frame % 10 === 0) {
        rec.record(
          'tool_rpc',
          {
            toolName: frame % 20 === 0 ? 'spotlight_point' : 'query_desk_memory',
            code: 'ok',
          },
          { tsMs, key: frame % 20 === 0 ? 'spotlight_point' : 'query_desk_memory' },
        );
      }

      // Skydive AR annotation upsert/clear events every 25 frames (480 annotation mutations)
      if (frame % 25 === 0) {
        if (frame % 250 === 0 && frame > 0) {
          rec.record(
            'cue',
            {
              type: 'skydive.annotation_cleared',
              surface: 'desk',
            },
            { tsMs },
          );
        } else {
          const annId = `ann_slot_${(frame / 25) % 6}`;
          rec.record(
            'cue',
            {
              type: 'skydive.annotation_upserted',
              annotation: {
                id: annId,
                shape: 'circle',
                surface: 'desk',
                label: `target_${frame}`,
                x_mm: bottleX,
                y_mm: bottleY,
              },
            },
            { tsMs },
          );
        }
      }

      // Capture 50 evenly spaced + pseudo-random ground-truth oracle snapshots during ingestion
      if (frame % 240 === 137) {
        oracleBySampleIdx.set(oracleBySampleIdx.size, {
          tsMs,
          expected: cloneQuadrantSnapshot(rec.seekTo(tsMs)),
        });
      }

      if (frame % 2000 === 0) {
        expect(rec.stats().byteSize).toBeLessThanOrEqual(MAX_BYTES_16_MIB);
      }
    }

    const finalStats = rec.stats();
    expect(finalStats.byteSize).toBeLessThanOrEqual(MAX_BYTES_16_MIB);
    expect(finalStats.keyframeCount).toBeGreaterThan(20);

    const zst = rec.exportZst();
    expect(zst.byteLength).toBeGreaterThan(0);
    expect(zst.byteLength).toBeLessThanOrEqual(MAX_BYTES_16_MIB);

    const offlineReplay = FlightReplayEngine.fromZst(zst);

    // Deterministic LCG permutation over all 50 oracle timestamps
    expect(oracleBySampleIdx.size).toBe(50);
    let seed = 424242;
    const order: number[] = [];
    const pool = [...oracleBySampleIdx.keys()];
    while (pool.length > 0) {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      const pick = seed % pool.length;
      order.push(pool.splice(pick, 1)[0]!);
    }

    for (const sampleKey of order) {
      const { tsMs, expected } = oracleBySampleIdx.get(sampleKey)!;

      // 1. Live FlightRecorder.seekTo(tsMs) < 50ms
      const t0 = performance.now();
      const liveRebuilt = rec.seekTo(tsMs);
      const liveElapsedMs = performance.now() - t0;
      expect(liveElapsedMs).toBeLessThan(50);
      expect(liveRebuilt.arm).toEqual(expected.arm);
      expect(liveRebuilt.safety.activeSkill).toBe(expected.safety.activeSkill);
      expect(liveRebuilt.desk.objects).toEqual(expected.desk.objects);
      expect(liveRebuilt.annotations).toEqual(expected.annotations);

      // 2. Offline .lumarec.zst FlightReplayEngine.seekTo(tsMs) < 50ms
      const t1 = performance.now();
      const archiveRebuilt = offlineReplay.seekTo(tsMs);
      const archiveElapsedMs = performance.now() - t1;
      expect(archiveElapsedMs).toBeLessThan(50);
      expect(archiveRebuilt.arm).toEqual(expected.arm);
      expect(archiveRebuilt.safety.activeSkill).toBe(expected.safety.activeSkill);
      expect(archiveRebuilt.desk.objects).toEqual(expected.desk.objects);
      expect(archiveRebuilt.annotations).toEqual(expected.annotations);
    }
  });

  it('prunes old keyframe checkpoints synchronously on ring eviction under strict 16 MiB cap while preserving rolled-forward base state', () => {
    const rec = new FlightRecorder({
      profile: 'stage-demo',
      maxWindowMs: 60 * 60 * 1000, // large time window so byte ceiling drives eviction!
      maxBytes: MAX_BYTES_16_MIB,
      keyframeIntervalEvents: 32,
    });

    const baseTs = 1_736_000_000_000;
    // Establish an early ORCH task & annotation before pumping > 22 MiB of telemetry
    rec.record(
      'orch',
      {
        taskId: 'tsk_early_01',
        title: 'Persistent early task',
        status: 'done',
        scope: 'host/**',
      },
      { tsMs: baseTs },
    );

    const heavyBlob = 'X'.repeat(4096); // ~4 KiB per event * 5,500 events = ~22.5 MiB (> 16 MiB cap!)
    for (let i = 1; i <= 5500; i += 1) {
      rec.record(
        'telemetry',
        {
          seq: i,
          pad: heavyBlob,
          gripper_pose: {
            x_mm: 200,
            y_mm: 10,
            z_mm: 150,
            pitch_deg: -40,
            roll_deg: 0,
            claw_deg: -10,
          },
          activeSkill: 'tidy_desk',
        },
        { tsMs: baseTs + i * 50 },
      );
    }

    const st = rec.stats();
    expect(st.byteSize).toBeLessThanOrEqual(MAX_BYTES_16_MIB);
    expect(st.evictedCount).toBeGreaterThan(1000);
    // Proves keyframe checkpoints were pruned synchronously alongside ring eviction!
    expect(st.evictedKeyframes).toBeGreaterThan(25);
    expect(st.keyframeCount).toBeLessThanOrEqual(Math.ceil(st.count / 32) + 2);

    const zst = rec.exportZst();
    expect(zst.byteLength).toBeLessThanOrEqual(MAX_BYTES_16_MIB);

    // Rolled-forward baseSnapshot preserves tsk_early_01 even after early events were evicted!
    const latestTs = baseTs + 5500 * 50;
    const t0 = performance.now();
    const snap = rec.seekTo(latestTs);
    expect(performance.now() - t0).toBeLessThan(50);
    expect(snap.orch.tasks.tsk_early_01?.status).toBe('done');
    expect(snap.arm.gripper_pose.claw_deg).toBe(-10);
    expect(snap.safety.activeSkill).toBe('tidy_desk');
  });
});
