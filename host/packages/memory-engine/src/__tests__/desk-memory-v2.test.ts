import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { DatabaseSync } from 'node:sqlite';
import { afterEach, describe, expect, it } from 'vitest';
import { computeDayWindow, DeskMemoryStore } from '@luma/memory-engine';

const tempDirs: string[] = [];

function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

afterEach(() => {
  while (tempDirs.length > 0) {
    const dir = tempDirs.pop()!;
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

describe('DeskMemoryStore v2 (F28 spatiotemporal trajectory, removal debounce & daily digest)', () => {
  it('tracks multi-hop object displacement trajectories and isolates color-specific bottle queries', () => {
    const store = new DeskMemoryStore({
      dbPath: ':memory:',
      debounceMm: 15,
      absenceFrames: 3,
    });

    try {
      // Frame 1: orange_bottle and blue_bottle appear
      store.ingestDeskObjects({
        timestamp_ms: 1_000,
        seq: 1,
        camera_id: 0,
        items: [
          { label: 'orange_bottle', u_norm: 0.5, v_norm: 0.5, confidence: 0.93, x_mm: 240, y_mm: -45 },
          { label: 'blue_bottle', u_norm: 0.3, v_norm: 0.4, confidence: 0.91, x_mm: 210, y_mm: 80 },
        ],
      });

      // Frame 2: sub-threshold jitter (< 15mm) must NOT create a moved trajectory entry
      store.ingestDeskObjects({
        timestamp_ms: 1_500,
        seq: 2,
        camera_id: 0,
        items: [
          { label: 'orange_bottle', u_norm: 0.5, v_norm: 0.5, confidence: 0.94, x_mm: 244, y_mm: -41 },
          { label: 'blue_bottle', u_norm: 0.3, v_norm: 0.4, confidence: 0.92, x_mm: 212, y_mm: 82 },
        ],
      });

      // Frame 3: orange_bottle moves to (280, -80); blue_bottle moves to (260, 120)
      store.ingestDeskObjects({
        timestamp_ms: 2_000,
        seq: 3,
        camera_id: 0,
        items: [
          { label: 'orange_bottle', u_norm: 0.4, v_norm: 0.4, confidence: 0.95, x_mm: 280, y_mm: -80 },
          { label: 'blue_bottle', u_norm: 0.2, v_norm: 0.3, confidence: 0.93, x_mm: 260, y_mm: 120 },
        ],
      });

      // Frame 4: orange_bottle moves again to (160, 95)
      store.ingestDeskObjects({
        timestamp_ms: 2_500,
        seq: 4,
        camera_id: 0,
        items: [
          { label: 'orange_bottle', u_norm: 0.6, v_norm: 0.7, confidence: 0.96, x_mm: 160, y_mm: 95 },
          { label: 'blue_bottle', u_norm: 0.2, v_norm: 0.3, confidence: 0.93, x_mm: 261, y_mm: 119 },
        ],
      });

      const res = store.queryDeskMemory('橙色水瓶刚才从哪移到了哪？', 2_600);
      expect(res.intent).toBe('trajectory');
      expect(res.objects).toHaveLength(1);
      expect(res.objects[0]!.label).toBe('orange_bottle');

      expect(res.trajectories).toHaveLength(3);
      expect(res.trajectories[0]!.event).toBe('appeared');
      expect(res.trajectories[0]!.to_x_mm).toBe(240);
      expect(res.trajectories[0]!.to_y_mm).toBe(-45);

      expect(res.trajectories[1]!.event).toBe('moved');
      expect(res.trajectories[1]!.from_x_mm).toBe(240);
      expect(res.trajectories[1]!.from_y_mm).toBe(-45);
      expect(res.trajectories[1]!.to_x_mm).toBe(280);
      expect(res.trajectories[1]!.to_y_mm).toBe(-80);
      expect(res.trajectories[1]!.distance_mm).toBeCloseTo(53.2, 1);

      expect(res.trajectories[2]!.event).toBe('moved');
      expect(res.trajectories[2]!.from_x_mm).toBe(280);
      expect(res.trajectories[2]!.from_y_mm).toBe(-80);
      expect(res.trajectories[2]!.to_x_mm).toBe(160);
      expect(res.trajectories[2]!.to_y_mm).toBe(95);
      expect(res.trajectories[2]!.distance_mm).toBeCloseTo(212.2, 1);

      expect(res.spokenSummary).toContain('橙色瓶子');
      expect(res.spokenSummary).toContain('(240, -45)');
      expect(res.spokenSummary).toContain('(160, 95)');
      expect(res.spokenSummary).not.toContain('蓝色瓶子');
    } finally {
      store.close();
    }
  });

  it('associates multiple same-category instances by spatial proximity without track swapping', () => {
    const store = new DeskMemoryStore({
      dbPath: ':memory:',
      debounceMm: 15,
      absenceFrames: 2,
    });

    try {
      // Two cups simultaneously on left (-100) and right (+110) sides of desk
      store.ingestDeskObjects({
        timestamp_ms: 1_000,
        seq: 1,
        camera_id: 0,
        items: [
          { label: 'cup', u_norm: 0.7, v_norm: 0.5, confidence: 0.9, x_mm: 200, y_mm: -100 },
          { label: 'cup', u_norm: 0.2, v_norm: 0.5, confidence: 0.91, x_mm: 220, y_mm: 110 },
        ],
      });

      // Frame 2 (reversed item order in vision array!): left cup jitters slightly, right cup moves +72.8mm
      store.ingestDeskObjects({
        timestamp_ms: 1_500,
        seq: 2,
        camera_id: 0,
        items: [
          { label: 'cup', u_norm: 0.15, v_norm: 0.4, confidence: 0.92, x_mm: 290, y_mm: 130 },
          { label: 'cup', u_norm: 0.7, v_norm: 0.5, confidence: 0.89, x_mm: 204, y_mm: -97 },
        ],
      });

      const leftTraj = store.getObjectTrajectories({ trackId: 'cup' });
      const rightTraj = store.getObjectTrajectories({ trackId: 'cup#2' });

      expect(leftTraj).toHaveLength(1);
      expect(leftTraj[0]!.event).toBe('appeared');

      expect(rightTraj).toHaveLength(2);
      expect(rightTraj[1]!.event).toBe('moved');
      expect(rightTraj[1]!.from_x_mm).toBe(220);
      expect(rightTraj[1]!.from_y_mm).toBe(110);
      expect(rightTraj[1]!.to_x_mm).toBe(290);
      expect(rightTraj[1]!.to_y_mm).toBe(130);

      // Now left cup (200, -100) is removed by hand while right cup stays at (290, 130)
      store.ingestDeskObjects({
        timestamp_ms: 2_000,
        seq: 3,
        camera_id: 0,
        items: [{ label: 'cup', u_norm: 0.15, v_norm: 0.4, confidence: 0.93, x_mm: 291, y_mm: 129 }],
      });
      store.ingestDeskObjects({
        timestamp_ms: 2_500,
        seq: 4,
        camera_id: 0,
        items: [{ label: 'cup', u_norm: 0.15, v_norm: 0.4, confidence: 0.93, x_mm: 290, y_mm: 131 }],
      });

      const removed = store.getRemovedObjects();
      expect(removed).toHaveLength(1);
      expect(removed[0]!.track_id).toBe('cup');
      expect(removed[0]!.last_x_mm).toBe(200);
      expect(removed[0]!.last_y_mm).toBe(-100);
      expect(removed[0]!.last_seen_ms).toBe(1_500);
      expect(removed[0]!.removed_at_ms).toBe(2_500);
    } finally {
      store.close();
    }
  });

  it('debounces transient occlusion frames before emitting object_removed and handles reappearance', () => {
    const store = new DeskMemoryStore({
      dbPath: ':memory:',
      debounceMm: 15,
      absenceFrames: 3,
      absenceMs: 20_000,
    });

    try {
      store.ingestDeskObjects({
        timestamp_ms: 1_000,
        seq: 1,
        camera_id: 0,
        items: [
          { label: 'orange_bottle', u_norm: 0.5, v_norm: 0.5, confidence: 0.95, x_mm: 245, y_mm: -30 },
          { label: 'phone', u_norm: 0.6, v_norm: 0.6, confidence: 0.9, x_mm: 190, y_mm: 40 },
        ],
      });

      // Transient 2-frame occlusion (< absenceFrames=3) of orange_bottle
      store.ingestDeskObjects({
        timestamp_ms: 1_200,
        seq: 2,
        camera_id: 0,
        items: [{ label: 'phone', u_norm: 0.6, v_norm: 0.6, confidence: 0.9, x_mm: 190, y_mm: 40 }],
      });
      store.ingestDeskObjects({
        timestamp_ms: 1_400,
        seq: 3,
        camera_id: 0,
        items: [{ label: 'phone', u_norm: 0.6, v_norm: 0.6, confidence: 0.9, x_mm: 190, y_mm: 40 }],
      });

      // Must NOT emit object_removed yet
      expect(store.getRemovedObjects()).toHaveLength(0);
      expect(store.getObjectTrajectories({ event: 'object_removed' })).toHaveLength(0);

      // Re-sighted on frame 4 -> missing counter resets cleanly
      store.ingestDeskObjects({
        timestamp_ms: 1_600,
        seq: 4,
        camera_id: 0,
        items: [
          { label: 'orange_bottle', u_norm: 0.5, v_norm: 0.5, confidence: 0.94, x_mm: 246, y_mm: -29 },
          { label: 'phone', u_norm: 0.6, v_norm: 0.6, confidence: 0.9, x_mm: 190, y_mm: 40 },
        ],
      });

      // Now orange_bottle is actually taken away for 3 consecutive frames
      for (let i = 0; i < 3; i += 1) {
        store.ingestDeskObjects({
          timestamp_ms: 2_000 + i * 200,
          seq: 5 + i,
          camera_id: 0,
          items: [{ label: 'phone', u_norm: 0.6, v_norm: 0.6, confidence: 0.9, x_mm: 190, y_mm: 40 }],
        });
      }

      const missingQuery = store.queryDeskMemory('桌面上少了什么？', 2_500);
      expect(missingQuery.intent).toBe('missing');
      expect(missingQuery.removedObjects).toHaveLength(1);
      expect(missingQuery.removedObjects[0]!.label).toBe('orange_bottle');
      expect(missingQuery.removedObjects[0]!.last_x_mm).toBe(245);
      expect(missingQuery.removedObjects[0]!.last_y_mm).toBe(-30);
      expect(missingQuery.removedObjects[0]!.last_seen_ms).toBe(1_600);
      expect(missingQuery.removedObjects[0]!.removed_at_ms).toBe(2_400);
      expect(missingQuery.spokenSummary).toContain('少了 1 件物品');
      expect(missingQuery.spokenSummary).toContain('橙色瓶子');
      expect(missingQuery.spokenSummary).toContain('(245, -30)');

      const removedEvents = store.getObjectTrajectories({ event: 'object_removed' });
      expect(removedEvents).toHaveLength(1);
      expect(removedEvents[0]!.to_x_mm).toBe(245);
      expect(removedEvents[0]!.to_y_mm).toBe(-30);

      // Put orange_bottle back at a new spot (180, 55)
      store.ingestDeskObjects({
        timestamp_ms: 3_000,
        seq: 8,
        camera_id: 0,
        items: [
          { label: 'orange_bottle', u_norm: 0.4, v_norm: 0.7, confidence: 0.96, x_mm: 180, y_mm: 55 },
          { label: 'phone', u_norm: 0.6, v_norm: 0.6, confidence: 0.9, x_mm: 190, y_mm: 40 },
        ],
      });

      expect(store.getRemovedObjects()).toHaveLength(0);
      const historicalRemoved = store.getRemovedObjects({ includeReappeared: true });
      expect(historicalRemoved).toHaveLength(1);
      expect(historicalRemoved[0]!.currently_absent).toBe(false);

      const afterReturn = store.queryDeskMemory('桌面上少了什么？', 3_100);
      expect(afterReturn.spokenSummary).toContain('没有确认被拿走或消失的物品');
    } finally {
      store.close();
    }
  });

  it('aggregates and persists daily embodied activity digest (tidy, reading, ORCH tasks) across SQLite reopen and migrates v1 schema', () => {
    const dir = makeTempDir('luma-desk-v2-');
    const dbPath = path.join(dir, 'desk-memory.sqlite');

    // Seed a legacy v1 desk_objects table (without track_id) to verify non-destructive auto-migration
    const rawV1 = new DatabaseSync(dbPath);
    rawV1.exec(`
      CREATE TABLE desk_objects (
        label TEXT PRIMARY KEY,
        x_mm REAL NOT NULL,
        y_mm REAL NOT NULL,
        z_mm REAL NOT NULL DEFAULT 0,
        confidence REAL NOT NULL,
        present INTEGER NOT NULL DEFAULT 1,
        first_seen_ms INTEGER NOT NULL,
        last_seen_ms INTEGER NOT NULL
      );
      INSERT INTO desk_objects (label, x_mm, y_mm, z_mm, confidence, present, first_seen_ms, last_seen_ms)
      VALUES ('book', 210, 15, 0, 0.95, 1, 1798860000000, 1798860000000);
    `);
    rawV1.close();

    const yesterdayTs = Date.parse('2027-01-02T21:30:00.000+08:00');
    const todayMorningTs = Date.parse('2027-01-03T09:15:00.000+08:00');
    const todayNoonTs = Date.parse('2027-01-03T12:40:00.000+08:00');
    const todayAfternoonTs = Date.parse('2027-01-03T15:00:00.000+08:00');
    const queryNowTs = Date.parse('2027-01-03T15:10:00.000+08:00');

    const windowCheck = computeDayWindow(queryNowTs, 'Asia/Shanghai');
    expect(windowCheck.dateKey).toBe('2027-01-03');
    expect(windowCheck.dayStartMs).toBe(Date.parse('2027-01-03T00:00:00.000+08:00'));

    const store = new DeskMemoryStore({
      dbPath,
      timeZone: 'Asia/Shanghai',
      absenceFrames: 2,
    });

    try {
      // Legacy 'book' migrated cleanly
      const migrated = store.getAllObjects();
      expect(migrated.some((o) => o.track_id === 'book' && o.x_mm === 210)).toBe(true);

      // Yesterday's events (must NOT pollute today's daily digest)
      store.ingestSkillEvent({
        kind: 'tidy_desk',
        timestamp_ms: yesterdayTs,
        items_moved: 9,
        status: 'completed',
      });
      store.ingestSkillEvent({
        kind: 'reading_session',
        timestamp_ms: yesterdayTs + 60_000,
        duration_ms: 45 * 60_000,
      });
      store.recordOrchTaskCompleted({
        taskId: 'tsk_yesterday_1',
        title: 'Yesterday refactor',
        timestampMs: yesterdayTs + 120_000,
      });

      // Today's events: 2 completed tidy_desk (3 + 2 = 5 items), 1 failed tidy_desk (ignored)
      store.ingestSkillEvent({
        kind: 'tidy_desk',
        timestamp_ms: todayMorningTs,
        items_moved: 3,
        status: 'completed',
      });
      store.ingestSkillEvent({
        kind: 'tidy_desk',
        timestamp_ms: todayMorningTs + 30_000,
        items_moved: 0,
        status: 'failed',
      });
      store.ingestSkillEvent({
        kind: 'tidy_desk',
        timestamp_ms: todayNoonTs,
        items_moved: 2,
        status: 'completed',
      });

      // Today's completed reading session (20 min) + active in-progress reading (10 min up to queryNowTs)
      store.ingestSkillEvent({
        kind: 'reading_session',
        timestamp_ms: todayMorningTs + 600_000,
        duration_ms: 20 * 60_000,
      });
      store.ingestSceneState({
        timestamp_ms: todayAfternoonTs,
        ambient_lux: 180,
        person_head_3d: { x_mm: 0, y_mm: 0, z_mm: 0, valid: true },
        book_center_3d: { x_mm: 210, y_mm: 15, z_mm: 0, valid: true },
        phone_center_3d: { x_mm: 0, y_mm: 0, z_mm: 0, valid: false },
        neck_tilt_deg: 12,
        doa_angle_deg: 0,
        has_person: true,
        has_book: true,
        has_phone: false,
        wake_triggered: false,
        reading_debounced: true,
        posture_bad_debounced: false,
        camera_id: 0,
      });

      // Today's ORCH completed tasks (with duplicate taskId to verify idempotency)
      expect(
        store.recordOrchTaskCompleted({
          taskId: 'tsk_today_a',
          title: 'Implement FlightRecorder keyframe index',
          timestampMs: todayMorningTs + 900_000,
        }),
      ).toBe(true);
      expect(
        store.recordOrchTaskCompleted({
          taskId: 'tsk_today_a',
          title: 'Duplicate status emission',
          timestampMs: todayMorningTs + 901_000,
        }),
      ).toBe(false);
      expect(
        store.recordOrchTaskCompleted({
          taskId: 'tsk_today_b',
          title: 'Upgrade DeskMemoryStore v2',
          timestampMs: todayNoonTs + 300_000,
        }),
      ).toBe(true);

      const digestRes = store.queryDeskMemory('今天干了哪些活？', queryNowTs);
      expect(digestRes.intent).toBe('daily_digest');
      expect(digestRes.dailyDigest.dateKey).toBe('2027-01-03');
      expect(digestRes.dailyDigest.tidyCount).toBe(2);
      expect(digestRes.dailyDigest.tidyItemsTotal).toBe(5);
      expect(digestRes.dailyDigest.readingMinutes).toBe(30);
      expect(digestRes.dailyDigest.orchTasksCompleted).toBe(2);
      expect(digestRes.dailyDigest.orchCompletedTaskTitles).toEqual([
        'Implement FlightRecorder keyframe index',
        'Upgrade DeskMemoryStore v2',
      ]);
      expect(digestRes.spokenSummary).toContain('2027-01-03');
      expect(digestRes.spokenSummary).toContain('整理桌面 2 次（共搬运 5 件物品）');
      expect(digestRes.spokenSummary).toContain('伴读累计 30 分钟');
      expect(digestRes.spokenSummary).toContain('ORCH 完成任务 2 个');

      // Flush active reading session before closing
      store.ingestSceneState({
        timestamp_ms: queryNowTs,
        ambient_lux: 180,
        person_head_3d: { x_mm: 0, y_mm: 0, z_mm: 0, valid: true },
        book_center_3d: { x_mm: 210, y_mm: 15, z_mm: 0, valid: false },
        phone_center_3d: { x_mm: 0, y_mm: 0, z_mm: 0, valid: false },
        neck_tilt_deg: 10,
        doa_angle_deg: 0,
        has_person: true,
        has_book: false,
        has_phone: false,
        wake_triggered: false,
        reading_debounced: false,
        posture_bad_debounced: false,
        camera_id: 0,
      });
    } finally {
      store.close();
    }

    // Reopen persistent SQLite DB and verify all daily metrics survived restart
    const reopened = new DeskMemoryStore({
      dbPath,
      timeZone: 'Asia/Shanghai',
    });
    try {
      const persisted = reopened.getDailyActivityDigest(queryNowTs);
      expect(persisted.dateKey).toBe('2027-01-03');
      expect(persisted.tidyCount).toBe(2);
      expect(persisted.tidyItemsTotal).toBe(5);
      expect(persisted.readingMinutes).toBe(30);
      expect(persisted.orchTasksCompleted).toBe(2);
    } finally {
      reopened.close();
    }
  });
});
