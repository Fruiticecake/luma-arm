import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it } from 'vitest';
import {
  DeskMemoryStore,
  MarkdownMemoryEngine,
  truncateUtf8Bytes,
  WorkspaceProfileGuard,
} from '@luma/memory-engine';

const here = path.dirname(fileURLToPath(import.meta.url));
const demoWorkspaceDir = path.resolve(here, '../../../../../examples/demo-workspace');

const tempDirs: string[] = [];
function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

afterEach(() => {
  while (tempDirs.length) {
    const dir = tempDirs.pop()!;
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

describe('@luma/memory-engine', () => {
  it('loads demo-workspace and keeps L1 summary <= 5120 UTF-8 bytes', () => {
    const guard = new WorkspaceProfileGuard({
      profile: 'stage-demo',
      demoWorkspacePath: demoWorkspaceDir,
      redactHomePath: 'C:\\Users\\PrivateUser\\Job',
    });
    const engine = new MarkdownMemoryEngine(guard);
    const summary = engine.extractL1Summary(5120);

    expect(Buffer.byteLength(summary, 'utf8')).toBeLessThanOrEqual(5120);
    expect(summary).toContain('stage-demo');
    expect(summary).toContain('当前看板');
    expect(summary).not.toContain('PrivateUser');
  });

  it('truncates multi-byte Chinese UTF-8 strings cleanly without breaking characters', () => {
    const text = '露玛桌面搭档'.repeat(200);
    const truncated = truncateUtf8Bytes(text, 128);
    expect(Buffer.byteLength(truncated, 'utf8')).toBeLessThanOrEqual(128);
    expect(truncated).not.toContain('\uFFFD');
  });

  it('searches demo-workspace notes with Chinese and English keywords', () => {
    const guard = new WorkspaceProfileGuard({
      profile: 'stage-demo',
      demoWorkspacePath: demoWorkspaceDir,
    });
    const engine = new MarkdownMemoryEngine(guard);

    const zhHits = engine.readWorkspaceNote('橙色瓶子');
    expect(zhHits.length).toBeGreaterThan(0);
    expect(zhHits.some((h) => h.path.includes('舞台联调复盘'))).toBe(true);

    const enHits = engine.readWorkspaceNote('AEC3');
    expect(enHits.length).toBeGreaterThan(0);
    expect(enHits.some((h) => h.path.includes('dev-issues.md'))).toBe(true);

    const exactHits = engine.readWorkspaceNote('sonora-ffi');
    expect(exactHits.length).toBeGreaterThan(0);
    expect(exactHits[0].path).toContain('dev-issues.md');
  });

  it('blocks path traversal, absolute paths, and redacts secrets & home paths', () => {
    const root = makeTempDir('luma-guard-');
    const guard = new WorkspaceProfileGuard({
      profile: 'home',
      workspacePath: root,
    });

    expect(() => guard.resolveSafePath('../outside.md')).toThrow(/traversal/i);
    expect(() => guard.resolveSafePath(path.resolve(root, 'a.md'))).toThrow(/Absolute/i);

    const redacted = guard.redactText(
      `key=sk-1234567890abcdef auth=Bearer abcdef123456789 path=${root}\\secret.md`,
    );
    expect(redacted).not.toContain('sk-1234567890abcdef');
    expect(redacted).not.toContain('abcdef123456789');
    expect(redacted).not.toContain(root);
    expect(redacted).toContain('[REDACTED_KEY]');
    expect(redacted).toContain('Bearer [REDACTED]');
    expect(redacted).toContain('<workspace>');
  });

  it('blocks symlink escapes outside workspace root', () => {
    const root = makeTempDir('luma-sym-root-');
    const outside = makeTempDir('luma-sym-out-');
    const targetFile = path.join(outside, 'secret.md');
    fs.writeFileSync(targetFile, '# Secret', 'utf8');

    const linkPath = path.join(root, 'escape-dir');
    try {
      fs.symlinkSync(outside, linkPath, 'junction');
    } catch {
      return; // Skip if OS denies symlink creation in this environment.
    }

    const guard = new WorkspaceProfileGuard({ profile: 'home', workspacePath: root });
    expect(() => guard.resolveSafePath('escape-dir/secret.md')).toThrow(/Symlink escape/i);
  });

  it('persists object poses in node:sqlite DeskMemoryStore with debounce and bilingual queries', () => {
    const store = new DeskMemoryStore({ dbPath: ':memory:', debounceMm: 15, absenceFrames: 2 });
    try {
      // First sighting
      store.ingestDeskObjects({
        timestamp_ms: 1000,
        seq: 1,
        camera_id: 0,
        items: [{ label: 'orange_bottle', u_norm: 0.5, v_norm: 0.5, confidence: 0.92, x_mm: 240, y_mm: -45 }],
      });

      // Small jitter (< 15mm) should keep stabilized coordinates (240, -45)
      store.ingestDeskObjects({
        timestamp_ms: 1500,
        seq: 2,
        camera_id: 0,
        items: [{ label: 'orange_bottle', u_norm: 0.5, v_norm: 0.5, confidence: 0.94, x_mm: 244, y_mm: -42 }],
      });

      let q = store.queryDeskMemory('橙色瓶子');
      expect(q.objects).toHaveLength(1);
      expect(q.objects[0].x_mm).toBe(240);
      expect(q.objects[0].y_mm).toBe(-45);
      expect(q.objects[0].present).toBe(true);
      expect(q.objects[0].last_seen_ms).toBe(1500);

      // Significant move (>= 15mm) updates coordinates
      store.ingestDeskObjects({
        timestamp_ms: 2000,
        seq: 3,
        camera_id: 0,
        items: [{ label: 'orange_bottle', u_norm: 0.4, v_norm: 0.4, confidence: 0.95, x_mm: 280, y_mm: -80 }],
      });

      // Object disappears for 2 frames — marked absent, last pose PRESERVED
      store.ingestDeskObjects({ timestamp_ms: 2500, seq: 4, camera_id: 0, items: [] });
      store.ingestDeskObjects({ timestamp_ms: 3000, seq: 5, camera_id: 0, items: [] });

      q = store.queryDeskMemory('我刚才把橙色瓶子放哪了？');
      expect(q.objects).toHaveLength(1);
      expect(q.objects[0].present).toBe(false);
      expect(q.objects[0].x_mm).toBe(280);
      expect(q.objects[0].y_mm).toBe(-80);
      expect(q.objects[0].last_seen_ms).toBe(2000);
      expect(q.spokenSummary).toContain('280');

      // Reading session & tidy_desk activity aggregation
      store.ingestSceneState({
        timestamp_ms: 10_000,
        ambient_lux: 120,
        person_head_3d: { x_mm: 0, y_mm: 0, z_mm: 0, valid: false },
        book_center_3d: { x_mm: 200, y_mm: 0, z_mm: 0, valid: true },
        phone_center_3d: { x_mm: 0, y_mm: 0, z_mm: 0, valid: false },
        neck_tilt_deg: 10,
        doa_angle_deg: 0,
        has_person: true,
        has_book: true,
        has_phone: false,
        wake_triggered: false,
        reading_debounced: true,
        posture_bad_debounced: false,
        camera_id: 0,
      });
      store.ingestSceneState({
        timestamp_ms: 130_000, // 2 minutes later
        ambient_lux: 120,
        person_head_3d: { x_mm: 0, y_mm: 0, z_mm: 0, valid: false },
        book_center_3d: { x_mm: 200, y_mm: 0, z_mm: 0, valid: false },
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
      store.ingestSkillEvent({
        kind: 'tidy_desk',
        timestamp_ms: 140_000,
        items_moved: 3,
        status: 'completed',
      });

      const act = store.queryDeskMemory('今天看了多久书？');
      expect(act.activity.readingMinutes).toBe(2);
      expect(act.activity.tidyCount).toBe(1);
      expect(act.activity.tidyItemsTotal).toBe(3);
    } finally {
      store.close();
    }
  });
});
