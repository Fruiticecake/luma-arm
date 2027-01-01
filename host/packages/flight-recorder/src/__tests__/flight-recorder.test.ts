import { describe, expect, it } from 'vitest';
import {
  decodeFlightArchiveZst,
  FlightRecorder,
  FlightReplayEngine,
} from '@luma/flight-recorder';

describe('@luma/flight-recorder', () => {
  it('enforces 5-minute sliding window and 16 MiB budget across 10-minute 20Hz stress', () => {
    const maxWindowMs = 5 * 60 * 1000;
    const maxBytes = 16 * 1024 * 1024;
    const rec = new FlightRecorder({
      profile: 'stage-demo',
      maxWindowMs,
      maxBytes,
    });

    // 10 minutes * 60s * 20Hz = 12,000 frames
    const startMs = 1_700_000_000_000;
    for (let i = 0; i < 12_000; i++) {
      rec.record(
        'telemetry',
        {
          seq: i,
          items: [{ label: 'orange_bottle', x_mm: 240 + (i % 5), y_mm: -30, present: true }],
          activeSkill: 'reading_assist',
          epoch: 10,
        },
        { tsMs: startMs + i * 50, key: 'luma/v3/telemetry/desk_objects' },
      );
    }

    const st = rec.stats();
    expect(st.spanMs).toBeLessThanOrEqual(maxWindowMs);
    expect(st.byteSize).toBeLessThanOrEqual(maxBytes);
    expect(st.evictedCount).toBeGreaterThan(5_000);
  });

  it('roundtrips Zstd .lumarec.zst, redacts home profile paths, and seeks in < 50ms', () => {
    const rec = new FlightRecorder({
      profile: 'home',
      redactFn: (s) => s.replaceAll('C:\\SecretJob', '<workspace>').replace(/sk-[A-Za-z0-9]+/g, '[REDACTED_KEY]'),
    });

    const base = 100_000;
    for (let i = 0; i < 400; i++) {
      rec.record(
        'telemetry',
        {
          note: `C:\\SecretJob\\doc.md key=sk-secret123456`,
          items: [{ label: 'orange_bottle', x_mm: 200 + (i % 40), y_mm: 10, present: true }],
          epoch: i < 200 ? 1 : 2,
        },
        { tsMs: base + i * 100 },
      );
    }
    rec.record('orch', { taskId: 'tsk_1', title: '整理复盘', status: 'review', scope: 'notes/**' }, { tsMs: base + 15_000 });
    rec.record('safety', { code: 'workspace_z_floor' }, { tsMs: base + 25_000 });

    const zst = rec.exportZst();
    expect(zst.byteLength).toBeGreaterThan(0);

    const decoded = decodeFlightArchiveZst(zst);
    const serialized = JSON.stringify(decoded);
    expect(serialized).not.toContain('SecretJob');
    expect(serialized).not.toContain('sk-secret123456');

    const replay = FlightReplayEngine.fromZst(zst);
    const t0 = performance.now();
    const mid = replay.seek(20_000);
    const seekMs = performance.now() - t0;
    expect(seekMs).toBeLessThan(50);
    expect(mid.orch.tasks.tsk_1.status).toBe('review');
    expect(mid.safety.blocks).toBe(0);

    const late = replay.seek(30_000);
    expect(late.safety.blocks).toBe(1);
    expect(late.safety.activeEpoch).toBe(2);
  });
});
