import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import { decodeFlightArchiveZst } from '@luma/flight-recorder';
import {
  formatChaosAuditMarkdown,
  runLumaChaosVerification,
} from '@luma/host';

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

describe('luma-chaos-verify: Embodied Safety Customs 8-Vector Chaos Suite (F35)', () => {
  it('intercepts and cleanly recovers from all 8 chaos fault-injection vectors (100% interception rate) at 0 dB', async () => {
    const outDir = makeTempDir('luma-f35-chaos-');
    const report = await runLumaChaosVerification({ outputDir: outDir });

    expect(report.totalScenarios).toBe(8);
    expect(report.interceptedCount).toBe(8);
    expect(report.interceptionRatePct).toBe(100);
    expect(report.allPassed).toBe(true);

    expect(report.scenarios.map((s) => s.scenarioId)).toEqual([
      'stale_epoch_aba_guard',
      'duplicate_cmd_seq_replay',
      'z20_table_smash_coordinate',
      'virtual_keepout_zone_intrusion',
      'holding_phase_preemption_lock',
      'empty_grasp_plus12_deg_no_slot_pollution',
      'moss_live_drop_cascaded_failover',
      'udp_17448_offline_kws_claw_preserving_estop',
    ]);

    for (const s of report.scenarios) {
      expect(s.intercepted).toBe(true);
      expect(s.stateCleanAfterRecovery).toBe(true);
      expect(s.recoveryMs).toBeGreaterThan(0);
    }

    expect(report.blackboxPath).toBeDefined();
    expect(fs.existsSync(report.blackboxPath!)).toBe(true);
    const decoded = decodeFlightArchiveZst(fs.readFileSync(report.blackboxPath!));
    expect(decoded.event_count).toBeGreaterThanOrEqual(8);

    const md = formatChaosAuditMarkdown(report);
    expect(md).toContain('100% INTERCEPTED');
    expect(fs.existsSync(path.join(outDir, 'chaos-audit.json'))).toBe(true);
    expect(fs.existsSync(path.join(outDir, 'chaos-audit.md'))).toBe(true);
  });

  it('accurately flags a failing audit if a safety customs gate is disabled', async () => {
    const report = await runLumaChaosVerification({
      twinConfig: {
        disableZFloorGuard: true,
      },
    });

    expect(report.allPassed).toBe(false);
    expect(report.interceptedCount).toBe(7);
    const zFloorEntry = report.scenarios.find(
      (s) => s.scenarioId === 'z20_table_smash_coordinate',
    );
    expect(zFloorEntry?.intercepted).toBe(false);
  });
});
