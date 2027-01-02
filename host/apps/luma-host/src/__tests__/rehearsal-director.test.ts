import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import { decodeFlightArchiveZst } from '@luma/flight-recorder';
import {
  formatRehearsalMarkdownReport,
  StageRehearsalDirector,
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

describe('StageRehearsalDirector / luma-rehearsal (F34)', () => {
  it('runs the full 300s 5-act stage script silently, scores 100/100 (Grade S), and exports a verified fallback .lumarec.zst archive', async () => {
    const outDir = makeTempDir('luma-f34-out-');
    const zstPath = path.join(outDir, 'stage-fallback-0116.lumarec.zst');

    const director = new StageRehearsalDirector({
      outputDir: outDir,
      outputZstPath: zstPath,
      mockWorkerDelayMs: 35,
    });

    const report = await director.runRehearsal();

    expect(report.allActsPassed).toBe(true);
    expect(report.acts).toHaveLength(5);
    expect(report.totalScore).toBe(100);
    expect(report.maxScore).toBe(100);
    expect(report.grade).toBe('S');
    expect(report.failedActs).toHaveLength(0);
    expect(report.scriptTargetDurationSec).toBe(300);

    // Verify exported fallback .lumarec.zst exists and decodes cleanly for F32 offline replay
    expect(report.archiveExported).toBe(true);
    expect(fs.existsSync(zstPath)).toBe(true);
    const zstBytes = fs.readFileSync(zstPath);
    expect(zstBytes.byteLength).toBeGreaterThan(100);

    const archive = decodeFlightArchiveZst(zstBytes);
    expect(archive.format).toBe('lumarec-v1');
    expect(archive.profile).toBe('stage-demo');
    expect(archive.event_count).toBeGreaterThanOrEqual(15);
    // Spans the 5-act virtual 300s timeline (5s .. 298s)
    expect(archive.end_ms - archive.start_ms).toBeGreaterThanOrEqual(290_000);

    // Verify Markdown & JSON report artifacts
    expect(fs.existsSync(path.join(outDir, 'rehearsal-report.json'))).toBe(true);
    expect(fs.existsSync(path.join(outDir, 'rehearsal-report.md'))).toBe(true);
    const md = formatRehearsalMarkdownReport(report);
    expect(md).toContain('PASS (ALL 5 ACTS GREEN)');
    expect(md).toContain('100 / 100');
  });

  it('pinpoints exact act number, failed step, and bottleneck on assertion failure or timeout, and withholds broken fallback .lumarec.zst', async () => {
    const outDir = makeTempDir('luma-f34-fail-');
    const zstPath = path.join(outDir, 'should-not-export.lumarec.zst');

    const director = new StageRehearsalDirector({
      outputZstPath: zstPath,
      mockWorkerDelayMs: 30,
      actOverrides: {
        // 1. Force soft latency budget deduction on Act 2
        2: {
          softBudgetMs: 1,
        },
        // 2. Inject hard timeout failure on Act 4
        4: {
          hardTimeoutMs: 40,
          afterExecute: async (ctx) => {
            await ctx.runStep('simulated_override_hang', '注入超时卡顿故障', async () => {
              await new Promise((r) => setTimeout(r, 150));
            });
          },
        },
      },
    });

    const report = await director.runRehearsal();

    expect(report.allActsPassed).toBe(false);
    expect(report.totalScore).toBeLessThan(80);

    // Act 2 passed assertions but incurred latency penalty deduction
    const act2 = report.acts.find((a) => a.actNumber === 2)!;
    expect(act2.status).toBe('passed');
    expect(act2.latencyPenaltyPoints).toBeGreaterThan(0);
    expect(act2.pointsEarned).toBeLessThan(act2.maxPoints);

    // Act 4 failed with exact actNumber=4, failedStep='simulated_override_hang', and diagnostic
    const act4 = report.acts.find((a) => a.actNumber === 4)!;
    expect(act4.status).toBe('failed');
    expect(act4.pointsEarned).toBe(0);
    expect(act4.failedStep).toBe('simulated_override_hang');
    expect(act4.diagnostic).toContain('Timeout');

    expect(report.failedActs).toHaveLength(1);
    expect(report.failedActs[0]?.actNumber).toBe(4);
    expect(report.failedActs[0]?.failedStep).toBe('simulated_override_hang');

    // Broken rehearsal MUST NOT overwrite/export a fallback .lumarec.zst archive
    expect(report.archiveExported).toBe(false);
    expect(fs.existsSync(zstPath)).toBe(false);

    const md = formatRehearsalMarkdownReport(report);
    expect(md).toContain('FAIL');
    expect(md).toContain('simulated_override_hang');
  });
});
