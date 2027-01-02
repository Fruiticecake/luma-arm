import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import {
  execSilent,
  isSensitiveReviewFilePath,
  MockWorkerExecutor,
  OrchBridge,
  redactReviewSecrets,
} from '@luma/orch-bridge';

const tempDirs: string[] = [];
function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

async function initTempGitRepo(dir: string): Promise<void> {
  await execSilent('git', ['init'], { cwd: dir });
  await execSilent('git', ['config', 'user.email', 'test@luma.local'], { cwd: dir });
  await execSilent('git', ['config', 'user.name', 'Luma Test'], { cwd: dir });
}

async function waitForReview(bridge: OrchBridge, taskId: string, timeoutMs = 8000) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const task = await bridge.getTask(taskId);
    if (task.status === 'review') return task;
    await new Promise((r) => setTimeout(r, 40));
  }
  throw new Error(`Timed out waiting for task ${taskId} to reach review`);
}

afterEach(() => {
  while (tempDirs.length) {
    const dir = tempDirs.pop()!;
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

describe('diff-review-inspector / orch_inspect_review (F11)', () => {
  it('identifies sensitive .env / credential paths and redacts inline API keys & tokens', () => {
    expect(isSensitiveReviewFilePath('.env')).toBe(true);
    expect(isSensitiveReviewFilePath('host/.env.staging')).toBe(true);
    expect(isSensitiveReviewFilePath('keys/id_ed25519')).toBe(true);
    expect(isSensitiveReviewFilePath('src/config.ts')).toBe(false);

    const raw = [
      '+const key = "sk-dummy-fixture-1234567890";',
      '+PROVIDER_API_KEY=dummy_fixture_value_999',
      '+Authorization: Bearer dummyBearerFixtureToken12345',
    ].join('\n');

    const safe = redactReviewSecrets(raw);
    expect(safe).not.toContain('sk-dummy-fixture-1234567890');
    expect(safe).not.toContain('dummy_fixture_value_999');
    expect(safe).not.toContain('dummyBearerFixtureToken12345');
    expect(safe).toContain('[REDACTED_KEY]');
    expect(safe).toContain('[REDACTED_SECRET]');
    expect(safe).toContain('Bearer [REDACTED]');
  });

  it('extracts multi-file git diff stats, supports single-file drill-down, truncates oversized hunks, and redacts .env* & inline secrets', async () => {
    const repo = makeTempDir('luma-f11-git-');
    await initTempGitRepo(repo);

    fs.mkdirSync(path.join(repo, 'src'), { recursive: true });
    fs.writeFileSync(
      path.join(repo, 'src', 'math.ts'),
      'export function add(a: number, b: number): number {\n  return a + b;\n}\n',
      'utf8',
    );
    await execSilent('git', ['add', '.'], { cwd: repo });
    await execSilent('git', ['commit', '-m', 'initial'], { cwd: repo });

    const mockWorker = new MockWorkerExecutor(async (params) => {
      // 1. Modify tracked file with an accidental inline token to verify redaction
      fs.writeFileSync(
        path.join(params.workspace, 'src', 'math.ts'),
        [
          'export function add(a: number, b: number): number {',
          '  return a + b;',
          '}',
          'export const DEV_TOKEN = "tok_super_secret_987654";',
          'export function mul(a: number, b: number): number {',
          '  return a * b;',
          '}',
          '',
        ].join('\n'),
        'utf8',
      );

      // 2. Create untracked oversized file to verify truncation
      const bigLines = Array.from(
        { length: 80 },
        (_, idx) => `export const LINE_${idx} = "line_payload_${idx}_padding_text";`,
      );
      fs.writeFileSync(
        path.join(params.workspace, 'src', 'big-table.ts'),
        bigLines.join('\n') + '\n',
        'utf8',
      );

      // 3. Touch a sensitive .env.staging file within workspace to verify full file omission
      fs.writeFileSync(
        path.join(params.workspace, 'src', '.env.staging'),
        'PROVIDER_API_KEY=sk-dummy-never-appear-anywhere-123456\n',
        'utf8',
      );

      return {
        delayMs: 30,
        summary: 'Added mul(), generated big-table.ts, and ran unit tests',
        filesChanged: ['src/math.ts', 'src/big-table.ts', 'src/.env.staging'],
      };
    });

    const bridge = new OrchBridge({
      workspaceRoot: repo,
      projectName: 'diff-review-test',
      defaultAdapter: 'mock-worker',
      pollIntervalMs: 80,
      wrapWin32Adapters: false,
      customAdapters: [mockWorker],
      defaultWorkers: [{ name: 'w1', adapter: 'mock-worker' }],
    });

    await bridge.init();
    try {
      // No pending review task yet
      const emptyRes = await bridge.inspectReview();
      expect(emptyRes.ok).toBe(false);
      expect(emptyRes.error_code).toBe('NO_PENDING_REVIEW_TASK');

      const receipt = await bridge.dispatchTask({
        title: '扩展数学计算模块',
        description: '补充乘法与常量表',
        scope: 'src/**',
      });
      await waitForReview(bridge, receipt.task_id);

      // Inject simulated test_results onto task proof to verify test digest extraction
      const storedTask = await bridge.getTask(receipt.task_id);
      storedTask.proof = {
        ...storedTask.proof,
        files_changed: storedTask.proof?.files_changed ?? [],
        test_results: '✓ test_pass: PASSED (14 tests)',
      };
      await bridge.getContainer().taskStore.save(storedTask);

      // 1. Default overview query (omitting task_id picks latest pending review task!)
      const overview = await bridge.inspectReview();
      expect(overview.ok).toBe(true);
      expect(overview.task_id).toBe(receipt.task_id);
      expect(overview.total_files_changed).toBe(3);
      expect(overview.total_additions).toBeGreaterThan(80);
      expect(overview.test_results).toContain('PASSED');
      expect(overview.voice_summary).toContain('扩展数学计算模块');

      // Ensure zero secrets appear anywhere in serialized overview
      const serializedOverview = JSON.stringify(overview);
      expect(serializedOverview).not.toContain('sk-dummy-never-appear-anywhere-123456');
      expect(serializedOverview).not.toContain('tok_super_secret_987654');

      const envEntry = overview.files.find((f) => f.path === 'src/.env.staging');
      expect(envEntry?.redacted).toBe(true);
      expect(envEntry?.hunk_preview).toContain('REDACTED: sensitive .env');

      // 2. Single-file drill-down on src/math.ts (by basename or relative path)
      const mathFocus = await bridge.inspectReview({
        task_id: receipt.task_id,
        file_path: 'math.ts',
      });
      expect(mathFocus.ok).toBe(true);
      expect(mathFocus.focused_file).toBe('src/math.ts');
      expect(mathFocus.files).toHaveLength(1);
      expect(mathFocus.files[0]?.redacted).toBe(true);
      expect(mathFocus.files[0]?.hunk_preview).toContain('[REDACTED_SECRET]');
      expect(mathFocus.files[0]?.hunk_preview).toContain('function mul');

      // 3. Single-file drill-down with small max_hunk_chars verifies clean truncation
      const bigFocus = await bridge.inspectReview({
        task_id: receipt.task_id,
        file_path: 'src/big-table.ts',
        max_hunk_chars: 250,
      });
      expect(bigFocus.ok).toBe(true);
      expect(bigFocus.files[0]?.truncated).toBe(true);
      expect(bigFocus.files[0]?.hunk_preview).toContain('[truncated');

      // 4. Reject path traversal attempts cleanly
      const traversal = await bridge.inspectReview({
        task_id: receipt.task_id,
        file_path: '../../etc/passwd',
      });
      expect(traversal.ok).toBe(false);
      expect(traversal.error_code).toBe('UNSAFE_FILE_PATH');
    } finally {
      await bridge.dispose();
    }
  });
});
