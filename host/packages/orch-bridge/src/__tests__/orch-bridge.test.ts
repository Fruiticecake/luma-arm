import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import { parse } from 'yaml';
import {
  ensureOrchWorkspaceConfig,
  MockWorkerExecutor,
  OrchBridge,
  resolveWin32Executable,
  scopesOverlap,
} from '@luma/orch-bridge';

const tempDirs: string[] = [];
function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

async function waitFor<T>(fn: () => Promise<T | null | undefined> | T | null | undefined, timeoutMs = 8000): Promise<T> {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const val = await fn();
    if (val) return val;
    await new Promise((r) => setTimeout(r, 40));
  }
  throw new Error(`waitFor timed out after ${timeoutMs}ms`);
}

afterEach(() => {
  while (tempDirs.length) {
    const dir = tempDirs.pop()!;
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

describe('@luma/orch-bridge', () => {
  it('bootstraps .orchestry/config.yml with manual approval, shared workspace, and disables agt_creator', () => {
    const root = makeTempDir('luma-orch-cfg-');
    const creatorDir = path.join(root, '.orchestry', 'agents');
    fs.mkdirSync(creatorDir, { recursive: true });
    fs.writeFileSync(
      path.join(creatorDir, 'agt_creator.yml'),
      'id: agt_creator\nname: creator\nstatus: idle\nconfig:\n  approval_policy: auto\n',
      'utf8',
    );

    const cfgPath = ensureOrchWorkspaceConfig(root, { projectName: 'test-proj' });
    const cfg = parse(fs.readFileSync(cfgPath, 'utf8')) as {
      defaults: { agent: { approval_policy: string; workspace_mode: string } };
    };
    expect(cfg.defaults.agent.approval_policy).toBe('manual');
    expect(cfg.defaults.agent.workspace_mode).toBe('shared');

    const creator = parse(fs.readFileSync(path.join(creatorDir, 'agt_creator.yml'), 'utf8')) as {
      status: string;
      config: { approval_policy: string };
    };
    expect(creator.status).toBe('disabled');
    expect(creator.config.approval_policy).toBe('manual');
  });

  it('detects overlapping and disjoint scope globs accurately', () => {
    expect(scopesOverlap(['docs/**'], ['docs/guide.md'])).toBe(true);
    expect(scopesOverlap(['07_面试与复盘/**'], ['07_面试与复盘/复盘.md'])).toBe(true);
    expect(scopesOverlap(['docs/**'], ['src/**'])).toBe(false);
    expect(scopesOverlap(['a/b.md'], ['a/c.md'])).toBe(false);
  });

  it('resolves Windows executables safely', () => {
    const res = resolveWin32Executable('node', process.platform);
    expect(res.command.length).toBeGreaterThan(0);
    if (process.platform === 'win32') {
      expect(res.found).toBe(true);
      const fallback = resolveWin32Executable('nonexistent-cli-tool-xyz', 'win32');
      expect(fallback.command.endsWith('.cmd')).toBe(true);
    }
  });

  it('runs real @oxgeneral/orch container on non-git dir: enforces manual review gate and approves/rejects', async () => {
    const root = makeTempDir('luma-orch-e2e-');
    const mockWorker = new MockWorkerExecutor(async () => ({
      delayMs: 80,
      summary: '已整理完成舞台联调复盘要点',
      filesChanged: ['notes/stage.md'],
    }));

    const bridge = new OrchBridge({
      workspaceRoot: root,
      projectName: 'unit-test',
      defaultAdapter: 'mock-worker',
      pollIntervalMs: 150,
      maxConcurrentAgents: 2,
      customAdapters: [mockWorker],
      defaultWorkers: [{ name: 'worker-1', adapter: 'mock-worker', role: 'writer' }],
      wrapWin32Adapters: false,
    });

    const events: string[] = [];
    let reviewCue: string | undefined;
    bridge.on('task:in_progress', () => events.push('in_progress'));
    bridge.on('task:review_ready', (evt) => {
      events.push('review');
      reviewCue = evt.cue;
    });
    bridge.on('task:done', () => events.push('done'));

    await bridge.init();
    try {
      const receipt = await bridge.dispatchTask({
        title: '整理舞台复盘',
        description: '更新 stage.md',
        scope: 'notes/**',
      });
      expect(receipt.accepted).toBe(true);

      // Must pause strictly at review — never auto-skip to done!
      await waitFor(() => (events.includes('review') ? true : null), 8000);
      await new Promise((r) => setTimeout(r, 250));
      const pendingTask = await bridge.getTask(receipt.task_id);
      expect(pendingTask.status).toBe('review');
      expect(reviewCue).toBe('double_nod');

      // Explicit voice reject transitions review -> todo with feedback
      const rej = await bridge.reviewAction({
        task_id: receipt.task_id,
        decision: 'reject',
        feedback: '补充延迟数据',
      });
      expect(rej.ok).toBe(true);
      expect(rej.status).toBe('todo');

      // Wait for re-run to hit review again
      const secondReview = await waitFor(async () => {
        const t = await bridge.getTask(receipt.task_id);
        return t.status === 'review' ? t : null;
      }, 8000);
      expect(secondReview.status).toBe('review');

      // Explicit voice approve transitions review -> done
      const app = await bridge.reviewAction({
        task_id: receipt.task_id,
        decision: 'approve',
      });
      expect(app.ok).toBe(true);
      expect(app.status).toBe('done');
      await waitFor(() => (events.includes('done') ? true : null), 2000);
      expect(events).toContain('done');
    } finally {
      await bridge.dispose();
    }
  });

  it('runs disjoint scopes in parallel and serializes overlapping scopes', async () => {
    const root = makeTempDir('luma-orch-scope-');
    const mockWorker = new MockWorkerExecutor(async () => ({
      delayMs: 250,
      summary: 'ok',
    }));

    const bridge = new OrchBridge({
      workspaceRoot: root,
      projectName: 'scope-test',
      defaultAdapter: 'mock-worker',
      pollIntervalMs: 120,
      maxConcurrentAgents: 2,
      customAdapters: [mockWorker],
      defaultWorkers: [
        { name: 'w1', adapter: 'mock-worker' },
        { name: 'w2', adapter: 'mock-worker' },
      ],
      wrapWin32Adapters: false,
    });

    await bridge.init();
    try {
      // Disjoint scopes should overlap in execution
      const d1 = await bridge.dispatchTask({ title: 'A', description: 'A', scope: 'docs/**' });
      const d2 = await bridge.dispatchTask({ title: 'B', description: 'B', scope: 'src/**' });

      await waitFor(
        () =>
          bridge.getTaskStatus(d1.task_id) === 'review' &&
          bridge.getTaskStatus(d2.task_id) === 'review'
            ? true
            : null,
        10000,
      );
      expect((await bridge.getTask(d1.task_id)).status).toBe('review');
      expect((await bridge.getTask(d2.task_id)).status).toBe('review');
      expect(mockWorker.maxConcurrentObserved).toBe(2);

      // Reset counter and test overlapping scopes
      mockWorker.maxConcurrentObserved = 0;
      const o1 = await bridge.dispatchTask({ title: 'C1', description: 'C1', scope: 'shared/**' });
      const o2 = await bridge.dispatchTask({ title: 'C2', description: 'C2', scope: 'shared/notes.md' });

      await waitFor(
        () =>
          bridge.getTaskStatus(o1.task_id) === 'review' &&
          bridge.getTaskStatus(o2.task_id) === 'review'
            ? true
            : null,
        10000,
      );
      expect((await bridge.getTask(o1.task_id)).status).toBe('review');
      expect((await bridge.getTask(o2.task_id)).status).toBe('review');
      expect(mockWorker.maxConcurrentObserved).toBe(1);
    } finally {
      await bridge.dispose();
    }
  });
});
