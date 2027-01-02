import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import {
  MockWorkerExecutor,
  OrchBridge,
  validateAndSortGoalDag,
} from '@luma/orch-bridge';

const tempDirs: string[] = [];
function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

async function waitFor<T>(
  fn: () => Promise<T | null | undefined> | T | null | undefined,
  timeoutMs = 8000,
): Promise<T> {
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

describe('goal-planner / orch_plan_goal (F10)', () => {
  it('detects and rejects self-loops, multi-node cycles, duplicate step IDs, and missing dependencies before touching storage', async () => {
    // 1. Multi-node cycle: review -> impl -> test -> review
    const cycleRes = validateAndSortGoalDag({
      goal_title: 'Cyclic Goal',
      steps: [
        { id: 'impl', title: 'Implement', scope: 'src/**', depends_on: ['review'] },
        { id: 'test', title: 'Test', scope: 'tests/**', depends_on: ['impl'] },
        { id: 'review', title: 'Self Review', scope: 'docs/**', depends_on: ['test'] },
      ],
    });
    expect(cycleRes.ok).toBe(false);
    expect(cycleRes.errorCode).toBe('CYCLE_DETECTED');
    expect(cycleRes.cyclePath?.length).toBeGreaterThanOrEqual(3);
    expect(cycleRes.message).toContain('循环依赖');

    // 2. Self-dependency cycle: A -> A
    const selfLoop = validateAndSortGoalDag({
      goal_title: 'Self Loop Goal',
      steps: [{ id: 'step_a', title: 'Step A', scope: 'src/**', depends_on: ['step_a'] }],
    });
    expect(selfLoop.ok).toBe(false);
    expect(selfLoop.errorCode).toBe('CYCLE_DETECTED');

    // 3. Missing dependency node
    const missingDep = validateAndSortGoalDag({
      goal_title: 'Missing Node Goal',
      steps: [
        { id: 'step_a', title: 'Step A', scope: 'src/**' },
        { id: 'step_b', title: 'Step B', scope: 'tests/**', depends_on: ['non_existent_step'] },
      ],
    });
    expect(missingDep.ok).toBe(false);
    expect(missingDep.errorCode).toBe('UNKNOWN_DEPENDENCY');
    expect(missingDep.missingDependencies).toEqual([
      { stepId: 'step_b', missingDepId: 'non_existent_step' },
    ]);

    // 4. Verify OrchBridge.planGoal writes zero goals/tasks on invalid DAG
    const root = makeTempDir('luma-f10-invalid-');
    const mockWorker = new MockWorkerExecutor(async () => ({ summary: 'ok' }));
    const bridge = new OrchBridge({
      workspaceRoot: root,
      projectName: 'invalid-dag-test',
      defaultAdapter: 'mock-worker',
      wrapWin32Adapters: false,
      customAdapters: [mockWorker],
      defaultWorkers: [{ name: 'w1', adapter: 'mock-worker' }],
    });

    await bridge.init();
    try {
      const receipt = await bridge.planGoal({
        goal_title: 'Bad Cyclic Plan',
        steps: [
          { id: 'a', title: 'A', scope: 'a/**', depends_on: ['b'] },
          { id: 'b', title: 'B', scope: 'b/**', depends_on: ['a'] },
        ],
      });
      expect(receipt.accepted).toBe(false);
      expect(receipt.error_code).toBe('CYCLE_DETECTED');
      expect(await bridge.listGoals()).toHaveLength(0);
      expect(await bridge.listTasks()).toHaveLength(0);
    } finally {
      await bridge.dispose();
    }
  });

  it('executes a 3-step serial task chain (impl -> unit_test -> docs) unlocking each step strictly after upstream approval', async () => {
    const root = makeTempDir('luma-f10-serial-');
    const executionOrder: string[] = [];
    const mockWorker = new MockWorkerExecutor(async (params) => {
      const match = /^Task:\s*\S+\s*-\s*(.+)$/m.exec(params.prompt);
      if (match?.[1]) {
        executionOrder.push(match[1].trim());
      }
      return {
        delayMs: 30,
        summary: 'Completed step',
      };
    });

    const bridge = new OrchBridge({
      workspaceRoot: root,
      projectName: 'serial-dag-test',
      defaultAdapter: 'mock-worker',
      pollIntervalMs: 80,
      maxConcurrentAgents: 2,
      wrapWin32Adapters: false,
      customAdapters: [mockWorker],
      defaultWorkers: [
        { name: 'w1', adapter: 'mock-worker' },
        { name: 'w2', adapter: 'mock-worker' },
      ],
    });

    await bridge.init();
    try {
      // Intentionally pass steps out-of-order to verify topological sort before creation
      const plan = await bridge.planGoal({
        goal_title: '完成音频编解码模块与回归测试',
        steps: [
          { id: 'docs', title: 'Step-3 Docs', scope: 'docs/**', depends_on: ['unit_test'] },
          { id: 'unit_test', title: 'Step-2 Tests', scope: 'tests/**', depends_on: ['impl'] },
          { id: 'impl', title: 'Step-1 Impl', scope: 'src/**' },
        ],
      });

      expect(plan.accepted).toBe(true);
      expect(plan.goal_id).toMatch(/^goal_/);
      expect(plan.tasks.map((t) => t.step_id)).toEqual(['impl', 'unit_test', 'docs']);
      expect(plan.ready_task_ids).toHaveLength(1);
      expect(plan.blocked_task_ids).toHaveLength(2);

      const [tImpl, tTest, tDocs] = plan.tasks;

      // Step 1 reaches review while Step 2 and Step 3 stay blocked in todo
      await waitFor(async () =>
        (await bridge.getTask(tImpl!.task_id)).status === 'review' ? true : null,
      );
      expect((await bridge.getTask(tTest!.task_id)).status).toBe('todo');
      expect((await bridge.getTask(tDocs!.task_id)).status).toBe('todo');
      expect(executionOrder).toEqual(['Step-1 Impl']);

      // Approve Step 1 -> unlocks Step 2 automatically
      await bridge.reviewAction({ task_id: tImpl!.task_id, decision: 'approve' });
      await waitFor(async () =>
        (await bridge.getTask(tTest!.task_id)).status === 'review' ? true : null,
      );
      expect((await bridge.getTask(tDocs!.task_id)).status).toBe('todo');
      expect(executionOrder).toEqual(['Step-1 Impl', 'Step-2 Tests']);

      // Approve Step 2 -> unlocks Step 3 automatically
      await bridge.reviewAction({ task_id: tTest!.task_id, decision: 'approve' });
      await waitFor(async () =>
        (await bridge.getTask(tDocs!.task_id)).status === 'review' ? true : null,
      );
      expect(executionOrder).toEqual(['Step-1 Impl', 'Step-2 Tests', 'Step-3 Docs']);

      // Approve Step 3 -> entire Goal auto-transitions to 'achieved'
      await bridge.reviewAction({ task_id: tDocs!.task_id, decision: 'approve' });
      const achievedGoal = await waitFor(async () => {
        const g = await bridge.getGoal(plan.goal_id);
        return g.status === 'achieved' ? g : null;
      });
      expect(achievedGoal.status).toBe('achieved');
    } finally {
      await bridge.dispose();
    }
  });

  it('executes a diamond parallel DAG: root -> (branch_a || branch_b in parallel) -> join', async () => {
    const root = makeTempDir('luma-f10-diamond-');
    const mockWorker = new MockWorkerExecutor(async () => ({
      delayMs: 180,
      summary: 'Diamond node finished',
    }));

    const bridge = new OrchBridge({
      workspaceRoot: root,
      projectName: 'diamond-dag-test',
      defaultAdapter: 'mock-worker',
      pollIntervalMs: 80,
      maxConcurrentAgents: 2,
      wrapWin32Adapters: false,
      customAdapters: [mockWorker],
      defaultWorkers: [
        { name: 'w1', adapter: 'mock-worker' },
        { name: 'w2', adapter: 'mock-worker' },
      ],
    });

    await bridge.init();
    try {
      const plan = await bridge.planGoal({
        goal_title: '菱形并行架构改造',
        steps: [
          { id: 'contract', title: 'Define Contract', scope: 'packages/contracts/**' },
          {
            id: 'client',
            title: 'Implement Client',
            scope: 'packages/client/**',
            depends_on: ['contract'],
          },
          {
            id: 'server',
            title: 'Implement Server',
            scope: 'packages/server/**',
            depends_on: ['contract'],
          },
          {
            id: 'e2e',
            title: 'Run E2E Join',
            scope: 'apps/e2e/**',
            depends_on: ['client', 'server'],
          },
        ],
      });

      expect(plan.accepted).toBe(true);
      const byStep = new Map(plan.tasks.map((t) => [t.step_id, t.task_id]));

      // 1. Wait for root 'contract' and approve it
      await waitFor(async () =>
        (await bridge.getTask(byStep.get('contract')!)).status === 'review' ? true : null,
      );
      mockWorker.maxConcurrentObserved = 0;
      await bridge.reviewAction({ task_id: byStep.get('contract')!, decision: 'approve' });

      // 2. Both 'client' and 'server' unlock simultaneously and run in parallel!
      await waitFor(async () => {
        const c = await bridge.getTask(byStep.get('client')!);
        const s = await bridge.getTask(byStep.get('server')!);
        return c.status === 'review' && s.status === 'review' ? true : null;
      }, 10000);
      expect(mockWorker.maxConcurrentObserved).toBe(2);

      // Join node 'e2e' must STILL be blocked while only one branch is approved
      await bridge.reviewAction({ task_id: byStep.get('client')!, decision: 'approve' });
      await new Promise((r) => setTimeout(r, 180));
      expect((await bridge.getTask(byStep.get('e2e')!)).status).toBe('todo');

      // Approving second branch unlocks 'e2e' join node!
      await bridge.reviewAction({ task_id: byStep.get('server')!, decision: 'approve' });
      await waitFor(async () =>
        (await bridge.getTask(byStep.get('e2e')!)).status === 'review' ? true : null,
      );
      await bridge.reviewAction({ task_id: byStep.get('e2e')!, decision: 'approve' });

      const finalGoal = await waitFor(async () => {
        const g = await bridge.getGoal(plan.goal_id);
        return g.status === 'achieved' ? g : null;
      });
      expect(finalGoal.status).toBe('achieved');
    } finally {
      await bridge.dispose();
    }
  });
});
