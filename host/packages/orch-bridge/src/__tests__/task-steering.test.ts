import fs from 'node:fs';
import http from 'node:http';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import type { ExecuteParams, IAgentAdapter } from '@oxgeneral/orch';
import {
  LumaAntigravityAdapter,
  MockWorkerExecutor,
  OrchBridge,
  PAUSED_TASK_LABEL,
} from '@luma/orch-bridge';

const tempDirs: string[] = [];
const httpServers: http.Server[] = [];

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

afterEach(async () => {
  while (httpServers.length) {
    const srv = httpServers.pop()!;
    await new Promise<void>((resolve) => srv.close(() => resolve()));
  }
  while (tempDirs.length) {
    const dir = tempDirs.pop()!;
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

describe('task-steering / orch_control_task (F12)', () => {
  it('delivers mid-flight steer mailbox messages via MessageService, pauses, and reruns with feedback + mailbox delivery', async () => {
    const root = makeTempDir('luma-f12-steer-');
    const observedPrompts: string[] = [];

    const mockWorker = new MockWorkerExecutor(async (params) => {
      observedPrompts.push(params.prompt);
      // First attempt runs long enough to be steered and paused mid-flight; second completes fast
      const isRerun = params.prompt.includes('改用环形缓冲区实现');
      return {
        delayMs: isRerun ? 40 : 2500,
        summary: isRerun ? 'Implemented with ring buffer' : 'Initial draft',
      };
    });

    const bridge = new OrchBridge({
      workspaceRoot: root,
      projectName: 'steer-pause-retry-test',
      defaultAdapter: 'mock-worker',
      pollIntervalMs: 80,
      wrapWin32Adapters: false,
      customAdapters: [mockWorker],
      defaultWorkers: [{ name: 'w1', adapter: 'mock-worker' }],
    });

    await bridge.init();
    try {
      const receipt = await bridge.dispatchTask({
        title: '实现音频抖动缓冲',
        description: '初版缓冲队列',
        scope: 'src/audio/**',
      });

      await waitFor(async () =>
        (await bridge.getTask(receipt.task_id)).status === 'in_progress' ? true : null,
      );

      // 1. Mid-flight steer (without passing task_id -> auto-selects active in_progress task!)
      const steerRes = await bridge.controlTask({
        action: 'steer',
        message: '注意保持零动态内存分配',
      });
      expect(steerRes.ok).toBe(true);
      expect(steerRes.task_id).toBe(receipt.task_id);
      expect(steerRes.delivered_message_ids?.length).toBeGreaterThanOrEqual(1);

      const agents = await bridge.getContainer().agentService.list();
      const worker = agents.find((a) => a.name === 'w1')!;
      const pendingMsgs = await bridge
        .getContainer()
        .messageService.listPendingForAgent(worker.id);
      expect(pendingMsgs.some((m) => m.body.includes('保持零动态内存分配'))).toBe(true);

      // 2. Pause mid-flight task + verify idempotency
      const pauseRes = await bridge.controlTask({
        task_id: receipt.task_id,
        action: 'pause',
      });
      expect(pauseRes.ok).toBe(true);
      expect(pauseRes.paused).toBe(true);
      expect(pauseRes.status).toBe('cancelled');

      const pausedTask = await bridge.getTask(receipt.task_id);
      expect(pausedTask.labels).toContain(PAUSED_TASK_LABEL);

      const pauseAgain = await bridge.controlTask({
        task_id: receipt.task_id,
        action: 'pause',
      });
      expect(pauseAgain.ok).toBe(true);
      expect(pauseAgain.idempotent).toBe(true);

      // 3. Retry paused task with new voice feedback -> drains mailbox + injects feedback into prompt!
      const retryRes = await bridge.controlTask({
        task_id: receipt.task_id,
        action: 'retry',
        feedback: '改用环形缓冲区实现',
      });
      expect(retryRes.ok).toBe(true);
      expect(retryRes.status).toBe('todo');

      const finished = await waitFor(async () => {
        const t = await bridge.getTask(receipt.task_id);
        return t.status === 'review' ? t : null;
      }, 8000);
      expect(finished.proof?.agent_summary).toBe('Implemented with ring buffer');
      expect(finished.labels).not.toContain(PAUSED_TASK_LABEL);

      const rerunPrompt = observedPrompts[observedPrompts.length - 1] ?? '';
      expect(rerunPrompt).toContain('改用环形缓冲区实现');
      expect(rerunPrompt).toContain('保持零动态内存分配');
    } finally {
      await bridge.dispose();
    }
  });

  it('propagates cancel immediately to underlying adapter AbortSignal + LumaAntigravityAdapter stop(), and blocks illegal cancel on completed (done) tasks', async () => {
    const root = makeTempDir('luma-f12-cancel-');
    let signalAbortedObserved = false;
    let stopCalledCount = 0;

    const signalAwareAdapter: IAgentAdapter = {
      kind: 'signal-aware',
      async test() {
        return { ok: true, version: '1.0.0' };
      },
      execute(params: ExecuteParams) {
        async function* gen() {
          yield {
            type: 'output' as const,
            timestamp: new Date().toISOString(),
            data: { text: 'started long task' },
          };
          await new Promise<void>((resolve) => {
            const timer = setTimeout(resolve, 10_000);
            params.signal?.addEventListener(
              'abort',
              () => {
                signalAbortedObserved = true;
                clearTimeout(timer);
                resolve();
              },
              { once: true },
            );
          });
        }
        return { pid: 77701, events: gen() };
      },
      async stop(_pid: number) {
        stopCalledCount += 1;
      },
    };

    const fastAdapter = new MockWorkerExecutor(
      async () => ({ delayMs: 20, summary: 'Fast task done' }),
      'fast-mock',
    );

    const bridge = new OrchBridge({
      workspaceRoot: root,
      projectName: 'cancel-signal-test',
      defaultAdapter: 'signal-aware',
      pollIntervalMs: 80,
      wrapWin32Adapters: false,
      customAdapters: [signalAwareAdapter, fastAdapter],
      defaultWorkers: [
        { name: 'slow-worker', adapter: 'signal-aware' },
        { name: 'fast-worker', adapter: 'fast-mock' },
      ],
    });

    await bridge.init();
    try {
      // 1. Dispatch long-running task -> cancel mid-flight -> verify AbortSignal & adapter.stop() fired
      const activeReceipt = await bridge.dispatchTask({
        title: '长耗时重构任务',
        description: '测试中途取消',
        scope: 'src/slow/**',
        preferred_worker: 'slow-worker',
      });

      await waitFor(async () =>
        (await bridge.getTask(activeReceipt.task_id)).status === 'in_progress'
          ? true
          : null,
      );

      const cancelRes = await bridge.controlTask({
        task_id: activeReceipt.task_id,
        action: 'cancel',
      });
      expect(cancelRes.ok).toBe(true);
      expect(cancelRes.status).toBe('cancelled');
      expect(signalAbortedObserved).toBe(true);
      expect(stopCalledCount).toBeGreaterThanOrEqual(1);

      // Repeated cancel is idempotent
      const cancelIdem = await bridge.controlTask({
        task_id: activeReceipt.task_id,
        action: 'cancel',
      });
      expect(cancelIdem.ok).toBe(true);
      expect(cancelIdem.idempotent).toBe(true);

      // 2. Complete & approve a task to 'done' -> verify illegal cancel/pause/retry are rejected
      const doneReceipt = await bridge.dispatchTask({
        title: '快速完成任务',
        description: '测试完成后非法取消拦截',
        scope: 'src/fast/**',
        preferred_worker: 'fast-worker',
      });

      await waitFor(async () =>
        (await bridge.getTask(doneReceipt.task_id)).status === 'review' ? true : null,
      );
      await bridge.reviewAction({ task_id: doneReceipt.task_id, decision: 'approve' });
      expect((await bridge.getTask(doneReceipt.task_id)).status).toBe('done');

      const illegalCancel = await bridge.controlTask({
        task_id: doneReceipt.task_id,
        action: 'cancel',
      });
      expect(illegalCancel.ok).toBe(false);
      expect(illegalCancel.error_code).toBe('TASK_ALREADY_COMPLETED');
      expect((await bridge.getTask(doneReceipt.task_id)).status).toBe('done');
    } finally {
      await bridge.dispose();
    }

    // 3. Also verify LumaAntigravityAdapter live Connect conversation steer & cancel archiving via controlTask
    let archivedConv = false;
    let steeredConv = false;
    const csrf = 'csrf-steer-test-token';
    const srv = http.createServer(async (req, res) => {
      const chunks: Buffer[] = [];
      for await (const c of req) chunks.push(Buffer.isBuffer(c) ? c : Buffer.from(c));
      const body = JSON.parse(Buffer.concat(chunks).toString('utf8') || '{}') as Record<
        string,
        unknown
      >;
      const url = req.url ?? '';
      if (url.endsWith('/ListConversations')) {
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({ conversations: [] }));
        return;
      }
      if (url.endsWith('/CreateConversation')) {
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(
          JSON.stringify({
            conversation: {
              id: 'conv_steer_live',
              state: { runState: 'RUN_STATE_RUNNING' },
            },
          }),
        );
        return;
      }
      if (url.endsWith('/GetConversation')) {
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(
          JSON.stringify({
            id: 'conv_steer_live',
            state: { runState: 'RUN_STATE_RUNNING' },
          }),
        );
        return;
      }
      if (url.endsWith('/UpdateConversation')) {
        const ann = (body.annotations ?? {}) as {
          archived?: boolean;
          tags?: string[];
        };
        if (ann.tags?.includes('luma-steered')) steeredConv = true;
        if (ann.archived === true) archivedConv = true;
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({ id: 'conv_steer_live', annotations: ann }));
        return;
      }
      res.writeHead(404);
      res.end('{}');
    });
    httpServers.push(srv);
    await new Promise<void>((resolve) => srv.listen(0, '127.0.0.1', () => resolve()));
    const port = (srv.address() as { port: number }).port;

    const agyRoot = makeTempDir('luma-f12-agy-');
    const agyBridge = new OrchBridge({
      workspaceRoot: agyRoot,
      projectName: 'agy-steer-cancel',
      defaultAdapter: 'antigravity',
      pollIntervalMs: 80,
      wrapWin32Adapters: false,
      antigravityOptions: {
        lsAddress: `127.0.0.1:${port}`,
        csrfToken: csrf,
        pollIntervalMs: 40,
        initialSettleMs: 10,
        enableCliFallback: false,
      },
      defaultWorkers: [{ name: 'antigravity-dev', adapter: 'antigravity' }],
    });

    await agyBridge.init();
    try {
      const r = await agyBridge.dispatchTask({
        title: 'Antigravity 实时会话干预测试',
        description: '验证 steer 与 cancel',
        scope: 'src/**',
      });
      await waitFor(() =>
        (agyBridge.getAdapter('antigravity') as LumaAntigravityAdapter).getLastConversationId() ===
        'conv_steer_live'
          ? true
          : null,
      );

      const liveSteer = await agyBridge.controlTask({
        task_id: r.task_id,
        action: 'steer',
        message: '补充边界检查',
      });
      expect(liveSteer.ok).toBe(true);
      expect(liveSteer.steered_live_adapter).toBe(true);
      expect(steeredConv).toBe(true);

      const liveCancel = await agyBridge.controlTask({
        task_id: r.task_id,
        action: 'cancel',
      });
      expect(liveCancel.ok).toBe(true);
      expect(archivedConv).toBe(true);
    } finally {
      await agyBridge.dispose();
    }
  });
});
