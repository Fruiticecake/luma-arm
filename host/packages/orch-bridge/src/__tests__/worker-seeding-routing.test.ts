import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import type { AdapterTestResult, ExecuteParams, IAgentAdapter } from '@oxgeneral/orch';
import { LUMA_MOSS_TOOLS } from '@luma/contracts';
import {
  ANTIGRAVITY_WORKER_NAME,
  CLAUDE_WORKER_NAME,
  MockWorkerExecutor,
  OFFLINE_MOCK_WORKER_NAME,
  OrchBridge,
  resolveVoiceWorkerPreference,
} from '@luma/orch-bridge';

const tempDirs: string[] = [];
function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

class ConfigurableProbeAdapter implements IAgentAdapter {
  public readonly kind: string;
  private readonly probeResult: AdapterTestResult;
  private readonly inner: MockWorkerExecutor;

  constructor(
    kind: string,
    probeResult: AdapterTestResult,
    onExecute?: (params: ExecuteParams) => Promise<{ summary: string; filesChanged?: string[] }>,
  ) {
    this.kind = kind;
    this.probeResult = probeResult;
    this.inner = new MockWorkerExecutor(
      async (params) =>
        onExecute
          ? onExecute(params)
          : {
              delayMs: 30,
              summary: `Executed by ${kind}`,
              filesChanged: [`${kind}-out.ts`],
            },
      kind,
    );
  }

  public get invocations() {
    return this.inner.invocations;
  }

  public async test(): Promise<AdapterTestResult> {
    return this.probeResult;
  }

  public execute(params: ExecuteParams) {
    return this.inner.execute(params);
  }

  public async stop(pid: number): Promise<void> {
    await this.inner.stop(pid);
  }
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

describe('worker-seeding-routing (F09)', () => {
  it('exposes agent and preferred_worker routing fields on orch_dispatch schema and parses voice aliases', () => {
    const dispatchTool = LUMA_MOSS_TOOLS.find((t) => t.name === 'orch_dispatch');
    expect(dispatchTool).toBeDefined();
    expect(dispatchTool?.parameters.properties.agent).toBeDefined();
    expect(dispatchTool?.parameters.properties.preferred_worker).toBeDefined();

    expect(resolveVoiceWorkerPreference({ agent: 'antigravity' })).toBe(ANTIGRAVITY_WORKER_NAME);
    expect(resolveVoiceWorkerPreference({ preferred_worker: 'AGY' })).toBe(ANTIGRAVITY_WORKER_NAME);
    expect(resolveVoiceWorkerPreference({ agent: 'claude' })).toBe(CLAUDE_WORKER_NAME);
    expect(resolveVoiceWorkerPreference({ preferred_worker: 'Claude-Code' })).toBe(CLAUDE_WORKER_NAME);
    expect(
      resolveVoiceWorkerPreference({
        title: '让 Antigravity 改一下视觉模块的超时配置',
        description: '更新 timeout_ms',
      }),
    ).toBe(ANTIGRAVITY_WORKER_NAME);
    expect(
      resolveVoiceWorkerPreference({
        title: '排查内存占用',
        description: '交给 Claude 查一下 ring buffer 的峰值分配',
      }),
    ).toBe(CLAUDE_WORKER_NAME);
    expect(
      resolveVoiceWorkerPreference({
        agent: 'auto',
        title: '普通整理任务',
        description: '更新文档',
      }),
    ).toBeNull();
  });

  it('auto-seeds both antigravity-dev and claude-dev when online and routes explicit + natural-language voice tasks accurately', async () => {
    const root = makeTempDir('luma-f09-dual-');
    const agyAdapter = new ConfigurableProbeAdapter('antigravity', {
      ok: true,
      version: 'connect-http-v1',
    });
    const claudeAdapter = new ConfigurableProbeAdapter('claude', {
      ok: true,
      version: 'claude-1.0.99',
    });

    const bridge = new OrchBridge({
      workspaceRoot: root,
      projectName: 'dual-online-test',
      pollIntervalMs: 100,
      wrapWin32Adapters: false,
      customAdapters: [agyAdapter, claudeAdapter],
    });

    await bridge.init();
    try {
      const report = bridge.getWorkerHealthReport();
      expect(report).not.toBeNull();
      expect(report?.onlineWorkers).toEqual([ANTIGRAVITY_WORKER_NAME, CLAUDE_WORKER_NAME]);
      expect(report?.offlineWorkers).toEqual([]);

      // 1. Voice natural-language call naming Claude -> routes to claude-dev
      const rClaude = await bridge.dispatchTask({
        title: '交给 Claude 查日志解析边界',
        description: '补充异常单测',
        scope: 'src/claude/**',
      });
      expect(rClaude.accepted).toBe(true);
      expect(rClaude.routed_worker).toBe(CLAUDE_WORKER_NAME);

      const tClaude = await waitForReview(bridge, rClaude.task_id);
      expect(tClaude.proof?.agent_summary).toContain('Executed by claude');
      expect(claudeAdapter.invocations).toHaveLength(1);

      // 2. Explicit parameter agent='antigravity' -> routes to antigravity-dev
      const rAgy = await bridge.dispatchTask({
        title: '新增适配器逻辑',
        description: '实现 HTTP Connect 客户端',
        scope: 'src/agy/**',
        agent: 'antigravity',
      });
      expect(rAgy.accepted).toBe(true);
      expect(rAgy.routed_worker).toBe(ANTIGRAVITY_WORKER_NAME);

      const tAgy = await waitForReview(bridge, rAgy.task_id);
      expect(tAgy.proof?.agent_summary).toContain('Executed by antigravity');
      expect(agyAdapter.invocations).toHaveLength(1);
    } finally {
      await bridge.dispose();
    }
  });

  it('marks offline agent disabled and gracefully degrades voice-named tasks to the remaining online worker', async () => {
    const root = makeTempDir('luma-f09-single-');
    const agyOnline = new ConfigurableProbeAdapter('antigravity', {
      ok: true,
      version: 'connect-http-v1',
    });
    const claudeOffline = new ConfigurableProbeAdapter('claude', {
      ok: false,
      error: 'Claude CLI not installed',
    });

    const bridge = new OrchBridge({
      workspaceRoot: root,
      projectName: 'single-degrade-test',
      pollIntervalMs: 100,
      wrapWin32Adapters: false,
      customAdapters: [agyOnline, claudeOffline],
    });

    await bridge.init();
    try {
      const report = bridge.getWorkerHealthReport();
      expect(report?.onlineWorkers).toEqual([ANTIGRAVITY_WORKER_NAME]);
      expect(report?.offlineWorkers).toEqual([CLAUDE_WORKER_NAME]);

      const agents = await bridge.getContainer().agentService.list();
      const claudeWorker = agents.find((a) => a.name === CLAUDE_WORKER_NAME);
      expect(claudeWorker?.status).toBe('disabled');

      // Asking for offline Claude degrades automatically to online antigravity-dev
      const receipt = await bridge.dispatchTask({
        title: '重构解析模块',
        description: '交给 Claude 重构 parser',
        scope: 'src/parser/**',
        agent: 'claude',
      });
      expect(receipt.accepted).toBe(true);
      expect(receipt.degraded_from).toBe(CLAUDE_WORKER_NAME);
      expect(receipt.routed_worker).toBe(ANTIGRAVITY_WORKER_NAME);
      expect(receipt.message).toContain('降级');

      const finished = await waitForReview(bridge, receipt.task_id);
      expect(finished.proof?.agent_summary).toContain('Executed by antigravity');
      expect(claudeOffline.invocations).toHaveLength(0);
    } finally {
      await bridge.dispose();
    }
  });

  it('returns NO_ONLINE_AGENT error receipt when all agents are offline, and supports optional offlineMockFallback', async () => {
    const rootErr = makeTempDir('luma-f09-none-');
    const agyOff = new ConfigurableProbeAdapter('antigravity', {
      ok: false,
      error: 'LS unreachable',
    });
    const claudeOff = new ConfigurableProbeAdapter('claude', {
      ok: false,
      error: 'claude missing',
    });

    const strictBridge = new OrchBridge({
      workspaceRoot: rootErr,
      projectName: 'all-offline-strict',
      pollIntervalMs: 100,
      wrapWin32Adapters: false,
      customAdapters: [agyOff, claudeOff],
      offlineMockFallback: false,
    });

    await strictBridge.init();
    try {
      const report = strictBridge.getWorkerHealthReport();
      expect(report?.onlineWorkers).toEqual([]);
      expect(report?.offlineWorkers).toEqual([ANTIGRAVITY_WORKER_NAME, CLAUDE_WORKER_NAME]);

      const rejected = await strictBridge.dispatchTask({
        title: '尝试派发任务',
        description: '无可用代理测试',
        scope: 'docs/**',
      });
      expect(rejected.accepted).toBe(false);
      expect(rejected.error_code).toBe('NO_ONLINE_AGENT');
      expect(rejected.task_id).toBe('');
      expect(rejected.message).toContain('没有在线的开发代理');
    } finally {
      await strictBridge.dispose();
    }

    // Verify safe mock fallback mode when offlineMockFallback=true
    const rootFallback = makeTempDir('luma-f09-fallback-');
    const fallbackBridge = new OrchBridge({
      workspaceRoot: rootFallback,
      projectName: 'all-offline-mock-fallback',
      pollIntervalMs: 100,
      wrapWin32Adapters: false,
      customAdapters: [agyOff, claudeOff],
      offlineMockFallback: true,
    });

    await fallbackBridge.init();
    try {
      const report = fallbackBridge.getWorkerHealthReport();
      expect(report?.usedOfflineMockFallback).toBe(true);
      expect(report?.onlineWorkers).toEqual([OFFLINE_MOCK_WORKER_NAME]);

      const fallbackReceipt = await fallbackBridge.dispatchTask({
        title: '离线沙盒验证',
        description: '让 Antigravity 整理草案',
        scope: 'notes/**',
      });
      expect(fallbackReceipt.accepted).toBe(true);
      expect(fallbackReceipt.routed_worker).toBe(OFFLINE_MOCK_WORKER_NAME);
      expect(fallbackReceipt.degraded_from).toBe(ANTIGRAVITY_WORKER_NAME);

      const reviewed = await waitForReview(fallbackBridge, fallbackReceipt.task_id);
      expect(reviewed.proof?.agent_summary).toContain('[offline-mock]');
    } finally {
      await fallbackBridge.dispose();
    }
  });
});
