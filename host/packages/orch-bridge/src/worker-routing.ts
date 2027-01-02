import type { Agent, Container, IAgentAdapter } from '@oxgeneral/orch';
import { MockWorkerExecutor } from './win32-adapter.js';

export const ANTIGRAVITY_WORKER_NAME = 'antigravity-dev';
export const CLAUDE_WORKER_NAME = 'claude-dev';
export const OFFLINE_MOCK_WORKER_NAME = 'mock-dev';
export const OFFLINE_MOCK_ADAPTER_KIND = 'luma-offline-mock';

export type CanonicalDevWorkerName =
  | typeof ANTIGRAVITY_WORKER_NAME
  | typeof CLAUDE_WORKER_NAME;

export interface DevWorkerCandidateSpec {
  workerName: string;
  adapterKind: string;
  role: string;
  skills?: string[];
}

export const DEFAULT_DEV_WORKER_CANDIDATES: readonly DevWorkerCandidateSpec[] = [
  {
    workerName: ANTIGRAVITY_WORKER_NAME,
    adapterKind: 'antigravity',
    role: 'Local Antigravity coding agent for feature implementation, refactoring, and tests',
  },
  {
    workerName: CLAUDE_WORKER_NAME,
    adapterKind: 'claude',
    role: 'Local Claude Code CLI agent for code analysis, implementation, and tests',
  },
];

export interface WorkerProbeEntry {
  workerName: string;
  adapter: string;
  online: boolean;
  status: 'idle' | 'disabled';
  agentId: string;
  version?: string;
  error?: string;
  isFallbackMock?: boolean;
}

export interface WorkerHealthReport {
  probedAt: string;
  workers: WorkerProbeEntry[];
  onlineWorkers: string[];
  offlineWorkers: string[];
  usedOfflineMockFallback: boolean;
}

export interface AutoSeedWorkersOptions {
  candidates?: readonly DevWorkerCandidateSpec[];
  /** Seed a deterministic mock worker when all real candidates are offline. */
  offlineMockFallback?: boolean;
}

/**
 * Probes configured dev adapters (`antigravity`, `claude`) silently via `adapter.test()`
 * and seeds/updates `antigravity-dev` & `claude-dev` in `@oxgeneral/orch` with strict
 * `approval_policy: 'manual'` and `workspace_mode: 'shared'`.
 * Offline adapters are persisted with `status: 'disabled'` so the scheduler never
 * dispatches tasks to unavailable binaries.
 */
export async function probeAndSeedDevWorkers(
  container: Container,
  opts: AutoSeedWorkersOptions = {},
): Promise<WorkerHealthReport> {
  const candidates = opts.candidates ?? DEFAULT_DEV_WORKER_CANDIDATES;
  const existingAgents = await container.agentService.list();
  const entries: WorkerProbeEntry[] = [];

  for (const spec of candidates) {
    const adapter: IAgentAdapter | undefined = container.adapterRegistry.get(spec.adapterKind);
    let online = false;
    let version: string | undefined;
    let error: string | undefined;

    if (!adapter) {
      error = `Adapter "${spec.adapterKind}" is not registered`;
    } else {
      try {
        const res = await adapter.test();
        online = res.ok;
        version = res.version;
        error = res.ok ? undefined : (res.error ?? `Adapter "${spec.adapterKind}" probe failed`);
      } catch (err) {
        online = false;
        error = err instanceof Error ? err.message : String(err);
      }
    }

    let agent = existingAgents.find((a) => a.name === spec.workerName);
    if (!agent) {
      agent = await container.agentService.create({
        name: spec.workerName,
        adapter: spec.adapterKind,
        role: spec.role,
        skills: spec.skills,
        approval_policy: 'manual',
        workspace_mode: 'shared',
      });
    }

    agent.adapter = spec.adapterKind;
    if (spec.role) agent.role = spec.role;
    agent.config.approval_policy = 'manual';
    agent.config.workspace_mode = 'shared';
    const targetStatus: 'idle' | 'disabled' =
      online ? (agent.status === 'running' ? 'idle' : 'idle') : 'disabled';
    if (online && agent.status === 'disabled') {
      agent.status = 'idle';
    } else if (!online) {
      agent.status = 'disabled';
    }
    await container.agentStore.save(agent);

    entries.push({
      workerName: spec.workerName,
      adapter: spec.adapterKind,
      online,
      status: targetStatus,
      agentId: agent.id,
      version,
      error,
    });
  }

  let usedOfflineMockFallback = false;
  const anyOnline = entries.some((e) => e.online);

  if (!anyOnline && opts.offlineMockFallback) {
    usedOfflineMockFallback = true;
    if (!container.adapterRegistry.has(OFFLINE_MOCK_ADAPTER_KIND)) {
      container.adapterRegistry.register(
        new MockWorkerExecutor(
          async (params) => ({
            delayMs: 30,
            summary: `[offline-mock] 已在离线降级模式下记录任务草案（待真实代理上线复核）：${params.prompt.slice(0, 120)}`,
          }),
          OFFLINE_MOCK_ADAPTER_KIND,
        ),
      );
    }

    let mockAgent = existingAgents.find((a) => a.name === OFFLINE_MOCK_WORKER_NAME);
    if (!mockAgent) {
      mockAgent = await container.agentService.create({
        name: OFFLINE_MOCK_WORKER_NAME,
        adapter: OFFLINE_MOCK_ADAPTER_KIND,
        role: 'Offline fallback mock worker',
        approval_policy: 'manual',
        workspace_mode: 'shared',
      });
    }
    mockAgent.config.approval_policy = 'manual';
    mockAgent.config.workspace_mode = 'shared';
    mockAgent.status = 'idle';
    await container.agentStore.save(mockAgent);

    entries.push({
      workerName: OFFLINE_MOCK_WORKER_NAME,
      adapter: OFFLINE_MOCK_ADAPTER_KIND,
      online: true,
      status: 'idle',
      agentId: mockAgent.id,
      version: 'mock-1.0.0',
      isFallbackMock: true,
    });
  }

  return {
    probedAt: new Date().toISOString(),
    workers: entries,
    onlineWorkers: entries.filter((e) => e.online).map((e) => e.workerName),
    offlineWorkers: entries.filter((e) => !e.online).map((e) => e.workerName),
    usedOfflineMockFallback,
  };
}

const ANTIGRAVITY_ALIAS_TOKENS = new Set([
  'antigravity',
  'antigravity-dev',
  'agy',
  'google-antigravity',
]);

const CLAUDE_ALIAS_TOKENS = new Set([
  'claude',
  'claude-dev',
  'claude-code',
  'claudecode',
  'anthropic',
  '克劳德',
]);

const VOICE_ANTIGRAVITY_PATTERNS: readonly RegExp[] = [
  /(?:让|用|叫|请|交给|指派(?:给)?|派给|使用|通过)\s*(?:google\s+)?(?:antigravity|agy)\b/i,
  /\b(?:assign|route|dispatch)\s+(?:to\s+)?(?:antigravity|agy)\b/i,
  /^\[?(?:antigravity|agy)\]?\s*[:：-]/i,
];

const VOICE_CLAUDE_PATTERNS: readonly RegExp[] = [
  /(?:让|用|叫|请|交给|指派(?:给)?|派给|使用|通过)\s*(?:claude(?:\s*code)?|克劳德)/i,
  /\b(?:assign|route|dispatch)\s+(?:to\s+)?claude(?:\s+code)?\b/i,
  /^\[?(?:claude(?:\s*code)?|克劳德)\]?\s*[:：-]/i,
];

export interface VoiceWorkerPreferenceInput {
  assignee?: string;
  agent?: string;
  preferred_worker?: string;
  title?: string;
  description?: string;
}

/**
 * Resolves explicit parameters (`agent`, `preferred_worker`, `assignee`) or natural-language
 * voice cues (e.g. "让 Antigravity 改…", "交给 Claude 查…") into a target worker name or adapter alias.
 * Returns `null` when routing is `'auto'` / unspecified.
 */
export function resolveVoiceWorkerPreference(
  input: VoiceWorkerPreferenceInput,
): string | null {
  const explicitCandidates = [
    input.assignee,
    input.preferred_worker,
    input.agent,
  ];

  for (const raw of explicitCandidates) {
    const token = raw?.trim();
    if (!token) continue;
    const lower = token.toLowerCase();
    if (lower === 'auto' || lower === 'default' || lower === '自动') {
      continue;
    }
    if (ANTIGRAVITY_ALIAS_TOKENS.has(lower)) {
      return ANTIGRAVITY_WORKER_NAME;
    }
    if (CLAUDE_ALIAS_TOKENS.has(lower)) {
      return CLAUDE_WORKER_NAME;
    }
    return token;
  }

  const combinedText = `${input.title ?? ''}\n${input.description ?? ''}`;
  for (const re of VOICE_ANTIGRAVITY_PATTERNS) {
    if (re.test(combinedText)) {
      return ANTIGRAVITY_WORKER_NAME;
    }
  }
  for (const re of VOICE_CLAUDE_PATTERNS) {
    if (re.test(combinedText)) {
      return CLAUDE_WORKER_NAME;
    }
  }

  return null;
}

export interface WorkerRouteResolution {
  ok: boolean;
  agent?: Agent;
  requestedWorker?: string;
  routedWorker?: string;
  degradedFrom?: string;
  errorCode?: 'NO_ONLINE_AGENT' | 'TARGET_AGENT_OFFLINE';
  reason?: string;
}

/**
 * Selects the best online `@oxgeneral/orch` Agent for a task given optional voice preference,
 * default priority (`antigravity-dev` -> `claude-dev`), and graceful single-agent failover.
 */
export function selectOnlineWorkerForDispatch(
  allAgents: readonly Agent[],
  preference: string | null,
  opts: {
    priorityOrder?: readonly string[];
    allowFailover?: boolean;
  } = {},
): WorkerRouteResolution {
  const onlineAgents = allAgents.filter((a) => a.status !== 'disabled');
  if (onlineAgents.length === 0) {
    const offlineNames = allAgents.map((a) => a.name);
    const rosterDesc = offlineNames.length
      ? `（已探测代理均离线：${offlineNames.join(', ')}）`
      : '（尚未注册任何可用开发代理）';
    return {
      ok: false,
      requestedWorker: preference ?? undefined,
      errorCode: 'NO_ONLINE_AGENT',
      reason: `无法派发任务：当前没有在线的开发代理${rosterDesc}。请确认本机 Antigravity 或 Claude Code CLI 可用后重试。`,
    };
  }

  const priorityOrder = opts.priorityOrder ?? [
    ANTIGRAVITY_WORKER_NAME,
    CLAUDE_WORKER_NAME,
  ];
  const allowFailover = opts.allowFailover !== false;

  const pickByPriority = (pool: readonly Agent[]): Agent => {
    // Prefer idle agents in priorityOrder first
    for (const preferredName of priorityOrder) {
      const idleHit = pool.find(
        (a) => a.name === preferredName && a.status === 'idle',
      );
      if (idleHit) return idleHit;
    }
    // Next any idle agent
    const anyIdle = pool.find((a) => a.status === 'idle');
    if (anyIdle) return anyIdle;
    // Next priorityOrder even if currently busy (will queue cleanly)
    for (const preferredName of priorityOrder) {
      const busyHit = pool.find((a) => a.name === preferredName);
      if (busyHit) return busyHit;
    }
    return pool[0]!;
  };

  if (preference) {
    const exactMatch = allAgents.find(
      (a) =>
        a.id === preference ||
        a.name.toLowerCase() === preference.toLowerCase() ||
        a.adapter.toLowerCase() === preference.toLowerCase(),
    );

    if (exactMatch && exactMatch.status !== 'disabled') {
      return {
        ok: true,
        agent: exactMatch,
        requestedWorker: preference,
        routedWorker: exactMatch.name,
      };
    }

    if (!allowFailover) {
      return {
        ok: false,
        requestedWorker: preference,
        errorCode: 'TARGET_AGENT_OFFLINE',
        reason: `指定的开发代理 ${preference} 当前离线或不可用，且已禁用自动降级路由。`,
      };
    }

    const fallback = pickByPriority(onlineAgents);
    return {
      ok: true,
      agent: fallback,
      requestedWorker: preference,
      routedWorker: fallback.name,
      degradedFrom: exactMatch?.name ?? preference,
      reason: `指定代理 ${exactMatch?.name ?? preference} 当前离线，已自动降级路由至在线代理 ${fallback.name}。`,
    };
  }

  // Auto mode: if canonical dev workers exist in the online pool, route deterministically by priority
  // while spilling over to an idle sibling when the primary worker is busy.
  const hasCanonicalDevWorkers = onlineAgents.some((a) =>
    priorityOrder.includes(a.name),
  );
  if (hasCanonicalDevWorkers) {
    const chosen = pickByPriority(onlineAgents);
    return {
      ok: true,
      agent: chosen,
      routedWorker: chosen.name,
    };
  }

  // Custom homogeneous worker pools (e.g. w1 / w2 in tests): leave assignee unbound so
  // @oxgeneral/orch load-balances parallel tasks across all idle workers.
  return {
    ok: true,
  };
}
