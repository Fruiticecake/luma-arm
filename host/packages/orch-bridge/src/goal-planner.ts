import type { Container } from '@oxgeneral/orch';

export type OrchGoal = Awaited<ReturnType<Container['goalService']['get']>>;
export type OrchGoalStatus = OrchGoal['status'];

export interface OrchGoalStepInput {
  /** Plan-local unique step ID (e.g. "impl", "unit_tests", "docs"). */
  id: string;
  title: string;
  description?: string;
  scope: string | string[];
  /** Plan-local step IDs (or existing `tsk_*` IDs) that must finish (`done`) before this step unlocks. */
  depends_on?: string[];
  /** Optional voice/worker routing alias ('antigravity', 'claude', 'auto'). */
  agent?: string;
  preferred_worker?: string;
  priority?: number;
}

export interface OrchPlanGoalInput {
  goal_title: string;
  goal_description?: string;
  /** Default worker alias applied to steps that do not specify `agent`. */
  default_agent?: string;
  steps: OrchGoalStepInput[];
}

export type GoalDagValidationErrorCode =
  | 'EMPTY_GOAL_TITLE'
  | 'EMPTY_STEPS'
  | 'TOO_MANY_STEPS'
  | 'INVALID_STEP'
  | 'DUPLICATE_STEP_ID'
  | 'UNKNOWN_DEPENDENCY'
  | 'CYCLE_DETECTED'
  | 'NO_ONLINE_AGENT'
  | 'TARGET_AGENT_OFFLINE';

export interface GoalDagValidationResult {
  ok: boolean;
  orderedSteps: OrchGoalStepInput[];
  topologicalOrder: string[];
  rootStepIds: string[];
  errorCode?: GoalDagValidationErrorCode;
  cyclePath?: string[];
  missingDependencies?: Array<{ stepId: string; missingDepId: string }>;
  message?: string;
}

export interface OrchPlannedTaskEntry {
  step_id: string;
  task_id: string;
  title: string;
  scope: string[];
  depends_on_step_ids: string[];
  depends_on_task_ids: string[];
  routed_worker?: string;
  degraded_from?: string;
  ready_immediately: boolean;
}

export interface OrchPlanGoalReceipt {
  accepted: boolean;
  goal_id: string;
  goal_status?: OrchGoalStatus;
  tasks: OrchPlannedTaskEntry[];
  ready_task_ids: string[];
  blocked_task_ids: string[];
  error_code?: GoalDagValidationErrorCode;
  cycle_path?: string[];
  missing_dependencies?: Array<{ stepId: string; missingDepId: string }>;
  message: string;
}

export const MAX_GOAL_DAG_STEPS = 32;

function normalizeScopes(scope: string | string[] | undefined): string[] {
  if (!scope) return [];
  if (Array.isArray(scope)) {
    return scope.map((s) => String(s).trim()).filter(Boolean);
  }
  return String(scope)
    .split(',')
    .map((s) => s.trim())
    .filter(Boolean);
}

function findCyclePath(
  stepIds: readonly string[],
  depsMap: ReadonlyMap<string, readonly string[]>,
): string[] {
  // Edge direction for execution dependency: upstream -> downstream, or trace step -> dep
  // Tracing dep -> dependent gives execution order cycle A -> B -> C -> A:
  const adjacency = new Map<string, string[]>();
  for (const id of stepIds) {
    adjacency.set(id, []);
  }
  for (const [stepId, deps] of depsMap.entries()) {
    for (const dep of deps) {
      if (adjacency.has(dep)) {
        adjacency.get(dep)!.push(stepId);
      }
    }
  }

  // 0 = unvisited, 1 = visiting, 2 = visited
  const state = new Map<string, 0 | 1 | 2>();
  const stack: string[] = [];

  const dfs = (node: string): string[] | null => {
    state.set(node, 1);
    stack.push(node);

    for (const next of adjacency.get(node) ?? []) {
      const nextState = state.get(next) ?? 0;
      if (nextState === 1) {
        const idx = stack.indexOf(next);
        return [...stack.slice(idx), next];
      }
      if (nextState === 0) {
        const found = dfs(next);
        if (found) return found;
      }
    }

    stack.pop();
    state.set(node, 2);
    return null;
  };

  for (const id of stepIds) {
    if ((state.get(id) ?? 0) === 0) {
      const cycle = dfs(id);
      if (cycle) return cycle;
    }
  }
  return [];
}

/**
 * Validates a voice-planned Goal step graph for structural soundness, missing nodes,
 * duplicate IDs, and directed cycles, returning steps sorted in topological creation order.
 */
export function validateAndSortGoalDag(
  input: OrchPlanGoalInput,
  existingTaskIds: ReadonlySet<string> = new Set(),
): GoalDagValidationResult {
  if (!input.goal_title || !input.goal_title.trim()) {
    return {
      ok: false,
      orderedSteps: [],
      topologicalOrder: [],
      rootStepIds: [],
      errorCode: 'EMPTY_GOAL_TITLE',
      message: '目标规划失败：goal_title 不能为空。',
    };
  }

  if (!Array.isArray(input.steps) || input.steps.length === 0) {
    return {
      ok: false,
      orderedSteps: [],
      topologicalOrder: [],
      rootStepIds: [],
      errorCode: 'EMPTY_STEPS',
      message: '目标规划失败：steps 任务列表不能为空，至少需要 1 个子任务步骤。',
    };
  }

  if (input.steps.length > MAX_GOAL_DAG_STEPS) {
    return {
      ok: false,
      orderedSteps: [],
      topologicalOrder: [],
      rootStepIds: [],
      errorCode: 'TOO_MANY_STEPS',
      message: `目标规划失败：单次目标最多允许 ${MAX_GOAL_DAG_STEPS} 个步骤，当前收到 ${input.steps.length} 个。`,
    };
  }

  const stepById = new Map<string, OrchGoalStepInput>();
  const normalizedDeps = new Map<string, string[]>();

  for (let i = 0; i < input.steps.length; i += 1) {
    const raw = input.steps[i]!;
    const stepId = String(raw.id ?? '').trim();
    const title = String(raw.title ?? '').trim();
    const scopes = normalizeScopes(raw.scope);

    if (!stepId || !title || scopes.length === 0) {
      return {
        ok: false,
        orderedSteps: [],
        topologicalOrder: [],
        rootStepIds: [],
        errorCode: 'INVALID_STEP',
        message: `目标规划失败：第 ${i + 1} 个步骤缺少有效的 id、title 或 scope。`,
      };
    }

    if (stepById.has(stepId)) {
      return {
        ok: false,
        orderedSteps: [],
        topologicalOrder: [],
        rootStepIds: [],
        errorCode: 'DUPLICATE_STEP_ID',
        message: `目标规划失败：存在重复的步骤 ID "${stepId}"。`,
      };
    }

    const dedupDeps = [
      ...new Set(
        (raw.depends_on ?? []).map((d) => String(d).trim()).filter(Boolean),
      ),
    ];

    const normalizedStep: OrchGoalStepInput = {
      ...raw,
      id: stepId,
      title,
      description: raw.description?.trim() || title,
      scope: scopes,
      depends_on: dedupDeps,
    };

    stepById.set(stepId, normalizedStep);
    normalizedDeps.set(stepId, dedupDeps);
  }

  // Check for self-dependencies first (1-node cycle) before missing-node scan
  for (const [stepId, deps] of normalizedDeps.entries()) {
    if (deps.includes(stepId)) {
      const cyclePath = [stepId, stepId];
      return {
        ok: false,
        orderedSteps: [],
        topologicalOrder: [],
        rootStepIds: [],
        errorCode: 'CYCLE_DETECTED',
        cyclePath,
        message: `目标规划失败：检测到自循环依赖 (${stepId} -> ${stepId})。`,
      };
    }
  }

  // Check for missing upstream nodes
  const missingDependencies: Array<{ stepId: string; missingDepId: string }> = [];
  for (const [stepId, deps] of normalizedDeps.entries()) {
    for (const dep of deps) {
      if (!stepById.has(dep) && !existingTaskIds.has(dep)) {
        missingDependencies.push({ stepId, missingDepId: dep });
      }
    }
  }

  if (missingDependencies.length > 0) {
    const desc = missingDependencies
      .map((m) => `${m.stepId} -> 缺失节点 "${m.missingDepId}"`)
      .join('；');
    return {
      ok: false,
      orderedSteps: [],
      topologicalOrder: [],
      rootStepIds: [],
      errorCode: 'UNKNOWN_DEPENDENCY',
      missingDependencies,
      message: `目标规划失败：存在未定义的前置依赖节点（${desc}）。`,
    };
  }

  // Kahn's topological sort over plan-local edges
  const inDegree = new Map<string, number>();
  const dependents = new Map<string, string[]>();
  for (const stepId of stepById.keys()) {
    inDegree.set(stepId, 0);
    dependents.set(stepId, []);
  }

  for (const [stepId, deps] of normalizedDeps.entries()) {
    for (const dep of deps) {
      if (stepById.has(dep)) {
        inDegree.set(stepId, (inDegree.get(stepId) ?? 0) + 1);
        dependents.get(dep)!.push(stepId);
      }
    }
  }

  const queue: string[] = [];
  const rootStepIds: string[] = [];
  for (const [stepId, deg] of inDegree.entries()) {
    if (deg === 0) {
      queue.push(stepId);
    }
    if ((normalizedDeps.get(stepId) ?? []).length === 0) {
      rootStepIds.push(stepId);
    }
  }

  const topologicalOrder: string[] = [];
  let head = 0;
  while (head < queue.length) {
    const current = queue[head++]!;
    topologicalOrder.push(current);
    for (const child of dependents.get(current) ?? []) {
      const nextDeg = (inDegree.get(child) ?? 1) - 1;
      inDegree.set(child, nextDeg);
      if (nextDeg === 0) {
        queue.push(child);
      }
    }
  }

  if (topologicalOrder.length !== stepById.size) {
    const cyclePath = findCyclePath([...stepById.keys()], normalizedDeps);
    const cycleLabel = cyclePath.length ? cyclePath.join(' -> ') : '未知环路';
    return {
      ok: false,
      orderedSteps: [],
      topologicalOrder: [],
      rootStepIds: [],
      errorCode: 'CYCLE_DETECTED',
      cyclePath,
      message: `目标规划失败：任务依赖图存在循环依赖（${cycleLabel}），无法执行拓扑排程。`,
    };
  }

  const orderedSteps = topologicalOrder.map((id) => stepById.get(id)!);
  return {
    ok: true,
    orderedSteps,
    topologicalOrder,
    rootStepIds,
  };
}
