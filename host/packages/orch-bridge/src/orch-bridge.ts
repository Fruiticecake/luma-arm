import { EventEmitter } from 'node:events';
import fs from 'node:fs';
import path from 'node:path';
import {
  buildFullContainer,
  isBlocked,
  type Container,
  type IAgentAdapter,
  type OrchestratorEvent,
  type Task,
  type TaskStatus,
} from '@oxgeneral/orch';
import type { EmbodiedCue } from '@luma/contracts';
import { ensureOrchWorkspaceConfig, type OrchBootstrapOptions } from './config-bootstrap.js';
import {
  LumaAntigravityAdapter,
  type LumaAntigravityAdapterOptions,
} from './antigravity-adapter.js';
import {
  validateAndSortGoalDag,
  type OrchGoal,
  type OrchPlanGoalInput,
  type OrchPlanGoalReceipt,
  type OrchPlannedTaskEntry,
} from './goal-planner.js';
import {
  inspectTaskReviewDiff,
  type OrchInspectReviewInput,
  type OrchInspectReviewResult,
} from './diff-review-inspector.js';
import {
  executeOrchTaskControl,
  type OrchControlTaskInput,
  type OrchControlTaskResult,
} from './task-steering.js';
import {
  inspectWorkspaceDevContext,
  type DevContextProfileGuard,
  type InspectDevStatusInput,
  type InspectDevStatusResult,
} from './dev-context-inspector.js';
import { ScopeLockManager } from './scope-lock.js';
import { Win32AdapterWrapper } from './win32-adapter.js';
import { wrapProcessManagerForWin32 } from './win32-silent-spawn.js';
import {
  probeAndSeedDevWorkers,
  resolveVoiceWorkerPreference,
  selectOnlineWorkerForDispatch,
  type DevWorkerCandidateSpec,
  type WorkerHealthReport,
} from './worker-routing.js';

export interface OrchDispatchInput {
  title: string;
  description: string;
  scope: string | string[];
  assignee?: string;
  /** Optional voice/tool agent alias (e.g. 'antigravity', 'claude', 'auto'). */
  agent?: string;
  /** Optional explicit worker name or voice alias (e.g. 'antigravity-dev', 'claude-dev'). */
  preferred_worker?: string;
  priority?: number;
}

export interface OrchDispatchReceipt {
  accepted: boolean;
  task_id: string;
  status: TaskStatus;
  scope: string[];
  routed_worker?: string;
  requested_worker?: string;
  degraded_from?: string;
  error_code?: 'NO_ONLINE_AGENT' | 'TARGET_AGENT_OFFLINE';
  queuedBehindScope?: boolean;
  message: string;
}

export interface OrchReviewActionInput {
  task_id: string;
  decision: 'approve' | 'reject';
  feedback?: string;
}

export interface OrchReviewActionResult {
  ok: boolean;
  task_id: string;
  status: TaskStatus;
  message: string;
}

export interface OrchBridgeTaskEvent {
  taskId: string;
  title: string;
  status: TaskStatus;
  scope: string[];
  cue?: EmbodiedCue;
  spokenSummary?: string;
  feedback?: string;
}

export interface OrchBridgeOptions extends OrchBootstrapOptions {
  workspaceRoot: string;
  /** Optional custom adapters (e.g. MockWorkerExecutor) registered into AdapterRegistry. */
  customAdapters?: IAgentAdapter[];
  /** Seed default idle worker agents when none exist yet. */
  defaultWorkers?: Array<{
    name: string;
    adapter: string;
    role?: string;
    skills?: string[];
  }>;
  /** Whether to start the in-process orchestrator watch loop immediately. */
  autoStartWatch?: boolean;
  /** Automatically wrap built-in CLI adapters with Win32AdapterWrapper on Windows. */
  wrapWin32Adapters?: boolean;
  /** Optional configuration for the dual-mode LumaAntigravityAdapter (`antigravity`). */
  antigravityOptions?: LumaAntigravityAdapterOptions;
  /**
   * Automatically health-probe local dev adapters (`antigravity`, `claude`) during `init()`
   * and seed `antigravity-dev` / `claude-dev` workers. Defaults to `true` when `defaultWorkers`
   * is not explicitly provided.
   */
  autoProbeWorkers?: boolean;
  /** Custom dev worker candidate specs for `autoProbeWorkers`. */
  workerCandidates?: readonly DevWorkerCandidateSpec[];
  /** Seed a safe offline `mock-dev` worker when all probed real dev adapters are offline. */
  offlineMockFallback?: boolean;
  /** Priority order for auto-routing across online dev workers (default: `['antigravity-dev', 'claude-dev']`). */
  workerPriority?: readonly string[];
  /** Disable automatic failover when a voice-named agent is offline (default: `false`). */
  strictAgentRouting?: boolean;
}

const RETRYABLE_WIN32_FS_CODES = new Set(['EPERM', 'EBUSY', 'EACCES']);

/**
 * Retries transient Windows NTFS EPERM/EBUSY/EACCES rename collisions caused by
 * concurrent readers, fs.watch, or Windows Defender scanning atomic `.tmp -> rename`.
 */
async function retryWin32FsOp<T>(fn: () => Promise<T>, maxAttempts = 6): Promise<T> {
  let attempt = 0;
  for (;;) {
    try {
      return await fn();
    } catch (err) {
      attempt += 1;
      const code = (err as NodeJS.ErrnoException)?.code;
      if (!code || !RETRYABLE_WIN32_FS_CODES.has(code) || attempt >= maxAttempts) {
        throw err;
      }
      await new Promise((r) => setTimeout(r, 15 * attempt));
    }
  }
}

export class OrchBridge extends EventEmitter {
  private readonly workspaceRoot: string;
  private readonly opts: OrchBridgeOptions;
  private readonly scopeLocks = new ScopeLockManager();
  private container: Container | null = null;
  private unsubBus: (() => void) | null = null;
  private fsWatcher: fs.FSWatcher | null = null;
  private watchModeActive = false;
  private readOnlyFallback = false;
  private lastKnownStatuses = new Map<string, TaskStatus>();
  private workerHealthReport: WorkerHealthReport | null = null;
  private disposed = false;

  constructor(opts: OrchBridgeOptions) {
    super();
    this.workspaceRoot = path.resolve(opts.workspaceRoot);
    this.opts = opts;
  }

  public get isWatchOwner(): boolean {
    return this.watchModeActive;
  }

  public get isReadOnlyFallback(): boolean {
    return this.readOnlyFallback;
  }

  public getContainer(): Container {
    if (!this.container) {
      throw new Error('OrchBridge is not initialized; call init() first');
    }
    return this.container;
  }

  /** Registers or overrides an agent adapter plugin in the underlying AdapterRegistry. */
  public registerAdapter(adapter: IAgentAdapter): void {
    this.getContainer().adapterRegistry.register(adapter);
  }

  /** Retrieves a registered agent adapter plugin by kind. */
  public getAdapter(kind: string): IAgentAdapter | undefined {
    return this.getContainer().adapterRegistry.get(kind);
  }

  /** Returns the latest worker health-probe report from `init()` (if auto-probing ran). */
  public getWorkerHealthReport(): WorkerHealthReport | null {
    return this.workerHealthReport;
  }

  public async init(): Promise<void> {
    if (this.container) return;

    ensureOrchWorkspaceConfig(this.workspaceRoot, {
      projectName: this.opts.projectName,
      defaultAdapter: this.opts.defaultAdapter,
      maxConcurrentAgents: this.opts.maxConcurrentAgents,
      pollIntervalMs: this.opts.pollIntervalMs,
    });

    this.container = await buildFullContainer({
      projectRoot: this.workspaceRoot,
      json: true,
      quiet: true,
      noColor: true,
      ascii: true,
    });

    // Enforce safe runtime defaults even if an existing config had overrides.
    this.container.config.defaults.agent.approval_policy = 'manual';
    this.container.config.defaults.agent.workspace_mode = 'shared';

    // Guard atomic `.tmp -> rename` writes against transient Windows NTFS lock collisions.
    if (process.platform === 'win32') {
      const taskStore = this.container.taskStore;
      const origTaskSave = taskStore.save.bind(taskStore);
      taskStore.save = (task) => retryWin32FsOp(() => origTaskSave(task));

      const agentStore = this.container.agentStore;
      const origAgentSave = agentStore.save.bind(agentStore);
      agentStore.save = (agent) => retryWin32FsOp(() => origAgentSave(agent));

      const runStore = this.container.runStore;
      const origRunSave = runStore.save.bind(runStore);
      runStore.save = (run) => retryWin32FsOp(() => origRunSave(run));

      const stateStore = this.container.stateStore;
      const origStateWrite = stateStore.write.bind(stateStore);
      stateStore.write = (state) => retryWin32FsOp(() => origStateWrite(state));

      const goalStore = this.container.goalStore;
      const origGoalSave = goalStore.save.bind(goalStore);
      goalStore.save = (goal) => retryWin32FsOp(() => origGoalSave(goal));

      const messageStore = this.container.messageStore;
      const origMessageSave = messageStore.save.bind(messageStore);
      messageStore.save = (msg) => retryWin32FsOp(() => origMessageSave(msg));
    }

    // Always wrap container.processManager so every spawned CLI/git subprocess enforces
    // windowsHide: true, LUMA_SILENT_NIGHT=1, safe .cmd resolution, and tree termination.
    wrapProcessManagerForWin32(this.container.processManager);

    // Wrap built-in adapters with Win32 executable resolution & taskkill tree cleanup.
    if (this.opts.wrapWin32Adapters ?? process.platform === 'win32') {
      for (const existing of this.container.adapterRegistry.list()) {
        this.container.adapterRegistry.register(new Win32AdapterWrapper(existing));
      }
    }

    // Register dual-mode LumaAntigravityAdapter (Connect HTTP+JSON + agy CLI fallback)
    // before caller customAdapters so tests can still override 'antigravity' if needed.
    this.container.adapterRegistry.register(
      new LumaAntigravityAdapter(this.opts.antigravityOptions),
    );

    // Register caller-supplied adapters (e.g. MockWorkerExecutor).
    if (this.opts.customAdapters?.length) {
      for (const adapter of this.opts.customAdapters) {
        this.container.adapterRegistry.register(adapter);
      }
    }

    // Seed configured workers with strict manual approval and shared workspace mode.
    const existingAgents = await this.container.agentService.list();
    if (this.opts.defaultWorkers?.length) {
      for (const worker of this.opts.defaultWorkers) {
        const found = existingAgents.find((a) => a.name === worker.name);
        if (!found) {
          await this.container.agentService.create({
            name: worker.name,
            adapter: worker.adapter,
            role: worker.role,
            skills: worker.skills,
            approval_policy: 'manual',
            workspace_mode: 'shared',
          });
        } else {
          // Ensure existing agents never silently auto-approve.
          found.config.approval_policy = 'manual';
          found.config.workspace_mode = 'shared';
          if (found.status === 'disabled') found.status = 'idle';
          await this.container.agentStore.save(found);
        }
      }
    }

    const shouldAutoProbe =
      this.opts.autoProbeWorkers ?? !this.opts.defaultWorkers?.length;
    if (shouldAutoProbe) {
      this.workerHealthReport = await probeAndSeedDevWorkers(this.container, {
        candidates: this.opts.workerCandidates,
        offlineMockFallback: this.opts.offlineMockFallback,
      });
    }

    // Disable agt_creator if it was somehow persisted before.
    const creator = await this.container.agentStore.get('agt_creator');
    if (creator && creator.status !== 'disabled') {
      await this.container.agentService.disable(creator.id);
    }

    // Subscribe to zero-polling EventBus updates.
    this.unsubBus = this.container.eventBus.onAny((evt) => {
      void this.handleBusEvent(evt);
    });

    if (this.opts.autoStartWatch !== false) {
      await this.startWatchOrFallback();
    }
  }

  private async startWatchOrFallback(): Promise<void> {
    if (!this.container) return;
    try {
      await this.container.orchestrator.startWatch({ skipAutonomousSeeding: true });
      this.watchModeActive = true;
      this.readOnlyFallback = false;
    } catch (err) {
      const exitCode = (err as { exitCode?: number })?.exitCode;
      if (exitCode === 4 || String(err).toLowerCase().includes('lock')) {
        // Another process (e.g. external `orch tui`) holds orchestry.lock; degrade to fs.watch.
        this.watchModeActive = false;
        this.readOnlyFallback = true;
        this.startFsWatchFallback();
        return;
      }
      throw err;
    }
  }

  private startFsWatchFallback(): void {
    const tasksDir = path.join(this.workspaceRoot, '.orchestry', 'tasks');
    const indexPath = path.join(tasksDir, '_index.json');
    fs.mkdirSync(tasksDir, { recursive: true });

    const syncFromIndex = () => {
      if (this.disposed || !fs.existsSync(indexPath)) return;
      try {
        const tasks = JSON.parse(fs.readFileSync(indexPath, 'utf8')) as Task[];
        for (const task of tasks) {
          const prev = this.lastKnownStatuses.get(task.id);
          if (prev !== task.status) {
            this.lastKnownStatuses.set(task.id, task.status);
            this.emitTaskStatus(task, task.status);
          }
        }
      } catch {
        // Ignore transient partial JSON during atomic rename.
      }
    };

    syncFromIndex();
    this.fsWatcher = fs.watch(tasksDir, (_eventType, filename) => {
      if (!filename || filename === '_index.json' || filename.endsWith('.yml')) {
        syncFromIndex();
      }
    });
  }

  private async handleBusEvent(event: OrchestratorEvent): Promise<void> {
    if (event.type !== 'task:status_changed' || !this.container) return;
    let task: Task;
    try {
      task = await this.container.taskService.get(event.taskId);
    } catch {
      return;
    }
    this.lastKnownStatuses.set(task.id, event.to);

    if (event.to === 'in_progress') {
      if (task.scope?.length) {
        this.scopeLocks.tryAcquire(task.id, task.scope);
      }
    } else if (event.to === 'review' || event.to === 'done' || event.to === 'failed' || event.to === 'cancelled' || event.to === 'todo') {
      this.scopeLocks.release(task.id);
    }

    if (event.to === 'done' && task.goalId) {
      await this.tryMarkGoalAchieved(task.goalId);
    }

    this.emitTaskStatus(task, event.to);
  }

  private async tryMarkGoalAchieved(goalId: string): Promise<void> {
    if (!this.container) return;
    try {
      const goal = await this.container.goalService.get(goalId);
      if (goal.status !== 'active') return;
      const goalTasks = await this.container.goalService.listTasksForGoal(goalId);
      if (goalTasks.length > 0 && goalTasks.every((t) => t.status === 'done')) {
        await this.container.goalService.updateStatus(goalId, 'achieved');
      }
    } catch {
      // Ignore concurrent or already-transitioned goal updates.
    }
  }

  private emitTaskStatus(task: Task, status: TaskStatus): void {
    const scope = task.scope ?? [];
    if (status === 'in_progress') {
      const payload: OrchBridgeTaskEvent = {
        taskId: task.id,
        title: task.title,
        status,
        scope,
        cue: 'lamp_breathe',
      };
      this.emit('task:in_progress', payload);
      this.emit('task:status', payload);
    } else if (status === 'review') {
      const payload: OrchBridgeTaskEvent = {
        taskId: task.id,
        title: task.title,
        status,
        scope,
        cue: 'double_nod',
        spokenSummary: this.summarizeForVoice(task),
      };
      this.emit('task:review_ready', payload);
      this.emit('task:status', payload);
    } else if (status === 'done') {
      const payload: OrchBridgeTaskEvent = {
        taskId: task.id,
        title: task.title,
        status,
        scope,
      };
      this.emit('task:done', payload);
      this.emit('task:status', payload);
    } else if (status === 'failed') {
      const payload: OrchBridgeTaskEvent = {
        taskId: task.id,
        title: task.title,
        status,
        scope,
      };
      this.emit('task:failed', payload);
      this.emit('task:status', payload);
    } else if (status === 'todo' && task.feedback) {
      const payload: OrchBridgeTaskEvent = {
        taskId: task.id,
        title: task.title,
        status,
        scope,
        feedback: task.feedback,
      };
      this.emit('task:rejected', payload);
      this.emit('task:status', payload);
    }
  }

  public summarizeForVoice(task: Task): string {
    const summary = task.proof?.agent_summary?.trim().replace(/\s+/g, ' ');
    const files = task.proof?.files_changed?.length
      ? `修改了 ${task.proof.files_changed.length} 个文件`
      : '';
    const detail = [files, summary].filter(Boolean).join('，');
    const compactDetail = detail.length > 90 ? detail.slice(0, 90) + '…' : detail;
    return compactDetail
      ? `任务「${task.title}」（${task.id}）已完成待审：${compactDetail}。请说确认通过，或说出修改意见。`
      : `任务「${task.title}」（${task.id}）已进入待审状态，请说确认通过，或说出修改意见。`;
  }

  public async dispatchTask(input: OrchDispatchInput): Promise<OrchDispatchReceipt> {
    const container = this.getContainer();
    const scopes = Array.isArray(input.scope)
      ? input.scope.map((s) => s.trim()).filter(Boolean)
      : [input.scope.trim()].filter(Boolean);

    const preference = resolveVoiceWorkerPreference({
      assignee: input.assignee,
      agent: input.agent,
      preferred_worker: input.preferred_worker,
      title: input.title,
      description: input.description,
    });

    const allAgents = await container.agentService.list();
    const route = selectOnlineWorkerForDispatch(allAgents, preference, {
      priorityOrder: this.opts.workerPriority,
      allowFailover: !this.opts.strictAgentRouting,
    });

    if (!route.ok) {
      return {
        accepted: false,
        task_id: '',
        status: 'failed',
        scope: scopes,
        requested_worker: route.requestedWorker,
        error_code: route.errorCode,
        message: route.reason ?? '当前没有可用的开发代理，任务未受理。',
      };
    }

    const task = await container.taskService.create({
      title: input.title,
      description: input.description,
      scope: scopes,
      assignee: route.agent?.id,
      priority: input.priority,
      workspace_mode: 'shared',
    });
    this.lastKnownStatuses.set(task.id, task.status);

    const lockCheck = this.scopeLocks.canAcquire(task.id, scopes);
    const queuedBehindScope = !lockCheck.ok;

    const routeNote = route.degradedFrom
      ? `（原指派 ${route.degradedFrom} 当前离线，已自动降级交由 ${route.routedWorker} 执行）`
      : route.routedWorker
        ? `（已路由至 ${route.routedWorker}）`
        : '';

    return {
      accepted: true,
      task_id: task.id,
      status: task.status,
      scope: scopes,
      routed_worker: route.routedWorker,
      requested_worker: route.requestedWorker,
      degraded_from: route.degradedFrom,
      queuedBehindScope,
      message: queuedBehindScope
        ? `已受理任务 ${task.id}${routeNote}，因作用域锁与 ${lockCheck.conflictTaskId} 重叠，已自动排队等待。`
        : `已受理任务 ${task.id}${routeNote}，正在后台异步执行。`,
    };
  }

  /**
   * Executes the strict human voice review gate:
   *  - approve: taskService.updateStatus(id, 'done', workspaceManager)
   *  - reject:  taskService.reject(id, feedback)
   */
  public async reviewAction(input: OrchReviewActionInput): Promise<OrchReviewActionResult> {
    const container = this.getContainer();
    const task = await container.taskService.get(input.task_id);
    if (task.status !== 'review') {
      return {
        ok: false,
        task_id: task.id,
        status: task.status,
        message: `任务 ${task.id} 当前状态为 ${task.status}，不在 review 待审状态，无法执行终审。`,
      };
    }

    if (input.decision === 'approve') {
      const updated = await container.taskService.updateStatus(
        task.id,
        'done',
        container.workspaceManager,
      );
      return {
        ok: true,
        task_id: updated.id,
        status: updated.status,
        message: `任务 ${updated.id} 已批准通过，状态已更新为 done。`,
      };
    }

    const reason = input.feedback?.trim() || '用户语音驳回，请按意见修改后重新提交审核。';
    const rejected = await container.taskService.reject(task.id, reason);
    return {
      ok: true,
      task_id: rejected.id,
      status: rejected.status,
      message: `任务 ${rejected.id} 已退回修改：${reason}`,
    };
  }

  /**
   * Decomposes a high-level voice Goal into a validated DAG of `@oxgeneral/orch` Tasks
   * linked via `goalId` and `depends_on` edges (`orch_plan_goal`).
   */
  public async planGoal(input: OrchPlanGoalInput): Promise<OrchPlanGoalReceipt> {
    const container = this.getContainer();
    const existingTasks = await container.taskService.list();
    const existingTaskMap = new Map(existingTasks.map((t) => [t.id, t]));
    const existingIds = new Set(existingTaskMap.keys());

    const dag = validateAndSortGoalDag(input, existingIds);
    if (!dag.ok) {
      return {
        accepted: false,
        goal_id: '',
        tasks: [],
        ready_task_ids: [],
        blocked_task_ids: [],
        error_code: dag.errorCode,
        cycle_path: dag.cyclePath,
        missing_dependencies: dag.missingDependencies,
        message: dag.message ?? '目标依赖图校验未通过。',
      };
    }

    const allAgents = await container.agentService.list();
    const prevalidatedRoutes = new Map<
      string,
      ReturnType<typeof selectOnlineWorkerForDispatch>
    >();

    for (const step of dag.orderedSteps) {
      const pref = resolveVoiceWorkerPreference({
        agent: step.agent ?? input.default_agent,
        preferred_worker: step.preferred_worker,
        title: step.title,
        description: step.description,
      });
      const route = selectOnlineWorkerForDispatch(allAgents, pref, {
        priorityOrder: this.opts.workerPriority,
        allowFailover: !this.opts.strictAgentRouting,
      });
      if (!route.ok) {
        return {
          accepted: false,
          goal_id: '',
          tasks: [],
          ready_task_ids: [],
          blocked_task_ids: [],
          error_code: route.errorCode ?? 'NO_ONLINE_AGENT',
          message: route.reason ?? '当前没有在线开发代理可执行该目标任务链。',
        };
      }
      prevalidatedRoutes.set(step.id, route);
    }

    const goal = await container.goalService.create({
      title: input.goal_title.trim(),
      description: (input.goal_description ?? input.goal_title).trim(),
    });

    const stepIdToTaskId = new Map<string, string>();
    const createdById = new Map<string, Task>(existingTaskMap);
    const plannedEntries: OrchPlannedTaskEntry[] = [];

    for (const step of dag.orderedSteps) {
      const scopes = Array.isArray(step.scope)
        ? step.scope.map((s) => s.trim()).filter(Boolean)
        : [step.scope.trim()].filter(Boolean);
      const stepDeps = step.depends_on ?? [];
      const resolvedTaskDeps = stepDeps.map(
        (depId) => stepIdToTaskId.get(depId) ?? depId,
      );
      const route = prevalidatedRoutes.get(step.id)!;

      const createdTask = await container.taskService.create({
        title: step.title,
        description: step.description ?? step.title,
        scope: scopes,
        assignee: route.agent?.id,
        priority: step.priority,
        depends_on: resolvedTaskDeps,
        goalId: goal.id,
        workspace_mode: 'shared',
      });

      this.lastKnownStatuses.set(createdTask.id, createdTask.status);
      stepIdToTaskId.set(step.id, createdTask.id);
      createdById.set(createdTask.id, createdTask);

      const readyImmediately = !isBlocked(createdTask, createdById);
      plannedEntries.push({
        step_id: step.id,
        task_id: createdTask.id,
        title: createdTask.title,
        scope: scopes,
        depends_on_step_ids: stepDeps,
        depends_on_task_ids: resolvedTaskDeps,
        routed_worker: route.routedWorker,
        degraded_from: route.degradedFrom,
        ready_immediately: readyImmediately,
      });
    }

    const readyTaskIds = plannedEntries
      .filter((e) => e.ready_immediately)
      .map((e) => e.task_id);
    const blockedTaskIds = plannedEntries
      .filter((e) => !e.ready_immediately)
      .map((e) => e.task_id);

    return {
      accepted: true,
      goal_id: goal.id,
      goal_status: goal.status,
      tasks: plannedEntries,
      ready_task_ids: readyTaskIds,
      blocked_task_ids: blockedTaskIds,
      message: `已创建目标「${goal.title}」（${goal.id}），共拆解 ${plannedEntries.length} 个任务（立即就绪 ${readyTaskIds.length} 个，等待前置完成 ${blockedTaskIds.length} 个）。`,
    };
  }

  public async getGoal(goalId: string): Promise<OrchGoal> {
    return this.getContainer().goalService.get(goalId);
  }

  public async listGoals(): Promise<OrchGoal[]> {
    return this.getContainer().goalService.list();
  }

  /**
   * Extracts structured, secret-redacted git diff stats, per-file bounded hunks,
   * and test results for a pending review task (`orch_inspect_review`).
   */
  public async inspectReview(
    input: OrchInspectReviewInput = {},
    opts: { redactText?: (text: string) => string } = {},
  ): Promise<OrchInspectReviewResult> {
    const container = this.getContainer();
    let targetTask: Task | undefined;

    if (input.task_id && input.task_id.trim()) {
      try {
        targetTask = await container.taskService.get(input.task_id.trim());
      } catch {
        return {
          ok: false,
          task_id: input.task_id.trim(),
          total_files_changed: 0,
          total_additions: 0,
          total_deletions: 0,
          diff_stat_summary: '',
          files: [],
          voice_summary: `未找到编号为 ${input.task_id.trim()} 的开发任务。`,
          error_code: 'TASK_NOT_FOUND',
          message: `未找到任务 "${input.task_id.trim()}"。`,
        };
      }
    } else {
      const reviewTasks = await container.taskService.list({ status: 'review' });
      reviewTasks.sort((a, b) =>
        (b.updated_at ?? '').localeCompare(a.updated_at ?? ''),
      );
      targetTask = reviewTasks[0];
      if (!targetTask) {
        return {
          ok: false,
          task_id: '',
          total_files_changed: 0,
          total_additions: 0,
          total_deletions: 0,
          diff_stat_summary: '',
          files: [],
          voice_summary: '当前没有处于待审（review）状态的开发任务。',
          error_code: 'NO_PENDING_REVIEW_TASK',
          message: '当前没有处于 review 待审状态的任务可供审阅。',
        };
      }
    }

    return inspectTaskReviewDiff(targetTask, input, {
      workspaceRoot: this.workspaceRoot,
      redactText: opts.redactText,
    });
  }

  /**
   * Steers, pauses, cancels, or reruns an active/queued/failed ORCH task (`orch_control_task`).
   */
  public async controlTask(
    input: OrchControlTaskInput,
  ): Promise<OrchControlTaskResult> {
    const container = this.getContainer();
    return executeOrchTaskControl(input, {
      container,
      isWatchOwner: this.watchModeActive,
      onReleaseScopeLock: (taskId) => this.scopeLocks.release(taskId),
    });
  }

  /**
   * Returns a read-only, `WorkspaceProfileGuard`-jailed and secret-redacted snapshot of
   * the workspace's Git branch, dirty file counts, build/test status, and recent failure digest.
   */
  public async inspectDevStatus(
    guard: DevContextProfileGuard,
    input: InspectDevStatusInput = {},
  ): Promise<InspectDevStatusResult> {
    return inspectWorkspaceDevContext(guard, this.container, input);
  }

  public async listTasks(status?: TaskStatus): Promise<Task[]> {
    return this.getContainer().taskService.list(status ? { status } : undefined);
  }

  public async getTask(taskId: string): Promise<Task> {
    return this.getContainer().taskService.get(taskId);
  }

  /** Returns the latest event-driven task status without hitting disk. */
  public getTaskStatus(taskId: string): TaskStatus | undefined {
    return this.lastKnownStatuses.get(taskId);
  }

  public async dispose(): Promise<void> {
    if (this.disposed) return;
    this.disposed = true;
    this.unsubBus?.();
    this.unsubBus = null;
    this.fsWatcher?.close();
    this.fsWatcher = null;
    if (this.container && this.watchModeActive) {
      await this.container.orchestrator.stop();
      this.watchModeActive = false;
    }
    this.removeAllListeners();
  }
}
