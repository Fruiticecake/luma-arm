import type { Container, Task, TaskStatus } from '@oxgeneral/orch';
import { LumaAntigravityAdapter } from './antigravity-adapter.js';

export type OrchTaskControlAction = 'steer' | 'pause' | 'cancel' | 'retry';

export const PAUSED_TASK_LABEL = 'luma:paused';

export interface OrchControlTaskInput {
  /** Target task ID; when omitted, automatically targets the active `in_progress` (or latest non-terminal) task. */
  task_id?: string;
  action: OrchTaskControlAction;
  /** Voice steering instruction (`steer`) or modification feedback (`retry` / `pause` / `cancel`). */
  message?: string;
  /** Alias for `message` when rerunning a task with review/steering feedback. */
  feedback?: string;
}

export type OrchControlTaskErrorCode =
  | 'NO_ACTIVE_TASK'
  | 'TASK_NOT_FOUND'
  | 'INVALID_ACTION'
  | 'EMPTY_STEER_MESSAGE'
  | 'TASK_ALREADY_COMPLETED';

export interface OrchControlTaskResult {
  ok: boolean;
  action: OrchTaskControlAction;
  task_id: string;
  previous_status?: TaskStatus;
  status?: TaskStatus;
  paused?: boolean;
  idempotent?: boolean;
  delivered_message_ids?: string[];
  steered_live_adapter?: boolean;
  error_code?: OrchControlTaskErrorCode;
  message: string;
}

export interface ExecuteTaskControlDeps {
  container: Container;
  isWatchOwner: boolean;
  onReleaseScopeLock?: (taskId: string) => void;
}

const VALID_ACTIONS = new Set<OrchTaskControlAction>([
  'steer',
  'pause',
  'cancel',
  'retry',
]);

async function resolveTargetTask(
  container: Container,
  requestedTaskId?: string,
  action?: OrchTaskControlAction,
): Promise<{ task?: Task; errorCode?: 'TASK_NOT_FOUND' | 'NO_ACTIVE_TASK' }> {
  if (requestedTaskId && requestedTaskId.trim()) {
    try {
      const task = await container.taskService.get(requestedTaskId.trim());
      return { task };
    } catch {
      return { errorCode: 'TASK_NOT_FOUND' };
    }
  }

  const all = await container.taskService.list();
  if (all.length === 0) {
    return { errorCode: 'NO_ACTIVE_TASK' };
  }

  const byRecent = [...all].sort((a, b) =>
    (b.updated_at ?? '').localeCompare(a.updated_at ?? ''),
  );

  // Prefer actively running tasks first
  const running = byRecent.find((t) => t.status === 'in_progress');
  if (running) return { task: running };

  if (action === 'retry') {
    const retryCandidate = byRecent.find(
      (t) =>
        t.status === 'review' ||
        t.status === 'failed' ||
        t.status === 'cancelled',
    );
    if (retryCandidate) return { task: retryCandidate };
  }

  const nonTerminal = byRecent.find(
    (t) =>
      t.status === 'todo' ||
      t.status === 'retrying' ||
      t.status === 'review',
  );
  if (nonTerminal) return { task: nonTerminal };

  return { errorCode: 'NO_ACTIVE_TASK' };
}

async function stopActiveExecutionForTask(
  deps: ExecuteTaskControlDeps,
  task: Task,
): Promise<void> {
  const { container, isWatchOwner, onReleaseScopeLock } = deps;
  onReleaseScopeLock?.(task.id);

  let runningPid: number | undefined;
  let runningAgentId: string | undefined = task.assignee;
  let runningRunId: string | undefined;

  try {
    const preState = await container.stateStore.read();
    runningPid = preState.running[task.id]?.pid;
    runningAgentId = preState.running[task.id]?.agent_id ?? runningAgentId;
    runningRunId = preState.running[task.id]?.run_id;
  } catch {
    // Ignore transient state read errors.
  }

  if (isWatchOwner) {
    // Serialized behind orchestrator.withStateLock(), guaranteeing in-flight dispatchTask
    // has finished starting the adapter and firing AbortController.abort().
    await container.orchestrator.cancelTask(task.id);
  } else {
    if (runningRunId && container.runStore.requestCancellation) {
      try {
        const cleanupMarker = await container.runStore.requestCancellation(runningRunId);
        setTimeout(() => {
          void cleanupMarker().catch(() => {});
        }, 1500).unref();
      } catch {
        // Best-effort marker write.
      }
    }
    try {
      await container.taskService.cancel(task.id);
    } catch {
      await container.taskService.updateStatus(task.id, 'cancelled');
    }
  }

  // Ensure adapter.stop(pid) is also invoked (e.g. LumaAntigravityAdapter Connect archive cleanup).
  try {
    if (!runningPid || !runningAgentId) {
      const taskRuns = await container.runService.listForTask(task.id);
      const latestRun = [...taskRuns].reverse().find((r) => typeof r.pid === 'number' && r.pid > 0);
      if (latestRun) {
        runningPid = runningPid ?? latestRun.pid;
        runningAgentId = runningAgentId ?? latestRun.agent_id;
      }
    }

    if (runningAgentId && typeof runningPid === 'number' && runningPid > 0) {
      const agent = await container.agentStore.get(runningAgentId);
      if (agent) {
        const adapter = container.adapterRegistry.get(agent.adapter);
        await adapter?.stop(runningPid).catch(() => {});
      }
    }
  } catch {
    // Best-effort adapter cleanup.
  }
}

async function sendSteeringMailboxMessage(
  container: Container,
  task: Task,
  body: string,
  subjectPrefix: string,
): Promise<string[]> {
  const cleanBody = body.trim();
  if (!cleanBody) return [];

  let targetAgentId = task.assignee;
  if (!targetAgentId) {
    try {
      const state = await container.stateStore.read();
      targetAgentId = state.running[task.id]?.agent_id;
    } catch {
      // Ignore state read errors.
    }
  }

  if (targetAgentId) {
    const sent = await container.messageService.send({
      channel: 'direct',
      from_agent_id: 'cli',
      to_agent_id: targetAgentId,
      subject: `[luma-voice] ${subjectPrefix} (${task.id})`,
      body: cleanBody,
    });
    return sent.map((m) => m.id);
  }

  const broadcast = await container.messageService.send({
    channel: 'broadcast',
    from_agent_id: 'cli',
    subject: `[luma-voice] ${subjectPrefix} (${task.id})`,
    body: cleanBody,
  });
  return broadcast.map((m) => m.id);
}

/**
 * Executes mid-flight voice steering, mailbox messaging, pause, graceful cancellation,
 * and feedback-driven rerun on `@oxgeneral/orch` tasks (`orch_control_task`).
 */
export async function executeOrchTaskControl(
  input: OrchControlTaskInput,
  deps: ExecuteTaskControlDeps,
): Promise<OrchControlTaskResult> {
  const { container } = deps;
  const action = input.action;

  if (!VALID_ACTIONS.has(action)) {
    return {
      ok: false,
      action,
      task_id: input.task_id ?? '',
      error_code: 'INVALID_ACTION',
      message: `不支持的控制动作 "${String(action)}"（仅支持 steer / pause / cancel / retry）。`,
    };
  }

  const resolved = await resolveTargetTask(container, input.task_id, action);
  if (!resolved.task) {
    const code = resolved.errorCode ?? 'NO_ACTIVE_TASK';
    return {
      ok: false,
      action,
      task_id: input.task_id?.trim() ?? '',
      error_code: code,
      message:
        code === 'TASK_NOT_FOUND'
          ? `未找到任务 "${input.task_id?.trim()}"。`
          : '当前没有正在运行或可控制的后台开发任务。',
    };
  }

  const task = resolved.task;
  const prevStatus = task.status;
  const noteText = (input.message ?? input.feedback ?? '').trim();

  // Guard: terminal completed ('done') tasks cannot be steered, paused, cancelled, or retried in-place
  if (prevStatus === 'done') {
    return {
      ok: false,
      action,
      task_id: task.id,
      previous_status: prevStatus,
      status: prevStatus,
      error_code: 'TASK_ALREADY_COMPLETED',
      message: `任务「${task.title}」（${task.id}）已完成终审（done），无法执行 ${action} 操作。`,
    };
  }

  if (action === 'steer') {
    if (!noteText) {
      return {
        ok: false,
        action,
        task_id: task.id,
        previous_status: prevStatus,
        status: prevStatus,
        error_code: 'EMPTY_STEER_MESSAGE',
        message: '语音传话（steer）需要提供具体的补充指令内容（message）。',
      };
    }

    const msgIds = await sendSteeringMailboxMessage(
      container,
      task,
      noteText,
      'Voice Steering',
    );

    const updatedDesc = `${task.description}\n\n[Voice Steer ${new Date().toISOString()}]: ${noteText}`;
    const updated = await container.taskService.update(task.id, {
      description: updatedDesc,
    });

    // Notify live LumaAntigravityAdapter if it owns an active Connect conversation for this task
    let steeredLiveAdapter = false;
    const agyAdapter = container.adapterRegistry.get('antigravity');
    if (agyAdapter instanceof LumaAntigravityAdapter) {
      steeredLiveAdapter = await agyAdapter.steerActiveTask(task.id, noteText);
    }

    return {
      ok: true,
      action: 'steer',
      task_id: updated.id,
      previous_status: prevStatus,
      status: updated.status,
      delivered_message_ids: msgIds,
      steered_live_adapter: steeredLiveAdapter,
      message: `已向任务「${updated.title}」（${updated.id}）投递语音补充指令（信箱消息 ${msgIds.length} 条）。`,
    };
  }

  if (action === 'cancel') {
    const wasPaused = task.labels.includes(PAUSED_TASK_LABEL);
    if (prevStatus === 'cancelled' && !wasPaused) {
      return {
        ok: true,
        action: 'cancel',
        task_id: task.id,
        previous_status: prevStatus,
        status: 'cancelled',
        idempotent: true,
        message: `任务「${task.title}」（${task.id}）已处于取消状态（幂等确认）。`,
      };
    }

    if (prevStatus === 'cancelled' && wasPaused) {
      const cleanedLabels = task.labels.filter((l) => l !== PAUSED_TASK_LABEL);
      const updated = await container.taskService.update(task.id, {
        labels: cleanedLabels,
      });
      return {
        ok: true,
        action: 'cancel',
        task_id: updated.id,
        previous_status: prevStatus,
        status: 'cancelled',
        paused: false,
        message: `已将暂停中的任务「${updated.title}」（${updated.id}）正式标记为已取消。`,
      };
    }

    await stopActiveExecutionForTask(deps, task);
    const afterCancel = await container.taskService.get(task.id);
    if (afterCancel.labels.includes(PAUSED_TASK_LABEL)) {
      await container.taskService.update(task.id, {
        labels: afterCancel.labels.filter((l) => l !== PAUSED_TASK_LABEL),
      });
    }

    return {
      ok: true,
      action: 'cancel',
      task_id: task.id,
      previous_status: prevStatus,
      status: 'cancelled',
      paused: false,
      message: `已取消任务「${task.title}」（${task.id}），后台代理执行已中止。`,
    };
  }

  if (action === 'pause') {
    if (prevStatus === 'cancelled' && task.labels.includes(PAUSED_TASK_LABEL)) {
      return {
        ok: true,
        action: 'pause',
        task_id: task.id,
        previous_status: prevStatus,
        status: 'cancelled',
        paused: true,
        idempotent: true,
        message: `任务「${task.title}」（${task.id}）已处于暂停状态（幂等确认）。`,
      };
    }

    if (prevStatus !== 'cancelled') {
      await stopActiveExecutionForTask(deps, task);
    }

    const latest = await container.taskService.get(task.id);
    const nextLabels = latest.labels.includes(PAUSED_TASK_LABEL)
      ? latest.labels
      : [...latest.labels, PAUSED_TASK_LABEL];
    if (noteText) {
      latest.feedback = noteText;
    }
    latest.labels = nextLabels;
    latest.updated_at = new Date().toISOString();
    await container.taskStore.save(latest);

    return {
      ok: true,
      action: 'pause',
      task_id: latest.id,
      previous_status: prevStatus,
      status: latest.status,
      paused: true,
      message: `已暂停任务「${latest.title}」（${latest.id}），后续可通过 retry 恢复执行。`,
    };
  }

  // action === 'retry'
  const msgIds = noteText
    ? await sendSteeringMailboxMessage(
        container,
        task,
        noteText,
        'Voice Retry Feedback',
      )
    : [];

  if (prevStatus === 'review') {
    const reason = noteText || '用户请求按补充要求重新执行该任务。';
    const rejected = await container.taskService.reject(task.id, reason);
    return {
      ok: true,
      action: 'retry',
      task_id: rejected.id,
      previous_status: prevStatus,
      status: rejected.status,
      paused: false,
      delivered_message_ids: msgIds,
      message: `已将待审任务「${rejected.title}」（${rejected.id}）退回重跑：${reason}`,
    };
  }

  if (prevStatus === 'in_progress') {
    await stopActiveExecutionForTask(deps, task);
  }

  const current = await container.taskService.get(task.id);
  const cleanedLabels = current.labels.filter((l) => l !== PAUSED_TASK_LABEL);
  if (cleanedLabels.length !== current.labels.length || noteText) {
    current.labels = cleanedLabels;
    if (noteText) {
      current.feedback = noteText;
    }
    current.updated_at = new Date().toISOString();
    await container.taskStore.save(current);
  }

  if (current.status === 'todo' || current.status === 'retrying') {
    return {
      ok: true,
      action: 'retry',
      task_id: current.id,
      previous_status: prevStatus,
      status: current.status,
      paused: false,
      idempotent: prevStatus === 'todo' && !noteText,
      delivered_message_ids: msgIds,
      message: `任务「${current.title}」（${current.id}）已就绪排队重跑。`,
    };
  }

  const retried = await container.taskService.retry(task.id);
  if (noteText) {
    retried.feedback = noteText;
    retried.labels = cleanedLabels;
    await container.taskStore.save(retried);
  }

  return {
    ok: true,
    action: 'retry',
    task_id: retried.id,
    previous_status: prevStatus,
    status: retried.status,
    paused: false,
    delivered_message_ids: msgIds,
    message: noteText
      ? `已携带新反馈恢复重跑任务「${retried.title}」（${retried.id}）：${noteText}`
      : `已恢复重跑任务「${retried.title}」（${retried.id}）。`,
  };
}
