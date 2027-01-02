import fs from 'node:fs';
import path from 'node:path';
import type { Container, Task, TaskStatus } from '@oxgeneral/orch';
import {
  isSensitiveReviewFilePath,
  redactReviewSecrets,
} from './diff-review-inspector.js';
import { execSilent } from './win32-silent-spawn.js';

/**
 * Structural interface matching `WorkspaceProfileGuard` from `@luma/memory-engine`.
 */
export interface DevContextProfileGuard {
  readonly profile: string;
  readonly rootDir: string;
  resolveSafePath(relPath: string): string;
  toRelativePath(absPath: string): string;
  redactText(text: string): string;
  getPublicRootLabel(): string;
}

export interface InspectDevStatusInput {
  /** Optional relative subdirectory inside the allowed workspace (defaults to "."). */
  subpath?: string;
}

export type InspectDevStatusErrorCode =
  | 'WORKSPACE_BOUNDARY_VIOLATION'
  | 'SENSITIVE_PATH_BLOCKED'
  | 'PATH_NOT_FOUND';

export interface DevGitCommitSummary {
  short_sha: string;
  subject: string;
  relative_time?: string;
}

export interface DevGitWorkspaceStatus {
  is_git_repo: boolean;
  branch: string | null;
  latest_commit: DevGitCommitSummary | null;
  clean: boolean;
  staged_count: number;
  modified_count: number;
  untracked_count: number;
  total_changed_count: number;
  sample_changed_files: string[];
}

export interface DevOrchHealthDigest {
  active_tasks: number;
  pending_review_tasks: number;
  failed_tasks: number;
  build_status: 'passing' | 'failing' | 'unknown';
  test_status: 'passing' | 'failing' | 'unknown';
  latest_test_failure_summary?: string;
  latest_task?: {
    task_id: string;
    title: string;
    status: TaskStatus;
    updated_at: string;
  };
}

export interface InspectDevStatusResult {
  ok: boolean;
  workspace_label: string;
  subpath: string;
  git: DevGitWorkspaceStatus;
  orch: DevOrchHealthDigest;
  voice_summary: string;
  error_code?: InspectDevStatusErrorCode;
  message: string;
}

function emptyGitStatus(): DevGitWorkspaceStatus {
  return {
    is_git_repo: false,
    branch: null,
    latest_commit: null,
    clean: true,
    staged_count: 0,
    modified_count: 0,
    untracked_count: 0,
    total_changed_count: 0,
    sample_changed_files: [],
  };
}

function emptyOrchDigest(): DevOrchHealthDigest {
  return {
    active_tasks: 0,
    pending_review_tasks: 0,
    failed_tasks: 0,
    build_status: 'unknown',
    test_status: 'unknown',
  };
}

async function collectGitWorkspaceStatus(
  targetDir: string,
  sanitize: (s: string) => string,
): Promise<DevGitWorkspaceStatus> {
  const probe = await execSilent('git', ['rev-parse', '--is-inside-work-tree'], {
    cwd: targetDir,
    timeoutMs: 4000,
  }).catch(() => ({ stdout: '', stderr: '', exitCode: 1 }));

  if (probe.exitCode !== 0 || probe.stdout.trim() !== 'true') {
    return emptyGitStatus();
  }

  const [branchRes, symbolicRes, logRes, statusRes] = await Promise.all([
    execSilent('git', ['rev-parse', '--abbrev-ref', 'HEAD'], {
      cwd: targetDir,
      timeoutMs: 4000,
    }).catch(() => ({ stdout: '', stderr: '', exitCode: 1 })),
    execSilent('git', ['symbolic-ref', '--short', 'HEAD'], {
      cwd: targetDir,
      timeoutMs: 4000,
    }).catch(() => ({ stdout: '', stderr: '', exitCode: 1 })),
    execSilent('git', ['log', '-1', '--pretty=format:%h%x09%s%x09%cr'], {
      cwd: targetDir,
      timeoutMs: 4000,
    }).catch(() => ({ stdout: '', stderr: '', exitCode: 1 })),
    execSilent('git', ['status', '--porcelain', '-uall'], {
      cwd: targetDir,
      timeoutMs: 5000,
    }).catch(() => ({ stdout: '', stderr: '', exitCode: 1 })),
  ]);

  const rawBranch =
    symbolicRes.exitCode === 0 && symbolicRes.stdout.trim()
      ? symbolicRes.stdout.trim()
      : branchRes.exitCode === 0 && branchRes.stdout.trim()
        ? branchRes.stdout.trim()
        : 'HEAD';
  const branch = sanitize(rawBranch === 'HEAD' ? 'detached-HEAD' : rawBranch);

  let latestCommit: DevGitCommitSummary | null = null;
  if (logRes.exitCode === 0 && logRes.stdout.trim()) {
    const [sha, subj, relTime] = logRes.stdout.trim().split('\t');
    if (sha) {
      latestCommit = {
        short_sha: sanitize(sha.trim()),
        subject: sanitize((subj ?? '').trim()).slice(0, 140),
        relative_time: relTime ? sanitize(relTime.trim()) : undefined,
      };
    }
  }

  let stagedCount = 0;
  let modifiedCount = 0;
  let untrackedCount = 0;
  const sampleFiles: string[] = [];

  for (const rawLine of statusRes.stdout.split(/\r?\n/)) {
    if (rawLine.length < 3) continue;
    const x = rawLine[0]!;
    const y = rawLine[1]!;
    let filePart = rawLine.slice(3).trim();
    if (filePart.includes(' -> ')) {
      filePart = filePart.split(' -> ').pop()!.trim();
    }
    filePart = filePart.replace(/^"+|"+$/g, '').replaceAll('\\', '/');

    if (!filePart || filePart.startsWith('.orchestry/')) {
      continue;
    }

    if (x === '?' && y === '?') {
      untrackedCount += 1;
    } else {
      if (x !== ' ' && x !== '?') stagedCount += 1;
      if (y !== ' ' && y !== '?') modifiedCount += 1;
    }

    // Never list sensitive .env* or credential file names in exposed file samples
    if (!isSensitiveReviewFilePath(filePart) && sampleFiles.length < 8) {
      sampleFiles.push(sanitize(filePart));
    }
  }

  const totalChanged = stagedCount + modifiedCount + untrackedCount;
  return {
    is_git_repo: true,
    branch,
    latest_commit: latestCommit,
    clean: totalChanged === 0,
    staged_count: stagedCount,
    modified_count: modifiedCount,
    untracked_count: untrackedCount,
    total_changed_count: totalChanged,
    sample_changed_files: sampleFiles,
  };
}

async function collectOrchHealthDigest(
  container: Container | null,
  sanitize: (s: string) => string,
): Promise<DevOrchHealthDigest> {
  if (!container) {
    return emptyOrchDigest();
  }

  const tasks: Task[] = await container.taskService.list().catch(() => []);
  const sorted = [...tasks].sort((a, b) =>
    (b.updated_at ?? '').localeCompare(a.updated_at ?? ''),
  );

  const activeCount = tasks.filter(
    (t) => t.status === 'in_progress' || t.status === 'todo' || t.status === 'retrying',
  ).length;
  const reviewCount = tasks.filter((t) => t.status === 'review').length;
  const failedCount = tasks.filter((t) => t.status === 'failed').length;

  let buildStatus: 'passing' | 'failing' | 'unknown' = 'unknown';
  let testStatus: 'passing' | 'failing' | 'unknown' = 'unknown';
  let latestFailureSummary: string | undefined;

  // Check optional shared context entries first
  const [ctxBuild, ctxTestFail] = await Promise.all([
    container.contextStore.get('build_status').catch(() => null),
    container.contextStore.get('last_test_failure').catch(() => null),
  ]);
  if (ctxBuild?.value === 'passing' || ctxBuild?.value === 'failing') {
    buildStatus = ctxBuild.value;
  }
  if (ctxTestFail?.value?.trim()) {
    testStatus = 'failing';
    latestFailureSummary = sanitize(ctxTestFail.value.trim()).slice(0, 360);
  }

  for (const task of sorted) {
    if (task.review_results?.length) {
      for (const res of task.review_results) {
        if ((res.criterion === 'typecheck' || res.criterion === 'lint') && buildStatus === 'unknown') {
          buildStatus = res.passed ? 'passing' : 'failing';
          if (!res.passed && !latestFailureSummary && res.output?.trim()) {
            latestFailureSummary = sanitize(
              `[${task.id} ${res.criterion}] ${res.output.trim()}`,
            ).slice(0, 360);
          }
        }
        if (res.criterion === 'test_pass' && testStatus === 'unknown') {
          testStatus = res.passed ? 'passing' : 'failing';
          if (!res.passed && !latestFailureSummary && res.output?.trim()) {
            latestFailureSummary = sanitize(
              `[${task.id} test_pass] ${res.output.trim()}`,
            ).slice(0, 360);
          }
        }
      }
    }

    if (testStatus === 'unknown' && task.proof?.test_results) {
      const tr = task.proof.test_results;
      if (/FAIL/i.test(tr)) {
        testStatus = 'failing';
        if (!latestFailureSummary) {
          latestFailureSummary = sanitize(`[${task.id}] ${tr.trim()}`).slice(0, 360);
        }
      } else if (/PASS/i.test(tr)) {
        testStatus = 'passing';
      }
    }

    if (!latestFailureSummary && task.status === 'failed') {
      const failCtx = await container.runService
        .getLastFailedRunContext(task.id)
        .catch(() => null);
      if (failCtx) {
        const raw = [failCtx.error, failCtx.output].filter(Boolean).join(' | ');
        if (raw.trim()) {
          if (testStatus === 'unknown') testStatus = 'failing';
          latestFailureSummary = sanitize(`[${task.id}] ${raw.trim()}`).slice(0, 360);
        }
      }
    }
  }

  const topTask = sorted[0];
  return {
    active_tasks: activeCount,
    pending_review_tasks: reviewCount,
    failed_tasks: failedCount,
    build_status: buildStatus,
    test_status: testStatus,
    latest_test_failure_summary: latestFailureSummary,
    latest_task: topTask
      ? {
          task_id: topTask.id,
          title: sanitize(topTask.title).slice(0, 90),
          status: topTask.status,
          updated_at: topTask.updated_at,
        }
      : undefined,
  };
}

/**
 * Inspects the allowed development workspace's Git branch, dirty file counts,
 * latest commit, build/test status, and recent failure digest under strict
 * `WorkspaceProfileGuard` path-jail and secret redaction (`inspect_dev_status`).
 */
export async function inspectWorkspaceDevContext(
  guard: DevContextProfileGuard,
  container: Container | null,
  input: InspectDevStatusInput = {},
): Promise<InspectDevStatusResult> {
  const sanitize = (raw: string): string =>
    redactReviewSecrets(raw, (t) => guard.redactText(t));

  const rawSubpath = (input.subpath ?? '.').trim() || '.';

  if (rawSubpath !== '.' && isSensitiveReviewFilePath(rawSubpath)) {
    return {
      ok: false,
      workspace_label: guard.getPublicRootLabel(),
      subpath: sanitize(rawSubpath),
      git: emptyGitStatus(),
      orch: emptyOrchDigest(),
      voice_summary: '安全策略已拦截敏感环境或密钥路径访问。',
      error_code: 'SENSITIVE_PATH_BLOCKED',
      message: '禁止透视 .env* 或密钥凭证路径。',
    };
  }

  let resolvedTarget: string;
  try {
    resolvedTarget = guard.resolveSafePath(rawSubpath);
  } catch (err) {
    const rawErr = err instanceof Error ? err.message : String(err);
    return {
      ok: false,
      workspace_label: guard.getPublicRootLabel(),
      subpath: sanitize(rawSubpath),
      git: emptyGitStatus(),
      orch: emptyOrchDigest(),
      voice_summary: '请求的路径超出当前受控工作区边界，已被安全守卫拦截。',
      error_code: 'WORKSPACE_BOUNDARY_VIOLATION',
      message: `工作区边界拦截：${sanitize(rawErr)}`,
    };
  }

  if (!fs.existsSync(resolvedTarget)) {
    return {
      ok: false,
      workspace_label: guard.getPublicRootLabel(),
      subpath: guard.toRelativePath(resolvedTarget) || '.',
      git: emptyGitStatus(),
      orch: emptyOrchDigest(),
      voice_summary: '指定的工作区子目录不存在。',
      error_code: 'PATH_NOT_FOUND',
      message: `工作区内不存在子路径 "${guard.toRelativePath(resolvedTarget) || '.'}"。`,
    };
  }

  const targetDir = fs.statSync(resolvedTarget).isDirectory()
    ? resolvedTarget
    : path.dirname(resolvedTarget);
  const relSubpath = guard.toRelativePath(targetDir) || '.';

  const [git, orch] = await Promise.all([
    collectGitWorkspaceStatus(targetDir, sanitize),
    collectOrchHealthDigest(container, sanitize),
  ]);

  const gitPart = git.is_git_repo
    ? `当前分支 ${git.branch ?? 'unknown'}${
        git.latest_commit ? `（最新提交 ${git.latest_commit.short_sha}：${git.latest_commit.subject.slice(0, 36)}）` : ''
      }，工作区${
        git.clean ? '干净无未提交改动' : `有 ${git.total_changed_count} 个变更文件`
      }`
    : `工作区 ${guard.getPublicRootLabel()} 非 Git 仓库`;

  const testPart =
    orch.test_status === 'failing' && orch.latest_test_failure_summary
      ? `最近测试失败：${orch.latest_test_failure_summary.slice(0, 80)}`
      : orch.test_status === 'passing'
        ? '最近测试通过'
        : '暂无测试记录';

  const orchPart =
    orch.active_tasks > 0 || orch.pending_review_tasks > 0
      ? `后台任务：运行/排队 ${orch.active_tasks} 个，待审 ${orch.pending_review_tasks} 个`
      : '当前无排队后台任务';

  const voiceSummary = `${gitPart}；${testPart}；${orchPart}。`;

  return {
    ok: true,
    workspace_label: guard.getPublicRootLabel(),
    subpath: relSubpath,
    git,
    orch,
    voice_summary: voiceSummary,
    message: voiceSummary,
  };
}
