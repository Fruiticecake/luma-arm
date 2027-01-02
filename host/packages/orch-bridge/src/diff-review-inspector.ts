import fs from 'node:fs';
import path from 'node:path';
import type { Task, TaskStatus } from '@oxgeneral/orch';
import { scopePatternsOverlap } from './scope-lock.js';
import { execSilent } from './win32-silent-spawn.js';

export interface OrchInspectReviewInput {
  /** Target task ID; when omitted, defaults to the most recent task in `review` status. */
  task_id?: string;
  /** Optional relative file path to drill down into a single file's diff hunks. */
  file_path?: string;
  /** Optional per-file hunk preview character budget. */
  max_hunk_chars?: number;
  /** Optional total diff preview character budget across all files. */
  max_total_diff_chars?: number;
}

export interface OrchDiffFileSummary {
  path: string;
  status: 'modified' | 'added' | 'deleted' | 'renamed';
  additions: number;
  deletions: number;
  redacted: boolean;
  truncated: boolean;
  hunk_preview: string;
}

export type InspectReviewErrorCode =
  | 'NO_PENDING_REVIEW_TASK'
  | 'TASK_NOT_FOUND'
  | 'FILE_NOT_IN_DIFF'
  | 'UNSAFE_FILE_PATH';

export interface OrchInspectReviewResult {
  ok: boolean;
  task_id: string;
  title?: string;
  status?: TaskStatus;
  focused_file?: string;
  total_files_changed: number;
  total_additions: number;
  total_deletions: number;
  diff_stat_summary: string;
  files: OrchDiffFileSummary[];
  test_results?: string;
  agent_summary?: string;
  voice_summary: string;
  error_code?: InspectReviewErrorCode;
  message: string;
}

export interface InspectTaskReviewOptions {
  workspaceRoot: string;
  redactText?: (text: string) => string;
}

const SENSITIVE_FILE_PATTERNS: readonly RegExp[] = [
  /(?:^|\/)\.env(?:\..+)?$/i,
  /\.(?:pem|key|p12|pfx)$/i,
  /(?:^|\/)id_(?:rsa|ed25519|ecdsa)(?:\.pub)?$/i,
  /(?:^|\/)(?:credentials|secrets?)\.(?:json|ya?ml|toml)$/i,
];

const INLINE_SECRET_PATTERNS: ReadonlyArray<{ re: RegExp; replacement: string }> = [
  { re: /sk-[A-Za-z0-9_-]{8,}/g, replacement: '[REDACTED_KEY]' },
  { re: /ghp_[A-Za-z0-9]{16,}/g, replacement: '[REDACTED_GITHUB_TOKEN]' },
  { re: /github_pat_[A-Za-z0-9_]{16,}/g, replacement: '[REDACTED_GITHUB_TOKEN]' },
  { re: /AKIA[0-9A-Z]{16}/g, replacement: '[REDACTED_AWS_KEY]' },
  { re: /Bearer\s+[A-Za-z0-9._~+/=-]{8,}/gi, replacement: 'Bearer [REDACTED]' },
  {
    re: /((?:[A-Z0-9_]*(?:API_KEY|SECRET|TOKEN|PASSWORD|PRIVATE_KEY|ACCESS_KEY|AUTH_KEY))[ \t]*[:=][ \t]*)(['"]?)[^\s'",;\r\n]{4,}\2/gi,
    replacement: '$1[REDACTED_SECRET]',
  },
];

/**
 * Checks whether a relative file path is a sensitive `.env*` or key/credential file
 * whose raw contents must never be read aloud or exposed in hunk previews.
 */
export function isSensitiveReviewFilePath(relPath: string): boolean {
  const norm = relPath.trim().replaceAll('\\', '/');
  return SENSITIVE_FILE_PATTERNS.some((re) => re.test(norm));
}

/**
 * Redacts API keys, bearer tokens, and suspicious `*_KEY` / `*_SECRET` / `*_TOKEN` values
 * from diff hunks, summaries, and test output.
 */
export function redactReviewSecrets(
  text: string,
  extraRedactor?: (text: string) => string,
): string {
  let out = text;
  for (const { re, replacement } of INLINE_SECRET_PATTERNS) {
    out = out.replace(re, replacement);
  }
  if (extraRedactor) {
    out = extraRedactor(out);
  }
  return out;
}

function normalizeRelPath(p: string): string {
  return p.trim().replaceAll('\\', '/').replace(/^\.\//, '');
}

function isSafeRelativeQueryPath(relPath: string): boolean {
  const trimmed = relPath.trim();
  if (!trimmed) return false;
  if (path.isAbsolute(trimmed) || path.win32.isAbsolute(trimmed)) return false;
  const norm = normalizeRelPath(trimmed);
  const segments = norm.split('/');
  return !segments.includes('..');
}

function truncateAtLineBoundary(
  text: string,
  maxChars: number,
): { text: string; truncated: boolean } {
  if (text.length <= maxChars) {
    return { text, truncated: false };
  }
  const slice = text.slice(0, maxChars);
  const lastNewline = slice.lastIndexOf('\n');
  const head = lastNewline > maxChars * 0.5 ? slice.slice(0, lastNewline) : slice;
  const omitted = text.length - head.length;
  return {
    text: `${head}\n... [truncated ${omitted} chars]`,
    truncated: true,
  };
}

interface ParsedGitFileDiff {
  path: string;
  status: 'modified' | 'added' | 'deleted' | 'renamed';
  hunkText: string;
}

function parseUnifiedGitDiff(rawDiff: string): Map<string, ParsedGitFileDiff> {
  const map = new Map<string, ParsedGitFileDiff>();
  if (!rawDiff.trim()) return map;

  const lines = rawDiff.split(/\r?\n/);
  let currentPath: string | null = null;
  let currentStatus: 'modified' | 'added' | 'deleted' | 'renamed' = 'modified';
  let currentHunkLines: string[] = [];

  const flush = () => {
    if (currentPath) {
      map.set(currentPath, {
        path: currentPath,
        status: currentStatus,
        hunkText: currentHunkLines.join('\n').trim(),
      });
    }
    currentPath = null;
    currentStatus = 'modified';
    currentHunkLines = [];
  };

  for (const line of lines) {
    if (line.startsWith('diff --git ')) {
      flush();
      const bMatch = /\sb\/(.+)$/.exec(line);
      if (bMatch?.[1]) {
        currentPath = normalizeRelPath(bMatch[1]);
      }
      continue;
    }

    if (!currentPath) continue;

    if (line.startsWith('new file mode ')) {
      currentStatus = 'added';
      continue;
    }
    if (line.startsWith('deleted file mode ')) {
      currentStatus = 'deleted';
      continue;
    }
    if (line.startsWith('rename from ') || line.startsWith('rename to ')) {
      currentStatus = 'renamed';
      if (line.startsWith('rename to ')) {
        currentPath = normalizeRelPath(line.slice('rename to '.length));
      }
      continue;
    }
    if (
      line.startsWith('index ') ||
      line.startsWith('--- ') ||
      line.startsWith('+++ ')
    ) {
      continue;
    }

    currentHunkLines.push(line);
  }

  flush();
  return map;
}

function parseNumstatOutput(
  rawNumstat: string,
): Map<string, { additions: number; deletions: number }> {
  const stats = new Map<string, { additions: number; deletions: number }>();
  for (const line of rawNumstat.split(/\r?\n/)) {
    const trimmed = line.trim();
    if (!trimmed) continue;
    const parts = trimmed.split('\t');
    if (parts.length < 3) continue;
    const add = parts[0] === '-' ? 0 : Number.parseInt(parts[0]!, 10) || 0;
    const del = parts[1] === '-' ? 0 : Number.parseInt(parts[1]!, 10) || 0;
    let rawPath = parts.slice(2).join('\t').trim();
    // Handle rename format `old => new` or `dir/{old => new}`
    const braceRename = /^(.*)\{[^}]*=>\s*([^}]*)\}(.*)$/.exec(rawPath);
    if (braceRename) {
      rawPath = `${braceRename[1]}${braceRename[2]}${braceRename[3]}`;
    } else if (rawPath.includes(' => ')) {
      rawPath = rawPath.split(' => ').pop()!.trim();
    }
    stats.set(normalizeRelPath(rawPath), { additions: add, deletions: del });
  }
  return stats;
}

function matchesTaskScopeOrProof(
  relPath: string,
  task: Task,
): boolean {
  const norm = normalizeRelPath(relPath);
  if (norm.startsWith('.orchestry/')) return false;

  const proofFiles = (task.proof?.files_changed ?? []).map(normalizeRelPath);
  if (proofFiles.includes(norm)) return true;

  if (task.scope && task.scope.length > 0) {
    return task.scope.some((pattern) => scopePatternsOverlap(pattern, norm));
  }
  return true;
}

async function isGitRepository(dir: string): Promise<boolean> {
  try {
    const res = await execSilent('git', ['rev-parse', '--is-inside-work-tree'], {
      cwd: dir,
      timeoutMs: 4000,
    });
    return res.exitCode === 0 && res.stdout.trim() === 'true';
  } catch {
    return false;
  }
}

async function hasGitHeadCommit(dir: string): Promise<boolean> {
  try {
    const res = await execSilent('git', ['rev-parse', '--verify', 'HEAD'], {
      cwd: dir,
      timeoutMs: 4000,
    });
    return res.exitCode === 0;
  } catch {
    return false;
  }
}

function readNewFileSyntheticHunk(absPath: string): {
  lineCount: number;
  hunkText: string;
} {
  try {
    const raw = fs.readFileSync(absPath, 'utf8');
    const lines = raw.split(/\r?\n/);
    const nonTrailing =
      lines.length > 0 && lines[lines.length - 1] === ''
        ? lines.slice(0, -1)
        : lines;
    const hunkBody = nonTrailing.map((l) => `+${l}`).join('\n');
    return {
      lineCount: nonTrailing.length,
      hunkText: `@@ -0,0 +1,${nonTrailing.length} @@\n${hunkBody}`,
    };
  } catch {
    return { lineCount: 0, hunkText: '[binary or unreadable file]' };
  }
}

/**
 * Extracts a structured, secret-redacted diff summary, per-file bounded hunks,
 * and test verification digest for a task awaiting review (`orch_inspect_review`).
 */
export async function inspectTaskReviewDiff(
  task: Task,
  input: OrchInspectReviewInput = {},
  opts: InspectTaskReviewOptions,
): Promise<OrchInspectReviewResult> {
  if (input.file_path !== undefined && input.file_path.trim().length > 0) {
    if (!isSafeRelativeQueryPath(input.file_path)) {
      return {
        ok: false,
        task_id: task.id,
        title: task.title,
        status: task.status,
        total_files_changed: 0,
        total_additions: 0,
        total_deletions: 0,
        diff_stat_summary: '',
        files: [],
        voice_summary: '请求的文件路径不合法，禁止访问工作区外部路径。',
        error_code: 'UNSAFE_FILE_PATH',
        message: `非法文件路径 "${input.file_path}"：仅允许工作区内的相对路径。`,
      };
    }
  }

  const targetDir = task.workspace && fs.existsSync(task.workspace)
    ? task.workspace
    : opts.workspaceRoot;

  const focusedQuery = input.file_path?.trim()
    ? normalizeRelPath(input.file_path)
    : undefined;

  const perFileBudget =
    input.max_hunk_chars ?? (focusedQuery ? 2400 : 600);
  const totalDiffBudget =
    input.max_total_diff_chars ?? (focusedQuery ? 3200 : 2400);

  const rawFiles = new Map<
    string,
    {
      status: 'modified' | 'added' | 'deleted' | 'renamed';
      additions: number;
      deletions: number;
      rawHunk: string;
    }
  >();

  const gitAvailable = fs.existsSync(targetDir) && (await isGitRepository(targetDir));
  if (gitAvailable) {
    const hasHead = await hasGitHeadCommit(targetDir);
    const diffTargetArgs = task.proof?.branch
      ? [`HEAD...${task.proof.branch}`]
      : hasHead
        ? ['HEAD']
        : [];

    const [numstatRes, unifiedRes, untrackedRes] = await Promise.all([
      execSilent('git', ['diff', '--numstat', ...diffTargetArgs], {
        cwd: targetDir,
        timeoutMs: 6000,
      }),
      execSilent('git', ['diff', '--unified=2', '--no-color', ...diffTargetArgs], {
        cwd: targetDir,
        timeoutMs: 6000,
      }),
      task.proof?.branch
        ? Promise.resolve({ stdout: '', stderr: '', exitCode: 0 })
        : execSilent('git', ['ls-files', '--others', '--exclude-standard'], {
            cwd: targetDir,
            timeoutMs: 6000,
          }),
    ]);

    const numstats = parseNumstatOutput(numstatRes.stdout);
    const parsedHunks = parseUnifiedGitDiff(unifiedRes.stdout);

    const candidatePaths = new Set<string>([
      ...numstats.keys(),
      ...parsedHunks.keys(),
    ]);

    for (const relPath of candidatePaths) {
      if (!matchesTaskScopeOrProof(relPath, task)) continue;
      const stat = numstats.get(relPath) ?? { additions: 0, deletions: 0 };
      const hunk = parsedHunks.get(relPath);
      rawFiles.set(relPath, {
        status: hunk?.status ?? 'modified',
        additions: stat.additions,
        deletions: stat.deletions,
        rawHunk: hunk?.hunkText ?? '',
      });
    }

    for (const rawUntracked of untrackedRes.stdout.split(/\r?\n/)) {
      const relPath = normalizeRelPath(rawUntracked);
      if (!relPath || rawFiles.has(relPath)) continue;
      if (!matchesTaskScopeOrProof(relPath, task)) continue;

      const absPath = path.resolve(targetDir, relPath);
      if (isSensitiveReviewFilePath(relPath)) {
        rawFiles.set(relPath, {
          status: 'added',
          additions: 0,
          deletions: 0,
          rawHunk: '',
        });
      } else if (fs.existsSync(absPath)) {
        const syn = readNewFileSyntheticHunk(absPath);
        rawFiles.set(relPath, {
          status: 'added',
          additions: syn.lineCount,
          deletions: 0,
          rawHunk: syn.hunkText,
        });
      }
    }
  }

  // Fallback / supplement from task.proof.files_changed (supports non-git workspaces or committed changes)
  for (const proofFile of task.proof?.files_changed ?? []) {
    const relPath = normalizeRelPath(proofFile);
    if (!relPath || rawFiles.has(relPath) || !isSafeRelativeQueryPath(relPath)) {
      continue;
    }
    const absPath = path.resolve(targetDir, relPath);
    if (isSensitiveReviewFilePath(relPath)) {
      rawFiles.set(relPath, {
        status: 'modified',
        additions: 0,
        deletions: 0,
        rawHunk: '',
      });
    } else if (fs.existsSync(absPath)) {
      const syn = readNewFileSyntheticHunk(absPath);
      rawFiles.set(relPath, {
        status: 'modified',
        additions: syn.lineCount,
        deletions: 0,
        rawHunk: syn.hunkText,
      });
    } else {
      rawFiles.set(relPath, {
        status: 'deleted',
        additions: 0,
        deletions: 0,
        rawHunk: '',
      });
    }
  }

  const allPaths = [...rawFiles.keys()].sort();
  let totalAdditions = 0;
  let totalDeletions = 0;
  for (const p of allPaths) {
    const entry = rawFiles.get(p)!;
    totalAdditions += entry.additions;
    totalDeletions += entry.deletions;
  }

  let selectedPaths = allPaths;
  let resolvedFocus: string | undefined;
  if (focusedQuery) {
    const exact = allPaths.find((p) => p.toLowerCase() === focusedQuery.toLowerCase());
    const suffix =
      exact ??
      allPaths.find(
        (p) =>
          p.toLowerCase().endsWith(`/${focusedQuery.toLowerCase()}`) ||
          path.posix.basename(p).toLowerCase() === focusedQuery.toLowerCase(),
      );

    if (!suffix) {
      const availableList = allPaths.length ? allPaths.join(', ') : '无变更文件';
      return {
        ok: false,
        task_id: task.id,
        title: task.title,
        status: task.status,
        focused_file: focusedQuery,
        total_files_changed: allPaths.length,
        total_additions: totalAdditions,
        total_deletions: totalDeletions,
        diff_stat_summary: `${allPaths.length} files changed, +${totalAdditions} / -${totalDeletions}`,
        files: [],
        voice_summary: `在任务 ${task.id} 的改动中没有找到文件 ${focusedQuery}，当前改动文件为：${availableList}。`,
        error_code: 'FILE_NOT_IN_DIFF',
        message: `文件 "${focusedQuery}" 不在任务 ${task.id} 的变更清单中（可用文件：${availableList}）。`,
      };
    }

    resolvedFocus = suffix;
    selectedPaths = [suffix];
  }

  let remainingTotalChars = totalDiffBudget;
  const summaries: OrchDiffFileSummary[] = [];

  for (const relPath of selectedPaths) {
    const item = rawFiles.get(relPath)!;
    if (isSensitiveReviewFilePath(relPath)) {
      summaries.push({
        path: relPath,
        status: item.status,
        additions: item.additions,
        deletions: item.deletions,
        redacted: true,
        truncated: false,
        hunk_preview: '[REDACTED: sensitive .env / credential file omitted]',
      });
      continue;
    }

    const sanitized = redactReviewSecrets(item.rawHunk, opts.redactText);
    const wasRedacted = sanitized !== item.rawHunk;
    const budget = Math.max(0, Math.min(perFileBudget, remainingTotalChars));

    if (budget === 0 && sanitized.length > 0) {
      summaries.push({
        path: relPath,
        status: item.status,
        additions: item.additions,
        deletions: item.deletions,
        redacted: wasRedacted,
        truncated: true,
        hunk_preview: '... [truncated: total diff budget reached]',
      });
      continue;
    }

    const bounded = truncateAtLineBoundary(sanitized, budget);
    remainingTotalChars = Math.max(0, remainingTotalChars - bounded.text.length);

    summaries.push({
      path: relPath,
      status: item.status,
      additions: item.additions,
      deletions: item.deletions,
      redacted: wasRedacted,
      truncated: bounded.truncated,
      hunk_preview: bounded.text,
    });
  }

  const rawTestResults =
    task.proof?.test_results ??
    (task.review_results?.length
      ? task.review_results
          .map((r) => `${r.criterion}: ${r.passed ? 'PASSED' : 'FAILED'}`)
          .join('; ')
      : undefined);
  const safeTestResults = rawTestResults
    ? redactReviewSecrets(rawTestResults, opts.redactText).slice(0, 600)
    : undefined;

  const safeAgentSummary = task.proof?.agent_summary
    ? redactReviewSecrets(task.proof.agent_summary, opts.redactText).slice(0, 500)
    : undefined;

  const diffStatSummary = `${allPaths.length} file(s) changed (+${totalAdditions} / -${totalDeletions})`;

  const voiceSummary = resolvedFocus
    ? (() => {
        const f = summaries[0]!;
        const secNote = f.redacted ? '（已自动脱敏敏感字段）' : '';
        return `文件 ${f.path}（${f.status}，+${f.additions} / -${f.deletions} 行）${secNote}。${safeTestResults ? `验证结果：${safeTestResults}。` : ''}请确认是否通过或提出修改意见。`;
      })()
    : (() => {
        const topFiles = allPaths.slice(0, 4).join('、');
        const moreSuffix = allPaths.length > 4 ? ` 等 ${allPaths.length} 个文件` : '';
        const testBrief = safeTestResults
          ? `测试状态：${safeTestResults.slice(0, 60)}。`
          : '暂无自动测试报告。';
        return allPaths.length > 0
          ? `待审任务「${task.title}」（${task.id}）共改动 ${allPaths.length} 个文件（+${totalAdditions} / -${totalDeletions} 行）：${topFiles}${moreSuffix}。${testBrief}`
          : `待审任务「${task.title}」（${task.id}）未检测到代码文件改动。${safeAgentSummary ? `摘要：${safeAgentSummary.slice(0, 80)}。` : ''}`;
      })();

  return {
    ok: true,
    task_id: task.id,
    title: task.title,
    status: task.status,
    focused_file: resolvedFocus,
    total_files_changed: allPaths.length,
    total_additions: totalAdditions,
    total_deletions: totalDeletions,
    diff_stat_summary: diffStatSummary,
    files: summaries,
    test_results: safeTestResults,
    agent_summary: safeAgentSummary,
    voice_summary: voiceSummary,
    message: voiceSummary,
  };
}
