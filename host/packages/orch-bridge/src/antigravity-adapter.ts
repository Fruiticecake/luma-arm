import fs from 'node:fs';
import path from 'node:path';
import {
  AdapterErrorKind,
  classifyAdapterError,
  type AdapterTestResult,
  type AgentEvent,
  type ExecuteParams,
  type IAgentAdapter,
  type TaskProof,
} from '@oxgeneral/orch';
import { scopePatternsOverlap } from './scope-lock.js';
import {
  buildSilentSpawnEnv,
  execSilent,
  killProcessTree,
  resolveWin32Executable,
  spawnSilent,
} from './win32-silent-spawn.js';

type ExecuteHandle = ReturnType<IAgentAdapter['execute']>;

export const LUMA_ANTIGRAVITY_TAG = 'luma-orch';

export type AntigravityTransportMode = 'connect-http' | 'agy-cli';

export type AntigravityRunState =
  | 'RUN_STATE_IDLE'
  | 'RUN_STATE_RUNNING'
  | 'RUN_STATE_CANCELLING'
  | string;

export interface AntigravityConversationMetadata {
  createTime?: string;
  projectId?: string;
  environmentId?: string;
  parentConversationId?: string;
  rootConversationId?: string;
  tags?: string[];
}

export interface AntigravityConversationAnnotations {
  title?: string;
  tags?: string[];
  archived?: boolean;
  pinned?: boolean;
  starred?: boolean;
  conversationGroupId?: string;
}

export interface AntigravityConversationState {
  summary?: string;
  runState?: AntigravityRunState;
  updateTime?: string;
}

export interface AntigravityConversation {
  id: string;
  metadata?: AntigravityConversationMetadata;
  annotations?: AntigravityConversationAnnotations;
  state?: AntigravityConversationState;
}

export interface AntigravityConnectEndpoint {
  baseUrl: string;
  csrfToken: string;
  projectId?: string;
  environmentId?: string;
}

export interface LumaAntigravityAdapterOptions {
  /** Override Language Server host:port or http://host:port (defaults to ANTIGRAVITY_LS_ADDRESS). */
  lsAddress?: string;
  /** Override CSRF token (defaults to ANTIGRAVITY_CSRF_TOKEN; never logged or printed). */
  csrfToken?: string;
  /** Optional Antigravity project ID (defaults to ANTIGRAVITY_PROJECT_ID). */
  projectId?: string;
  /** Optional execution environment ID within projectId. */
  environmentId?: string;
  /** Additional conversation tags merged with mandatory `["luma-orch"]`. */
  tags?: readonly string[];
  /** Default model alias/ID for Connect CreateConversation when AgentConfig.model is unset. */
  defaultModel?: string;
  /** Poll interval while waiting for RUN_STATE_IDLE (default: 400ms). */
  pollIntervalMs?: number;
  /** Initial settle delay before first GetConversation check (default: 80ms). */
  initialSettleMs?: number;
  /** Per-RPC HTTP request timeout in milliseconds (default: 8000ms). */
  httpTimeoutMs?: number;
  /** Fallback CLI binary name or path (default: "agy"). */
  agyCommand?: string;
  /** Enable fallback to `agy` CLI when Connect HTTP+JSON is unavailable (default: true). */
  enableCliFallback?: boolean;
  /** Archive conversation on cancellation/abort in Connect mode (default: true). */
  archiveOnCancel?: boolean;
  /** Custom fetch implementation for deterministic unit tests. */
  fetchFn?: typeof fetch;
  /** Platform override for cross-platform Win32 unit testing. */
  platform?: NodeJS.Platform;
  /** Base environment override for discovery (defaults to process.env). */
  env?: NodeJS.ProcessEnv;
}

interface FileSnapshotEntry {
  mtimeMs: number;
  size: number;
}

interface ActiveExecutionRecord {
  abortController: AbortController;
  taskId?: string;
  mode?: AntigravityTransportMode;
  conversationId?: string;
  childPid?: number;
  endpoint?: AntigravityConnectEndpoint;
  steeredNotes: string[];
  archived?: boolean;
}

const IGNORED_SCAN_DIRS = new Set([
  '.git',
  'node_modules',
  '.orchestry',
  'dist',
  '.turbo',
  'build',
]);

/**
 * Redacts CSRF tokens and sensitive bearer/API keys so diagnostics never leak credentials.
 */
export function sanitizeAntigravityDiagnostic(
  text: string,
  csrfToken?: string,
): string {
  let out = text;
  if (csrfToken && csrfToken.trim().length > 0) {
    out = out.split(csrfToken.trim()).join('[REDACTED_CSRF]');
  }
  out = out.replace(
    /(x-antigravity-csrf-token\s*[:=]\s*)([^\s,;]+)/gi,
    '$1[REDACTED_CSRF]',
  );
  out = out.replace(/sk-[A-Za-z0-9_-]{8,}/g, '[REDACTED_KEY]');
  out = out.replace(/Bearer\s+[A-Za-z0-9._~+/=-]{8,}/gi, 'Bearer [REDACTED]');
  return out;
}

/**
 * Discovers the local Antigravity Language Server Connect HTTP+JSON endpoint
 * strictly via documented environment variables / explicit configuration.
 */
export function discoverAntigravityConnectEndpoint(
  opts: Pick<
    LumaAntigravityAdapterOptions,
    'lsAddress' | 'csrfToken' | 'projectId' | 'environmentId'
  > = {},
  env: NodeJS.ProcessEnv = process.env,
): AntigravityConnectEndpoint | null {
  const rawAddress = (opts.lsAddress ?? env.ANTIGRAVITY_LS_ADDRESS ?? '').trim();
  const rawToken = (opts.csrfToken ?? env.ANTIGRAVITY_CSRF_TOKEN ?? '').trim();
  if (!rawAddress || !rawToken) {
    return null;
  }

  const withScheme = /^https?:\/\//i.test(rawAddress)
    ? rawAddress
    : `http://${rawAddress}`;
  const baseUrl = withScheme.replace(/\/+$/, '');
  const projectId = (opts.projectId ?? env.ANTIGRAVITY_PROJECT_ID ?? '').trim() || undefined;
  const environmentId = (opts.environmentId ?? '').trim() || undefined;

  return {
    baseUrl,
    csrfToken: rawToken,
    projectId,
    environmentId: projectId ? environmentId : undefined,
  };
}

/**
 * Extracts task `--scope` patterns from explicit env hints or rendered ORCH prompt headers.
 */
export function extractScopePatternsFromPrompt(
  prompt: string,
  env?: Record<string, string>,
): string[] {
  const rawHint = env?.LUMA_TASK_SCOPE;
  if (rawHint?.trim()) {
    return rawHint
      .split(',')
      .map((s) => s.trim())
      .filter(Boolean);
  }

  const scopeLineMatch = /^Scope:\s*(.+)$/m.exec(prompt);
  if (!scopeLineMatch?.[1]) {
    return [];
  }
  return scopeLineMatch[1]
    .split(',')
    .map((s) => s.trim())
    .filter(Boolean);
}

/**
 * Extracts a concise conversation title from the task prompt.
 */
function deriveConversationTitle(prompt: string): string {
  const taskMatch = /^Task:\s*(.+)$/m.exec(prompt);
  if (taskMatch?.[1]) {
    return `[luma-orch] ${taskMatch[1].trim().slice(0, 72)}`;
  }
  const firstLine = prompt
    .split(/\r?\n/)
    .map((l) => l.trim())
    .find(Boolean);
  return `[luma-orch] ${(firstLine ?? 'Development Task').slice(0, 72)}`;
}

function snapshotWorkspaceFiles(
  rootDir: string,
  maxFiles = 5000,
): Map<string, FileSnapshotEntry> {
  const result = new Map<string, FileSnapshotEntry>();
  if (!fs.existsSync(rootDir)) return result;

  const walk = (currentDir: string): void => {
    if (result.size >= maxFiles) return;
    let entries: fs.Dirent[];
    try {
      entries = fs.readdirSync(currentDir, { withFileTypes: true });
    } catch {
      return;
    }

    for (const entry of entries) {
      if (result.size >= maxFiles) return;
      if (entry.isDirectory()) {
        if (IGNORED_SCAN_DIRS.has(entry.name)) continue;
        walk(path.join(currentDir, entry.name));
      } else if (entry.isFile()) {
        const fullPath = path.join(currentDir, entry.name);
        try {
          const stat = fs.statSync(fullPath);
          const rel = path.relative(rootDir, fullPath).replaceAll('\\', '/');
          result.set(rel, { mtimeMs: stat.mtimeMs, size: stat.size });
        } catch {
          // Ignore transient temp files deleted mid-scan.
        }
      }
    }
  };

  walk(rootDir);
  return result;
}

/**
 * Computes workspace-relative changed/created/deleted files bounded by `--scope` globs.
 */
export function diffWorkspaceSnapshots(
  before: ReadonlyMap<string, FileSnapshotEntry>,
  after: ReadonlyMap<string, FileSnapshotEntry>,
  scopePatterns: readonly string[] = [],
): string[] {
  const changed = new Set<string>();

  for (const [rel, cur] of after.entries()) {
    const prev = before.get(rel);
    if (!prev || prev.mtimeMs !== cur.mtimeMs || prev.size !== cur.size) {
      changed.add(rel);
    }
  }
  for (const rel of before.keys()) {
    if (!after.has(rel)) {
      changed.add(rel);
    }
  }

  const allChanged = [...changed].sort();
  if (!scopePatterns.length) {
    return allChanged;
  }

  return allChanged.filter((filePath) =>
    scopePatterns.some((pattern) => scopePatternsOverlap(pattern, filePath)),
  );
}

function unwrapConversationResponse(payload: unknown): AntigravityConversation {
  if (!payload || typeof payload !== 'object') {
    throw new Error('Invalid ConversationService response payload');
  }
  const obj = payload as Record<string, unknown>;
  const candidate =
    obj.conversation && typeof obj.conversation === 'object'
      ? (obj.conversation as Record<string, unknown>)
      : obj;

  if (typeof candidate.id !== 'string' || !candidate.id.trim()) {
    throw new Error('ConversationService response missing conversation id');
  }
  return candidate as unknown as AntigravityConversation;
}

async function sleepWithAbort(ms: number, signal?: AbortSignal): Promise<void> {
  if (ms <= 0) return;
  if (signal?.aborted) {
    throw new Error('Aborted');
  }
  await new Promise<void>((resolve, reject) => {
    const onAbort = () => {
      clearTimeout(timer);
      reject(new Error('Aborted'));
    };
    const timer = setTimeout(() => {
      signal?.removeEventListener('abort', onAbort);
      resolve();
    }, ms);
    signal?.addEventListener('abort', onAbort, { once: true });
  });
}

function readLinesFromChunkBuffer(
  buffer: string,
  flushRemainder = false,
): { lines: string[]; rest: string } {
  const parts = buffer.split(/\r?\n/);
  if (flushRemainder) {
    return { lines: parts.filter((l) => l.length > 0), rest: '' };
  }
  const rest = parts.pop() ?? '';
  return { lines: parts, rest };
}

/**
 * Dual-mode Antigravity adapter for `@oxgeneral/orch`:
 *  1. Primary: Connect HTTP+JSON `product.v1.ConversationService` against local running
 *     Antigravity Language Server (`CreateConversation` with `["luma-orch"]` tag +
 *     `GetConversation` polling until `RUN_STATE_IDLE`).
 *  2. Fallback: `agy` CLI executed silently via `spawnSilent` (`windowsHide: true`).
 *
 * Collects `--scope`-bounded changed files and populates `TaskProof`.
 */
export class LumaAntigravityAdapter implements IAgentAdapter {
  public readonly kind = 'antigravity';
  private readonly opts: LumaAntigravityAdapterOptions;
  private readonly platform: NodeJS.Platform;
  private readonly fetchFn: typeof fetch;
  private nextSyntheticPid = 86000;
  private readonly activeRuns = new Map<number, ActiveExecutionRecord>();
  private readonly proofsByConversationId = new Map<string, TaskProof>();
  private lastProof: TaskProof | null = null;
  private lastConversationId: string | null = null;
  private lastMode: AntigravityTransportMode | null = null;

  constructor(opts: LumaAntigravityAdapterOptions = {}) {
    this.opts = opts;
    this.platform = opts.platform ?? process.platform;
    this.fetchFn = opts.fetchFn ?? globalThis.fetch;
  }

  public getLastProof(): TaskProof | null {
    return this.lastProof;
  }

  public getLastConversationId(): string | null {
    return this.lastConversationId;
  }

  public getLastTransportMode(): AntigravityTransportMode | null {
    return this.lastMode;
  }

  public getProofForConversation(conversationId: string): TaskProof | undefined {
    return this.proofsByConversationId.get(conversationId);
  }

  private resolveEndpoint(extraEnv?: Record<string, string>): AntigravityConnectEndpoint | null {
    const mergedEnv: NodeJS.ProcessEnv = {
      ...(this.opts.env ?? process.env),
      ...extraEnv,
    };
    return discoverAntigravityConnectEndpoint(this.opts, mergedEnv);
  }

  private buildTags(): string[] {
    const set = new Set<string>([LUMA_ANTIGRAVITY_TAG]);
    for (const tag of this.opts.tags ?? []) {
      const clean = tag.trim();
      if (clean) set.add(clean);
    }
    return [...set];
  }

  /**
   * Calls `product.v1.ConversationService/<method>` over Connect HTTP+JSON.
   * Never logs or exposes `x-antigravity-csrf-token`.
   */
  public async callConversationService<TResponse = unknown>(
    endpoint: AntigravityConnectEndpoint,
    method:
      | 'CreateConversation'
      | 'ListConversations'
      | 'GetConversation'
      | 'UpdateConversation'
      | 'DeleteConversation',
    body: Record<string, unknown>,
    signal?: AbortSignal,
  ): Promise<TResponse> {
    const url = `${endpoint.baseUrl}/product.v1.ConversationService/${method}`;
    const timeoutMs = this.opts.httpTimeoutMs ?? 8000;
    const reqAbort = new AbortController();
    const timer = setTimeout(
      () => reqAbort.abort(new Error(`Connect RPC ${method} timed out after ${timeoutMs}ms`)),
      timeoutMs,
    );
    const onOuterAbort = () => reqAbort.abort(signal?.reason ?? new Error('Aborted'));
    if (signal) {
      if (signal.aborted) onOuterAbort();
      else signal.addEventListener('abort', onOuterAbort, { once: true });
    }

    try {
      const res = await this.fetchFn(url, {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
          'Connect-Protocol-Version': '1',
          'x-antigravity-csrf-token': endpoint.csrfToken,
        },
        body: JSON.stringify(body),
        signal: reqAbort.signal,
      });

      const rawText = await res.text();
      if (!res.ok) {
        const safeBody = sanitizeAntigravityDiagnostic(
          rawText.slice(0, 400),
          endpoint.csrfToken,
        );
        throw new Error(
          `ConversationService/${method} failed with HTTP ${res.status}${safeBody ? `: ${safeBody}` : ''}`,
        );
      }

      if (!rawText.trim()) {
        return {} as TResponse;
      }
      return JSON.parse(rawText) as TResponse;
    } catch (err) {
      const rawMsg = err instanceof Error ? err.message : String(err);
      throw new Error(sanitizeAntigravityDiagnostic(rawMsg, endpoint.csrfToken));
    } finally {
      clearTimeout(timer);
      signal?.removeEventListener('abort', onOuterAbort);
    }
  }

  private async probeConnectServer(
    endpoint: AntigravityConnectEndpoint,
  ): Promise<{ ok: boolean; error?: string }> {
    try {
      await this.callConversationService(endpoint, 'ListConversations', {
        pageSize: 1,
        includeArchived: false,
      });
      return { ok: true };
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      return {
        ok: false,
        error: sanitizeAntigravityDiagnostic(msg, endpoint.csrfToken),
      };
    }
  }

  private async probeAgyCli(
    extraEnv?: Record<string, string>,
  ): Promise<{ ok: boolean; version?: string; error?: string }> {
    const agyCmd = this.opts.agyCommand ?? 'agy';
    const mergedEnv: NodeJS.ProcessEnv = {
      ...(this.opts.env ?? process.env),
      ...extraEnv,
    };

    if (this.platform === 'win32') {
      const resolved = resolveWin32Executable(agyCmd, this.platform, {
        env: mergedEnv,
      });
      if (!resolved.found) {
        return {
          ok: false,
          error: `Antigravity CLI (${agyCmd}) not found on PATH`,
        };
      }
    }

    try {
      const res = await execSilent(agyCmd, ['--version'], {
        env: mergedEnv,
        timeoutMs: 6000,
        platform: this.platform,
      });
      if (res.exitCode === 0) {
        const ver = (res.stdout || res.stderr).trim().split(/\r?\n/)[0]?.trim();
        return { ok: true, version: ver || 'agy-cli' };
      }
      const errText = (res.stderr || res.stdout || `exit code ${res.exitCode}`).trim();
      return { ok: false, error: sanitizeAntigravityDiagnostic(errText) };
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      return { ok: false, error: sanitizeAntigravityDiagnostic(msg) };
    }
  }

  public async test(): Promise<AdapterTestResult> {
    const endpoint = this.resolveEndpoint();
    let connectError: string | undefined;

    if (endpoint) {
      const probe = await this.probeConnectServer(endpoint);
      if (probe.ok) {
        return {
          ok: true,
          version: 'connect-http-v1',
          details: {
            mode: 'connect-http',
            endpointConfigured: true,
            tags: this.buildTags(),
          },
        };
      }
      connectError = probe.error;
    }

    if (this.opts.enableCliFallback !== false) {
      const cliProbe = await this.probeAgyCli();
      if (cliProbe.ok) {
        return {
          ok: true,
          version: cliProbe.version ?? 'agy-cli',
          details: {
            mode: 'agy-cli',
            fallbackReason: connectError ?? 'connect-endpoint-unconfigured',
          },
        };
      }
      const combinedError = connectError
        ? `Connect HTTP unavailable (${connectError}); agy CLI fallback unavailable (${cliProbe.error ?? 'not found'})`
        : `Antigravity Language Server env not configured and agy CLI not found (${cliProbe.error ?? 'not found'})`;
      return {
        ok: false,
        error: sanitizeAntigravityDiagnostic(combinedError, endpoint?.csrfToken),
        errorKind: AdapterErrorKind.ADAPTER_NOT_FOUND,
      };
    }

    const errMsg =
      connectError ??
      'Antigravity Connect HTTP+JSON endpoint not configured (ANTIGRAVITY_LS_ADDRESS / ANTIGRAVITY_CSRF_TOKEN)';
    return {
      ok: false,
      error: sanitizeAntigravityDiagnostic(errMsg, endpoint?.csrfToken),
      errorKind: classifyAdapterError(errMsg),
    };
  }

  public execute(params: ExecuteParams): ExecuteHandle {
    const syntheticPid = this.nextSyntheticPid++;
    const runAbort = new AbortController();
    const record: ActiveExecutionRecord = {
      abortController: runAbort,
      taskId: params.env?.ORCH_TASK_ID,
      steeredNotes: [],
    };
    this.activeRuns.set(syntheticPid, record);

    const onCallerAbort = () => runAbort.abort(params.signal?.reason ?? new Error('Aborted'));
    if (params.signal) {
      if (params.signal.aborted) {
        onCallerAbort();
      } else {
        params.signal.addEventListener('abort', onCallerAbort, { once: true });
      }
    }

    const timeoutMs = params.config.timeout_ms;
    let timeoutTimer: NodeJS.Timeout | undefined;
    let timedOut = false;
    if (typeof timeoutMs === 'number' && timeoutMs > 0) {
      timeoutTimer = setTimeout(() => {
        timedOut = true;
        runAbort.abort(new Error(`Antigravity execution timed out after ${timeoutMs}ms`));
      }, timeoutMs);
    }

    const runGenerator = async function* (
      self: LumaAntigravityAdapter,
    ): AsyncGenerator<AgentEvent> {
      const scopePatterns = extractScopePatternsFromPrompt(params.prompt, params.env);
      const beforeSnapshot = snapshotWorkspaceFiles(params.workspace);
      const endpoint = self.resolveEndpoint(params.env);

      try {
        let useConnect = false;
        if (endpoint) {
          const probe = await self.probeConnectServer(endpoint);
          if (probe.ok) {
            useConnect = true;
          } else if (self.opts.enableCliFallback === false) {
            throw new Error(probe.error ?? 'Antigravity Connect HTTP probe failed');
          }
        } else if (self.opts.enableCliFallback === false) {
          throw new Error(
            'Antigravity Connect HTTP+JSON endpoint not configured and CLI fallback disabled',
          );
        }

        if (useConnect && endpoint) {
          record.mode = 'connect-http';
          record.endpoint = endpoint;
          self.lastMode = 'connect-http';
          yield* self.executeViaConnectHttp(
            endpoint,
            params,
            record,
            beforeSnapshot,
            scopePatterns,
          );
          return;
        }

        record.mode = 'agy-cli';
        self.lastMode = 'agy-cli';
        yield* self.executeViaAgyCli(
          params,
          record,
          beforeSnapshot,
          scopePatterns,
        );
      } catch (err) {
        if (timedOut) {
          const msg = `Antigravity execution timed out after ${timeoutMs}ms`;
          const timeoutErr = Object.assign(new Error(msg), {
            errorKind: AdapterErrorKind.TIMEOUT,
          });
          throw timeoutErr;
        }
        if (params.signal?.aborted || (runAbort.signal.aborted && !timedOut)) {
          return;
        }
        const rawMsg = err instanceof Error ? err.message : String(err);
        const safeMsg = sanitizeAntigravityDiagnostic(rawMsg, endpoint?.csrfToken);
        yield {
          type: 'error',
          timestamp: new Date().toISOString(),
          data: { message: safeMsg },
          errorKind: classifyAdapterError(safeMsg),
        };
        throw Object.assign(new Error(safeMsg), {
          errorKind: classifyAdapterError(safeMsg),
        });
      } finally {
        if (timeoutTimer) clearTimeout(timeoutTimer);
        params.signal?.removeEventListener('abort', onCallerAbort);
        if ((params.signal?.aborted || runAbort.signal.aborted) && !timedOut) {
          await self.archiveConnectRecordIfNeeded(record);
        }
        self.activeRuns.delete(syntheticPid);
      }
    };

    return {
      pid: syntheticPid,
      events: runGenerator(this),
    };
  }

  private buildScopedPrompt(params: ExecuteParams, scopePatterns: readonly string[]): string {
    const sys = (params.systemPrompt ?? params.config.system_prompt ?? '').trim();
    const headerLines = [
      `Workspace Root: ${params.workspace}`,
      ...(scopePatterns.length ? [`Allowed Scope: ${scopePatterns.join(', ')}`] : []),
    ];
    const parts = [headerLines.join('\n')];
    if (sys) parts.push(sys);
    parts.push(params.prompt);
    return parts.join('\n\n');
  }

  private async *executeViaConnectHttp(
    endpoint: AntigravityConnectEndpoint,
    params: ExecuteParams,
    record: ActiveExecutionRecord,
    beforeSnapshot: ReadonlyMap<string, FileSnapshotEntry>,
    scopePatterns: readonly string[],
  ): AsyncGenerator<AgentEvent> {
    const signal = record.abortController.signal;
    const tags = this.buildTags();
    const title = deriveConversationTitle(params.prompt);
    const fullPrompt = this.buildScopedPrompt(params, scopePatterns);
    const model = (params.config.model ?? this.opts.defaultModel ?? '').trim();

    const createPayload: Record<string, unknown> = {
      title,
      tags,
      prompt: [{ text: fullPrompt }],
    };
    if (endpoint.projectId) {
      createPayload.projectId = endpoint.projectId;
      if (endpoint.environmentId) {
        createPayload.environmentId = endpoint.environmentId;
      }
    }
    if (model) {
      createPayload.model = model;
    }

    const createRes = await this.callConversationService(
      endpoint,
      'CreateConversation',
      createPayload,
      signal,
    );
    let conversation = unwrapConversationResponse(createRes);
    const conversationId = conversation.id;
    record.conversationId = conversationId;
    this.lastConversationId = conversationId;

    yield {
      type: 'output',
      timestamp: new Date().toISOString(),
      data: {
        text: `Started Antigravity conversation ${conversationId} (tags: ${tags.join(', ')})`,
      },
    };

    const initialSettleMs = this.opts.initialSettleMs ?? 80;
    const pollIntervalMs = Math.max(15, this.opts.pollIntervalMs ?? 400);

    await sleepWithAbort(initialSettleMs, signal);

    for (;;) {
      const getRes = await this.callConversationService(
        endpoint,
        'GetConversation',
        { conversationId },
        signal,
      );
      conversation = unwrapConversationResponse(getRes);
      const runState = conversation.state?.runState ?? 'RUN_STATE_IDLE';

      if (runState === 'RUN_STATE_IDLE') {
        break;
      }

      await sleepWithAbort(pollIntervalMs, signal);
    }

    const afterSnapshot = snapshotWorkspaceFiles(params.workspace);
    const filesChanged = diffWorkspaceSnapshots(
      beforeSnapshot,
      afterSnapshot,
      scopePatterns,
    );

    const rawSummary =
      conversation.state?.summary?.trim() ||
      conversation.annotations?.title?.trim() ||
      `Antigravity conversation ${conversationId} completed (${filesChanged.length} file(s) changed)`;
    const safeSummary = sanitizeAntigravityDiagnostic(rawSummary, endpoint.csrfToken);

    const proof: TaskProof = {
      files_changed: filesChanged,
      agent_summary: safeSummary,
    };
    this.lastProof = proof;
    this.proofsByConversationId.set(conversationId, proof);

    if (filesChanged.length > 0) {
      yield {
        type: 'file_change',
        timestamp: new Date().toISOString(),
        data: { paths: filesChanged },
      };
    }

    yield {
      type: 'output',
      timestamp: new Date().toISOString(),
      data: { text: safeSummary },
    };

    yield {
      type: 'done',
      timestamp: new Date().toISOString(),
      data: {
        result: safeSummary,
        conversationId,
        mode: 'connect-http',
        proof,
      },
    };
  }

  private async *executeViaAgyCli(
    params: ExecuteParams,
    record: ActiveExecutionRecord,
    beforeSnapshot: ReadonlyMap<string, FileSnapshotEntry>,
    scopePatterns: readonly string[],
  ): AsyncGenerator<AgentEvent> {
    const signal = record.abortController.signal;
    const agyCmd = this.opts.agyCommand ?? 'agy';
    const fullPrompt = this.buildScopedPrompt(params, scopePatterns);
    const args = ['-p', fullPrompt, '--dangerously-skip-permissions'];
    const model = (params.config.model ?? this.opts.defaultModel ?? '').trim();
    if (model) {
      args.push('--model', model);
    }

    const mergedEnv = buildSilentSpawnEnv({
      ...(this.opts.env ?? process.env),
      ...params.env,
    });

    const child = spawnSilent(agyCmd, args, {
      cwd: params.workspace,
      env: mergedEnv,
      stdio: ['ignore', 'pipe', 'pipe'],
      signal,
      platform: this.platform,
    });
    record.childPid = child.pid;

    const outputLines: string[] = [];
    const stderrChunks: string[] = [];
    let stdoutBuf = '';
    const lineQueue: string[] = [];
    let wakeReader: (() => void) | null = null;
    let closed = false;
    let exitCode: number | null = null;
    let spawnErr: Error | null = null;

    const notify = () => {
      const fn = wakeReader;
      wakeReader = null;
      fn?.();
    };

    child.stdout?.on('data', (chunk: Buffer | string) => {
      stdoutBuf += Buffer.isBuffer(chunk) ? chunk.toString('utf8') : chunk;
      const { lines, rest } = readLinesFromChunkBuffer(stdoutBuf, false);
      stdoutBuf = rest;
      for (const line of lines) {
        const clean = sanitizeAntigravityDiagnostic(line);
        outputLines.push(clean);
        lineQueue.push(clean);
      }
      if (lines.length > 0) notify();
    });

    child.stderr?.on('data', (chunk: Buffer | string) => {
      stderrChunks.push(Buffer.isBuffer(chunk) ? chunk.toString('utf8') : chunk);
    });

    child.once('error', (err) => {
      spawnErr = err;
      closed = true;
      notify();
    });

    child.once('close', (code) => {
      if (stdoutBuf.length > 0) {
        const { lines } = readLinesFromChunkBuffer(stdoutBuf, true);
        stdoutBuf = '';
        for (const line of lines) {
          const clean = sanitizeAntigravityDiagnostic(line);
          outputLines.push(clean);
          lineQueue.push(clean);
        }
      }
      exitCode = code;
      closed = true;
      notify();
    });

    while (!closed || lineQueue.length > 0) {
      if (signal.aborted) break;
      while (lineQueue.length > 0) {
        const line = lineQueue.shift()!;
        yield {
          type: 'output',
          timestamp: new Date().toISOString(),
          data: { text: line },
        };
      }
      if (!closed && lineQueue.length === 0) {
        await new Promise<void>((resolve) => {
          wakeReader = resolve;
        });
      }
    }

    if (signal.aborted) {
      return;
    }

    if (spawnErr) {
      throw spawnErr;
    }

    if (exitCode !== 0 && exitCode !== null) {
      const stderrText = sanitizeAntigravityDiagnostic(stderrChunks.join('').trim());
      throw new Error(
        `Antigravity CLI (${agyCmd}) exited with code ${exitCode}${stderrText ? `: ${stderrText.slice(0, 300)}` : ''}`,
      );
    }

    const afterSnapshot = snapshotWorkspaceFiles(params.workspace);
    const filesChanged = diffWorkspaceSnapshots(
      beforeSnapshot,
      afterSnapshot,
      scopePatterns,
    );

    const summary =
      outputLines.join('\n').trim() ||
      `Antigravity CLI completed (${filesChanged.length} file(s) changed)`;
    const proof: TaskProof = {
      files_changed: filesChanged,
      agent_summary: summary,
    };
    this.lastProof = proof;

    if (filesChanged.length > 0) {
      yield {
        type: 'file_change',
        timestamp: new Date().toISOString(),
        data: { paths: filesChanged },
      };
    }

    yield {
      type: 'done',
      timestamp: new Date().toISOString(),
      data: {
        result: summary,
        mode: 'agy-cli',
        proof,
      },
    };
  }

  /**
   * Records a mid-flight voice steering note against an active Connect conversation
   * (updating conversation annotations best-effort when running in Connect HTTP+JSON mode).
   */
  public async steerActiveTask(
    taskId: string,
    instruction: string,
  ): Promise<boolean> {
    let matched: ActiveExecutionRecord | undefined;
    for (const rec of this.activeRuns.values()) {
      if (rec.taskId === taskId) {
        matched = rec;
        break;
      }
    }
    if (!matched) return false;

    matched.steeredNotes.push(instruction);
    if (
      matched.mode === 'connect-http' &&
      matched.endpoint &&
      matched.conversationId
    ) {
      try {
        await this.callConversationService(
          matched.endpoint,
          'UpdateConversation',
          {
            conversationId: matched.conversationId,
            annotations: {
              tags: [...this.buildTags(), 'luma-steered'],
            },
          },
        );
      } catch {
        // Best-effort metadata update.
      }
    }
    return true;
  }

  private async archiveConnectRecordIfNeeded(
    active: ActiveExecutionRecord,
  ): Promise<void> {
    if (
      active.archived ||
      active.mode !== 'connect-http' ||
      !active.endpoint ||
      !active.conversationId ||
      this.opts.archiveOnCancel === false
    ) {
      return;
    }
    active.archived = true;
    try {
      await this.callConversationService(
        active.endpoint,
        'UpdateConversation',
        {
          conversationId: active.conversationId,
          annotations: { archived: true },
        },
      );
    } catch {
      // Best-effort archive on cancellation.
    }
  }

  public async stop(pid: number): Promise<void> {
    const active = this.activeRuns.get(pid);
    if (!active) {
      return;
    }

    active.abortController.abort(new Error('Stopped by orchestrator'));

    if (active.childPid) {
      await killProcessTree(active.childPid, this.platform);
    }

    await this.archiveConnectRecordIfNeeded(active);
  }
}
