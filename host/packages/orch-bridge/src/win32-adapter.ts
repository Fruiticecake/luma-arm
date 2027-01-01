import { execFile, execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import type {
  AdapterTestResult,
  AgentEvent,
  ExecuteParams,
  IAgentAdapter,
} from '@oxgeneral/orch';

type ExecuteHandle = ReturnType<IAgentAdapter['execute']>;

export interface Win32ExecResolution {
  command: string;
  found: boolean;
  viaWhere: boolean;
}

/**
 * Resolves CLI agent binaries on Windows so commands like "claude" or "codex"
 * resolve to their ".cmd" / ".exe" entrypoints instead of failing with ENOENT/EINVAL.
 */
export function resolveWin32Executable(
  cmd: string,
  platform: NodeJS.Platform = process.platform,
): Win32ExecResolution {
  const trimmed = cmd.trim();
  if (!trimmed) {
    return { command: trimmed, found: false, viaWhere: false };
  }
  if (platform !== 'win32') {
    return { command: trimmed, found: true, viaWhere: false };
  }

  if (path.isAbsolute(trimmed)) {
    if (fs.existsSync(trimmed)) {
      return { command: trimmed, found: true, viaWhere: false };
    }
    for (const ext of ['.cmd', '.exe', '.bat']) {
      if (fs.existsSync(trimmed + ext)) {
        return { command: trimmed + ext, found: true, viaWhere: false };
      }
    }
    return { command: trimmed, found: false, viaWhere: false };
  }

  try {
    const out = execFileSync('where.exe', [trimmed], {
      encoding: 'utf8',
      stdio: ['ignore', 'pipe', 'ignore'],
    });
    const candidates = out
      .split(/\r?\n/)
      .map((line) => line.trim())
      .filter(Boolean);
    const preferred =
      candidates.find((c) => c.toLowerCase().endsWith('.exe')) ??
      candidates.find((c) => c.toLowerCase().endsWith('.cmd')) ??
      candidates.find((c) => c.toLowerCase().endsWith('.bat')) ??
      candidates[0];
    if (preferred) {
      return { command: preferred, found: true, viaWhere: true };
    }
  } catch {
    // Fallback to appending .cmd if where.exe cannot locate it.
  }

  const fallback = /\.(cmd|exe|bat)$/i.test(trimmed) ? trimmed : `${trimmed}.cmd`;
  return { command: fallback, found: false, viaWhere: false };
}

/**
 * Terminates a spawned subprocess and its descendants safely.
 * On Windows, calls `taskkill /PID <pid> /T /F` to avoid orphaned CLI trees.
 */
export async function killProcessTree(
  pid: number,
  platform: NodeJS.Platform = process.platform,
): Promise<void> {
  if (!Number.isInteger(pid) || pid <= 0) return;

  if (platform === 'win32') {
    await new Promise<void>((resolve) => {
      execFile(
        'taskkill',
        ['/PID', String(pid), '/T', '/F'],
        { windowsHide: true },
        () => resolve(),
      );
    });
    return;
  }

  try {
    process.kill(-pid, 'SIGTERM');
  } catch {
    try {
      process.kill(pid, 'SIGTERM');
    } catch {
      // Process already exited.
    }
  }
}

/**
 * Wraps an @oxgeneral/orch IAgentAdapter to apply Windows executable resolution
 * and reliable process-tree termination via `taskkill /T /F`.
 */
export class Win32AdapterWrapper implements IAgentAdapter {
  public readonly kind: string;
  private readonly inner: IAgentAdapter;
  private readonly platform: NodeJS.Platform;

  constructor(inner: IAgentAdapter, platform: NodeJS.Platform = process.platform) {
    this.inner = inner;
    this.kind = inner.kind;
    this.platform = platform;
  }

  public async test(): Promise<AdapterTestResult> {
    return this.inner.test();
  }

  public execute(params: ExecuteParams): ExecuteHandle {
    const command = params.config.command;
    const resolvedConfig =
      this.platform === 'win32' && command
        ? { ...params.config, command: resolveWin32Executable(command, this.platform).command }
        : params.config;

    return this.inner.execute({
      ...params,
      config: resolvedConfig,
    });
  }

  public async stop(pid: number): Promise<void> {
    if (this.platform === 'win32') {
      await killProcessTree(pid, this.platform);
      return;
    }
    await this.inner.stop(pid);
  }
}

export interface MockWorkerExecutionResult {
  summary: string;
  filesChanged?: string[];
  delayMs?: number;
  shouldFail?: boolean;
  errorMessage?: string;
}

export type MockWorkerExecutorFn = (params: ExecuteParams) => Promise<MockWorkerExecutionResult>;

/**
 * Deterministic offline adapter for unit tests and stage dry-runs.
 * Registers cleanly into @oxgeneral/orch's AdapterRegistry.
 */
export class MockWorkerExecutor implements IAgentAdapter {
  public readonly kind: string;
  private readonly handler: MockWorkerExecutorFn;
  private nextPid = 90000;
  public activeCount = 0;
  public maxConcurrentObserved = 0;
  public readonly invocations: Array<{
    startedAt: number;
    finishedAt?: number;
    prompt: string;
    workspace: string;
    scopeHint?: string;
  }> = [];

  constructor(handler: MockWorkerExecutorFn, kind = 'mock-worker') {
    this.kind = kind;
    this.handler = handler;
  }

  public async test(): Promise<AdapterTestResult> {
    return { ok: true, version: 'mock-1.0.0' };
  }

  public execute(params: ExecuteParams): ExecuteHandle {
    const pid = this.nextPid++;
    const handler = this.handler;
    const invocation = {
      startedAt: Date.now(),
      prompt: params.prompt,
      workspace: params.workspace,
    } as {
      startedAt: number;
      finishedAt?: number;
      prompt: string;
      workspace: string;
    };
    this.invocations.push(invocation);
    const onStart = () => {
      this.activeCount += 1;
      if (this.activeCount > this.maxConcurrentObserved) {
        this.maxConcurrentObserved = this.activeCount;
      }
    };
    const onFinish = () => {
      invocation.finishedAt = Date.now();
      this.activeCount = Math.max(0, this.activeCount - 1);
    };
    onStart();

    async function* generate(): AsyncGenerator<AgentEvent> {
      try {
        const result = await handler(params);
        if (result.delayMs && result.delayMs > 0) {
          await new Promise<void>((resolve, reject) => {
            const timer = setTimeout(resolve, result.delayMs);
            params.signal?.addEventListener(
              'abort',
              () => {
                clearTimeout(timer);
                reject(new Error('Aborted'));
              },
              { once: true },
            );
          });
        }

        if (result.shouldFail) {
          yield {
            type: 'error',
            timestamp: new Date().toISOString(),
            data: { message: result.errorMessage ?? 'Mock worker failed' },
          };
          return;
        }

        if (result.filesChanged?.length) {
          yield {
            type: 'file_change',
            timestamp: new Date().toISOString(),
            data: { paths: result.filesChanged },
          };
        }

        yield {
          type: 'output',
          timestamp: new Date().toISOString(),
          data: { text: result.summary },
        };

        yield {
          type: 'done',
          timestamp: new Date().toISOString(),
          data: { result: result.summary },
        };
      } finally {
        onFinish();
      }
    }

    return {
      pid,
      events: generate(),
    };
  }

  public async stop(_pid: number): Promise<void> {
    // AbortSignal cancels the in-flight generator delay cleanly.
  }
}
