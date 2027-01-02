import {
  classifyAdapterError,
  type AdapterTestResult,
  type AgentEvent,
  type ExecuteParams,
  type IAgentAdapter,
} from '@oxgeneral/orch';
import {
  execSilent,
  killProcessTree,
  resolveWin32Executable,
  type Win32ExecResolution,
} from './win32-silent-spawn.js';

export { killProcessTree, resolveWin32Executable, type Win32ExecResolution };

type ExecuteHandle = ReturnType<IAgentAdapter['execute']>;

const KNOWN_CLI_BINARIES: Readonly<Record<string, string>> = {
  claude: 'claude',
  codex: 'codex',
  cursor: 'agent',
  opencode: 'opencode',
  pi: 'pi',
  grok: 'grok',
  antigravity: 'agy',
};

/**
 * Wraps an @oxgeneral/orch IAgentAdapter to apply Windows silent executable resolution
 * (`windowsHide: true`, `.cmd` shim unwrapping) and reliable process-tree termination
 * via `taskkill /T /F`.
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
    const cliBinary = KNOWN_CLI_BINARIES[this.kind];
    if (this.platform === 'win32' && cliBinary) {
      try {
        const res = await execSilent(cliBinary, ['--version'], {
          timeoutMs: 8000,
          platform: this.platform,
        });
        if (res.exitCode === 0) {
          const firstLine = (res.stdout || res.stderr).trim().split(/\r?\n/)[0]?.trim();
          return {
            ok: true,
            version: firstLine || 'installed',
          };
        }
        const msg = (res.stderr || res.stdout || `${cliBinary} exited with code ${res.exitCode}`).trim();
        return {
          ok: false,
          error: msg,
          errorKind: classifyAdapterError(msg, res.exitCode),
        };
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        return {
          ok: false,
          error: msg,
          errorKind: classifyAdapterError(msg),
        };
      }
    }
    return this.inner.test();
  }

  public execute(params: ExecuteParams): ExecuteHandle {
    const command = params.config.command;
    const resolvedConfig =
      this.platform === 'win32' && command
        ? {
            ...params.config,
            command: resolveWin32Executable(command, this.platform, {
              env: params.env,
              cwd: params.workspace,
            }).command,
          }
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
