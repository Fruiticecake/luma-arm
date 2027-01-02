import {
  execFile,
  execFileSync,
  spawn,
  type ChildProcess,
  type SpawnOptions,
} from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import type { Container } from '@oxgeneral/orch';

export type OrchProcessManager = Container['processManager'];
export type OrchSpawnResult = ReturnType<OrchProcessManager['spawn']>;

export interface Win32ExecResolution {
  command: string;
  found: boolean;
  viaWhere: boolean;
}

export type Win32SpawnResolutionMode =
  | 'posix'
  | 'direct-exe'
  | 'node-shim'
  | 'cmd-verbatim';

export interface Win32SpawnSpec {
  command: string;
  args: string[];
  windowsVerbatimArguments: boolean;
  resolutionMode: Win32SpawnResolutionMode;
  resolvedPath: string;
  scriptPath?: string;
}

export class Win32UnsafeBatchArgError extends Error {
  constructor(message: string) {
    super(message);
    this.name = 'Win32UnsafeBatchArgError';
  }
}

export interface ResolveExecutableOptions {
  env?: NodeJS.ProcessEnv;
  cwd?: string;
  skipWhereFallback?: boolean;
}

export interface ResolveWin32SpawnOptions extends ResolveExecutableOptions {
  platform?: NodeJS.Platform;
  nodeExecutable?: string;
  comspec?: string;
}

export interface ExecSilentOptions {
  cwd?: string;
  env?: NodeJS.ProcessEnv;
  timeoutMs?: number;
  maxBufferBytes?: number;
  signal?: AbortSignal;
  platform?: NodeJS.Platform;
}

export interface ExecSilentResult {
  stdout: string;
  stderr: string;
  exitCode: number;
}

const DEFAULT_WIN32_EXTS = ['.exe', '.cmd', '.bat', '.com'] as const;

/**
 * Builds a silent-night compliant environment dictionary for spawned child processes:
 * enforces LUMA_SILENT_NIGHT=1 and suppresses terminal bells/ANSI TUI popups.
 */
export function buildSilentSpawnEnv(env?: NodeJS.ProcessEnv): NodeJS.ProcessEnv {
  const merged: NodeJS.ProcessEnv = {
    ...process.env,
    ...env,
  };
  if (!merged.LUMA_SILENT_NIGHT) {
    merged.LUMA_SILENT_NIGHT = '1';
  }
  if (!merged.NO_COLOR) {
    merged.NO_COLOR = '1';
  }
  if (!merged.TERM) {
    merged.TERM = 'dumb';
  }
  return merged;
}

/**
 * Enforces mandatory Windows silent-night spawn flags (`windowsHide: true`,
 * `detached: false` on win32 to prevent console creation, and `shell: false`).
 */
export function enforceSilentSpawnOptions<T extends SpawnOptions>(
  options?: T,
  platform: NodeJS.Platform = process.platform,
): T & { windowsHide: true; shell: false } {
  const base = { ...(options ?? {}) } as T & { windowsHide: true; shell: false };
  base.windowsHide = true;
  base.shell = false;
  base.env = buildSilentSpawnEnv(options?.env);
  if (platform === 'win32' && base.detached === true) {
    base.detached = false;
  }
  return base;
}

function splitSearchPath(rawPath: string | undefined, platform: NodeJS.Platform): string[] {
  if (!rawPath) return [];
  if (platform !== 'win32') {
    return rawPath.split(path.delimiter).map((p) => p.trim()).filter(Boolean);
  }
  const entries: string[] = [];
  for (const part of rawPath.split(';')) {
    const trimmed = part.trim().replace(/^"+|"+$/g, '');
    if (!trimmed) continue;
    // Allow cross-platform POSIX colon-delimited PATH strings during Linux CI win32 unit tests
    if (!/^[A-Za-z]:[\\/]/.test(trimmed) && trimmed.includes(':')) {
      for (const sub of trimmed.split(':')) {
        const cleanSub = sub.trim();
        if (cleanSub) entries.push(cleanSub);
      }
    } else {
      entries.push(trimmed);
    }
  }
  return entries;
}

function getWin32Extensions(env?: NodeJS.ProcessEnv): string[] {
  const raw = env?.PATHEXT ?? env?.Pathext ?? process.env.PATHEXT;
  if (!raw) return [...DEFAULT_WIN32_EXTS];
  const parsed = raw
    .split(';')
    .map((e) => e.trim().toLowerCase())
    .filter((e) => e.startsWith('.'));
  const ordered: string[] = [];
  for (const pref of DEFAULT_WIN32_EXTS) {
    if (parsed.includes(pref) || pref === '.exe' || pref === '.cmd' || pref === '.bat') {
      ordered.push(pref);
    }
  }
  for (const ext of parsed) {
    if (!ordered.includes(ext)) ordered.push(ext);
  }
  return ordered;
}

function isFileSync(candidate: string): boolean {
  try {
    return fs.statSync(candidate).isFile();
  } catch {
    return false;
  }
}

function probeCandidateWithExts(baseCandidate: string, exts: readonly string[]): string | null {
  const hasKnownExt = exts.some((ext) => baseCandidate.toLowerCase().endsWith(ext));
  if (hasKnownExt && isFileSync(baseCandidate)) {
    return baseCandidate;
  }
  for (const ext of exts) {
    const withExt = baseCandidate + ext;
    if (isFileSync(withExt)) {
      return withExt;
    }
  }
  if (!hasKnownExt && isFileSync(baseCandidate)) {
    return baseCandidate;
  }
  return null;
}

/**
 * Resolves CLI agent binaries on Windows so commands like "claude", "codex", or "agy"
 * resolve to their ".exe" / ".cmd" / ".bat" entrypoints without ENOENT/EINVAL.
 */
export function resolveWin32Executable(
  cmd: string,
  platform: NodeJS.Platform = process.platform,
  opts: ResolveExecutableOptions = {},
): Win32ExecResolution {
  const trimmed = cmd.trim();
  if (!trimmed) {
    return { command: trimmed, found: false, viaWhere: false };
  }
  if (platform !== 'win32') {
    return { command: trimmed, found: true, viaWhere: false };
  }

  const env = opts.env ?? process.env;
  const exts = getWin32Extensions(env);
  const isAbs = path.isAbsolute(trimmed) || path.win32.isAbsolute(trimmed);
  const hasSep = trimmed.includes('\\') || trimmed.includes('/');

  if (isAbs || hasSep) {
    const base = isAbs
      ? trimmed
      : path.resolve(opts.cwd ?? process.cwd(), trimmed);
    const hit = probeCandidateWithExts(base, exts);
    if (hit) {
      return { command: hit, found: true, viaWhere: false };
    }
    return { command: trimmed, found: false, viaWhere: false };
  }

  const pathVar = env.PATH ?? env.Path ?? process.env.PATH ?? process.env.Path;
  const dirs = splitSearchPath(pathVar, platform);
  if (opts.cwd) {
    dirs.unshift(opts.cwd);
  }

  for (const dir of dirs) {
    const hit = probeCandidateWithExts(path.join(dir, trimmed), exts);
    if (hit) {
      return { command: hit, found: true, viaWhere: false };
    }
  }

  if (!opts.skipWhereFallback && process.platform === 'win32') {
    try {
      const out = execFileSync('where.exe', [trimmed], {
        encoding: 'utf8',
        stdio: ['ignore', 'pipe', 'ignore'],
        windowsHide: true,
        env: buildSilentSpawnEnv(env),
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
      // Fallback below if where.exe cannot locate it.
    }
  }

  const fallback = /\.(cmd|exe|bat|com)$/i.test(trimmed) ? trimmed : `${trimmed}.cmd`;
  return { command: fallback, found: false, viaWhere: false };
}

/**
 * Inspects a Windows `.cmd` / `.bat` shim (such as npm/pnpm/yarn `claude.cmd`, `codex.cmd`, `agy.cmd`)
 * and extracts its underlying Node.js `.js` / `.mjs` / `.cjs` entrypoint when present so we can
 * spawn `node.exe` directly without invoking `cmd.exe`.
 */
export function tryUnwrapNodeCmdShim(
  cmdFilePath: string,
  opts: { nodeExecutable?: string } = {},
): { nodeExecutable: string; scriptPath: string } | null {
  if (!/\.(cmd|bat)$/i.test(cmdFilePath) || !isFileSync(cmdFilePath)) {
    return null;
  }

  let content: string;
  try {
    content = fs.readFileSync(cmdFilePath, 'utf8').slice(0, 16384);
  } catch {
    return null;
  }

  const shimDir = path.dirname(cmdFilePath);

  // Match standard npm/pnpm/yarn or custom Node shims referencing %dp0% / %~dp0 -> *.{js,mjs,cjs}
  const patterns: RegExp[] = [
    /"(?:%dp0%|%~dp0)[\\/]?([^"\r\n]+?\.(?:m|c)?js)"\s+%\*/i,
    /(?:node(?:\.exe)?|"%_prog%"|"%dp0%[\\/]?node\.exe"|"%~dp0[\\/]?node\.exe")\s+"([^"\r\n]+?\.(?:m|c)?js)"\s+%\*/i,
  ];

  for (const re of patterns) {
    const match = re.exec(content);
    if (!match?.[1]) continue;
    let rawRel = match[1]
      .replace(/^%dp0%[\\/]?/i, '')
      .replace(/^%~dp0[\\/]?/i, '');
    rawRel = rawRel.replaceAll('\\', path.sep).replaceAll('/', path.sep);

    const candidateScript = path.isAbsolute(rawRel)
      ? rawRel
      : path.resolve(shimDir, rawRel);

    if (isFileSync(candidateScript)) {
      const localNodeExe = path.join(shimDir, 'node.exe');
      const nodeExecutable =
        opts.nodeExecutable ??
        (isFileSync(localNodeExe) ? localNodeExe : process.execPath);
      return { nodeExecutable, scriptPath: candidateScript };
    }
  }

  return null;
}

function escapeForMsvcrtArgv(arg: string): string {
  let s = arg.replace(/(\\*)"/g, '$1$1\\"');
  s = s.replace(/(\\*)$/, '$1$1');
  return `"${s}"`;
}

/**
 * Escapes an argument for `cmd.exe /V:OFF /d /s /c` with `windowsVerbatimArguments: true`
 * (mitigating CVE-2024-27980 / BatBadBut metacharacter & env-expansion injection).
 */
export function escapeWin32CmdArg(arg: string): string {
  if (/[\0\r\n]/.test(arg)) {
    throw new Win32UnsafeBatchArgError(
      'Unsafe NUL or CR/LF newline in Win32 batch argument; literal newlines cannot be safely passed to cmd.exe',
    );
  }
  const msvcrtQuoted = escapeForMsvcrtArgv(arg);
  return msvcrtQuoted.replace(/[()%!^"<>&|]/g, '^$&');
}

/**
 * Quotes a `.cmd` / `.bat` executable path token for `cmd.exe /V:OFF /d /s /c`.
 */
export function quoteWin32BatchCommandPath(cmdPath: string): string {
  if (/[\0\r\n"]/.test(cmdPath)) {
    throw new Win32UnsafeBatchArgError(
      `Unsafe characters in Win32 batch command path: ${cmdPath}`,
    );
  }
  const safePath = cmdPath.replace(/%/g, '^%');
  return `"${safePath}"`;
}

/**
 * Resolves a command + argument vector into a safe, shell-injection-free spawn specification
 * that avoids Node 20+/22+/24+ `ENOENT` and `EINVAL` errors on `.cmd`/`.bat` shims.
 */
export function resolveWin32SpawnSpec(
  command: string,
  args: readonly string[] = [],
  opts: ResolveWin32SpawnOptions = {},
): Win32SpawnSpec {
  const platform = opts.platform ?? process.platform;
  if (platform !== 'win32') {
    return {
      command,
      args: [...args],
      windowsVerbatimArguments: false,
      resolutionMode: 'posix',
      resolvedPath: command,
    };
  }

  const resolved = resolveWin32Executable(command, platform, {
    env: opts.env,
    cwd: opts.cwd,
  });
  const target = resolved.command;

  if (/\.(cmd|bat)$/i.test(target)) {
    const unwrapped = tryUnwrapNodeCmdShim(target, {
      nodeExecutable: opts.nodeExecutable,
    });
    if (unwrapped) {
      return {
        command: unwrapped.nodeExecutable,
        args: [unwrapped.scriptPath, ...args],
        windowsVerbatimArguments: false,
        resolutionMode: 'node-shim',
        resolvedPath: target,
        scriptPath: unwrapped.scriptPath,
      };
    }

    const comspec =
      opts.comspec ??
      opts.env?.ComSpec ??
      process.env.ComSpec ??
      'C:\\Windows\\System32\\cmd.exe';
    const cmdToken = quoteWin32BatchCommandPath(target);
    const argTokens = args.map((a) => escapeWin32CmdArg(String(a)));
    const innerCommand = [cmdToken, ...argTokens].join(' ');
    return {
      command: comspec,
      args: ['/V:OFF', '/d', '/s', '/c', `"${innerCommand}"`],
      windowsVerbatimArguments: true,
      resolutionMode: 'cmd-verbatim',
      resolvedPath: target,
    };
  }

  return {
    command: target,
    args: [...args],
    windowsVerbatimArguments: false,
    resolutionMode: 'direct-exe',
    resolvedPath: target,
  };
}

/**
 * Terminates a spawned subprocess and its descendants safely.
 * On Windows, calls `taskkill /PID <pid> /T /F` with `windowsHide: true` to avoid orphaned CLI trees.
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
        { windowsHide: true, env: buildSilentSpawnEnv() },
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
 * Spawns a child process silently (`windowsHide: true`, `LUMA_SILENT_NIGHT=1`),
 * automatically resolving `.cmd`/`.bat` shims on Windows and wiring `AbortSignal`
 * to full process-tree cleanup.
 */
export function spawnSilent(
  command: string,
  args: readonly string[] = [],
  options?: SpawnOptions & { platform?: NodeJS.Platform; nodeExecutable?: string; comspec?: string },
): ChildProcess {
  const platform = options?.platform ?? process.platform;
  const cwdStr =
    typeof options?.cwd === 'string'
      ? options.cwd
      : options?.cwd instanceof URL
        ? options.cwd.pathname
        : undefined;

  const spec = resolveWin32SpawnSpec(command, args, {
    platform,
    env: options?.env,
    cwd: cwdStr,
    nodeExecutable: options?.nodeExecutable,
    comspec: options?.comspec,
  });

  const {
    platform: _ignoredPlatform,
    nodeExecutable: _ignoredNode,
    comspec: _ignoredComspec,
    signal,
    ...rawSpawnOpts
  } = options ?? {};

  const safeOpts = enforceSilentSpawnOptions(rawSpawnOpts, platform);
  if (spec.windowsVerbatimArguments) {
    safeOpts.windowsVerbatimArguments = true;
  }

  // On win32 we attach our own AbortSignal handler so `taskkill /T /F` cleans up the entire tree
  // rather than leaving grandchild processes orphaned behind a wrapper process.
  const passSignalToNode = platform !== 'win32' ? signal : undefined;
  const child = spawn(spec.command, spec.args, {
    ...safeOpts,
    ...(passSignalToNode ? { signal: passSignalToNode } : {}),
  });

  if (platform === 'win32' && signal) {
    const onAbort = () => {
      if (child.pid) {
        void killProcessTree(child.pid, platform);
      } else {
        try {
          child.kill();
        } catch {
          // Ignore already exited child.
        }
      }
    };
    if (signal.aborted) {
      onAbort();
    } else {
      signal.addEventListener('abort', onAbort, { once: true });
      child.once('close', () => {
        signal.removeEventListener('abort', onAbort);
      });
    }
  }

  return child;
}

/**
 * Executes a CLI command silently (`windowsHide: true`, `LUMA_SILENT_NIGHT=1`) and captures
 * bounded stdout/stderr, cleaning up the entire process tree on timeout or `AbortSignal`.
 */
export async function execSilent(
  command: string,
  args: readonly string[] = [],
  options: ExecSilentOptions = {},
): Promise<ExecSilentResult> {
  const platform = options.platform ?? process.platform;
  const maxBufferBytes = options.maxBufferBytes ?? 2 * 1024 * 1024;
  const abortController = new AbortController();

  let timedOut = false;
  let timer: NodeJS.Timeout | undefined;
  if (options.timeoutMs && options.timeoutMs > 0) {
    timer = setTimeout(() => {
      timedOut = true;
      abortController.abort(new Error(`Command timed out after ${options.timeoutMs}ms`));
    }, options.timeoutMs);
  }

  const forwardAbort = () => abortController.abort(options.signal?.reason);
  if (options.signal) {
    if (options.signal.aborted) {
      forwardAbort();
    } else {
      options.signal.addEventListener('abort', forwardAbort, { once: true });
    }
  }

  try {
    return await new Promise<ExecSilentResult>((resolve, reject) => {
      let child: ChildProcess;
      try {
        child = spawnSilent(command, args, {
          cwd: options.cwd,
          env: options.env,
          stdio: ['ignore', 'pipe', 'pipe'],
          signal: abortController.signal,
          platform,
        });
      } catch (err) {
        reject(err);
        return;
      }

      const stdoutChunks: Buffer[] = [];
      const stderrChunks: Buffer[] = [];
      let stdoutBytes = 0;
      let stderrBytes = 0;

      child.stdout?.on('data', (chunk: Buffer | string) => {
        const buf = Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk, 'utf8');
        if (stdoutBytes < maxBufferBytes) {
          const slice = buf.subarray(0, maxBufferBytes - stdoutBytes);
          stdoutChunks.push(slice);
          stdoutBytes += slice.byteLength;
        }
      });

      child.stderr?.on('data', (chunk: Buffer | string) => {
        const buf = Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk, 'utf8');
        if (stderrBytes < maxBufferBytes) {
          const slice = buf.subarray(0, maxBufferBytes - stderrBytes);
          stderrChunks.push(slice);
          stderrBytes += slice.byteLength;
        }
      });

      child.once('error', (err) => {
        reject(err);
      });

      child.once('close', (code) => {
        if (timedOut) {
          reject(new Error(`Command "${command}" timed out after ${options.timeoutMs}ms`));
          return;
        }
        if (options.signal?.aborted) {
          reject(new Error(`Command "${command}" aborted`));
          return;
        }
        resolve({
          stdout: Buffer.concat(stdoutChunks).toString('utf8'),
          stderr: Buffer.concat(stderrChunks).toString('utf8'),
          exitCode: code ?? 1,
        });
      });
    });
  } finally {
    if (timer) clearTimeout(timer);
    options.signal?.removeEventListener('abort', forwardAbort);
  }
}

/**
 * Wraps `@oxgeneral/orch`'s `container.processManager` in-place so EVERY adapter
 * (`ClaudeAdapter`, `CodexAdapter`, `AntigravityAdapter`, etc.) and `WorkspaceManager`
 * git subprocess enforces `windowsHide: true`, `LUMA_SILENT_NIGHT=1`, safe `.cmd`
 * resolution, and `taskkill /T /F` tree cleanup on Windows.
 */
export function wrapProcessManagerForWin32(
  processManager: OrchProcessManager,
  platform: NodeJS.Platform = process.platform,
): OrchProcessManager {
  const pmRecord = processManager as OrchProcessManager & {
    __lumaSilentWrapped?: boolean;
  };
  if (pmRecord.__lumaSilentWrapped) {
    return processManager;
  }

  const origKill = processManager.kill.bind(processManager);
  const origKillWithGrace = processManager.killWithGrace.bind(processManager);

  processManager.spawn = (
    command: string,
    args: string[],
    options?: SpawnOptions,
  ): OrchSpawnResult => {
    const child = spawnSilent(command, args, {
      stdio: ['ignore', 'pipe', 'pipe'],
      ...(platform !== 'win32' ? { detached: true } : { detached: false }),
      ...options,
      platform,
    });
    if (!child.pid) {
      throw new Error(`Failed to spawn process: ${command}`);
    }
    child.unref();
    return {
      process: child,
      pid: child.pid,
    };
  };

  if (platform === 'win32') {
    processManager.kill = (pid: number, _signal?: NodeJS.Signals): void => {
      void killProcessTree(pid, platform);
    };

    processManager.killWithGrace = async (
      pid: number,
      _graceMs = 3000,
    ): Promise<void> => {
      if (!processManager.isAlive(pid)) return;
      await killProcessTree(pid, platform);
    };
  } else {
    processManager.kill = origKill;
    processManager.killWithGrace = origKillWithGrace;
  }

  pmRecord.__lumaSilentWrapped = true;
  return processManager;
}
