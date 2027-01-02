import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import {
  buildSilentSpawnEnv,
  enforceSilentSpawnOptions,
  escapeWin32CmdArg,
  execSilent,
  OrchBridge,
  resolveWin32Executable,
  resolveWin32SpawnSpec,
  spawnSilent,
  tryUnwrapNodeCmdShim,
  Win32UnsafeBatchArgError,
  wrapProcessManagerForWin32,
  type OrchProcessManager,
} from '@luma/orch-bridge';

const tempDirs: string[] = [];
function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

afterEach(() => {
  while (tempDirs.length) {
    const dir = tempDirs.pop()!;
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

describe('win32-silent-spawn (F07)', () => {
  it('always enforces windowsHide=true, shell=false, detached=false on win32, and LUMA_SILENT_NIGHT=1', () => {
    const opts = enforceSilentSpawnOptions(
      {
        windowsHide: false,
        shell: true,
        detached: true,
        env: { CUSTOM_KEY: 'hello' },
      },
      'win32',
    );
    expect(opts.windowsHide).toBe(true);
    expect(opts.shell).toBe(false);
    expect(opts.detached).toBe(false);
    expect(opts.env?.LUMA_SILENT_NIGHT).toBe('1');
    expect(opts.env?.NO_COLOR).toBe('1');
    expect(opts.env?.CUSTOM_KEY).toBe('hello');

    const env = buildSilentSpawnEnv({});
    expect(env.LUMA_SILENT_NIGHT).toBe('1');

    const fakePm: OrchProcessManager = {
      isAlive: () => false,
      kill: () => {},
      killWithGrace: async () => {},
      spawn: () => {
        throw new Error('original spawn should be replaced');
      },
    };
    const wrappedOnce = wrapProcessManagerForWin32(fakePm, 'win32');
    const wrappedSpy = wrappedOnce.spawn;
    const wrappedTwice = wrapProcessManagerForWin32(fakePm, 'win32');
    expect(wrappedTwice.spawn).toBe(wrappedSpy);
  });

  it('unwraps npm/pnpm style .cmd shims (claude.cmd / codex.cmd / agy.cmd) directly to node.exe + script.js', () => {
    const binDir = makeTempDir('luma-shim-');
    const pkgDir = path.join(binDir, 'node_modules', '@mock', 'claude-code');
    fs.mkdirSync(pkgDir, { recursive: true });
    const cliJs = path.join(pkgDir, 'cli.js');
    fs.writeFileSync(cliJs, 'console.log("mock claude 1.0.0");\n', 'utf8');

    const claudeCmd = path.join(binDir, 'claude.cmd');
    fs.writeFileSync(
      claudeCmd,
      [
        '@ECHO off',
        'GOTO start',
        ':find_dp0',
        'SET dp0=%~dp0',
        'EXIT /b',
        ':start',
        'SETLOCAL',
        'CALL :find_dp0',
        'IF EXIST "%dp0%\\node.exe" (',
        '  SET "_prog=%dp0%\\node.exe"',
        ') ELSE (',
        '  SET "_prog=node"',
        ')',
        'endLocal & goto #_undefined_# 2>NUL || title %COMSPEC% & "%_prog%"  "%dp0%\\node_modules\\@mock\\claude-code\\cli.js" %*',
      ].join('\r\n'),
      'utf8',
    );

    const unwrapped = tryUnwrapNodeCmdShim(claudeCmd, { nodeExecutable: process.execPath });
    expect(unwrapped).not.toBeNull();
    expect(unwrapped?.nodeExecutable).toBe(process.execPath);
    expect(unwrapped?.scriptPath).toBe(cliJs);

    const spec = resolveWin32SpawnSpec(
      'claude',
      ['--print', 'Line 1\nLine 2 & echo NOT_RUN | %PATH%'],
      {
        platform: 'win32',
        env: { PATH: binDir, PATHEXT: '.EXE;.CMD;.BAT' },
        nodeExecutable: process.execPath,
      },
    );
    expect(spec.resolutionMode).toBe('node-shim');
    expect(spec.command).toBe(process.execPath);
    expect(spec.args[0]).toBe(cliJs);
    expect(spec.args[1]).toBe('--print');
    expect(spec.args[2]).toContain('Line 1\nLine 2');
    expect(spec.windowsVerbatimArguments).toBe(false);
  });

  it('resolves non-Node .cmd/.bat scripts via hardened cmd.exe /V:OFF /d /s /c and blocks newline/NUL injection', () => {
    const binDir = makeTempDir('luma-bat-');
    const rawBat = path.join(binDir, 'agy.cmd');
    fs.writeFileSync(rawBat, '@echo off\r\necho agy-shim %*\r\n', 'utf8');

    const resolved = resolveWin32Executable('agy', 'win32', {
      env: { PATH: binDir, PATHEXT: '.EXE;.CMD;.BAT' },
      skipWhereFallback: true,
    });
    expect(resolved.found).toBe(true);
    expect(resolved.command).toBe(rawBat);

    const spec = resolveWin32SpawnSpec(
      'agy',
      ['-p', 'hello & whoami | %PATH% "quoted"'],
      {
        platform: 'win32',
        env: { PATH: binDir, PATHEXT: '.EXE;.CMD;.BAT' },
        comspec: 'C:\\Windows\\System32\\cmd.exe',
      },
    );
    expect(spec.resolutionMode).toBe('cmd-verbatim');
    expect(spec.windowsVerbatimArguments).toBe(true);
    expect(spec.args.slice(0, 4)).toEqual(['/V:OFF', '/d', '/s', '/c']);

    expect(() => escapeWin32CmdArg('safe\nwhoami')).toThrow(Win32UnsafeBatchArgError);
    expect(() => escapeWin32CmdArg('safe\rwhoami')).toThrow(Win32UnsafeBatchArgError);
    expect(() => escapeWin32CmdArg('safe\0whoami')).toThrow(Win32UnsafeBatchArgError);
  });

  it('executes .cmd shims and special-character arguments end-to-end without ENOENT/EINVAL or shell injection', async () => {
    const binDir = makeTempDir('luma-exec-');
    const pkgDir = path.join(binDir, 'node_modules', '@mock', 'codex');
    fs.mkdirSync(pkgDir, { recursive: true });
    const dumpJs = path.join(pkgDir, 'cli.js');
    fs.writeFileSync(
      dumpJs,
      [
        'console.log(JSON.stringify({',
        '  argv: process.argv.slice(2),',
        '  silentNight: process.env.LUMA_SILENT_NIGHT,',
        '}));',
      ].join('\n'),
      'utf8',
    );

    const codexCmd = path.join(binDir, 'codex.cmd');
    fs.writeFileSync(
      codexCmd,
      '@ECHO off\r\n"%_prog%"  "%dp0%\\node_modules\\@mock\\codex\\cli.js" %*\r\n',
      'utf8',
    );

    const trickyArgs = [
      'space in arg',
      'a&echo INJECTED',
      'b|echo PIPE',
      '%PATH%',
      'quote"inside"arg',
      'multiline\nprompt\nbody',
      'trail\\slash\\',
    ];

    const res = await execSilent('codex', trickyArgs, {
      platform: 'win32',
      env: { PATH: binDir, PATHEXT: '.EXE;.CMD;.BAT' },
      timeoutMs: 8000,
    });

    expect(res.exitCode).toBe(0);
    const parsed = JSON.parse(res.stdout.trim()) as {
      argv: string[];
      silentNight: string;
    };
    expect(parsed.argv).toEqual(trickyArgs);
    expect(parsed.silentNight).toBe('1');

    if (process.platform === 'win32') {
      // Also verify Tier-2 non-Node batch script execution on real Windows cmd.exe
      const rawDir = makeTempDir('luma-raw-bat-');
      const helperJs = path.join(rawDir, 'echo-json.mjs');
      const rawCmd = path.join(rawDir, 'tool with space.cmd');
      fs.writeFileSync(
        helperJs,
        'console.log(JSON.stringify(process.argv.slice(2)));\n',
        'utf8',
      );
      fs.writeFileSync(
        rawCmd,
        `@echo off\r\n"${process.execPath}" "${helperJs}" %*\r\n`,
        'utf8',
      );

      const singleLineTricky = trickyArgs.filter((a) => !a.includes('\n'));
      const batRes = await execSilent(rawCmd, singleLineTricky, {
        platform: 'win32',
        timeoutMs: 8000,
      });
      expect(batRes.exitCode).toBe(0);
      expect(JSON.parse(batRes.stdout.trim())).toEqual(singleLineTricky);
    }
  });

  it('aborts and cleans up running subprocess trees via AbortSignal', async () => {
    const controller = new AbortController();
    const child = spawnSilent(
      process.execPath,
      ['-e', 'setInterval(() => {}, 250); console.log("READY");'],
      {
        stdio: ['ignore', 'pipe', 'pipe'],
        signal: controller.signal,
      },
    );

    await new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error('Child never printed READY')), 5000);
      child.stdout?.on('data', (chunk: Buffer) => {
        if (chunk.toString('utf8').includes('READY')) {
          clearTimeout(timer);
          resolve();
        }
      });
    });

    const closedPromise = new Promise<number | null>((resolve) => {
      child.once('close', (code) => resolve(code));
    });

    controller.abort();
    await closedPromise;
    expect(child.exitCode !== 0 || child.signalCode !== null).toBe(true);
  });

  it('wraps container.processManager in OrchBridge so ClaudeAdapter runs a .cmd shim cleanly to review', async () => {
    const workspace = makeTempDir('luma-orch-cmd-e2e-');
    const binDir = makeTempDir('luma-claude-bin-');
    const pkgDir = path.join(binDir, 'node_modules', '@anthropic-ai', 'claude-code');
    fs.mkdirSync(pkgDir, { recursive: true });

    const fakeClaudeJs = path.join(pkgDir, 'cli.js');
    fs.writeFileSync(
      fakeClaudeJs,
      [
        'if (process.argv.includes("--version")) {',
        '  console.log("1.0.99-mock");',
        '  process.exit(0);',
        '}',
        'console.log(JSON.stringify({ type: "assistant", message: { text: "Updated target via silent shim" } }));',
        'console.log(JSON.stringify({ type: "result", result: "Completed silent .cmd task", usage: { input_tokens: 12, output_tokens: 8 } }));',
      ].join('\n'),
      'utf8',
    );

    const claudeCmd = path.join(binDir, 'claude.cmd');
    fs.writeFileSync(
      claudeCmd,
      '@ECHO off\r\n"%_prog%"  "%dp0%\\node_modules\\@anthropic-ai\\claude-code\\cli.js" %*\r\n',
      'utf8',
    );

    // Also place a POSIX executable shim when running on Linux CI so OrchBridge e2e passes cross-platform
    if (process.platform !== 'win32') {
      const claudePosix = path.join(binDir, 'claude');
      fs.writeFileSync(
        claudePosix,
        `#!/usr/bin/env sh\nexec "${process.execPath}" "${fakeClaudeJs}" "$@"\n`,
        { encoding: 'utf8', mode: 0o755 },
      );
    }

    const origPath = process.env.PATH ?? '';
    process.env.PATH = `${binDir}${path.delimiter}${origPath}`;

    const bridge = new OrchBridge({
      workspaceRoot: workspace,
      projectName: 'win32-claude-shim-test',
      defaultAdapter: 'claude',
      pollIntervalMs: 120,
      defaultWorkers: [{ name: 'claude-shim-worker', adapter: 'claude' }],
    });

    try {
      await bridge.init();
      const pm = bridge.getContainer().processManager as OrchProcessManager & {
        __lumaSilentWrapped?: boolean;
      };
      expect(pm.__lumaSilentWrapped).toBe(true);

      const adapterTest = await bridge.getContainer().adapterRegistry.require('claude').test();
      expect(adapterTest.ok).toBe(true);
      expect(adapterTest.version).toContain('1.0.99-mock');

      const receipt = await bridge.dispatchTask({
        title: 'Verify silent .cmd spawn',
        description: 'Line 1\nLine 2 with & | %PATH% "quotes"',
        scope: 'docs/**',
      });

      const deadline = Date.now() + 8000;
      let status = bridge.getTaskStatus(receipt.task_id);
      while (status !== 'review' && Date.now() < deadline) {
        await new Promise((r) => setTimeout(r, 50));
        status = (await bridge.getTask(receipt.task_id)).status;
      }
      const finalTask = await bridge.getTask(receipt.task_id);
      expect(finalTask.status).toBe('review');
    } finally {
      process.env.PATH = origPath;
      await bridge.dispose();
    }
  });
});
