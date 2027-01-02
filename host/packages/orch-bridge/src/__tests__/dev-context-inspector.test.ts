import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import { WorkspaceProfileGuard } from '@luma/memory-engine';
import { execSilent, MockWorkerExecutor, OrchBridge } from '@luma/orch-bridge';
import { MossLiveVoiceProvider } from '@luma/voice-hub';
import { DualBrainOrchestrator } from '@luma/host';

const tempDirs: string[] = [];
const wsServers: WebSocketServer[] = [];

function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

async function initTempGitRepo(dir: string): Promise<void> {
  await execSilent('git', ['init', '-b', 'feat/skydive-context'], { cwd: dir }).catch(async () => {
    await execSilent('git', ['init'], { cwd: dir });
    await execSilent('git', ['checkout', '-b', 'feat/skydive-context'], { cwd: dir });
  });
  await execSilent('git', ['config', 'user.email', 'test@luma.local'], { cwd: dir });
  await execSilent('git', ['config', 'user.name', 'Luma Test'], { cwd: dir });
}

async function waitFor<T>(
  fn: () => Promise<T | null | undefined> | T | null | undefined,
  timeoutMs = 6000,
): Promise<T> {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const val = await fn();
    if (val) return val;
    await new Promise((r) => setTimeout(r, 30));
  }
  throw new Error(`waitFor timed out after ${timeoutMs}ms`);
}

afterEach(async () => {
  while (wsServers.length) {
    const wss = wsServers.pop()!;
    for (const c of wss.clients) c.terminate();
    await new Promise<void>((resolve) => wss.close(() => resolve()));
  }
  while (tempDirs.length) {
    const dir = tempDirs.pop()!;
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

describe('dev-context-inspector / inspect_dev_status (F18)', () => {
  it('extracts Git branch, latest commit, dirty file counts, and latest test failure while redacting secrets and blocking out-of-workspace paths', async () => {
    const allowedRepo = makeTempDir('luma-f18-repo-');
    const forbiddenExternalDir = makeTempDir('luma-f18-private-');
    fs.writeFileSync(
      path.join(forbiddenExternalDir, 'private.md'),
      'private contents\n',
      'utf8',
    );

    await initTempGitRepo(allowedRepo);
    fs.mkdirSync(path.join(allowedRepo, 'src'), { recursive: true });
    fs.writeFileSync(path.join(allowedRepo, 'src', 'app.ts'), 'export const a = 1;\n', 'utf8');
    await execSilent('git', ['add', '.'], { cwd: allowedRepo });
    await execSilent(
      'git',
      ['commit', '-m', 'feat: wire module with PROVIDER_API_KEY=dummy_commit_secret_999'],
      { cwd: allowedRepo },
    );

    // Create 1 modified tracked file, 1 untracked source file, and 1 sensitive .env.staging file
    fs.writeFileSync(path.join(allowedRepo, 'src', 'app.ts'), 'export const a = 2;\n', 'utf8');
    fs.writeFileSync(path.join(allowedRepo, 'src', 'helper.ts'), 'export const h = true;\n', 'utf8');
    fs.writeFileSync(
      path.join(allowedRepo, '.env.staging'),
      'PROVIDER_API_KEY=sk-dummy-env-never-expose-123456\n',
      'utf8',
    );

    const guard = new WorkspaceProfileGuard({
      profile: 'home',
      workspacePath: allowedRepo,
    });

    const failingWorker = new MockWorkerExecutor(async () => {
      throw new Error(
        `Unit test failed in ${allowedRepo}/src/app.ts with token sk-dummy-fail-token-987654`,
      );
    });

    const bridge = new OrchBridge({
      workspaceRoot: allowedRepo,
      projectName: 'f18-dev-status',
      defaultAdapter: 'mock-worker',
      pollIntervalMs: 80,
      wrapWin32Adapters: false,
      customAdapters: [failingWorker],
      defaultWorkers: [{ name: 'w1', adapter: 'mock-worker' }],
    });

    await bridge.init();
    try {
      // Seed a failed task (max_attempts: 1 -> fails immediately) to populate failure telemetry
      const task = await bridge.getContainer().taskService.create({
        title: 'Run audio unit suite',
        description: 'Check framing',
        scope: ['src/**'],
        max_attempts: 1,
        workspace_mode: 'shared',
      });
      await waitFor(async () =>
        (await bridge.getTask(task.id)).status === 'failed' ? true : null,
      );

      // 1. Valid workspace inspection
      const status = await bridge.inspectDevStatus(guard);
      expect(status.ok).toBe(true);
      expect(status.git.is_git_repo).toBe(true);
      expect(status.git.branch).toBe('feat/skydive-context');
      expect(status.git.latest_commit?.short_sha.length).toBeGreaterThanOrEqual(6);
      expect(status.git.modified_count).toBe(1);
      expect(status.git.untracked_count).toBe(2);
      expect(status.git.clean).toBe(false);
      // .env.staging must never appear in sample_changed_files
      expect(status.git.sample_changed_files).toContain('src/app.ts');
      expect(status.git.sample_changed_files).toContain('src/helper.ts');
      expect(status.git.sample_changed_files).not.toContain('.env.staging');

      expect(status.orch.failed_tasks).toBe(1);
      expect(status.orch.test_status).toBe('failing');
      expect(status.orch.latest_test_failure_summary).toContain('Unit test failed');

      // Zero secret or raw home path leaks anywhere in output
      const serialized = JSON.stringify(status);
      expect(serialized).not.toContain('dummy_commit_secret_999');
      expect(serialized).not.toContain('sk-dummy-fail-token-987654');
      expect(serialized).not.toContain('sk-dummy-env-never-expose-123456');
      expect(serialized).not.toContain(allowedRepo);

      // 2. Hard block path traversal outside workspace
      const relEscape = await bridge.inspectDevStatus(guard, {
        subpath: '../' + path.basename(forbiddenExternalDir),
      });
      expect(relEscape.ok).toBe(false);
      expect(relEscape.error_code).toBe('WORKSPACE_BOUNDARY_VIOLATION');

      // 3. Hard block absolute external path
      const absEscape = await bridge.inspectDevStatus(guard, {
        subpath: forbiddenExternalDir,
      });
      expect(absEscape.ok).toBe(false);
      expect(absEscape.error_code).toBe('WORKSPACE_BOUNDARY_VIOLATION');

      // 4. Hard block direct .env* target
      const envBlocked = await bridge.inspectDevStatus(guard, {
        subpath: '.env.staging',
      });
      expect(envBlocked.ok).toBe(false);
      expect(envBlocked.error_code).toBe('SENSITIVE_PATH_BLOCKED');
    } finally {
      await bridge.dispose();
    }
  });

  it('permits inspect_dev_status calls inside DualBrainOrchestrator while in Skydive guidance mode', async () => {
    const demoDir = makeTempDir('luma-f18-guidance-');
    await initTempGitRepo(demoDir);
    fs.writeFileSync(path.join(demoDir, 'README.md'), '# Demo Workspace\n', 'utf8');
    await execSilent('git', ['add', '.'], { cwd: demoDir });
    await execSilent('git', ['commit', '-m', 'chore: init demo'], { cwd: demoDir });

    const receivedActions: Array<Record<string, unknown>> = [];
    let clientSocket: WsSocket | null = null;
    const wss = new WebSocketServer({ port: 0 });
    wsServers.push(wss);
    await new Promise<void>((resolve) => wss.once('listening', resolve));
    const port = (wss.address() as { port: number }).port;

    wss.on('connection', (ws) => {
      clientSocket = ws;
      ws.on('message', (data, isBinary) => {
        if (isBinary) return;
        const msg = JSON.parse(data.toString('utf8')) as Record<string, unknown>;
        receivedActions.push(msg);
        if (msg.action === 'attach_session') {
          ws.send(JSON.stringify({ action: 'session_attached', data: { session_id: 's_f18', actual_model_id: 'moss-mock' } }));
        } else if (msg.action === 'media.configure') {
          ws.send(JSON.stringify({ action: 'media.configured', data: { error: '' } }));
        } else if (msg.action === 'session.update') {
          ws.send(JSON.stringify({ action: 'session.updated', data: { error: '' } }));
        } else if (msg.action === 'session.close') {
          ws.send(JSON.stringify({ action: 'session.closed' }));
        }
      });
    });

    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-dummy-guidance',
      endpoints: [`ws://127.0.0.1:${port}/v1/realtime`],
      pingIntervalMs: 60_000,
    });

    const orch = new DualBrainOrchestrator({
      profile: 'stage-demo',
      demoWorkspacePath: demoDir,
      collaborationMode: 'guidance',
      voiceProvider: provider,
      orchOptions: {
        wrapWin32Adapters: false,
        customAdapters: [new MockWorkerExecutor(async () => ({ summary: 'ok' }))],
        defaultWorkers: [{ name: 'w1', adapter: 'mock-worker' }],
      },
    });

    await orch.start();
    try {
      expect(orch.skydiveMode.mode).toBe('guidance');

      clientSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_dev_status_1',
            name: 'inspect_dev_status',
            arguments: JSON.stringify({}),
          },
        }),
      );

      const toolReply = await waitFor(() => {
        const hit = receivedActions.find(
          (a) =>
            a.action === 'conversation.item.create' &&
            (a.item as { call_id?: string })?.call_id === 'call_dev_status_1',
        );
        return hit
          ? (JSON.parse((hit.item as { output: string }).output) as {
              ok: boolean;
              git: { branch: string };
            })
          : null;
      });

      expect(toolReply.ok).toBe(true);
      expect(toolReply.git.branch).toBe('feat/skydive-context');
    } finally {
      await orch.stop();
    }
  });
});
