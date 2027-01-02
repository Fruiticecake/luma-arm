import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it } from 'vitest';
import { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import type { DualBrainEvent } from '@luma/contracts';
import { MockWorkerExecutor } from '@luma/orch-bridge';
import { MossLiveVoiceProvider } from '@luma/voice-hub';
import { DualBrainOrchestrator, loadEnvLocal } from '@luma/host';

const here = path.dirname(fileURLToPath(import.meta.url));
const demoWorkspaceDir = path.resolve(here, '../../../../../examples/demo-workspace');

const tempDirs: string[] = [];
const servers: WebSocketServer[] = [];

function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

async function waitFor<T>(fn: () => Promise<T | null | undefined> | T | null | undefined, timeoutMs = 8000): Promise<T> {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const val = await fn();
    if (val) return val;
    await new Promise((r) => setTimeout(r, 40));
  }
  throw new Error(`waitFor timed out after ${timeoutMs}ms`);
}

afterEach(async () => {
  while (servers.length) {
    const s = servers.pop()!;
    await new Promise<void>((resolve) => s.close(() => resolve()));
  }
  while (tempDirs.length) {
    const dir = tempDirs.pop()!;
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

describe('@luma/host Phase 1 integration', () => {
  it('loads .env.local without overwriting existing env variables', () => {
    const dir = makeTempDir('luma-env-');
    const envPath = path.join(dir, '.env.local');
    fs.writeFileSync(envPath, '# comment\nFOO="bar"\n$env:PS_KEY = "ps_val"\nEXISTING=override_ignored\n', 'utf8');

    const env: NodeJS.ProcessEnv = { EXISTING: 'keep_me' };
    const result = loadEnvLocal(envPath, env);
    expect(result.loaded).toBe(true);
    expect(env.FOO).toBe('bar');
    expect(env.PS_KEY).toBe('ps_val');
    expect(env.EXISTING).toBe('keep_me');
  });

  it('runs non-blocking dual-brain flow: dispatch -> 2+ foreground turns -> review double_nod -> approve done', async () => {
    const orchDir = makeTempDir('luma-host-orch-');
    const receivedActions: Array<Record<string, unknown>> = [];
    let clientSocket: WsSocket | null = null;

    const wss = new WebSocketServer({ port: 0 });
    servers.push(wss);
    await new Promise<void>((resolve) => wss.once('listening', resolve));
    const port = (wss.address() as { port: number }).port;
    const mockUrl = `ws://127.0.0.1:${port}/v1/realtime?model=moss-live-1.1`;

    wss.on('connection', (ws) => {
      clientSocket = ws;
      ws.on('message', (data, isBinary) => {
        if (isBinary) return;
        const msg = JSON.parse(data.toString('utf8')) as Record<string, unknown>;
        receivedActions.push(msg);
        if (msg.action === 'attach_session') {
          ws.send(JSON.stringify({ action: 'session_attached', data: { session_id: 's_e2e', actual_model_id: 'moss-mock' } }));
        } else if (msg.action === 'media.configure') {
          ws.send(JSON.stringify({ action: 'media.configured', data: { error: '' } }));
        } else if (msg.action === 'session.update') {
          ws.send(JSON.stringify({ action: 'session.updated', data: { error: '' } }));
        } else if (msg.action === 'session.close') {
          ws.send(JSON.stringify({ action: 'session.closed' }));
        }
      });
    });

    const mockWorker = new MockWorkerExecutor(async () => ({
      delayMs: 350,
      summary: '已完成复盘摘要整理',
      filesChanged: ['summary.md'],
    }));

    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-e2e-mock',
      endpoints: [mockUrl],
      pingIntervalMs: 60_000,
    });

    const orch = new DualBrainOrchestrator({
      profile: 'stage-demo',
      demoWorkspacePath: demoWorkspaceDir,
      orchWorkspaceRoot: orchDir,
      voiceProvider: provider,
      orchOptions: {
        defaultAdapter: 'mock-worker',
        pollIntervalMs: 120,
        customAdapters: [mockWorker],
        defaultWorkers: [{ name: 'worker-e2e', adapter: 'mock-worker' }],
        wrapWin32Adapters: false,
      },
    });

    const events: DualBrainEvent[] = [];
    orch.on('event', (evt: DualBrainEvent) => events.push(evt));

    // Seed desk memory
    orch.deskMemory.ingestDeskObjects({
      timestamp_ms: 1000,
      seq: 1,
      camera_id: 0,
      items: [{ label: 'orange_bottle', u_norm: 0.5, v_norm: 0.5, confidence: 0.95, x_mm: 235, y_mm: -30 }],
    });

    const startRes = await orch.start();
    expect(startRes.l1Bytes).toBeLessThanOrEqual(5120);
    expect(startRes.sessionInfo?.modelId).toBe('moss-mock');

    try {
      // 1. Trigger non-blocking orch_dispatch
      clientSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_dispatch_1',
            name: 'orch_dispatch',
            arguments: JSON.stringify({
              title: '整理舞台演示复盘',
              description: '归纳联调指标',
              scope: '03_会议与复盘/**',
            }),
          },
        }),
      );

      const dispatchOutput = await waitFor(() => {
        const hit = receivedActions.find(
          (a) =>
            a.action === 'conversation.item.create' &&
            (a.item as { type?: string; call_id?: string })?.call_id === 'call_dispatch_1',
        );
        return hit ? JSON.parse((hit.item as { output: string }).output) as { accepted: boolean; task_id: string } : null;
      }, 4000);
      expect(dispatchOutput.accepted).toBe(true);

      // 2. While background task runs, complete >= 2 foreground tool turns without blocking
      clientSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_desk_1',
            name: 'query_desk_memory',
            arguments: JSON.stringify({ query: '橙色瓶子' }),
          },
        }),
      );
      clientSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_note_1',
            name: 'read_workspace_note',
            arguments: JSON.stringify({ query: 'AEC3' }),
          },
        }),
      );

      const deskOut = await waitFor(() =>
        receivedActions.find(
          (a) =>
            a.action === 'conversation.item.create' &&
            (a.item as { call_id?: string })?.call_id === 'call_desk_1',
        ),
      );
      expect((deskOut.item as { output: string }).output).toContain('235');

      const noteOut = await waitFor(() =>
        receivedActions.find(
          (a) =>
            a.action === 'conversation.item.create' &&
            (a.item as { call_id?: string })?.call_id === 'call_note_1',
        ),
      );
      expect((noteOut.item as { output: string }).output).toContain('dev-issues.md');

      // 3. Wait for background task to hit review -> double_nod cue + proactive system voice notification
      await waitFor(
        () =>
          events.some(
            (e) => e.type === 'orch.task_status' && e.status === 'review' && e.cue === 'double_nod',
          )
            ? true
            : null,
        8000,
      );

      const proactiveSys = await waitFor(() =>
        receivedActions.find((a) => {
          if (a.action !== 'session.update') return false;
          const sess = a.session as { instructions?: string };
          return Boolean(sess?.instructions?.includes('待审'));
        }),
      );
      expect(proactiveSys).toBeDefined();

      // 4. Approve via voice tool -> status becomes done
      clientSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_approve_1',
            name: 'orch_review_action',
            arguments: JSON.stringify({ task_id: dispatchOutput.task_id, decision: 'approve' }),
          },
        }),
      );

      const approveOut = await waitFor(() => {
        const hit = receivedActions.find(
          (a) =>
            a.action === 'conversation.item.create' &&
            (a.item as { call_id?: string })?.call_id === 'call_approve_1',
        );
        return hit ? JSON.parse((hit.item as { output: string }).output) as { ok: boolean; status: string } : null;
      }, 4000);
      expect(approveOut.ok).toBe(true);
      expect(approveOut.status).toBe('done');
      expect(orch.deskMemory.getDailyActivityDigest().orchTasksCompleted).toBe(1);
    } finally {
      await orch.stop();
    }
  });
});
