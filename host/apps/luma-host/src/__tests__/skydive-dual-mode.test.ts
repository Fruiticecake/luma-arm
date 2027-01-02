import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it } from 'vitest';
import WebSocket, { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import type { DualBrainEvent } from '@luma/contracts';
import { MockWorkerExecutor } from '@luma/orch-bridge';
import { StageConsoleServer } from '@luma/stage-console';
import { MossLiveVoiceProvider, SkydiveModeController } from '@luma/voice-hub';
import { DryRunEmbodiedSink, DualBrainOrchestrator } from '@luma/host';

const here = path.dirname(fileURLToPath(import.meta.url));
const demoWorkspaceDir = path.resolve(here, '../../../../../examples/demo-workspace');

const tempDirs: string[] = [];
const wssList: WebSocketServer[] = [];

function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

async function waitFor<T>(
  fn: () => Promise<T | null | undefined> | T | null | undefined,
  timeoutMs = 5000,
): Promise<T> {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const val = await fn();
    if (val) return val;
    await new Promise((r) => setTimeout(r, 25));
  }
  throw new Error(`waitFor timed out after ${timeoutMs}ms`);
}

afterEach(async () => {
  while (wssList.length > 0) {
    const s = wssList.pop()!;
    await new Promise<void>((resolve) => s.close(() => resolve()));
  }
  while (tempDirs.length > 0) {
    const d = tempDirs.pop()!;
    fs.rmSync(d, { recursive: true, force: true });
  }
});

describe('F13 Skydive DualMode (guidance vs execution state machine)', () => {
  it('defaults SkydiveModeController to safe guidance mode and enforces whitelist/intercept matrix', () => {
    const ctrl = new SkydiveModeController();
    expect(ctrl.mode).toBe('guidance');

    // Allowed in guidance mode: read-only queries, spotlight_point, annotate_view, mode switch, emergency stop
    expect(ctrl.evaluateToolCall('query_desk_memory', { query: '橙瓶' }).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('read_workspace_note', { query: 'ADR' }).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('snap_camera', { camera: 'global' }).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('spotlight_point', { x_mm: 240, y_mm: -20 }).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('annotate_view', { kind: 'circle' }).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('orch_inspect_review', { task_id: 'latest' }).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('inspect_dev_status', {}).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('set_collaboration_mode', { mode: 'execution' }).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('run_skill', { skill: 'stop' }).allowed).toBe(true);

    // Intercepted in guidance mode: ORCH file writes & physical arm pick/place or gestures
    const blockedOrch = ctrl.evaluateToolCall('orch_dispatch', {
      title: '改代码',
      description: '修改文件',
      scope: 'host/**',
    });
    expect(blockedOrch.allowed).toBe(false);
    expect(blockedOrch.rejectionPayload?.blocked_by).toBe('skydive_guidance_mode');

    const blockedPick = ctrl.evaluateToolCall('run_skill', { skill: 'tidy_desk' });
    expect(blockedPick.allowed).toBe(false);
    expect(blockedPick.rejectionPayload?.mode).toBe('guidance');

    const blockedNod = ctrl.evaluateToolCall('express_state', { gesture: 'double_nod' });
    expect(blockedNod.allowed).toBe(false);

    // Switching to execution unlocks all tools
    const rec = ctrl.setMode('execution', { source: 'voice', reason: 'user_authorized' });
    expect(rec.changed).toBe(true);
    expect(ctrl.mode).toBe('execution');
    expect(ctrl.evaluateToolCall('orch_dispatch', { title: '改代码' }).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('run_skill', { skill: 'tidy_desk' }).allowed).toBe(true);
    expect(ctrl.evaluateToolCall('express_state', { gesture: 'double_nod' }).allowed).toBe(true);

    // Natural voice phrase switch back to guidance
    const back = ctrl.tryApplyVoiceSwitch('请切换到指点模式，只打灯别动手');
    expect(back?.mode).toBe('guidance');
    expect(ctrl.mode).toBe('guidance');
  });

  it('intercepts mutating tools in DualBrainOrchestrator guidance mode and broadcasts live WS mode switches', async () => {
    const orchDir = makeTempDir('luma-f13-orch-');
    const receivedActions: Array<Record<string, unknown>> = [];
    let mossServerSocket: WsSocket | null = null;

    const wss = new WebSocketServer({ port: 0 });
    wssList.push(wss);
    await new Promise<void>((resolve) => wss.once('listening', resolve));
    const mossPort = (wss.address() as { port: number }).port;
    const mockUrl = `ws://127.0.0.1:${mossPort}/v1/realtime?model=moss-live-1.1`;

    wss.on('connection', (ws) => {
      mossServerSocket = ws;
      ws.on('message', (data, isBinary) => {
        if (isBinary) return;
        const msg = JSON.parse(data.toString('utf8')) as Record<string, unknown>;
        receivedActions.push(msg);
        if (msg.action === 'attach_session') {
          ws.send(
            JSON.stringify({
              action: 'session_attached',
              data: { session_id: 's_f13', actual_model_id: 'moss-mock' },
            }),
          );
        } else if (msg.action === 'media.configure') {
          ws.send(JSON.stringify({ action: 'media.configured', data: { error: '' } }));
        } else if (msg.action === 'session.update') {
          ws.send(JSON.stringify({ action: 'session.updated', data: { error: '' } }));
        } else if (msg.action === 'session.close') {
          ws.send(JSON.stringify({ action: 'session.closed' }));
        }
      });
    });

    const stageConsole = new StageConsoleServer({ port: 0, initialMode: 'guidance' });
    const consoleInfo = await stageConsole.start();

    const wsMessages: Array<Record<string, unknown>> = [];
    const uiClient = new WebSocket(`ws://127.0.0.1:${consoleInfo.port}/ws`);
    await new Promise<void>((resolve, reject) => {
      uiClient.once('open', () => resolve());
      uiClient.once('error', reject);
    });
    uiClient.on('message', (raw) => {
      wsMessages.push(JSON.parse(raw.toString('utf8')) as Record<string, unknown>);
    });

    const embodiedSink = new DryRunEmbodiedSink();
    const mockWorker = new MockWorkerExecutor(async () => ({
      delayMs: 30,
      summary: 'done',
      filesChanged: ['note.md'],
    }));
    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-f13-mock',
      endpoints: [mockUrl],
      pingIntervalMs: 60_000,
    });

    const orch = new DualBrainOrchestrator({
      profile: 'stage-demo',
      demoWorkspacePath: demoWorkspaceDir,
      orchWorkspaceRoot: orchDir,
      collaborationMode: 'guidance',
      voiceProvider: provider,
      embodiedSink,
      stageConsole,
      orchOptions: {
        defaultAdapter: 'mock-worker',
        pollIntervalMs: 80,
        customAdapters: [mockWorker],
        defaultWorkers: [{ name: 'worker-f13', adapter: 'mock-worker' }],
        wrapWin32Adapters: false,
      },
    });

    const events: DualBrainEvent[] = [];
    orch.on('event', (e: DualBrainEvent) => events.push(e));
    await orch.start();

    try {
      // 1. In guidance mode, spotlight_point is ALLOWED
      mossServerSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_spot_1',
            name: 'spotlight_point',
            arguments: JSON.stringify({ x_mm: 245, y_mm: 15 }),
          },
        }),
      );
      await waitFor(() =>
        embodiedSink.commands.find((c) => c.tool === 'spotlight_point') ? true : null,
      );

      // 2. In guidance mode, run_skill(tidy_desk) and orch_dispatch are INTERCEPTED
      mossServerSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_tidy_blocked',
            name: 'run_skill',
            arguments: JSON.stringify({ skill: 'tidy_desk' }),
          },
        }),
      );
      mossServerSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_orch_blocked',
            name: 'orch_dispatch',
            arguments: JSON.stringify({
              title: '越权写文件',
              description: '测试拦截',
              scope: 'docs/**',
            }),
          },
        }),
      );

      const tidyBlockedOut = await waitFor(() => {
        const hit = receivedActions.find(
          (a) =>
            a.action === 'conversation.item.create' &&
            (a.item as { call_id?: string })?.call_id === 'call_tidy_blocked',
        );
        return hit
          ? (JSON.parse((hit.item as { output: string }).output) as Record<string, unknown>)
          : null;
      });
      expect(tidyBlockedOut.blocked_by).toBe('skydive_guidance_mode');
      expect(embodiedSink.commands.some((c) => c.tool === 'run_skill')).toBe(false);
      expect(events.some((e) => e.type === 'skydive.tool_blocked' && e.toolName === 'run_skill')).toBe(true);

      // 3. Switch to execution mode from stage-console WS client and verify live broadcast + unlock
      uiClient.send(
        JSON.stringify({
          type: 'skydive.set_mode',
          mode: 'execution',
          reason: 'headless_ui_toggle',
        }),
      );

      await waitFor(() =>
        wsMessages.find((m) => m.type === 'skydive.mode_changed' && m.mode === 'execution')
          ? true
          : null,
      );
      expect(orch.skydiveMode.mode).toBe('execution');

      mossServerSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_tidy_allowed',
            name: 'run_skill',
            arguments: JSON.stringify({ skill: 'tidy_desk' }),
          },
        }),
      );
      await waitFor(() =>
        embodiedSink.commands.find((c) => c.tool === 'run_skill' && c.args.skill === 'tidy_desk')
          ? true
          : null,
      );
    } finally {
      uiClient.close();
      await orch.stop();
      await stageConsole.stop();
    }
  });
});
