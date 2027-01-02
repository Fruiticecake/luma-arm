import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it } from 'vitest';
import WebSocket, { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import type { DualBrainEvent } from '@luma/contracts';
import { MockWorkerExecutor } from '@luma/orch-bridge';
import { StageConsoleServer } from '@luma/stage-console';
import {
  MossLiveVoiceProvider,
  MultimodalOmniboxRouter,
  parseOmniboxInput,
} from '@luma/voice-hub';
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

describe('F15 Skydive Multimodal Voice + Text Omnibox', () => {
  it('guards against empty/control-char input and executes local deterministic slash commands', async () => {
    expect(parseOmniboxInput('').kind).toBe('empty');
    expect(parseOmniboxInput('   \x07  \t ').kind).toBe('empty');
    expect(parseOmniboxInput('/').kind).toBe('empty');

    const slashParsed = parseOmniboxInput('  /review approve tsk_123 LGTM!  ');
    expect(slashParsed.kind).toBe('slash');
    if (slashParsed.kind === 'slash') {
      expect(slashParsed.command).toBe('review');
      expect(slashParsed.args).toEqual(['approve', 'tsk_123', 'LGTM!']);
    }

    let currentMode: 'guidance' | 'execution' = 'guidance';
    let stopCount = 0;
    let clearedSurface: string | undefined;
    const sentTexts: string[] = [];

    const router = new MultimodalOmniboxRouter({
      sendUserText: (t) => {
        sentTexts.push(t);
      },
      setMode: (m) => {
        const changed = currentMode !== m;
        currentMode = m;
        return { mode: currentMode, changed };
      },
      toggleMode: () => {
        currentMode = currentMode === 'guidance' ? 'execution' : 'guidance';
        return { mode: currentMode, changed: true };
      },
      clearAnnotations: (surf) => {
        clearedSurface = surf ?? 'all';
        return { clearedCount: 2 };
      },
      emergencyStop: () => {
        stopCount += 1;
      },
    });

    const emptyRes = await router.submit('   ');
    expect(emptyRes.ok).toBe(false);
    expect(emptyRes.kind).toBe('empty');

    const modeRes = await router.submit('/mode execution');
    expect(modeRes.ok).toBe(true);
    expect(currentMode).toBe('execution');

    const stopRes = await router.submit('/stop');
    expect(stopRes.ok).toBe(true);
    expect(stopCount).toBe(1);

    const clearRes = await router.submit('/clear-annotations desk');
    expect(clearRes.ok).toBe(true);
    expect(clearedSurface).toBe('desk');

    const unknownRes = await router.submit('/nonexistent_cmd');
    expect(unknownRes.ok).toBe(false);
    expect(sentTexts).toHaveLength(0);
  });

  it('interleaves voice transcripts, omnibox.text_input prompts, and omnibox.slash_command over stage-console WS in one live session', async () => {
    const orchDir = makeTempDir('luma-f15-orch-');
    const receivedMossMessages: Array<Record<string, unknown>> = [];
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
        receivedMossMessages.push(msg);
        if (msg.action === 'attach_session') {
          ws.send(
            JSON.stringify({
              action: 'session_attached',
              data: { session_id: 's_omnibox_shared', actual_model_id: 'moss-mock' },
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

    const wsEvents: Array<Record<string, unknown>> = [];
    const uiClient = new WebSocket(`ws://127.0.0.1:${consoleInfo.port}/ws`);
    await new Promise<void>((resolve, reject) => {
      uiClient.once('open', () => resolve());
      uiClient.once('error', reject);
    });
    uiClient.on('message', (raw) => {
      wsEvents.push(JSON.parse(raw.toString('utf8')) as Record<string, unknown>);
    });

    const embodiedSink = new DryRunEmbodiedSink();
    const mockWorker = new MockWorkerExecutor(async () => ({
      delayMs: 30,
      summary: '已生成单测',
      filesChanged: ['foo.test.ts'],
    }));
    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-f15-mock',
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
        defaultWorkers: [{ name: 'worker-f15', adapter: 'mock-worker' }],
        wrapWin32Adapters: false,
      },
    });

    const events: DualBrainEvent[] = [];
    orch.on('event', (e: DualBrainEvent) => events.push(e));
    const startInfo = await orch.start();
    expect(startInfo.sessionInfo?.sessionId).toBe('s_omnibox_shared');

    try {
      // Turn 1 (Voice): ASR user speech + assistant response
      mossServerSocket!.send(
        JSON.stringify({
          action: 'input.transcript',
          data: { text: '橙色水瓶在哪？' },
        }),
      );
      mossServerSocket!.send(
        JSON.stringify({
          action: 'response.text.done',
          data: { text: '橙色水瓶在桌面中央偏左。' },
        }),
      );

      // Turn 2 (Omnibox Text Input over stage-console WS): interleaved directly into active MOSS-Live session
      uiClient.send(
        JSON.stringify({
          type: 'omnibox.text_input',
          text: '请用聚光灯照一下那个橙色水瓶',
        }),
      );

      const injectedUserMsg = await waitFor(() =>
        receivedMossMessages.find((m) => {
          if (m.action !== 'conversation.item.create') return false;
          const item = m.item as { role?: string; content?: Array<{ text?: string }> };
          return (
            item?.role === 'user' &&
            item.content?.[0]?.text === '请用聚光灯照一下那个橙色水瓶'
          );
        }),
      );
      expect(injectedUserMsg).toBeDefined();

      // Turn 3 (Omnibox Slash Commands over WS): /mode execution -> dispatch task -> /review approve -> /stop
      uiClient.send(JSON.stringify({ type: 'omnibox.slash_command', raw: '/mode execution' }));
      await waitFor(() => (orch.skydiveMode.mode === 'execution' ? true : null));

      const dispatched = await orch.orchBridge.dispatchTask({
        title: 'Omnibox 审阅测试',
        description: '验证 /review approve',
        scope: 'docs/**',
      });
      await waitFor(() =>
        events.some((e) => e.type === 'orch.task_status' && e.status === 'review') ? true : null,
      );

      uiClient.send(
        JSON.stringify({
          type: 'omnibox.slash_command',
          raw: `/review approve ${dispatched.task_id}`,
        }),
      );
      await waitFor(() =>
        events.some((e) => e.type === 'orch.task_status' && e.status === 'done') ? true : null,
      );

      uiClient.send(JSON.stringify({ type: 'omnibox.slash_command', raw: '/stop' }));
      await waitFor(() =>
        embodiedSink.commands.some((c) => c.tool === 'run_skill' && c.args.skill === 'stop')
          ? true
          : null,
      );

      // Verify unified transcript stream contains both voice and typed turns in order, zero session reconnects
      const transcripts = events.filter((e) => e.type === 'voice.transcript');
      expect(transcripts.map((t) => `${t.role}:${t.text}`)).toEqual([
        'user:橙色水瓶在哪？',
        'assistant:橙色水瓶在桌面中央偏左。',
        'user:请用聚光灯照一下那个橙色水瓶',
      ]);
      expect(orch.voiceHub.activeProvider.sessionInfo?.sessionId).toBe('s_omnibox_shared');
    } finally {
      uiClient.close();
      await orch.stop();
      await stageConsole.stop();
    }
  });
});
