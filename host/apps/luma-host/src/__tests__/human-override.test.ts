import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it } from 'vitest';
import WebSocket, { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import type { DualBrainEvent } from '@luma/contracts';
import { MockWorkerExecutor } from '@luma/orch-bridge';
import { StageConsoleServer } from '@luma/stage-console';
import { MossLiveVoiceProvider } from '@luma/voice-hub';
import {
  DryRunEmbodiedSink,
  DualBrainOrchestrator,
  HumanOverrideCoordinator,
  type ArmHoverStopParams,
} from '@luma/host';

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

describe('F16 Skydive Anti-Fight HumanOverrideCoordinator (< 20ms Esc & voice suspend)', () => {
  it('executes the 4 coordinated steps in strict order in < 20ms, passes claw-preserving hover params, and enforces Esc idempotency + explicit resume', async () => {
    const callOrder: string[] = [];
    let capturedHoverParams: ArmHoverStopParams | null = null;
    let mode: 'guidance' | 'execution' = 'execution';

    const coordinator = new HumanOverrideCoordinator({
      flushAudio: () => {
        callOrder.push('1:flush_audio');
      },
      releaseSpotlightLease: async () => {
        callOrder.push('2:release_spotlight_lease');
        // Simulate 80ms TCP round-trip — MUST NOT delay synchronous < 20ms coordinator latch!
        await new Promise((r) => setTimeout(r, 80));
      },
      armHoverStop: async (params) => {
        capturedHoverParams = params;
        callOrder.push('3:arm_hover_stop');
        await new Promise((r) => setTimeout(r, 80));
      },
      suspendOrch: async () => {
        callOrder.push('4a:suspend_orch');
      },
      resumeOrch: () => {
        callOrder.push('5:resume_orch');
      },
      revertToGuidance: () => {
        mode = 'guidance';
        callOrder.push('4b:revert_guidance');
        return mode;
      },
      getCurrentMode: () => mode,
    });

    const first = coordinator.trigger({ source: 'esc_hotkey' });
    expect(first.ok).toBe(true);
    expect(first.active).toBe(true);
    expect(first.idempotent).toBe(false);
    expect(first.elapsedMs).toBeLessThan(20);
    expect(first.mode).toBe('guidance');
    expect(first.actionsExecuted).toEqual([
      'flush_audio',
      'release_spotlight_lease',
      'arm_hover_stop',
      'suspend_orch_and_revert_guidance',
    ]);

    // Allow microtask queue to flush dispatched fire-and-forget steps
    await Promise.resolve();
    expect(callOrder).toEqual([
      '1:flush_audio',
      '4b:revert_guidance',
      '2:release_spotlight_lease',
      '3:arm_hover_stop',
      '4a:suspend_orch',
    ]);
    expect(capturedHoverParams).toEqual({
      preserve_claw: true,
      hold_current_pose: true,
      reason: 'human_override:esc_hotkey',
    });

    // Repeated Esc presses MUST be idempotent with zero duplicate side-effects
    const second = coordinator.trigger({ source: 'esc_hotkey' });
    const third = coordinator.trigger({ source: 'esc_hotkey' });
    await Promise.resolve();
    expect(second.idempotent).toBe(true);
    expect(second.actionsExecuted).toHaveLength(0);
    expect(third.idempotent).toBe(true);
    expect(callOrder).toHaveLength(5);
    expect(coordinator.totalTriggers).toBe(1);

    // Explicit resume unlocks override state
    const resumed = coordinator.resume({ source: 'ui_button' });
    await Promise.resolve();
    expect(resumed.wasActive).toBe(true);
    expect(coordinator.isActive).toBe(false);
    expect(callOrder).toContain('5:resume_orch');

    // Idempotent resume when already inactive
    const resumedAgain = coordinator.resume({ source: 'ui_button' });
    expect(resumedAgain.wasActive).toBe(false);
  });

  it('integrates Esc WS human_override and voice emergency suspend across DualBrainOrchestrator, StageConsoleServer, and ORCH gate', async () => {
    const orchDir = makeTempDir('luma-f16-orch-');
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
        if (msg.action === 'attach_session') {
          ws.send(
            JSON.stringify({
              action: 'session_attached',
              data: { session_id: 's_f16', actual_model_id: 'moss-mock' },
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

    const stageConsole = new StageConsoleServer({ port: 0, initialMode: 'execution' });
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
      delayMs: 40,
      summary: 'ok',
      filesChanged: ['a.ts'],
    }));
    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-f16-mock',
      endpoints: [mockUrl],
      pingIntervalMs: 60_000,
    });

    const orch = new DualBrainOrchestrator({
      profile: 'stage-demo',
      demoWorkspacePath: demoWorkspaceDir,
      orchWorkspaceRoot: orchDir,
      collaborationMode: 'execution',
      voiceProvider: provider,
      embodiedSink,
      stageConsole,
      orchOptions: {
        defaultAdapter: 'mock-worker',
        pollIntervalMs: 80,
        customAdapters: [mockWorker],
        defaultWorkers: [{ name: 'worker-f16', adapter: 'mock-worker' }],
        wrapWin32Adapters: false,
      },
    });

    const events: DualBrainEvent[] = [];
    orch.on('event', (e: DualBrainEvent) => events.push(e));
    await orch.start();

    try {
      expect(orch.skydiveMode.mode).toBe('execution');

      // 1. Press Esc in stage-console (sends { type: 'human_override', source: 'esc_hotkey' })
      uiClient.send(JSON.stringify({ type: 'human_override', source: 'esc_hotkey' }));

      const overrideEvt = await waitFor(() =>
        wsEvents.find((e) => e.type === 'skydive.human_override'),
      );
      expect(Number(overrideEvt.elapsedMs)).toBeLessThan(20);
      expect(orch.humanOverride.isActive).toBe(true);
      expect(orch.skydiveMode.mode).toBe('guidance');

      // Verify spotlight lamp off + claw-preserving arm hover stop were issued
      await waitFor(() =>
        embodiedSink.commands.find(
          (c) =>
            c.tool === 'run_skill' &&
            c.args.skill === 'stop' &&
            c.args.preserve_claw === true &&
            c.args.hold_current_pose === true,
        ),
      );
      expect(
        embodiedSink.commands.some(
          (c) => c.tool === 'express_state' && c.args.gesture === 'lamp_set' && c.args.light_pct === 0,
        ),
      ).toBe(true);

      // 2. Repeated Esc press over WS is idempotent (does not duplicate stop commands)
      const cmdCountAfterFirst = embodiedSink.commands.length;
      uiClient.send(JSON.stringify({ type: 'human_override', source: 'esc_hotkey' }));
      await new Promise((r) => setTimeout(r, 80));
      expect(embodiedSink.commands.length).toBe(cmdCountAfterFirst);

      // 3. Explicit switch back to execution mode clears override latch & unlocks ORCH dispatch
      uiClient.send(JSON.stringify({ type: 'skydive.set_mode', mode: 'execution' }));
      await waitFor(() => (!orch.humanOverride.isActive && orch.skydiveMode.mode === 'execution' ? true : null));
      expect(events.some((e) => e.type === 'skydive.human_override_resumed')).toBe(true);

      // 4. High-priority voice transcript ("停下来") immediately re-latches human_override
      mossServerSocket!.send(
        JSON.stringify({
          action: 'input.transcript',
          data: { text: '停下来，我来人工接管' },
        }),
      );
      await waitFor(() => (orch.humanOverride.isActive ? true : null));
      expect(orch.skydiveMode.mode).toBe('guidance');
    } finally {
      uiClient.close();
      await orch.stop();
      await stageConsole.stop();
    }
  });
});
