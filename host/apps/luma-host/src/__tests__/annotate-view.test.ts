import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it } from 'vitest';
import WebSocket, { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import { FlightRecorder } from '@luma/flight-recorder';
import { renderStageConsoleHtml, StageConsoleServer } from '@luma/stage-console';
import {
  clampNormalized01,
  MossLiveVoiceProvider,
  projectDeskMmToNormalized,
  SkydiveAnnotationEngine,
} from '@luma/voice-hub';
import { DualBrainOrchestrator } from '@luma/host';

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

describe('F14 Skydive AR visual annotation engine (annotate_view + stage-console HUD)', () => {
  it('clamps out-of-bounds coordinates, projects desk (x_mm, y_mm) to [0..1], and prunes expired TTLs', () => {
    expect(clampNormalized01(-1.7)).toBe(0);
    expect(clampNormalized01(4.2)).toBe(1);
    expect(clampNormalized01(Number.NaN, 0.35)).toBe(0.35);

    const centerProj = projectDeskMmToNormalized(250, 0);
    expect(centerProj.u_norm).toBeCloseTo(0.5, 3);
    expect(centerProj.v_norm).toBeCloseTo(0.5, 3);

    const extremeProj = projectDeskMmToNormalized(900, -900);
    expect(extremeProj.u_norm).toBe(1);
    expect(extremeProj.v_norm).toBe(1);

    const engine = new SkydiveAnnotationEngine({ maxActive: 8 });
    const t0 = 10_000;

    // 1. Circle projected from desktop mm
    const circleRes = engine.applyToolCall(
      {
        shape: 'circle',
        x_mm: 245,
        y_mm: 15,
        label: '橙色水瓶',
        color: 'warn',
        ttl_ms: 1500,
      },
      { nowMs: t0 },
    );
    expect(circleRes.action).toBe('upserted');
    if (circleRes.action === 'upserted') {
      expect(circleRes.annotation.u_norm).toBeGreaterThan(0.45);
      expect(circleRes.annotation.u_norm).toBeLessThan(0.55);
      expect(circleRes.annotation.expiresAtMs).toBe(t0 + 1500);
    }

    // 2. Out-of-bounds arrow clamped to [0, 1]
    const arrowRes = engine.applyToolCall(
      {
        shape: 'arrow',
        u_norm: -0.4,
        v_norm: 1.8,
        to_u_norm: 2.3,
        to_v_norm: -0.9,
        label: '移向收纳槽',
        ttl_ms: 5000,
      },
      { nowMs: t0 },
    );
    expect(arrowRes.action).toBe('upserted');
    if (arrowRes.action === 'upserted') {
      expect(arrowRes.annotation.u_norm).toBe(0);
      expect(arrowRes.annotation.v_norm).toBe(1);
      expect(arrowRes.annotation.to_u_norm).toBe(1);
      expect(arrowRes.annotation.to_v_norm).toBe(0);
    }

    // 3. Code review step_card annotation
    engine.applyToolCall(
      {
        shape: 'step_card',
        surface: 'code',
        step: 1,
        label: '检查边界锁',
        detail: 'scope-lock.ts#L42',
        ttl_ms: 5000,
      },
      { nowMs: t0 },
    );

    expect(engine.listActive(t0 + 500)).toHaveLength(3);
    // After 1600ms, the 1500ms circle expires while arrow + code step_card remain active
    expect(engine.listActive(t0 + 1600)).toHaveLength(2);
    expect(engine.listActive(t0 + 1600, 'code')).toHaveLength(1);

    // Clear only desk surface -> code surface survives
    const clearedDesk = engine.clear({ surface: 'desk', nowMs: t0 + 1700 });
    expect(clearedDesk.clearedCount).toBe(1);
    expect(engine.listActive(t0 + 1700)).toHaveLength(1);

    // Clear all via tool action="clear"
    const clearedAll = engine.applyToolCall({ action: 'clear' }, { nowMs: t0 + 1800 });
    expect(clearedAll.action).toBe('cleared');
    expect(engine.listActive(t0 + 1800)).toHaveLength(0);
  });

  it('streams annotate_view in guidance mode to stage-console WS and FlightRecorder blackbox replay', async () => {
    const orchDir = makeTempDir('luma-f14-orch-');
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
              data: { session_id: 's_f14', actual_model_id: 'moss-mock' },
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

    const recorder = new FlightRecorder({ profile: 'stage-demo' });
    const stageConsole = new StageConsoleServer({
      port: 0,
      recorder,
      initialMode: 'guidance',
    });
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

    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-f14-mock',
      endpoints: [mockUrl],
      pingIntervalMs: 60_000,
    });

    const orch = new DualBrainOrchestrator({
      profile: 'stage-demo',
      demoWorkspacePath: demoWorkspaceDir,
      orchWorkspaceRoot: orchDir,
      collaborationMode: 'guidance',
      voiceProvider: provider,
      flightRecorder: recorder,
      stageConsole,
      orchOptions: {
        wrapWin32Adapters: false,
      },
    });

    await orch.start();

    try {
      // Allowed in guidance mode: invoke annotate_view bbox + step_card
      mossServerSocket!.send(
        JSON.stringify({
          action: 'response.function_call_arguments.done',
          data: {
            call_id: 'call_ann_1',
            name: 'annotate_view',
            arguments: JSON.stringify({
              shape: 'bbox',
              x_mm: 310,
              y_mm: -65,
              label: '目标蓝色水瓶',
              color: 'accent',
              ttl_ms: 15000,
            }),
          },
        }),
      );

      await waitFor(() =>
        wsMessages.find((m) => m.type === 'skydive.annotation_upserted') ? true : null,
      );
      expect(stageConsole.getActiveAnnotations()).toHaveLength(1);

      // Verify blackbox archive & offline HTML replay include the AR annotation
      const archive = recorder.buildArchive();
      expect(
        archive.events.some(
          (e) =>
            (e.payload as { type?: string }).type === 'skydive.annotation_upserted',
        ),
      ).toBe(true);
      const offlineHtml = renderStageConsoleHtml({ offline: true, embeddedArchive: archive });
      expect(offlineHtml).toContain('目标蓝色水瓶');

      // Clear via headless WS client command
      uiClient.send(JSON.stringify({ type: 'skydive.clear_annotations' }));
      await waitFor(() =>
        wsMessages.find((m) => m.type === 'skydive.annotations_cleared') ? true : null,
      );
      expect(stageConsole.getActiveAnnotations()).toHaveLength(0);
    } finally {
      uiClient.close();
      await orch.stop();
      await stageConsole.stop();
    }
  });
});
