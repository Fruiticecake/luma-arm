import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it } from 'vitest';
import { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import type { DeskObjectsMsg, DualBrainEvent } from '@luma/contracts';
import {
  InMemoryBridgeAdapter,
  LumaBridgeClient,
  LumaClientEmbodiedSink,
} from '@luma/luma-client';
import {
  MossLiveVoiceProvider,
  VisualContextStreamer,
  type VisualKeyframePayload,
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

const SAMPLE_JPEG_B64 = Buffer.from([
  0xff, 0xd8, 0xff, 0xe0, 0x00, 0x10, 0x4a, 0x46, 0x49, 0x46, 0x00, 0x01, 0xff, 0xd9,
]).toString('base64');

function makeDeskMsg(
  seq: number,
  tsMs: number,
  items: Array<{ label: string; x_mm: number; y_mm: number }>,
): DeskObjectsMsg {
  return {
    timestamp_ms: tsMs,
    seq,
    camera_id: 0,
    items: items.map((it) => ({
      label: it.label,
      x_mm: it.x_mm,
      y_mm: it.y_mm,
      u_norm: 0.5,
      v_norm: 0.5,
      confidence: 0.92,
    })),
  };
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

describe('F17 VisualContextStreamer adaptive visual delta keyframe pusher', () => {
  it('suppresses static / <30mm jitter frames (0 redundant pushes) and triggers on >30mm displacement, object count delta, and skill key states', async () => {
    let snapCalls = 0;
    const pushed: VisualKeyframePayload[] = [];

    const streamer = new VisualContextStreamer({
      displacementThresholdMm: 30,
      minIntervalMs: 2000,
      maxJpegBytes: 1024,
      captureFrame: () => {
        snapCalls += 1;
        return { base64Jpeg: SAMPLE_JPEG_B64, message: 'ok' };
      },
      pushKeyframe: (kf) => {
        pushed.push(kf);
      },
    });

    // 1. Static desktop & sub-threshold (< 30mm) micro-jitter -> ZERO camera snaps, ZERO pushes
    await streamer.ingestDeskObjects(
      makeDeskMsg(1, 1000, [{ label: 'bottle_orange', x_mm: 240, y_mm: 10 }]),
      1000,
    );
    await streamer.ingestDeskObjects(
      makeDeskMsg(2, 3500, [{ label: 'bottle_orange', x_mm: 240, y_mm: 10 }]),
      3500,
    );
    await streamer.ingestDeskObjects(
      makeDeskMsg(3, 6000, [{ label: 'bottle_orange', x_mm: 258, y_mm: 22 }]), // hypot(18, 12) = 21.6mm <= 30mm
      6000,
    );
    expect(snapCalls).toBe(0);
    expect(pushed).toHaveLength(0);
    expect(streamer.stats.suppressedStaticCount).toBe(3);

    // 2. Displacement > 30mm (240 -> 285mm = 45mm > 30mm) -> triggers 1st keyframe push
    const dispPush = await streamer.ingestDeskObjects(
      makeDeskMsg(4, 9000, [{ label: 'bottle_orange', x_mm: 285, y_mm: 10 }]),
      9000,
    );
    expect(dispPush).not.toBeNull();
    expect(dispPush?.reason).toBe('object_displacement');
    expect(dispPush?.maxDisplacementMm).toBe(45);
    expect(pushed).toHaveLength(1);

    // 3. Cooldown throttling: rapid continuous motion inside minIntervalMs (2000ms) is throttled
    const throttled = await streamer.ingestDeskObjects(
      makeDeskMsg(5, 9600, [{ label: 'bottle_orange', x_mm: 330, y_mm: 10 }]),
      9600,
    );
    expect(throttled).toBeNull();
    expect(streamer.stats.suppressedCooldownCount).toBe(1);
    expect(pushed).toHaveLength(1);

    // Once cooldown expires (t=11500 >= 9000+2000), the settled displaced position (330mm vs 285mm = 45mm) pushes cleanly!
    const afterCooldown = await streamer.ingestDeskObjects(
      makeDeskMsg(6, 11500, [{ label: 'bottle_orange', x_mm: 330, y_mm: 10 }]),
      11500,
    );
    expect(afterCooldown?.reason).toBe('object_displacement');
    expect(pushed).toHaveLength(2);

    // 4. Object appear (1 -> 2 bottles) and disappear (2 -> 1 bottle)
    const appearPush = await streamer.ingestDeskObjects(
      makeDeskMsg(
        7,
        14000,
        [
          { label: 'bottle_orange', x_mm: 330, y_mm: 10 },
          { label: 'bottle_blue', x_mm: 290, y_mm: -70 },
        ],
      ),
      14000,
    );
    expect(appearPush?.reason).toBe('object_appeared');
    expect(pushed).toHaveLength(3);

    const disappearPush = await streamer.ingestDeskObjects(
      makeDeskMsg(8, 17000, [{ label: 'bottle_orange', x_mm: 330, y_mm: 10 }]),
      17000,
    );
    expect(disappearPush?.reason).toBe('object_disappeared');
    expect(pushed).toHaveLength(4);

    // 5. Key skill state transition triggers push; repeated identical state is deduplicated
    const skillPush = await streamer.ingestSkillState('verifying_place', {
      detail: 'err=2.1mm <= 15mm',
      nowMs: 20000,
    });
    expect(skillPush?.reason).toBe('skill_key_state');
    expect(skillPush?.skillState).toBe('verifying_place');
    expect(pushed).toHaveLength(5);

    const duplicateSkill = await streamer.ingestSkillState('verifying_place', { nowMs: 23000 });
    expect(duplicateSkill).toBeNull();
    expect(pushed).toHaveLength(5);
  });

  it('rejects oversized JPEG payloads above maxJpegBytes and streams delta keyframes into active DualBrainOrchestrator voice session', async () => {
    const oversizedB64 = Buffer.alloc(4096, 0xab).toString('base64');
    const guardedPushes: VisualKeyframePayload[] = [];
    const guarded = new VisualContextStreamer({
      maxJpegBytes: 512,
      minIntervalMs: 0,
      pushInitialBaseline: true,
      captureFrame: () => ({ base64Jpeg: oversizedB64 }),
      pushKeyframe: (kf) => {
        guardedPushes.push(kf);
      },
    });
    const dropped = await guarded.ingestDeskObjects(
      makeDeskMsg(1, 1000, [{ label: 'bottle_orange', x_mm: 240, y_mm: 10 }]),
      1000,
    );
    expect(dropped).toBeNull();
    expect(guarded.stats.droppedOversizedCount).toBe(1);
    expect(guardedPushes).toHaveLength(0);

    // End-to-end wiring with DualBrainOrchestrator + InMemoryBridgeAdapter telemetry + mock MOSS-Live WS
    const orchDir = makeTempDir('luma-f17-orch-');
    const receivedMossMessages: Array<Record<string, unknown>> = [];
    const wss = new WebSocketServer({ port: 0 });
    wssList.push(wss);
    await new Promise<void>((resolve) => wss.once('listening', resolve));
    const mossPort = (wss.address() as { port: number }).port;
    const mockUrl = `ws://127.0.0.1:${mossPort}/v1/realtime?model=moss-live-1.1`;

    wss.on('connection', (ws: WsSocket) => {
      ws.on('message', (data, isBinary) => {
        if (isBinary) return;
        const msg = JSON.parse(data.toString('utf8')) as Record<string, unknown>;
        receivedMossMessages.push(msg);
        if (msg.action === 'attach_session') {
          ws.send(
            JSON.stringify({
              action: 'session_attached',
              data: { session_id: 's_f17', actual_model_id: 'moss-mock' },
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

    const bridgeAdapter = new InMemoryBridgeAdapter();
    await bridgeAdapter.connect();
    bridgeAdapter.registerQueryable('luma/v3/agent/tool/snap_camera', () => ({
      code: 'ok',
      deduplicated: false,
      message: 'ok',
      result_json: JSON.stringify({ has_image: true, jpeg_b64: SAMPLE_JPEG_B64 }),
    }));
    const client = new LumaBridgeClient({ adapter: bridgeAdapter });
    const sink = new LumaClientEmbodiedSink(client);

    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-f17-mock',
      endpoints: [mockUrl],
      pingIntervalMs: 60_000,
    });

    const orch = new DualBrainOrchestrator({
      profile: 'stage-demo',
      demoWorkspacePath: demoWorkspaceDir,
      orchWorkspaceRoot: orchDir,
      voiceProvider: provider,
      embodiedSink: sink,
      visualStreamOptions: {
        displacementThresholdMm: 30,
        minIntervalMs: 500,
      },
      orchOptions: {
        wrapWin32Adapters: false,
      },
    });

    const events: DualBrainEvent[] = [];
    orch.on('event', (e: DualBrainEvent) => events.push(e));
    await orch.start();

    try {
      const enc = new TextEncoder();
      // Frame 1 establishes baseline silently
      await bridgeAdapter.publish(
        'luma/v3/telemetry/desk_objects',
        enc.encode(
          JSON.stringify(makeDeskMsg(1, 1000, [{ label: 'bottle_orange', x_mm: 220, y_mm: 10 }])),
        ),
      );
      await new Promise((r) => setTimeout(r, 40));
      expect(events.some((e) => e.type === 'skydive.visual_keyframe_pushed')).toBe(false);

      // Frame 2 moves orange bottle by 60mm (> 30mm) -> auto snaps camera & injects input_image into MOSS-Live
      await bridgeAdapter.publish(
        'luma/v3/telemetry/desk_objects',
        enc.encode(
          JSON.stringify(makeDeskMsg(2, 2000, [{ label: 'bottle_orange', x_mm: 280, y_mm: 10 }])),
        ),
      );

      const deadline = Date.now() + 3000;
      while (
        Date.now() < deadline &&
        !events.some((e) => e.type === 'skydive.visual_keyframe_pushed')
      ) {
        await new Promise((r) => setTimeout(r, 25));
      }

      const pushedEvt = events.find((e) => e.type === 'skydive.visual_keyframe_pushed');
      expect(pushedEvt).toBeDefined();
      if (pushedEvt?.type === 'skydive.visual_keyframe_pushed') {
        expect(pushedEvt.reason).toBe('object_displacement');
        expect(pushedEvt.maxDisplacementMm).toBe(60);
      }

      const injectedImg = receivedMossMessages.find((m) => {
        if (m.action !== 'conversation.item.create') return false;
        const item = m.item as { content?: Array<{ type?: string }> };
        return Boolean(item?.content?.some((c) => c.type === 'input_image'));
      });
      expect(injectedImg).toBeDefined();
    } finally {
      await orch.stop();
      await client.disconnect();
    }
  });
});
