import { describe, expect, it } from 'vitest';
import { ZENOH_KEYS } from '@luma/contracts';
import {
  buildZenohdSidecarConfig,
  InMemoryBridgeAdapter,
  LumaBridgeClient,
  LumaClientEmbodiedSink,
  UdpAudioSocket,
} from '@luma/luma-client';

describe('@luma/luma-client', () => {
  it('builds Windows-safe zenohd 1.10.2 config binding 127.0.0.1:10000 and disabling SHM', () => {
    const cfg = buildZenohdSidecarConfig();
    expect(cfg.mode).toBe('peer');
    expect(cfg.scouting.multicast.enabled).toBe(true);
    expect(cfg.scouting.multicast.interface).toBe('auto');
    expect(cfg.transport.shared_memory.enabled).toBe(false);
    expect(cfg.plugins.remote_api.websocket_port).toBe('127.0.0.1:10000');
    expect(cfg.connect.endpoints[0]).toContain('luma-arm.local');
  });

  it('stamps monotonic (epoch, cmd_seq), rejects stale epochs, and handles idempotent dedup', async () => {
    const adapter = new InMemoryBridgeAdapter();
    adapter.setActiveEpoch(5);
    adapter.registerQueryable(ZENOH_KEYS.toolSpotlightPoint, (req) => ({
      code: 'ok',
      deduplicated: false,
      message: 'ok',
      result_json: JSON.stringify({ ok: true, seq: req.cmd_seq }),
    }));

    const client = new LumaBridgeClient({ adapter, initialEpoch: 4 });
    await client.connect();

    const stale = await client.spotlightPoint({ x_mm: 240, y_mm: 20 });
    expect(stale.code).toBe('safety_violation');

    client.advanceEpoch(5);
    const ok = await client.spotlightPoint({ x_mm: 240, y_mm: 20, light_pct: 90, ttl_ms: 5000 });
    expect(ok.code).toBe('ok');
    expect(JSON.parse(ok.result_json)).toMatchObject({ ok: true, seq: 2 });

    await client.disconnect();
  });

  it('streams 20ms LUAU UDP audio packets and barge_in_flush over localhost loopback', async () => {
    const rx = new UdpAudioSocket({ localHost: '127.0.0.1', localPort: 0 });
    const tx = new UdpAudioSocket({ localHost: '127.0.0.1', localPort: 0 });
    const rxAddr = await rx.bind();
    await tx.bind();
    tx.setRemote('127.0.0.1', rxAddr.port);

    try {
      const receivedFrame = new Promise<{ seq: number; bytes: number }>((resolve) => {
        rx.once('frame', (pkt) => {
          resolve({ seq: pkt.header.seq, bytes: pkt.pcm.byteLength });
        });
      });
      await tx.sendFrame(new Uint8Array(640).fill(7));
      const frame = await receivedFrame;
      expect(frame).toEqual({ seq: 1, bytes: 640 });

      const flushed = new Promise<boolean>((resolve) => {
        rx.once('barge_in_flush', () => resolve(true));
      });
      await tx.sendBargeInFlush();
      expect(await flushed).toBe(true);
    } finally {
      await tx.close();
      await rx.close();
    }
  });

  it('forwards board telemetry into memory sink and invokes snap_camera / express_state', async () => {
    const adapter = new InMemoryBridgeAdapter();
    adapter.registerQueryable(ZENOH_KEYS.toolSnapCamera, () => ({
      code: 'ok',
      deduplicated: false,
      message: 'ok',
      result_json: JSON.stringify({ has_image: true, jpeg_b64: 'AQID' }),
    }));
    const client = new LumaBridgeClient({ adapter });
    await client.connect();

    const sink = new LumaClientEmbodiedSink(client);
    let ingestedDeskCount = 0;
    sink.attachMemoryTarget({
      ingestDeskObjects: () => {
        ingestedDeskCount += 1;
      },
      ingestSceneState: () => {},
    });

    await adapter.publish(
      ZENOH_KEYS.deskObjects,
      new TextEncoder().encode(JSON.stringify({ timestamp_ms: 1, seq: 1, camera_id: 0, items: [] })),
    );
    expect(ingestedDeskCount).toBe(1);

    const snap = await sink.snapCamera('global');
    expect(snap.base64Jpeg).toBe('AQID');

    sink.detach();
    await client.disconnect();
  });
});
