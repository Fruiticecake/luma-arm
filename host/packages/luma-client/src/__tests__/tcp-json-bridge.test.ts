import net from 'node:net';
import { afterEach, describe, expect, it } from 'vitest';
import { ZENOH_KEYS } from '@luma/contracts';
import {
  LumaBridgeClient,
  LumaClientEmbodiedSink,
  TCP_BRIDGE_DEFAULT_PORT,
  TcpJsonLineBridgeAdapter,
} from '@luma/luma-client';

interface MockServerHandle {
  server: net.Server;
  port: number;
  clients: Set<net.Socket>;
  close: () => Promise<void>;
}

async function startMockTcpBridge(
  onQuery: (msg: Record<string, unknown>, socket: net.Socket) => void,
): Promise<MockServerHandle> {
  const clients = new Set<net.Socket>();
  const server = net.createServer((socket) => {
    clients.add(socket);
    socket.setEncoding('utf8');
    let buf = '';
    socket.on('data', (chunk: string) => {
      buf += chunk;
      let idx = buf.indexOf('\n');
      while (idx !== -1) {
        const line = buf.slice(0, idx).trim();
        buf = buf.slice(idx + 1);
        if (line) {
          onQuery(JSON.parse(line) as Record<string, unknown>, socket);
        }
        idx = buf.indexOf('\n');
      }
    });
    socket.on('close', () => clients.delete(socket));
  });

  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', () => resolve()));
  const { port } = server.address() as { port: number };

  return {
    server,
    port,
    clients,
    close: async () => {
      for (const s of clients) s.destroy();
      await new Promise<void>((resolve) => server.close(() => resolve()));
    },
  };
}

const handles: MockServerHandle[] = [];

afterEach(async () => {
  while (handles.length) {
    await handles.pop()!.close();
  }
});

describe('TcpJsonLineBridgeAdapter', () => {
  it('defaults to port 17447 and handles split/coalesced telemetry JSON lines', async () => {
    const mock = await startMockTcpBridge(() => {});
    handles.push(mock);

    const adapter = new TcpJsonLineBridgeAdapter({ host: '127.0.0.1', port: mock.port });
    expect(TCP_BRIDGE_DEFAULT_PORT).toBe(17447);

    const client = new LumaBridgeClient({ adapter });
    await client.connect();

    const sink = new LumaClientEmbodiedSink(client);
    const deskSeqs: number[] = [];
    const audioEvents: string[] = [];

    sink.attachMemoryTarget({
      ingestDeskObjects: (msg) => deskSeqs.push(msg.seq),
      ingestSceneState: () => {},
    });
    client.subscribeJsonTelemetry<{ event: string }>(ZENOH_KEYS.audio, (msg) => {
      audioEvents.push(msg.event);
    });

    const serverSock = [...mock.clients][0]!;
    const line1 = JSON.stringify({
      type: 'telemetry',
      key: ZENOH_KEYS.deskObjects,
      ts_ms: 1001,
      data: { timestamp_ms: 1001, seq: 7, camera_id: 0, items: [] },
    });
    const line2 = JSON.stringify({
      type: 'telemetry',
      key: ZENOH_KEYS.audio,
      ts_ms: 1002,
      data: { timestamp_ms: 1002, event: 'barge_in_flush', flushed_frames: 3 },
    });

    // Send malformed line, split line1 across chunks, and coalesce line2.
    serverSock.write('{bad json\n' + line1.slice(0, 30));
    await new Promise((r) => setTimeout(r, 15));
    serverSock.write(line1.slice(30) + '\n' + line2 + '\n');
    await new Promise((r) => setTimeout(r, 30));

    expect(deskSeqs).toEqual([7]);
    expect(audioEvents).toEqual(['barge_in_flush']);

    sink.detach();
    await client.disconnect();
  });

  it('serializes exact query wire format and maps ok/safety_violation/cancelled/deduplicated replies', async () => {
    const receivedQueries: Array<Record<string, unknown>> = [];
    const seenKeys = new Set<string>();
    const activeEpoch = 2;

    const mock = await startMockTcpBridge((msg, socket) => {
      receivedQueries.push(msg);
      const id = String(msg.id);
      const epoch = Number(msg.epoch);
      const cmdSeq = Number(msg.cmd_seq);
      const tool = String(msg.tool);
      const args = (msg.args ?? {}) as Record<string, unknown>;

      if (epoch < activeEpoch) {
        socket.write(
          JSON.stringify({
            type: 'reply',
            id,
            code: 'cancelled',
            deduplicated: false,
            message: 'Stale epoch rejected by ABA guard',
            result: {},
          }) + '\n',
        );
        return;
      }

      const dedupKey = `${epoch}:${cmdSeq}`;
      const isDup = seenKeys.has(dedupKey);
      seenKeys.add(dedupKey);

      if (tool === 'spotlight_point' && Number(args.z_mm ?? 120) < 60) {
        socket.write(
          JSON.stringify({
            type: 'reply',
            id,
            code: 'safety_violation',
            deduplicated: isDup,
            message: 'Z below 60mm safety floor',
            result: {},
          }) + '\n',
        );
        return;
      }

      if (tool === 'express_state' && Number(args.yaw_deg ?? 0) > 28) {
        socket.write(
          JSON.stringify({
            type: 'reply',
            id,
            code: 'safety_violation',
            deduplicated: isDup,
            message: 'yaw_deg exceeds +28 deg',
            result: {},
          }) + '\n',
        );
        return;
      }

      if (tool === 'snap_camera') {
        socket.write(
          JSON.stringify({
            type: 'reply',
            id,
            code: 'ok',
            deduplicated: isDup,
            message: 'ok',
            result: { ok: true, camera: args.camera, has_image: true, jpeg_b64: 'AQID' },
          }) + '\n',
        );
        return;
      }

      socket.write(
        JSON.stringify({
          type: 'reply',
          id,
          code: 'not_found',
          deduplicated: false,
          message: 'Unknown tool',
          result: {},
        }) + '\n',
      );
    });
    handles.push(mock);

    const adapter = new TcpJsonLineBridgeAdapter({ host: '127.0.0.1', port: mock.port });
    const client = new LumaBridgeClient({ adapter, initialEpoch: 1, maxRetries: 0 });
    await client.connect();

    // 1. Stale epoch rejected with 'cancelled'
    const stale = await client.snapCamera('global');
    expect(stale.code).toBe('cancelled');
    expect(receivedQueries[0]).toMatchObject({
      type: 'query',
      epoch: 1,
      cmd_seq: 1,
      key: ZENOH_KEYS.toolSnapCamera,
      tool: 'snap_camera',
      args: { camera: 'global' },
    });
    expect(typeof receivedQueries[0]!.id).toBe('string');
    expect(typeof receivedQueries[0]!.issued_ms).toBe('number');

    // 2. Advance epoch and verify ok snap_camera + base64 extraction
    client.advanceEpoch(2);
    const snap = await client.snapCamera('global');
    expect(snap.code).toBe('ok');
    expect(JSON.parse(snap.result_json)).toMatchObject({ has_image: true, jpeg_b64: 'AQID' });

    // 3. SafetyGuard rejections (Z=20mm, yaw=40°)
    const zFail = await client.spotlightPoint({ x_mm: 220, y_mm: 0, z_mm: 20 });
    expect(zFail.code).toBe('safety_violation');

    const yawFail = await client.callTool(ZENOH_KEYS.toolExpressState, 'express_state', {
      gesture: 'look_at_speaker',
      yaw_deg: 40,
    });
    expect(yawFail.code).toBe('safety_violation');

    // 4. Dedup check via direct adapter query with identical (epoch, cmd_seq)
    const dup = await adapter.query(
      {
        epoch: 2,
        cmd_seq: 2,
        key_expr: ZENOH_KEYS.toolSnapCamera,
        tool_name: 'snap_camera',
        args_json: JSON.stringify({ camera: 'global' }),
        issued_ms: Date.now(),
      },
      1000,
    );
    expect(dup.code).toBe('ok');
    expect(dup.deduplicated).toBe(true);

    // 5. not_found code passes through cleanly
    const unknown = await client.callTool('luma/v3/agent/tool/nope', 'nope', {});
    expect(unknown.code).toBe('not_found');

    await client.disconnect();
  });

  it('returns timeout and retries with a new id while keeping (epoch, cmd_seq), and handles mid-flight close', async () => {
    let attempts = 0;
    const mock = await startMockTcpBridge((msg, socket) => {
      attempts += 1;
      if (attempts === 1) {
        // Drop first attempt to trigger timeout.
        return;
      }
      if (attempts === 2) {
        socket.write(
          JSON.stringify({
            type: 'reply',
            id: msg.id,
            code: 'ok',
            deduplicated: false,
            message: 'ok on retry',
            result: { attempt: attempts },
          }) + '\n',
        );
        return;
      }
      // Close socket mid-flight on 3rd attempt.
      socket.destroy();
    });
    handles.push(mock);

    const adapter = new TcpJsonLineBridgeAdapter({ host: '127.0.0.1', port: mock.port });
    const client = new LumaBridgeClient({ adapter, rpcTimeoutMs: 120, maxRetries: 1 });
    await client.connect();

    const retried = await client.snapCamera('wrist');
    expect(retried.code).toBe('ok');
    expect(JSON.parse(retried.result_json)).toEqual({ attempt: 2 });

    const dropped = await client.snapCamera('global');
    expect(dropped.code).toBe('not_connected');
    expect(adapter.isConnected).toBe(false);

    await client.disconnect();
  });
});
