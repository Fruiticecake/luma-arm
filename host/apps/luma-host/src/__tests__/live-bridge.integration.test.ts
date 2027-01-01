import net from 'node:net';
import os from 'node:os';
import path from 'node:path';
import fs from 'node:fs';
import { execFile } from 'node:child_process';
import { promisify } from 'node:util';
import dgram from 'node:dgram';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it } from 'vitest';
import { decodeUdpAudioHeader, UDP_AUDIO_FLAG_BARGE_IN_FLUSH, ZENOH_KEYS } from '@luma/contracts';
import { decodeFlightArchiveZst, FlightRecorder } from '@luma/flight-recorder';
import {
  LumaBridgeClient,
  LumaClientEmbodiedSink,
  TcpJsonLineBridgeAdapter,
} from '@luma/luma-client';
import { StageConsoleServer } from '@luma/stage-console';
import { DualBrainOrchestrator } from '@luma/host';

const execFileAsync = promisify(execFile);
const here = path.dirname(fileURLToPath(import.meta.url));
const hostRoot = path.resolve(here, '../../../..');
const demoWorkspaceDir = path.resolve(hostRoot, '..', 'examples', 'demo-workspace');

const cleanupFns: Array<() => Promise<void> | void> = [];

afterEach(async () => {
  while (cleanupFns.length) {
    await cleanupFns.pop()!();
  }
});

describe('@luma/host live bridge wiring', () => {
  it('auto-attaches LumaClientEmbodiedSink to DeskMemoryStore and records DualBrainEvents', async () => {
    const clients = new Set<net.Socket>();
    const server = net.createServer((socket) => {
      clients.add(socket);
      socket.on('close', () => clients.delete(socket));
    });
    await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', () => resolve()));
    const { port } = server.address() as { port: number };

    const recorder = new FlightRecorder({ profile: 'stage-demo' });
    const stageConsole = new StageConsoleServer({ port: 0, recorder });
    const consoleInfo = await stageConsole.start();
    const orchDir = fs.mkdtempSync(path.join(os.tmpdir(), 'luma-live-bridge-'));

    cleanupFns.push(async () => {
      await stageConsole.stop().catch(() => {});
      for (const s of clients) s.destroy();
      await new Promise<void>((resolve) => server.close(() => resolve()));
      fs.rmSync(orchDir, { recursive: true, force: true });
    });

    const adapter = new TcpJsonLineBridgeAdapter({ host: '127.0.0.1', port });
    const client = new LumaBridgeClient({ adapter });
    await client.connect();
    const sink = new LumaClientEmbodiedSink(client);

    const orch = new DualBrainOrchestrator({
      profile: 'stage-demo',
      demoWorkspacePath: demoWorkspaceDir,
      orchWorkspaceRoot: orchDir,
      dryRun: true,
      embodiedSink: sink,
      flightRecorder: recorder,
      stageConsole,
    });

    expect(consoleInfo.url).toContain('http://127.0.0.1:');
    await orch.start();

    try {
      const sock = [...clients][0]!;
      sock.write(
        JSON.stringify({
          type: 'telemetry',
          key: ZENOH_KEYS.deskObjects,
          ts_ms: 2000,
          data: {
            timestamp_ms: 2000,
            seq: 1,
            camera_id: 0,
            items: [{ label: 'orange_bottle', u_norm: 0.5, v_norm: 0.5, confidence: 0.95, x_mm: 245, y_mm: -12 }],
          },
        }) + '\n',
      );
      await new Promise((r) => setTimeout(r, 40));

      const mem = orch.deskMemory.queryDeskMemory('橙色瓶子', 2100);
      expect(mem.objects.length).toBe(1);
      expect(mem.objects[0]!.x_mm).toBe(245);
    } finally {
      await orch.stop();
      await client.disconnect();
    }
  });

  it('runs verify-board.ts smoke tool in dry-run mode against mock TCP+UDP board', async () => {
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
            const msg = JSON.parse(line) as Record<string, unknown>;
            const tool = String(msg.tool ?? '');
            const args = (msg.args ?? {}) as Record<string, unknown>;
            if (tool === 'snap_camera') {
              socket.write(
                JSON.stringify({
                  type: 'reply',
                  id: msg.id,
                  code: 'ok',
                  deduplicated: false,
                  message: 'ok',
                  result: { ok: true, camera: args.camera, has_image: true, jpeg_b64: 'AQID' },
                }) + '\n',
              );
            } else if (
              (tool === 'spotlight_point' && Number(args.z_mm ?? 120) < 60) ||
              (tool === 'express_state' && Number(args.yaw_deg ?? 0) > 28)
            ) {
              socket.write(
                JSON.stringify({
                  type: 'reply',
                  id: msg.id,
                  code: 'safety_violation',
                  deduplicated: false,
                  message: 'blocked by mock SafetyGuard',
                  result: {},
                }) + '\n',
              );
            }
          }
          idx = buf.indexOf('\n');
        }
      });
      socket.on('close', () => clients.delete(socket));

      // Emit one arm_state telemetry packet on connect
      socket.write(
        JSON.stringify({
          type: 'telemetry',
          key: ZENOH_KEYS.armState,
          ts_ms: Date.now(),
          data: { supply_mv: 12050, link_ok: true, dry_run: true },
        }) + '\n',
      );
    });

    const udpServer = dgram.createSocket('udp4');
    let udpFrames = 0;
    udpServer.on('message', (buf) => {
      const hdr = decodeUdpAudioHeader(new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength));
      udpFrames += 1;
      if ((hdr.flags & UDP_AUDIO_FLAG_BARGE_IN_FLUSH) !== 0) {
        for (const s of clients) {
          s.write(
            JSON.stringify({
              type: 'telemetry',
              key: ZENOH_KEYS.audio,
              ts_ms: Date.now(),
              data: { event: 'barge_in_flush', flush_latency_ms: 1.2, flushed_frames: udpFrames - 1 },
            }) + '\n',
          );
        }
      }
    });

    await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', () => resolve()));
    await new Promise<void>((resolve) => udpServer.bind(0, '127.0.0.1', () => resolve()));
    const tcpPort = (server.address() as { port: number }).port;
    const udpPort = (udpServer.address() as { port: number }).port;
    const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), 'luma-verify-'));
    const outPath = path.join(tmpDir, 'smoke.lumarec.zst');

    cleanupFns.push(async () => {
      await new Promise<void>((resolve) => udpServer.close(() => resolve()));
      for (const s of clients) s.destroy();
      await new Promise<void>((resolve) => server.close(() => resolve()));
      fs.rmSync(tmpDir, { recursive: true, force: true });
    });

    const tsxBin = path.join(hostRoot, 'node_modules', 'tsx', 'dist', 'cli.mjs');
    const scriptPath = path.join(hostRoot, 'apps', 'luma-host', 'src', 'verify-board.ts');
    const { stdout } = await execFileAsync(process.execPath, [
      tsxBin,
      scriptPath,
      '--board-ip',
      '127.0.0.1',
      '--bridge-port',
      String(tcpPort),
      '--udp-audio-port',
      String(udpPort),
      '--telemetry-wait-ms',
      '120',
      '--out',
      outPath,
    ]);

    const summary = JSON.parse(stdout) as {
      ok: boolean;
      mode: string;
      snap_camera: { code: string; has_image: boolean };
      safety_rejects: { z_20mm: { code: string }; yaw_40deg: { code: string } };
      udp_barge_in_telemetry: { event: string } | null;
      live_motion: { skipped: boolean };
      archive: { event_count: number };
    };

    expect(summary.ok).toBe(true);
    expect(summary.mode).toBe('dry-run');
    expect(summary.snap_camera).toMatchObject({ code: 'ok', has_image: true });
    expect(summary.safety_rejects.z_20mm.code).toBe('safety_violation');
    expect(summary.safety_rejects.yaw_40deg.code).toBe('safety_violation');
    expect(summary.udp_barge_in_telemetry?.event).toBe('barge_in_flush');
    expect(summary.live_motion.skipped).toBe(true);
    expect(udpFrames).toBe(6);

    const decoded = decodeFlightArchiveZst(fs.readFileSync(outPath));
    expect(decoded.event_count).toBe(summary.archive.event_count);
  });

  it('runs verify-board.ts --execute Phase B sequence with --export-zst and --lease-wait-ms', async () => {
    const clients = new Set<net.Socket>();
    const calls: Array<{ tool: string; args: Record<string, unknown> }> = [];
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
            const msg = JSON.parse(line) as Record<string, unknown>;
            const tool = String(msg.tool ?? '');
            const args = (msg.args ?? {}) as Record<string, unknown>;
            calls.push({ tool, args });
            if (tool === 'snap_camera') {
              socket.write(
                JSON.stringify({
                  type: 'reply',
                  id: msg.id,
                  code: 'ok',
                  deduplicated: false,
                  message: 'ok',
                  result: { ok: true, camera: args.camera, has_image: true, jpeg_b64: 'AQID' },
                }) + '\n',
              );
            } else if (
              (tool === 'spotlight_point' && Number(args.z_mm ?? 120) < 60) ||
              (tool === 'express_state' && Number(args.yaw_deg ?? 0) > 28)
            ) {
              socket.write(
                JSON.stringify({
                  type: 'reply',
                  id: msg.id,
                  code: 'safety_violation',
                  deduplicated: false,
                  message: 'blocked by mock SafetyGuard',
                  result: {},
                }) + '\n',
              );
            } else {
              socket.write(
                JSON.stringify({
                  type: 'reply',
                  id: msg.id,
                  code: 'ok',
                  deduplicated: false,
                  message: 'ok',
                  result: { ok: true },
                }) + '\n',
              );
            }
          }
          idx = buf.indexOf('\n');
        }
      });
      socket.on('close', () => clients.delete(socket));

      socket.write(
        JSON.stringify({
          type: 'telemetry',
          key: ZENOH_KEYS.armState,
          ts_ms: Date.now(),
          data: { supply_mv: 12357, link_ok: true, dry_run: false },
        }) + '\n',
      );
      socket.write(
        JSON.stringify({
          type: 'telemetry',
          key: ZENOH_KEYS.deskObjects,
          ts_ms: Date.now(),
          data: {
            timestamp_ms: Date.now(),
            seq: 1,
            camera_id: 0,
            items: [{ label: 'orange_bottle', u_norm: 0.5, v_norm: 0.5, confidence: 0.9, x_mm: 195, y_mm: -15 }],
          },
        }) + '\n',
      );
    });

    const udpServer = dgram.createSocket('udp4');
    await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', () => resolve()));
    await new Promise<void>((resolve) => udpServer.bind(0, '127.0.0.1', () => resolve()));
    const tcpPort = (server.address() as { port: number }).port;
    const udpPort = (udpServer.address() as { port: number }).port;
    const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), 'luma-verify-exec-'));
    const outPath = path.join(tmpDir, 'exec.lumarec.zst');

    cleanupFns.push(async () => {
      await new Promise<void>((resolve) => udpServer.close(() => resolve()));
      for (const s of clients) s.destroy();
      await new Promise<void>((resolve) => server.close(() => resolve()));
      fs.rmSync(tmpDir, { recursive: true, force: true });
    });

    const tsxBin = path.join(hostRoot, 'node_modules', 'tsx', 'dist', 'cli.mjs');
    const scriptPath = path.join(hostRoot, 'apps', 'luma-host', 'src', 'verify-board.ts');
    const { stdout } = await execFileAsync(process.execPath, [
      tsxBin,
      scriptPath,
      '--board-ip',
      '127.0.0.1',
      '--bridge-port',
      String(tcpPort),
      '--udp-audio-port',
      String(udpPort),
      '--telemetry-wait-ms',
      '100',
      '--rpc-timeout-ms',
      '12000',
      '--lease-wait-ms',
      '50',
      '--execute',
      '--export-zst',
      outPath,
    ]);

    const summary = JSON.parse(stdout) as {
      ok: boolean;
      mode: string;
      rpc_timeout_ms: number;
      live_motion: {
        skipped: boolean;
        supply_mv: number;
        lamp_on: { code: string };
        lamp_off: { code: string };
        double_nod: { code: string };
        spotlight_point: { target: { x_mm: number; y_mm: number; source: string }; code: string };
        post_lease_arm_state: { supply_mv: number } | null;
        home: { code: string };
      };
      archive: { event_count: number };
    };

    expect(summary.ok).toBe(true);
    expect(summary.mode).toBe('execute');
    expect(summary.rpc_timeout_ms).toBe(12000);
    expect(summary.live_motion.skipped).toBe(false);
    expect(summary.live_motion.supply_mv).toBe(12357);
    expect(summary.live_motion.lamp_on.code).toBe('ok');
    expect(summary.live_motion.lamp_off.code).toBe('ok');
    expect(summary.live_motion.double_nod.code).toBe('ok');
    expect(summary.live_motion.spotlight_point.target).toEqual({
      x_mm: 195,
      y_mm: -15,
      source: 'desk_objects:orange_bottle',
    });
    expect(summary.live_motion.post_lease_arm_state?.supply_mv).toBe(12357);
    expect(summary.live_motion.home.code).toBe('ok');
    expect(calls.map((c) => c.tool)).toEqual([
      'snap_camera',
      'spotlight_point',
      'express_state',
      'express_state',
      'express_state',
      'express_state',
      'spotlight_point',
      'run_skill',
    ]);
    expect(fs.existsSync(outPath)).toBe(true);
  });
});
