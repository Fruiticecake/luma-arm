import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  BOARD_DISCOVERY_DEFAULT_PORT,
  UDP_AUDIO_DEFAULT_PORT,
  ZENOH_KEYS,
  type ArmStateMsg,
  type DeskObjectsMsg,
} from '@luma/contracts';
import { decodeFlightArchiveZst, FlightRecorder } from '@luma/flight-recorder';
import {
  LumaBridgeClient,
  TCP_BRIDGE_DEFAULT_PORT,
  TcpJsonLineBridgeAdapter,
  UdpAudioSocket,
} from '@luma/luma-client';
import { resolveBoardEndpoint } from './board-discovery.js';

function parseArg(args: string[], flag: string): string | undefined {
  const idx = args.indexOf(flag);
  if (idx === -1 || idx + 1 >= args.length) return undefined;
  return args[idx + 1];
}

function parseIntArg(raw: string | undefined, fallback: number, name: string, max = 65535): number {
  if (raw === undefined || raw.trim() === '') return fallback;
  const val = Number.parseInt(raw, 10);
  if (!Number.isFinite(val) || val <= 0 || val > max) {
    throw new Error(`Invalid ${name}: "${raw}"`);
  }
  return val;
}

function sleep(ms: number): Promise<void> {
  return new Promise((r) => setTimeout(r, ms));
}

function pickSpotlightTarget(desk: DeskObjectsMsg | null): {
  x_mm: number;
  y_mm: number;
  source: string;
} {
  if (desk && Array.isArray(desk.items)) {
    for (const item of desk.items) {
      if (
        typeof item.x_mm === 'number' &&
        typeof item.y_mm === 'number' &&
        Number.isFinite(item.x_mm) &&
        Number.isFinite(item.y_mm) &&
        item.x_mm >= 80 &&
        Math.hypot(item.x_mm, item.y_mm) <= 250
      ) {
        return {
          x_mm: Math.round(item.x_mm * 10) / 10,
          y_mm: Math.round(item.y_mm * 10) / 10,
          source: `desk_objects:${item.label}`,
        };
      }
    }
  }
  return { x_mm: 210, y_mm: 20, source: 'fallback_safe_zone' };
}

async function main(): Promise<void> {
  const hostRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../..');
  const args = process.argv.slice(2);

  const rawBoardIp = parseArg(args, '--board-ip') ?? process.env.LUMA_BOARD_IP ?? '127.0.0.1';
  const fallbackBoardIp =
    parseArg(args, '--board-fallback-ip') ?? process.env.LUMA_BOARD_FALLBACK_IP ?? '127.0.0.1';
  const discoveryPort = parseIntArg(
    parseArg(args, '--discovery-port') ?? process.env.LUMA_DISCOVERY_PORT,
    BOARD_DISCOVERY_DEFAULT_PORT,
    '--discovery-port',
  );
  const defaultBridgePort = parseIntArg(
    parseArg(args, '--bridge-port') ?? process.env.LUMA_BRIDGE_PORT,
    TCP_BRIDGE_DEFAULT_PORT,
    '--bridge-port',
  );
  const defaultUdpAudioPort = parseIntArg(
    parseArg(args, '--udp-audio-port') ?? process.env.LUMA_UDP_AUDIO_PORT,
    UDP_AUDIO_DEFAULT_PORT,
    '--udp-audio-port',
  );
  const resolvedEndpoint = await resolveBoardEndpoint({
    boardIp: rawBoardIp,
    fallbackHost: fallbackBoardIp,
    discoveryPort,
    defaultTcpPort: defaultBridgePort,
    defaultUdpAudioPort,
  });
  const boardIp = resolvedEndpoint.host;
  const bridgePort = resolvedEndpoint.tcpPort;
  const udpAudioPort = resolvedEndpoint.udpAudioPort;
  const telemetryWaitMs = parseIntArg(
    parseArg(args, '--telemetry-wait-ms'),
    1500,
    '--telemetry-wait-ms',
    60_000,
  );
  const rpcTimeoutMs = parseIntArg(
    parseArg(args, '--rpc-timeout-ms'),
    12000,
    '--rpc-timeout-ms',
    60_000,
  );
  const leaseWaitMs = parseIntArg(
    parseArg(args, '--lease-wait-ms'),
    3500,
    '--lease-wait-ms',
    30_000,
  );
  const execute = args.includes('--execute');
  const stamp = new Date().toISOString().replace(/[:.]/g, '-');
  const outPath =
    parseArg(args, '--export-zst') ??
    parseArg(args, '--out') ??
    path.join(hostRoot, '.data', `verify-board-${stamp}.lumarec.zst`);

  const recorder = new FlightRecorder({ profile: 'stage-demo' });
  const adapter = new TcpJsonLineBridgeAdapter({ host: boardIp, port: bridgePort });
  const client = new LumaBridgeClient({
    adapter,
    initialEpoch: 1,
    rpcTimeoutMs,
    maxRetries: 0,
  });
  const udp = new UdpAudioSocket({
    localHost: '0.0.0.0',
    localPort: 0,
    remoteHost: boardIp,
    remotePort: udpAudioPort,
  });

  const telemetryCounts = new Map<string, number>();
  const latest: {
    armState: Partial<ArmStateMsg> | null;
    deskObjects: DeskObjectsMsg | null;
    bargeInTelemetry: Record<string, unknown> | null;
  } = {
    armState: null,
    deskObjects: null,
    bargeInTelemetry: null,
  };

  const decoder = new TextDecoder();
  await client.connect();
  const unsub = client.subscribeTelemetry(ZENOH_KEYS.telemetryAll, (pkt) => {
    telemetryCounts.set(pkt.keyExpr, (telemetryCounts.get(pkt.keyExpr) ?? 0) + 1);
    let data: Record<string, unknown> = {};
    try {
      data = JSON.parse(decoder.decode(pkt.payload)) as Record<string, unknown>;
    } catch {
      data = { raw: decoder.decode(pkt.payload) };
    }
    recorder.record('telemetry', data, { tsMs: pkt.timestampMs, key: pkt.keyExpr });
    if (pkt.keyExpr === ZENOH_KEYS.armState) {
      latest.armState = data as Partial<ArmStateMsg>;
    } else if (pkt.keyExpr === ZENOH_KEYS.deskObjects) {
      latest.deskObjects = data as unknown as DeskObjectsMsg;
    } else if (pkt.keyExpr === ZENOH_KEYS.audio && data.event === 'barge_in_flush') {
      latest.bargeInTelemetry = data;
    }
  });

  try {
    // 1. Wait briefly for incoming telemetry frames
    await sleep(telemetryWaitMs);

    // 2. Test snap_camera (read-only; ISS-016 UVC cold-open + warmup can take ~5.6s)
    const snapStart = Date.now();
    const snapResp = await client.snapCamera('global');
    const snapDtMs = Date.now() - snapStart;
    let snapHasImage = false;
    let snapB64Len = 0;
    try {
      const parsed = JSON.parse(snapResp.result_json) as { has_image?: boolean; jpeg_b64?: string };
      snapHasImage = Boolean(parsed.has_image);
      snapB64Len = parsed.jpeg_b64?.length ?? 0;
    } catch {
      // keep defaults
    }
    recorder.record('tool_rpc', {
      tool: 'snap_camera',
      code: snapResp.code,
      dt_ms: snapDtMs,
      has_image: snapHasImage,
      jpeg_b64_len: snapB64Len,
    });

    // 3. Verify SafetyGuard rejections (MUST be rejected with safety_violation)
    const zFloorResp = await client.spotlightPoint({ x_mm: 220, y_mm: 0, z_mm: 20 });
    recorder.record('safety', {
      test: 'z_floor_20mm',
      code: zFloorResp.code,
      message: zFloorResp.message,
    });

    const yawResp = await client.callTool(ZENOH_KEYS.toolExpressState, 'express_state', {
      gesture: 'look_at_speaker',
      yaw_deg: 40,
    });
    recorder.record('safety', {
      test: 'yaw_40deg',
      code: yawResp.code,
      message: yawResp.message,
    });

    // 4. Send 5 x 20ms "LUAU" UDP test frames + barge_in_flush
    await udp.bind();
    const framePcm = new Uint8Array(640); // 16kHz * 20ms * 2B PCM16 mono
    for (let i = 0; i < 5; i++) {
      await udp.sendFrame(framePcm);
      await sleep(20);
    }
    await udp.sendBargeInFlush();
    await sleep(300);

    // 5. Optional live physical motion checks (STRICTLY gated by --execute & supply_mv >= 10500)
    let liveOk = true;
    let liveResults: Record<string, unknown> = { skipped: true, reason: 'dry-run default' };
    if (execute) {
      const supplyMv =
        typeof latest.armState?.supply_mv === 'number' ? latest.armState.supply_mv : undefined;
      if (supplyMv !== undefined && supplyMv < 10500) {
        liveOk = false;
        liveResults = {
          skipped: true,
          reason: `supply_mv too low (${supplyMv}mV < 10500mV)`,
          supply_mv: supplyMv,
        };
        recorder.record('safety', {
          test: 'supply_mv_gate',
          supply_mv: supplyMv,
          min_mv: 10500,
          blocked: true,
        });
      } else {
        const lampOn = await client.expressState({ gesture: 'lamp_set', light_pct: 80 });
        recorder.record('cue', { tool: 'express_state:lamp_set_on', code: lampOn.code, message: lampOn.message });
        await sleep(600);

        const lampOff = await client.expressState({ gesture: 'lamp_set', light_pct: 0 });
        recorder.record('cue', { tool: 'express_state:lamp_set_off', code: lampOff.code, message: lampOff.message });

        const doubleNod = await client.expressState({ gesture: 'double_nod' });
        recorder.record('cue', { tool: 'express_state:double_nod', code: doubleNod.code, message: doubleNod.message });

        const target = pickSpotlightTarget(latest.deskObjects);
        const spotlightResp = await client.spotlightPoint({
          x_mm: target.x_mm,
          y_mm: target.y_mm,
          z_mm: 180,
          light_pct: 85,
          ttl_ms: 2500,
        });
        recorder.record('tool_rpc', {
          tool: 'spotlight_point',
          target,
          code: spotlightResp.code,
          message: spotlightResp.message,
        });

        await sleep(leaseWaitMs);
        const postLeaseArmState = latest.armState;
        recorder.record('telemetry', {
          event: 'post_lease_arm_state',
          arm_state: postLeaseArmState,
        });

        const homeResp = await client.runSkill('home');
        recorder.record('tool_rpc', { tool: 'run_skill:home', code: homeResp.code, message: homeResp.message });

        liveOk =
          lampOn.code === 'ok' &&
          lampOff.code === 'ok' &&
          doubleNod.code === 'ok' &&
          spotlightResp.code === 'ok' &&
          homeResp.code === 'ok';

        liveResults = {
          skipped: false,
          supply_mv: supplyMv ?? null,
          lamp_on: { code: lampOn.code, message: lampOn.message },
          lamp_off: { code: lampOff.code, message: lampOff.message },
          double_nod: { code: doubleNod.code, message: doubleNod.message },
          spotlight_point: {
            target,
            code: spotlightResp.code,
            message: spotlightResp.message,
          },
          post_lease_arm_state: postLeaseArmState,
          home: { code: homeResp.code, message: homeResp.message },
        };
      }
    }

    // 6. Export and verify `.lumarec.zst` blackbox archive
    fs.mkdirSync(path.dirname(outPath), { recursive: true });
    const zstBytes = recorder.exportZst();
    fs.writeFileSync(outPath, zstBytes);
    const decoded = decodeFlightArchiveZst(zstBytes);

    const passed =
      snapResp.code === 'ok' &&
      zFloorResp.code === 'safety_violation' &&
      yawResp.code === 'safety_violation' &&
      liveOk &&
      decoded.event_count > 0;

    console.log(
      JSON.stringify(
        {
          ok: passed,
          mode: execute ? 'execute' : 'dry-run',
          endpoint: adapter.endpoint,
          rpc_timeout_ms: rpcTimeoutMs,
          udp_audio_target: `${boardIp}:${udpAudioPort}`,
          telemetry_counts: Object.fromEntries(telemetryCounts.entries()),
          snap_camera: {
            code: snapResp.code,
            dt_ms: snapDtMs,
            has_image: snapHasImage,
            jpeg_b64_len: snapB64Len,
          },
          safety_rejects: {
            z_20mm: { code: zFloorResp.code, message: zFloorResp.message },
            yaw_40deg: { code: yawResp.code, message: yawResp.message },
          },
          udp_barge_in_telemetry: latest.bargeInTelemetry,
          live_motion: liveResults,
          archive: {
            path: outPath,
            compressed_bytes: zstBytes.byteLength,
            event_count: decoded.event_count,
          },
        },
        null,
        2,
      ),
    );

    if (!passed) {
      process.exitCode = 1;
    }
  } finally {
    unsub?.();
    await udp.close().catch(() => {});
    await client.disconnect().catch(() => {});
  }
}

main().catch((err) => {
  console.error('[verify:board] fatal:', err instanceof Error ? err.message : String(err));
  process.exit(1);
});
