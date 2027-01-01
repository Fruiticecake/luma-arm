import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  UDP_AUDIO_DEFAULT_PORT,
  ZENOH_KEYS,
  type AudioSourceMode,
  type RuntimeProfile,
} from '@luma/contracts';
import { FlightRecorder } from '@luma/flight-recorder';
import {
  buildZenohdSidecarConfig,
  LumaBridgeClient,
  LumaClientEmbodiedSink,
  TCP_BRIDGE_DEFAULT_PORT,
  TcpJsonLineBridgeAdapter,
} from '@luma/luma-client';
import { StageConsoleServer } from '@luma/stage-console';
import { loadEnvLocal } from './env-loader.js';
import {
  DualBrainOrchestrator,
  DryRunEmbodiedSink,
  type EmbodiedActionSink,
} from './dual-brain-orchestrator.js';

type BridgeMode = 'dry-run' | 'tcp' | 'zenoh';

function parseArg(args: string[], flag: string): string | undefined {
  const idx = args.indexOf(flag);
  if (idx === -1 || idx + 1 >= args.length) return undefined;
  return args[idx + 1];
}

function parseIntArg(raw: string | undefined, fallback: number, name: string): number {
  if (raw === undefined || raw.trim() === '') return fallback;
  const val = Number.parseInt(raw, 10);
  if (!Number.isFinite(val) || val < 0 || val > 65535) {
    throw new Error(`Invalid ${name}: "${raw}"`);
  }
  return val;
}

function parseBridgeMode(raw: string | undefined): BridgeMode {
  const mode = (raw ?? 'dry-run').trim();
  if (mode === 'dry-run' || mode === 'tcp' || mode === 'zenoh') return mode;
  throw new Error(`Invalid --bridge mode "${mode}" (expected dry-run|tcp|zenoh)`);
}

async function main(): Promise<void> {
  const hostRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../..');
  const repoRoot = path.resolve(hostRoot, '..');
  loadEnvLocal(path.join(hostRoot, '.env.local'));

  const args = process.argv.slice(2);
  const profileArg = (parseArg(args, '--profile') ?? process.env.LUMA_PROFILE ?? 'stage-demo') as RuntimeProfile;
  const workspaceArg = parseArg(args, '--workspace') ?? process.env.LUMA_HOME_WORKSPACE;
  const audioArg = (parseArg(args, '--audio') ?? process.env.LUMA_AUDIO_MODE ?? 'stage-headset') as AudioSourceMode;
  const bridgeMode = parseBridgeMode(parseArg(args, '--bridge') ?? process.env.LUMA_BRIDGE_MODE);
  const boardIp = parseArg(args, '--board-ip') ?? process.env.LUMA_BOARD_IP;
  const bridgePort = parseIntArg(
    parseArg(args, '--bridge-port') ?? process.env.LUMA_BRIDGE_PORT,
    TCP_BRIDGE_DEFAULT_PORT,
    '--bridge-port',
  );
  const udpAudioPort = parseIntArg(
    parseArg(args, '--udp-audio-port') ?? process.env.LUMA_UDP_AUDIO_PORT,
    UDP_AUDIO_DEFAULT_PORT,
    '--udp-audio-port',
  );
  const consolePortRaw = parseArg(args, '--console-port') ?? process.env.LUMA_CONSOLE_PORT;
  const consolePort =
    consolePortRaw !== undefined ? parseIntArg(consolePortRaw, 0, '--console-port') : undefined;
  const dryRun = args.includes('--dry-run');

  const demoWorkspacePath = path.join(repoRoot, 'examples', 'demo-workspace');

  let lumaClient: LumaBridgeClient | undefined;
  let embodiedSink: EmbodiedActionSink = new DryRunEmbodiedSink();

  if (bridgeMode === 'tcp') {
    if (!boardIp || !boardIp.trim()) {
      throw new Error('--bridge tcp requires --board-ip <ip> (e.g. 192.168.1.48)');
    }
    const adapter = new TcpJsonLineBridgeAdapter({ host: boardIp, port: bridgePort });
    lumaClient = new LumaBridgeClient({ adapter });
    await lumaClient.connect();
    embodiedSink = new LumaClientEmbodiedSink(lumaClient);
  } else if (bridgeMode === 'zenoh') {
    const targetIp = boardIp?.trim() || 'luma-arm.local';
    const sidecarCfg = buildZenohdSidecarConfig({
      fallbackPeerEndpoint: `tcp/${targetIp}:${bridgePort}`,
    });
    const localZenohd = path.join(hostRoot, '.bin', 'zenohd.exe');
    const hasZenohd = fs.existsSync(localZenohd);
    throw new Error(
      `--bridge zenoh requires @eclipse-zenoh/zenoh-ts adapter (not installed in Stage 1). ` +
        `zenohd_local=${hasZenohd ? localZenohd : 'missing'} sidecar_ws=${sidecarCfg.plugins.remote_api.websocket_port} ` +
        `peer=${sidecarCfg.connect.endpoints[0]}. Use --bridge tcp for Stage 1 live board link.`,
    );
  }

  let flightRecorder: FlightRecorder | undefined;
  let stageConsole: StageConsoleServer | undefined;
  let consoleUrl: string | undefined;
  let unsubTelemetry: (() => void) | undefined;

  if (consolePort !== undefined) {
    flightRecorder = new FlightRecorder({
      profile: profileArg,
    });
    stageConsole = new StageConsoleServer({
      port: consolePort,
      recorder: flightRecorder,
    });
    const info = await stageConsole.start();
    consoleUrl = info.url;
  }

  const orchestrator = new DualBrainOrchestrator({
    profile: profileArg,
    workspacePath: workspaceArg,
    demoWorkspacePath,
    redactHomePath: profileArg === 'stage-demo' ? process.env.LUMA_HOME_WORKSPACE : undefined,
    audioMode: audioArg,
    mossApiKey: process.env.MOSS_API_KEY,
    voiceName: process.env.MOSS_VOICE_NAME,
    dryRun,
    embodiedSink,
    flightRecorder,
    stageConsole,
  });

  if (lumaClient && (flightRecorder || stageConsole)) {
    const decoder = new TextDecoder();
    unsubTelemetry = lumaClient.subscribeTelemetry(ZENOH_KEYS.telemetryAll, (pkt) => {
      let data: Record<string, unknown> = {};
      try {
        data = JSON.parse(decoder.decode(pkt.payload)) as Record<string, unknown>;
      } catch {
        data = { raw: decoder.decode(pkt.payload) };
      }
      flightRecorder?.record('telemetry', data, { tsMs: pkt.timestampMs, key: pkt.keyExpr });
      stageConsole?.broadcast({
        type: 'telemetry',
        key: pkt.keyExpr,
        ts_ms: pkt.timestampMs,
        data,
      });
    });
  }

  orchestrator.on('event', (evt) => {
    console.log(JSON.stringify(evt));
  });

  const result = await orchestrator.start();
  console.log(
    `[luma-host] started profile=${profileArg} root=${orchestrator.profileGuard.getPublicRootLabel()} ` +
      `audio=${orchestrator.audioRouter.currentMode} bridge=${bridgeMode} ` +
      `board=${boardIp ?? 'none'}:${bridgePort} udp_audio=${udpAudioPort} ` +
      `console=${consoleUrl ?? 'off'} l1_bytes=${result.l1Bytes} dry_run=${dryRun}`,
  );

  const cleanup = async () => {
    unsubTelemetry?.();
    await orchestrator.stop();
    if (lumaClient) {
      await lumaClient.disconnect().catch(() => {});
    }
    if (stageConsole) {
      await stageConsole.stop().catch(() => {});
    }
  };

  if (dryRun) {
    await cleanup();
    return;
  }

  const shutdown = async () => {
    console.log('\n[luma-host] shutting down...');
    await cleanup();
    process.exit(0);
  };
  process.once('SIGINT', () => void shutdown());
  process.once('SIGTERM', () => void shutdown());
}

main().catch((err) => {
  console.error('[luma-host] fatal:', err instanceof Error ? err.message : String(err));
  process.exit(1);
});
