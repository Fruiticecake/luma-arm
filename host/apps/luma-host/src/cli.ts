import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  BOARD_DISCOVERY_DEFAULT_PORT,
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
  UdpAudioSocket,
} from '@luma/luma-client';
import { StageConsoleServer } from '@luma/stage-console';
import { AudioRouter } from '@luma/voice-hub';
import { loadEnvLocal } from './env-loader.js';
import { resolveBoardEndpoint } from './board-discovery.js';
import { UdpAudioBridgeEndpoint } from './udp-audio-endpoint.js';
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
  const audioArg = (parseArg(args, '--audio') ??
    process.env.LUMA_AUDIO_MODE ??
    (profileArg === 'stage-demo' ? 'stage-ptt' : 'embodied-farfield')) as AudioSourceMode;
  const wakeWindowMs = parseIntArg(
    parseArg(args, '--wake-window-ms') ?? process.env.LUMA_WAKE_WINDOW_MS,
    15000,
    '--wake-window-ms',
  );
  const bridgeMode = parseBridgeMode(parseArg(args, '--bridge') ?? process.env.LUMA_BRIDGE_MODE);
  const rawBoardIp = parseArg(args, '--board-ip') ?? process.env.LUMA_BOARD_IP;
  const fallbackBoardIp =
    parseArg(args, '--board-fallback-ip') ?? process.env.LUMA_BOARD_FALLBACK_IP;
  const discoveryPort = parseIntArg(
    parseArg(args, '--discovery-port') ?? process.env.LUMA_DISCOVERY_PORT,
    BOARD_DISCOVERY_DEFAULT_PORT,
    '--discovery-port',
  );
  let bridgePort = parseIntArg(
    parseArg(args, '--bridge-port') ?? process.env.LUMA_BRIDGE_PORT,
    TCP_BRIDGE_DEFAULT_PORT,
    '--bridge-port',
  );
  let udpAudioPort = parseIntArg(
    parseArg(args, '--udp-audio-port') ?? process.env.LUMA_UDP_AUDIO_PORT,
    UDP_AUDIO_DEFAULT_PORT,
    '--udp-audio-port',
  );
  let boardIp = rawBoardIp;
  const consolePortRaw = parseArg(args, '--console-port') ?? process.env.LUMA_CONSOLE_PORT;
  const consolePort =
    consolePortRaw !== undefined ? parseIntArg(consolePortRaw, 0, '--console-port') : undefined;
  const dryRun = args.includes('--dry-run');

  const demoWorkspacePath = path.join(repoRoot, 'examples', 'demo-workspace');

  let lumaClient: LumaBridgeClient | undefined;
  let udpAudioEndpoint: UdpAudioBridgeEndpoint | undefined;
  let embodiedSink: EmbodiedActionSink = new DryRunEmbodiedSink();
  const audioRouter = new AudioRouter({ initialMode: audioArg });

  if (bridgeMode === 'tcp') {
    const resolved = await resolveBoardEndpoint({
      boardIp: rawBoardIp ?? 'auto',
      fallbackHost: fallbackBoardIp,
      discoveryPort,
      defaultTcpPort: bridgePort,
      defaultUdpAudioPort: udpAudioPort,
    });
    boardIp = resolved.host;
    if (resolved.source === 'discovered') {
      bridgePort = resolved.tcpPort;
      udpAudioPort = resolved.udpAudioPort;
    }
    const adapter = new TcpJsonLineBridgeAdapter({ host: boardIp, port: bridgePort });
    lumaClient = new LumaBridgeClient({ adapter });
    await lumaClient.connect();
    embodiedSink = new LumaClientEmbodiedSink(lumaClient);

    if (!dryRun) {
      const udpSocket = new UdpAudioSocket({
        localHost: '0.0.0.0',
        localPort: 0,
        remoteHost: boardIp.trim(),
        remotePort: udpAudioPort,
      });
      udpAudioEndpoint = new UdpAudioBridgeEndpoint({
        udpSocket,
        audioRouter,
      });
      await udpAudioEndpoint.start();
      audioRouter.setSource('embodied-farfield', udpAudioEndpoint);
      audioRouter.setSink('embodied-farfield', udpAudioEndpoint);
      audioRouter.setSource('stage-ptt', udpAudioEndpoint);
      audioRouter.setSink('stage-ptt', udpAudioEndpoint);
      audioRouter.setSource('stage-headset', udpAudioEndpoint);
      audioRouter.setSink('stage-headset', udpAudioEndpoint);
    }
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
  const orchestratorHolder: { current?: DualBrainOrchestrator } = {};

  if (consolePort !== undefined) {
    flightRecorder = new FlightRecorder({
      profile: profileArg,
    });
    stageConsole = new StageConsoleServer({
      port: consolePort,
      recorder: flightRecorder,
      onControlCommand: (cmd) => {
        const orch = orchestratorHolder.current;
        if (!orch) return;
        if (cmd.action === 'set_audio_mode' && cmd.mode) {
          orch.voiceHub.switchAudioMode(cmd.mode);
        } else if (cmd.action === 'set_ptt' && typeof cmd.pressed === 'boolean') {
          orch.voiceHub.setPttPressed(cmd.pressed);
        }
      },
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
    audioRouter,
    mossApiKey: process.env.MOSS_API_KEY,
    voiceName: process.env.MOSS_VOICE_NAME,
    dryRun,
    embodiedSink,
    flightRecorder,
    stageConsole,
  });
  orchestratorHolder.current = orchestrator;

  if (lumaClient) {
    const decoder = new TextDecoder();
    unsubTelemetry = lumaClient.subscribeTelemetry(ZENOH_KEYS.telemetryAll, (pkt) => {
      let data: Record<string, unknown> = {};
      try {
        data = JSON.parse(decoder.decode(pkt.payload)) as Record<string, unknown>;
      } catch {
        data = { raw: decoder.decode(pkt.payload) };
      }
      // Auto-open wake window in stage-ptt mode when ListenGo R1 detects "你好露玛"!
      if (
        pkt.keyExpr === ZENOH_KEYS.audio &&
        data.event === 'doa_wakeup' &&
        wakeWindowMs > 0
      ) {
        audioRouter.openWakeWindow(wakeWindowMs);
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
    if (udpAudioEndpoint) {
      await udpAudioEndpoint.stop().catch(() => {});
    }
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
