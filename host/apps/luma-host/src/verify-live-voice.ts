import { execFile } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { promisify } from 'node:util';
import {
  UDP_AUDIO_DEFAULT_PORT,
  ZENOH_KEYS,
  type AudioSourceMode,
  type DualBrainEvent,
} from '@luma/contracts';
import { FlightRecorder } from '@luma/flight-recorder';
import {
  LumaBridgeClient,
  LumaClientEmbodiedSink,
  TCP_BRIDGE_DEFAULT_PORT,
  TcpJsonLineBridgeAdapter,
  UdpAudioSocket,
} from '@luma/luma-client';
import { MockWorkerExecutor } from '@luma/orch-bridge';
import { StageConsoleServer } from '@luma/stage-console';
import {
  AudioRouter,
  DEFAULT_MOSS_VOICE_NAME,
  downsamplePcm16Mono,
  MossLiveVoiceProvider,
  UPLINK_FRAME_BYTES_20MS,
  UPLINK_SAMPLE_RATE,
  type IAudioSource,
} from '@luma/voice-hub';
import { DualBrainOrchestrator } from './dual-brain-orchestrator.js';
import { loadEnvLocal } from './env-loader.js';
import { UdpAudioBridgeEndpoint } from './udp-audio-endpoint.js';

const execFileAsync = promisify(execFile);

type StimMode = 'none' | 'demo' | 'board-speaker';

function sleep(ms: number): Promise<void> {
  return new Promise((r) => setTimeout(r, ms));
}

function parseArg(args: string[], flag: string): string | undefined {
  const idx = args.indexOf(flag);
  if (idx === -1 || idx + 1 >= args.length) return undefined;
  return args[idx + 1];
}

function parseIntArg(raw: string | undefined, fallback: number, name: string): number {
  if (raw === undefined || raw.trim() === '') return fallback;
  const val = Number.parseInt(raw, 10);
  if (!Number.isFinite(val) || val < 0) {
    throw new Error(`Invalid ${name}: "${raw}"`);
  }
  return val;
}

/**
 * Parses a standard 16-bit PCM RIFF/WAVE file and downsamples it to 16,000 Hz mono S16LE
 * using `@luma/voice-hub`'s anti-aliased resampler.
 */
function decodeWavToPcm16kMono(filePath: string): {
  pcm16k: Uint8Array;
  srcSampleRate: number;
  durationMs: number;
} {
  const buf = fs.readFileSync(filePath);
  if (
    buf.byteLength < 44 ||
    buf.toString('ascii', 0, 4) !== 'RIFF' ||
    buf.toString('ascii', 8, 12) !== 'WAVE'
  ) {
    throw new Error(`Invalid RIFF/WAVE header in ${filePath}`);
  }

  let audioFormat = 0;
  let numChannels = 0;
  let sampleRate = 0;
  let bitsPerSample = 0;
  let dataSlice: Uint8Array | null = null;

  let offset = 12;
  while (offset + 8 <= buf.byteLength) {
    const chunkId = buf.toString('ascii', offset, offset + 4);
    const chunkSize = buf.readUInt32LE(offset + 4);
    const dataStart = offset + 8;
    const dataEnd = Math.min(buf.byteLength, dataStart + chunkSize);

    if (chunkId === 'fmt ' && chunkSize >= 16) {
      audioFormat = buf.readUInt16LE(dataStart);
      numChannels = buf.readUInt16LE(dataStart + 2);
      sampleRate = buf.readUInt32LE(dataStart + 4);
      bitsPerSample = buf.readUInt16LE(dataStart + 14);
    } else if (chunkId === 'data') {
      dataSlice = new Uint8Array(buf.buffer, buf.byteOffset + dataStart, dataEnd - dataStart);
      break;
    }

    offset = dataStart + chunkSize + (chunkSize % 2);
  }

  if (audioFormat !== 1 || bitsPerSample !== 16 || numChannels < 1 || sampleRate <= 0 || !dataSlice) {
    throw new Error(
      `Unsupported WAV format in ${filePath} (fmt=${audioFormat}, ch=${numChannels}, sr=${sampleRate}, bits=${bitsPerSample})`,
    );
  }

  let monoBytes: Uint8Array;
  if (numChannels === 1) {
    monoBytes = dataSlice;
  } else {
    const frameBytes = numChannels * 2;
    const frameCount = Math.floor(dataSlice.byteLength / frameBytes);
    monoBytes = new Uint8Array(frameCount * 2);
    const inView = new DataView(dataSlice.buffer, dataSlice.byteOffset, frameCount * frameBytes);
    const outView = new DataView(monoBytes.buffer);
    for (let i = 0; i < frameCount; i++) {
      let acc = 0;
      for (let ch = 0; ch < numChannels; ch++) {
        acc += inView.getInt16(i * frameBytes + ch * 2, true);
      }
      const avg = Math.max(-32768, Math.min(32767, Math.round(acc / numChannels)));
      outView.setInt16(i * 2, avg, true);
    }
  }

  const pcm16k = downsamplePcm16Mono(monoBytes, sampleRate, UPLINK_SAMPLE_RATE);
  const durationMs = Math.round((pcm16k.byteLength / 2 / UPLINK_SAMPLE_RATE) * 1000);
  return { pcm16k, srcSampleRate: sampleRate, durationMs };
}

/**
 * Deterministic 16kHz 20ms (640-byte) PCM uplink source for `--stim-mode demo`.
 * Feeds clean VITS speech frames directly into `AudioRouter` without room-air speaker feedback,
 * emitting `null` (which `AudioRouter` turns into `ZERO_SILENCE_FRAME_20MS`) while idle.
 */
class DemoPcmAudioSource implements IAudioSource {
  private readonly queue: Uint8Array[] = [];

  public enqueuePcm16kMono(pcm16k: Uint8Array, preSilenceMs = 160, postSilenceMs = 900): number {
    const preFrames = Math.max(0, Math.round(preSilenceMs / 20));
    for (let i = 0; i < preFrames; i++) {
      this.queue.push(new Uint8Array(UPLINK_FRAME_BYTES_20MS));
    }
    let speechFrames = 0;
    for (let offset = 0; offset < pcm16k.byteLength; offset += UPLINK_FRAME_BYTES_20MS) {
      const end = Math.min(pcm16k.byteLength, offset + UPLINK_FRAME_BYTES_20MS);
      if (end - offset === UPLINK_FRAME_BYTES_20MS) {
        this.queue.push(pcm16k.slice(offset, end));
      } else {
        const padded = new Uint8Array(UPLINK_FRAME_BYTES_20MS);
        padded.set(pcm16k.subarray(offset, end));
        this.queue.push(padded);
      }
      speechFrames += 1;
    }
    const postFrames = Math.max(0, Math.round(postSilenceMs / 20));
    for (let i = 0; i < postFrames; i++) {
      this.queue.push(new Uint8Array(UPLINK_FRAME_BYTES_20MS));
    }
    return (preFrames + speechFrames + postFrames) * 20;
  }

  public get pendingFrames(): number {
    return this.queue.length;
  }

  public readFrame20ms(): Uint8Array | null {
    return this.queue.shift() ?? null;
  }
}

const DEMO_WAV_FILES = [
  '01_spotlight.wav',
  '01b_spotlight_retry.wav',
  '02_orch_dispatch.wav',
  '03_orch_approve.wav',
  '04_sleep_park.wav',
] as const;

async function ensureDemoStimWavs(
  demoStimDir: string,
  boardIp: string,
  stimSshKey?: string,
): Promise<void> {
  fs.mkdirSync(demoStimDir, { recursive: true });
  const missing = DEMO_WAV_FILES.filter((f) => !fs.existsSync(path.join(demoStimDir, f)));
  if (missing.length === 0) {
    return;
  }

  const resolvedKey = stimSshKey ?? path.join(os.homedir(), '.ssh', 'id_ed25519_work');
  console.log(
    `[DEMO-STIM] Missing ${missing.join(', ')} in ${demoStimDir}; pulling from ${boardIp}:/tmp/luma_demo_stim/...`,
  );
  await execFileAsync('scp', [
    '-i',
    resolvedKey,
    '-o',
    'IdentitiesOnly=yes',
    '-o',
    'BatchMode=yes',
    '-o',
    'ConnectTimeout=8',
    `root@${boardIp}:/tmp/luma_demo_stim/*.wav`,
    demoStimDir,
  ]);

  const stillMissing = DEMO_WAV_FILES.filter((f) => !fs.existsSync(path.join(demoStimDir, f)));
  if (stillMissing.length > 0) {
    throw new Error(
      `Missing demo stimulus WAV files in ${demoStimDir}: ${stillMissing.join(', ')}`,
    );
  }
}

async function main(): Promise<void> {
  const hostRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../..');
  const repoRoot = path.resolve(hostRoot, '..');
  loadEnvLocal(path.join(hostRoot, '.env.local'));

  const args = process.argv.slice(2);
  const boardIp = (parseArg(args, '--board-ip') ?? process.env.LUMA_BOARD_IP ?? '192.168.1.48').trim();
  const bridgePort = parseIntArg(parseArg(args, '--bridge-port'), TCP_BRIDGE_DEFAULT_PORT, '--bridge-port');
  const udpAudioPort = parseIntArg(parseArg(args, '--udp-audio-port'), UDP_AUDIO_DEFAULT_PORT, '--udp-audio-port');
  const durationSec = parseIntArg(parseArg(args, '--duration-sec'), 38, '--duration-sec');
  const audioMode = (parseArg(args, '--audio') ?? 'embodied-farfield') as AudioSourceMode;
  const wakeWindowMs = parseIntArg(parseArg(args, '--wake-window-ms'), 20000, '--wake-window-ms');
  const consolePort = parseIntArg(parseArg(args, '--console-port'), 0, '--console-port');
  const stimSshKey = parseArg(args, '--stim-ssh-key');
  const stimComPort = parseArg(args, '--stim-com-port');
  const rawStimMode = parseArg(args, '--stim-mode');
  const stimMode: StimMode =
    rawStimMode === 'demo' || rawStimMode === 'board-speaker' || rawStimMode === 'none'
      ? rawStimMode
      : stimSshKey || stimComPort
        ? 'board-speaker'
        : 'none';
  if (rawStimMode !== undefined && rawStimMode !== stimMode) {
    throw new Error(`Invalid --stim-mode "${rawStimMode}" (expected demo | board-speaker | none)`);
  }
  const demoStimDir = path.resolve(
    parseArg(args, '--demo-stim-dir') ?? path.join(os.tmpdir(), 'luma-demo-stim'),
  );

  const stamp = new Date().toISOString().replace(/[:.]/g, '-');
  const outZst =
    parseArg(args, '--export-zst') ??
    path.join(repoRoot, 'artifacts', `v4_live_voice_e2e_${stamp}.lumarec.zst`);
  const outJson =
    parseArg(args, '--summary-json') ??
    path.join(repoRoot, 'artifacts', `v4_live_voice_e2e_${stamp}.json`);

  if (!process.env.MOSS_API_KEY) {
    throw new Error('MOSS_API_KEY is required in host/.env.local or environment for live voice E2E');
  }

  if (stimMode === 'demo') {
    await ensureDemoStimWavs(demoStimDir, boardIp, stimSshKey);
  }

  const tempOrchWorkspace = fs.mkdtempSync(path.join(os.tmpdir(), 'luma-live-orch-'));
  const demoWorkspacePath = path.join(repoRoot, 'examples', 'demo-workspace');

  const recorder = new FlightRecorder({ profile: 'stage-demo' });
  const audioRouter = new AudioRouter({ initialMode: audioMode });
  const demoSource = new DemoPcmAudioSource();

  const tcpAdapter = new TcpJsonLineBridgeAdapter({ host: boardIp, port: bridgePort });
  const lumaClient = new LumaBridgeClient({
    adapter: tcpAdapter,
    initialEpoch: 1,
    rpcTimeoutMs: 12000,
    maxRetries: 0,
  });
  await lumaClient.connect();
  const embodiedSink = new LumaClientEmbodiedSink(lumaClient);

  const udpSocket = new UdpAudioSocket({
    localHost: '0.0.0.0',
    localPort: 0,
    remoteHost: boardIp,
    remotePort: udpAudioPort,
  });
  const udpEndpoint = new UdpAudioBridgeEndpoint({
    udpSocket,
    audioRouter,
  });
  await udpEndpoint.start();

  const uplinkSource: IAudioSource = stimMode === 'demo' ? demoSource : udpEndpoint;
  audioRouter.setSource('embodied-farfield', uplinkSource);
  audioRouter.setSink('embodied-farfield', udpEndpoint);
  audioRouter.setSource('stage-ptt', uplinkSource);
  audioRouter.setSink('stage-ptt', udpEndpoint);
  audioRouter.setSource('stage-headset', uplinkSource);
  audioRouter.setSink('stage-headset', udpEndpoint);

  const orchestratorHolder: { current?: DualBrainOrchestrator } = {};
  const stageConsole = new StageConsoleServer({
    port: consolePort,
    recorder,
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
  const consoleInfo = await stageConsole.start();

  const demoWorker = new MockWorkerExecutor(async () => ({
    delayMs: 1200,
    summary: '已完成桌面传感器与安全围栏巡检，配置无冲突，请确认是否归档。',
    filesChanged: ['notes/stage-safety-audit.md'],
  }));

  const resolvedVoiceName = process.env.MOSS_VOICE_NAME?.trim() || DEFAULT_MOSS_VOICE_NAME;
  const liveProvider = new MossLiveVoiceProvider({
    apiKey: process.env.MOSS_API_KEY,
    voiceName: resolvedVoiceName,
    handshakeTimeoutMs: 15000,
    audioRouter,
  });
  // Production `api.moss.cn` gateway enforces `idle_timeout_s <= 60` on `session.update`
  // (values > 60 return `invalid session configuration`). Clamp before `this.lastConfig` is stored
  // so both initial handshake and online `injectSystemNotification()` updates succeed cleanly.
  const origConnect = liveProvider.connect.bind(liveProvider);
  liveProvider.connect = (cfg) =>
    origConnect({
      ...cfg,
      idleTimeoutS: Math.min(cfg.idleTimeoutS ?? 60, 60),
    });

  const orchestrator = new DualBrainOrchestrator({
    profile: 'stage-demo',
    demoWorkspacePath,
    audioMode,
    audioRouter,
    voiceName: resolvedVoiceName,
    voiceProvider: liveProvider,
    fallbackVoiceProvider: liveProvider,
    embodiedSink,
    flightRecorder: recorder,
    stageConsole,
    orchWorkspaceRoot: tempOrchWorkspace,
    orchOptions: {
      defaultAdapter: 'mock-worker',
      pollIntervalMs: 150,
      maxConcurrentAgents: 2,
      customAdapters: [demoWorker],
      defaultWorkers: [{ name: 'stage-worker-1', adapter: 'mock-worker', role: 'auditor' }],
      wrapWin32Adapters: false,
    },
  });
  orchestratorHolder.current = orchestrator;

  // Seed fallback bottle_orange coordinates from calibrated desk snapshot (overridden automatically
  // whenever live global-camera desk_objects telemetry sees bottle_orange on the desk).
  orchestrator.deskMemory.ingestDeskObjects({
    timestamp_ms: Date.now(),
    seq: 0,
    camera_id: 0,
    items: [
      { u_norm: 0.52, v_norm: 0.48, confidence: 0.94, label: 'bottle_orange', x_mm: 215, y_mm: -14, z_mm: 0 },
      { u_norm: 0.64, v_norm: 0.62, confidence: 0.91, label: 'bottle_blue', x_mm: 230, y_mm: -85, z_mm: 0 },
    ],
  });

  const transcripts: Array<{ tsMs: number; role: string; text: string }> = [];
  const toolsInvoked: Array<{ tsMs: number; toolName: string; args: Record<string, unknown> }> = [];
  const voiceHubToolsHandled: Array<{ tsMs: number; name: string; args: Record<string, unknown>; result: unknown }> = [];
  const voiceErrors: Array<{ tsMs: number; message: string }> = [];
  const orchStatuses: Array<{ tsMs: number; taskId: string; status: string; cue?: string }> = [];
  const bargeIns: Array<{ tsMs: number; playedAudioMs: number }> = [];
  const doaWakeups: Array<Record<string, unknown>> = [];
  const localEmergencyStops: Array<Record<string, unknown>> = [];
  const boardBargeFlushes: Array<Record<string, unknown>> = [];
  const boardAudioStats: Array<Record<string, unknown>> = [];
  let latestArmSupplyMv = 0;
  let spotlightInvokedAtMs = 0;

  orchestrator.voiceHub.on('tool_handled', (evt: { call: { name: string; args: Record<string, unknown> }; result: unknown }) => {
    console.log('[TOOL-HANDLED]', JSON.stringify({ name: evt.call.name, args: evt.call.args, result: evt.result }));
    voiceHubToolsHandled.push({ tsMs: Date.now(), name: evt.call.name, args: evt.call.args, result: evt.result });
  });
  orchestrator.voiceHub.on('error', (err: Error) => {
    console.error('[VOICE-ERR]', err.message);
    voiceErrors.push({ tsMs: Date.now(), message: err.message });
  });
  orchestrator.on('event', (evt: DualBrainEvent) => {
    const now = Date.now();
    console.log('[DUAL-EVENT]', JSON.stringify(evt));
    if (evt.type === 'voice.transcript') {
      transcripts.push({ tsMs: now, role: evt.role, text: evt.text });
    } else if (evt.type === 'embodied.tool_invoked') {
      toolsInvoked.push({ tsMs: now, toolName: evt.toolName, args: evt.args });
      if (evt.toolName === 'spotlight_point') {
        spotlightInvokedAtMs = now;
      }
    } else if (evt.type === 'orch.task_status') {
      orchStatuses.push({ tsMs: now, taskId: evt.taskId, status: evt.status, cue: evt.cue });
    } else if (evt.type === 'voice.barge_in') {
      bargeIns.push({ tsMs: now, playedAudioMs: evt.playedAudioMs });
    }
  });

  const decoder = new TextDecoder();
  const unsub = lumaClient.subscribeTelemetry(ZENOH_KEYS.telemetryAll, (pkt) => {
    let data: Record<string, unknown> = {};
    try {
      data = JSON.parse(decoder.decode(pkt.payload)) as Record<string, unknown>;
    } catch {
      return;
    }
    recorder.record('telemetry', data, { tsMs: pkt.timestampMs, key: pkt.keyExpr });
    stageConsole.broadcast({ type: 'telemetry', key: pkt.keyExpr, ts_ms: pkt.timestampMs, data });

    if (pkt.keyExpr === ZENOH_KEYS.armState && typeof data.supply_mv === 'number') {
      latestArmSupplyMv = data.supply_mv;
    }
    if (pkt.keyExpr === ZENOH_KEYS.audio) {
      console.log('[BOARD-AUDIO]', JSON.stringify(data));
      if (data.event === 'doa_wakeup') {
        doaWakeups.push(data);
        if (wakeWindowMs > 0) audioRouter.openWakeWindow(wakeWindowMs);
      } else if (data.event === 'local_emergency_stop') {
        localEmergencyStops.push(data);
      } else if (data.event === 'barge_in_flush') {
        boardBargeFlushes.push(data);
      } else if (data.event === 'audio_stats') {
        boardAudioStats.push(data);
      }
    }
  });

  // Warm up board telemetry + run direct read-only global camera check (verifies MIPI /dev/video62
  // <50ms frame cache over TCP :17447 without triggering unsupported user-message image injection).
  await sleep(1100);
  const snapStartMs = Date.now();
  const snapResp = await lumaClient.snapCamera('global');
  const snapDtMs = Date.now() - snapStartMs;
  let snapHasImage = false;
  let snapJpegB64Len = 0;
  try {
    const parsed = JSON.parse(snapResp.result_json) as { has_image?: boolean; jpeg_b64?: string };
    snapHasImage = Boolean(parsed.has_image);
    snapJpegB64Len = parsed.jpeg_b64?.length ?? 0;
  } catch {
    // ignore malformed json
  }
  const snapCameraCheck = {
    code: snapResp.code,
    dtMs: snapDtMs,
    hasImage: snapHasImage,
    jpegB64Len: snapJpegB64Len,
  };
  recorder.record('tool_rpc', { tool: 'snap_camera', phase: 'preflight', ...snapCameraCheck });
  console.log('[PREFLIGHT-SNAP]', JSON.stringify(snapCameraCheck));

  let audioDoneCount = 0;
  let lastToolHandledAudioDone = 0;
  let lastDownlinkActivityMs = 0;
  audioRouter.on('chunk_played', () => {
    lastDownlinkActivityMs = Date.now();
  });
  orchestrator.voiceHub.on('tool_handled', () => {
    lastToolHandledAudioDone = audioDoneCount;
    lastDownlinkActivityMs = Date.now();
  });
  orchestrator.voiceHub.on('audio_done', () => {
    audioDoneCount += 1;
    lastDownlinkActivityMs = Date.now();
  });
  orchestrator.on('event', (evt: DualBrainEvent) => {
    if (evt.type === 'voice.transcript' && evt.role === 'assistant') {
      lastDownlinkActivityMs = Date.now();
    }
  });

  const startInfo = await orchestrator.start();
  console.log(
    `[LIVE-VOICE-READY] session=${startInfo.sessionInfo?.sessionId ?? 'none'} ` +
      `handshakeMs=${startInfo.sessionInfo?.handshakeMs ?? -1} console=${consoleInfo.url} ` +
      `board=${boardIp}:${bridgePort} udp=${udpAudioPort} stimMode=${stimMode} durationSec=${durationSec}`,
  );

  const waitCond = async (pred: () => boolean, timeoutMs: number): Promise<boolean> => {
    const deadline = Date.now() + timeoutMs;
    while (Date.now() < deadline) {
      if (pred()) return true;
      await sleep(120);
    }
    return false;
  };

  const isSpeakerQuietFor = (quietMs: number): boolean =>
    audioRouter.bufferedChunkCount === 0 &&
    (lastDownlinkActivityMs === 0 || Date.now() - lastDownlinkActivityMs >= quietMs);

  if (stimMode === 'demo') {
    const streamDemoWav = (wavName: (typeof DEMO_WAV_FILES)[number]): number => {
      const wavPath = path.join(demoStimDir, wavName);
      const decoded = decodeWavToPcm16kMono(wavPath);
      if (audioRouter.currentMode === 'stage-ptt') {
        audioRouter.openWakeWindow(Math.max(wakeWindowMs, decoded.durationMs + 15000));
      }
      const totalStreamMs = demoSource.enqueuePcm16kMono(decoded.pcm16k, 160, 900);
      console.log(
        `[DEMO-STIM] Streaming ${wavName} (${decoded.srcSampleRate}Hz -> 16000Hz, speech=${decoded.durationMs}ms, queued=${totalStreamMs}ms)`,
      );
      return totalStreamMs;
    };

    // Settle server VAD baseline silence for 800ms before Turn 1
    await sleep(800);

    // Turn 1: query_desk_memory -> spotlight_point
    const doneBeforeSpot = audioDoneCount;
    streamDemoWav('01_spotlight.wav');
    await waitCond(
      () =>
        demoSource.pendingFrames === 0 &&
        ((toolsInvoked.some((t) => t.toolName === 'spotlight_point') &&
          audioDoneCount > Math.max(doneBeforeSpot, lastToolHandledAudioDone) &&
          isSpeakerQuietFor(1600)) ||
          (voiceHubToolsHandled.some((t) => t.name === 'query_desk_memory') &&
            !toolsInvoked.some((t) => t.toolName === 'spotlight_point') &&
            audioDoneCount > doneBeforeSpot &&
            isSpeakerQuietFor(2600))),
      30000,
    );

    if (!toolsInvoked.some((t) => t.toolName === 'spotlight_point')) {
      const doneBeforeRetry = audioDoneCount;
      streamDemoWav('01b_spotlight_retry.wav');
      await waitCond(
        () =>
          demoSource.pendingFrames === 0 &&
          toolsInvoked.some((t) => t.toolName === 'spotlight_point') &&
          audioDoneCount > Math.max(doneBeforeRetry, lastToolHandledAudioDone) &&
          isSpeakerQuietFor(1600),
        24000,
      );
    }

    // Allow the 8000ms spotlight_point lease to complete its auto-return park cleanly on camera
    // before Turn 2 triggers lamp_breathe / double_nod.
    if (spotlightInvokedAtMs > 0) {
      const elapsedSinceSpot = Date.now() - spotlightInvokedAtMs;
      if (elapsedSinceSpot < 8600) {
        await sleep(8600 - elapsedSinceSpot);
      }
    }
    await waitCond(() => isSpeakerQuietFor(1600), 8000);

    // Turn 2: orch_dispatch -> in_progress (lamp_breathe) -> review (double_nod + session.update)
    const doneBeforeOrch = audioDoneCount;
    streamDemoWav('02_orch_dispatch.wav');
    await waitCond(
      () =>
        demoSource.pendingFrames === 0 &&
        orchStatuses.some((o) => o.status === 'in_progress') &&
        orchStatuses.some((o) => o.status === 'review') &&
        audioDoneCount > Math.max(doneBeforeOrch, lastToolHandledAudioDone) &&
        isSpeakerQuietFor(1800),
      34000,
    );
    await sleep(900);

    // Turn 3: orch_review_action -> done
    const doneBeforeApprove = audioDoneCount;
    streamDemoWav('03_orch_approve.wav');
    await waitCond(
      () =>
        demoSource.pendingFrames === 0 &&
        orchStatuses.some((o) => o.status === 'done') &&
        audioDoneCount > Math.max(doneBeforeApprove, lastToolHandledAudioDone) &&
        isSpeakerQuietFor(3200),
      32000,
    );
    await sleep(600);

    // Turn 4: express_state (light_pct: 0 / sleep_park)
    const doneBeforeSleep = audioDoneCount;
    const expressBeforeSleep = toolsInvoked.filter((t) => t.toolName === 'express_state').length;
    streamDemoWav('04_sleep_park.wav');
    await waitCond(
      () =>
        demoSource.pendingFrames === 0 &&
        toolsInvoked.filter((t) => t.toolName === 'express_state').length > expressBeforeSleep &&
        audioDoneCount > Math.max(doneBeforeSleep, lastToolHandledAudioDone) &&
        isSpeakerQuietFor(3200),
      32000,
    );
    await sleep(1400);
  } else if (stimMode === 'board-speaker') {
    const playOnBoard = async (wavPath: string, estWaitMs: number): Promise<void> => {
      console.log(`[STIM-TRIGGER] Playing ${wavPath} via onboard ES8388 speaker...`);
      if (stimComPort) {
        const cmdLine = `setsid bash /tmp/play_es8388.sh ${wavPath} >/tmp/last_stim.log 2>&1 < /dev/null &`;
        const psScript =
          `$p = New-Object System.IO.Ports.SerialPort '${stimComPort}', 1500000, 'None', 8, 'One'\n` +
          `$p.Open()\n` +
          `$p.Write([string][char]13 + [string][char]10)\n` +
          `Start-Sleep -Milliseconds 220\n` +
          `$line = '${cmdLine}' + [string][char]13 + [string][char]10\n` +
          `for ($i = 0; $i -lt $line.Length; $i += 12) {\n` +
          `  $len = [Math]::Min(12, $line.Length - $i)\n` +
          `  $p.Write($line.Substring($i, $len))\n` +
          `  Start-Sleep -Milliseconds 8\n` +
          `}\n` +
          `Start-Sleep -Milliseconds 150\n` +
          `$p.Close()\n`;
        const encoded = Buffer.from(psScript, 'utf16le').toString('base64');
        await execFileAsync('powershell.exe', ['-NoProfile', '-EncodedCommand', encoded]);
        await sleep(estWaitMs);
        return;
      }
      await execFileAsync('ssh', [
        '-i',
        stimSshKey!,
        '-o',
        'IdentitiesOnly=yes',
        '-o',
        'BatchMode=yes',
        '-o',
        'ConnectTimeout=6',
        `root@${boardIp}`,
        `timeout 15 bash /tmp/play_es8388.sh ${wavPath}`,
      ]);
    };

    await sleep(1000);
    // 1. Initial hardware DOA wake ("你好露玛", ~1.8s WAV)
    const doneBeforeWake = audioDoneCount;
    await playOnBoard('/tmp/luma_stim/01_wake.wav', 2000);
    await waitCond(() => doaWakeups.length >= 1, 2200);
    await waitCond(() => audioDoneCount > doneBeforeWake || audioRouter.bufferedChunkCount > 0, 2400);
    if (audioDoneCount > doneBeforeWake || audioRouter.bufferedChunkCount > 0) {
      await waitCond(() => isSpeakerQuietFor(2000), 10000);
    }

    // 2. Desk memory + spotlight_point (co-articulated wake + 260ms beam-settle gap + zero-comma command)
    const doneBeforeSpot = audioDoneCount;
    await playOnBoard('/tmp/luma_stim/02_spotlight.wav', 5600);
    await waitCond(
      () =>
        toolsInvoked.some((t) => t.toolName === 'spotlight_point') &&
        audioDoneCount > Math.max(doneBeforeSpot, lastToolHandledAudioDone) &&
        isSpeakerQuietFor(2600),
      32000,
    );
    await waitCond(() => isSpeakerQuietFor(2400), 12000);

    // 3. ORCH background task dispatch -> review double_nod
    const doneBeforeOrch = audioDoneCount;
    await playOnBoard('/tmp/luma_stim/03_orch_dispatch.wav', 5200);
    await waitCond(
      () =>
        orchStatuses.some((o) => o.status === 'review') &&
        audioDoneCount > Math.max(doneBeforeOrch, lastToolHandledAudioDone) &&
        isSpeakerQuietFor(3000),
      36000,
    );
    await waitCond(() => isSpeakerQuietFor(2600), 14000);

    // 4. Voice review approval -> done
    const doneBeforeApprove = audioDoneCount;
    await playOnBoard('/tmp/luma_stim/04_orch_approve.wav', 5600);
    await waitCond(
      () =>
        orchStatuses.some((o) => o.status === 'done') &&
        audioDoneCount > Math.max(doneBeforeApprove, lastToolHandledAudioDone) &&
        isSpeakerQuietFor(2400),
      30000,
    );
    await waitCond(() => isSpeakerQuietFor(1800), 10000);

    // 5. Board-local offline emergency stop ("你好露玛关闭台灯，停下来")
    await playOnBoard('/tmp/luma_stim/05_stop.wav', 4600);
    await waitCond(() => localEmergencyStops.length >= 1, 5500);
    await sleep(1000);
  } else {
    await sleep(durationSec * 1000);
  }

  const endpointStats = udpEndpoint.stats();
  fs.mkdirSync(path.dirname(outZst), { recursive: true });
  fs.writeFileSync(outZst, recorder.exportZst());

  const summary = {
    timestamp: new Date().toISOString(),
    boardIp,
    stimMode,
    sessionInfo: startInfo.sessionInfo,
    consoleUrl: consoleInfo.url,
    latestArmSupplyMv,
    snapCameraCheck,
    udpEndpointStats: endpointStats,
    doaWakeups,
    localEmergencyStops,
    boardBargeFlushes,
    boardAudioStats,
    bargeIns,
    transcripts,
    toolsInvoked,
    voiceHubToolsHandled,
    voiceErrors,
    orchStatuses,
    archiveZstPath: outZst,
  };
  fs.mkdirSync(path.dirname(outJson), { recursive: true });
  fs.writeFileSync(outJson, JSON.stringify(summary, null, 2), 'utf8');
  console.log('[LIVE-VOICE-SUMMARY]', JSON.stringify(summary, null, 2));

  unsub();
  await orchestrator.stop();
  await udpEndpoint.stop();
  await lumaClient.disconnect();
  await stageConsole.stop();
  fs.rmSync(tempOrchWorkspace, { recursive: true, force: true });
}

main().catch((err) => {
  console.error('[LIVE-VOICE-FATAL]', err instanceof Error ? err.stack ?? err.message : String(err));
  process.exit(1);
});
