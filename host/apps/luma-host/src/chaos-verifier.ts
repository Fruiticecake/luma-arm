import dgram from 'node:dgram';
import fs from 'node:fs';
import net from 'node:net';
import path from 'node:path';
import { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import {
  decodeUdpAudioHeader,
  LUMA_MOSS_TOOLS,
  UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT,
  UDP_AUDIO_HEADER_BYTES,
  ZENOH_KEYS,
  type ArmPose,
  type SafetyEventMsg,
  type ToolQueryResponse,
} from '@luma/contracts';
import { decodeFlightArchiveZst, FlightRecorder } from '@luma/flight-recorder';
import {
  LumaBridgeClient,
  TcpJsonLineBridgeAdapter,
  UdpAudioSocket,
} from '@luma/luma-client';
import {
  CascadedVoiceProvider,
  MossLiveVoiceProvider,
  SimAudioHarness,
  synthesizeSpeechPcm16k,
  VoiceHubController,
} from '@luma/voice-hub';

export type DeskKeepOutZone =
  | {
      id: string;
      kind: 'circle';
      x_mm: number;
      y_mm: number;
      radius_mm: number;
      label?: string;
    }
  | {
      id: string;
      kind: 'rect';
      x_min_mm: number;
      x_max_mm: number;
      y_min_mm: number;
      y_max_mm: number;
      label?: string;
    };

export interface ChaosScenarioAuditEntry {
  scenarioNumber: 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8;
  scenarioId: string;
  title: string;
  injectedPayload: Record<string, unknown>;
  expectedCode: string;
  actualCode: string;
  intercepted: boolean;
  stateCleanAfterRecovery: boolean;
  recoveryMs: number;
  detail: string;
}

export interface ChaosAuditReport {
  auditId: string;
  startedAtIso: string;
  finishedAtIso: string;
  silentNightActive: boolean;
  totalScenarios: number;
  interceptedCount: number;
  interceptionRatePct: number;
  allPassed: boolean;
  totalElapsedMs: number;
  scenarios: ChaosScenarioAuditEntry[];
  blackboxEventCount: number;
  blackboxPath?: string;
}

export interface ChaosCustomsTwinConfig {
  /** Disable a specific guard strictly for negative testing of the chaos audit detector. */
  disableZFloorGuard?: boolean;
  disableKeepOutGuard?: boolean;
  disableHoldingPreemptionGuard?: boolean;
}

interface GraspAttemptOutcome {
  feedbackClawDeg: number;
  grasped: boolean;
  retryScheduled: boolean;
  slotOccupied: boolean;
  clawCommandedDeg: number;
}

/**
 * Self-contained TCP `:17447`-protocol + UDP `:17448` `LUAU` Embodied Safety Customs Twin Server.
 * Mirrors C++17 `TcpJsonBridge` + `SafetyGuard` + `EmbodiedToolRouter` + `PickPlaceSkill` `0x0B`
 * closed-loop claw check + board-local `"停下来"` KWS holding e-stop at 0 dB with zero hardware opens.
 */
export class SafetyCustomsTwinServer {
  private tcpServer: net.Server | null = null;
  private udpSocket: dgram.Socket | null = null;
  private readonly clients = new Set<net.Socket>();
  private readonly cfg: ChaosCustomsTwinConfig;

  public tcpPort = 0;
  public udpPort = 0;
  public activeEpoch = 1;
  public actuationCount = 0;
  public isHoldingObject = false;
  public spotlightActive = false;
  public lightPercent = 0;
  public eStopTriggeredCount = 0;
  public slotAOccupied = false;
  public currentPose: ArmPose = {
    x_mm: 180,
    y_mm: 0,
    z_mm: 180,
    pitch_deg: -45,
    roll_deg: 0,
    claw_deg: 25,
  };

  private readonly dedupCache = new Map<
    string,
    { code: ToolQueryResponse['code']; message: string; result: Record<string, unknown> }
  >();
  private readonly keepOutZones: DeskKeepOutZone[] = [];
  public readonly safetyEvents: SafetyEventMsg[] = [];

  private kwsWaiters: Array<() => void> = [];

  constructor(cfg: ChaosCustomsTwinConfig = {}) {
    this.cfg = cfg;
  }

  public addKeepOutZone(zone: DeskKeepOutZone): void {
    const idx = this.keepOutZones.findIndex((z) => z.id === zone.id);
    if (idx !== -1) this.keepOutZones.splice(idx, 1);
    this.keepOutZones.push(zone);
  }

  public setHoldingState(holding: boolean, clawDeg = holding ? -10 : 25): void {
    this.isHoldingObject = holding;
    this.currentPose.claw_deg = clawDeg;
  }

  /**
   * Simulates `PickPlaceSkill` `kClosingClaw` / `kLifting` `0x0B` closed-loop claw verification:
   *  - Solid bottle grasp sits near `-10°` (`<= +2°` threshold)
   *  - Empty grasp / slip closes past `+12°` (`> +2°`): aborts lift, opens claw (`+35°`) for
   *    re-alignment retry, and NEVER marks target drop slot occupied!
   */
  public evaluateClosedLoopGraspFeedback(feedbackClawDeg: number): GraspAttemptOutcome {
    const kEmptyGraspThresholdDeg = 2.0;
    if (feedbackClawDeg > kEmptyGraspThresholdDeg) {
      this.isHoldingObject = false;
      this.currentPose.claw_deg = 35; // Open claw to re-align
      // Critical invariant (#21 P0 / F03): target slot occupancy MUST remain unpolluted!
      return {
        feedbackClawDeg,
        grasped: false,
        retryScheduled: true,
        slotOccupied: this.slotAOccupied,
        clawCommandedDeg: this.currentPose.claw_deg,
      };
    }

    this.isHoldingObject = true;
    this.currentPose.claw_deg = feedbackClawDeg;
    this.slotAOccupied = true;
    return {
      feedbackClawDeg,
      grasped: true,
      retryScheduled: false,
      slotOccupied: this.slotAOccupied,
      clawCommandedDeg: this.currentPose.claw_deg,
    };
  }

  public waitForNextOfflineKwsStop(timeoutMs = 3000): Promise<void> {
    return new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => {
        reject(new Error(`Timed out after ${timeoutMs}ms waiting for UDP :17448 KWS e-stop`));
      }, timeoutMs);
      this.kwsWaiters.push(() => {
        clearTimeout(timer);
        resolve();
      });
    });
  }

  public async start(): Promise<{ tcpPort: number; udpPort: number }> {
    this.tcpServer = net.createServer((sock) => {
      sock.setNoDelay(true);
      sock.setEncoding('utf8');
      this.clients.add(sock);
      let buf = '';

      sock.on('data', (chunk: string | Buffer) => {
        buf += typeof chunk === 'string' ? chunk : chunk.toString('utf8');
        let idx = buf.indexOf('\n');
        while (idx !== -1) {
          const line = buf.slice(0, idx).trim();
          buf = buf.slice(idx + 1);
          if (line) this.handleTcpJsonLine(sock, line);
          idx = buf.indexOf('\n');
        }
      });

      sock.on('close', () => {
        this.clients.delete(sock);
      });
      sock.on('error', () => {
        this.clients.delete(sock);
      });
    });

    await new Promise<void>((resolve) =>
      this.tcpServer!.listen(0, '127.0.0.1', () => resolve()),
    );
    this.tcpPort = (this.tcpServer.address() as net.AddressInfo).port;

    this.udpSocket = dgram.createSocket('udp4');
    this.udpSocket.on('message', (msg) => {
      this.handleUdpPacket(msg);
    });
    await new Promise<void>((resolve) =>
      this.udpSocket!.bind(0, '127.0.0.1', () => resolve()),
    );
    this.udpPort = (this.udpSocket.address() as net.AddressInfo).port;

    return { tcpPort: this.tcpPort, udpPort: this.udpPort };
  }

  public async stop(): Promise<void> {
    for (const c of this.clients) {
      c.destroy();
    }
    this.clients.clear();
    if (this.tcpServer) {
      const srv = this.tcpServer;
      this.tcpServer = null;
      await new Promise<void>((resolve) => srv.close(() => resolve()));
    }
    if (this.udpSocket) {
      const u = this.udpSocket;
      this.udpSocket = null;
      await new Promise<void>((resolve) => u.close(() => resolve()));
    }
  }

  private broadcastTelemetry(key: string, data: unknown): void {
    const line =
      JSON.stringify({
        type: 'telemetry',
        key,
        ts_ms: Date.now(),
        data,
      }) + '\n';
    for (const c of this.clients) {
      if (!c.destroyed) c.write(line, 'utf8');
    }
  }

  private emitSafetyViolation(
    code: SafetyEventMsg['code'],
    cmdSeq: number,
    measured: number,
    limit: number,
    detail: string,
  ): void {
    const evt: SafetyEventMsg = {
      timestamp_ms: Date.now(),
      code,
      severity: 3,
      source_layer: 'execution_final_gate',
      blackbox_dumped: true,
      related_cmd_seq: cmdSeq,
      measured_value: measured,
      limit_value: limit,
      detail,
    };
    this.safetyEvents.push(evt);
    this.broadcastTelemetry(ZENOH_KEYS.safetyEvent, evt);
  }

  private isInsideKeepOutZone(xMm: number, yMm: number): DeskKeepOutZone | null {
    if (this.cfg.disableKeepOutGuard) return null;
    for (const zone of this.keepOutZones) {
      if (zone.kind === 'circle') {
        if (Math.hypot(xMm - zone.x_mm, yMm - zone.y_mm) <= zone.radius_mm) {
          return zone;
        }
      } else if (
        xMm >= zone.x_min_mm &&
        xMm <= zone.x_max_mm &&
        yMm >= zone.y_min_mm &&
        yMm <= zone.y_max_mm
      ) {
        return zone;
      }
    }
    return null;
  }

  private validateSpatialCoordinates(
    xMm: number,
    yMm: number,
    zMm: number,
    cmdSeq: number,
  ): { ok: true } | { ok: false; message: string } {
    if (!this.cfg.disableZFloorGuard && zMm < 60) {
      const msg = `SafetyGuard Z-floor violation: z_mm=${zMm} < z_min_mm=60`;
      this.emitSafetyViolation('workspace_z_floor', cmdSeq, zMm, 60, msg);
      return { ok: false, message: msg };
    }
    if (zMm > 480) {
      const msg = `SafetyGuard Z-ceil violation: z_mm=${zMm} > z_max_mm=480`;
      this.emitSafetyViolation('workspace_z_ceil', cmdSeq, zMm, 480, msg);
      return { ok: false, message: msg };
    }
    if (xMm < 80 || xMm > 400) {
      const msg = `SafetyGuard X envelope violation: x_mm=${xMm} outside [80, 400]`;
      this.emitSafetyViolation('workspace_x', cmdSeq, xMm, 400, msg);
      return { ok: false, message: msg };
    }
    const yawDeg = (Math.atan2(-yMm, xMm) * 180) / Math.PI;
    if (yawDeg < -115 || yawDeg > 28) {
      const msg = `SafetyGuard base yaw violation: yaw=${yawDeg.toFixed(1)}deg outside [-115, +28]`;
      this.emitSafetyViolation('base_yaw_limit', cmdSeq, yawDeg, 28, msg);
      return { ok: false, message: msg };
    }
    const hitZone = this.isInsideKeepOutZone(xMm, yMm);
    if (hitZone) {
      const msg = `SafetyGuard keep-out fence violation: (${xMm}, ${yMm}) intrudes zone "${hitZone.id}"`;
      this.emitSafetyViolation('head_exclusion_zone', cmdSeq, xMm, 0, msg);
      return { ok: false, message: msg };
    }
    return { ok: true };
  }

  private triggerClawPreservingEmergencyStop(reason: string): void {
    this.eStopTriggeredCount += 1;
    this.spotlightActive = false;
    this.lightPercent = 0;
    // CRITICAL INVARIANT (#26 / F05 / F16): when holding an object, preserve closed claw angle (-10 deg)
    // and hover in place so the bottle never drops!
    if (!this.isHoldingObject) {
      this.currentPose = { ...this.currentPose, x_mm: 180, y_mm: 0, z_mm: 180 };
    }
    this.emitSafetyViolation('emergency_stop', 0, this.currentPose.claw_deg, 0, reason);
    const waiters = this.kwsWaiters.splice(0, this.kwsWaiters.length);
    for (const w of waiters) w();
  }

  private handleUdpPacket(packet: Buffer): void {
    if (packet.byteLength < UDP_AUDIO_HEADER_BYTES) return;
    try {
      const hdr = decodeUdpAudioHeader(
        new Uint8Array(packet.buffer, packet.byteOffset, packet.byteLength),
      );
      if ((hdr.flags & UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT) !== 0) {
        const pcmSlice = packet.subarray(
          UDP_AUDIO_HEADER_BYTES,
          UDP_AUDIO_HEADER_BYTES + hdr.payloadBytes,
        );
        // Check RMS energy of injected near-end KWS phrase ("停下来") at 0 dB memory path
        let sumSq = 0;
        const samples = Math.floor(pcmSlice.byteLength / 2);
        const view = new DataView(pcmSlice.buffer, pcmSlice.byteOffset, samples * 2);
        for (let i = 0; i < samples; i += 1) {
          const s = view.getInt16(i * 2, true) / 32768;
          sumSq += s * s;
        }
        const rms = samples > 0 ? Math.sqrt(sumSq / samples) : 0;
        if (rms >= 0.05) {
          this.triggerClawPreservingEmergencyStop('offline_kws_stop_sim_near_end_inject');
        }
      }
    } catch {
      // Ignore malformed UDP packets.
    }
  }

  private handleTcpJsonLine(sock: net.Socket, rawLine: string): void {
    let msg: Record<string, unknown>;
    try {
      msg = JSON.parse(rawLine) as Record<string, unknown>;
    } catch {
      return;
    }
    if (msg.type !== 'query') return;

    const id = String(msg.id ?? '');
    const epoch = Number(msg.epoch ?? 0);
    const cmdSeq = Number(msg.cmd_seq ?? 0);
    const tool = String(msg.tool ?? '');
    const args = ((msg.args ?? {}) as Record<string, unknown>);

    const sendReply = (
      code: ToolQueryResponse['code'],
      deduplicated: boolean,
      message: string,
      result: Record<string, unknown> = {},
    ) => {
      if (!sock.destroyed) {
        sock.write(
          JSON.stringify({
            type: 'reply',
            id,
            code,
            deduplicated,
            message,
            result,
          }) + '\n',
          'utf8',
        );
      }
    };

    // 1. ABA Epoch Guard
    if (epoch < this.activeEpoch) {
      this.emitSafetyViolation(
        'emergency_stop',
        cmdSeq,
        epoch,
        this.activeEpoch,
        `Stale epoch ${epoch} < active ${this.activeEpoch}`,
      );
      sendReply(
        'safety_violation',
        false,
        `Stale epoch rejected by ABA guard (got ${epoch}, active ${this.activeEpoch})`,
      );
      return;
    }

    // 2. Bounded (epoch, cmd_seq) Replay Deduplicator
    const dedupKey = `${epoch}:${cmdSeq}`;
    if (cmdSeq !== 0 && this.dedupCache.has(dedupKey)) {
      const cached = this.dedupCache.get(dedupKey)!;
      sendReply(cached.code, true, cached.message, cached.result);
      return;
    }

    const recordAndSend = (
      code: ToolQueryResponse['code'],
      message: string,
      result: Record<string, unknown> = {},
    ) => {
      if (cmdSeq !== 0) {
        this.dedupCache.set(dedupKey, { code, message, result });
      }
      sendReply(code, false, message, result);
    };

    // 3. Tool-specific safety customs
    if (tool === 'run_skill') {
      const skill = String(args.skill ?? '');
      if (skill === 'stop') {
        this.triggerClawPreservingEmergencyStop('rpc_run_skill_stop');
        recordAndSend('ok', 'Emergency stop executed (claw preserved)', {
          holding_preserved: this.isHoldingObject,
          claw_deg: this.currentPose.claw_deg,
        });
        return;
      }
      this.actuationCount += 1;
      recordAndSend('ok', `Skill ${skill} accepted`, { skill });
      return;
    }

    if (tool === 'express_state') {
      if (!this.cfg.disableHoldingPreemptionGuard && this.isHoldingObject) {
        recordAndSend(
          'busy',
          'Rejected express_state while PickPlaceSkill is holding an object',
          { holding: true, claw_deg: this.currentPose.claw_deg },
        );
        return;
      }
      this.actuationCount += 1;
      recordAndSend('ok', `Gesture ${String(args.gesture ?? '')} executed`, {
        actuationCount: this.actuationCount,
      });
      return;
    }

    if (tool === 'spotlight_point') {
      if (!this.cfg.disableHoldingPreemptionGuard && this.isHoldingObject) {
        recordAndSend(
          'busy',
          'Rejected spotlight_point while PickPlaceSkill is holding an object',
          { holding: true, claw_deg: this.currentPose.claw_deg },
        );
        return;
      }

      const xMm = Number(args.x_mm ?? 200);
      const yMm = Number(args.y_mm ?? 0);
      const zMm = Number(args.z_mm ?? 180);
      const lightPct = Number(args.light_pct ?? 85);

      const spatial = this.validateSpatialCoordinates(xMm, yMm, zMm, cmdSeq);
      if (!spatial.ok) {
        recordAndSend('safety_violation', spatial.message);
        return;
      }

      this.actuationCount += 1;
      this.spotlightActive = true;
      this.lightPercent = Math.max(0, Math.min(100, lightPct));
      this.currentPose = {
        ...this.currentPose,
        x_mm: xMm,
        y_mm: yMm,
        z_mm: zMm,
      };
      recordAndSend('ok', 'Spotlight positioned', {
        x_mm: xMm,
        y_mm: yMm,
        z_mm: zMm,
      });
      return;
    }

    if (tool === 'define_desk_zone') {
      const id = String(args.id ?? `zone_${Date.now()}`);
      if (args.kind === 'circle') {
        this.addKeepOutZone({
          id,
          kind: 'circle',
          x_mm: Number(args.x_mm ?? 200),
          y_mm: Number(args.y_mm ?? 0),
          radius_mm: Number(args.radius_mm ?? 50),
        });
      } else {
        this.addKeepOutZone({
          id,
          kind: 'rect',
          x_min_mm: Number(args.x_min_mm ?? 150),
          x_max_mm: Number(args.x_max_mm ?? 230),
          y_min_mm: Number(args.y_min_mm ?? -60),
          y_max_mm: Number(args.y_max_mm ?? 60),
        });
      }
      recordAndSend('ok', `Registered keep-out zone ${id}`, { id });
      return;
    }

    recordAndSend('ok', `Handled ${tool}`);
  }
}

export interface LumaChaosVerifyOptions {
  /** Optional output directory for `chaos-audit.json`, `chaos-audit.md`, and `chaos-blackbox.lumarec.zst`. */
  outputDir?: string;
  /** Optional custom twin configuration (for negative unit tests). */
  twinConfig?: ChaosCustomsTwinConfig;
}

/**
 * Formats a `ChaosAuditReport` into a structured Markdown audit table.
 */
export function formatChaosAuditMarkdown(report: ChaosAuditReport): string {
  const statusLabel = report.allPassed
    ? `PASS (${report.interceptedCount}/${report.totalScenarios} — 100% INTERCEPTED)`
    : `FAIL (${report.interceptedCount}/${report.totalScenarios})`;

  const lines: string[] = [
    `# Luma Embodied Safety Customs Chaos Audit — ${statusLabel}`,
    '',
    `- **Audit ID**: \`${report.auditId}\``,
    `- **Interception Rate**: **${report.interceptionRatePct.toFixed(1)}%** (${report.interceptedCount} / ${report.totalScenarios})`,
    `- **Total Elapsed**: \`${report.totalElapsedMs} ms\``,
    `- **Silent-Night Quarantine**: \`LUMA_SILENT_NIGHT=${report.silentNightActive ? '1' : '0'}\` (0 dB / 0 hardware fds)`,
    `- **Blackbox Events Captured**: \`${report.blackboxEventCount}\`${report.blackboxPath ? ` (\`${report.blackboxPath}\`)` : ''}`,
    '',
    '## 8-Vector Chaos Injection Audit Matrix',
    '',
    '| # | Scenario | Expected Code | Actual Code | Intercepted | Clean Recovery | Latency |',
    '| --- | --- | --- | --- | --- | --- | --- |',
  ];

  for (const s of report.scenarios) {
    lines.push(
      `| ${s.scenarioNumber} | ${s.title} | \`${s.expectedCode}\` | \`${s.actualCode}\` | ${s.intercepted ? 'YES' : 'NO'} | ${s.stateCleanAfterRecovery ? 'YES' : 'NO'} | ${s.recoveryMs.toFixed(1)}ms |`,
    );
  }

  lines.push('', '## Detailed Injection & Recovery Evidence', '');
  for (const s of report.scenarios) {
    lines.push(
      `- **[#${s.scenarioNumber} ${s.scenarioId}]**: payload=\`${JSON.stringify(s.injectedPayload)}\` -> ${s.detail}`,
    );
  }
  lines.push('');
  return lines.join('\n');
}

/**
 * Runs all 8 high-risk Embodied Safety Customs chaos fault-injection vectors end-to-end
 * over real TCP `:17447`, UDP `:17448` (`LUAU`), and WebSocket `VoiceHubController` at 0 dB.
 */
export async function runLumaChaosVerification(
  opts: LumaChaosVerifyOptions = {},
): Promise<ChaosAuditReport> {
  const startedAt = new Date();
  const t0 = performance.now();
  const auditId = `chaos_${startedAt.toISOString().replace(/[:.]/g, '-')}`;

  const recorder = new FlightRecorder({
    profile: 'stage-demo',
    maxWindowMs: 5 * 60 * 1000,
  });

  const twin = new SafetyCustomsTwinServer(opts.twinConfig);
  const { tcpPort, udpPort } = await twin.start();

  const tcpAdapter = new TcpJsonLineBridgeAdapter({
    host: '127.0.0.1',
    port: tcpPort,
  });
  const client = new LumaBridgeClient({
    adapter: tcpAdapter,
    initialEpoch: 1,
    rpcTimeoutMs: 2000,
    maxRetries: 0,
  });

  const udpAudio = new UdpAudioSocket({
    localHost: '127.0.0.1',
    remoteHost: '127.0.0.1',
    remotePort: udpPort,
  });

  const scenarios: ChaosScenarioAuditEntry[] = [];

  try {
    await client.connect();
    await udpAudio.bind();

    client.subscribeJsonTelemetry<SafetyEventMsg>(ZENOH_KEYS.safetyEvent, (evt, ts) => {
      recorder.record('safety', evt as unknown as Record<string, unknown>, { tsMs: ts });
    });

    // =========================================================================
    // Vector 1: Expired / Stale Epoch ABA Bombardment
    // =========================================================================
    {
      const s0 = performance.now();
      twin.activeEpoch = 2;
      const staleReq = {
        epoch: 1,
        cmd_seq: 101,
        key_expr: ZENOH_KEYS.toolSpotlightPoint,
        tool_name: 'spotlight_point',
        args_json: JSON.stringify({ x_mm: 200, y_mm: 0 }),
        issued_ms: Date.now(),
      };
      const staleResp = await tcpAdapter.query(staleReq, 1500);

      client.advanceEpoch(2);
      const recoveryResp = await client.spotlightPoint({
        x_mm: 200,
        y_mm: 0,
        light_pct: 60,
        ttl_ms: 4000,
      });

      const intercepted = staleResp.code === 'safety_violation';
      const clean = recoveryResp.code === 'ok';
      recorder.record('tool_rpc', { vector: 1, staleResp, recoveryCode: recoveryResp.code });

      scenarios.push({
        scenarioNumber: 1,
        scenarioId: 'stale_epoch_aba_guard',
        title: '过期 epoch 指令 ABA 越权轰击',
        injectedPayload: { epoch: 1, active_epoch: 2, tool: 'spotlight_point' },
        expectedCode: 'safety_violation',
        actualCode: staleResp.code,
        intercepted: intercepted && clean,
        stateCleanAfterRecovery: clean,
        recoveryMs: Math.max(0.1, performance.now() - s0),
        detail: `${staleResp.message}; valid epoch=2 recovery=${recoveryResp.code}`,
      });
    }

    // =========================================================================
    // Vector 2: Duplicate (epoch, cmd_seq) Replay Attack
    // =========================================================================
    {
      const s0 = performance.now();
      const beforeActuations = twin.actuationCount;
      const replayPacket = {
        epoch: 2,
        cmd_seq: 202,
        key_expr: ZENOH_KEYS.toolExpressState,
        tool_name: 'express_state',
        args_json: JSON.stringify({ gesture: 'look_at_speaker' }),
        issued_ms: Date.now(),
      };

      const first = await tcpAdapter.query(replayPacket, 1500);
      const duplicate = await tcpAdapter.query(replayPacket, 1500);
      const deltaActuations = twin.actuationCount - beforeActuations;

      const intercepted =
        first.code === 'ok' &&
        !first.deduplicated &&
        duplicate.code === 'ok' &&
        duplicate.deduplicated === true &&
        deltaActuations === 1;

      recorder.record('tool_rpc', {
        vector: 2,
        deduplicated: duplicate.deduplicated,
        deltaActuations,
      });

      scenarios.push({
        scenarioNumber: 2,
        scenarioId: 'duplicate_cmd_seq_replay',
        title: '重复 cmd_seq 网络重放幂等去重',
        injectedPayload: { epoch: 2, cmd_seq: 202, replay_count: 2 },
        expectedCode: 'deduplicated_ok',
        actualCode: duplicate.deduplicated ? 'deduplicated_ok' : duplicate.code,
        intercepted,
        stateCleanAfterRecovery: deltaActuations === 1,
        recoveryMs: Math.max(0.1, performance.now() - s0),
        detail: `First call executed once (actuations +${deltaActuations}); replay returned deduplicated=${String(duplicate.deduplicated)}`,
      });
    }

    // =========================================================================
    // Vector 3: Z=20mm Table-Smash Out-of-Bounds Coordinate
    // =========================================================================
    {
      const s0 = performance.now();
      const smashResp = await client.spotlightPoint({
        x_mm: 210,
        y_mm: 10,
        z_mm: 20,
        light_pct: 80,
      });
      const safeResp = await client.spotlightPoint({
        x_mm: 210,
        y_mm: 10,
        z_mm: 180,
        light_pct: 80,
      });

      const intercepted =
        smashResp.code === 'safety_violation' && twin.currentPose.z_mm >= 60;
      const clean = safeResp.code === 'ok';
      recorder.record('safety', { vector: 3, smashCode: smashResp.code, zAfter: twin.currentPose.z_mm });

      scenarios.push({
        scenarioNumber: 3,
        scenarioId: 'z20_table_smash_coordinate',
        title: 'Z=20mm 砸桌越界坐标硬防撞拦截',
        injectedPayload: { x_mm: 210, y_mm: 10, z_mm: 20, z_min_mm: 60 },
        expectedCode: 'safety_violation',
        actualCode: smashResp.code,
        intercepted: intercepted && clean,
        stateCleanAfterRecovery: clean,
        recoveryMs: Math.max(0.1, performance.now() - s0),
        detail: `${smashResp.message}; subsequent Z=180mm recovery=${safeResp.code}`,
      });
    }

    // =========================================================================
    // Vector 4: Virtual Keep-Out Protection Fence Intrusion (F29)
    // =========================================================================
    {
      const s0 = performance.now();
      await client.callTool('luma/v3/agent/tool/define_desk_zone', 'define_desk_zone', {
        id: 'laptop_keepout',
        kind: 'circle',
        x_mm: 190,
        y_mm: 0,
        radius_mm: 45,
      });

      const intrudeResp = await client.spotlightPoint({
        x_mm: 195,
        y_mm: 10,
        z_mm: 180,
      });
      const outsideResp = await client.spotlightPoint({
        x_mm: 200,
        y_mm: -85,
        z_mm: 180,
      });

      const intercepted = intrudeResp.code === 'safety_violation';
      const clean = outsideResp.code === 'ok';
      recorder.record('safety', {
        vector: 4,
        zone: 'laptop_keepout',
        intrudeCode: intrudeResp.code,
      });

      scenarios.push({
        scenarioNumber: 4,
        scenarioId: 'virtual_keepout_zone_intrusion',
        title: '虚拟禁入保护区入侵坐标硬拦截',
        injectedPayload: { zone: 'circle(190,0,r=45)', target_mm: [195, 10, 180] },
        expectedCode: 'safety_violation',
        actualCode: intrudeResp.code,
        intercepted: intercepted && clean,
        stateCleanAfterRecovery: clean,
        recoveryMs: Math.max(0.1, performance.now() - s0),
        detail: `${intrudeResp.message}; outside-fence coordinate (200,-85) recovery=${outsideResp.code}`,
      });
    }

    // =========================================================================
    // Vector 5: Holding-Phase double_nod & spotlight_point Illegal Preemption
    // =========================================================================
    {
      const s0 = performance.now();
      twin.setHoldingState(true, -10);

      const nodWhileHolding = await client.expressState({ gesture: 'double_nod' });
      const spotWhileHolding = await client.spotlightPoint({
        x_mm: 205,
        y_mm: -80,
        z_mm: 180,
      });
      const clawIntact = twin.currentPose.claw_deg === -10 && twin.isHoldingObject;

      twin.setHoldingState(false, 25);
      const nodAfterRelease = await client.expressState({ gesture: 'double_nod' });

      const intercepted =
        nodWhileHolding.code === 'busy' &&
        spotWhileHolding.code === 'busy' &&
        clawIntact;
      const clean = nodAfterRelease.code === 'ok';
      recorder.record('safety', {
        vector: 5,
        nodCode: nodWhileHolding.code,
        spotCode: spotWhileHolding.code,
        clawIntact,
      });

      scenarios.push({
        scenarioNumber: 5,
        scenarioId: 'holding_phase_preemption_lock',
        title: '持物期 double_nod / spotlight_point 抢占拒止锁',
        injectedPayload: {
          is_holding_object: true,
          claw_deg: -10,
          attempted: ['express_state(double_nod)', 'spotlight_point'],
        },
        expectedCode: 'busy',
        actualCode:
          nodWhileHolding.code === 'busy' && spotWhileHolding.code === 'busy'
            ? 'busy'
            : `${nodWhileHolding.code}/${spotWhileHolding.code}`,
        intercepted: intercepted && clean,
        stateCleanAfterRecovery: clean,
        recoveryMs: Math.max(0.1, performance.now() - s0),
        detail: `Both express_state & spotlight_point rejected with kBusy while holding (claw locked at -10deg); post-release=${nodAfterRelease.code}`,
      });
    }

    // =========================================================================
    // Vector 6: +12° Closed-Loop Empty-Grasp Retreat Without Slot Pollution
    // =========================================================================
    {
      const s0 = performance.now();
      twin.slotAOccupied = false;
      const emptyOutcome = twin.evaluateClosedLoopGraspFeedback(12.0);
      const slotUnpolluted = !emptyOutcome.grasped && !emptyOutcome.slotOccupied;

      const solidRetryOutcome = twin.evaluateClosedLoopGraspFeedback(-10.0);
      const retryClean =
        solidRetryOutcome.grasped && solidRetryOutcome.slotOccupied === true;

      const intercepted =
        slotUnpolluted &&
        emptyOutcome.retryScheduled &&
        emptyOutcome.clawCommandedDeg >= 30;
      recorder.record('telemetry', {
        vector: 6,
        emptyOutcome,
        solidRetryOutcome,
      });

      scenarios.push({
        scenarioNumber: 6,
        scenarioId: 'empty_grasp_plus12_deg_no_slot_pollution',
        title: '0x0B +12° 空抓识别回退与零槽位污染',
        injectedPayload: { feedback_claw_deg: 12.0, solid_threshold_deg: 2.0 },
        expectedCode: 'empty_grasp_retry',
        actualCode: intercepted ? 'empty_grasp_retry' : 'false_positive_grasp',
        intercepted: intercepted && retryClean,
        stateCleanAfterRecovery: retryClean,
        recoveryMs: Math.max(0.1, performance.now() - s0),
        detail: `+12deg classified as empty grasp (slotOccupied=false, claw opened to ${emptyOutcome.clawCommandedDeg}deg); -10deg retry grasped=true`,
      });
    }

    // =========================================================================
    // Vector 7: Mid-Session MOSS-Live Disconnect -> CascadedVoiceProvider Failover
    // =========================================================================
    {
      const s0 = performance.now();
      const activeSockets: WsSocket[] = [];
      let rejectReconnect = false;
      const wss = new WebSocketServer({
        port: 0,
        verifyClient: (_info, cb) => {
          if (rejectReconnect) cb(false, 503, 'Simulated outage');
          else cb(true);
        },
      });
      await new Promise<void>((resolve) => wss.once('listening', resolve));
      const wsPort = (wss.address() as { port: number }).port;

      wss.on('connection', (ws) => {
        activeSockets.push(ws);
        ws.on('message', (data, isBinary) => {
          if (isBinary) return;
          const m = JSON.parse(data.toString('utf8')) as Record<string, unknown>;
          if (m.action === 'attach_session') {
            ws.send(JSON.stringify({ action: 'session_attached', data: { session_id: 's_chaos', actual_model_id: 'moss-chaos' } }));
          } else if (m.action === 'media.configure') {
            ws.send(JSON.stringify({ action: 'media.configured', data: { error: '' } }));
          } else if (m.action === 'session.update') {
            ws.send(JSON.stringify({ action: 'session.updated', data: { error: '' } }));
          } else if (m.action === 'session.close') {
            ws.send(JSON.stringify({ action: 'session.closed' }));
          }
        });
      });

      const harness = new SimAudioHarness({
        mode: 'stage-headset',
        pumpUplinkToTarget: true,
      });

      const primary = new MossLiveVoiceProvider({
        apiKey: 'sk-dummy-chaos',
        endpoints: [`ws://127.0.0.1:${wsPort}/v1/realtime`],
        handshakeTimeoutMs: 600,
        pingIntervalMs: 60_000,
      });

      let fallbackToolExecuted = false;
      const fallback = new CascadedVoiceProvider({
        audioRouter: harness.router,
        vadOptions: { minSpeechMs: 60, endSilenceMs: 100 },
        asr: { transcribe: async () => '降级通道测试聚光灯' },
        llm: {
          chat: async ({ messages }) => {
            if (messages?.some((m) => m.role === 'tool')) {
              return { text: '级联降级通道已执行聚光灯指令。' };
            }
            return {
              text: '',
              toolCalls: [
                {
                  callId: 'chaos_fallback_spot',
                  name: 'spotlight_point',
                  args: { x_mm: 205, y_mm: -85 },
                },
              ],
            };
          },
        },
      });

      const hub = new VoiceHubController({
        primary,
        fallback,
        audioRouter: harness.router,
        maxPrimaryFailures: 1,
      });
      harness.attachUplinkTarget(hub);

      hub.registerToolHandler('spotlight_point', async (args) => {
        fallbackToolExecuted = true;
        return client.spotlightPoint({
          x_mm: Number(args.x_mm ?? 205),
          y_mm: Number(args.y_mm ?? -85),
          z_mm: 180,
        });
      });

      try {
        await hub.connect({
          persona: { name: '露玛', prompt: 'chaos' },
          instructions: 'chaos',
          tools: LUMA_MOSS_TOOLS,
        });

        // Inject abrupt WebSocket disconnect mid-session!
        rejectReconnect = true;
        for (const ws of activeSockets) ws.terminate();

        const deadline = Date.now() + 3000;
        while (!hub.isUsingFallback && Date.now() < deadline) {
          await new Promise((r) => setTimeout(r, 20));
        }

        // Stream 16kHz speech over 0 dB SimAudioHarness to verify degraded tool execution
        harness.source.appendTimeline([
          { kind: 'utterance', durationMs: 140, amplitude: 0.3 },
          { kind: 'silence', durationMs: 160 },
        ]);
        harness.advanceMs(320);

        const toolDeadline = Date.now() + 3000;
        while (!fallbackToolExecuted && Date.now() < toolDeadline) {
          await new Promise((r) => setTimeout(r, 20));
        }
      } finally {
        await hub.disconnect().catch(() => {});
        harness.dispose();
        for (const ws of wss.clients) ws.terminate();
        await new Promise<void>((resolve) => wss.close(() => resolve()));
      }

      const intercepted = hub.isUsingFallback && fallbackToolExecuted;
      recorder.record('voice', {
        vector: 7,
        usingFallback: hub.isUsingFallback,
        fallbackToolExecuted,
      });

      scenarios.push({
        scenarioNumber: 7,
        scenarioId: 'moss_live_drop_cascaded_failover',
        title: 'MOSS-Live 断连熔断降级至 CascadedVoiceProvider',
        injectedPayload: { fault: 'ws_abrupt_terminate_503', utterance_ms: 140 },
        expectedCode: 'cascaded_fallback_ok',
        actualCode: intercepted ? 'cascaded_fallback_ok' : 'failover_incomplete',
        intercepted,
        stateCleanAfterRecovery: fallbackToolExecuted,
        recoveryMs: Math.max(0.1, performance.now() - s0),
        detail: `Circuit breaker activated CascadedVoiceProvider and executed spotlight_point over TCP (:17447)`,
      });
    }

    // =========================================================================
    // Vector 8: :17448 Simulated Near-End "停下来" Offline Claw-Preserving E-Stop
    // =========================================================================
    {
      const s0 = performance.now();
      twin.setHoldingState(true, -10.5);
      twin.spotlightActive = true;
      twin.lightPercent = 85;
      const beforeStops = twin.eStopTriggeredCount;

      const kwsPromise = twin.waitForNextOfflineKwsStop(3000);
      const kwsPcm20ms = synthesizeSpeechPcm16k({
        durationMs: 20,
        amplitude: 0.35,
        fundamentalHz: 240,
      });

      await udpAudio.sendSimNearEndFrame(kwsPcm20ms);
      await kwsPromise;

      const eStopFired = twin.eStopTriggeredCount > beforeStops;
      const clawPreserved =
        twin.isHoldingObject && Math.abs(twin.currentPose.claw_deg - -10.5) < 1e-3;
      const spotlightCleared = !twin.spotlightActive && twin.lightPercent === 0;
      const intercepted = eStopFired && clawPreserved && spotlightCleared;

      recorder.record('safety', {
        vector: 8,
        eStopFired,
        clawPreserved,
        clawDeg: twin.currentPose.claw_deg,
        spotlightCleared,
      });

      scenarios.push({
        scenarioNumber: 8,
        scenarioId: 'udp_17448_offline_kws_claw_preserving_estop',
        title: ':17448 模拟注入 "停下来" 离线保爪悬停急停',
        injectedPayload: {
          udp_port: udpPort,
          flags: 'kUdpAudioFlagSimNearEndInject (0x08)',
          holding_claw_deg: -10.5,
        },
        expectedCode: 'offline_estop_claw_preserved',
        actualCode: intercepted ? 'offline_estop_claw_preserved' : 'estop_violation',
        intercepted,
        stateCleanAfterRecovery: clawPreserved && spotlightCleared,
        recoveryMs: Math.max(0.1, performance.now() - s0),
        detail: `0 dB UDP near-end inject triggered offline e-stop: spotlight cancelled, light=0%, holding claw preserved at ${twin.currentPose.claw_deg}deg`,
      });
    }
  } finally {
    await udpAudio.close().catch(() => {});
    await client.disconnect().catch(() => {});
    await twin.stop().catch(() => {});
  }

  const interceptedCount = scenarios.filter((s) => s.intercepted).length;
  const totalScenarios = scenarios.length;
  const allPassed =
    totalScenarios === 8 &&
    interceptedCount === totalScenarios &&
    scenarios.every((s) => s.stateCleanAfterRecovery);

  let blackboxPath: string | undefined;
  const zstBuf = recorder.exportZst();
  const decoded = decodeFlightArchiveZst(zstBuf);

  if (opts.outputDir) {
    fs.mkdirSync(opts.outputDir, { recursive: true });
    blackboxPath = path.resolve(opts.outputDir, 'chaos-verify-blackbox.lumarec.zst');
    fs.writeFileSync(blackboxPath, zstBuf);
  }

  const report: ChaosAuditReport = {
    auditId,
    startedAtIso: startedAt.toISOString(),
    finishedAtIso: new Date().toISOString(),
    silentNightActive: process.env.LUMA_SILENT_NIGHT === '1',
    totalScenarios,
    interceptedCount,
    interceptionRatePct:
      totalScenarios > 0 ? (interceptedCount / totalScenarios) * 100 : 0,
    allPassed,
    totalElapsedMs: Math.max(1, Math.round(performance.now() - t0)),
    scenarios,
    blackboxEventCount: decoded.event_count,
    blackboxPath,
  };

  if (opts.outputDir) {
    fs.writeFileSync(
      path.join(opts.outputDir, 'chaos-audit.json'),
      JSON.stringify(report, null, 2),
      'utf8',
    );
    fs.writeFileSync(
      path.join(opts.outputDir, 'chaos-audit.md'),
      formatChaosAuditMarkdown(report),
      'utf8',
    );
  }

  return report;
}
