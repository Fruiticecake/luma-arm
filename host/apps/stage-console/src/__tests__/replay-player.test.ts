import { afterEach, describe, expect, it } from 'vitest';
import WebSocket from 'ws';
import { FlightRecorder } from '@luma/flight-recorder';
import {
  extractReplayMarkers,
  renderStageConsoleHtml,
  ReplayPlayerController,
  StageConsoleServer,
  type StageConsoleClientCommand,
  type StageConsoleControlCommand,
} from '@luma/stage-console';

const servers: StageConsoleServer[] = [];

afterEach(async () => {
  while (servers.length > 0) {
    await servers.pop()!.stop();
  }
});

function buildSampleBlackbox(): FlightRecorder {
  const rec = new FlightRecorder({ profile: 'stage-demo', keyframeIntervalEvents: 16 });
  const t0 = 1_700_000_000_000;

  rec.record(
    'telemetry',
    {
      epoch: 3,
      activeSkill: 'tidy_desk',
      items: [
        { label: 'bottle_orange', x_mm: 240, y_mm: 20, present: true },
        { label: 'bottle_blue', x_mm: 280, y_mm: -75, present: true },
      ],
    },
    { tsMs: t0 },
  );
  rec.record(
    'tool_rpc',
    {
      type: 'embodied.tool_invoked',
      toolName: 'spotlight_point',
      code: 'ok',
      args: { x_mm: 240, y_mm: 20 },
    },
    { tsMs: t0 + 500, key: 'spotlight_point' },
  );
  // Two events at identical millisecond timestamp (t0 + 1000) to verify deterministic single-stepping!
  rec.record(
    'tool_rpc',
    {
      toolName: 'express_state',
      code: 'busy',
      reason: 'kBusy: gripper holding object',
    },
    { tsMs: t0 + 1000, key: 'express_state' },
  );
  rec.record(
    'safety',
    {
      type: 'skydive.tool_blocked',
      toolName: 'orch_dispatch',
      reason: 'Blocked in Skydive guidance mode',
    },
    { tsMs: t0 + 1000 },
  );
  rec.record(
    'safety',
    {
      type: 'skydive.human_override',
      source: 'esc_hotkey',
      elapsedMs: 0.6,
      preserveClaw: true,
    },
    { tsMs: t0 + 2000 },
  );
  rec.record(
    'tool_rpc',
    {
      toolName: 'run_skill',
      args: { skill: 'stop', preserve_claw: true },
      code: 'ok',
    },
    { tsMs: t0 + 3000, key: 'run_skill' },
  );
  rec.record(
    'orch',
    {
      taskId: 'tsk_f32',
      title: 'Replay Verification',
      status: 'done',
      scope: 'docs/**',
    },
    { tsMs: t0 + 4000 },
  );

  return rec;
}

describe('F32 ReplayPlayerController & offline .lumarec.zst stage-console scrubber', () => {
  it('advances virtual clock accurately across 0.5x / 1x / 2x / 4x speeds, seeks keyframes, and single-steps same-timestamp events', () => {
    const rec = buildSampleBlackbox();
    const zst = rec.exportZst();
    const player = ReplayPlayerController.fromZst(zst);

    expect(player.isReplayActive).toBe(true);
    expect(player.durationMs).toBe(4000);
    expect(player.totalEvents).toBe(7);

    // 1. Speed progression: 0.5x -> 1x -> 2x -> 4x
    player.play();
    player.setSpeed(0.5);
    expect(player.tick(400).currentOffsetMs).toBe(200); // 400 * 0.5 = 200ms

    player.setSpeed(1);
    expect(player.tick(300).currentOffsetMs).toBe(500); // +300ms = 500ms
    expect(player.currentEventIndex).toBe(1);

    player.setSpeed(2);
    expect(player.tick(500).currentOffsetMs).toBe(1500); // +1000ms = 1500ms

    player.setSpeed(4);
    const endState = player.tick(700); // +2800ms -> clamped to 4000ms & auto-paused!
    expect(endState.currentOffsetMs).toBe(4000);
    expect(player.isPlaying).toBe(false);
    expect(endState.snapshot.orch.tasks.tsk_f32?.status).toBe('done');

    // 2. Random scrubber seek backwards to 0ms and 2000ms
    const s0 = player.seek(0);
    expect(s0.currentEventIndex).toBe(0);
    expect(s0.snapshot.desk.objects.bottle_orange?.x_mm).toBe(240);
    expect(s0.snapshot.orch.tasks.tsk_f32).toBeUndefined();

    // 3. Deterministic single-step across identical-timestamp events (indices 2 and 3 both @ +1000ms)
    player.seekToEventIndex(1);
    const step2 = player.stepForward();
    expect(step2.currentEventIndex).toBe(2);
    expect(step2.currentEvent?.key).toBe('express_state');

    const step3 = player.stepForward();
    expect(step3.currentEventIndex).toBe(3);
    expect(step3.currentEvent?.payload.type).toBe('skydive.tool_blocked');

    const back2 = player.stepBackward();
    expect(back2.currentEventIndex).toBe(2);
  });

  it('extracts tool_rpc, safety_block (SafetyGuard/kBusy), human_override, and emergency_stop markers and supports one-click jumping', () => {
    const rec = buildSampleBlackbox();
    const archive = rec.buildArchive();
    const markers = extractReplayMarkers(archive);

    expect(markers.map((m) => m.category)).toEqual([
      'tool_rpc',
      'safety_block', // express_state code=busy
      'safety_block', // skydive.tool_blocked
      'human_override', // skydive.human_override
      'emergency_stop', // run_skill(stop)
    ]);

    const player = ReplayPlayerController.fromArchive(archive);
    expect(player.safetyMarkers).toHaveLength(4);

    // Cycle through safety/override/estop markers and wrap around cleanly
    const hit1 = player.jumpToNextSafetyMarker();
    expect(hit1?.marker.category).toBe('safety_block');
    expect(hit1?.state.currentEventIndex).toBe(2);

    const hit2 = player.jumpToNextSafetyMarker();
    expect(hit2?.marker.category).toBe('safety_block');
    expect(hit2?.state.currentEventIndex).toBe(3);

    const hit3 = player.jumpToNextSafetyMarker();
    expect(hit3?.marker.category).toBe('human_override');
    expect(hit3?.state.currentEventIndex).toBe(4);

    const hit4 = player.jumpToNextSafetyMarker();
    expect(hit4?.marker.category).toBe('emergency_stop');
    expect(hit4?.state.currentEventIndex).toBe(5);

    // Wrap back to first safety marker
    const hitWrap = player.jumpToNextSafetyMarker();
    expect(hitWrap?.state.currentEventIndex).toBe(2);

    // Direct jump by marker ID
    const toolMarker = markers[0]!;
    const jumped = player.jumpToMarker(toolMarker.id);
    expect(jumped?.currentEventIndex).toBe(1);
  });

  it('enforces hard outbound control quarantine in both ReplayPlayerController and StageConsoleServer WS + decodes local .lumarec.zst offline', async () => {
    const rec = buildSampleBlackbox();
    const zstBytes = rec.exportZst();

    // 1. Controller-level outbound quarantine
    const player = new ReplayPlayerController();
    expect(player.isControlQuarantined).toBe(false);
    expect(player.guardOutboundControl({ type: 'run_skill', skill: 'tidy_desk' }).allowed).toBe(
      true,
    );

    player.loadZst(zstBytes);
    expect(player.isControlQuarantined).toBe(true);
    const blocked = player.guardOutboundControl({ type: 'run_skill', skill: 'tidy_desk' });
    expect(blocked).toEqual({
      allowed: false,
      reason: 'REPLAY_MODE_CONTROL_QUARANTINED',
    });
    expect(player.quarantinedControlAttempts).toBe(1);

    player.unloadArchive();
    expect(player.isControlQuarantined).toBe(false);

    // 2. StageConsoleServer HTTP offline zst decode + WS replay quarantine
    const liveControlLog: StageConsoleControlCommand[] = [];
    const liveClientCommands: StageConsoleClientCommand[] = [];
    const server = new StageConsoleServer({
      port: 0,
      recorder: rec,
      onControlCommand: (cmd) => liveControlLog.push(cmd),
    });
    servers.push(server);
    server.on('client_command', (cmd: StageConsoleClientCommand) => liveClientCommands.push(cmd));

    const { url, port } = await server.start();

    // Decode .lumarec.zst locally via POST /api/replay/decode-zst (zero internet / zero external WASM)
    const decodeRes = await fetch(`${url}/api/replay/decode-zst`, {
      method: 'POST',
      body: zstBytes,
    });
    expect(decodeRes.status).toBe(200);
    const decodedJson = (await decodeRes.json()) as {
      ok: boolean;
      archive: { format: string; event_count: number };
    };
    expect(decodedJson.ok).toBe(true);
    expect(decodedJson.archive.format).toBe('lumarec-v1');
    expect(decodedJson.archive.event_count).toBe(7);

    // Verify offline HTML contains speed buttons, single-step controls, and markers track with zero external URLs
    const offlineHtml = renderStageConsoleHtml({
      offline: true,
      embeddedArchive: rec.buildArchive(),
    });
    expect(offlineHtml).toContain("connect-src 'none'");
    expect(offlineHtml).toContain('data-replay-speed="0.5"');
    expect(offlineHtml).toContain('data-replay-speed="4"');
    expect(offlineHtml).toContain('id="replayMarkersTrack"');
    expect(offlineHtml).toContain('id="stepBackBtn"');
    expect(offlineHtml).toContain('id="stepFwdBtn"');
    expect(offlineHtml).toContain('id="nextSafetyMarkerBtn"');

    // Connect headless WS client, activate replay quarantine, and assert 0 live control commands leak through
    const ws = new WebSocket(`ws://127.0.0.1:${port}/ws`);
    const wsRx: Array<Record<string, unknown>> = [];
    ws.on('message', (raw) => {
      wsRx.push(JSON.parse(raw.toString('utf8')) as Record<string, unknown>);
    });
    await new Promise<void>((resolve, reject) => {
      if (ws.readyState === WebSocket.OPEN) {
        resolve();
        return;
      }
      ws.once('open', () => resolve());
      ws.once('error', reject);
    });

    ws.send(JSON.stringify({ type: 'replay.set_active', active: true }));
    ws.send(JSON.stringify({ action: 'set_audio_mode', mode: 'stage-ptt' }));
    ws.send(JSON.stringify({ type: 'skydive.set_mode', mode: 'execution' }));
    ws.send(JSON.stringify({ type: 'omnibox.text_input', text: '抓水瓶' }));

    await new Promise((r) => setTimeout(r, 80));
    expect(server.isReplayQuarantined).toBe(true);
    expect(server.quarantinedControlAttempts).toBe(3);
    expect(liveControlLog).toHaveLength(0);
    expect(liveClientCommands).toHaveLength(0);
    expect(wsRx.some((m) => m.type === 'replay.control_quarantined')).toBe(true);

    // Exit replay quarantine -> live control resumes normally
    ws.send(JSON.stringify({ type: 'replay.set_active', active: false }));
    ws.send(JSON.stringify({ type: 'skydive.set_mode', mode: 'execution' }));
    await new Promise((r) => setTimeout(r, 60));
    expect(server.isReplayQuarantined).toBe(false);
    expect(liveClientCommands).toHaveLength(1);

    ws.close();
  });
});
