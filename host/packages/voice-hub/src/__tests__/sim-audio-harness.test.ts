import { afterEach, describe, expect, it } from 'vitest';
import { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import { LUMA_MOSS_TOOLS } from '@luma/contracts';
import {
  CascadedVoiceProvider,
  computePcmFrameEnergyMetrics,
  decodeWavOrRawPcm16kMono,
  encodeWavPcm16Le,
  MossLiveVoiceProvider,
  SilentNullAudioSink,
  SimAudioHarness,
  SimulatedAudioSource,
  slicePcmInto20msFrames,
  synthesizeSpeechPcm16k,
  UPLINK_FRAME_BYTES_20MS,
  VoiceHubController,
} from '@luma/voice-hub';

const wsServers: WebSocketServer[] = [];

async function waitFor<T>(
  fn: () => Promise<T | null | undefined> | T | null | undefined,
  timeoutMs = 5000,
): Promise<T> {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const val = await fn();
    if (val) return val;
    await new Promise((r) => setTimeout(r, 20));
  }
  throw new Error(`waitFor timed out after ${timeoutMs}ms`);
}

afterEach(async () => {
  while (wsServers.length) {
    const wss = wsServers.pop()!;
    for (const c of wss.clients) c.terminate();
    await new Promise<void>((resolve) => wss.close(() => resolve()));
  }
});

describe('SimAudioHarness: SimulatedAudioSource & SilentNullAudioSink (F19)', () => {
  it('decodes RIFF/WAVE & raw PCM, resamples to 16kHz mono, and slices exact 640-byte 20ms frames', () => {
    const speech16k = synthesizeSpeechPcm16k({ durationMs: 100, amplitude: 0.3 });
    expect(speech16k.byteLength).toBe(5 * UPLINK_FRAME_BYTES_20MS);

    // Encode a 24kHz stereo WAV and verify decodeWavOrRawPcm16kMono normalizes back to 16kHz mono!
    const stereo24kSamples = 2400 * 2; // 100ms @ 24kHz * 2 channels
    const stereo24kBytes = new Uint8Array(stereo24kSamples * 2);
    const view = new DataView(stereo24kBytes.buffer);
    for (let i = 0; i < 2400; i += 1) {
      const s = Math.round(Math.sin((2 * Math.PI * 220 * i) / 24000) * 12000);
      view.setInt16(i * 4, s, true);
      view.setInt16(i * 4 + 2, s, true);
    }
    const wav24kStereo = encodeWavPcm16Le(stereo24kBytes, 24000, 2);
    const decoded16kMono = decodeWavOrRawPcm16kMono(wav24kStereo);
    const frames = slicePcmInto20msFrames(decoded16kMono);

    expect(frames).toHaveLength(5);
    expect(frames.every((f) => f.byteLength === UPLINK_FRAME_BYTES_20MS)).toBe(true);
    expect(computePcmFrameEnergyMetrics(frames[0]!).rms).toBeGreaterThan(0.15);

    // Non-aligned buffer pads final frame cleanly to 640 bytes
    const unaligned = new Uint8Array(700).fill(5);
    const paddedFrames = slicePcmInto20msFrames(unaligned);
    expect(paddedFrames).toHaveLength(2);
    expect(paddedFrames[0]?.byteLength).toBe(640);
    expect(paddedFrames[1]?.byteLength).toBe(640);
    expect(paddedFrames[1]?.[59]).toBe(5);
    expect(paddedFrames[1]?.[60]).toBe(0);
  });

  it('drives multi-turn scripted speech through CascadedVoiceProvider at 0 dB using 20ms monotonic stepping', async () => {
    const asrUtterances: number[] = [];
    const transcripts: Array<{ role: string; text: string }> = [];

    const cascaded = new CascadedVoiceProvider({
      vadOptions: {
        minSpeechMs: 60,
        endSilenceMs: 120,
      },
      asr: {
        transcribe: async (pcm) => {
          asrUtterances.push(pcm.byteLength);
          return `turn_${asrUtterances.length}`;
        },
      },
      llm: {
        chat: async ({ userText }) => ({ text: `ack:${userText}` }),
      },
      tts: {
        synthesize: async () => new Uint8Array(24000 * 2 * 0.2), // 200ms @ 24kHz
      },
    });

    const harness = new SimAudioHarness({
      mode: 'stage-headset',
      uplinkTarget: cascaded,
      steps: [
        { kind: 'silence', durationMs: 60 },
        { kind: 'utterance', label: 'u1', durationMs: 160, amplitude: 0.3 },
        { kind: 'silence', durationMs: 200 },
        { kind: 'utterance', label: 'u2', durationMs: 180, amplitude: 0.32 },
        { kind: 'silence', durationMs: 220 },
      ],
    });

    const controller = new VoiceHubController({
      primary: cascaded,
      audioRouter: harness.router,
    });
    controller.on('transcript', (evt) => transcripts.push(evt));

    await controller.connect({
      persona: { name: '露玛', prompt: '测试搭档' },
      instructions: 'test',
      tools: LUMA_MOSS_TOOLS,
    });

    // Advance 900ms in deterministic 20ms ticks
    harness.advanceMs(900);

    await waitFor(() =>
      transcripts.filter((t) => t.role === 'assistant').length === 2 ? true : null,
    );

    expect(asrUtterances).toHaveLength(2);
    expect(transcripts.map((t) => `${t.role}:${t.text}`)).toEqual([
      'user:turn_1',
      'assistant:ack:turn_1',
      'user:turn_2',
      'assistant:ack:turn_2',
    ]);

    await controller.disconnect();
    harness.dispose();
  });

  it('paces playback.chunk.completed ACKs accurately via SilentNullAudioSink and flushes instantaneously on exact-ms double-talk barge-in', async () => {
    const receivedActions: Array<Record<string, unknown>> = [];
    let serverSocket: WsSocket | null = null;

    const wss = new WebSocketServer({ port: 0 });
    wsServers.push(wss);
    await new Promise<void>((resolve) => wss.once('listening', resolve));
    const port = (wss.address() as { port: number }).port;

    wss.on('connection', (ws) => {
      serverSocket = ws;
      ws.on('message', (data, isBinary) => {
        if (isBinary) return;
        const msg = JSON.parse(data.toString('utf8')) as Record<string, unknown>;
        receivedActions.push(msg);
        if (msg.action === 'attach_session') {
          ws.send(JSON.stringify({ action: 'session_attached', data: { session_id: 's_sim', actual_model_id: 'moss-sim' } }));
        } else if (msg.action === 'media.configure') {
          ws.send(JSON.stringify({ action: 'media.configured', data: { error: '' } }));
        } else if (msg.action === 'session.update') {
          ws.send(JSON.stringify({ action: 'session.updated', data: { error: '' } }));
        } else if (msg.action === 'session.close') {
          ws.send(JSON.stringify({ action: 'session.closed' }));
        }
      });
    });

    let bargeInTriggeredAtMs = -1;
    const source = new SimulatedAudioSource({
      steps: [
        { kind: 'silence', durationMs: 600 },
        {
          kind: 'barge_in',
          atMs: 200,
          label: 'user_interrupt',
          durationMs: 120,
          amplitude: 0.35,
          onTrigger: (atMs) => {
            bargeInTriggeredAtMs = atMs;
          },
        },
      ],
    });
    const sink = new SilentNullAudioSink();
    const harness = new SimAudioHarness({ mode: 'embodied-farfield' });
    // Swap in our custom pre-configured source & sink on router
    harness.router.setSource('embodied-farfield', source);
    harness.router.setSink('embodied-farfield', sink);
    sink.attachRouter(harness.router);

    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-dummy-sim',
      endpoints: [`ws://127.0.0.1:${port}/v1/realtime`],
      audioRouter: harness.router,
      uplinkIntervalMs: 60_000, // Drive 20ms clock manually via harness for 100% determinism
      pingIntervalMs: 60_000,
      rotateAfterMs: 0,
    });

    await provider.connect({
      persona: { name: '露玛', prompt: 'test' },
      instructions: 'test',
      tools: LUMA_MOSS_TOOLS,
    });

    // Server streams 3 downlink audio chunks (120ms + 120ms + 120ms = 360ms total)
    for (const [idx, chunkId] of ['c1', 'c2', 'c3'].entries()) {
      serverSocket!.send(
        JSON.stringify({
          action: 'response.audio.context',
          data: { run_id: 'r_barge', turn_id: 't_1', chunk_id: chunkId, duration_ms: 120 },
        }),
      );
      serverSocket!.send(Buffer.alloc(5760, idx + 1), { binary: true });
    }
    await waitFor(() => (sink.pendingChunkCount === 3 ? true : null));

    // Step 140ms (7 ticks): chunk c1 (120ms) finishes and emits playback.chunk.completed, while c2 has 100ms left!
    for (let i = 0; i < 7; i += 1) {
      source.readFrame20ms();
      sink.advanceByMs(20);
    }

    await waitFor(() =>
      receivedActions.some(
        (a) => a.action === 'playback.chunk.completed' && a.chunk_id === 'c1',
      )
        ? true
        : null,
    );
    expect(sink.completedChunkCount).toBe(1);
    expect(sink.pendingChunkCount).toBe(2);

    // Step 4 more ticks -> reaches exact 200ms where scripted barge_in fires!
    const framesAt200: Uint8Array[] = [];
    for (let i = 0; i < 4; i += 1) {
      framesAt200.push(source.readFrame20ms()!);
      sink.advanceByMs(20);
    }
    expect(bargeInTriggeredAtMs).toBe(200);
    // Frame emitted at 200ms has non-zero voiced speech energy (not silence!)
    expect(computePcmFrameEnergyMetrics(framesAt200[3]!).rms).toBeGreaterThan(0.1);

    // Server sends semantic barge-in confirmation -> response.audio.stop flushes SilentNullAudioSink immediately!
    serverSocket!.send(JSON.stringify({ action: 'response.audio.stop' }));
    await waitFor(() =>
      receivedActions.some((a) => a.action === 'playback.stopped') ? true : null,
    );

    expect(sink.pendingChunkCount).toBe(0);
    expect(sink.clearCount).toBe(1);
    expect(sink.flushedChunkCount).toBeGreaterThanOrEqual(1);

    // Advance another 400ms after flush -> ZERO stale playback.chunk.completed ACKs for flushed chunk c3!
    sink.advanceByMs(400);
    await new Promise((r) => setTimeout(r, 40));
    expect(
      receivedActions.some(
        (a) => a.action === 'playback.chunk.completed' && a.chunk_id === 'c3',
      ),
    ).toBe(false);

    await provider.disconnect();
    sink.dispose();
    harness.dispose();
  });
});
