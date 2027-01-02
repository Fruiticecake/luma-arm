import http from 'node:http';
import { afterEach, describe, expect, it } from 'vitest';
import { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import { LUMA_MOSS_TOOLS } from '@luma/contracts';
import {
  AudioRouter,
  CascadedVoiceProvider,
  computePcmFrameEnergyMetrics,
  EnergyVadSegmenter,
  InMemoryAudioEndpoint,
  MossLiveVoiceProvider,
  UPLINK_FRAME_BYTES_20MS,
  VoiceHubController,
  type VadUtteranceSegment,
} from '@luma/voice-hub';

const httpServers: http.Server[] = [];
const wsServers: WebSocketServer[] = [];

/** Synthesizes a 20ms (320-sample, 640-byte) 16kHz S16LE sine-wave frame with given peak amplitude [0, 1]. */
function makeSineFrame20ms(amplitude: number, freqHz = 240, phaseOffset = 0): Uint8Array {
  const samples = 320;
  const buf = new Uint8Array(UPLINK_FRAME_BYTES_20MS);
  const view = new DataView(buf.buffer);
  const clamped = Math.max(0, Math.min(0.99, amplitude));
  for (let i = 0; i < samples; i += 1) {
    const t = (i + phaseOffset) / 16000;
    const val = Math.round(Math.sin(2 * Math.PI * freqHz * t) * clamped * 32767);
    view.setInt16(i * 2, val, true);
  }
  return buf;
}

async function waitFor<T>(
  fn: () => Promise<T | null | undefined> | T | null | undefined,
  timeoutMs = 5000,
): Promise<T> {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const val = await fn();
    if (val) return val;
    await new Promise((r) => setTimeout(r, 25));
  }
  throw new Error(`waitFor timed out after ${timeoutMs}ms`);
}

afterEach(async () => {
  while (wsServers.length) {
    const wss = wsServers.pop()!;
    for (const client of wss.clients) client.terminate();
    await new Promise<void>((resolve) => wss.close(() => resolve()));
  }
  while (httpServers.length) {
    const srv = httpServers.pop()!;
    await new Promise<void>((resolve) => srv.close(() => resolve()));
  }
});

describe('CascadedVoiceProvider & EnergyVadSegmenter (F21)', () => {
  it('filters short impulsive noise spikes, segments speech utterances accurately, and enforces maxUtteranceMs cap', () => {
    const silence = makeSineFrame20ms(0);
    const loudSpeech = makeSineFrame20ms(0.25, 220);

    expect(computePcmFrameEnergyMetrics(silence).rms).toBe(0);
    expect(computePcmFrameEnergyMetrics(loudSpeech).rms).toBeGreaterThan(0.15);

    let onsetCount = 0;
    const vad = new EnergyVadSegmenter({
      frameDurationMs: 20,
      startRmsThreshold: 0.04,
      endRmsThreshold: 0.02,
      minSpeechMs: 80, // 4 frames
      endSilenceMs: 120, // 6 frames
      maxUtteranceMs: 400, // 20 frames max cap
      preRollFrames: 2,
      onSpeechStarted: () => {
        onsetCount += 1;
      },
    });

    const segments: VadUtteranceSegment[] = [];
    const feed = (frame: Uint8Array, count: number) => {
      for (let i = 0; i < count; i += 1) {
        const seg = vad.pushFrame(frame);
        if (seg) segments.push(seg);
      }
    };

    // 1. Short 2-frame (40ms < 80ms minSpeechMs) impulsive noise glitch -> MUST be filtered out!
    feed(silence, 5);
    feed(loudSpeech, 2);
    feed(silence, 10);
    expect(onsetCount).toBe(0);
    expect(segments).toHaveLength(0);

    // 2. Normal 8-frame (160ms) utterance followed by 6 frames (120ms) of trailing silence -> emits silence_end!
    feed(loudSpeech, 8);
    expect(onsetCount).toBe(1);
    feed(silence, 6);
    expect(segments).toHaveLength(1);
    expect(segments[0]?.reason).toBe('silence_end');
    // 2 pre-roll + 8 speech + 6 trailing silence = 16 frames (320ms)
    expect(segments[0]?.frameCount).toBe(16);
    expect(segments[0]?.pcm.byteLength).toBe(16 * UPLINK_FRAME_BYTES_20MS);

    // 3. Continuous speech exceeding maxUtteranceMs (400ms = 20 frames) -> forces max_duration cut!
    feed(loudSpeech, 25);
    expect(segments).toHaveLength(2);
    expect(segments[1]?.reason).toBe('max_duration');
    expect(segments[1]?.durationMs).toBe(400);
  });

  it('takes over on mid-session MOSS-Live disconnect, executes multi-step OpenAI-compatible tool-calling (spotlight_point + run_skill + orch_dispatch), and supports primary recovery', async () => {
    // 1. Start mock OpenAI-compatible /v1/chat/completions server with multi-step tool-calling
    const openAiRequests: Array<Record<string, unknown>> = [];
    const openAiServer = http.createServer(async (req, res) => {
      const chunks: Buffer[] = [];
      for await (const c of req) chunks.push(Buffer.isBuffer(c) ? c : Buffer.from(c));
      const body = JSON.parse(Buffer.concat(chunks).toString('utf8') || '{}') as {
        messages?: Array<{ role: string; content?: string | null; name?: string }>;
        tools?: Array<{ function: { name: string } }>;
      };
      openAiRequests.push(body as unknown as Record<string, unknown>);

      const messages = body.messages ?? [];
      const toolOutputs = messages.filter((m) => m.role === 'tool');

      res.writeHead(200, { 'Content-Type': 'application/json' });

      // Round 1: no tool results yet -> invoke spotlight_point AND run_skill
      if (toolOutputs.length === 0) {
        res.end(
          JSON.stringify({
            choices: [
              {
                message: {
                  role: 'assistant',
                  content: null,
                  tool_calls: [
                    {
                      id: 'call_spot_1',
                      type: 'function',
                      function: {
                        name: 'spotlight_point',
                        arguments: JSON.stringify({ x_mm: 240, y_mm: -35, light_pct: 80, ttl_ms: 5000 }),
                      },
                    },
                    {
                      id: 'call_skill_1',
                      type: 'function',
                      function: {
                        name: 'run_skill',
                        arguments: JSON.stringify({ skill: 'tidy_desk' }),
                      },
                    },
                  ],
                },
              },
            ],
          }),
        );
        return;
      }

      // Round 2: after embodied tools succeed -> chain orch_dispatch!
      if (toolOutputs.length === 2) {
        res.end(
          JSON.stringify({
            choices: [
              {
                message: {
                  role: 'assistant',
                  content: null,
                  tool_calls: [
                    {
                      id: 'call_orch_1',
                      type: 'function',
                      function: {
                        name: 'orch_dispatch',
                        arguments: JSON.stringify({
                          title: '记录降级演练日志',
                          description: '整理级联工具调用指标',
                          scope: 'docs/**',
                          agent: 'antigravity',
                        }),
                      },
                    },
                  ],
                },
              },
            ],
          }),
        );
        return;
      }

      // Round 3: all 3 tool outputs present -> return spoken assistant summary
      res.end(
        JSON.stringify({
          choices: [
            {
              message: {
                role: 'assistant',
                content: '已为您打聚光灯、启动桌面整理，并派发了后台开发记录任务。',
              },
            },
          ],
        }),
      );
    });
    httpServers.push(openAiServer);
    await new Promise<void>((resolve) => openAiServer.listen(0, '127.0.0.1', () => resolve()));
    const openAiPort = (openAiServer.address() as { port: number }).port;

    // 2. Start controllable mock MOSS-Live WS server so we can drop it mid-session
    let rejectMossUpgrade = false;
    const activeMossSockets: WsSocket[] = [];
    const mossWss = new WebSocketServer({
      port: 0,
      verifyClient: (_info, cb) => {
        if (rejectMossUpgrade) {
          cb(false, 503, 'Down');
          return;
        }
        cb(true);
      },
    });
    wsServers.push(mossWss);
    await new Promise<void>((resolve) => mossWss.once('listening', resolve));
    const mossPort = (mossWss.address() as { port: number }).port;
    const mossUrl = `ws://127.0.0.1:${mossPort}/v1/realtime?model=moss-live-1.1`;

    mossWss.on('connection', (ws) => {
      activeMossSockets.push(ws);
      ws.on('message', (data, isBinary) => {
        if (isBinary) return;
        const msg = JSON.parse(data.toString('utf8')) as Record<string, unknown>;
        if (msg.action === 'attach_session') {
          ws.send(JSON.stringify({ action: 'session_attached', data: { session_id: 's_moss', actual_model_id: 'moss-1.1' } }));
        } else if (msg.action === 'media.configure') {
          ws.send(JSON.stringify({ action: 'media.configured', data: { error: '' } }));
        } else if (msg.action === 'session.update') {
          ws.send(JSON.stringify({ action: 'session.updated', data: { error: '' } }));
        } else if (msg.action === 'session.close') {
          ws.send(JSON.stringify({ action: 'session.closed' }));
        }
      });
    });

    const sink = new InMemoryAudioEndpoint();
    const router = new AudioRouter({ initialMode: 'stage-headset', defaultSink: sink });

    const primary = new MossLiveVoiceProvider({
      apiKey: 'sk-dummy-test',
      endpoints: [mossUrl],
      handshakeTimeoutMs: 800,
      pingIntervalMs: 60_000,
    });

    let asrCalls = 0;
    const fallback = new CascadedVoiceProvider({
      audioRouter: router,
      vadOptions: {
        minSpeechMs: 60,
        endSilenceMs: 100,
      },
      asr: {
        transcribe: async (pcm) => {
          asrCalls += 1;
          expect(pcm.byteLength).toBeGreaterThan(UPLINK_FRAME_BYTES_20MS * 4);
          return '帮我照一下水瓶、整理桌面并记一下日志';
        },
      },
      openAi: {
        endpoint: `http://127.0.0.1:${openAiPort}/v1`,
        apiKey: 'sk-local-mock',
        model: 'mock-tool-llm',
      },
      tts: {
        synthesize: async () => new Uint8Array(960), // silent memory PCM
      },
    });

    const hub = new VoiceHubController({
      primary,
      fallback,
      audioRouter: router,
      maxPrimaryFailures: 1,
    });

    const executedTools: Array<{ name: string; args: Record<string, unknown> }> = [];
    hub.registerToolHandler('spotlight_point', (args) => {
      executedTools.push({ name: 'spotlight_point', args });
      return { accepted: true, x_mm: args.x_mm, y_mm: args.y_mm };
    });
    hub.registerToolHandler('run_skill', (args) => {
      executedTools.push({ name: 'run_skill', args });
      return { accepted: true, skill: args.skill };
    });
    hub.registerToolHandler('orch_dispatch', (args) => {
      executedTools.push({ name: 'orch_dispatch', args });
      return { accepted: true, task_id: 'tsk_fallback_01', routed_worker: 'antigravity-dev' };
    });

    const transcripts: Array<{ role: string; text: string }> = [];
    hub.on('transcript', (t) => transcripts.push(t));

    // Connect initially on healthy MOSS-Live primary
    const initialInfo = await hub.connect({
      persona: { name: '露玛', prompt: '测试搭档' },
      instructions: 'L1 summary',
      tools: LUMA_MOSS_TOOLS,
    });
    expect(initialInfo.provider).toBe('moss-live');
    expect(hub.isUsingFallback).toBe(false);

    // Simulate abrupt mid-session MOSS-Live drop!
    rejectMossUpgrade = true;
    for (const ws of activeMossSockets) {
      ws.terminate();
    }

    await waitFor(() => (hub.isUsingFallback ? true : null));
    expect(hub.activeProvider.kind).toBe('cascaded');

    // Stream synthetic 16kHz PCM speech + trailing silence through VoiceHub -> Energy VAD -> ASR -> OpenAI Tool Loop!
    const speechFrame = makeSineFrame20ms(0.28, 260);
    const silenceFrame = makeSineFrame20ms(0);
    for (let i = 0; i < 6; i += 1) hub.sendUplinkPcm20ms(speechFrame);
    for (let i = 0; i < 7; i += 1) hub.sendUplinkPcm20ms(silenceFrame);

    await waitFor(() =>
      transcripts.some((t) => t.role === 'assistant' && t.text.includes('后台开发记录任务'))
        ? true
        : null,
    );

    expect(asrCalls).toBe(1);
    expect(executedTools.map((t) => t.name)).toEqual([
      'spotlight_point',
      'run_skill',
      'orch_dispatch',
    ]);
    expect(openAiRequests).toHaveLength(3);
    expect(sink.downlinkChunks.length).toBeGreaterThanOrEqual(1);

    // Verify recovery probe: while MOSS-Live is still down, tryRecoverPrimary() stays on cascaded
    expect(await hub.tryRecoverPrimary()).toBe(false);
    expect(hub.isUsingFallback).toBe(true);

    // Bring MOSS-Live back online -> tryRecoverPrimary() switches cleanly back to moss-live!
    rejectMossUpgrade = false;
    expect(await hub.tryRecoverPrimary()).toBe(true);
    expect(hub.isUsingFallback).toBe(false);
    expect(hub.activeProvider.kind).toBe('moss-live');

    await hub.disconnect();
  });
});
