import { afterEach, describe, expect, it } from 'vitest';
import { WebSocketServer, type WebSocket as WsSocket } from 'ws';
import { LUMA_MOSS_TOOLS } from '@luma/contracts';
import {
  AudioRouter,
  CascadedVoiceProvider,
  InMemoryAudioEndpoint,
  MossLiveVoiceProvider,
  UPLINK_FRAME_BYTES_20MS,
  VoiceHubController,
} from '@luma/voice-hub';

interface MockServerState {
  server: WebSocketServer;
  url: string;
  receivedActions: Array<Record<string, unknown>>;
  receivedHeaders: Array<Record<string, unknown>>;
  receivedUrls: string[];
  binaryFrameSizes: number[];
  sockets: WsSocket[];
}

const servers: WebSocketServer[] = [];

async function startMockMossServer(opts?: { rejectUpgrade?: boolean }): Promise<MockServerState> {
  const state: MockServerState = {
    server: null as unknown as WebSocketServer,
    url: '',
    receivedActions: [],
    receivedHeaders: [],
    receivedUrls: [],
    binaryFrameSizes: [],
    sockets: [],
  };

  const server = new WebSocketServer({
    port: 0,
    verifyClient: (info, cb) => {
      state.receivedHeaders.push({ ...info.req.headers });
      state.receivedUrls.push(info.req.url ?? '');
      if (opts?.rejectUpgrade) {
        cb(false, 503, 'Unavailable');
        return;
      }
      cb(true);
    },
  });
  state.server = server;
  servers.push(server);

  await new Promise<void>((resolve) => server.once('listening', resolve));
  const addr = server.address() as { port: number };
  state.url = `ws://127.0.0.1:${addr.port}/v1/realtime?model=moss-live-1.1`;

  let sessionSeq = 1;
  server.on('connection', (ws) => {
    state.sockets.push(ws);
    ws.on('message', (data, isBinary) => {
      if (isBinary) {
        const len = Buffer.isBuffer(data) ? data.byteLength : Array.isArray(data) ? Buffer.concat(data).byteLength : data.byteLength;
        state.binaryFrameSizes.push(len);
        return;
      }
      const msg = JSON.parse(data.toString('utf8')) as Record<string, unknown>;
      state.receivedActions.push(msg);

      switch (msg.action) {
        case 'attach_session':
          ws.send(
            JSON.stringify({
              action: 'session_attached',
              data: {
                session_id: msg.session_id ?? `sess_${sessionSeq++}`,
                actual_model_id: 'moss-live-1.1-mock',
              },
            }),
          );
          break;
        case 'media.configure':
          ws.send(JSON.stringify({ action: 'media.configured', data: { error: '' } }));
          break;
        case 'session.update':
          ws.send(JSON.stringify({ action: 'session.updated', data: { error: '' } }));
          break;
        case 'session.close':
          ws.send(JSON.stringify({ action: 'session.closed' }));
          break;
        default:
          break;
      }
    });
  });

  return state;
}

afterEach(async () => {
  while (servers.length) {
    const s = servers.pop()!;
    for (const client of s.clients) {
      client.terminate();
    }
    await new Promise<void>((resolve) => s.close(() => resolve()));
  }
});

describe('@luma/voice-hub', () => {
  it('completes 7-step MOSS-Live handshake with Bearer header, zero query secret, and 20ms 640B silence pacing', async () => {
    const mock = await startMockMossServer();
    const audioEndpoint = new InMemoryAudioEndpoint();
    const router = new AudioRouter({
      initialMode: 'stage-headset',
      sources: { 'stage-headset': audioEndpoint },
      defaultSink: audioEndpoint,
    });

    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-test-secret-token',
      endpoints: [mock.url],
      audioRouter: router,
      pingIntervalMs: 60_000,
    });

    const info = await provider.connect({
      persona: { name: '露玛', prompt: '测试搭档' },
      instructions: 'L1 hot board',
      tools: LUMA_MOSS_TOOLS,
      replyLanguage: 'zh-CN', // Should normalize to "zh"
    });

    // Wait briefly for 20ms silence frames
    await new Promise((r) => setTimeout(r, 90));

    expect(info.modelId).toBe('moss-live-1.1-mock');
    expect(mock.receivedHeaders[0].authorization).toBe('Bearer sk-test-secret-token');
    expect(mock.receivedUrls[0]).not.toContain('sk-test-secret-token');

    const actionOrder = mock.receivedActions.map((a) => a.action);
    expect(actionOrder.slice(0, 7)).toEqual([
      'attach_session',
      'media.configure',
      'media.output.configure',
      'change_voice',
      'client_context.update',
      'session.update',
      'mic_state',
    ]);

    const sessionUpdate = mock.receivedActions[5] as { session: { reply_language: string } };
    expect(sessionUpdate.session.reply_language).toBe('zh');

    expect(mock.binaryFrameSizes.length).toBeGreaterThanOrEqual(2);
    expect(mock.binaryFrameSizes.every((n) => n === UPLINK_FRAME_BYTES_20MS)).toBe(true);

    await provider.disconnect();
    expect(mock.receivedActions.some((a) => a.action === 'session.close')).toBe(true);
  });

  it('fails over from primary endpoint to backup endpoint (api.moss.cn -> api.mosi.cn)', async () => {
    const downPrimary = await startMockMossServer({ rejectUpgrade: true });
    const backup = await startMockMossServer();

    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-test',
      endpoints: [downPrimary.url, backup.url],
      handshakeTimeoutMs: 2000,
    });

    const info = await provider.connect({
      persona: { name: '露玛', prompt: 'test' },
      instructions: 'test',
      tools: LUMA_MOSS_TOOLS,
    });
    expect(info.endpoint).toBe(backup.url);
    await provider.disconnect();
  });

  it('handles playback ACK loop, semantic barge-in (ignores input.speech.started), call_id dedup, and input_image', async () => {
    const mock = await startMockMossServer();
    const sink = new InMemoryAudioEndpoint();
    const router = new AudioRouter({ initialMode: 'embodied-farfield', defaultSink: sink });
    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-test',
      endpoints: [mock.url],
      audioRouter: router,
      rotateAfterMs: 0,
    });

    const toolCalls: string[] = [];
    const bargeIns: number[] = [];
    provider.on('tool_call', (evt) => toolCalls.push(evt.callId));
    provider.on('barge_in', (evt) => bargeIns.push(evt.playedAudioMs));

    await provider.connect({
      persona: { name: '露玛', prompt: 'test' },
      instructions: 'test',
      tools: LUMA_MOSS_TOOLS,
    });

    const serverWs = mock.sockets[0];

    // Push audio context + binary PCM chunk
    serverWs.send(
      JSON.stringify({
        action: 'response.audio.context',
        data: { run_id: 'r1', turn_id: 't1', chunk_id: 'c1', duration_ms: 240 },
      }),
    );
    serverWs.send(Buffer.alloc(480), { binary: true });
    await new Promise((r) => setTimeout(r, 30));
    expect(sink.downlinkChunks).toHaveLength(1);

    // input.speech.started MUST NOT flush playback (ignore backchannels like "嗯")
    serverWs.send(JSON.stringify({ action: 'input.speech.started' }));
    await new Promise((r) => setTimeout(r, 30));
    expect(sink.downlinkChunks).toHaveLength(1);
    expect(bargeIns).toHaveLength(0);

    // Mark chunk played -> sends playback.chunk.completed
    router.markNextChunkPlayed();
    provider.reportChunkPlaybackCompleted('r1', 't1', 'c1', 240);
    serverWs.send(
      JSON.stringify({ action: 'response.audio.context', data: { run_id: 'r1', turn_id: 't1', chunk_id: 'c2', duration_ms: 200 } }),
    );
    serverWs.send(Buffer.alloc(480), { binary: true });
    await new Promise((r) => setTimeout(r, 30));

    // Server confirms semantic barge-in -> response.audio.stop flushes immediately & sends playback.stopped
    const t0 = performance.now();
    serverWs.send(JSON.stringify({ action: 'response.audio.stop' }));
    await new Promise((r) => setTimeout(r, 30));
    expect(performance.now() - t0).toBeLessThan(100);
    expect(sink.downlinkChunks).toHaveLength(0);
    expect(bargeIns).toEqual([240]);

    const stoppedPkt = mock.receivedActions.find((a) => a.action === 'playback.stopped');
    expect(stoppedPkt).toMatchObject({
      action: 'playback.stopped',
      run_id: 'r1',
      turn_id: 't1',
      played_audio_ms: 240,
      reason: 'barge_in',
    });

    // call_id deduplication
    serverWs.send(
      JSON.stringify({
        action: 'response.function_call_arguments.done',
        data: { call_id: 'call_dup_1', name: 'query_desk_memory', arguments: '{"query":"手机"}' },
      }),
    );
    serverWs.send(
      JSON.stringify({
        action: 'response.function_call_arguments.done',
        data: { call_id: 'call_dup_1', name: 'query_desk_memory', arguments: '{"query":"手机"}' },
      }),
    );
    await new Promise((r) => setTimeout(r, 30));
    expect(toolCalls).toEqual(['call_dup_1']);

    // Zero-surcharge camera snapshot injection
    provider.injectImageJpeg('AQIDBA==', '桌面现状');
    await new Promise((r) => setTimeout(r, 30));
    const imgItem = mock.receivedActions.find((a) => {
      if (a.action !== 'conversation.item.create') return false;
      const item = a.item as { content?: Array<{ type: string }> };
      return item?.content?.some((c) => c.type === 'input_image');
    });
    expect(imgItem).toBeDefined();

    await provider.disconnect();
  });

  it('rotates WS session gracefully before timeout cap', async () => {
    const mock = await startMockMossServer();
    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-test',
      endpoints: [mock.url],
      rotateAfterMs: 120,
      pingIntervalMs: 60_000,
    });

    const rotatedPromise = new Promise<string>((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error('Timed out waiting for session rotation')), 3000);
      provider.once('rotated', (info) => {
        clearTimeout(timer);
        resolve(info.sessionId);
      });
    });

    const first = await provider.connect({
      persona: { name: '露玛', prompt: 'test' },
      instructions: 'test',
      tools: LUMA_MOSS_TOOLS,
    });
    const rotatedSessionId = await rotatedPromise;
    expect(rotatedSessionId).toBe(first.sessionId);

    await provider.disconnect();
  });

  it('hot-switches audio modes without reconnecting and gates PTT with 640B silence', () => {
    const farSource = new InMemoryAudioEndpoint();
    const pttSource = new InMemoryAudioEndpoint();
    const farFrame = new Uint8Array(640).fill(1);
    const pttFrame = new Uint8Array(640).fill(2);
    farSource.pushUplink(farFrame);
    pttSource.pushUplink(pttFrame);

    const router = new AudioRouter({
      initialMode: 'embodied-farfield',
      sources: { 'embodied-farfield': farSource, 'stage-ptt': pttSource },
    });

    expect(router.readUplinkFrame20ms()[0]).toBe(1);

    router.switchMode('stage-ptt');
    // Released -> MUST emit 640B zero-PCM silence
    const muted = router.readUplinkFrame20ms();
    expect(muted.byteLength).toBe(640);
    expect(muted.every((b) => b === 0)).toBe(true);

    // Pressed -> passes PTT mic frame
    router.setPttPressed(true);
    expect(router.readUplinkFrame20ms()[0]).toBe(2);
  });

  it('trips circuit breaker to CascadedVoiceProvider when primary MOSS-Live fails', async () => {
    const downPrimary = await startMockMossServer({ rejectUpgrade: true });
    const router = new AudioRouter({ initialMode: 'stage-headset' });
    const primary = new MossLiveVoiceProvider({
      apiKey: 'sk-test',
      endpoints: [downPrimary.url],
      handshakeTimeoutMs: 1500,
    });
    const fallback = new CascadedVoiceProvider({
      llm: {
        chat: async ({ userText }) => ({ text: `fallback-echo:${userText}` }),
      },
    });

    const hub = new VoiceHubController({
      primary,
      fallback,
      audioRouter: router,
      maxPrimaryFailures: 1,
    });

    let fallbackFired = false;
    hub.on('fallback_activated', () => {
      fallbackFired = true;
    });

    const info = await hub.connect({
      persona: { name: '露玛', prompt: 'test' },
      instructions: 'test',
      tools: LUMA_MOSS_TOOLS,
    });
    expect(fallbackFired).toBe(true);
    expect(hub.isUsingFallback).toBe(true);
    expect(info.provider).toBe('cascaded');
    await hub.disconnect();
  });
});
