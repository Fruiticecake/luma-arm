import { afterEach, describe, expect, it } from 'vitest';
import WebSocket, { WebSocketServer } from 'ws';
import { LUMA_MOSS_TOOLS } from '@luma/contracts';
import {
  AudioRouter,
  BrowserHeadsetAudioEndpoint,
  InMemoryAudioEndpoint,
  MossLiveVoiceProvider,
  UPLINK_FRAME_BYTES_20MS,
  VoiceHubController,
  ZERO_SILENCE_FRAME_20MS,
} from '../index.js';

const wssList: WebSocketServer[] = [];
const endpoints: BrowserHeadsetAudioEndpoint[] = [];

afterEach(async () => {
  while (endpoints.length > 0) {
    await endpoints.pop()!.close();
  }
  while (wssList.length > 0) {
    const s = wssList.pop()!;
    await new Promise<void>((resolve) => s.close(() => resolve()));
  }
});

function makeFilledPcm(byteLength: number, sampleVal: number): Uint8Array {
  const buf = new Uint8Array(byteLength);
  const view = new DataView(buf.buffer);
  for (let i = 0; i + 1 < byteLength; i += 2) {
    view.setInt16(i, sampleVal, true);
  }
  return buf;
}

async function waitFor<T>(fn: () => T | null | undefined, timeoutMs = 3000): Promise<T> {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const val = fn();
    if (val) return val;
    await new Promise((r) => setTimeout(r, 20));
  }
  throw new Error(`waitFor timed out after ${timeoutMs}ms`);
}

describe('F20 BrowserHeadsetAudioEndpoint (stage-headset 16kHz WebSocket audio)', () => {
  it('defaults to muted=true, validates malformed sampleRate/frameLength, and reframes headless WS 16kHz PCM chunks into exact 640B frames', async () => {
    const endpoint = new BrowserHeadsetAudioEndpoint();
    endpoints.push(endpoint);
    expect(endpoint.isMuted).toBe(true);

    const { wsUrl } = await endpoint.startStandaloneServer();
    const client = new WebSocket(wsUrl);
    const rxJson: Array<Record<string, unknown>> = [];
    client.on('message', (raw) => {
      rxJson.push(JSON.parse(raw.toString('utf8')) as Record<string, unknown>);
    });

    await new Promise<void>((resolve, reject) => {
      if (client.readyState === WebSocket.OPEN) {
        resolve();
        return;
      }
      client.once('open', () => resolve());
      client.once('error', reject);
    });

    await waitFor(() => rxJson.find((m) => m.type === 'headset.ready'));

    // 1. While muted (default), binary PCM is dropped cleanly with 0 leaked frames
    client.send(makeFilledPcm(640, 1200));
    await new Promise((r) => setTimeout(r, 40));
    expect(endpoint.readFrame20ms()).toBeNull();
    expect(endpoint.stats().mutedDroppedPackets).toBe(1);

    // 2. Reject invalid audio config (stereo channels=2 / bogus sampleRate=8000) and odd-byte binary frame
    client.send(JSON.stringify({ type: 'headset.config', sampleRate: 8000, channels: 2 }));
    await waitFor(() => rxJson.find((m) => m.code === 'INVALID_AUDIO_FORMAT'));

    client.send(new Uint8Array(641)); // odd byte length -> malformed S16LE
    await waitFor(() => rxJson.find((m) => m.code === 'INVALID_FRAME_LENGTH'));
    expect(endpoint.stats().invalidPackets).toBe(2);

    // 3. Unmute and push two 480-byte chunks (= 960B = 1 full 640B frame + 320B residual) + one 320B chunk (= 2nd 640B frame)
    client.send(JSON.stringify({ type: 'headset.config', sampleRate: 16000, channels: 1 }));
    client.send(JSON.stringify({ type: 'headset.mute', muted: false }));
    await waitFor(() => (!endpoint.isMuted ? true : null));

    client.send(makeFilledPcm(480, 2345));
    client.send(makeFilledPcm(480, 2345));
    client.send(makeFilledPcm(320, 2345));

    await waitFor(() => (endpoint.stats().framesEnqueued >= 2 ? true : null));
    const f1 = endpoint.readFrame20ms();
    const f2 = endpoint.readFrame20ms();
    expect(f1?.byteLength).toBe(UPLINK_FRAME_BYTES_20MS);
    expect(f2?.byteLength).toBe(UPLINK_FRAME_BYTES_20MS);
    expect(new DataView(f1!.buffer).getInt16(0, true)).toBe(2345);

    client.close();
  });

  it('hot-switches embodied-farfield <-> stage-ptt <-> stage-headset at runtime with zero MOSS-Live reconnects and zero cross-mode audio leak', async () => {
    let mossConnectCount = 0;
    const mossWss = new WebSocketServer({ port: 0 });
    wssList.push(mossWss);
    await new Promise<void>((resolve) => mossWss.once('listening', resolve));
    const mossPort = (mossWss.address() as { port: number }).port;

    mossWss.on('connection', (ws) => {
      mossConnectCount += 1;
      ws.on('message', (data, isBinary) => {
        if (isBinary) return;
        const msg = JSON.parse(data.toString('utf8')) as Record<string, unknown>;
        if (msg.action === 'attach_session') {
          ws.send(
            JSON.stringify({
              action: 'session_attached',
              data: { session_id: 's_hotswitch', actual_model_id: 'moss-mock' },
            }),
          );
        } else if (msg.action === 'media.configure') {
          ws.send(JSON.stringify({ action: 'media.configured', data: { error: '' } }));
        } else if (msg.action === 'session.update') {
          ws.send(JSON.stringify({ action: 'session.updated', data: { error: '' } }));
        } else if (msg.action === 'session.close') {
          ws.send(JSON.stringify({ action: 'session.closed' }));
        }
      });
    });

    const farfield = new InMemoryAudioEndpoint();
    const ptt = new InMemoryAudioEndpoint();
    const headset = new BrowserHeadsetAudioEndpoint({ initialMuted: false });
    endpoints.push(headset);

    const router = new AudioRouter({
      initialMode: 'embodied-farfield',
      sources: {
        'embodied-farfield': farfield,
        'stage-ptt': ptt,
        'stage-headset': headset,
      },
      sinks: {
        'stage-headset': headset,
      },
    });

    const provider = new MossLiveVoiceProvider({
      apiKey: 'sk-f20-mock',
      endpoints: [`ws://127.0.0.1:${mossPort}/v1/realtime?model=moss-live-1.1`],
      uplinkIntervalMs: 5000, // Keep manual readUplinkFrame20ms deterministic
      pingIntervalMs: 60_000,
    });
    const hub = new VoiceHubController({ primary: provider, audioRouter: router });

    const info = await hub.connect({
      persona: { name: '露玛', prompt: 'test' },
      instructions: 'test',
      tools: LUMA_MOSS_TOOLS,
    });
    expect(info.sessionId).toBe('s_hotswitch');

    try {
      // 1. embodied-farfield active
      farfield.pushUplink(makeFilledPcm(640, 1111));
      const farFrame = router.readUplinkFrame20ms();
      expect(new DataView(farFrame.buffer).getInt16(0, true)).toBe(1111);

      // 2. Switch to stage-ptt (released -> silence; pressed -> 2222)
      hub.switchAudioMode('stage-ptt');
      ptt.pushUplink(makeFilledPcm(640, 2222));
      expect(router.readUplinkFrame20ms()).toBe(ZERO_SILENCE_FRAME_20MS);
      hub.setPttPressed(true);
      expect(new DataView(router.readUplinkFrame20ms().buffer).getInt16(0, true)).toBe(2222);

      // 3. Switch to stage-headset and stream 2 frames (3333)
      hub.switchAudioMode('stage-headset');
      expect(router.isPttPressed).toBe(false);
      headset.pushPcm16k(makeFilledPcm(640, 3333));
      headset.pushPcm16k(makeFilledPcm(640, 4444)); // 2nd frame left in queue when switching away!
      expect(new DataView(router.readUplinkFrame20ms().buffer).getInt16(0, true)).toBe(3333);

      // 4. Switch back to embodied-farfield -> headset's leftover frame (4444) MUST be flushed on deactivation!
      hub.switchAudioMode('embodied-farfield');
      hub.switchAudioMode('stage-headset');
      expect(router.readUplinkFrame20ms()).toBe(ZERO_SILENCE_FRAME_20MS);

      // Zero cloud reconnects across 4 runtime audio mode switches!
      expect(mossConnectCount).toBe(1);
      expect(hub.activeProvider.sessionInfo?.sessionId).toBe('s_hotswitch');
    } finally {
      await hub.disconnect();
    }
  });
});
