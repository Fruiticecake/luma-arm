import { afterEach, describe, expect, it } from 'vitest';
import { UDP_AUDIO_FLAG_BARGE_IN_FLUSH } from '@luma/contracts';
import { UdpAudioSocket } from '@luma/luma-client';
import {
  AudioRouter,
  computePcm16Rms,
  downsamplePcm16Mono,
  type DownlinkChunkMeta,
} from '@luma/voice-hub';
import { UdpAudioBridgeEndpoint } from '../udp-audio-endpoint.js';

const socketsToClose: Array<{ close: () => Promise<void> } | { stop: () => Promise<void> }> = [];

afterEach(async () => {
  while (socketsToClose.length) {
    const item = socketsToClose.pop()!;
    if ('stop' in item) await item.stop().catch(() => {});
    else await item.close().catch(() => {});
  }
});

describe('UdpAudioBridgeEndpoint & 24kHz->16kHz PCM16 Resampler', () => {
  it('downsamples 24,000 Hz mono PCM16 to 16,000 Hz cleanly at exact 2/3 sample ratio', () => {
    // 480 samples @ 24kHz = 20ms -> should yield exactly 320 samples (640 bytes) @ 16kHz
    const inSamples = 480;
    const src = new Uint8Array(inSamples * 2);
    const view = new DataView(src.buffer);
    for (let i = 0; i < inSamples; i++) {
      const val = Math.round(12000 * Math.sin((2 * Math.PI * 440 * i) / 24000));
      view.setInt16(i * 2, val, true);
    }

    const dst = downsamplePcm16Mono(src, 24000, 16000);
    expect(dst.byteLength).toBe(640);
    const rms = computePcm16Rms(dst);
    expect(rms).toBeGreaterThan(7500);
    expect(rms).toBeLessThan(9500);
  });

  it('streams R1 uplink frames, paces 20ms downlink slices with chunk ACKs, and sends barge-in flush', async () => {
    const boardSim = new UdpAudioSocket({ localHost: '127.0.0.1', localPort: 0 });
    const boardAddr = await boardSim.bind();
    socketsToClose.push(boardSim);

    const hostUdp = new UdpAudioSocket({
      localHost: '127.0.0.1',
      localPort: 0,
      remoteHost: '127.0.0.1',
      remotePort: boardAddr.port,
    });

    const ackedChunks: DownlinkChunkMeta[] = [];
    const router = new AudioRouter({ initialMode: 'embodied-farfield' });
    router.on('chunk_played', (meta: DownlinkChunkMeta) => {
      ackedChunks.push(meta);
    });

    const endpoint = new UdpAudioBridgeEndpoint({
      udpSocket: hostUdp,
      audioRouter: router,
      downlinkIntervalMs: 10,
      keepaliveIntervalMs: 500,
    });
    socketsToClose.push(endpoint);

    router.setSource('embodied-farfield', endpoint);
    router.setSink('embodied-farfield', endpoint);
    router.setSource('stage-ptt', endpoint);
    router.setSink('stage-ptt', endpoint);

    const boardRxFrames: Uint8Array[] = [];
    let boardFlushCount = 0;
    let hostEphemeralPort = 0;

    boardSim.on('frame', (evt) => {
      hostEphemeralPort = evt.rinfo.port;
      if (evt.pcm.byteLength > 0) {
        boardRxFrames.push(new Uint8Array(evt.pcm));
      }
    });
    boardSim.on('barge_in_flush', () => {
      boardFlushCount += 1;
    });

    await endpoint.start();
    await new Promise((r) => setTimeout(r, 40));
    expect(hostEphemeralPort).toBeGreaterThan(0);

    // 1. Board sends simulated R1 6-mic 20ms frame (640B) back to Host
    boardSim.setRemote('127.0.0.1', hostEphemeralPort);
    const micSpeech = new Uint8Array(640);
    const micView = new DataView(micSpeech.buffer);
    for (let i = 0; i < 320; i++) micView.setInt16(i * 2, 1800, true);
    await boardSim.sendFrame(micSpeech, 0);
    await new Promise((r) => setTimeout(r, 30));

    // Verify stage-ptt wake-window gate behavior
    router.switchMode('stage-ptt');
    expect(router.readUplinkFrame20ms().every((b) => b === 0)).toBe(true);
    router.openWakeWindow(500);
    const unmuted = router.readUplinkFrame20ms();
    expect(computePcm16Rms(unmuted)).toBeGreaterThan(1700);

    // 2. Enqueue a 40ms @ 24kHz chunk (960 samples = 1920 bytes -> 2 slices of 640B @ 16kHz)
    router.switchMode('embodied-farfield');
    const chunk24k = new Uint8Array(960 * 2);
    const cView = new DataView(chunk24k.buffer);
    for (let i = 0; i < 960; i++) cView.setInt16(i * 2, 900, true);

    router.enqueueDownlinkChunk(
      {
        runId: 'run_1',
        turnId: 'turn_1',
        chunkId: 'chunk_a',
        durationMs: 40,
        sampleRate: 24000,
      },
      chunk24k,
    );

    await new Promise((r) => setTimeout(r, 65));
    expect(boardRxFrames.length).toBe(2);
    expect(boardRxFrames[0].byteLength).toBe(640);
    expect(ackedChunks.map((c) => c.chunkId)).toEqual(['chunk_a']);

    // 3. Barge-in flush clears pending downlink slices and sends UDP_AUDIO_FLAG_BARGE_IN_FLUSH
    router.enqueueDownlinkChunk(
      {
        runId: 'run_1',
        turnId: 'turn_1',
        chunkId: 'chunk_b',
        durationMs: 200,
        sampleRate: 24000,
      },
      new Uint8Array(24000), // 500ms chunk
    );
    const flushRes = router.flushPlayback();
    expect(flushRes.playedAudioMs).toBe(40);
    await new Promise((r) => setTimeout(r, 35));
    expect(boardFlushCount).toBe(1);
    expect((UDP_AUDIO_FLAG_BARGE_IN_FLUSH & 0x01)).toBe(1);
  });
});
