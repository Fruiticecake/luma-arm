import dgram from 'node:dgram';
import { afterEach, describe, expect, it } from 'vitest';
import {
  BOARD_DISCOVERY_PROBE_MAGIC,
  BOARD_DISCOVERY_REPLY_MAGIC,
  UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT,
} from '@luma/contracts';
import { UdpAudioSocket, type ReceivedUdpAudioFrame } from '@luma/luma-client';
import {
  computeIpv4BroadcastAddress,
  discoverBoard,
  resolveBoardEndpoint,
} from '../board-discovery.js';

describe('F06 board-discovery (:17449) & simulated near-end PCM injection (:17448)', () => {
  const openSockets: dgram.Socket[] = [];

  afterEach(async () => {
    while (openSockets.length > 0) {
      const sock = openSockets.pop()!;
      await new Promise<void>((resolve) => {
        try {
          sock.close(() => resolve());
        } catch {
          resolve();
        }
      });
    }
  });

  it('computes directed IPv4 subnet broadcast addresses for multi-NIC LANs', () => {
    expect(computeIpv4BroadcastAddress('192.168.1.33', '255.255.255.0')).toBe('192.168.1.255');
    expect(computeIpv4BroadcastAddress('172.24.80.1', '255.255.240.0')).toBe('172.24.95.255');
    expect(computeIpv4BroadcastAddress('invalid', '255.255.255.0')).toBeNull();
  });

  it('discovers a LUMA_BOARD_V1 responder over UDP in < 500ms and filters bad nonces', async () => {
    const responder = dgram.createSocket('udp4');
    openSockets.push(responder);

    responder.on('message', (msg, rinfo) => {
      let req: { magic?: string; nonce?: string };
      try {
        req = JSON.parse(msg.toString('utf8')) as { magic?: string; nonce?: string };
      } catch {
        return;
      }
      if (req.magic !== BOARD_DISCOVERY_PROBE_MAGIC) return;

      // First send a mismatched nonce packet (must be ignored by client), then the valid reply
      const wrongReply = JSON.stringify({
        magic: BOARD_DISCOVERY_REPLY_MAGIC,
        nonce: 'wrong-nonce',
        board_id: 'spoof-board',
        tcp_port: 19999,
      });
      responder.send(wrongReply, rinfo.port, rinfo.address);

      const validReply = JSON.stringify({
        magic: BOARD_DISCOVERY_REPLY_MAGIC,
        nonce: req.nonce ?? '',
        board_id: 'luma-rk3588',
        tcp_port: 17447,
        udp_audio_port: 17448,
        sim_silent: true,
        dry_run: true,
        version: 'v4',
      });
      responder.send(validReply, rinfo.port, rinfo.address);
    });

    await new Promise<void>((resolve) => responder.bind(0, '127.0.0.1', () => resolve()));
    const discPort = responder.address().port;

    const t0 = performance.now();
    const hit = await discoverBoard({
      discoveryPort: discPort,
      targets: ['127.0.0.1'],
      timeoutMs: 420,
    });
    const elapsed = performance.now() - t0;

    expect(hit).not.toBeNull();
    expect(elapsed).toBeLessThan(500);
    expect(hit?.host).toBe('127.0.0.1');
    expect(hit?.boardId).toBe('luma-rk3588');
    expect(hit?.tcpPort).toBe(17447);
    expect(hit?.udpAudioPort).toBe(17448);
    expect(hit?.simSilent).toBe(true);
  });

  it('supports explicit --board-ip override and < 500ms graceful fallback on auto timeout', async () => {
    const explicit = await resolveBoardEndpoint({
      boardIp: '192.168.1.48',
      fallbackHost: '127.0.0.1',
    });
    expect(explicit.source).toBe('explicit');
    expect(explicit.host).toBe('192.168.1.48');
    expect(explicit.elapsedMs).toBe(0);

    // Bind an idle UDP socket that never replies so discovery times out deterministically
    const silentSock = dgram.createSocket('udp4');
    openSockets.push(silentSock);
    await new Promise<void>((resolve) => silentSock.bind(0, '127.0.0.1', () => resolve()));
    const unusedPort = silentSock.address().port;

    const t0 = performance.now();
    const fallback = await resolveBoardEndpoint({
      boardIp: 'auto',
      fallbackHost: '192.168.1.48',
      discoveryPort: unusedPort,
      targets: ['127.0.0.1'],
      timeoutMs: 180,
      retryIntervalMs: 60,
    });
    const dt = performance.now() - t0;

    expect(dt).toBeLessThan(500);
    expect(fallback.source).toBe('fallback');
    expect(fallback.host).toBe('192.168.1.48');

    await expect(
      resolveBoardEndpoint({
        boardIp: 'auto',
        discoveryPort: unusedPort,
        targets: ['127.0.0.1'],
        timeoutMs: 120,
      }),
    ).rejects.toThrow(/timed out/);
  });

  it('transmits kUdpAudioFlagSimNearEndInject (0x08) over UdpAudioSocket at 0 dB', async () => {
    const receiver = new UdpAudioSocket({ localHost: '127.0.0.1', localPort: 0 });
    const rxAddr = await receiver.bind();

    const sender = new UdpAudioSocket({
      localHost: '127.0.0.1',
      localPort: 0,
      remoteHost: '127.0.0.1',
      remotePort: rxAddr.port,
    });
    await sender.bind();

    try {
      const receivedPromise = new Promise<ReceivedUdpAudioFrame>((resolve) => {
        receiver.once('frame', (frame: ReceivedUdpAudioFrame) => resolve(frame));
      });

      const pcm640 = new Uint8Array(640);
      pcm640[0] = 0x34;
      pcm640[1] = 0x12;
      await sender.sendSimNearEndFrame(pcm640);

      const rx = await receivedPromise;
      expect(rx.header.flags & UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT).toBe(
        UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT,
      );
      expect(rx.pcm.byteLength).toBe(640);
      expect(rx.pcm[0]).toBe(0x34);
      expect(rx.pcm[1]).toBe(0x12);
    } finally {
      await sender.close();
      await receiver.close();
    }
  });
});
