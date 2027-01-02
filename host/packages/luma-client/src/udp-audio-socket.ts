import dgram from 'node:dgram';
import { EventEmitter } from 'node:events';
import {
  decodeUdpAudioHeader,
  encodeUdpAudioHeader,
  UDP_AUDIO_DEFAULT_PORT,
  UDP_AUDIO_FLAG_BARGE_IN_FLUSH,
  UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT,
  UDP_AUDIO_HEADER_BYTES,
  type UdpAudioFrameHeader,
} from '@luma/contracts';

export interface UdpAudioSocketOptions {
  localPort?: number;
  localHost?: string;
  remotePort?: number;
  remoteHost?: string;
  sampleRate?: number;
  channels?: number;
}

export interface ReceivedUdpAudioFrame {
  header: UdpAudioFrameHeader;
  pcm: Uint8Array;
  rinfo: dgram.RemoteInfo;
}

/**
 * Node `node:dgram` transceiver for the independent 20ms UDP low-jitter audio channel
 * using the exact 32-byte "LUAU" header shared with RK3588 C++17 `udp_audio_protocol.hpp`.
 */
export class UdpAudioSocket extends EventEmitter {
  private readonly socket: dgram.Socket;
  private readonly localPort: number;
  private readonly localHost: string;
  private remotePort: number;
  private remoteHost: string;
  private readonly sampleRate: number;
  private readonly channels: number;
  private seq = 1;
  private bound = false;

  constructor(opts: UdpAudioSocketOptions = {}) {
    super();
    this.socket = dgram.createSocket('udp4');
    this.localPort = opts.localPort ?? 0;
    this.localHost = opts.localHost ?? '0.0.0.0';
    this.remotePort = opts.remotePort ?? UDP_AUDIO_DEFAULT_PORT;
    this.remoteHost = opts.remoteHost ?? '127.0.0.1';
    this.sampleRate = opts.sampleRate ?? 16000;
    this.channels = opts.channels ?? 1;

    this.socket.on('message', (msg, rinfo) => {
      if (msg.byteLength < UDP_AUDIO_HEADER_BYTES) return;
      try {
        const bytes = new Uint8Array(msg.buffer, msg.byteOffset, msg.byteLength);
        const header = decodeUdpAudioHeader(bytes);
        const pcm = bytes.subarray(
          UDP_AUDIO_HEADER_BYTES,
          Math.min(bytes.byteLength, UDP_AUDIO_HEADER_BYTES + header.payloadBytes),
        );
        if ((header.flags & UDP_AUDIO_FLAG_BARGE_IN_FLUSH) !== 0) {
          this.emit('barge_in_flush', header, rinfo);
        }
        this.emit('frame', { header, pcm, rinfo } satisfies ReceivedUdpAudioFrame);
      } catch {
        // Drop invalid/non-LUAU packets silently.
      }
    });
  }

  public async bind(): Promise<{ address: string; port: number }> {
    if (this.bound) {
      const addr = this.socket.address();
      return { address: addr.address, port: addr.port };
    }
    await new Promise<void>((resolve, reject) => {
      this.socket.once('error', reject);
      this.socket.bind(this.localPort, this.localHost, () => {
        this.socket.off('error', reject);
        resolve();
      });
    });
    this.bound = true;
    const addr = this.socket.address();
    return { address: addr.address, port: addr.port };
  }

  public setRemote(host: string, port: number): void {
    this.remoteHost = host;
    this.remotePort = port;
  }

  public async sendFrame(pcm: Uint8Array, flags = 0): Promise<void> {
    const hdr = encodeUdpAudioHeader({
      flags,
      channels: this.channels,
      seq: this.seq++,
      sampleRate: this.sampleRate,
      timestampMs: BigInt(Date.now()),
      payloadBytes: pcm.byteLength,
    });
    const packet = new Uint8Array(UDP_AUDIO_HEADER_BYTES + pcm.byteLength);
    packet.set(hdr, 0);
    packet.set(pcm, UDP_AUDIO_HEADER_BYTES);

    await new Promise<void>((resolve, reject) => {
      this.socket.send(packet, this.remotePort, this.remoteHost, (err) => {
        if (err) reject(err);
        else resolve();
      });
    });
  }

  public sendBargeInFlush(): Promise<void> {
    return this.sendFrame(new Uint8Array(0), UDP_AUDIO_FLAG_BARGE_IN_FLUSH);
  }

  /**
   * Injects a 0 dB simulated near-end 16kHz PCM16 frame into the board's memory KWS + AEC
   * pipeline (`kUdpAudioFlagSimNearEndInject`) without playing audio on any speaker.
   */
  public sendSimNearEndFrame(pcm: Uint8Array, extraFlags = 0): Promise<void> {
    return this.sendFrame(pcm, UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT | extraFlags);
  }

  public async close(): Promise<void> {
    if (!this.bound) {
      this.socket.close();
      return;
    }
    this.bound = false;
    await new Promise<void>((resolve) => {
      this.socket.close(() => resolve());
    });
  }
}
