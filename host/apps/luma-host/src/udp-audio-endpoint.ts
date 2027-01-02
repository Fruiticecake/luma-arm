import {
  UDP_AUDIO_FLAG_SILENCE,
  type UdpAudioFrameHeader,
} from '@luma/contracts';
import type { UdpAudioSocket } from '@luma/luma-client';
import {
  computePcm16Rms,
  downsamplePcm16Mono,
  UPLINK_FRAME_BYTES_20MS,
  UPLINK_SAMPLE_RATE,
  type AudioRouter,
  type DownlinkChunkMeta,
  type IAudioSink,
  type IAudioSource,
} from '@luma/voice-hub';

export interface UdpAudioBridgeEndpointOptions {
  udpSocket: UdpAudioSocket;
  audioRouter: AudioRouter;
  /** Bounded uplink jitter buffer capacity in 20ms frames (default 30 = 600ms, Drop-Oldest). */
  maxUplinkFrames?: number;
  /** Downlink pacing interval in milliseconds (default 20ms). */
  downlinkIntervalMs?: number;
  /** Periodic UDP keepalive / peer-registration interval in ms (default 2000ms). */
  keepaliveIntervalMs?: number;
}

export interface UdpAudioBridgeStats {
  uplinkPacketsReceived: number;
  uplinkSpeechFramesReceived: number;
  uplinkDroppedOverflow: number;
  uplinkPeakRms: number;
  downlinkSlicesSent: number;
  chunksAcked: number;
  bargeInFlushesSent: number;
}

interface QueuedDownlinkSlice {
  pcm640: Uint8Array;
  completedChunk?: DownlinkChunkMeta;
}

/**
 * Connects RK3588's `:17448` "LUAU" 20ms UDP audio loop directly to Host `AudioRouter`:
 *  - Registers Host's ephemeral UDP port immediately via an empty silence header + 2s keepalive.
 *  - Buffers incoming 16kHz mono 20ms R1 6-mic frames in a Drop-Oldest bounded ring.
 *  - Downsamples incoming MOSS-Live chunks (e.g. 24kHz -> 16kHz), slices into 640-byte (20ms)
 *    packets, transmits at a drift-compensated 20ms cadence, and invokes
 *    `audioRouter.markNextChunkPlayed()` at real playback completion time to drive
 *    `playback.chunk.completed` flow control.
 *  - Empties queued slices and fires `UDP_AUDIO_FLAG_BARGE_IN_FLUSH` in < 20ms on `clear()`.
 */
export class UdpAudioBridgeEndpoint implements IAudioSource, IAudioSink {
  /** Keep 160ms (8 frames) of wake-word pre-roll while stage-ptt gate is muted. */
  private static readonly MUTED_PREROLL_FRAMES = 8;

  private readonly udp: UdpAudioSocket;
  private readonly router: AudioRouter;
  private readonly maxUplinkFrames: number;
  private readonly downlinkIntervalMs: number;
  private readonly keepaliveIntervalMs: number;

  private readonly uplinkQueue: Uint8Array[] = [];
  private readonly downlinkQueue: QueuedDownlinkSlice[] = [];

  private running = false;
  private consumerStarted = false;
  private downlinkTimer: NodeJS.Timeout | null = null;
  private nextDownlinkAt = 0;
  private keepaliveTimer: NodeJS.Timeout | null = null;

  private readonly statsState: UdpAudioBridgeStats = {
    uplinkPacketsReceived: 0,
    uplinkSpeechFramesReceived: 0,
    uplinkDroppedOverflow: 0,
    uplinkPeakRms: 0,
    downlinkSlicesSent: 0,
    chunksAcked: 0,
    bargeInFlushesSent: 0,
  };

  private readonly onUdpFrame = (evt: { header: UdpAudioFrameHeader; pcm: Uint8Array }): void => {
    if (!this.running) return;
    if (evt.pcm.byteLength === 0) return;

    this.statsState.uplinkPacketsReceived += 1;
    const rms = computePcm16Rms(evt.pcm);
    if (rms > this.statsState.uplinkPeakRms) {
      this.statsState.uplinkPeakRms = Math.round(rms * 10) / 10;
    }
    if ((evt.header.flags & UDP_AUDIO_FLAG_SILENCE) === 0 && rms >= 12) {
      this.statsState.uplinkSpeechFramesReceived += 1;
    }

    let frame640: Uint8Array;
    if (evt.pcm.byteLength === UPLINK_FRAME_BYTES_20MS) {
      frame640 = new Uint8Array(evt.pcm);
    } else {
      frame640 = new Uint8Array(UPLINK_FRAME_BYTES_20MS);
      frame640.set(evt.pcm.subarray(0, UPLINK_FRAME_BYTES_20MS));
    }

    if (!this.router.isUplinkGateOpen || !this.consumerStarted) {
      const preRollCap = Math.min(
        this.maxUplinkFrames,
        UdpAudioBridgeEndpoint.MUTED_PREROLL_FRAMES,
      );
      while (this.uplinkQueue.length >= preRollCap) {
        this.uplinkQueue.shift();
      }
      this.uplinkQueue.push(frame640);
      return;
    }

    if (this.uplinkQueue.length >= this.maxUplinkFrames) {
      this.uplinkQueue.shift();
      this.statsState.uplinkDroppedOverflow += 1;
    }
    this.uplinkQueue.push(frame640);
  };

  private readonly trimToPreRoll = (): void => {
    const preRollCap = Math.min(
      this.maxUplinkFrames,
      UdpAudioBridgeEndpoint.MUTED_PREROLL_FRAMES,
    );
    if (this.uplinkQueue.length > preRollCap) {
      this.uplinkQueue.splice(0, this.uplinkQueue.length - preRollCap);
    }
  };

  private readonly onWakeWindowOpened = (_durationMs: number, wasOpen?: boolean): void => {
    if (!wasOpen) {
      this.trimToPreRoll();
    }
  };

  private readonly onPttChanged = (pressed: boolean): void => {
    if (pressed && !this.router.isWakeWindowOpen) {
      this.trimToPreRoll();
    }
  };

  constructor(opts: UdpAudioBridgeEndpointOptions) {
    this.udp = opts.udpSocket;
    this.router = opts.audioRouter;
    this.maxUplinkFrames = opts.maxUplinkFrames ?? 30;
    this.downlinkIntervalMs = opts.downlinkIntervalMs ?? 20;
    this.keepaliveIntervalMs = opts.keepaliveIntervalMs ?? 2000;
  }

  public async start(): Promise<void> {
    if (this.running) return;
    await this.udp.bind();
    this.running = true;
    this.consumerStarted = false;
    this.udp.on('frame', this.onUdpFrame);
    this.router.on('wake_window_opened', this.onWakeWindowOpened);
    this.router.on('ptt_changed', this.onPttChanged);

    // Immediately announce Host's UDP ephemeral socket to RK3588 `luma_v4_bridge`.
    await this.sendKeepaliveHello();

    if (this.keepaliveIntervalMs > 0) {
      this.keepaliveTimer = setInterval(() => {
        void this.sendKeepaliveHello();
      }, this.keepaliveIntervalMs);
      this.keepaliveTimer.unref?.();
    }

    this.startDownlinkPacer();
  }

  public async stop(): Promise<void> {
    if (!this.running) return;
    this.running = false;
    this.udp.off('frame', this.onUdpFrame);
    this.router.off('wake_window_opened', this.onWakeWindowOpened);
    this.router.off('ptt_changed', this.onPttChanged);
    if (this.downlinkTimer) {
      clearTimeout(this.downlinkTimer);
      this.downlinkTimer = null;
    }
    if (this.keepaliveTimer) {
      clearInterval(this.keepaliveTimer);
      this.keepaliveTimer = null;
    }
    this.uplinkQueue.length = 0;
    this.downlinkQueue.length = 0;
    await this.udp.close().catch(() => {});
  }

  public stats(): UdpAudioBridgeStats {
    return { ...this.statsState };
  }

  public readFrame20ms(): Uint8Array | null {
    this.consumerStarted = true;
    return this.uplinkQueue.shift() ?? null;
  }

  public writeChunk(pcm: Uint8Array, meta: DownlinkChunkMeta): void {
    if (!this.running) return;
    const pcm16k = downsamplePcm16Mono(
      pcm,
      meta.sampleRate || 24000,
      UPLINK_SAMPLE_RATE,
    );

    if (pcm16k.byteLength === 0) {
      // Zero-length chunk: acknowledge immediately on next tick so turn completion never stalls.
      const silent = new Uint8Array(UPLINK_FRAME_BYTES_20MS);
      this.downlinkQueue.push({ pcm640: silent, completedChunk: meta });
      return;
    }

    const totalSlices = Math.max(1, Math.ceil(pcm16k.byteLength / UPLINK_FRAME_BYTES_20MS));
    for (let i = 0; i < totalSlices; i++) {
      const start = i * UPLINK_FRAME_BYTES_20MS;
      const end = Math.min(pcm16k.byteLength, start + UPLINK_FRAME_BYTES_20MS);
      let slice: Uint8Array;
      if (end - start === UPLINK_FRAME_BYTES_20MS) {
        slice = pcm16k.slice(start, end);
      } else {
        slice = new Uint8Array(UPLINK_FRAME_BYTES_20MS);
        slice.set(pcm16k.subarray(start, end));
      }
      this.downlinkQueue.push({
        pcm640: slice,
        completedChunk: i === totalSlices - 1 ? meta : undefined,
      });
    }
  }

  public clear(): void {
    this.downlinkQueue.length = 0;
    if (this.running) {
      this.statsState.bargeInFlushesSent += 1;
      void this.udp.sendBargeInFlush().catch(() => {});
    }
  }

  private async sendKeepaliveHello(): Promise<void> {
    if (!this.running) return;
    await this.udp.sendFrame(new Uint8Array(0), UDP_AUDIO_FLAG_SILENCE).catch(() => {});
  }

  private startDownlinkPacer(): void {
    this.nextDownlinkAt = performance.now() + this.downlinkIntervalMs;
    const tick = () => {
      if (!this.running) return;

      const now = performance.now();
      let steps = 0;
      do {
        const nextSlice = this.downlinkQueue.shift();
        if (nextSlice) {
          this.statsState.downlinkSlicesSent += 1;
          void this.udp.sendFrame(nextSlice.pcm640, 0).catch(() => {});
          if (nextSlice.completedChunk) {
            this.statsState.chunksAcked += 1;
            this.router.markNextChunkPlayed();
          }
        }
        this.nextDownlinkAt += this.downlinkIntervalMs;
        steps += 1;
      } while (this.nextDownlinkAt <= now && steps < 4);

      const after = performance.now();
      if (after - this.nextDownlinkAt > this.downlinkIntervalMs * 4) {
        this.nextDownlinkAt = after + this.downlinkIntervalMs;
      }
      const delay = Math.max(2, this.nextDownlinkAt - after);
      this.downlinkTimer = setTimeout(tick, delay);
      this.downlinkTimer.unref?.();
    };

    this.downlinkTimer = setTimeout(tick, this.downlinkIntervalMs);
    this.downlinkTimer.unref?.();
  }
}
