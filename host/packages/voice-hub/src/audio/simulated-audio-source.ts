import { EventEmitter } from 'node:events';
import {
  UPLINK_FRAME_BYTES_20MS,
  UPLINK_SAMPLE_RATE,
  ZERO_SILENCE_FRAME_20MS,
  type IAudioSource,
} from '../audio-router.js';

export const UPLINK_FRAME_SAMPLES_20MS = 320;
export const UPLINK_FRAME_DURATION_MS = 20;

export interface SynthesizeSpeechEnvelopeOptions {
  /** Duration in milliseconds (rounded up to 20ms frame boundary). */
  durationMs: number;
  /** Peak normalized amplitude in (0, 1] (default: 0.28). */
  amplitude?: number;
  /** Fundamental voiced pitch frequency in Hz (default: 210 Hz). */
  fundamentalHz?: number;
  /** Syllable envelope modulation rate in Hz (default: 4.5 Hz). */
  syllableRateHz?: number;
}

/**
 * Generates deterministic 16kHz mono S16LE speech-like voiced harmonic PCM bytes
 * suitable for 0 dB memory-only VAD, barge-in, and multi-turn streaming tests.
 */
export function synthesizeSpeechPcm16k(
  opts: SynthesizeSpeechEnvelopeOptions,
): Uint8Array {
  const frameCount = Math.max(
    1,
    Math.ceil(opts.durationMs / UPLINK_FRAME_DURATION_MS),
  );
  const totalSamples = frameCount * UPLINK_FRAME_SAMPLES_20MS;
  const out = new Uint8Array(totalSamples * 2);
  const view = new DataView(out.buffer);

  const amp = Math.max(0, Math.min(0.95, opts.amplitude ?? 0.28));
  const f0 = opts.fundamentalHz ?? 210;
  const modHz = opts.syllableRateHz ?? 4.5;

  for (let i = 0; i < totalSamples; i += 1) {
    const t = i / UPLINK_SAMPLE_RATE;
    const envelope = 0.65 + 0.35 * Math.sin(2 * Math.PI * modHz * t);
    const wave =
      0.65 * Math.sin(2 * Math.PI * f0 * t) +
      0.25 * Math.sin(2 * Math.PI * f0 * 2 * t) +
      0.1 * Math.sin(2 * Math.PI * f0 * 3 * t);
    const sample = Math.max(
      -32767,
      Math.min(32767, Math.round(wave * envelope * amp * 32767)),
    );
    view.setInt16(i * 2, sample, true);
  }

  return out;
}

/**
 * Encodes a 16kHz mono S16LE PCM payload into a standard 44-byte RIFF/WAVE buffer.
 */
export function encodeWavPcm16Le(
  pcmS16Le: Uint8Array,
  sampleRate = UPLINK_SAMPLE_RATE,
  channels = 1,
): Uint8Array {
  const dataLen = pcmS16Le.byteLength - (pcmS16Le.byteLength % 2);
  const wav = new Uint8Array(44 + dataLen);
  const view = new DataView(wav.buffer);

  const writeAscii = (offset: number, str: string) => {
    for (let i = 0; i < str.length; i += 1) {
      wav[offset + i] = str.charCodeAt(i);
    }
  };

  const byteRate = sampleRate * channels * 2;
  const blockAlign = channels * 2;

  writeAscii(0, 'RIFF');
  view.setUint32(4, 36 + dataLen, true);
  writeAscii(8, 'WAVE');
  writeAscii(12, 'fmt ');
  view.setUint32(16, 16, true); // PCM fmt chunk size
  view.setUint16(20, 1, true); // AudioFormat = 1 (PCM)
  view.setUint16(22, channels, true);
  view.setUint32(24, sampleRate, true);
  view.setUint32(28, byteRate, true);
  view.setUint16(32, blockAlign, true);
  view.setUint16(34, 16, true); // BitsPerSample = 16
  writeAscii(36, 'data');
  view.setUint32(40, dataLen, true);
  wav.set(pcmS16Le.subarray(0, dataLen), 44);

  return wav;
}

/**
 * Decodes a RIFF/WAVE S16LE buffer (downmixing multi-channel and resampling to 16kHz mono)
 * or passes through headerless raw 16kHz mono S16LE PCM bytes.
 */
export function decodeWavOrRawPcm16kMono(input: Uint8Array): Uint8Array {
  if (input.byteLength >= 44) {
    const magicRiff = String.fromCharCode(input[0]!, input[1]!, input[2]!, input[3]!);
    const magicWave = String.fromCharCode(input[8]!, input[9]!, input[10]!, input[11]!);

    if (magicRiff === 'RIFF' && magicWave === 'WAVE') {
      const view = new DataView(input.buffer, input.byteOffset, input.byteLength);
      let offset = 12;
      let channels = 1;
      let sampleRate = UPLINK_SAMPLE_RATE;
      let bitsPerSample = 16;
      let dataOffset = -1;
      let dataBytes = 0;

      while (offset + 8 <= input.byteLength) {
        const chunkId = String.fromCharCode(
          input[offset]!,
          input[offset + 1]!,
          input[offset + 2]!,
          input[offset + 3]!,
        );
        const chunkSize = view.getUint32(offset + 4, true);
        const bodyStart = offset + 8;

        if (chunkId === 'fmt ' && chunkSize >= 16 && bodyStart + 16 <= input.byteLength) {
          const audioFormat = view.getUint16(bodyStart, true);
          if (audioFormat !== 1) {
            throw new Error(`Unsupported WAV audio format ${audioFormat}; expected PCM (1)`);
          }
          channels = Math.max(1, view.getUint16(bodyStart + 2, true));
          sampleRate = Math.max(1000, view.getUint32(bodyStart + 4, true));
          bitsPerSample = view.getUint16(bodyStart + 14, true);
          if (bitsPerSample !== 16) {
            throw new Error(`Unsupported WAV bit depth ${bitsPerSample}; expected 16-bit PCM`);
          }
        } else if (chunkId === 'data') {
          dataOffset = bodyStart;
          dataBytes = Math.min(chunkSize, input.byteLength - bodyStart);
          break;
        }

        offset = bodyStart + chunkSize + (chunkSize % 2);
      }

      if (dataOffset < 0) {
        throw new Error('Malformed WAV buffer: missing data subchunk');
      }

      const frameStride = channels * 2;
      const srcFrames = Math.floor(dataBytes / frameStride);
      const monoSrc = new Int16Array(srcFrames);

      for (let f = 0; f < srcFrames; f += 1) {
        let sum = 0;
        for (let ch = 0; ch < channels; ch += 1) {
          sum += view.getInt16(dataOffset + f * frameStride + ch * 2, true);
        }
        monoSrc[f] = Math.round(sum / channels);
      }

      if (sampleRate === UPLINK_SAMPLE_RATE) {
        return new Uint8Array(monoSrc.buffer, monoSrc.byteOffset, monoSrc.byteLength);
      }

      const outFrames = Math.max(
        1,
        Math.round((srcFrames * UPLINK_SAMPLE_RATE) / sampleRate),
      );
      const resampled = new Int16Array(outFrames);
      const ratio = sampleRate / UPLINK_SAMPLE_RATE;
      for (let i = 0; i < outFrames; i += 1) {
        const srcPos = i * ratio;
        const idx0 = Math.min(srcFrames - 1, Math.floor(srcPos));
        const idx1 = Math.min(srcFrames - 1, idx0 + 1);
        const frac = srcPos - idx0;
        resampled[i] = Math.round(
          monoSrc[idx0]! * (1 - frac) + monoSrc[idx1]! * frac,
        );
      }
      return new Uint8Array(resampled.buffer, resampled.byteOffset, resampled.byteLength);
    }
  }

  return input;
}

/**
 * Slices arbitrary 16kHz mono S16LE PCM bytes into exact 640-byte (20ms, 320-sample)
 * wire frames, zero-padding the final frame when needed.
 */
export function slicePcmInto20msFrames(pcm16kMono: Uint8Array): Uint8Array[] {
  if (pcm16kMono.byteLength === 0) return [];
  const frames: Uint8Array[] = [];
  for (let offset = 0; offset < pcm16kMono.byteLength; offset += UPLINK_FRAME_BYTES_20MS) {
    const remaining = pcm16kMono.byteLength - offset;
    if (remaining >= UPLINK_FRAME_BYTES_20MS) {
      const exact = new Uint8Array(UPLINK_FRAME_BYTES_20MS);
      exact.set(pcm16kMono.subarray(offset, offset + UPLINK_FRAME_BYTES_20MS));
      frames.push(exact);
    } else {
      const padded = new Uint8Array(UPLINK_FRAME_BYTES_20MS);
      padded.set(pcm16kMono.subarray(offset, offset + remaining));
      frames.push(padded);
    }
  }
  return frames;
}

export type SimAudioTimelineStep =
  | {
      kind: 'silence';
      durationMs: number;
      label?: string;
    }
  | {
      kind: 'utterance';
      label?: string;
      /** Raw 16kHz S16LE PCM or RIFF/WAVE buffer. When omitted, synthesizes speech of `durationMs`. */
      audio?: Uint8Array;
      durationMs?: number;
      amplitude?: number;
      fundamentalHz?: number;
      onStart?: (atMs: number) => void;
      onComplete?: (atMs: number) => void;
    }
  | {
      kind: 'barge_in';
      /** Exact monotonic timeline timestamp (ms) at which this barge-in utterance preempts/injects. */
      atMs: number;
      label?: string;
      audio?: Uint8Array;
      durationMs?: number;
      amplitude?: number;
      onTrigger?: (atMs: number) => void;
    };

interface CompiledFrameSlot {
  frame: Uint8Array;
  onEmit?: (atMs: number) => void;
}

interface ScheduledBargeInEvent {
  triggerFrameIndex: number;
  atMs: number;
  label: string;
  frames: Uint8Array[];
  onTrigger?: (atMs: number) => void;
  fired: boolean;
}

export interface SimulatedAudioSourceOptions {
  steps?: readonly SimAudioTimelineStep[];
  /** Return `null` instead of a 640B zero-silence frame once the timeline drains (default: false). */
  returnNullWhenIdle?: boolean;
}

/**
 * Deterministic 16kHz 20ms (`640B`) scripted audio source (`SimulatedAudioSource`):
 *  - Supports multi-turn speech + silence scripts from WAV buffers, raw PCM, or synthetic speech envelopes.
 *  - Supports exact-millisecond double-talk / barge-in injection (`kind: 'barge_in', atMs`).
 *  - Never touches physical microphones (`0` ALSA/WASAPI opens).
 */
export class SimulatedAudioSource extends EventEmitter implements IAudioSource {
  private readonly returnNullWhenIdle: boolean;
  private readonly sequentialQueue: CompiledFrameSlot[] = [];
  private readonly scheduledBargeIns: ScheduledBargeInEvent[] = [];
  private readonly preemptionQueue: CompiledFrameSlot[] = [];

  private framesEmitted = 0;
  private drainedEmitted = false;

  constructor(opts: SimulatedAudioSourceOptions = {}) {
    super();
    this.returnNullWhenIdle = opts.returnNullWhenIdle ?? false;
    if (opts.steps?.length) {
      this.appendTimeline(opts.steps);
    }
  }

  public get elapsedMs(): number {
    return this.framesEmitted * UPLINK_FRAME_DURATION_MS;
  }

  public get emittedFrameCount(): number {
    return this.framesEmitted;
  }

  public get remainingSequentialFrames(): number {
    return this.sequentialQueue.length + this.preemptionQueue.length;
  }

  public get isDrained(): boolean {
    return (
      this.preemptionQueue.length === 0 &&
      this.sequentialQueue.length === 0 &&
      this.scheduledBargeIns.every((b) => b.fired)
    );
  }

  private resolveStepFrames(step: {
    audio?: Uint8Array;
    durationMs?: number;
    amplitude?: number;
    fundamentalHz?: number;
  }): Uint8Array[] {
    if (step.audio) {
      const pcm = decodeWavOrRawPcm16kMono(step.audio);
      return slicePcmInto20msFrames(pcm);
    }
    const synthesized = synthesizeSpeechPcm16k({
      durationMs: step.durationMs ?? 240,
      amplitude: step.amplitude,
      fundamentalHz: step.fundamentalHz,
    });
    return slicePcmInto20msFrames(synthesized);
  }

  /**
   * Appends scripted silence, utterance, and exact-timestamp barge-in steps to the source.
   */
  public appendTimeline(steps: readonly SimAudioTimelineStep[]): void {
    this.drainedEmitted = false;
    for (const step of steps) {
      if (step.kind === 'silence') {
        const count = Math.max(
          1,
          Math.ceil(step.durationMs / UPLINK_FRAME_DURATION_MS),
        );
        for (let i = 0; i < count; i += 1) {
          this.sequentialQueue.push({ frame: ZERO_SILENCE_FRAME_20MS });
        }
        continue;
      }

      if (step.kind === 'utterance') {
        const label = step.label ?? `utterance_${this.sequentialQueue.length}`;
        const frames = this.resolveStepFrames(step);
        if (frames.length === 0) continue;

        frames.forEach((frame, idx) => {
          const isFirst = idx === 0;
          const isLast = idx === frames.length - 1;
          this.sequentialQueue.push({
            frame,
            onEmit:
              isFirst || isLast
                ? (atMs) => {
                    if (isFirst) {
                      step.onStart?.(atMs);
                      this.emit('utterance_started', { label, atMs });
                    }
                    if (isLast) {
                      const endMs = atMs + UPLINK_FRAME_DURATION_MS;
                      step.onComplete?.(endMs);
                      this.emit('utterance_completed', { label, atMs: endMs });
                    }
                  }
                : undefined,
          });
        });
        continue;
      }

      if (step.kind === 'barge_in') {
        const frames = this.resolveStepFrames(step);
        if (frames.length === 0) continue;
        const triggerFrameIndex = Math.max(
          0,
          Math.round(step.atMs / UPLINK_FRAME_DURATION_MS),
        );
        this.scheduledBargeIns.push({
          triggerFrameIndex,
          atMs: step.atMs,
          label: step.label ?? `barge_in_${step.atMs}ms`,
          frames,
          onTrigger: step.onTrigger,
          fired: false,
        });
      }
    }

    this.scheduledBargeIns.sort((a, b) => a.triggerFrameIndex - b.triggerFrameIndex);
  }

  /** Convenience helper to enqueue a WAV or raw 16kHz PCM buffer immediately. */
  public enqueueAudioBuffer(audio: Uint8Array, label?: string): void {
    this.appendTimeline([{ kind: 'utterance', audio, label }]);
  }

  /** Convenience helper to enqueue `durationMs` of silence. */
  public enqueueSilence(durationMs: number): void {
    this.appendTimeline([{ kind: 'silence', durationMs }]);
  }

  /**
   * Emits the next exact 20ms (`640B`) 16kHz mono S16LE frame on the monotonic timeline.
   */
  public readFrame20ms(): Uint8Array | null {
    const currentFrameIdx = this.framesEmitted;
    const currentAtMs = currentFrameIdx * UPLINK_FRAME_DURATION_MS;

    for (const scheduled of this.scheduledBargeIns) {
      if (!scheduled.fired && currentFrameIdx >= scheduled.triggerFrameIndex) {
        scheduled.fired = true;
        // Preempt current stream with the barge-in speech frames at this exact timestamp
        const slots: CompiledFrameSlot[] = scheduled.frames.map((frame, idx) => ({
          frame,
          onEmit:
            idx === 0
              ? (atMs) => {
                  scheduled.onTrigger?.(atMs);
                  this.emit('barge_in_injected', {
                    label: scheduled.label,
                    scheduledAtMs: scheduled.atMs,
                    actualAtMs: atMs,
                  });
                }
              : undefined,
        }));
        this.preemptionQueue.unshift(...slots);
      }
    }

    if (this.preemptionQueue.length > 0) {
      const next = this.preemptionQueue.shift()!;
      this.framesEmitted += 1;
      // If a sequential slot was simultaneously sitting at this tick, advance silence under preemption
      if (
        this.sequentialQueue.length > 0 &&
        this.sequentialQueue[0]!.frame === ZERO_SILENCE_FRAME_20MS &&
        !this.sequentialQueue[0]!.onEmit
      ) {
        this.sequentialQueue.shift();
      }
      next.onEmit?.(currentAtMs);
      return next.frame;
    }

    if (this.sequentialQueue.length > 0) {
      const next = this.sequentialQueue.shift()!;
      this.framesEmitted += 1;
      next.onEmit?.(currentAtMs);
      if (this.isDrained && !this.drainedEmitted) {
        this.drainedEmitted = true;
        this.emit('timeline_drained', {
          atMs: this.framesEmitted * UPLINK_FRAME_DURATION_MS,
        });
      }
      return next.frame;
    }

    this.framesEmitted += 1;
    if (this.isDrained && !this.drainedEmitted) {
      this.drainedEmitted = true;
      this.emit('timeline_drained', {
        atMs: currentAtMs,
      });
    }

    return this.returnNullWhenIdle ? null : ZERO_SILENCE_FRAME_20MS;
  }

  public reset(): void {
    this.sequentialQueue.length = 0;
    this.scheduledBargeIns.length = 0;
    this.preemptionQueue.length = 0;
    this.framesEmitted = 0;
    this.drainedEmitted = false;
  }
}
