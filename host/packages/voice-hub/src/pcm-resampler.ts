/**
 * Pure TypeScript PCM16 mono resampler & RMS utilities (zero native dependencies).
 * Primarily used to convert MOSS-Live 24,000 Hz PCM16 downlink chunks into exact
 * 16,000 Hz PCM16 frames required by RK3588's 20ms "LUAU" UDP audio contract.
 */
export function downsamplePcm16Mono(
  pcmBytes: Uint8Array,
  srcSampleRate: number,
  dstSampleRate = 16000,
): Uint8Array {
  const usableBytes = pcmBytes.byteLength - (pcmBytes.byteLength % 2);
  if (usableBytes <= 0) {
    return new Uint8Array(0);
  }
  if (srcSampleRate <= 0 || dstSampleRate <= 0 || srcSampleRate === dstSampleRate) {
    return usableBytes === pcmBytes.byteLength ? pcmBytes : pcmBytes.subarray(0, usableBytes);
  }

  const inView = new DataView(pcmBytes.buffer, pcmBytes.byteOffset, usableBytes);
  const inSamples = usableBytes >> 1;
  const outSamples = Math.max(1, Math.floor((inSamples * dstSampleRate) / srcSampleRate));
  const outBytes = new Uint8Array(outSamples * 2);
  const outView = new DataView(outBytes.buffer);

  const ratio = srcSampleRate / dstSampleRate;

  // Anti-aliased box-averaging + linear interpolation kernel prevents high-frequency folding
  // when stepping down (e.g. 24kHz -> 16kHz, ratio = 1.5).
  for (let i = 0; i < outSamples; i++) {
    const srcStart = i * ratio;
    const srcEnd = Math.min(inSamples, (i + 1) * ratio);
    const idx0 = Math.floor(srcStart);
    const idx1 = Math.min(inSamples - 1, idx0 + 1);

    let sampleVal: number;
    if (ratio > 1.0 && idx1 > idx0 && srcEnd > idx1) {
      const w0 = idx1 - srcStart;
      const w1 = srcEnd - idx1;
      const s0 = inView.getInt16(idx0 * 2, true);
      const s1 = inView.getInt16(idx1 * 2, true);
      sampleVal = (s0 * w0 + s1 * w1) / (w0 + w1);
    } else {
      const frac = srcStart - idx0;
      const s0 = inView.getInt16(idx0 * 2, true);
      const s1 = inView.getInt16(idx1 * 2, true);
      sampleVal = s0 + (s1 - s0) * frac;
    }

    const clamped = Math.max(-32768, Math.min(32767, Math.round(sampleVal)));
    outView.setInt16(i * 2, clamped, true);
  }

  return outBytes;
}

export function computePcm16Rms(pcmBytes: Uint8Array): number {
  const usableBytes = pcmBytes.byteLength - (pcmBytes.byteLength % 2);
  if (usableBytes <= 0) return 0;
  const view = new DataView(pcmBytes.buffer, pcmBytes.byteOffset, usableBytes);
  const count = usableBytes >> 1;
  let sumSq = 0;
  for (let i = 0; i < count; i++) {
    const s = view.getInt16(i * 2, true);
    sumSq += s * s;
  }
  return Math.sqrt(sumSq / count);
}
