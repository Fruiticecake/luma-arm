/**
 * Fixed 32-byte binary header for the 20ms UDP low-jitter audio channel (:17448).
 * Layout (Little-Endian, naturally aligned for C++17 static_assert(sizeof == 32)):
 *   offset  0.. 3: magic        uint32  0x4C554155 ("LUAU")
 *   offset  4    : version      uint8   1
 *   offset  5    : flags        uint8   bitmask (UDP_AUDIO_FLAG_*)
 *   offset  6.. 7: channels     uint16  1 (mono)
 *   offset  8..11: seq          uint32  monotonic packet counter
 *   offset 12..15: sampleRate   uint32  e.g. 16000 or 24000
 *   offset 16..23: timestampMs  uint64  monotonic steady clock ms
 *   offset 24..25: payloadBytes uint16  PCM payload length in bytes
 *   offset 26..31: reserved     6 bytes zero-padded
 */
export const UDP_AUDIO_MAGIC = 0x4c554155; // "LUAU"
export const UDP_AUDIO_VERSION = 1;
export const UDP_AUDIO_HEADER_BYTES = 32;
export const UDP_AUDIO_DEFAULT_PORT = 17448;

export const UDP_AUDIO_FLAG_BARGE_IN_FLUSH = 0x01;
export const UDP_AUDIO_FLAG_SILENCE = 0x02;
export const UDP_AUDIO_FLAG_PTT_ACTIVE = 0x04;
export const UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT = 0x08;

export const BOARD_DISCOVERY_DEFAULT_PORT = 17449;
export const BOARD_DISCOVERY_PROBE_MAGIC = 'LUMA_DISCOVER_V1';
export const BOARD_DISCOVERY_REPLY_MAGIC = 'LUMA_BOARD_V1';

export interface UdpAudioFrameHeader {
  version?: number;
  flags: number;
  channels: number;
  seq: number;
  sampleRate: number;
  timestampMs: bigint;
  payloadBytes: number;
}

export function encodeUdpAudioHeader(header: UdpAudioFrameHeader): Uint8Array {
  const version = header.version ?? UDP_AUDIO_VERSION;
  const buf = new ArrayBuffer(UDP_AUDIO_HEADER_BYTES);
  const view = new DataView(buf);

  view.setUint32(0, UDP_AUDIO_MAGIC, true);
  view.setUint8(4, version & 0xff);
  view.setUint8(5, header.flags & 0xff);
  view.setUint16(6, header.channels & 0xffff, true);
  view.setUint32(8, header.seq >>> 0, true);
  view.setUint32(12, header.sampleRate >>> 0, true);
  view.setBigUint64(16, BigInt.asUintN(64, header.timestampMs), true);
  view.setUint16(24, header.payloadBytes & 0xffff, true);
  // Bytes 26..31 remain 0 (reserved).

  return new Uint8Array(buf);
}

export function decodeUdpAudioHeader(bytes: Uint8Array): UdpAudioFrameHeader {
  if (bytes.byteLength < UDP_AUDIO_HEADER_BYTES) {
    throw new RangeError(
      `UDP audio header too short: expected >= ${UDP_AUDIO_HEADER_BYTES} bytes, got ${bytes.byteLength}`,
    );
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, UDP_AUDIO_HEADER_BYTES);
  const magic = view.getUint32(0, true);
  if (magic !== UDP_AUDIO_MAGIC) {
    throw new Error(`Invalid UDP audio magic: 0x${magic.toString(16).toUpperCase()}`);
  }
  const version = view.getUint8(4);
  if (version !== UDP_AUDIO_VERSION) {
    throw new Error(`Unsupported UDP audio header version: ${version}`);
  }
  return {
    version,
    flags: view.getUint8(5),
    channels: view.getUint16(6, true),
    seq: view.getUint32(8, true),
    sampleRate: view.getUint32(12, true),
    timestampMs: view.getBigUint64(16, true),
    payloadBytes: view.getUint16(24, true),
  };
}
