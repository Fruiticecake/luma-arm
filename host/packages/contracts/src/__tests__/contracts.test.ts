import { describe, expect, it } from 'vitest';
import {
  decodeUdpAudioHeader,
  encodeUdpAudioHeader,
  LUMA_MOSS_TOOLS,
  UDP_AUDIO_FLAG_BARGE_IN_FLUSH,
  UDP_AUDIO_FLAG_PTT_ACTIVE,
  UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT,
  UDP_AUDIO_HEADER_BYTES,
  UDP_AUDIO_MAGIC,
  validateMossTools,
  type MossToolDefinition,
} from '@luma/contracts';

describe('@luma/contracts', () => {
  it('encodes and decodes 32-byte LUAU UDP audio header cleanly', () => {
    const flags =
      UDP_AUDIO_FLAG_BARGE_IN_FLUSH |
      UDP_AUDIO_FLAG_PTT_ACTIVE |
      UDP_AUDIO_FLAG_SIM_NEAR_END_INJECT;
    const encoded = encodeUdpAudioHeader({
      flags,
      channels: 1,
      seq: 42,
      sampleRate: 16000,
      timestampMs: 123456789012n,
      payloadBytes: 640,
    });
    expect(encoded.byteLength).toBe(UDP_AUDIO_HEADER_BYTES);
    const view = new DataView(encoded.buffer, encoded.byteOffset, encoded.byteLength);
    expect(view.getUint32(0, true)).toBe(UDP_AUDIO_MAGIC);

    const decoded = decodeUdpAudioHeader(encoded);
    expect(decoded.version).toBe(1);
    expect(decoded.flags).toBe(flags);
    expect(decoded.channels).toBe(1);
    expect(decoded.seq).toBe(42);
    expect(decoded.sampleRate).toBe(16000);
    expect(decoded.timestampMs).toBe(123456789012n);
    expect(decoded.payloadBytes).toBe(640);
  });

  it('rejects bad magic and truncated UDP audio headers', () => {
    expect(() => decodeUdpAudioHeader(new Uint8Array(16))).toThrow(RangeError);
    const bad = new Uint8Array(32);
    bad[0] = 0xde;
    expect(() => decodeUdpAudioHeader(bad)).toThrow(/Invalid UDP audio magic/);
  });

  it('validates all LUMA_MOSS_TOOLS against MOSS-Live read_only invariants', () => {
    expect(LUMA_MOSS_TOOLS.length).toBeGreaterThanOrEqual(9);
    expect(() => validateMossTools(LUMA_MOSS_TOOLS)).not.toThrow();

    const names = LUMA_MOSS_TOOLS.map((t) => t.name);
    expect(names).toEqual(
      expect.arrayContaining([
        'query_desk_memory',
        'read_workspace_note',
        'orch_dispatch',
        'orch_plan_goal',
        'orch_inspect_review',
        'inspect_dev_status',
        'orch_review_action',
        'orch_control_task',
        'express_state',
        'snap_camera',
        'spotlight_point',
        'run_skill',
        'set_collaboration_mode',
        'annotate_view',
        'human_override',
      ]),
    );
  });

  it('rejects async_query with read_only=false and async_effect with read_only=true', () => {
    const badQuery: MossToolDefinition = {
      type: 'function',
      name: 'bad_query',
      description: 'bad',
      execution_mode: 'async_query',
      read_only: false,
      parameters: { type: 'object', properties: {} },
    };
    expect(() => validateMossTools([badQuery])).toThrow(/read_only=true/);

    const badEffect: MossToolDefinition = {
      type: 'function',
      name: 'bad_effect',
      description: 'bad',
      execution_mode: 'async_effect',
      read_only: true,
      parameters: { type: 'object', properties: {} },
    };
    expect(() => validateMossTools([badEffect])).toThrow(/read_only=false/);
  });
});
