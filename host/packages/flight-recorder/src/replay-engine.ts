import {
  decodeFlightArchiveZst,
  type FlightArchive,
  type FlightEventRecord,
} from './flight-recorder.js';

export interface QuadrantSnapshot {
  ts_ms: number;
  offset_ms: number;
  event_index: number;
  voice: {
    audioMode: string;
    bargeInCount: number;
    lastTranscript: string;
  };
  orch: {
    tasks: Record<string, { taskId: string; title: string; status: string; scope: string; spokenSummary?: string }>;
  };
  desk: {
    objects: Record<string, { label: string; x_mm: number; y_mm: number; present: boolean }>;
  };
  safety: {
    activeSkill: string;
    activeEpoch: number;
    blocks: number;
    lastCue: string;
    recentRpc: Array<{ key: string; code: string; ts_ms: number }>;
  };
}

/**
 * 100% offline replay engine supporting < 50ms random `seek(offsetMs)` via
 * binary search + sparse checkpoints.
 */
export class FlightReplayEngine {
  public readonly archive: FlightArchive;
  private readonly checkpoints = new Map<number, QuadrantSnapshot>();
  private readonly checkpointStride: number;

  constructor(archive: FlightArchive, checkpointStride = 100) {
    // Ensure monotonic timestamp ordering for binary search seek().
    const sortedEvents = [...archive.events].sort((a, b) => a.ts_ms - b.ts_ms || a.seq - b.seq);
    this.archive = {
      ...archive,
      events: sortedEvents,
      start_ms: sortedEvents.length ? sortedEvents[0].ts_ms : archive.start_ms,
      end_ms: sortedEvents.length ? sortedEvents[sortedEvents.length - 1].ts_ms : archive.end_ms,
    };
    this.checkpointStride = Math.max(10, checkpointStride);
  }

  public static fromZst(zstBytes: Uint8Array): FlightReplayEngine {
    return new FlightReplayEngine(decodeFlightArchiveZst(zstBytes));
  }

  public get durationMs(): number {
    return Math.max(0, this.archive.end_ms - this.archive.start_ms);
  }

  private emptySnapshot(): QuadrantSnapshot {
    return {
      ts_ms: this.archive.start_ms,
      offset_ms: 0,
      event_index: -1,
      voice: { audioMode: 'stage-headset', bargeInCount: 0, lastTranscript: '' },
      orch: { tasks: {} },
      desk: { objects: {} },
      safety: { activeSkill: 'kIdle', activeEpoch: 0, blocks: 0, lastCue: '', recentRpc: [] },
    };
  }

  private cloneSnapshot(snap: QuadrantSnapshot): QuadrantSnapshot {
    return {
      ts_ms: snap.ts_ms,
      offset_ms: snap.offset_ms,
      event_index: snap.event_index,
      voice: { ...snap.voice },
      orch: { tasks: Object.fromEntries(Object.entries(snap.orch.tasks).map(([k, v]) => [k, { ...v }])) },
      desk: { objects: Object.fromEntries(Object.entries(snap.desk.objects).map(([k, v]) => [k, { ...v }])) },
      safety: {
        ...snap.safety,
        recentRpc: snap.safety.recentRpc.map((r) => ({ ...r })),
      },
    };
  }

  private applyEvent(snap: QuadrantSnapshot, evt: FlightEventRecord, idx: number): void {
    snap.ts_ms = evt.ts_ms;
    snap.offset_ms = Math.max(0, evt.ts_ms - this.archive.start_ms);
    snap.event_index = idx;

    const p = evt.payload;
    switch (evt.kind) {
      case 'voice':
        if (typeof p.mode === 'string') snap.voice.audioMode = p.mode;
        if (p.event === 'barge_in') snap.voice.bargeInCount += 1;
        if (typeof p.text === 'string') snap.voice.lastTranscript = p.text;
        break;
      case 'orch':
        if (typeof p.taskId === 'string') {
          snap.orch.tasks[p.taskId] = {
            taskId: p.taskId,
            title: String(p.title ?? p.taskId),
            status: String(p.status ?? 'todo'),
            scope: String(p.scope ?? ''),
            spokenSummary: typeof p.spokenSummary === 'string' ? p.spokenSummary : undefined,
          };
        }
        break;
      case 'telemetry':
        if (Array.isArray(p.items)) {
          for (const raw of p.items as Array<Record<string, unknown>>) {
            const label = String(raw.label ?? '');
            if (!label) continue;
            snap.desk.objects[label] = {
              label,
              x_mm: Number(raw.x_mm ?? 0),
              y_mm: Number(raw.y_mm ?? 0),
              present: raw.present !== false,
            };
          }
        }
        if (typeof p.activeSkill === 'string') snap.safety.activeSkill = p.activeSkill;
        if (typeof p.epoch === 'number') snap.safety.activeEpoch = p.epoch;
        break;
      case 'safety':
        snap.safety.blocks += 1;
        break;
      case 'cue':
        if (typeof p.gesture === 'string') snap.safety.lastCue = p.gesture;
        break;
      case 'tool_rpc':
        snap.safety.recentRpc.push({
          key: evt.key ?? String(p.toolName ?? ''),
          code: String(p.code ?? 'ok'),
          ts_ms: evt.ts_ms,
        });
        if (snap.safety.recentRpc.length > 16) snap.safety.recentRpc.shift();
        break;
    }
  }

  private binarySearchIndex(targetTs: number): number {
    const evs = this.archive.events;
    if (evs.length === 0) return -1;
    let lo = 0;
    let hi = evs.length - 1;
    let ans = -1;
    while (lo <= hi) {
      const mid = (lo + hi) >> 1;
      if (evs[mid].ts_ms <= targetTs) {
        ans = mid;
        lo = mid + 1;
      } else {
        hi = mid - 1;
      }
    }
    return ans;
  }

  public seek(offsetMs: number): QuadrantSnapshot {
    const targetTs = this.archive.start_ms + Math.max(0, offsetMs);
    const targetIdx = this.binarySearchIndex(targetTs);
    if (targetIdx < 0) return this.emptySnapshot();

    const cpBucket = Math.floor(targetIdx / this.checkpointStride) * this.checkpointStride;
    let startIdx = 0;
    let snap = this.emptySnapshot();
    const cached = this.checkpoints.get(cpBucket);
    if (cached && cpBucket <= targetIdx) {
      snap = this.cloneSnapshot(cached);
      startIdx = cpBucket + 1;
    }

    for (let i = startIdx; i <= targetIdx; i++) {
      this.applyEvent(snap, this.archive.events[i], i);
      if (i > 0 && i % this.checkpointStride === 0 && !this.checkpoints.has(i)) {
        this.checkpoints.set(i, this.cloneSnapshot(snap));
      }
    }
    return snap;
  }
}
