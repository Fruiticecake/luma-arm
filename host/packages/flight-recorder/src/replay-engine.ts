import {
  applyFlightEventToSnapshot,
  cloneQuadrantSnapshot,
  createEmptyQuadrantSnapshot,
  decodeFlightArchiveZst,
  type FlightArchive,
  type QuadrantSnapshot,
  type SnapshotAnnotationState,
} from './flight-recorder.js';

export type { QuadrantSnapshot, SnapshotAnnotationState };

/**
 * 100% offline replay engine supporting `< 50ms` random `seek(offsetMs)` and
 * `seekTo(timestampMs)` via pre-indexed keyframe checkpoints + binary search.
 */
export class FlightReplayEngine {
  public readonly archive: FlightArchive;
  private readonly checkpoints = new Map<number, QuadrantSnapshot>();
  private readonly checkpointStride: number;
  private readonly baseSnapshot: QuadrantSnapshot;

  constructor(archive: FlightArchive, checkpointStride = 100) {
    const sortedEvents = [...archive.events].sort(
      (a, b) => a.ts_ms - b.ts_ms || a.seq - b.seq,
    );
    const startMs = sortedEvents.length ? sortedEvents[0]!.ts_ms : archive.start_ms;
    const endMs = sortedEvents.length
      ? sortedEvents[sortedEvents.length - 1]!.ts_ms
      : archive.end_ms;

    this.archive = {
      ...archive,
      events: sortedEvents,
      start_ms: startMs,
      end_ms: endMs,
    };
    this.checkpointStride = Math.max(10, checkpointStride);
    this.baseSnapshot = archive.base_snapshot
      ? cloneQuadrantSnapshot(archive.base_snapshot)
      : createEmptyQuadrantSnapshot(startMs);

    // Pre-hydrate embedded keyframe checkpoints from archive for instant O(log N) cold seeks
    if (archive.keyframes?.length && sortedEvents.length > 0) {
      const seqToIdx = new Map<number, number>();
      for (let i = 0; i < sortedEvents.length; i += 1) {
        seqToIdx.set(sortedEvents[i]!.seq, i);
      }
      for (const kf of archive.keyframes) {
        const idx = seqToIdx.get(kf.seq);
        if (idx !== undefined) {
          const cloned = cloneQuadrantSnapshot(kf.state);
          cloned.offset_ms = Math.max(0, cloned.ts_ms - startMs);
          cloned.event_index = idx;
          this.checkpoints.set(idx, cloned);
        }
      }
    }
  }

  public static fromZst(zstBytes: Uint8Array): FlightReplayEngine {
    return new FlightReplayEngine(decodeFlightArchiveZst(zstBytes));
  }

  public get durationMs(): number {
    return Math.max(0, this.archive.end_ms - this.archive.start_ms);
  }

  private binarySearchIndex(targetTs: number): number {
    const evs = this.archive.events;
    if (evs.length === 0) return -1;
    let lo = 0;
    let hi = evs.length - 1;
    let ans = -1;
    while (lo <= hi) {
      const mid = (lo + hi) >> 1;
      if (evs[mid]!.ts_ms <= targetTs) {
        ans = mid;
        lo = mid + 1;
      } else {
        hi = mid - 1;
      }
    }
    return ans;
  }

  private findNearestCheckpointBefore(targetIdx: number): {
    idx: number;
    snap: QuadrantSnapshot;
  } | null {
    // Check exact stride buckets first (O(1))
    for (
      let bucket = Math.floor(targetIdx / this.checkpointStride) * this.checkpointStride;
      bucket >= 0;
      bucket -= this.checkpointStride
    ) {
      const hit = this.checkpoints.get(bucket);
      if (hit) {
        return { idx: bucket, snap: hit };
      }
    }

    // Check pre-hydrated archive keyframes (at most ~100 entries across 12,000 events)
    let bestIdx = -1;
    let bestSnap: QuadrantSnapshot | null = null;
    for (const [idx, snap] of this.checkpoints.entries()) {
      if (idx <= targetIdx && idx > bestIdx) {
        bestIdx = idx;
        bestSnap = snap;
      }
    }
    return bestSnap ? { idx: bestIdx, snap: bestSnap } : null;
  }

  /**
   * Reconstructs state at an absolute `timestampMs` in `< 50ms`.
   */
  public seekTo(timestampMs: number): QuadrantSnapshot {
    const targetIdx = this.binarySearchIndex(timestampMs);
    if (targetIdx < 0) {
      const initial = cloneQuadrantSnapshot(this.baseSnapshot);
      initial.ts_ms = this.archive.start_ms;
      initial.offset_ms = 0;
      initial.event_index = -1;
      return initial;
    }

    let startIdx = 0;
    let snap = cloneQuadrantSnapshot(this.baseSnapshot);
    const nearest = this.findNearestCheckpointBefore(targetIdx);
    if (nearest) {
      snap = cloneQuadrantSnapshot(nearest.snap);
      startIdx = nearest.idx + 1;
    }

    for (let i = startIdx; i <= targetIdx; i += 1) {
      applyFlightEventToSnapshot(
        snap,
        this.archive.events[i]!,
        this.archive.start_ms,
        i,
      );
      if (i > 0 && i % this.checkpointStride === 0 && !this.checkpoints.has(i)) {
        this.checkpoints.set(i, cloneQuadrantSnapshot(snap));
      }
    }
    return snap;
  }

  /**
   * Reconstructs state at relative `offsetMs` (`0 .. durationMs`) from archive start.
   */
  public seek(offsetMs: number): QuadrantSnapshot {
    const targetTs = this.archive.start_ms + Math.max(0, offsetMs);
    return this.seekTo(targetTs);
  }
}
