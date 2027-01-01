export interface AudioContextFrame {
  run_id: string;
  turn_id: string;
  chunk_id: string;
  duration_ms: number;
  sample_rate?: number;
}

export interface PlaybackAckPacket {
  action: 'playback.chunk.completed' | 'playback.completed' | 'playback.stopped';
  run_id: string;
  turn_id: string;
  chunk_id?: string;
  played_audio_ms?: number;
  reason?: string;
}

export type SendAckFn = (packet: PlaybackAckPacket) => void;

interface ActiveTurnState {
  runId: string;
  turnId: string;
  playedAudioMs: number;
  audioDoneReceived: boolean;
  pendingChunkIds: Set<string>;
  completedSent: boolean;
}

/**
 * Implements MOSS-Live `playback: "client"` ACK flow control:
 *  - Pairs each `response.audio.context` JSON frame with its following binary PCM frame.
 *  - Emits `playback.chunk.completed` once each chunk plays.
 *  - Emits `playback.completed` once `response.audio.done` arrived AND all chunks drained.
 *  - Emits `playback.stopped` with `played_audio_ms` on `response.audio.stop` or local abort.
 */
export class PlaybackAckController {
  private readonly sendAck: SendAckFn;
  private pendingContextQueue: AudioContextFrame[] = [];
  private activeTurn: ActiveTurnState | null = null;
  private defaultSampleRate: number;

  constructor(sendAck: SendAckFn, defaultSampleRate = 24000) {
    this.sendAck = sendAck;
    this.defaultSampleRate = defaultSampleRate;
  }

  public setDefaultSampleRate(sampleRate: number): void {
    this.defaultSampleRate = sampleRate;
  }

  public onAudioContext(ctx: AudioContextFrame): void {
    this.pendingContextQueue.push(ctx);
    if (!this.activeTurn || this.activeTurn.runId !== ctx.run_id || this.activeTurn.turnId !== ctx.turn_id) {
      this.activeTurn = {
        runId: ctx.run_id,
        turnId: ctx.turn_id,
        playedAudioMs: 0,
        audioDoneReceived: false,
        pendingChunkIds: new Set<string>(),
        completedSent: false,
      };
    }
    this.activeTurn.pendingChunkIds.add(ctx.chunk_id);
  }

  public consumeNextContext(pcmByteLength: number): {
    runId: string;
    turnId: string;
    chunkId: string;
    durationMs: number;
    sampleRate: number;
  } {
    const ctx = this.pendingContextQueue.shift();
    if (ctx) {
      return {
        runId: ctx.run_id,
        turnId: ctx.turn_id,
        chunkId: ctx.chunk_id,
        durationMs: ctx.duration_ms,
        sampleRate: ctx.sample_rate ?? this.defaultSampleRate,
      };
    }
    // Defensive fallback if binary arrives without preceding context.
    const estimatedMs = Math.round((pcmByteLength / 2 / this.defaultSampleRate) * 1000);
    return {
      runId: this.activeTurn?.runId ?? 'unknown',
      turnId: this.activeTurn?.turnId ?? 'unknown',
      chunkId: `auto_${Date.now()}`,
      durationMs: estimatedMs,
      sampleRate: this.defaultSampleRate,
    };
  }

  public onChunkCompleted(runId: string, turnId: string, chunkId: string, durationMs: number): void {
    this.sendAck({
      action: 'playback.chunk.completed',
      run_id: runId,
      turn_id: turnId,
      chunk_id: chunkId,
    });

    if (this.activeTurn && this.activeTurn.runId === runId && this.activeTurn.turnId === turnId) {
      this.activeTurn.playedAudioMs += durationMs;
      this.activeTurn.pendingChunkIds.delete(chunkId);
      this.maybeSendCompleted();
    }
  }

  public onAudioDone(runId: string, turnId: string): void {
    if (!this.activeTurn || this.activeTurn.runId !== runId || this.activeTurn.turnId !== turnId) {
      this.sendAck({
        action: 'playback.completed',
        run_id: runId,
        turn_id: turnId,
      });
      return;
    }
    this.activeTurn.audioDoneReceived = true;
    this.maybeSendCompleted();
  }

  private maybeSendCompleted(): void {
    if (!this.activeTurn) return;
    if (
      this.activeTurn.audioDoneReceived &&
      this.activeTurn.pendingChunkIds.size === 0 &&
      !this.activeTurn.completedSent
    ) {
      this.activeTurn.completedSent = true;
      this.sendAck({
        action: 'playback.completed',
        run_id: this.activeTurn.runId,
        turn_id: this.activeTurn.turnId,
      });
    }
  }

  public onPlaybackStopped(
    runId?: string,
    turnId?: string,
    playedAudioMsOverride?: number,
    reason = 'barge_in',
  ): { runId: string; turnId: string; playedAudioMs: number } {
    const resolvedRunId = runId || this.activeTurn?.runId || '';
    const resolvedTurnId = turnId || this.activeTurn?.turnId || '';
    const playedAudioMs = Math.round(playedAudioMsOverride ?? this.activeTurn?.playedAudioMs ?? 0);

    this.pendingContextQueue.length = 0;
    this.activeTurn = null;

    if (resolvedRunId || resolvedTurnId) {
      this.sendAck({
        action: 'playback.stopped',
        run_id: resolvedRunId,
        turn_id: resolvedTurnId,
        played_audio_ms: playedAudioMs,
        reason,
      });
    }

    return { runId: resolvedRunId, turnId: resolvedTurnId, playedAudioMs };
  }

  public reset(): void {
    this.pendingContextQueue.length = 0;
    this.activeTurn = null;
  }
}
