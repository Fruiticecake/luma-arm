export type RuntimeProfile = 'home' | 'stage-demo';

export type AudioSourceMode = 'embodied-farfield' | 'stage-headset' | 'stage-ptt';

export type SkydiveCollaborationMode = 'guidance' | 'execution';

export type SkydiveModeChangeSource =
  | 'init'
  | 'tool'
  | 'voice'
  | 'ui'
  | 'override'
  | 'slash';

export type EmbodiedCue =
  | 'look_at_speaker'
  | 'lamp_breathe'
  | 'lamp_set'
  | 'double_nod'
  | 'sleep_park';

export interface EmbodiedCueCommand {
  gesture: EmbodiedCue;
  light_pct?: number;
  reason?: string;
}

export type DualBrainEvent =
  | {
      type: 'voice.session_ready';
      provider: string;
      modelId: string;
      sessionId: string;
      handshakeMs: number;
    }
  | {
      type: 'voice.audio_mode_changed';
      mode: AudioSourceMode;
    }
  | {
      type: 'voice.barge_in';
      runId: string;
      turnId: string;
      playedAudioMs: number;
    }
  | {
      type: 'voice.transcript';
      role: 'user' | 'assistant';
      text: string;
    }
  | {
      type: 'orch.task_status';
      taskId: string;
      title: string;
      status: 'todo' | 'in_progress' | 'review' | 'done' | 'rejected' | 'failed';
      scope: string;
      cue?: EmbodiedCue;
      spokenSummary?: string;
    }
  | {
      type: 'embodied.cue';
      gesture: EmbodiedCue;
      light_pct?: number;
      reason?: string;
    }
  | {
      type: 'embodied.tool_invoked';
      toolName: string;
      args: Record<string, unknown>;
      dryRun: boolean;
    }
  | {
      type: 'skydive.mode_changed';
      mode: SkydiveCollaborationMode;
      previousMode: SkydiveCollaborationMode;
      source: SkydiveModeChangeSource;
      reason?: string;
      timestampMs: number;
    }
  | {
      type: 'skydive.tool_blocked';
      mode: SkydiveCollaborationMode;
      toolName: string;
      args: Record<string, unknown>;
      reason: string;
      timestampMs: number;
    };
