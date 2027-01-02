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

export type SkydiveAnnotationShape = 'circle' | 'arrow' | 'bbox' | 'step_card';

export type SkydiveAnnotationSurface = 'desk' | 'code';

export type SkydiveAnnotationColor = 'accent' | 'ok' | 'warn' | 'danger';

export type VisualDeltaTriggerReason =
  | 'initial_baseline'
  | 'object_displacement'
  | 'object_appeared'
  | 'object_disappeared'
  | 'skill_key_state';

export type VoiceLatencyMetricKind = 'ttfb_ms' | 'tool_rtt_ms' | 'barge_in_clear_ms';

export interface VoiceLatencyPercentileSummary {
  count: number;
  lastMs: number | null;
  p50Ms: number | null;
  p95Ms: number | null;
  minMs: number | null;
  maxMs: number | null;
  warnThresholdMs: number;
  exceededWarn: boolean;
}

export interface VoiceLatencySlowAlert {
  metric: VoiceLatencyMetricKind;
  valueMs: number;
  thresholdMs: number;
  label?: string;
  timestampMs: number;
}

export interface VoiceLatencyMetricsSnapshot {
  windowSize: number;
  ttfb: VoiceLatencyPercentileSummary;
  toolRtt: VoiceLatencyPercentileSummary;
  bargeInClear: VoiceLatencyPercentileSummary;
  lastSlowAlert: VoiceLatencySlowAlert | null;
  health: 'ok' | 'warn' | 'danger';
  timestampMs: number;
}

export interface SkydiveAnnotationItem {
  id: string;
  shape: SkydiveAnnotationShape;
  surface: SkydiveAnnotationSurface;
  u_norm: number;
  v_norm: number;
  to_u_norm?: number;
  to_v_norm?: number;
  width_norm?: number;
  height_norm?: number;
  radius_norm?: number;
  x_mm?: number;
  y_mm?: number;
  to_x_mm?: number;
  to_y_mm?: number;
  label?: string;
  detail?: string;
  step?: number;
  color: SkydiveAnnotationColor;
  ttl_ms: number;
  createdAtMs: number;
  expiresAtMs: number;
}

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
    }
  | {
      type: 'skydive.annotation_upserted';
      annotation: SkydiveAnnotationItem;
      activeCount: number;
      timestampMs: number;
    }
  | {
      type: 'skydive.annotations_cleared';
      surface?: SkydiveAnnotationSurface;
      clearedCount: number;
      reason: string;
      timestampMs: number;
    }
  | {
      type: 'omnibox.submitted';
      kind: 'text' | 'slash';
      text: string;
      command?: string;
      status: 'ok' | 'rejected';
      detail: string;
      timestampMs: number;
    }
  | {
      type: 'skydive.human_override';
      active: boolean;
      idempotent: boolean;
      source: string;
      reason?: string;
      actionsExecuted: string[];
      elapsedMs: number;
      preserveClaw: boolean;
      mode: SkydiveCollaborationMode;
      timestampMs: number;
    }
  | {
      type: 'skydive.human_override_resumed';
      source: string;
      reason?: string;
      mode: SkydiveCollaborationMode;
      timestampMs: number;
    }
  | {
      type: 'skydive.visual_keyframe_pushed';
      reason: VisualDeltaTriggerReason;
      camera: 'global' | 'wrist';
      summary: string;
      maxDisplacementMm?: number;
      objectCount: number;
      skillState?: string;
      jpegBytes: number;
      timestampMs: number;
    }
  | {
      type: 'voice.latency_metrics';
      metricUpdated: VoiceLatencyMetricKind;
      sampleMs: number;
      label?: string;
      slowTurn: boolean;
      snapshot: VoiceLatencyMetricsSnapshot;
    };
