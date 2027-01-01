export interface Point3f {
  x_mm: number;
  y_mm: number;
  z_mm: number;
  valid: boolean;
}

export interface ArmPose {
  x_mm: number;
  y_mm: number;
  z_mm: number;
  pitch_deg: number;
  roll_deg: number;
  claw_deg: number;
}

export interface DeskObjectEntry {
  u_norm: number;
  v_norm: number;
  confidence: number;
  label: string;
  x_mm?: number;
  y_mm?: number;
  z_mm?: number;
}

export interface DeskObjectsMsg {
  timestamp_ms: number;
  seq: number;
  camera_id: number;
  items: DeskObjectEntry[];
}

export interface SceneStateMsg {
  timestamp_ms: number;
  ambient_lux: number;
  person_head_3d: Point3f;
  book_center_3d: Point3f;
  phone_center_3d: Point3f;
  neck_tilt_deg: number;
  doa_angle_deg: number;
  has_person: boolean;
  has_book: boolean;
  has_phone: boolean;
  wake_triggered: boolean;
  reading_debounced: boolean;
  posture_bad_debounced: boolean;
  camera_id: number;
}

export interface ArmStateMsg {
  timestamp_ms: number;
  gripper_pose: ArmPose;
  lamp_pose: ArmPose;
  servo_pulses: number[];
  servo_temp_c: number[];
  supply_mv: number;
  is_moving: boolean;
  link_ok: boolean;
  light_percent: number;
  privacy_closed: boolean;
}

export type SafetyViolationCode =
  | 'none'
  | 'base_yaw_limit'
  | 'workspace_x'
  | 'workspace_y'
  | 'workspace_z_floor'
  | 'workspace_z_ceil'
  | 'orientation_limit'
  | 'head_exclusion_zone'
  | 'glare_cone_violation'
  | 'speed_or_duration_too_fast'
  | 'heartbeat_timeout'
  | 'low_voltage'
  | 'servo_over_temp'
  | 'link_lost'
  | 'emergency_stop'
  | 'ik_unreachable';

export interface SafetyEventMsg {
  timestamp_ms: number;
  code: SafetyViolationCode;
  severity: 1 | 2 | 3;
  source_layer: 'cognition_harness' | 'skills_precheck' | 'execution_final_gate' | 'watchdog';
  blackbox_dumped: boolean;
  related_cmd_seq: number;
  measured_value: number;
  limit_value: number;
  detail: string;
}

export type SkillDomainEvent =
  | {
      kind: 'reading_session';
      timestamp_ms: number;
      duration_ms: number;
      ambient_lux?: number;
      detail?: string;
    }
  | {
      kind: 'tidy_desk';
      timestamp_ms: number;
      items_moved: number;
      status: 'completed' | 'aborted' | 'failed';
      detail?: string;
    }
  | {
      kind: 'safety_trip';
      timestamp_ms: number;
      code: SafetyViolationCode;
      detail?: string;
    }
  | {
      kind: 'spotlight_point';
      timestamp_ms: number;
      x_mm: number;
      y_mm: number;
      light_pct: number;
      ttl_ms: number;
    }
  | {
      kind: 'holding_object';
      timestamp_ms: number;
      holding: boolean;
      label?: string;
    };

export interface ToolQueryRequest {
  epoch: number;
  cmd_seq: number;
  key_expr: string;
  tool_name: string;
  args_json: string;
  issued_ms: number;
}

export interface ToolQueryResponse {
  code:
    | 'ok'
    | 'invalid_arg'
    | 'safety_violation'
    | 'busy'
    | 'cancelled'
    | 'timeout'
    | 'not_found'
    | 'not_connected'
    | 'error';
  deduplicated: boolean;
  message: string;
  result_json: string;
}

export const ZENOH_KEYS = {
  telemetryAll: 'luma/v3/telemetry/**',
  armState: 'luma/v3/telemetry/arm_state',
  sceneState: 'luma/v3/telemetry/scene',
  deskObjects: 'luma/v3/telemetry/desk_objects',
  audio: 'luma/v3/telemetry/audio',
  doa: 'luma/v3/telemetry/doa',
  safetyEvent: 'luma/v3/telemetry/safety_event',
  skillEvent: 'luma/v3/telemetry/skill_event',
  toolPrefix: 'luma/v3/agent/tool',
  toolAll: 'luma/v3/agent/tool/**',
  toolExpressState: 'luma/v3/agent/tool/express_state',
  toolSnapCamera: 'luma/v3/agent/tool/snap_camera',
  toolSpotlightPoint: 'luma/v3/agent/tool/spotlight_point',
  toolRunSkill: 'luma/v3/agent/tool/run_skill',
  voiceEvent: 'luma/v3/audio/voice_event',
} as const;
