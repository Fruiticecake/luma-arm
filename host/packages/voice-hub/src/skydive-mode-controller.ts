import { EventEmitter } from 'node:events';
import type {
  MossToolDefinition,
  SkydiveCollaborationMode,
  SkydiveModeChangeSource,
} from '@luma/contracts';

export interface SkydiveModeChangeRecord {
  mode: SkydiveCollaborationMode;
  previousMode: SkydiveCollaborationMode;
  changed: boolean;
  source: SkydiveModeChangeSource;
  reason?: string;
  timestampMs: number;
}

export interface SkydiveToolDecision {
  allowed: boolean;
  mode: SkydiveCollaborationMode;
  toolName: string;
  reason?: string;
  rejectionPayload?: Record<string, unknown>;
}

export interface SkydiveModeControllerOptions {
  /** Defaults to 'guidance' (safe pointer-only mode). */
  initialMode?: SkydiveCollaborationMode;
  /** Additional tool names allowed in 'guidance' mode beyond the built-in safe set. */
  extraGuidanceAllowedTools?: readonly string[];
}

const DEFAULT_GUIDANCE_ALLOWED_TOOLS = new Set<string>([
  'query_desk_memory',
  'read_workspace_note',
  'snap_camera',
  'spotlight_point',
  'annotate_view',
  'set_collaboration_mode',
  'orch_inspect_review',
  'inspect_dev_status',
  'human_override',
]);

const GUIDANCE_VOICE_PATTERNS: readonly RegExp[] = [
  /(?:切换到|进入|开启|改用|设为|回到)\s*(?:指点|引导|指导|只指不抓|只看不动)\s*模式/i,
  /^(?:指点模式|引导模式)$/i,
  /(?:只指点|只打灯|不要动手|别抓物体|先别改代码)/i,
  /\b(?:switch\s+to|enter|enable|set)\s+guidance(?:\s+mode)?\b/i,
];

const EXECUTION_VOICE_PATTERNS: readonly RegExp[] = [
  /(?:切换到|进入|开启|改用|设为|授权)\s*(?:执行|接管|主动执行|实操|动手)\s*模式/i,
  /^(?:执行模式|接管模式)$/i,
  /(?:允许执行|可以动手了|接管执行)/i,
  /\b(?:switch\s+to|enter|enable|set)\s+execution(?:\s+mode)?\b/i,
];

/**
 * Skydive-inspired Human-AI collaboration dual-mode state machine:
 *   - `guidance`: Pointer & Advisor mode. Allows read-only queries, `spotlight_point`,
 *     `annotate_view`, emergency `run_skill(stop)`, and mode switching, while intercepting
 *     file-mutating ORCH dispatches and physical arm pick/place or expressive gestures.
 *   - `execution`: Active Takeover mode. Unlocks full ORCH task dispatch and arm skills
 *     (still protected downstream by SafetyGuard, ScopeLock, and manual review gates).
 */
export class SkydiveModeController extends EventEmitter {
  private currentMode: SkydiveCollaborationMode;
  private readonly guidanceAllowedTools: Set<string>;

  constructor(opts: SkydiveModeControllerOptions = {}) {
    super();
    this.currentMode = opts.initialMode ?? 'guidance';
    this.guidanceAllowedTools = new Set(DEFAULT_GUIDANCE_ALLOWED_TOOLS);
    if (opts.extraGuidanceAllowedTools) {
      for (const name of opts.extraGuidanceAllowedTools) {
        if (name.trim()) this.guidanceAllowedTools.add(name.trim());
      }
    }
  }

  public get mode(): SkydiveCollaborationMode {
    return this.currentMode;
  }

  public setMode(
    nextMode: SkydiveCollaborationMode,
    opts: { source?: SkydiveModeChangeSource; reason?: string; nowMs?: number } = {},
  ): SkydiveModeChangeRecord {
    if (nextMode !== 'guidance' && nextMode !== 'execution') {
      throw new Error(`Invalid Skydive collaboration mode: "${String(nextMode)}"`);
    }
    const previousMode = this.currentMode;
    const changed = previousMode !== nextMode;
    this.currentMode = nextMode;

    const record: SkydiveModeChangeRecord = {
      mode: nextMode,
      previousMode,
      changed,
      source: opts.source ?? 'tool',
      reason: opts.reason,
      timestampMs: opts.nowMs ?? Date.now(),
    };
    if (changed) {
      this.emit('mode_changed', record);
    }
    return record;
  }

  public toggleMode(
    source: SkydiveModeChangeSource = 'ui',
    reason?: string,
  ): SkydiveModeChangeRecord {
    const next: SkydiveCollaborationMode =
      this.currentMode === 'guidance' ? 'execution' : 'guidance';
    return this.setMode(next, { source, reason });
  }

  public evaluateToolCall(
    toolName: string,
    args: Record<string, unknown> = {},
    toolDef?: Pick<MossToolDefinition, 'read_only'>,
  ): SkydiveToolDecision {
    const normalized = toolName.trim();
    if (this.currentMode === 'execution') {
      return {
        allowed: true,
        mode: this.currentMode,
        toolName: normalized,
      };
    }

    // Safety-critical emergency stop is ALWAYS allowed regardless of collaboration mode.
    if (normalized === 'run_skill' && String(args.skill ?? '') === 'stop') {
      return {
        allowed: true,
        mode: this.currentMode,
        toolName: normalized,
      };
    }

    if (toolDef?.read_only === true || this.guidanceAllowedTools.has(normalized)) {
      return {
        allowed: true,
        mode: this.currentMode,
        toolName: normalized,
      };
    }

    const hint =
      `当前处于 Skydive 指点引导模式 (guidance)：仅允许只读查询、聚光灯指物 (spotlight_point) 与画面圈选标注 (annotate_view)，` +
      `已拦截写操作/物理执行工具 "${normalized}"。请先用灯光或标注为用户指引，或请用户确认后调用 set_collaboration_mode(mode="execution") 切换到执行模式。`;

    return {
      allowed: false,
      mode: this.currentMode,
      toolName: normalized,
      reason: hint,
      rejectionPayload: {
        ok: false,
        accepted: false,
        blocked_by: 'skydive_guidance_mode',
        mode: 'guidance',
        tool: normalized,
        guidance_alternatives: ['spotlight_point', 'annotate_view', 'query_desk_memory'],
        message: hint,
      },
    };
  }

  public static detectVoiceModeIntent(transcript: string): SkydiveCollaborationMode | null {
    const clean = transcript.trim();
    if (!clean) return null;
    for (const pat of GUIDANCE_VOICE_PATTERNS) {
      if (pat.test(clean)) return 'guidance';
    }
    for (const pat of EXECUTION_VOICE_PATTERNS) {
      if (pat.test(clean)) return 'execution';
    }
    return null;
  }

  public tryApplyVoiceSwitch(
    transcript: string,
    nowMs = Date.now(),
  ): SkydiveModeChangeRecord | null {
    const intent = SkydiveModeController.detectVoiceModeIntent(transcript);
    if (!intent) return null;
    return this.setMode(intent, {
      source: 'voice',
      reason: `voice_command:${transcript.trim().slice(0, 64)}`,
      nowMs,
    });
  }
}
