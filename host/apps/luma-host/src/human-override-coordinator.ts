import { EventEmitter } from 'node:events';
import type { SkydiveCollaborationMode } from '@luma/contracts';

export type HumanOverrideSource = 'esc_hotkey' | 'ui_button' | 'voice' | 'tool' | 'slash';

export type HumanOverrideActionStep =
  | 'flush_audio'
  | 'release_spotlight_lease'
  | 'arm_hover_stop'
  | 'suspend_orch_and_revert_guidance';

export interface ArmHoverStopParams {
  preserve_claw: boolean;
  hold_current_pose: boolean;
  reason: string;
}

export interface HumanOverrideTriggerResult {
  ok: boolean;
  active: boolean;
  idempotent: boolean;
  source: HumanOverrideSource;
  reason?: string;
  actionsExecuted: HumanOverrideActionStep[];
  elapsedMs: number;
  mode: SkydiveCollaborationMode;
  preserveClaw: boolean;
  timestampMs: number;
}

export interface HumanOverrideResumeResult {
  ok: boolean;
  wasActive: boolean;
  active: boolean;
  source: HumanOverrideSource | 'mode_execution';
  reason?: string;
  mode: SkydiveCollaborationMode;
  timestampMs: number;
}

export interface HumanOverrideDependencies {
  /** Step 1: Flush downlink TTS / MOSS-Live audio queue immediately (< 1ms). */
  flushAudio: (reason: string) => void;
  /** Step 2: Release active physical/virtual spotlight & posture lease immediately. */
  releaseSpotlightLease: (reason: string) => Promise<unknown> | unknown;
  /** Step 3: Dispatch claw-preserving arm hover stop (`preserve_claw: true`). */
  armHoverStop: (params: ArmHoverStopParams) => Promise<unknown> | unknown;
  /** Step 4a: Pause/suspend ORCH active tasks or dispatch queue. */
  suspendOrch: (reason: string) => Promise<unknown> | unknown;
  /** Optional resume hook when ORCH dispatch suspension lifts. */
  resumeOrch?: (reason: string) => Promise<unknown> | unknown;
  /** Step 4b: Revert collaboration state machine to `'guidance'` mode. */
  revertToGuidance: (reason: string) => SkydiveCollaborationMode;
  /** Read current collaboration mode. */
  getCurrentMode: () => SkydiveCollaborationMode;
}

const VOICE_OVERRIDE_PATTERNS: readonly RegExp[] = [
  /(?:紧急|立即|马上)?\s*(?:停下来|停止动作|别动了|急停)/i,
  /(?:人工接管|我来接管|暂停接管|全局挂起|释放控制)/i,
  /\b(?:human\s+override|emergency\s+stop|hands\s+off|stop\s+now)\b/i,
];

const VOICE_RESUME_PATTERNS: readonly RegExp[] = [
  /(?:解除挂起|恢复接管|解除人工接管|恢复派单)/i,
  /\b(?:resume\s+override|clear\s+override)\b/i,
];

/**
 * Skydive Anti-Fight Human Override Coordinator (`< 20ms` local coordination budget).
 *
 * Executes the strict 4-step takeover pipeline without awaiting slow network I/O on the critical path:
 *   1. `flush_audio`: Instantly clears downlink voice playback buffer.
 *   2. `release_spotlight_lease`: Cancels active spotlight / lamp posture lease.
 *   3. `arm_hover_stop`: Issues claw-preserving hover stop (`preserve_claw: true`, `hold_current_pose: true`).
 *   4. `suspend_orch_and_revert_guidance`: Latches ORCH dispatch suspension and reverts mode to `'guidance'`.
 *
 * Repeated `Esc` / `trigger()` calls while already latched are strictly idempotent (zero duplicate side-effects)
 * until the user explicitly calls `resume()` or switches back to `'execution'` mode.
 */
export class HumanOverrideCoordinator extends EventEmitter {
  private readonly deps: HumanOverrideDependencies;
  private latched = false;
  private triggerCount = 0;
  private lastTriggeredAtMs = 0;

  constructor(deps: HumanOverrideDependencies) {
    super();
    this.deps = deps;
  }

  public get isActive(): boolean {
    return this.latched;
  }

  public get isOrchSuspended(): boolean {
    return this.latched;
  }

  public get totalTriggers(): number {
    return this.triggerCount;
  }

  public get lastOverrideTimestampMs(): number {
    return this.lastTriggeredAtMs;
  }

  public trigger(
    opts: {
      source?: HumanOverrideSource;
      reason?: string;
      preserveClaw?: boolean;
      nowMs?: number;
    } = {},
  ): HumanOverrideTriggerResult {
    const t0 = performance.now();
    const source = opts.source ?? 'esc_hotkey';
    const reason = opts.reason ?? `human_override:${source}`;
    const preserveClaw = opts.preserveClaw ?? true;
    const timestampMs = opts.nowMs ?? Date.now();

    // Idempotent fast return when already latched: zero duplicate hardware/ORCH side-effects
    if (this.latched) {
      const elapsedMs = Math.round((performance.now() - t0) * 1000) / 1000;
      return {
        ok: true,
        active: true,
        idempotent: true,
        source,
        reason,
        actionsExecuted: [],
        elapsedMs,
        mode: this.deps.getCurrentMode(),
        preserveClaw,
        timestampMs,
      };
    }

    this.latched = true;
    this.triggerCount += 1;
    this.lastTriggeredAtMs = timestampMs;

    const actionsExecuted: HumanOverrideActionStep[] = [];

    // 1. Flush downlink audio queue (< 1ms)
    this.deps.flushAudio(reason);
    actionsExecuted.push('flush_audio');

    // 2. Release spotlight & posture lease (non-blocking fire-and-forget dispatch)
    Promise.resolve()
      .then(() => this.deps.releaseSpotlightLease(reason))
      .catch(() => {});
    actionsExecuted.push('release_spotlight_lease');

    // 3. Claw-preserving arm hover stop
    Promise.resolve()
      .then(() =>
        this.deps.armHoverStop({
          preserve_claw: preserveClaw,
          hold_current_pose: true,
          reason,
        }),
      )
      .catch(() => {});
    actionsExecuted.push('arm_hover_stop');

    // 4. Suspend ORCH queue & revert collaboration mode to 'guidance'
    Promise.resolve()
      .then(() => this.deps.suspendOrch(reason))
      .catch(() => {});
    const mode = this.deps.revertToGuidance(reason);
    actionsExecuted.push('suspend_orch_and_revert_guidance');

    const elapsedMs = Math.round((performance.now() - t0) * 1000) / 1000;
    const result: HumanOverrideTriggerResult = {
      ok: true,
      active: true,
      idempotent: false,
      source,
      reason,
      actionsExecuted,
      elapsedMs,
      mode,
      preserveClaw,
      timestampMs,
    };

    this.emit('triggered', result);
    return result;
  }

  public resume(
    opts: {
      source?: HumanOverrideSource | 'mode_execution';
      reason?: string;
      nowMs?: number;
    } = {},
  ): HumanOverrideResumeResult {
    const source = opts.source ?? 'ui_button';
    const reason = opts.reason ?? `resume_override:${source}`;
    const timestampMs = opts.nowMs ?? Date.now();
    const wasActive = this.latched;
    this.latched = false;

    if (wasActive && this.deps.resumeOrch) {
      Promise.resolve()
        .then(() => this.deps.resumeOrch!(reason))
        .catch(() => {});
    }

    const res: HumanOverrideResumeResult = {
      ok: true,
      wasActive,
      active: false,
      source,
      reason,
      mode: this.deps.getCurrentMode(),
      timestampMs,
    };
    if (wasActive) {
      this.emit('resumed', res);
    }
    return res;
  }

  public static detectVoiceOverrideIntent(
    transcript: string,
  ): 'override' | 'resume' | null {
    const clean = transcript.trim();
    if (!clean) return null;
    for (const pat of VOICE_OVERRIDE_PATTERNS) {
      if (pat.test(clean)) return 'override';
    }
    for (const pat of VOICE_RESUME_PATTERNS) {
      if (pat.test(clean)) return 'resume';
    }
    return null;
  }

  public tryApplyVoiceCommand(
    transcript: string,
    nowMs = Date.now(),
  ): HumanOverrideTriggerResult | HumanOverrideResumeResult | null {
    const intent = HumanOverrideCoordinator.detectVoiceOverrideIntent(transcript);
    if (intent === 'override') {
      return this.trigger({
        source: 'voice',
        reason: `voice_override:${transcript.trim().slice(0, 64)}`,
        nowMs,
      });
    }
    if (intent === 'resume') {
      return this.resume({
        source: 'voice',
        reason: `voice_resume:${transcript.trim().slice(0, 64)}`,
        nowMs,
      });
    }
    return null;
  }
}
