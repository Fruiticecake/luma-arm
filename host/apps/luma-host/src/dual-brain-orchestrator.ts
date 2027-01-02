import { EventEmitter } from 'node:events';
import path from 'node:path';
import {
  LUMA_MOSS_TOOLS,
  type AudioSourceMode,
  type DualBrainEvent,
  type EmbodiedCue,
  type EmbodiedCueCommand,
  type MossToolDefinition,
  type RuntimeProfile,
  type SkydiveCollaborationMode,
  type SkydiveModeChangeSource,
} from '@luma/contracts';
import {
  DeskMemoryStore,
  MarkdownMemoryEngine,
  WorkspaceProfileGuard,
  type DeskMemoryQueryMode,
} from '@luma/memory-engine';
import {
  OrchBridge,
  type OrchBridgeOptions,
  type OrchBridgeTaskEvent,
} from '@luma/orch-bridge';
import {
  AudioRouter,
  BrowserHeadsetAudioEndpoint,
  CascadedVoiceProvider,
  DEFAULT_MOSS_VOICE_NAME,
  MossLiveVoiceProvider,
  MultimodalOmniboxRouter,
  SkydiveAnnotationEngine,
  SkydiveModeController,
  VisualContextStreamer,
  VoiceHubController,
  type BrowserHeadsetAudioEndpointOptions,
  type IVoiceSessionProvider,
  type OmniboxExecutionResult,
  type VisualContextStreamerOptions,
  type VoiceSessionInfo,
} from '@luma/voice-hub';
import type { FlightEventKind, FlightRecorder } from '@luma/flight-recorder';
import type { TelemetrySinkTarget } from '@luma/luma-client';
import type { StageConsoleClientCommand, StageConsoleServer } from '@luma/stage-console';
import {
  HumanOverrideCoordinator,
  type HumanOverrideResumeResult,
  type HumanOverrideSource,
  type HumanOverrideTriggerResult,
} from './human-override-coordinator.js';

export interface EmbodiedRunSkillOptions {
  preserve_claw?: boolean;
  hold_current_pose?: boolean;
  reason?: string;
}

export interface EmbodiedActionSink {
  expressState(cmd: EmbodiedCueCommand): Promise<Record<string, unknown>> | Record<string, unknown>;
  snapCamera(camera: 'global' | 'wrist'): Promise<{ base64Jpeg?: string; message: string }>;
  spotlightPoint(args: { x_mm: number; y_mm: number; light_pct: number; ttl_ms: number }): Promise<Record<string, unknown>> | Record<string, unknown>;
  runSkill(
    skill: 'tidy_desk' | 'reading_assist' | 'home' | 'stop',
    options?: EmbodiedRunSkillOptions,
  ): Promise<Record<string, unknown>> | Record<string, unknown>;
  attachMemoryTarget?(target: TelemetrySinkTarget): void;
  detach?(): void;
}

export class DryRunEmbodiedSink implements EmbodiedActionSink {
  public readonly commands: Array<{ tool: string; args: Record<string, unknown> }> = [];

  public expressState(cmd: EmbodiedCueCommand): Record<string, unknown> {
    this.commands.push({ tool: 'express_state', args: { ...cmd } });
    return { ok: true, dry_run: true, gesture: cmd.gesture, light_pct: cmd.light_pct };
  }

  public async snapCamera(camera: 'global' | 'wrist'): Promise<{ message: string }> {
    this.commands.push({ tool: 'snap_camera', args: { camera } });
    return { message: `Phase 1 dry-run: 相机 ${camera} 抽帧接口已预留（待 Phase 2 Zenoh 合体接入）。` };
  }

  public spotlightPoint(args: {
    x_mm: number;
    y_mm: number;
    light_pct: number;
    ttl_ms: number;
  }): Record<string, unknown> {
    this.commands.push({ tool: 'spotlight_point', args: { ...args } });
    return {
      accepted: true,
      dry_run: true,
      message: `Phase 1 dry-run: 已记录聚光灯指向 (${args.x_mm}, ${args.y_mm}) mm。`,
    };
  }

  public runSkill(
    skill: 'tidy_desk' | 'reading_assist' | 'home' | 'stop',
    options?: EmbodiedRunSkillOptions,
  ): Record<string, unknown> {
    this.commands.push({ tool: 'run_skill', args: { skill, ...options } });
    return {
      accepted: true,
      dry_run: true,
      skill,
      ...options,
      message: `Phase 1 dry-run: 已受理技能 ${skill}（待 Phase 2 板端执行）。`,
    };
  }
}

export interface DualBrainOrchestratorOptions {
  profile: RuntimeProfile;
  workspacePath?: string;
  demoWorkspacePath?: string;
  redactHomePath?: string;
  audioMode?: AudioSourceMode;
  deskDbPath?: string;
  mossApiKey?: string;
  mossEndpoints?: readonly string[];
  voiceName?: string;
  dryRun?: boolean;
  /** Optional custom voice provider injection for tests. */
  voiceProvider?: IVoiceSessionProvider;
  /** Optional fallback voice provider injection. */
  fallbackVoiceProvider?: IVoiceSessionProvider;
  /** Optional custom embodied sink (TCP/Zenoh bridge drops in here). */
  embodiedSink?: EmbodiedActionSink;
  /** Optional flight recorder for capturing DualBrainEvents into `.lumarec.zst`. */
  flightRecorder?: FlightRecorder;
  /** Optional live stage console WebSocket server for broadcasting DualBrainEvents. */
  stageConsole?: StageConsoleServer;
  /** Optional custom ORCH workspace directory (defaults to profile rootDir). */
  orchWorkspaceRoot?: string;
  /** Extra OrchBridge options (e.g. MockWorkerExecutor, defaultWorkers). */
  orchOptions?: Partial<OrchBridgeOptions>;
  /** Optional AudioRouter override. */
  audioRouter?: AudioRouter;
  /** Optional BrowserHeadsetAudioEndpoint override or options (`muted: true` by default). */
  headsetEndpoint?: BrowserHeadsetAudioEndpoint;
  headsetOptions?: BrowserHeadsetAudioEndpointOptions;
  /** Initial Skydive collaboration mode ('guidance' pointer-only vs 'execution' active takeover). */
  collaborationMode?: SkydiveCollaborationMode;
  /** Optional externally managed SkydiveModeController instance. */
  skydiveModeController?: SkydiveModeController;
  /** Optional tuning for VisualContextStreamer adaptive keyframe delta pusher. */
  visualStreamOptions?: Partial<
    Pick<
      VisualContextStreamerOptions,
      | 'displacementThresholdMm'
      | 'normalizedDisplacementThreshold'
      | 'minIntervalMs'
      | 'maxJpegBytes'
      | 'pushInitialBaseline'
      | 'keySkillStates'
    >
  >;
}

export class DualBrainOrchestrator extends EventEmitter {
  public readonly profileGuard: WorkspaceProfileGuard;
  public readonly markdownMemory: MarkdownMemoryEngine;
  public readonly deskMemory: DeskMemoryStore;
  public readonly orchBridge: OrchBridge;
  public readonly audioRouter: AudioRouter;
  public readonly headsetEndpoint: BrowserHeadsetAudioEndpoint;
  public readonly skydiveMode: SkydiveModeController;
  public readonly annotationEngine: SkydiveAnnotationEngine;
  public readonly humanOverride: HumanOverrideCoordinator;
  public readonly omnibox: MultimodalOmniboxRouter;
  public readonly visualStreamer: VisualContextStreamer;
  public readonly voiceHub: VoiceHubController;
  public readonly embodiedSink: EmbodiedActionSink;
  public readonly flightRecorder?: FlightRecorder;
  public readonly stageConsole?: StageConsoleServer;
  public readonly dryRun: boolean;
  private readonly voiceName: string;
  private readonly toolDefMap = new Map<string, MossToolDefinition>();
  private sinkAttachedToMemory = false;
  private started = false;
  private latestPendingReviewTaskId = '';
  private stageConsoleCommandListener?: (cmd: StageConsoleClientCommand) => void;

  constructor(opts: DualBrainOrchestratorOptions) {
    super();
    this.dryRun = opts.dryRun ?? false;
    this.voiceName = opts.voiceName ?? DEFAULT_MOSS_VOICE_NAME;

    this.profileGuard = new WorkspaceProfileGuard({
      profile: opts.profile,
      workspacePath: opts.workspacePath,
      demoWorkspacePath: opts.demoWorkspacePath,
      redactHomePath: opts.redactHomePath,
    });
    this.markdownMemory = new MarkdownMemoryEngine(this.profileGuard);
    this.deskMemory = new DeskMemoryStore({ dbPath: opts.deskDbPath ?? ':memory:' });

    this.headsetEndpoint =
      opts.headsetEndpoint ?? new BrowserHeadsetAudioEndpoint(opts.headsetOptions);
    this.audioRouter =
      opts.audioRouter ??
      new AudioRouter({
        initialMode:
          opts.audioMode ?? (opts.profile === 'stage-demo' ? 'stage-ptt' : 'embodied-farfield'),
        sources: { 'stage-headset': this.headsetEndpoint },
        sinks: { 'stage-headset': this.headsetEndpoint },
      });
    if (opts.audioRouter) {
      if (opts.headsetEndpoint !== undefined || !this.audioRouter.hasSource('stage-headset')) {
        this.audioRouter.setSource('stage-headset', this.headsetEndpoint);
      }
      if (opts.headsetEndpoint !== undefined) {
        this.audioRouter.setSink('stage-headset', this.headsetEndpoint);
      }
    }

    this.embodiedSink = opts.embodiedSink ?? new DryRunEmbodiedSink();
    this.flightRecorder = opts.flightRecorder;
    this.stageConsole = opts.stageConsole;
    this.stageConsole?.attachHeadsetUpgradeEndpoint(this.headsetEndpoint);
    this.skydiveMode =
      opts.skydiveModeController ??
      new SkydiveModeController({
        initialMode: opts.collaborationMode ?? 'execution',
      });
    this.annotationEngine = new SkydiveAnnotationEngine();
    this.stageConsole?.setCollaborationMode(this.skydiveMode.mode);

    for (const def of LUMA_MOSS_TOOLS) {
      this.toolDefMap.set(def.name, def);
    }

    if (typeof this.embodiedSink.attachMemoryTarget === 'function') {
      this.embodiedSink.attachMemoryTarget({
        ingestDeskObjects: (msg) => {
          this.deskMemory.ingestDeskObjects(msg);
          void this.visualStreamer?.ingestDeskObjects(msg);
          const payload = { items: msg.items, seq: msg.seq };
          this.flightRecorder?.record('telemetry', payload, {
            tsMs: msg.timestamp_ms || Date.now(),
            key: 'desk_objects',
          });
          this.stageConsole?.broadcast({
            kind: 'telemetry',
            key: 'desk_objects',
            ts_ms: msg.timestamp_ms || Date.now(),
            payload,
          });
        },
        ingestSceneState: (msg) => {
          this.deskMemory.ingestSceneState(msg);
        },
        ingestSkillEvent: (evt) => {
          this.deskMemory.ingestSkillEvent(evt);
          void this.visualStreamer?.ingestSkillEvent(evt);
          if (evt.kind === 'holding_object') {
            const payload = { holding_object: evt.holding, label: evt.label };
            this.flightRecorder?.record('telemetry', payload, {
              tsMs: evt.timestamp_ms || Date.now(),
              key: 'skill_event',
            });
            this.stageConsole?.broadcast({
              kind: 'telemetry',
              key: 'skill_event',
              ts_ms: evt.timestamp_ms || Date.now(),
              payload,
            });
          } else if (evt.kind === 'spotlight_point') {
            this.stageConsole?.broadcast({
              kind: 'telemetry',
              key: 'spotlight_point',
              ts_ms: evt.timestamp_ms || Date.now(),
              payload: { ...evt },
            });
          }
        },
        ingestArmState: (msg) => {
          const payload = {
            gripper_pose: msg.gripper_pose,
            lamp_pose: msg.lamp_pose,
            is_moving: msg.is_moving,
            light_percent: msg.light_percent,
          };
          this.flightRecorder?.record('telemetry', payload, {
            tsMs: msg.timestamp_ms || Date.now(),
            key: 'arm_state',
          });
          this.stageConsole?.broadcast({
            kind: 'telemetry',
            key: 'arm_state',
            ts_ms: msg.timestamp_ms || Date.now(),
            payload,
          });
        },
      });
      this.sinkAttachedToMemory = true;
    }

    const orchRoot = path.resolve(opts.orchWorkspaceRoot ?? this.profileGuard.rootDir);
    this.orchBridge = new OrchBridge({
      workspaceRoot: orchRoot,
      projectName: `luma-${opts.profile}`,
      ...opts.orchOptions,
    });

    const primaryProvider =
      opts.voiceProvider ??
      (opts.mossApiKey
        ? new MossLiveVoiceProvider({
            apiKey: opts.mossApiKey,
            endpoints: opts.mossEndpoints,
            voiceName: this.voiceName,
            audioRouter: this.audioRouter,
          })
        : new CascadedVoiceProvider());

    const fallbackProvider = opts.fallbackVoiceProvider ?? new CascadedVoiceProvider();

    this.voiceHub = new VoiceHubController({
      primary: primaryProvider,
      fallback: primaryProvider === fallbackProvider ? undefined : fallbackProvider,
      audioRouter: this.audioRouter,
    });

    this.visualStreamer = new VisualContextStreamer({
      ...opts.visualStreamOptions,
      isSessionReady: () => !this.dryRun && this.voiceHub.activeProvider.isConnected,
      captureFrame: (camera) => this.embodiedSink.snapCamera(camera),
      pushKeyframe: (kf) => {
        const safeSummary = this.profileGuard.redactText(kf.summary);
        this.voiceHub.injectImageJpeg(kf.base64Jpeg, safeSummary);
        this.emitDualEvent({
          type: 'skydive.visual_keyframe_pushed',
          reason: kf.reason,
          camera: kf.camera,
          summary: safeSummary,
          maxDisplacementMm: kf.maxDisplacementMm,
          objectCount: kf.objectCount,
          skillState: kf.skillState,
          jpegBytes: kf.jpegBytes,
          timestampMs: kf.timestampMs,
        });
      },
    });

    this.humanOverride = new HumanOverrideCoordinator({
      flushAudio: (reason) => {
        this.voiceHub.flushPlayback(reason);
      },
      releaseSpotlightLease: (reason) =>
        this.embodiedSink.expressState({
          gesture: 'lamp_set',
          light_pct: 0,
          reason,
        }),
      armHoverStop: (params) =>
        this.embodiedSink.runSkill('stop', {
          preserve_claw: params.preserve_claw,
          hold_current_pose: params.hold_current_pose,
          reason: params.reason,
        }),
      suspendOrch: async (reason) => {
        const running = await this.orchBridge.listTasks('in_progress').catch(() => []);
        await Promise.all(
          running.map((t) =>
            this.orchBridge
              .controlTask({ task_id: t.id, action: 'pause', message: reason })
              .catch(() => {}),
          ),
        );
      },
      revertToGuidance: (reason) => {
        this.skydiveMode.setMode('guidance', { source: 'override', reason });
        return this.skydiveMode.mode;
      },
      getCurrentMode: () => this.skydiveMode.mode,
    });

    this.omnibox = new MultimodalOmniboxRouter({
      sendUserText: (text) => {
        this.voiceHub.sendUserText(text);
      },
      setMode: (mode) => this.setCollaborationMode(mode, 'slash', 'omnibox_slash'),
      toggleMode: () => {
        const next: SkydiveCollaborationMode =
          this.skydiveMode.mode === 'guidance' ? 'execution' : 'guidance';
        return this.setCollaborationMode(next, 'slash', 'omnibox_slash');
      },
      clearAnnotations: (surface) =>
        this.annotationEngine.clear({ surface, reason: 'omnibox_slash' }),
      emergencyStop: () => {
        this.triggerHumanOverride('slash', 'omnibox_stop');
      },
      humanOverride: () => this.triggerHumanOverride('slash', 'omnibox_override'),
      resumeOverride: () => this.resumeHumanOverride('slash', 'omnibox_resume'),
      reviewTask: async ({ task_id, decision, feedback }) => {
        const resolvedId =
          !task_id || task_id === 'latest' || !task_id.startsWith('tsk_')
            ? this.latestPendingReviewTaskId || (task_id ?? '')
            : task_id;
        return this.orchBridge.reviewAction({
          task_id: resolvedId,
          decision,
          feedback,
        });
      },
      snapCamera: async (camera) => {
        const res = await this.embodiedSink.snapCamera(camera);
        if (res.base64Jpeg) {
          this.voiceHub.injectImageJpeg(
            res.base64Jpeg,
            `当前${camera === 'wrist' ? '腕眼' : '全局眼'}相机实时画面`,
          );
        }
        return res;
      },
      spotlightPoint: async (args) => {
        this.deskMemory.ingestSkillEvent({
          kind: 'spotlight_point',
          timestamp_ms: Date.now(),
          x_mm: args.x_mm,
          y_mm: args.y_mm,
          light_pct: args.light_pct,
          ttl_ms: args.ttl_ms,
        });
        return this.embodiedSink.spotlightPoint(args);
      },
      redactText: (text) => this.profileGuard.redactText(text),
    });

    this.registerTools();
    this.wireEvents();
  }

  private emitDualEvent(evt: DualBrainEvent): void {
    if (this.flightRecorder) {
      let kind: FlightEventKind = 'cue';
      if (evt.type.startsWith('voice.')) kind = 'voice';
      else if (evt.type.startsWith('orch.')) kind = 'orch';
      else if (
        evt.type === 'skydive.tool_blocked' ||
        evt.type === 'skydive.human_override' ||
        evt.type === 'skydive.human_override_resumed'
      ) {
        kind = 'safety';
      } else if (evt.type === 'embodied.tool_invoked') kind = 'tool_rpc';
      else if (evt.type === 'embodied.cue') kind = 'cue';
      this.flightRecorder.record(kind, evt as unknown as Record<string, unknown>);
    }
    if (this.stageConsole) {
      this.stageConsole.broadcast(evt);
    }
    this.emit('event', evt);
  }

  private registerTools(): void {
    // 1. Desk physical spatiotemporal memory query v2 (sync, read_only: true)
    this.voiceHub.registerToolHandler('query_desk_memory', (args) => {
      const query = String(args.query ?? '');
      const rawMode = typeof args.mode === 'string' ? args.mode : 'auto';
      const mode: DeskMemoryQueryMode = (
        ['auto', 'pose', 'trajectory', 'missing', 'daily_digest'].includes(rawMode)
          ? rawMode
          : 'auto'
      ) as DeskMemoryQueryMode;
      const sinceMs = typeof args.since_ms === 'number' ? args.since_ms : undefined;
      const res = this.deskMemory.queryDeskMemory(query, {
        nowMs: Date.now(),
        mode,
        sinceMs,
      });
      return {
        ok: true,
        ...res,
      };
    });

    // 2. Workspace Markdown note retrieval (sync, read_only: true)
    this.voiceHub.registerToolHandler('read_workspace_note', (args) => {
      const query = String(args.query ?? '');
      const hits = this.markdownMemory.readWorkspaceNote(query, { maxResults: 5 });
      return {
        ok: true,
        query,
        profile: this.profileGuard.profile,
        hits,
      };
    });

    // 3. Asynchronous ORCH dispatch (async_effect, non-blocking receipt + voice-named worker routing!)
    this.voiceHub.registerToolHandler('orch_dispatch', async (args) => {
      const title = String(args.title ?? '').trim() || '未命名后台任务';
      const description = String(args.description ?? '').trim() || title;
      const scope = typeof args.scope === 'string' ? args.scope : '';
      const agent = typeof args.agent === 'string' ? args.agent : undefined;
      const preferred_worker =
        typeof args.preferred_worker === 'string' ? args.preferred_worker : undefined;
      return this.orchBridge.dispatchTask({
        title,
        description,
        scope,
        agent,
        preferred_worker,
      });
    });

    // 3b. High-level voice Goal decomposition & DAG task chain (async_effect)
    this.voiceHub.registerToolHandler('orch_plan_goal', async (args) => {
      const goal_title = String(args.goal_title ?? '').trim();
      const goal_description =
        typeof args.goal_description === 'string' ? args.goal_description : undefined;
      const default_agent =
        typeof args.default_agent === 'string' ? args.default_agent : undefined;
      const rawSteps = Array.isArray(args.steps) ? args.steps : [];
      const steps = rawSteps.map((raw) => {
        const s = (raw ?? {}) as Record<string, unknown>;
        return {
          id: String(s.id ?? ''),
          title: String(s.title ?? ''),
          description: typeof s.description === 'string' ? s.description : undefined,
          scope: Array.isArray(s.scope)
            ? s.scope.map((item) => String(item))
            : String(s.scope ?? ''),
          depends_on: Array.isArray(s.depends_on)
            ? s.depends_on.map((dep) => String(dep))
            : undefined,
          agent: typeof s.agent === 'string' ? s.agent : undefined,
          preferred_worker:
            typeof s.preferred_worker === 'string' ? s.preferred_worker : undefined,
          priority: typeof s.priority === 'number' ? s.priority : undefined,
        };
      });
      return this.orchBridge.planGoal({
        goal_title,
        goal_description,
        default_agent,
        steps,
      });
    });

    // 3c. Structured git diff & per-file review inspector (async_query, read_only: true)
    this.voiceHub.registerToolHandler('orch_inspect_review', async (args) => {
      const task_id = typeof args.task_id === 'string' ? args.task_id : undefined;
      const file_path = typeof args.file_path === 'string' ? args.file_path : undefined;
      const max_hunk_chars =
        typeof args.max_hunk_chars === 'number' ? args.max_hunk_chars : undefined;
      return this.orchBridge.inspectReview(
        { task_id, file_path, max_hunk_chars },
        { redactText: (t) => this.profileGuard.redactText(t) },
      );
    });

    // 3d. Redacted development workspace context inspector (async_query, read_only: true, allowed in guidance mode)
    this.voiceHub.registerToolHandler('inspect_dev_status', async (args) => {
      const subpath = typeof args.subpath === 'string' ? args.subpath : undefined;
      return this.orchBridge.inspectDevStatus(this.profileGuard, { subpath });
    });

    // 4. Voice review gate (sync, read_only: false)
    this.voiceHub.registerToolHandler('orch_review_action', async (args) => {
      const rawId = String(args.task_id ?? '').trim();
      const task_id =
        !rawId || rawId === 'latest' || !rawId.startsWith('tsk_')
          ? this.latestPendingReviewTaskId || rawId
          : rawId;
      const decision = args.decision === 'reject' ? 'reject' : 'approve';
      const feedback = typeof args.feedback === 'string' ? args.feedback : undefined;
      return this.orchBridge.reviewAction({ task_id, decision, feedback });
    });

    // 4b. Mid-flight voice agent steering, mailbox messaging & pause/cancel/retry (sync, read_only: false)
    this.voiceHub.registerToolHandler('orch_control_task', async (args) => {
      const task_id = typeof args.task_id === 'string' ? args.task_id : undefined;
      const rawAction = String(args.action ?? '');
      const action = (
        ['steer', 'pause', 'cancel', 'retry'].includes(rawAction)
          ? rawAction
          : 'steer'
      ) as 'steer' | 'pause' | 'cancel' | 'retry';
      const message = typeof args.message === 'string' ? args.message : undefined;
      const feedback = typeof args.feedback === 'string' ? args.feedback : undefined;
      return this.orchBridge.controlTask({
        task_id,
        action,
        message,
        feedback,
      });
    });

    // 5..8. Pluggable Phase 2 embodied tools
    this.voiceHub.registerToolHandler('express_state', async (args) => {
      const gesture = String(args.gesture ?? 'look_at_speaker') as EmbodiedCue;
      const light_pct = typeof args.light_pct === 'number' ? args.light_pct : undefined;
      this.emitDualEvent({ type: 'embodied.tool_invoked', toolName: 'express_state', args, dryRun: this.dryRun });
      this.emitDualEvent({ type: 'embodied.cue', gesture, light_pct, reason: 'tool_call' });
      return this.embodiedSink.expressState({ gesture, light_pct, reason: 'tool_call' });
    });

    this.voiceHub.registerToolHandler('snap_camera', async (args) => {
      const camera = args.camera === 'wrist' ? 'wrist' : 'global';
      this.emitDualEvent({ type: 'embodied.tool_invoked', toolName: 'snap_camera', args, dryRun: this.dryRun });
      const res = await this.embodiedSink.snapCamera(camera);
      if (res.base64Jpeg) {
        this.voiceHub.injectImageJpeg(res.base64Jpeg, `当前${camera === 'wrist' ? '腕眼' : '全局眼'}相机实时画面`);
      }
      return { ok: true, camera, has_image: Boolean(res.base64Jpeg), message: res.message };
    });

    this.voiceHub.registerToolHandler('spotlight_point', async (args) => {
      const x_mm = Number(args.x_mm ?? 200);
      const y_mm = Number(args.y_mm ?? 0);
      const light_pct = Number(args.light_pct ?? 85);
      const ttl_ms = Number(args.ttl_ms ?? 8000);
      this.deskMemory.ingestSkillEvent({
        kind: 'spotlight_point',
        timestamp_ms: Date.now(),
        x_mm,
        y_mm,
        light_pct,
        ttl_ms,
      });
      this.emitDualEvent({ type: 'embodied.tool_invoked', toolName: 'spotlight_point', args, dryRun: this.dryRun });
      return this.embodiedSink.spotlightPoint({ x_mm, y_mm, light_pct, ttl_ms });
    });

    this.voiceHub.registerToolHandler('run_skill', async (args) => {
      const skill = String(args.skill ?? 'home') as 'tidy_desk' | 'reading_assist' | 'home' | 'stop';
      this.emitDualEvent({ type: 'embodied.tool_invoked', toolName: 'run_skill', args, dryRun: this.dryRun });
      return this.embodiedSink.runSkill(skill);
    });

    this.voiceHub.registerToolHandler('set_collaboration_mode', (args) => {
      const requested = args.mode === 'guidance' ? 'guidance' : 'execution';
      const reason = typeof args.reason === 'string' ? args.reason : 'voice_tool_call';
      const change = this.setCollaborationMode(requested, 'tool', reason);
      return {
        ok: true,
        mode: change.mode,
        previous_mode: change.previousMode,
        changed: change.changed,
        message:
          change.mode === 'guidance'
            ? '已切换至 Skydive 指点引导模式 (guidance)：仅打聚光灯/画面标注/只读查询，不越权抓物或改文件。'
            : '已切换至 Skydive 主动执行模式 (execution)：已授权机械臂技能执行与后台 ORCH 开发派单。',
      };
    });

    this.voiceHub.registerToolHandler('annotate_view', (args) => {
      this.emitDualEvent({
        type: 'embodied.tool_invoked',
        toolName: 'annotate_view',
        args,
        dryRun: this.dryRun,
      });
      const outcome = this.annotationEngine.applyToolCall(args, {
        redactFn: (s) => this.profileGuard.redactText(s),
      });
      if (outcome.action === 'cleared') {
        return {
          ok: true,
          action: 'cleared',
          surface: outcome.surface ?? 'all',
          cleared_count: outcome.clearedCount,
          active_count: outcome.activeCount,
        };
      }
      return {
        ok: true,
        action: 'upserted',
        annotation: outcome.annotation,
        active_count: outcome.activeCount,
      };
    });

    this.voiceHub.registerToolHandler('human_override', (args) => {
      const action = args.action === 'resume' ? 'resume' : 'trigger';
      const reason = typeof args.reason === 'string' ? args.reason : undefined;
      if (action === 'resume') {
        return this.resumeHumanOverride('tool', reason);
      }
      return this.triggerHumanOverride('tool', reason);
    });

    this.voiceHub.setToolGuard((call) => {
      const decision = this.skydiveMode.evaluateToolCall(
        call.name,
        call.args,
        this.toolDefMap.get(call.name),
      );
      if (!decision.allowed) {
        this.emitDualEvent({
          type: 'skydive.tool_blocked',
          mode: decision.mode,
          toolName: call.name,
          args: call.args,
          reason: decision.reason ?? 'Blocked in guidance mode',
          timestampMs: Date.now(),
        });
        return {
          allowed: false,
          rejection: decision.rejectionPayload,
          reason: decision.reason,
        };
      }
      return { allowed: true };
    });
  }

  public setCollaborationMode(
    mode: SkydiveCollaborationMode,
    source: SkydiveModeChangeSource = 'ui',
    reason?: string,
  ) {
    if (mode === 'execution' && this.humanOverride.isActive) {
      this.humanOverride.resume({
        source: 'mode_execution',
        reason: reason ?? `switch_to_execution:${source}`,
      });
    }
    return this.skydiveMode.setMode(mode, { source, reason });
  }

  public triggerHumanOverride(
    source: HumanOverrideSource = 'esc_hotkey',
    reason?: string,
  ): HumanOverrideTriggerResult {
    return this.humanOverride.trigger({ source, reason });
  }

  public resumeHumanOverride(
    source: HumanOverrideSource | 'mode_execution' = 'ui_button',
    reason?: string,
  ): HumanOverrideResumeResult {
    return this.humanOverride.resume({ source, reason });
  }

  public async submitOmnibox(rawInput: unknown): Promise<OmniboxExecutionResult> {
    const res = await this.omnibox.submit(rawInput);
    if (res.kind !== 'empty') {
      const safeRaw =
        typeof rawInput === 'string'
          ? this.profileGuard.redactText(rawInput.trim())
          : '';
      this.emitDualEvent({
        type: 'omnibox.submitted',
        kind: res.kind,
        text: safeRaw,
        command: res.command,
        status: res.ok ? 'ok' : 'rejected',
        detail: this.profileGuard.redactText(res.detail),
        timestampMs: Date.now(),
      });
    }
    return res;
  }

  private wireEvents(): void {
    this.skydiveMode.on('mode_changed', (rec) => {
      this.emitDualEvent({
        type: 'skydive.mode_changed',
        mode: rec.mode,
        previousMode: rec.previousMode,
        source: rec.source,
        reason: rec.reason,
        timestampMs: rec.timestampMs,
      });
    });

    this.annotationEngine.on('upserted', (evt) => {
      this.emitDualEvent({
        type: 'skydive.annotation_upserted',
        annotation: evt.annotation,
        activeCount: evt.activeCount,
        timestampMs: evt.timestampMs,
      });
    });

    this.annotationEngine.on('cleared', (evt) => {
      this.emitDualEvent({
        type: 'skydive.annotations_cleared',
        surface: evt.surface,
        clearedCount: evt.clearedCount,
        reason: evt.reason,
        timestampMs: evt.timestampMs,
      });
    });

    this.humanOverride.on('triggered', (res: HumanOverrideTriggerResult) => {
      this.emitDualEvent({
        type: 'skydive.human_override',
        active: res.active,
        idempotent: res.idempotent,
        source: res.source,
        reason: res.reason,
        actionsExecuted: [...res.actionsExecuted],
        elapsedMs: res.elapsedMs,
        preserveClaw: res.preserveClaw,
        mode: res.mode,
        timestampMs: res.timestampMs,
      });
    });

    this.humanOverride.on('resumed', (res: HumanOverrideResumeResult) => {
      this.emitDualEvent({
        type: 'skydive.human_override_resumed',
        source: res.source,
        reason: res.reason,
        mode: res.mode,
        timestampMs: res.timestampMs,
      });
    });

    if (this.stageConsole) {
      this.stageConsoleCommandListener = (cmd: StageConsoleClientCommand) => {
        if (
          cmd.type === 'skydive.set_mode' &&
          (cmd.mode === 'guidance' || cmd.mode === 'execution')
        ) {
          this.setCollaborationMode(
            cmd.mode,
            'ui',
            typeof cmd.reason === 'string' ? cmd.reason : 'stage_console_ws',
          );
        } else if (cmd.type === 'skydive.clear_annotations') {
          const surface =
            cmd.surface === 'desk' || cmd.surface === 'code' ? cmd.surface : undefined;
          this.annotationEngine.clear({
            surface,
            reason: typeof cmd.reason === 'string' ? cmd.reason : 'stage_console_ws',
          });
        } else if (cmd.type === 'omnibox.text_input' && typeof cmd.text === 'string') {
          void this.submitOmnibox(cmd.text);
        } else if (cmd.type === 'omnibox.slash_command' && typeof cmd.raw === 'string') {
          void this.submitOmnibox(cmd.raw);
        } else if (cmd.type === 'human_override') {
          const src: HumanOverrideSource =
            cmd.source === 'ui_button' ? 'ui_button' : 'esc_hotkey';
          this.triggerHumanOverride(
            src,
            typeof cmd.reason === 'string' ? cmd.reason : undefined,
          );
        } else if (cmd.type === 'skydive.resume_override') {
          this.resumeHumanOverride(
            'ui_button',
            typeof cmd.reason === 'string' ? cmd.reason : undefined,
          );
        } else if (
          cmd.type === 'voice.set_audio_mode' &&
          (cmd.mode === 'embodied-farfield' ||
            cmd.mode === 'stage-ptt' ||
            cmd.mode === 'stage-headset')
        ) {
          this.voiceHub.switchAudioMode(cmd.mode);
        } else if (cmd.type === 'headset.set_mute' && typeof cmd.muted === 'boolean') {
          this.headsetEndpoint.setMuted(cmd.muted);
        }
      };
      this.stageConsole.on('client_command', this.stageConsoleCommandListener);
    }

    this.voiceHub.on('ready', (info: VoiceSessionInfo) => {
      this.emitDualEvent({
        type: 'voice.session_ready',
        provider: info.provider,
        modelId: info.modelId,
        sessionId: info.sessionId,
        handshakeMs: info.handshakeMs,
      });
    });

    this.voiceHub.on('transcript', (evt) => {
      if (evt.role === 'user') {
        const overrideApplied = this.humanOverride.tryApplyVoiceCommand(evt.text);
        if (!overrideApplied) {
          const modeSwitch = this.skydiveMode.tryApplyVoiceSwitch(evt.text);
          if (modeSwitch?.mode === 'execution' && this.humanOverride.isActive) {
            this.humanOverride.resume({
              source: 'voice',
              reason: `voice_switch_execution:${evt.text.slice(0, 48)}`,
            });
          }
        }
      }
      this.emitDualEvent({
        type: 'voice.transcript',
        role: evt.role,
        text: this.profileGuard.redactText(evt.text),
      });
    });

    this.voiceHub.on('barge_in', (evt) => {
      this.emitDualEvent({
        type: 'voice.barge_in',
        runId: evt.runId,
        turnId: evt.turnId,
        playedAudioMs: evt.playedAudioMs,
      });
    });

    this.voiceHub.on('audio_mode_changed', (mode: AudioSourceMode) => {
      this.emitDualEvent({
        type: 'voice.audio_mode_changed',
        mode,
      });
    });

    this.voiceHub.on('latency_metrics', (update) => {
      this.emitDualEvent({
        type: 'voice.latency_metrics',
        metricUpdated: update.metricUpdated,
        sampleMs: update.sampleMs,
        label: update.label,
        slowTurn: update.slowTurn,
        snapshot: update.snapshot,
      });
    });

    this.orchBridge.on('task:status', (evt: OrchBridgeTaskEvent) => {
      const mappedStatus =
        evt.status === 'retrying' || evt.status === 'cancelled'
          ? 'failed'
          : evt.status === 'todo' && evt.feedback
            ? 'rejected'
            : evt.status;

      this.emitDualEvent({
        type: 'orch.task_status',
        taskId: evt.taskId,
        title: evt.title,
        status: mappedStatus,
        scope: evt.scope.join(', '),
        cue: evt.cue,
        spokenSummary: evt.spokenSummary ? this.profileGuard.redactText(evt.spokenSummary) : undefined,
      });

      if (evt.cue) {
        void this.embodiedSink.expressState({
          gesture: evt.cue,
          reason: `orch:${evt.taskId}:${evt.status}`,
        });
        this.emitDualEvent({
          type: 'embodied.cue',
          gesture: evt.cue,
          reason: `orch:${evt.taskId}:${evt.status}`,
        });
      }

      if (evt.status === 'done') {
        this.deskMemory.recordOrchTaskCompleted({
          taskId: evt.taskId,
          title: this.profileGuard.redactText(evt.title),
          timestampMs: Date.now(),
        });
      }

      if (evt.status === 'review') {
        this.latestPendingReviewTaskId = evt.taskId;
        if (evt.spokenSummary) {
          this.voiceHub.injectSystemNotification(this.profileGuard.redactText(evt.spokenSummary));
        }
      } else if (
        (evt.status === 'done' || evt.status === 'todo' || evt.status === 'cancelled') &&
        this.latestPendingReviewTaskId === evt.taskId
      ) {
        this.latestPendingReviewTaskId = '';
      }
    });
  }

  public async start(): Promise<{ l1Bytes: number; sessionInfo?: VoiceSessionInfo }> {
    if (this.started) {
      return { l1Bytes: Buffer.byteLength(this.markdownMemory.extractL1Summary(5120), 'utf8') };
    }
    this.started = true;

    await this.orchBridge.init();
    const l1Summary = this.markdownMemory.extractL1Summary(5120);
    const l1Bytes = Buffer.byteLength(l1Summary, 'utf8');

    if (this.dryRun) {
      return { l1Bytes };
    }

    const toolRoutingGuide = [
      '【具身与双脑工具调用准则】',
      '1. 当用户询问桌面物品（如橙色瓶子、水瓶、蓝色瓶子、书）在哪里、刚才从哪移到了哪、桌面上少了什么，或今日活动日报（整理次数、伴读时长、ORCH完成任务数）时：调用 query_desk_memory；若用户要求用灯光/聚光灯指出物品位置，在查询坐标(x_mm,y_mm)后立即调用 spotlight_point 移动灯头指向该坐标。',
      '2. 当用户要求在后台派发/创建任务、桌面安全巡检、安全检查、整理文档或后台执行任务时：必须立即调用 orch_dispatch(title, description, scope) 派单（若用户未指定 scope，默认填 "00_工作台/**"），严禁回答“暂时开不了”。',
      '3. 当后台任务处于待审(review)状态，且用户口头表示“确认通过”、“同意归档”、“没问题放行”或“驳回修改”时：必须立即调用 orch_review_action(task_id, decision) 完成终审（若不确定 task_id 可传最新待审任务号或 "latest"）。',
      '4. 当用户要求开灯、关灯、点头、休眠归位或停下时：调用 express_state 或 run_skill。',
    ].join('\n');

    const sessionInfo = await this.voiceHub.connect({
      persona: {
        name: '露玛',
        aliases: ['Luma', '露玛助手'],
        prompt: '你是桌面具身智能工作搭档露玛，说话简洁自然、零鸡汤，像清醒的工程搭档。',
      },
      instructions: `${toolRoutingGuide}\n\n${l1Summary}`,
      tools: LUMA_MOSS_TOOLS,
      voiceName: this.voiceName,
      replyLanguage: 'zh',
      timeZone: 'Asia/Shanghai',
      idleTimeoutS: 180,
    });

    return { l1Bytes, sessionInfo };
  }

  public async stop(): Promise<void> {
    if (!this.started) return;
    this.started = false;
    if (this.stageConsole && this.stageConsoleCommandListener) {
      this.stageConsole.off('client_command', this.stageConsoleCommandListener);
      this.stageConsoleCommandListener = undefined;
    }
    if (this.sinkAttachedToMemory && typeof this.embodiedSink.detach === 'function') {
      this.embodiedSink.detach();
      this.sinkAttachedToMemory = false;
    }
    await this.headsetEndpoint.close().catch(() => {});
    await this.voiceHub.disconnect().catch(() => {});
    await this.orchBridge.dispose();
    this.deskMemory.close();
    this.removeAllListeners();
  }
}
