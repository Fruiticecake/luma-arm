import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import type { DualBrainEvent } from '@luma/contracts';
import {
  decodeFlightArchiveZst,
  FlightRecorder,
} from '@luma/flight-recorder';
import { MockWorkerExecutor } from '@luma/orch-bridge';
import {
  CascadedVoiceProvider,
  SimAudioHarness,
  type CascadedToolCallSpec,
} from '@luma/voice-hub';
import {
  DryRunEmbodiedSink,
  DualBrainOrchestrator,
  type EmbodiedActionSink,
} from './dual-brain-orchestrator.js';

export interface RehearsalStepTiming {
  stepId: string;
  label: string;
  durationMs: number;
  passed: boolean;
  error?: string;
}

export interface RehearsalActScorecard {
  actNumber: 1 | 2 | 3 | 4 | 5;
  actId: string;
  title: string;
  virtualWindowLabel: string;
  status: 'passed' | 'failed';
  maxPoints: number;
  pointsEarned: number;
  latencyPenaltyPoints: number;
  elapsedMs: number;
  softBudgetMs: number;
  hardTimeoutMs: number;
  steps: RehearsalStepTiming[];
  failedStep?: string;
  bottleneckStep?: string;
  bottleneckDurationMs: number;
  diagnostic?: string;
}

export type RehearsalGrade = 'S' | 'A' | 'B' | 'C' | 'F';

export interface StageRehearsalReport {
  rehearsalId: string;
  scenarioName: string;
  startedAtIso: string;
  finishedAtIso: string;
  silentNightActive: boolean;
  allActsPassed: boolean;
  totalScore: number;
  maxScore: number;
  grade: RehearsalGrade;
  totalElapsedMs: number;
  scriptTargetDurationSec: 300;
  acts: RehearsalActScorecard[];
  failedActs: Array<{
    actNumber: number;
    actId: string;
    title: string;
    failedStep: string;
    bottleneckStep: string;
    bottleneckDurationMs: number;
    diagnostic: string;
  }>;
  archiveExported: boolean;
  archivePath?: string;
  archiveBytes?: number;
  archiveEventCount?: number;
}

export interface ActExecutionContext {
  orchestrator: DualBrainOrchestrator;
  voiceProvider: CascadedVoiceProvider;
  audioHarness: SimAudioHarness;
  flightRecorder: FlightRecorder;
  embodiedSink: EmbodiedActionSink;
  events: DualBrainEvent[];
  invokeVoiceTurn: (
    userUtterance: string,
    scriptedReply: {
      text: string;
      toolCalls?: CascadedToolCallSpec[];
      speechDurationMs?: number;
    },
  ) => Promise<void>;
  runStep: <T>(stepId: string, label: string, fn: () => Promise<T> | T) => Promise<T>;
  recordStageTimestampEvent: (
    virtualSec: number,
    kind: 'telemetry' | 'voice' | 'cue' | 'tool_rpc' | 'orch' | 'safety',
    payload: Record<string, unknown>,
  ) => void;
}

export interface RehearsalActDefinition {
  actNumber: 1 | 2 | 3 | 4 | 5;
  actId: string;
  title: string;
  virtualStartSec: number;
  virtualEndSec: number;
  maxPoints: number;
  softBudgetMs: number;
  hardTimeoutMs: number;
  execute: (ctx: ActExecutionContext) => Promise<void>;
}

export interface StageRehearsalDirectorOptions {
  /** Workspace path for demo rehearsal; when omitted, creates and cleans up an isolated temp demo workspace. */
  demoWorkspacePath?: string;
  /** Output path for the fallback `.lumarec.zst` blackbox archive (written automatically when all acts pass). */
  outputZstPath?: string;
  /** Optional output directory (writes `rehearsal-fallback.lumarec.zst`, `rehearsal-report.json`, `rehearsal-report.md`). */
  outputDir?: string;
  /** Export `.lumarec.zst` even if an act fails (default: false — only promote all-green fallback archives). */
  exportArchiveOnFailure?: boolean;
  /** Simulated ORCH coding worker delay in ms (default: 60ms). */
  mockWorkerDelayMs?: number;
  /** Optional custom embodied sink override (defaults to hardware-free DryRunEmbodiedSink). */
  embodiedSink?: EmbodiedActionSink;
  /** Optional per-act overrides or fault injectors for testing scorer diagnostics. */
  actOverrides?: Partial<
    Record<
      1 | 2 | 3 | 4 | 5,
      {
        softBudgetMs?: number;
        hardTimeoutMs?: number;
        beforeExecute?: (ctx: ActExecutionContext) => Promise<void> | void;
        afterExecute?: (ctx: ActExecutionContext) => Promise<void> | void;
      }
    >
  >;
}

function computeGrade(score: number, allPassed: boolean): RehearsalGrade {
  if (allPassed && score >= 95) return 'S';
  if (score >= 85) return 'A';
  if (score >= 70) return 'B';
  if (score >= 60) return 'C';
  return 'F';
}

async function withHardTimeout<T>(
  promise: Promise<T>,
  timeoutMs: number,
  timeoutLabel: string,
): Promise<T> {
  let timer: NodeJS.Timeout | undefined;
  try {
    return await Promise.race([
      promise,
      new Promise<T>((_, reject) => {
        timer = setTimeout(
          () => reject(new Error(`Timeout after ${timeoutMs}ms in ${timeoutLabel}`)),
          timeoutMs,
        );
      }),
    ]);
  } finally {
    if (timer) clearTimeout(timer);
  }
}

function ensureDemoWorkspaceSeeded(dir: string): void {
  fs.mkdirSync(path.join(dir, 'docs'), { recursive: true });
  const readmePath = path.join(dir, 'README.md');
  if (!fs.existsSync(readmePath)) {
    fs.writeFileSync(
      readmePath,
      '# Luma 01-16 Stage Rehearsal Demo Workspace\n\n- AEC3 double-talk verified\n- Skydive dual-mode guidance & execution ready\n',
      'utf8',
    );
  }
  const notePath = path.join(dir, 'docs', 'stage-notes.md');
  if (!fs.existsSync(notePath)) {
    fs.writeFileSync(
      notePath,
      '# 01-16 聚会舞台演示备忘\n\n今日重点展示：Skydive 指点聚光灯、自主桌面整理、语音指挥 Antigravity 改代码与 Esc 瞬时人工接管。\n',
      'utf8',
    );
  }
}

/**
 * Built-in 300-second (5-minute) 5-Act 01-16 Meetup Stage Rehearsal Script.
 */
export function buildDefaultFiveActScript(): RehearsalActDefinition[] {
  return [
    {
      actNumber: 1,
      actId: 'act1_wake_skydive_guidance',
      title: '第一幕：唤醒与 Skydive 指点圈选聚光灯',
      virtualStartSec: 0,
      virtualEndSec: 60,
      maxPoints: 20,
      softBudgetMs: 2500,
      hardTimeoutMs: 8000,
      execute: async (ctx) => {
        await ctx.runStep('seed_desk_perception', '注入数字孪生初始桌面水瓶坐标', () => {
          ctx.orchestrator.deskMemory.ingestDeskObjects({
            timestamp_ms: Date.now(),
            seq: 1,
            camera_id: 0,
            items: [
              {
                label: 'orange_bottle',
                u_norm: 0.56,
                v_norm: 0.48,
                confidence: 0.97,
                x_mm: 220,
                y_mm: -35,
              },
              {
                label: 'blue_bottle',
                u_norm: 0.42,
                v_norm: 0.52,
                confidence: 0.95,
                x_mm: 195,
                y_mm: 45,
              },
            ],
          });
          ctx.recordStageTimestampEvent(5, 'telemetry', {
            act: 1,
            desk_objects: ['orange_bottle@(220,-35)', 'blue_bottle@(195,45)'],
          });
        });

        await ctx.runStep('verify_initial_guidance_mode', '确认初始处于 Skydive 指点引导模式', () => {
          ctx.orchestrator.setCollaborationMode('guidance', 'ui', 'act1_init');
          if (ctx.orchestrator.skydiveMode.mode !== 'guidance') {
            throw new Error('Expected initial mode to be guidance');
          }
        });

        await ctx.runStep(
          'guidance_pointer_and_ar_annotation',
          '模拟语音唤醒查询水瓶位置、叠加 AR 圆圈箭头并打聚光灯',
          async () => {
            await ctx.invokeVoiceTurn('露玛，帮我找一下橙色水瓶在哪，先指给我看别乱动', {
              text: '橙色水瓶在桌面右前方 (220, -35) 毫米处，已为您用聚光灯和画面圆圈标出。',
              speechDurationMs: 140,
              toolCalls: [
                {
                  callId: 'act1_query_mem',
                  name: 'query_desk_memory',
                  args: { query: '橙色水瓶' },
                },
                {
                  callId: 'act1_annotate',
                  name: 'annotate_view',
                  args: {
                    shape: 'circle',
                    surface: 'desk',
                    x_mm: 220,
                    y_mm: -35,
                    label: '橙色水瓶',
                    color: 'accent',
                  },
                },
                {
                  callId: 'act1_spotlight',
                  name: 'spotlight_point',
                  args: { x_mm: 220, y_mm: -35, light_pct: 85, ttl_ms: 8000 },
                },
              ],
            });

            if (ctx.orchestrator.annotationEngine.listActive().length < 1) {
              throw new Error('AR annotation was not created in Act 1');
            }
            ctx.recordStageTimestampEvent(35, 'cue', {
              act: 1,
              spotlight_mm: [220, -35],
              active_annotations: ctx.orchestrator.annotationEngine.listActive().length,
            });
          },
        );

        await ctx.runStep(
          'verify_guidance_blocks_mutation',
          '验证指点模式硬拦截越权抓放技能 tidy_desk',
          async () => {
            const beforeBlocked = ctx.events.filter(
              (e) => e.type === 'skydive.tool_blocked',
            ).length;
            await ctx.invokeVoiceTurn('试探指点模式拦截', {
              text: '当前处于指点模式，暂不执行物理抓取。',
              speechDurationMs: 80,
              toolCalls: [
                {
                  callId: 'act1_blocked_tidy',
                  name: 'run_skill',
                  args: { skill: 'tidy_desk' },
                },
              ],
            });
            const afterBlocked = ctx.events.filter(
              (e) => e.type === 'skydive.tool_blocked',
            ).length;
            if (afterBlocked <= beforeBlocked) {
              throw new Error('Guidance mode failed to block mutating run_skill(tidy_desk)');
            }
          },
        );
      },
    },
    {
      actNumber: 2,
      actId: 'act2_execution_tidy_desk',
      title: '第二幕：切执行模式自主整理桌面',
      virtualStartSec: 60,
      virtualEndSec: 120,
      maxPoints: 20,
      softBudgetMs: 2500,
      hardTimeoutMs: 8000,
      execute: async (ctx) => {
        await ctx.runStep(
          'switch_to_execution_mode',
          '语音授权切换至 Skydive 主动执行模式',
          async () => {
            await ctx.invokeVoiceTurn('切换到执行模式，把桌面水瓶整理归槽', {
              text: '已切换到主动执行模式，正在抽帧确认桌面并启动自主整理。',
              speechDurationMs: 140,
              toolCalls: [
                {
                  callId: 'act2_mode_exec',
                  name: 'set_collaboration_mode',
                  args: { mode: 'execution', reason: 'stage_act2_authorize' },
                },
                {
                  callId: 'act2_snap',
                  name: 'snap_camera',
                  args: { camera: 'global' },
                },
                {
                  callId: 'act2_tidy',
                  name: 'run_skill',
                  args: { skill: 'tidy_desk' },
                },
              ],
            });

            if (ctx.orchestrator.skydiveMode.mode !== 'execution') {
              throw new Error('Collaboration mode did not transition to execution');
            }
          },
        );

        await ctx.runStep(
          'verify_tidy_skill_and_slot_update',
          '校验 tidy_desk 技能触发与收纳槽位置更新',
          () => {
            const tidyInvoked = ctx.events.some(
              (e) =>
                e.type === 'embodied.tool_invoked' &&
                e.toolName === 'run_skill' &&
                e.args.skill === 'tidy_desk',
            );
            if (!tidyInvoked) {
              throw new Error('tidy_desk tool invocation event was not recorded');
            }

            ctx.orchestrator.deskMemory.ingestDeskObjects({
              timestamp_ms: Date.now() + 1000,
              seq: 2,
              camera_id: 0,
              items: [
                {
                  label: 'orange_bottle',
                  u_norm: 0.72,
                  v_norm: 0.28,
                  confidence: 0.98,
                  x_mm: 180,
                  y_mm: -120,
                },
              ],
            });
            ctx.orchestrator.deskMemory.ingestSkillEvent({
              kind: 'tidy_desk',
              timestamp_ms: Date.now() + 1000,
              items_moved: 1,
              status: 'completed',
              detail: 'orange_bottle placed into slot_A',
            });
            ctx.recordStageTimestampEvent(105, 'telemetry', {
              act: 2,
              skill: 'tidy_desk',
              status: 'succeeded',
              orange_bottle_slot_mm: [180, -120],
            });
          },
        );
      },
    },
    {
      actNumber: 3,
      actId: 'act3_orch_code_and_voice_review',
      title: '第三幕：语音派发 Antigravity/Claude 改代码并语音审阅',
      virtualStartSec: 120,
      virtualEndSec: 200,
      maxPoints: 20,
      softBudgetMs: 3500,
      hardTimeoutMs: 10000,
      execute: async (ctx) => {
        let dispatchedTaskId = '';

        await ctx.runStep(
          'voice_orch_dispatch_and_foreground_status',
          '语音点名派发后台开发任务并并行透视工作区上下文',
          async () => {
            await ctx.invokeVoiceTurn('让 Antigravity 帮我更新舞台彩排配置说明，顺便看下当前开发状态', {
              text: '好的，已向后台开发代理派发文档更新任务，当前工作区状态正常。',
              speechDurationMs: 140,
              toolCalls: [
                {
                  callId: 'act3_dispatch',
                  name: 'orch_dispatch',
                  args: {
                    title: '更新舞台彩排参数摘要',
                    description: '补充 01-16 五幕延时基线说明',
                    scope: 'docs/**',
                    agent: 'antigravity',
                  },
                },
                {
                  callId: 'act3_dev_status',
                  name: 'inspect_dev_status',
                  args: {},
                },
              ],
            });

            const tasks = await ctx.orchestrator.orchBridge.listTasks();
            if (tasks.length === 0) {
              throw new Error('ORCH task was not created during Act 3 dispatch');
            }
            dispatchedTaskId = tasks[0]!.id;
          },
        );

        await ctx.runStep(
          'await_review_double_nod_gate',
          '等待后台代理完成修改并触发 double_nod 待审门禁',
          async () => {
            const deadline = Date.now() + 6000;
            while (Date.now() < deadline) {
              const t = await ctx.orchestrator.orchBridge.getTask(dispatchedTaskId);
              if (t.status === 'review') break;
              await new Promise((r) => setTimeout(r, 35));
            }
            const pending = await ctx.orchestrator.orchBridge.getTask(dispatchedTaskId);
            if (pending.status !== 'review') {
              throw new Error(
                `Expected task ${dispatchedTaskId} to pause at review gate, got ${pending.status}`,
              );
            }
          },
        );

        await ctx.runStep(
          'voice_diff_inspect_and_approve',
          '语音调用 orch_inspect_review 审阅改动并口头 approve 放行',
          async () => {
            await ctx.invokeVoiceTurn('具体改了哪个文件？没问题就确认通过', {
              text: '本次修改了 docs/rehearsal-summary.md，测试通过，已为您确认放行。',
              speechDurationMs: 120,
              toolCalls: [
                {
                  callId: 'act3_inspect_diff',
                  name: 'orch_inspect_review',
                  args: { task_id: dispatchedTaskId },
                },
                {
                  callId: 'act3_approve',
                  name: 'orch_review_action',
                  args: { task_id: dispatchedTaskId, decision: 'approve' },
                },
              ],
            });

            const approved = await ctx.orchestrator.orchBridge.getTask(dispatchedTaskId);
            if (approved.status !== 'done') {
              throw new Error(
                `Expected task ${dispatchedTaskId} to reach done after approval, got ${approved.status}`,
              );
            }
            ctx.recordStageTimestampEvent(185, 'orch', {
              act: 3,
              taskId: dispatchedTaskId,
              finalStatus: 'done',
            });
          },
        );
      },
    },
    {
      actNumber: 4,
      actId: 'act4_barge_in_and_esc_override',
      title: '第四幕：双讲打断与 Esc 瞬时人工接管',
      virtualStartSec: 200,
      virtualEndSec: 250,
      maxPoints: 20,
      softBudgetMs: 1500,
      hardTimeoutMs: 6000,
      execute: async (ctx) => {
        await ctx.runStep(
          'deterministic_double_talk_barge_in',
          '驱动 SilentNullAudioSink 播报并在双讲插话时瞬时清空下行队列',
          () => {
            ctx.audioHarness.router.enqueueDownlinkChunk(
              {
                runId: 'act4_tts',
                turnId: 'turn_long',
                chunkId: 'c_1',
                durationMs: 200,
                sampleRate: 24000,
              },
              new Uint8Array(9600),
            );
            ctx.audioHarness.router.enqueueDownlinkChunk(
              {
                runId: 'act4_tts',
                turnId: 'turn_long',
                chunkId: 'c_2',
                durationMs: 200,
                sampleRate: 24000,
              },
              new Uint8Array(9600),
            );

            // Advance 100ms (halfway through c_1), then inject user barge-in flush
            ctx.audioHarness.advanceMs(100);
            const readPendingCount = () => ctx.audioHarness.sink.pendingChunkCount;
            if (readPendingCount() !== 2) {
              throw new Error('Expected 2 downlink chunks queued prior to barge-in');
            }

            const bargeEvt = ctx.orchestrator.voiceHub.flushPlayback('barge_in');
            if (!bargeEvt || readPendingCount() !== 0) {
              throw new Error('Barge-in failed to flush SilentNullAudioSink pending chunks');
            }
          },
        );

        await ctx.runStep(
          'esc_anti_fight_human_override',
          '触发 Esc 零抢夺瞬时人工接管并断言 < 20ms 响应与回退指点模式',
          () => {
            const overrideRes = ctx.orchestrator.triggerHumanOverride(
              'esc_hotkey',
              'stage_act4_esc_takeover',
            );
            if (!overrideRes.ok) {
              throw new Error('triggerHumanOverride returned ok=false');
            }
            if (overrideRes.elapsedMs > 20) {
              throw new Error(
                `Human override exceeded 20ms SLA: ${overrideRes.elapsedMs.toFixed(2)}ms`,
              );
            }
            if (ctx.orchestrator.skydiveMode.mode !== 'guidance') {
              throw new Error('Human override did not revert collaboration mode to guidance');
            }
            ctx.recordStageTimestampEvent(235, 'safety', {
              act: 4,
              event: 'human_override',
              elapsed_ms: overrideRes.elapsedMs,
              reverted_mode: ctx.orchestrator.skydiveMode.mode,
            });
          },
        );
      },
    },
    {
      actNumber: 5,
      actId: 'act5_memory_qa_and_curtain_call',
      title: '第五幕：桌面记忆问答与归位谢幕',
      virtualStartSec: 250,
      virtualEndSec: 300,
      maxPoints: 20,
      softBudgetMs: 2500,
      hardTimeoutMs: 8000,
      execute: async (ctx) => {
        await ctx.runStep(
          'spatial_and_markdown_memory_qa',
          '语音回顾桌面整理记忆与舞台笔记摘要',
          async () => {
            await ctx.invokeVoiceTurn('露玛，刚才橙色水瓶放到哪了？今天舞台备忘写了什么？', {
              text: '橙色水瓶已整理到 (180, -120) 毫米收纳区，舞台备忘全部五幕均已就绪。',
              speechDurationMs: 140,
              toolCalls: [
                {
                  callId: 'act5_desk_qa',
                  name: 'query_desk_memory',
                  args: { query: '橙色水瓶' },
                },
                {
                  callId: 'act5_note_qa',
                  name: 'read_workspace_note',
                  args: { query: '舞台演示备忘' },
                },
              ],
            });
          },
        );

        await ctx.runStep(
          'curtain_call_home_and_sleep_park',
          '恢复执行授权、归位机械臂并熄灯休眠谢幕',
          async () => {
            ctx.orchestrator.setCollaborationMode('execution', 'ui', 'act5_curtain_call');
            await ctx.invokeVoiceTurn('辛苦啦，归位关灯休息吧', {
              text: '收到，机械臂已安全归位，台灯已调暗休眠，01-16 聚会舞台见！',
              speechDurationMs: 120,
              toolCalls: [
                {
                  callId: 'act5_home',
                  name: 'run_skill',
                  args: { skill: 'home' },
                },
                {
                  callId: 'act5_sleep_park',
                  name: 'express_state',
                  args: { gesture: 'sleep_park', light_pct: 0 },
                },
              ],
            });

            const parked = ctx.events.some(
              (e) => e.type === 'embodied.cue' && e.gesture === 'sleep_park',
            );
            if (!parked) {
              throw new Error('Curtain-call sleep_park cue was not recorded');
            }
            ctx.recordStageTimestampEvent(298, 'cue', {
              act: 5,
              gesture: 'sleep_park',
              light_pct: 0,
              rehearsal_complete: true,
            });
          },
        );
      },
    },
  ];
}

/**
 * Formats a `StageRehearsalReport` into a concise, human-readable Markdown scorecard.
 */
export function formatRehearsalMarkdownReport(report: StageRehearsalReport): string {
  const statusBadge = report.allActsPassed ? 'PASS (ALL 5 ACTS GREEN)' : 'FAIL';
  const lines: string[] = [
    `# Luma 01-16 Stage Rehearsal Report — ${statusBadge}`,
    '',
    `- **Rehearsal ID**: \`${report.rehearsalId}\``,
    `- **Score**: **${report.totalScore} / ${report.maxScore}** (Grade: **${report.grade}**)`,
    `- **Wall Elapsed**: \`${report.totalElapsedMs} ms\` (Script Timeline: \`${report.scriptTargetDurationSec}s\`)`,
    `- **Silent-Night Quarantine**: \`LUMA_SILENT_NIGHT=${report.silentNightActive ? '1' : '0'}\` (0 dB / 0 hardware opens)`,
    `- **Fallback Archive**: ${
      report.archiveExported && report.archivePath
        ? `\`${report.archivePath}\` (${report.archiveBytes} bytes, ${report.archiveEventCount} events)`
        : 'Not exported (requires all 5 acts green)'
    }`,
    '',
    '## Act-by-Act Scorecard',
    '',
    '| Act | Window | Title | Status | Score | Elapsed | Bottleneck Step |',
    '| --- | --- | --- | --- | --- | --- | --- |',
  ];

  for (const act of report.acts) {
    const icon = act.status === 'passed' ? 'PASS' : 'FAIL';
    const bottleneck = act.bottleneckStep
      ? `${act.bottleneckStep} (${act.bottleneckDurationMs}ms)`
      : '-';
    lines.push(
      `| Act ${act.actNumber} | ${act.virtualWindowLabel} | ${act.title} | ${icon} | ${act.pointsEarned}/${act.maxPoints} | ${act.elapsedMs}ms | ${bottleneck} |`,
    );
  }

  if (report.failedActs.length > 0) {
    lines.push('', '## Failure & Bottleneck Diagnostics', '');
    for (const f of report.failedActs) {
      lines.push(
        `- **Act ${f.actNumber} (${f.title})**: failed at \`${f.failedStep}\` (bottleneck: \`${f.bottleneckStep}\` @ \`${f.bottleneckDurationMs}ms\`) — ${f.diagnostic}`,
      );
    }
  }

  lines.push('');
  return lines.join('\n');
}

/**
 * Automated 300-second 5-Act Stage Rehearsal Director & Quantitative Scorer (`luma-rehearsal`).
 * Runs 100% silently in memory using `SimAudioHarness` (`SimulatedAudioSource` + `SilentNullAudioSink`),
 * grades each act (0~100), pinpoints step-level bottlenecks/timeouts, and exports a verified
 * `.lumarec.zst` fallback blackbox archive when all 5 acts pass.
 */
export class StageRehearsalDirector {
  private readonly opts: StageRehearsalDirectorOptions;

  constructor(opts: StageRehearsalDirectorOptions = {}) {
    this.opts = opts;
  }

  public async runRehearsal(): Promise<StageRehearsalReport> {
    const startedAt = new Date();
    const startedMono = performance.now();
    const rehearsalId = `reh_${startedAt.toISOString().replace(/[:.]/g, '-')}`;
    const baseTimelineTsMs = startedAt.getTime();

    let createdTempWorkspace: string | null = null;
    const demoDir =
      this.opts.demoWorkspacePath ??
      (() => {
        createdTempWorkspace = fs.mkdtempSync(path.join(os.tmpdir(), 'luma-rehearsal-ws-'));
        return createdTempWorkspace;
      })();
    ensureDemoWorkspaceSeeded(demoDir);

    const flightRecorder = new FlightRecorder({
      profile: 'stage-demo',
      maxWindowMs: 10 * 60 * 1000,
    });

    // Deterministic scripted LLM responder driven per act turn
    const scriptedQueue: Array<{
      text: string;
      toolCalls?: CascadedToolCallSpec[];
    }> = [];

    const audioHarness = new SimAudioHarness({
      mode: 'stage-headset',
      pumpUplinkToTarget: true,
    });

    let turnUtteranceText = '你好露玛';
    const voiceProvider = new CascadedVoiceProvider({
      audioRouter: audioHarness.router,
      vadOptions: {
        minSpeechMs: 60,
        endSilenceMs: 100,
      },
      asr: {
        transcribe: async () => turnUtteranceText,
      },
      llm: {
        chat: async ({ messages }) => {
          const hasToolResultInCurrentRound =
            messages &&
            messages.length > 0 &&
            messages[messages.length - 1]?.role === 'tool';
          if (hasToolResultInCurrentRound) {
            const pendingText = scriptedQueue.shift();
            return { text: pendingText?.text ?? '已完成操作。' };
          }
          const next = scriptedQueue.shift();
          if (!next) {
            return { text: '收到。' };
          }
          if (next.toolCalls?.length) {
            // Queue follow-up final spoken completion after tool results return
            scriptedQueue.unshift({ text: next.text });
            return { text: '', toolCalls: next.toolCalls };
          }
          return { text: next.text };
        },
      },
      tts: {
        synthesize: async () => new Uint8Array(4800), // 100ms @ 24kHz silent memory PCM
      },
    });
    audioHarness.attachUplinkTarget(voiceProvider);

    const mockOrchWorker = new MockWorkerExecutor(async (params) => {
      const targetDoc = path.join(params.workspace, 'docs', 'rehearsal-summary.md');
      fs.mkdirSync(path.dirname(targetDoc), { recursive: true });
      fs.writeFileSync(
        targetDoc,
        '# Rehearsal Metrics Summary\n\n- Five-act latency budget: <= 300s\n- All safety checks verified\n',
        'utf8',
      );
      return {
        delayMs: this.opts.mockWorkerDelayMs ?? 50,
        summary: '已更新 docs/rehearsal-summary.md 五幕延时基线说明',
        filesChanged: ['docs/rehearsal-summary.md'],
      };
    }, 'antigravity');

    const embodiedSink = this.opts.embodiedSink ?? new DryRunEmbodiedSink();
    const orchestrator = new DualBrainOrchestrator({
      profile: 'stage-demo',
      demoWorkspacePath: demoDir,
      collaborationMode: 'guidance',
      audioRouter: audioHarness.router,
      voiceProvider,
      embodiedSink,
      flightRecorder,
      orchOptions: {
        pollIntervalMs: 60,
        wrapWin32Adapters: false,
        customAdapters: [mockOrchWorker],
        defaultWorkers: [{ name: 'antigravity-dev', adapter: 'antigravity', role: 'coder' }],
      },
    });

    const observedEvents: DualBrainEvent[] = [];
    orchestrator.on('event', (evt: DualBrainEvent) => {
      observedEvents.push(evt);
    });

    const actScorecards: RehearsalActScorecard[] = [];
    const failedActs: StageRehearsalReport['failedActs'] = [];

    try {
      await orchestrator.start();

      const acts = buildDefaultFiveActScript();
      for (const act of acts) {
        const override = this.opts.actOverrides?.[act.actNumber];
        const softBudgetMs = override?.softBudgetMs ?? act.softBudgetMs;
        const hardTimeoutMs = override?.hardTimeoutMs ?? act.hardTimeoutMs;
        const stepTimings: RehearsalStepTiming[] = [];
        let currentStepId = 'act_setup';
        const actStartMono = performance.now();

        const invokeVoiceTurn: ActExecutionContext['invokeVoiceTurn'] = async (
          userUtterance,
          scriptedReply,
        ) => {
          turnUtteranceText = userUtterance;
          scriptedQueue.length = 0;
          scriptedQueue.push({
            text: scriptedReply.text,
            toolCalls: scriptedReply.toolCalls,
          });

          let turnDone = false;
          const onTranscript = (evt: { role: 'user' | 'assistant'; text: string }) => {
            if (evt.role === 'assistant') {
              turnDone = true;
            }
          };
          orchestrator.voiceHub.on('transcript', onTranscript);
          try {
            audioHarness.source.appendTimeline([
              {
                kind: 'utterance',
                label: `act${act.actNumber}_speech`,
                durationMs: scriptedReply.speechDurationMs ?? 120,
                amplitude: 0.3,
              },
              {
                kind: 'silence',
                durationMs: 160,
              },
            ]);
            audioHarness.advanceMs((scriptedReply.speechDurationMs ?? 120) + 180);

            const waitDeadline = Date.now() + hardTimeoutMs;
            while (!turnDone && Date.now() < waitDeadline) {
              audioHarness.sink.advanceByMs(20);
              await new Promise((r) => setTimeout(r, 15));
            }
            // Drain TTS chunks silently through SilentNullAudioSink
            audioHarness.sink.advanceByMs(240);
          } finally {
            orchestrator.voiceHub.off('transcript', onTranscript);
          }
        };

        const runStep: ActExecutionContext['runStep'] = async (stepId, label, fn) => {
          currentStepId = stepId;
          const s0 = performance.now();
          try {
            const out = await fn();
            stepTimings.push({
              stepId,
              label,
              durationMs: Math.max(1, Math.round(performance.now() - s0)),
              passed: true,
            });
            return out;
          } catch (err) {
            const msg = err instanceof Error ? err.message : String(err);
            stepTimings.push({
              stepId,
              label,
              durationMs: Math.max(1, Math.round(performance.now() - s0)),
              passed: false,
              error: msg,
            });
            throw err;
          }
        };

        const recordStageTimestampEvent: ActExecutionContext['recordStageTimestampEvent'] = (
          virtualSec,
          kind,
          payload,
        ) => {
          flightRecorder.record(kind, payload, {
            tsMs: baseTimelineTsMs + Math.round(virtualSec * 1000),
            key: `act${act.actNumber}`,
          });
        };

        const ctx: ActExecutionContext = {
          orchestrator,
          voiceProvider,
          audioHarness,
          flightRecorder,
          embodiedSink,
          events: observedEvents,
          invokeVoiceTurn,
          runStep,
          recordStageTimestampEvent,
        };

        let actPassed = true;
        let failedStep: string | undefined;
        let diagnostic: string | undefined;

        try {
          await withHardTimeout(
            (async () => {
              if (override?.beforeExecute) {
                currentStepId = 'before_act_hook';
                await override.beforeExecute(ctx);
              }
              await act.execute(ctx);
              if (override?.afterExecute) {
                currentStepId = 'after_act_hook';
                await override.afterExecute(ctx);
              }
            })(),
            hardTimeoutMs,
            `Act ${act.actNumber} (${act.actId}) -> ${currentStepId}`,
          );
        } catch (err) {
          actPassed = false;
          failedStep = currentStepId;
          diagnostic = err instanceof Error ? err.message : String(err);
        }

        const actElapsedMs = Math.max(1, Math.round(performance.now() - actStartMono));
        const slowestStep = [...stepTimings].sort(
          (a, b) => b.durationMs - a.durationMs,
        )[0];
        const bottleneckStep = slowestStep?.stepId ?? failedStep ?? 'act_total';
        const bottleneckDurationMs = slowestStep?.durationMs ?? actElapsedMs;

        let latencyPenalty = 0;
        let pointsEarned = 0;

        if (actPassed) {
          if (actElapsedMs > softBudgetMs) {
            const overRatio = (actElapsedMs - softBudgetMs) / Math.max(1, softBudgetMs);
            latencyPenalty = Math.min(
              Math.floor(act.maxPoints * 0.5),
              Math.max(2, Math.round(overRatio * 6)),
            );
            diagnostic = `Act ${act.actNumber} passed assertions but exceeded soft latency budget (${actElapsedMs}ms > ${softBudgetMs}ms); bottleneck: ${bottleneckStep} (${bottleneckDurationMs}ms)`;
          }
          pointsEarned = Math.max(0, act.maxPoints - latencyPenalty);
        } else {
          pointsEarned = 0;
          failedActs.push({
            actNumber: act.actNumber,
            actId: act.actId,
            title: act.title,
            failedStep: failedStep ?? 'unknown_step',
            bottleneckStep,
            bottleneckDurationMs,
            diagnostic: diagnostic ?? 'Act failed',
          });
        }

        actScorecards.push({
          actNumber: act.actNumber,
          actId: act.actId,
          title: act.title,
          virtualWindowLabel: `${act.virtualStartSec}s–${act.virtualEndSec}s`,
          status: actPassed ? 'passed' : 'failed',
          maxPoints: act.maxPoints,
          pointsEarned,
          latencyPenaltyPoints: latencyPenalty,
          elapsedMs: actElapsedMs,
          softBudgetMs,
          hardTimeoutMs,
          steps: stepTimings,
          failedStep,
          bottleneckStep,
          bottleneckDurationMs,
          diagnostic,
        });
      }

      const allActsPassed = actScorecards.every((a) => a.status === 'passed');
      const totalScore = actScorecards.reduce((sum, a) => sum + a.pointsEarned, 0);
      const maxScore = actScorecards.reduce((sum, a) => sum + a.maxPoints, 0);
      const totalElapsedMs = Math.max(1, Math.round(performance.now() - startedMono));

      let archiveExported = false;
      let archivePath: string | undefined;
      let archiveBytes: number | undefined;
      let archiveEventCount: number | undefined;

      const resolvedZstTarget =
        this.opts.outputZstPath ??
        (this.opts.outputDir
          ? path.join(this.opts.outputDir, 'rehearsal-fallback.lumarec.zst')
          : undefined);

      if (resolvedZstTarget && (allActsPassed || this.opts.exportArchiveOnFailure)) {
        fs.mkdirSync(path.dirname(resolvedZstTarget), { recursive: true });
        const zstBuf = flightRecorder.exportZst();
        // Self-verify archive integrity before writing fallback artifact for F32 offline replay!
        const decoded = decodeFlightArchiveZst(zstBuf);
        fs.writeFileSync(resolvedZstTarget, zstBuf);
        archiveExported = true;
        archivePath = path.resolve(resolvedZstTarget);
        archiveBytes = zstBuf.byteLength;
        archiveEventCount = decoded.event_count;
      }

      const report: StageRehearsalReport = {
        rehearsalId,
        scenarioName: '01-16 Meetup 300s 5-Act Stage Rehearsal',
        startedAtIso: startedAt.toISOString(),
        finishedAtIso: new Date().toISOString(),
        silentNightActive: process.env.LUMA_SILENT_NIGHT === '1',
        allActsPassed,
        totalScore,
        maxScore,
        grade: computeGrade(totalScore, allActsPassed),
        totalElapsedMs,
        scriptTargetDurationSec: 300,
        acts: actScorecards,
        failedActs,
        archiveExported,
        archivePath,
        archiveBytes,
        archiveEventCount,
      };

      if (this.opts.outputDir) {
        fs.mkdirSync(this.opts.outputDir, { recursive: true });
        fs.writeFileSync(
          path.join(this.opts.outputDir, 'rehearsal-report.json'),
          JSON.stringify(report, null, 2),
          'utf8',
        );
        fs.writeFileSync(
          path.join(this.opts.outputDir, 'rehearsal-report.md'),
          formatRehearsalMarkdownReport(report),
          'utf8',
        );
      }

      return report;
    } finally {
      await orchestrator.stop().catch(() => {});
      audioHarness.dispose();
      if (createdTempWorkspace) {
        fs.rmSync(createdTempWorkspace, { recursive: true, force: true });
      }
    }
  }
}
