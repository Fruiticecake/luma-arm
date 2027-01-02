export type OmniboxParsedInput =
  | {
      kind: 'empty';
      reason: string;
    }
  | {
      kind: 'text';
      text: string;
    }
  | {
      kind: 'slash';
      raw: string;
      command: string;
      args: string[];
      restText: string;
    };

export interface OmniboxExecutionResult {
  ok: boolean;
  kind: 'empty' | 'text' | 'slash';
  command?: string;
  detail: string;
  data?: Record<string, unknown>;
}

export interface OmniboxDependencies {
  sendUserText: (text: string) => void | Promise<void>;
  setMode: (mode: 'guidance' | 'execution') => { mode: 'guidance' | 'execution'; changed: boolean };
  toggleMode: () => { mode: 'guidance' | 'execution'; changed: boolean };
  clearAnnotations: (surface?: 'desk' | 'code') => { clearedCount: number };
  emergencyStop: () => Promise<unknown> | unknown;
  reviewTask?: (args: {
    task_id?: string;
    decision: 'approve' | 'reject';
    feedback?: string;
  }) => Promise<unknown> | unknown;
  snapCamera?: (camera: 'global' | 'wrist') => Promise<unknown> | unknown;
  spotlightPoint?: (args: {
    x_mm: number;
    y_mm: number;
    light_pct: number;
    ttl_ms: number;
  }) => Promise<unknown> | unknown;
  humanOverride?: () => Promise<unknown> | unknown;
  resumeOverride?: () => Promise<unknown> | unknown;
  redactText?: (text: string) => string;
}

export const OMNIBOX_SUPPORTED_SLASH_COMMANDS = [
  '/mode <guidance|execution|toggle>',
  '/guidance',
  '/execution',
  '/stop',
  '/clear-annotations [desk|code]',
  '/review <approve|reject> [task_id] [feedback]',
  '/approve [task_id]',
  '/reject [task_id] [feedback]',
  '/snap [global|wrist]',
  '/spotlight <x_mm> <y_mm> [light_pct]',
  '/override',
  '/resume',
  '/help',
] as const;

export function parseOmniboxInput(rawInput: unknown, maxChars = 2000): OmniboxParsedInput {
  if (typeof rawInput !== 'string') {
    return { kind: 'empty', reason: 'Input must be a string' };
  }
  // Strip ASCII control characters (including BEL \x07) while preserving normal spaces/newlines
  let cleaned = '';
  for (let i = 0; i < rawInput.length; i += 1) {
    const code = rawInput.charCodeAt(i);
    const isAllowedWhitespace = code === 0x09 || code === 0x0a || code === 0x0d;
    const isControl = (code >= 0x00 && code <= 0x1f && !isAllowedWhitespace) || code === 0x7f;
    if (!isControl) {
      cleaned += rawInput[i];
    }
  }
  cleaned = cleaned.trim();
  if (!cleaned) {
    return { kind: 'empty', reason: 'Empty or whitespace-only input ignored' };
  }
  if (cleaned.length > maxChars) {
    cleaned = cleaned.slice(0, maxChars);
  }

  if (cleaned.startsWith('/')) {
    const withoutSlash = cleaned.slice(1).trim();
    if (!withoutSlash) {
      return { kind: 'empty', reason: 'Bare slash "/" ignored' };
    }
    const tokens = withoutSlash.split(/\s+/);
    const command = (tokens[0] ?? '').toLowerCase();
    const args = tokens.slice(1);
    const firstSpace = withoutSlash.indexOf(' ');
    const restText = firstSpace === -1 ? '' : withoutSlash.slice(firstSpace + 1).trim();
    return {
      kind: 'slash',
      raw: cleaned,
      command,
      args,
      restText,
    };
  }

  return {
    kind: 'text',
    text: cleaned,
  };
}

/**
 * Multimodal Voice + Text Omnibox dispatcher: interleaves typed prompts into an active
 * full-duplex voice session while executing deterministic slash commands locally in < 5ms.
 */
export class MultimodalOmniboxRouter {
  private readonly deps: OmniboxDependencies;
  private readonly maxChars: number;

  constructor(deps: OmniboxDependencies, opts: { maxChars?: number } = {}) {
    this.deps = deps;
    this.maxChars = opts.maxChars ?? 2000;
  }

  public async submit(rawInput: unknown): Promise<OmniboxExecutionResult> {
    const parsed = parseOmniboxInput(rawInput, this.maxChars);
    if (parsed.kind === 'empty') {
      return {
        ok: false,
        kind: 'empty',
        detail: parsed.reason,
      };
    }

    if (parsed.kind === 'text') {
      const safeText = this.deps.redactText ? this.deps.redactText(parsed.text) : parsed.text;
      await this.deps.sendUserText(safeText);
      return {
        ok: true,
        kind: 'text',
        detail: safeText,
      };
    }

    return this.executeSlash(parsed.command, parsed.args);
  }

  private async executeSlash(
    command: string,
    args: string[],
  ): Promise<OmniboxExecutionResult> {
    switch (command) {
      case 'guidance': {
        const res = this.deps.setMode('guidance');
        return {
          ok: true,
          kind: 'slash',
          command: 'mode',
          detail: '已切换至 guidance (指点引导模式)',
          data: { mode: res.mode, changed: res.changed },
        };
      }

      case 'execution': {
        const res = this.deps.setMode('execution');
        return {
          ok: true,
          kind: 'slash',
          command: 'mode',
          detail: '已切换至 execution (主动执行模式)',
          data: { mode: res.mode, changed: res.changed },
        };
      }

      case 'mode': {
        const sub = (args[0] ?? 'toggle').toLowerCase();
        if (sub === 'guidance' || sub === 'execution') {
          const res = this.deps.setMode(sub);
          return {
            ok: true,
            kind: 'slash',
            command: 'mode',
            detail: `已切换至 ${res.mode} 模式`,
            data: { mode: res.mode, changed: res.changed },
          };
        }
        if (sub === 'toggle') {
          const res = this.deps.toggleMode();
          return {
            ok: true,
            kind: 'slash',
            command: 'mode',
            detail: `已切换至 ${res.mode} 模式`,
            data: { mode: res.mode, changed: res.changed },
          };
        }
        return {
          ok: false,
          kind: 'slash',
          command: 'mode',
          detail: `无效模式参数 "${sub}"，支持: /mode guidance | /mode execution | /mode toggle`,
        };
      }

      case 'stop':
      case 'estop':
      case 'halt': {
        await this.deps.emergencyStop();
        return {
          ok: true,
          kind: 'slash',
          command: 'stop',
          detail: '已执行全局语音清空与机械臂急停 (/stop)',
        };
      }

      case 'clear-annotations':
      case 'clear-ar': {
        const surfArg = (args[0] ?? '').toLowerCase();
        const surface =
          surfArg === 'desk' || surfArg === 'code'
            ? (surfArg as 'desk' | 'code')
            : undefined;
        const res = this.deps.clearAnnotations(surface);
        return {
          ok: true,
          kind: 'slash',
          command: 'clear-annotations',
          detail: `已清空 ${res.clearedCount} 条 AR 标注`,
          data: { clearedCount: res.clearedCount, surface: surface ?? 'all' },
        };
      }

      case 'approve':
      case 'reject': {
        if (!this.deps.reviewTask) {
          return {
            ok: false,
            kind: 'slash',
            command,
            detail: '当前环境未启用 ORCH 审阅处理器',
          };
        }
        const decision = command === 'approve' ? 'approve' : 'reject';
        const firstArg = args[0];
        const hasTaskId = Boolean(firstArg && (firstArg.startsWith('tsk_') || firstArg === 'latest'));
        const task_id = hasTaskId ? firstArg : 'latest';
        const feedbackTokens = hasTaskId ? args.slice(1) : args;
        const feedback = feedbackTokens.length > 0 ? feedbackTokens.join(' ') : undefined;
        const out = await this.deps.reviewTask({ task_id, decision, feedback });
        return {
          ok: true,
          kind: 'slash',
          command: 'review',
          detail: `已提交 ORCH 终审决定: ${decision} (${task_id})`,
          data: typeof out === 'object' && out !== null ? (out as Record<string, unknown>) : undefined,
        };
      }

      case 'review': {
        if (!this.deps.reviewTask) {
          return {
            ok: false,
            kind: 'slash',
            command: 'review',
            detail: '当前环境未启用 ORCH 审阅处理器',
          };
        }
        const decRaw = (args[0] ?? '').toLowerCase();
        if (decRaw !== 'approve' && decRaw !== 'reject') {
          return {
            ok: false,
            kind: 'slash',
            command: 'review',
            detail: '用法: /review <approve|reject> [task_id] [feedback]',
          };
        }
        const secondArg = args[1];
        const hasTaskId = Boolean(
          secondArg && (secondArg.startsWith('tsk_') || secondArg === 'latest'),
        );
        const task_id = hasTaskId ? secondArg : 'latest';
        const feedbackTokens = hasTaskId ? args.slice(2) : args.slice(1);
        const feedback = feedbackTokens.length > 0 ? feedbackTokens.join(' ') : undefined;
        const out = await this.deps.reviewTask({ task_id, decision: decRaw, feedback });
        return {
          ok: true,
          kind: 'slash',
          command: 'review',
          detail: `已提交 ORCH 终审决定: ${decRaw} (${task_id})`,
          data: typeof out === 'object' && out !== null ? (out as Record<string, unknown>) : undefined,
        };
      }

      case 'snap': {
        if (!this.deps.snapCamera) {
          return { ok: false, kind: 'slash', command: 'snap', detail: '相机接口未挂载' };
        }
        const camera = (args[0] ?? 'global').toLowerCase() === 'wrist' ? 'wrist' : 'global';
        await this.deps.snapCamera(camera);
        return {
          ok: true,
          kind: 'slash',
          command: 'snap',
          detail: `已抽取 ${camera} 相机画面并注入会话上下文`,
          data: { camera },
        };
      }

      case 'spotlight': {
        if (!this.deps.spotlightPoint) {
          return { ok: false, kind: 'slash', command: 'spotlight', detail: '聚光灯接口未挂载' };
        }
        const x_mm = Number(args[0]);
        const y_mm = Number(args[1]);
        const light_pct = args[2] !== undefined ? Number(args[2]) : 85;
        if (!Number.isFinite(x_mm) || !Number.isFinite(y_mm)) {
          return {
            ok: false,
            kind: 'slash',
            command: 'spotlight',
            detail: '用法: /spotlight <x_mm> <y_mm> [light_pct]',
          };
        }
        await this.deps.spotlightPoint({ x_mm, y_mm, light_pct, ttl_ms: 8000 });
        return {
          ok: true,
          kind: 'slash',
          command: 'spotlight',
          detail: `已打聚光灯指向 (${x_mm}, ${y_mm}) mm`,
          data: { x_mm, y_mm, light_pct },
        };
      }

      case 'help': {
        return {
          ok: true,
          kind: 'slash',
          command: 'help',
          detail: `可用斜杠命令: ${OMNIBOX_SUPPORTED_SLASH_COMMANDS.join(' | ')}`,
          data: { commands: [...OMNIBOX_SUPPORTED_SLASH_COMMANDS] },
        };
      }

      case 'override': {
        if (this.deps.humanOverride) {
          await this.deps.humanOverride();
        } else {
          await this.deps.emergencyStop();
          this.deps.setMode('guidance');
        }
        return {
          ok: true,
          kind: 'slash',
          command: 'override',
          detail: '已启动零抢夺人工接管挂起 (/override)',
        };
      }

      case 'resume': {
        if (this.deps.resumeOverride) {
          await this.deps.resumeOverride();
        }
        return {
          ok: true,
          kind: 'slash',
          command: 'resume',
          detail: '已解除人工接管挂起状态 (/resume)',
        };
      }

      default:
        return {
          ok: false,
          kind: 'slash',
          command,
          detail: `未知斜杠命令 "/${command}"（输入 /help 查看可用命令）`,
        };
    }
  }
}
