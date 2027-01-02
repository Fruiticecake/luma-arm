export type MossToolExecutionMode = 'sync' | 'async_query' | 'async_effect';

export interface MossToolParameterSchema {
  type: 'object';
  properties: Record<string, Record<string, unknown>>;
  required?: string[];
  additionalProperties?: boolean;
}

export interface MossToolDefinition {
  type: 'function';
  name: string;
  description: string;
  execution_mode: MossToolExecutionMode;
  read_only: boolean;
  parameters: MossToolParameterSchema;
}

/**
 * Controlled tools registered with MOSS-Live.
 * Invariants:
 *  - async_query MUST have read_only: true
 *  - async_effect MUST have read_only: false
 */
export const LUMA_MOSS_TOOLS: readonly MossToolDefinition[] = [
  {
    type: 'function',
    name: 'query_desk_memory',
    description:
      '查询桌面物品当前/最后物理坐标(x_mm,y_mm)、跨帧位移历史轨迹（从哪移到了哪）、被拿走消失物品（桌面上少了什么）或今日具身活动日报（整理次数、搬运物品数、伴读时长、ORCH完成任务数）',
    execution_mode: 'sync',
    read_only: true,
    parameters: {
      type: 'object',
      properties: {
        query: {
          type: 'string',
          description:
            '自然语言查询词，如“橙色水瓶刚才从哪移到了哪？”、“桌面上少了什么？”、“今天干了哪些活？”或具体物品名',
        },
        mode: {
          type: 'string',
          enum: ['auto', 'pose', 'trajectory', 'missing', 'daily_digest'],
          description: '可选查询焦点模式（默认 auto 自动按问题语义识别）',
        },
        since_ms: {
          type: 'number',
          description: '可选起始时间戳（epoch ms），用于限定回溯窗口',
        },
      },
      required: ['query'],
    },
  },
  {
    type: 'function',
    name: 'read_workspace_note',
    description: '按关键词检索工作区 Markdown 笔记或复盘档案',
    execution_mode: 'sync',
    read_only: true,
    parameters: {
      type: 'object',
      properties: {
        query: { type: 'string', description: '检索关键词' },
      },
      required: ['query'],
    },
  },
  {
    type: 'function',
    name: 'orch_dispatch',
    description: '向后台 ORCH 编排器异步派发文档整理或代码/测试任务（支持语音点名指派 Antigravity 或 Claude 代理），立即返回受理号，不阻塞当前聊天',
    execution_mode: 'async_effect',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        title: { type: 'string' },
        description: { type: 'string' },
        scope: { type: 'string', description: '文件锁 glob，如 07_面试与复盘/** 或 host/packages/**' },
        agent: {
          type: 'string',
          enum: ['auto', 'antigravity', 'claude', 'antigravity-dev', 'claude-dev'],
          description: '可选指派开发代理：antigravity（本机 Antigravity）、claude（Claude Code）或 auto（自动选在线代理）',
        },
        preferred_worker: {
          type: 'string',
          description: '可选目标 Worker 名称或语音别名（如 antigravity-dev、claude-dev、AGY、Claude）',
        },
      },
      required: ['title', 'description', 'scope'],
    },
  },
  {
    type: 'function',
    name: 'orch_plan_goal',
    description: '将高层开发目标拆解为带 depends_on 前置依赖关系的串并行 DAG 任务链并落库 GoalStore 自动推进',
    execution_mode: 'async_effect',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        goal_title: { type: 'string', description: '高层开发目标标题' },
        goal_description: { type: 'string', description: '目标背景与验收要求' },
        default_agent: {
          type: 'string',
          enum: ['auto', 'antigravity', 'claude', 'antigravity-dev', 'claude-dev'],
          description: '目标默认执行代理（子步骤未单独指定时继承）',
        },
        steps: {
          type: 'array',
          description: '有向无环图（DAG）子任务节点列表',
          items: {
            type: 'object',
            properties: {
              id: { type: 'string', description: '本目标内唯一步骤代号，如 impl、test、docs' },
              title: { type: 'string' },
              description: { type: 'string' },
              scope: { type: 'string', description: '文件锁 glob，如 host/packages/**' },
              depends_on: {
                type: 'array',
                items: { type: 'string' },
                description: '前置依赖的步骤 id 列表（空数组表示立即就绪并行执行）',
              },
              agent: {
                type: 'string',
                enum: ['auto', 'antigravity', 'claude', 'antigravity-dev', 'claude-dev'],
              },
            },
            required: ['id', 'title', 'scope'],
          },
        },
      },
      required: ['goal_title', 'steps'],
    },
  },
  {
    type: 'function',
    name: 'orch_inspect_review',
    description: '查询待审（review）任务的改动文件统计（git diff --stat）、单文件核心代码变更摘要及单测状态（已自动脱敏密钥与 .env），供用户口头 approve/reject 前追问细节',
    execution_mode: 'async_query',
    read_only: true,
    parameters: {
      type: 'object',
      properties: {
        task_id: {
          type: 'string',
          description: '可选任务 ID；不传则自动选取最新处于 review 待审状态的任务',
        },
        file_path: {
          type: 'string',
          description: '可选工作区相对文件路径或文件名，用于深挖单个文件的具体 diff hunk 摘要',
        },
        max_hunk_chars: {
          type: 'integer',
          minimum: 120,
          maximum: 4000,
          description: '单文件代码变更片段最大字符数',
        },
      },
    },
  },
  {
    type: 'function',
    name: 'inspect_dev_status',
    description: '只读透视当前受控开发工作区的 Git 分支、最近提交摘要、未提交变更文件计数、构建/单测状态与最近失败原因（受 WorkspaceProfileGuard 边界与密钥脱敏保护，guidance 模式下可用）',
    execution_mode: 'async_query',
    read_only: true,
    parameters: {
      type: 'object',
      properties: {
        subpath: {
          type: 'string',
          description: '可选工作区内相对子目录（默认 "."；禁止越界路径与 .env*）',
        },
      },
    },
  },
  {
    type: 'function',
    name: 'orch_review_action',
    description: '对处于 review 待审状态的 ORCH 任务执行用户口头终审决定（approve 放行 done，或 reject 退回修改）',
    execution_mode: 'sync',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        task_id: { type: 'string' },
        decision: { type: 'string', enum: ['approve', 'reject'] },
        feedback: { type: 'string' },
      },
      required: ['task_id', 'decision'],
    },
  },
  {
    type: 'function',
    name: 'orch_control_task',
    description: '对运行中或排队中的后台 ORCH 开发任务执行语音干预传话（steer）、暂停（pause）、取消（cancel）或携带修改意见重跑（retry）',
    execution_mode: 'sync',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        task_id: {
          type: 'string',
          description: '可选目标任务 ID；省略时自动选中当前正在运行（in_progress）或最近一条活跃任务',
        },
        action: {
          type: 'string',
          enum: ['steer', 'pause', 'cancel', 'retry'],
          description: '控制动作：steer（信箱追加提示）、pause（暂停执行）、cancel（取消中止）、retry（带反馈重跑）',
        },
        message: {
          type: 'string',
          description: '补充指导指令（steer 必填）或重跑修改反馈（retry 可选）',
        },
        feedback: {
          type: 'string',
          description: '重跑时的附加修改意见（等同 message）',
        },
      },
      required: ['action'],
    },
  },
  {
    type: 'function',
    name: 'express_state',
    description: '控制机械臂与台灯表达状态姿态（转向说话人、呼吸灯、双点头、关灯休眠归位）',
    execution_mode: 'sync',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        gesture: {
          type: 'string',
          enum: ['look_at_speaker', 'lamp_breathe', 'lamp_set', 'double_nod', 'sleep_park'],
        },
        light_pct: { type: 'integer', minimum: 0, maximum: 100 },
      },
      required: ['gesture'],
    },
  },
  {
    type: 'function',
    name: 'snap_camera',
    description: '从全局眼或腕眼相机实时抽取一帧桌面画面查看桌面现状',
    execution_mode: 'async_query',
    read_only: true,
    parameters: {
      type: 'object',
      properties: {
        camera: { type: 'string', enum: ['global', 'wrist'] },
      },
      required: ['camera'],
    },
  },
  {
    type: 'function',
    name: 'spotlight_point',
    description: '移动台灯灯头到桌面指定物理坐标(x_mm,y_mm)正上方打聚光灯指向物品',
    execution_mode: 'async_effect',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        x_mm: { type: 'number' },
        y_mm: { type: 'number' },
        light_pct: { type: 'integer', default: 85 },
        ttl_ms: { type: 'integer', default: 8000 },
      },
      required: ['x_mm', 'y_mm'],
    },
  },
  {
    type: 'function',
    name: 'run_skill',
    description: '触发机械臂高层自主技能（tidy_desk 桌面整理 / reading_assist 暗光伴读 / home 归位 / stop 急停）',
    execution_mode: 'async_effect',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        skill: { type: 'string', enum: ['tidy_desk', 'reading_assist', 'home', 'stop'] },
      },
      required: ['skill'],
    },
  },
  {
    type: 'function',
    name: 'set_collaboration_mode',
    description: '在指点引导模式(guidance：仅打聚光灯/画面标注/只读查询，不抓物不改文件)与主动执行模式(execution：允许抓放整理与后台ORCH改代码)之间切换',
    execution_mode: 'sync',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        mode: {
          type: 'string',
          enum: ['guidance', 'execution'],
          description: '目标协同模式：guidance（指点模式）或 execution（接管执行模式）',
        },
        reason: { type: 'string', description: '切换原因说明' },
      },
      required: ['mode'],
    },
  },
  {
    type: 'function',
    name: 'annotate_view',
    description: '在 stage-console 桌面空间视图(desk)或代码审阅面板(code)叠加 AR 视觉标注（circle 高亮圆圈 / arrow 指向箭头 / bbox 边界框 / step_card 步骤提示卡 / clear 清空），支持归一化坐标[0..1]或桌面毫米坐标(x_mm,y_mm)自动投影',
    execution_mode: 'sync',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        action: {
          type: 'string',
          enum: ['upsert', 'clear'],
          description: 'upsert 新增/更新标注（默认），或 clear 清空当前标注',
        },
        shape: {
          type: 'string',
          enum: ['circle', 'arrow', 'bbox', 'step_card', 'clear'],
          description: '标注几何类型：circle、arrow、bbox、step_card 或 clear',
        },
        surface: {
          type: 'string',
          enum: ['desk', 'code'],
          description: '目标视图层：desk（桌面视觉/雷达画布，默认）或 code（ORCH 代码审阅区）',
        },
        annotation_id: { type: 'string', description: '可选标注唯一 ID（同 ID 覆盖更新）' },
        u_norm: { type: 'number', description: '起点或中心归一化横坐标 [0..1]' },
        v_norm: { type: 'number', description: '起点或中心归一化纵坐标 [0..1]' },
        to_u_norm: { type: 'number', description: 'arrow 终点或 bbox 右下角归一化横坐标 [0..1]' },
        to_v_norm: { type: 'number', description: 'arrow 终点或 bbox 右下角归一化纵坐标 [0..1]' },
        width_norm: { type: 'number', description: 'bbox 归一化宽度 [0..1]' },
        height_norm: { type: 'number', description: 'bbox 归一化高度 [0..1]' },
        radius_norm: { type: 'number', description: 'circle 归一化半径 [0..0.5]' },
        x_mm: { type: 'number', description: '桌面基座坐标系 X(mm)，未提供 u_norm/v_norm 时自动投影' },
        y_mm: { type: 'number', description: '桌面基座坐标系 Y(mm)，未提供 u_norm/v_norm 时自动投影' },
        to_x_mm: { type: 'number', description: 'arrow 终点桌面 X(mm)' },
        to_y_mm: { type: 'number', description: 'arrow 终点桌面 Y(mm)' },
        label: { type: 'string', description: '标注短标题或目标名称' },
        detail: { type: 'string', description: 'step_card 步骤详情或代码文件/行号说明' },
        step: { type: 'integer', minimum: 1, description: 'step_card 步骤序号（如 1, 2, 3）' },
        color: {
          type: 'string',
          enum: ['accent', 'ok', 'warn', 'danger'],
          description: '高亮配色语义（默认 accent）',
        },
        ttl_ms: { type: 'integer', default: 10000, description: '自动淡出存活毫秒数（默认 10000）' },
      },
    },
  },
  {
    type: 'function',
    name: 'human_override',
    description: '触发零抢夺瞬时人工接管（<20ms 清空语音播报、释放聚光灯租约、机械臂保爪悬停、挂起 ORCH 派单并退回 guidance 指点模式）',
    execution_mode: 'sync',
    read_only: false,
    parameters: {
      type: 'object',
      properties: {
        action: {
          type: 'string',
          enum: ['trigger', 'resume'],
          description: 'trigger 启动人工接管挂起（默认），或 resume 解除挂起',
        },
        reason: { type: 'string', description: '触发或恢复原因' },
      },
    },
  },
];

export function validateMossTools(tools: readonly MossToolDefinition[]): void {
  const seen = new Set<string>();
  for (const tool of tools) {
    if (tool.type !== 'function') {
      throw new Error(`Invalid tool type for "${tool.name}": expected "function"`);
    }
    if (!tool.name.trim()) {
      throw new Error('Tool name must be non-empty');
    }
    if (seen.has(tool.name)) {
      throw new Error(`Duplicate tool name: "${tool.name}"`);
    }
    seen.add(tool.name);

    if (tool.execution_mode === 'async_query' && !tool.read_only) {
      throw new Error(`Tool "${tool.name}" uses execution_mode="async_query" and MUST set read_only=true`);
    }
    if (tool.execution_mode === 'async_effect' && tool.read_only) {
      throw new Error(`Tool "${tool.name}" uses execution_mode="async_effect" and MUST set read_only=false`);
    }
    if (tool.parameters.type !== 'object') {
      throw new Error(`Tool "${tool.name}" parameters.type must be "object"`);
    }
  }
}
