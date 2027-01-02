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
 * Exact 8 controlled tools registered with MOSS-Live (V4.0 manual section 2.1).
 * Invariants:
 *  - async_query MUST have read_only: true
 *  - async_effect MUST have read_only: false
 */
export const LUMA_MOSS_TOOLS: readonly MossToolDefinition[] = [
  {
    type: 'function',
    name: 'query_desk_memory',
    description: '查询桌面物品最后出现的物理坐标(x_mm,y_mm)或今日伴读/整理活动记录',
    execution_mode: 'sync',
    read_only: true,
    parameters: {
      type: 'object',
      properties: {
        query: { type: 'string', description: '物体名称或活动查询词，如橙色瓶子、手机、今天看了多久书' },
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
