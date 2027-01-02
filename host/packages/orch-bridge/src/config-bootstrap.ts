import fs from 'node:fs';
import path from 'node:path';
import { parse, stringify } from 'yaml';

export interface OrchBootstrapOptions {
  projectName?: string;
  defaultAdapter?: string;
  maxConcurrentAgents?: number;
  pollIntervalMs?: number;
}

const DEFAULT_PROMPT_TEMPLATE = `Project: {{ project.name }}
Task: {{ task.id }} - {{ task.title }}
Scope: {{ task.scope | join: ", " }}
Description:
{{ task.description }}
{% if feedback %}
Review Feedback:
{{ feedback }}
{% endif %}{% if messages %}
Voice Steering Messages:
{% for msg in messages %}- [{{ msg.from }}] {{ msg.body }}
{% endfor %}{% endif %}`;

/**
 * Ensures `.orchestry/config.yml` and required subdirectories exist with safe
 * Phase 1 overrides:
 *  - approval_policy: "manual" (never auto-skip review -> done)
 *  - workspace_mode: "shared" (supports non-Git Markdown workspaces)
 *  - agt_creator is never seeded / disabled if found
 */
export function ensureOrchWorkspaceConfig(
  workspaceRoot: string,
  opts: OrchBootstrapOptions = {},
): string {
  const orchDir = path.join(workspaceRoot, '.orchestry');
  const subdirs = [
    'tasks',
    'agents',
    'runs',
    'logs',
    'context',
    'messages',
    'goals',
    'teams',
    'templates',
  ];
  for (const sub of subdirs) {
    fs.mkdirSync(path.join(orchDir, sub), { recursive: true });
  }

  const configPath = path.join(orchDir, 'config.yml');
  let existing: Record<string, unknown> = {};
  if (fs.existsSync(configPath)) {
    const raw = fs.readFileSync(configPath, 'utf8');
    const parsed = parse(raw);
    if (parsed && typeof parsed === 'object') {
      existing = parsed as Record<string, unknown>;
    }
  }

  const existingProject = (existing.project ?? {}) as Record<string, unknown>;
  const existingDefaults = (existing.defaults ?? {}) as Record<string, unknown>;
  const existingAgentDefaults = (existingDefaults.agent ?? {}) as Record<string, unknown>;
  const existingTaskDefaults = (existingDefaults.task ?? {}) as Record<string, unknown>;
  const existingScheduling = (existing.scheduling ?? {}) as Record<string, unknown>;

  const nextConfig = {
    ...existing,
    project: {
      ...existingProject,
      name: opts.projectName ?? (typeof existingProject.name === 'string' ? existingProject.name : path.basename(workspaceRoot)),
    },
    defaults: {
      agent: {
        ...existingAgentDefaults,
        adapter: opts.defaultAdapter ?? (typeof existingAgentDefaults.adapter === 'string' ? existingAgentDefaults.adapter : 'claude'),
        // Mandatory safe override per V4.0 manual.
        approval_policy: 'manual',
        max_turns: typeof existingAgentDefaults.max_turns === 'number' ? existingAgentDefaults.max_turns : 12,
        timeout_ms: typeof existingAgentDefaults.timeout_ms === 'number' ? existingAgentDefaults.timeout_ms : 180000,
        stall_timeout_ms: typeof existingAgentDefaults.stall_timeout_ms === 'number' ? existingAgentDefaults.stall_timeout_ms : 60000,
        // Mandatory safe override for non-Git Markdown workspaces.
        workspace_mode: 'shared',
      },
      task: {
        ...existingTaskDefaults,
        max_attempts: typeof existingTaskDefaults.max_attempts === 'number' ? existingTaskDefaults.max_attempts : 2,
        priority: typeof existingTaskDefaults.priority === 'number' ? existingTaskDefaults.priority : 2,
      },
    },
    scheduling: {
      ...existingScheduling,
      poll_interval_ms: opts.pollIntervalMs ?? (typeof existingScheduling.poll_interval_ms === 'number' ? existingScheduling.poll_interval_ms : 500),
      max_concurrent_agents: opts.maxConcurrentAgents ?? (typeof existingScheduling.max_concurrent_agents === 'number' ? existingScheduling.max_concurrent_agents : 2),
      retry_base_delay_ms: typeof existingScheduling.retry_base_delay_ms === 'number' ? existingScheduling.retry_base_delay_ms : 500,
      retry_max_delay_ms: typeof existingScheduling.retry_max_delay_ms === 'number' ? existingScheduling.retry_max_delay_ms : 5000,
    },
    prompt: {
      template:
        typeof (existing.prompt as Record<string, unknown> | undefined)?.template === 'string'
          ? (existing.prompt as Record<string, string>).template
          : DEFAULT_PROMPT_TEMPLATE,
    },
  };

  fs.writeFileSync(configPath, stringify(nextConfig), 'utf8');

  // Ensure default agt_creator is disabled if present.
  const creatorPath = path.join(orchDir, 'agents', 'agt_creator.yml');
  if (fs.existsSync(creatorPath)) {
    const raw = fs.readFileSync(creatorPath, 'utf8');
    const creator = parse(raw) as Record<string, unknown> | null;
    if (creator && typeof creator === 'object') {
      creator.status = 'disabled';
      const cfg = (creator.config ?? {}) as Record<string, unknown>;
      cfg.approval_policy = 'manual';
      cfg.workspace_mode = 'shared';
      creator.config = cfg;
      fs.writeFileSync(creatorPath, stringify(creator), 'utf8');
    }
  }

  return configPath;
}
