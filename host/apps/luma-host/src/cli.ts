import path from 'node:path';
import { fileURLToPath } from 'node:url';
import type { AudioSourceMode, RuntimeProfile } from '@luma/contracts';
import { loadEnvLocal } from './env-loader.js';
import { DualBrainOrchestrator } from './dual-brain-orchestrator.js';

function parseArg(args: string[], flag: string): string | undefined {
  const idx = args.indexOf(flag);
  if (idx === -1 || idx + 1 >= args.length) return undefined;
  return args[idx + 1];
}

async function main(): Promise<void> {
  const hostRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../..');
  const repoRoot = path.resolve(hostRoot, '..');
  loadEnvLocal(path.join(hostRoot, '.env.local'));

  const args = process.argv.slice(2);
  const profileArg = (parseArg(args, '--profile') ?? process.env.LUMA_PROFILE ?? 'stage-demo') as RuntimeProfile;
  const workspaceArg = parseArg(args, '--workspace') ?? process.env.LUMA_HOME_WORKSPACE;
  const audioArg = (parseArg(args, '--audio') ?? process.env.LUMA_AUDIO_MODE ?? 'stage-headset') as AudioSourceMode;
  const dryRun = args.includes('--dry-run');

  const demoWorkspacePath = path.join(repoRoot, 'examples', 'demo-workspace');

  const orchestrator = new DualBrainOrchestrator({
    profile: profileArg,
    workspacePath: workspaceArg,
    demoWorkspacePath,
    redactHomePath: profileArg === 'stage-demo' ? process.env.LUMA_HOME_WORKSPACE : undefined,
    audioMode: audioArg,
    mossApiKey: process.env.MOSS_API_KEY,
    voiceName: process.env.MOSS_VOICE_NAME,
    dryRun,
  });

  orchestrator.on('event', (evt) => {
    console.log(JSON.stringify(evt));
  });

  const result = await orchestrator.start();
  console.log(
    `[luma-host] started profile=${profileArg} root=${orchestrator.profileGuard.getPublicRootLabel()} audio=${orchestrator.audioRouter.currentMode} l1_bytes=${result.l1Bytes} dry_run=${dryRun}`,
  );

  if (dryRun) {
    await orchestrator.stop();
    return;
  }

  const shutdown = async () => {
    console.log('\n[luma-host] shutting down...');
    await orchestrator.stop();
    process.exit(0);
  };
  process.once('SIGINT', () => void shutdown());
  process.once('SIGTERM', () => void shutdown());
}

main().catch((err) => {
  console.error('[luma-host] fatal:', err instanceof Error ? err.message : String(err));
  process.exit(1);
});
