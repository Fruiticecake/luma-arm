import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { LUMA_MOSS_TOOLS } from '@luma/contracts';
import { MarkdownMemoryEngine, WorkspaceProfileGuard } from '@luma/memory-engine';
import {
  DEFAULT_MOSS_VOICE_NAME,
  MossLiveVoiceProvider,
  ZERO_SILENCE_FRAME_20MS,
} from '@luma/voice-hub';
import { loadEnvLocal } from './env-loader.js';

/**
 * Live MOSS-Live connectivity smoke check (runs ONLY on explicit `npm.cmd run smoke:moss`).
 * Never prints or logs MOSS_API_KEY.
 */
async function main(): Promise<void> {
  const hostRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../..');
  const repoRoot = path.resolve(hostRoot, '..');
  loadEnvLocal(path.join(hostRoot, '.env.local'));

  const apiKey = process.env.MOSS_API_KEY;
  if (!apiKey || !apiKey.trim()) {
    console.error('[smoke:moss] MOSS_API_KEY is not set in env or host/.env.local');
    process.exit(1);
  }

  const guard = new WorkspaceProfileGuard({
    profile: 'stage-demo',
    demoWorkspacePath: path.join(repoRoot, 'examples', 'demo-workspace'),
  });
  const md = new MarkdownMemoryEngine(guard);
  const l1Summary = md.extractL1Summary(5120);

  const provider = new MossLiveVoiceProvider({
    apiKey,
    voiceName: process.env.MOSS_VOICE_NAME || DEFAULT_MOSS_VOICE_NAME,
    autoAckChunks: true,
  });

  try {
    const info = await provider.connect({
      persona: {
        name: '露玛',
        aliases: ['Luma'],
        prompt: '你是桌面具身智能工作搭档露玛。',
      },
      instructions: l1Summary,
      tools: LUMA_MOSS_TOOLS,
      replyLanguage: 'zh',
      timeZone: 'Asia/Shanghai',
      idleTimeoutS: 30,
    });

    // Send a few 20ms silence frames to confirm binary uplink health.
    for (let i = 0; i < 5; i++) {
      provider.sendUplinkPcm20ms(ZERO_SILENCE_FRAME_20MS);
      await new Promise((r) => setTimeout(r, 20));
    }

    await provider.disconnect();
    console.log(
      JSON.stringify({
        ok: true,
        provider: info.provider,
        endpoint: info.endpoint,
        modelId: info.modelId,
        sessionIdPresent: Boolean(info.sessionId),
        handshakeMs: info.handshakeMs,
        l1Bytes: Buffer.byteLength(l1Summary, 'utf8'),
      }),
    );
  } catch (err) {
    await provider.disconnect().catch(() => {});
    console.error('[smoke:moss] failed:', err instanceof Error ? err.message : String(err));
    process.exit(1);
  }
}

void main();
