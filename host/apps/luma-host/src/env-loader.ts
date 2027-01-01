import fs from 'node:fs';
import path from 'node:path';

/**
 * Loads KEY=VALUE pairs from `.env.local` into `targetEnv` WITHOUT overwriting
 * variables already set in the environment and WITHOUT logging any values.
 */
export function loadEnvLocal(
  envFilePath: string,
  targetEnv: NodeJS.ProcessEnv = process.env,
): { loaded: boolean; keysLoaded: string[] } {
  const resolved = path.resolve(envFilePath);
  if (!fs.existsSync(resolved)) {
    return { loaded: false, keysLoaded: [] };
  }

  const content = fs.readFileSync(resolved, 'utf8');
  const keysLoaded: string[] = [];

  for (const rawLine of content.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (!line || line.startsWith('#')) continue;

    const eqIdx = line.indexOf('=');
    if (eqIdx <= 0) continue;

    let key = line.slice(0, eqIdx).trim();
    if (key.startsWith('$env:')) {
      key = key.slice(5).trim();
    } else if (key.startsWith('export ')) {
      key = key.slice(7).trim();
    }
    let value = line.slice(eqIdx + 1).trim();

    if (
      (value.startsWith('"') && value.endsWith('"') && value.length >= 2) ||
      (value.startsWith("'") && value.endsWith("'") && value.length >= 2)
    ) {
      value = value.slice(1, -1);
    }

    if (targetEnv[key] === undefined) {
      targetEnv[key] = value;
      keysLoaded.push(key);
    }
  }

  return { loaded: true, keysLoaded };
}
