import fs from 'node:fs';
import path from 'node:path';
import {
  formatChaosAuditMarkdown,
  runLumaChaosVerification,
} from './chaos-verifier.js';

function parseArg(args: string[], flag: string): string | undefined {
  const idx = args.indexOf(flag);
  if (idx === -1 || idx + 1 >= args.length) return undefined;
  return args[idx + 1];
}

async function main(): Promise<void> {
  if (!process.env.LUMA_SILENT_NIGHT) {
    process.env.LUMA_SILENT_NIGHT = '1';
  }

  const argv = process.argv.slice(2);
  const outputDir =
    parseArg(argv, '--output-dir') ??
    path.resolve(process.cwd(), '.data', 'chaos-verify-latest');
  const jsonOut = parseArg(argv, '--json-out');
  const mdOut = parseArg(argv, '--md-out');
  const quiet = argv.includes('--quiet');
  const jsonStdout = argv.includes('--json');

  const report = await runLumaChaosVerification({ outputDir });
  const markdown = formatChaosAuditMarkdown(report);

  if (jsonOut) {
    fs.mkdirSync(path.dirname(path.resolve(jsonOut)), { recursive: true });
    fs.writeFileSync(path.resolve(jsonOut), JSON.stringify(report, null, 2), 'utf8');
  }
  if (mdOut) {
    fs.mkdirSync(path.dirname(path.resolve(mdOut)), { recursive: true });
    fs.writeFileSync(path.resolve(mdOut), markdown, 'utf8');
  }

  if (!quiet) {
    if (jsonStdout) {
      process.stdout.write(JSON.stringify(report, null, 2) + '\n');
    } else {
      process.stdout.write(markdown + '\n');
    }
  }

  if (!report.allPassed) {
    process.exitCode = 1;
  }
}

void main();
