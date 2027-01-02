import fs from 'node:fs';
import path from 'node:path';
import {
  formatRehearsalMarkdownReport,
  StageRehearsalDirector,
} from './rehearsal-director.js';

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
    path.resolve(process.cwd(), '.data', 'rehearsal-latest');
  const outputZstPath = parseArg(argv, '--zst-out');
  const jsonOutPath = parseArg(argv, '--json-out');
  const mdOutPath = parseArg(argv, '--md-out');
  const demoWorkspacePath = parseArg(argv, '--demo-workspace');
  const quiet = argv.includes('--quiet');
  const jsonStdout = argv.includes('--json');

  const director = new StageRehearsalDirector({
    demoWorkspacePath,
    outputDir,
    outputZstPath,
  });

  const report = await director.runRehearsal();
  const markdown = formatRehearsalMarkdownReport(report);

  if (jsonOutPath) {
    fs.mkdirSync(path.dirname(path.resolve(jsonOutPath)), { recursive: true });
    fs.writeFileSync(path.resolve(jsonOutPath), JSON.stringify(report, null, 2), 'utf8');
  }
  if (mdOutPath) {
    fs.mkdirSync(path.dirname(path.resolve(mdOutPath)), { recursive: true });
    fs.writeFileSync(path.resolve(mdOutPath), markdown, 'utf8');
  }

  if (!quiet) {
    if (jsonStdout) {
      process.stdout.write(JSON.stringify(report, null, 2) + '\n');
    } else {
      process.stdout.write(markdown + '\n');
    }
  }

  if (!report.allActsPassed) {
    process.exitCode = 1;
  }
}

void main();
