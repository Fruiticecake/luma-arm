import fs from 'node:fs';
import path from 'node:path';
import type { WorkspaceProfileGuard } from './profile-guard.js';

export interface NoteSearchOptions {
  maxResults?: number;
  maxExcerptChars?: number;
}

export interface NoteSearchHit {
  path: string;
  title: string;
  score: number;
  excerpt: string;
}

const SKIP_DIRS = new Set(['.git', 'node_modules', '.orchestry', '.data', 'dist', 'build']);

const L1_BOARD_CANDIDATES = [
  '00_工作台/当前看板.md',
  '当前看板.md',
  'README.md',
];

const L1_PRINCIPLES_CANDIDATES = [
  '11_人生与日常/个人原则与方式.md',
  '01_原则与约定/协作原则.md',
];

/** Truncates UTF-8 text cleanly without splitting a multi-byte character. */
export function truncateUtf8Bytes(input: string, maxBytes: number): string {
  if (maxBytes <= 0) return '';
  if (Buffer.byteLength(input, 'utf8') <= maxBytes) return input;

  const suffix = '\n…[truncated]';
  const suffixBytes = Buffer.byteLength(suffix, 'utf8');
  const budget = Math.max(0, maxBytes - suffixBytes);

  let used = 0;
  let out = '';
  for (const ch of input) {
    const chBytes = Buffer.byteLength(ch, 'utf8');
    if (used + chBytes > budget) break;
    out += ch;
    used += chBytes;
  }
  return out + suffix;
}

function tokenizeQuery(query: string): string[] {
  const cleaned = query
    .toLowerCase()
    .replace(/[\p{P}\p{S}]+/gu, ' ')
    .trim();
  if (!cleaned) return [];
  const rawTokens = cleaned.split(/\s+/).filter(Boolean);
  const tokens = new Set<string>(rawTokens);

  // Add CJK bigrams for natural Chinese phrase matching without external segmenters.
  for (const tok of rawTokens) {
    if (/[\u4e00-\u9fff]/.test(tok) && tok.length >= 2) {
      for (let i = 0; i <= tok.length - 2; i++) {
        tokens.add(tok.slice(i, i + 2));
      }
    }
  }
  return [...tokens];
}

function extractTitle(content: string, relPath: string): string {
  const match = content.match(/^#\s+(.+)$/m);
  if (match && match[1]) return match[1].trim();
  return path.posix.basename(relPath, '.md');
}

function extractBestExcerpt(content: string, tokens: string[], maxChars: number): string {
  const lines = content.split(/\r?\n/);
  let bestLineIdx = 0;
  let bestHits = -1;

  for (let i = 0; i < lines.length; i++) {
    const lower = lines[i].toLowerCase();
    let hits = 0;
    for (const tok of tokens) {
      if (lower.includes(tok)) hits++;
    }
    if (hits > bestHits) {
      bestHits = hits;
      bestLineIdx = i;
    }
  }

  const start = Math.max(0, bestLineIdx - 1);
  const end = Math.min(lines.length, bestLineIdx + 3);
  const snippet = lines.slice(start, end).join(' ').replace(/\s+/g, ' ').trim();
  if (snippet.length <= maxChars) return snippet;
  return snippet.slice(0, Math.max(0, maxChars - 1)) + '…';
}

export class MarkdownMemoryEngine {
  private readonly guard: WorkspaceProfileGuard;

  constructor(guard: WorkspaceProfileGuard) {
    this.guard = guard;
  }

  private readFirstExisting(candidates: readonly string[]): { relPath: string; content: string } | null {
    for (const rel of candidates) {
      try {
        const full = this.guard.resolveSafePath(rel);
        if (fs.existsSync(full) && fs.statSync(full).isFile()) {
          return {
            relPath: rel,
            content: fs.readFileSync(full, 'utf8'),
          };
        }
      } catch {
        // Skip invalid candidate paths safely.
      }
    }
    return null;
  }

  /**
   * Builds the <= 5 KB L1 hot memory digest injected into MOSS-Live session.update.instructions.
   */
  public extractL1Summary(maxBytes = 5120): string {
    const parts: string[] = [
      `[工作区 Profile: ${this.guard.profile} | 根目录: ${this.guard.getPublicRootLabel()}]`,
    ];

    const board = this.readFirstExisting(L1_BOARD_CANDIDATES);
    if (board) {
      parts.push(`\n## 活跃看板（${board.relPath}）\n${board.content.trim()}`);
    }

    const principles = this.readFirstExisting(L1_PRINCIPLES_CANDIDATES);
    if (principles) {
      const compact = truncateUtf8Bytes(principles.content.trim(), 1200);
      parts.push(`\n## 核心原则摘要（${principles.relPath}）\n${compact}`);
    }

    const combined = this.guard.redactText(parts.join('\n').trim());
    return truncateUtf8Bytes(combined, maxBytes);
  }

  private walkMarkdownFiles(dirAbs: string, out: string[]): void {
    let entries: fs.Dirent[];
    try {
      entries = fs.readdirSync(dirAbs, { withFileTypes: true });
    } catch {
      return;
    }

    for (const entry of entries) {
      if (SKIP_DIRS.has(entry.name)) continue;
      const abs = path.join(dirAbs, entry.name);
      if (entry.isDirectory()) {
        this.walkMarkdownFiles(abs, out);
      } else if (entry.isFile() && entry.name.toLowerCase().endsWith('.md')) {
        // Validate against symlink escape before indexing.
        try {
          const rel = this.guard.toRelativePath(abs);
          const safe = this.guard.resolveSafePath(rel);
          out.push(safe);
        } catch {
          // Ignore escaping symlink targets.
        }
      }
    }
  }

  public readWorkspaceNote(query: string, opts: NoteSearchOptions = {}): NoteSearchHit[] {
    const maxResults = opts.maxResults ?? 5;
    const maxExcerptChars = opts.maxExcerptChars ?? 220;
    const tokens = tokenizeQuery(query);
    if (tokens.length === 0) return [];

    const files: string[] = [];
    this.walkMarkdownFiles(this.guard.rootDir, files);

    const lowerPhrase = query.trim().toLowerCase();
    const hits: NoteSearchHit[] = [];

    for (const absPath of files) {
      let content: string;
      try {
        content = fs.readFileSync(absPath, 'utf8');
      } catch {
        continue;
      }

      const relPath = this.guard.toRelativePath(absPath);
      const title = extractTitle(content, relPath);
      const lowerPath = relPath.toLowerCase();
      const lowerTitle = title.toLowerCase();
      const lowerBody = content.toLowerCase();

      let score = 0;
      if (lowerPhrase && lowerBody.includes(lowerPhrase)) score += 10;
      if (lowerPhrase && lowerTitle.includes(lowerPhrase)) score += 15;
      if (lowerPhrase && lowerPath.includes(lowerPhrase)) score += 12;

      for (const tok of tokens) {
        if (lowerPath.includes(tok)) score += 4;
        if (lowerTitle.includes(tok)) score += 6;
        if (lowerBody.includes(tok)) score += 2;
      }

      if (score <= 0) continue;

      // Down-rank historical archives so active notes surface first.
      if (relPath.startsWith('99_归档/') || relPath.includes('/归档/')) {
        score *= 0.4;
      }

      const excerpt = this.guard.redactText(extractBestExcerpt(content, tokens, maxExcerptChars));
      hits.push({
        path: relPath,
        title: this.guard.redactText(title),
        score: Number(score.toFixed(2)),
        excerpt,
      });
    }

    hits.sort((a, b) => b.score - a.score || a.path.localeCompare(b.path));
    return hits.slice(0, maxResults);
  }
}
