import fs from 'node:fs';
import path from 'node:path';
import type { RuntimeProfile } from '@luma/contracts';

export interface WorkspaceProfileGuardOptions {
  profile: RuntimeProfile;
  workspacePath?: string;
  demoWorkspacePath?: string;
  /** Optional home workspace path strictly for redaction when running in stage-demo mode. */
  redactHomePath?: string;
}

const SECRET_PATTERNS: readonly RegExp[] = [
  /sk-[A-Za-z0-9_-]{8,}/g,
  /Bearer\s+[A-Za-z0-9._~+/=-]{8,}/gi,
];

function normalizeForComparison(p: string): string {
  const resolved = path.resolve(p);
  return process.platform === 'win32' ? resolved.toLowerCase() : resolved;
}

function isWithinRoot(root: string, candidate: string): boolean {
  const normRoot = normalizeForComparison(root);
  const normCandidate = normalizeForComparison(candidate);
  if (normCandidate === normRoot) return true;
  const rootWithSep = normRoot.endsWith(path.sep) ? normRoot : normRoot + path.sep;
  return normCandidate.startsWith(rootWithSep);
}

export class WorkspaceProfileGuard {
  public readonly profile: RuntimeProfile;
  public readonly rootDir: string;
  private readonly realRootDir: string;
  private readonly redactPaths: string[] = [];

  constructor(opts: WorkspaceProfileGuardOptions) {
    this.profile = opts.profile;

    if (opts.profile === 'stage-demo') {
      const target = opts.demoWorkspacePath ?? opts.workspacePath;
      if (!target) {
        throw new Error('stage-demo profile requires demoWorkspacePath');
      }
      this.rootDir = path.resolve(target);
      if (opts.redactHomePath) {
        this.addRedactPath(opts.redactHomePath);
      }
    } else {
      if (!opts.workspacePath || !opts.workspacePath.trim()) {
        throw new Error('home profile requires an explicit workspacePath (--workspace or LUMA_HOME_WORKSPACE)');
      }
      this.rootDir = path.resolve(opts.workspacePath);
      this.addRedactPath(this.rootDir);
    }

    if (!fs.existsSync(this.rootDir)) {
      throw new Error(`Workspace root does not exist for profile "${opts.profile}": ${this.profile === 'stage-demo' ? this.rootDir : '<redacted-home-workspace>'}`);
    }
    this.realRootDir = fs.realpathSync(this.rootDir);
    if (opts.profile === 'home') {
      this.addRedactPath(this.realRootDir);
    }
  }

  private addRedactPath(p: string): void {
    const resolved = path.resolve(p);
    const variants = new Set<string>([
      resolved,
      resolved.replaceAll('\\', '/'),
      resolved.replaceAll('/', '\\'),
    ]);
    for (const v of variants) {
      if (v && !this.redactPaths.includes(v)) {
        this.redactPaths.push(v);
      }
    }
  }

  /**
   * Resolves a workspace-relative path safely inside the jailed root, blocking
   * traversal (`..`), absolute escapes, and symlink escapes.
   */
  public resolveSafePath(relPath: string): string {
    if (!relPath || typeof relPath !== 'string') {
      throw new Error('Relative path must be a non-empty string');
    }
    if (path.isAbsolute(relPath)) {
      throw new Error('Absolute paths are forbidden inside WorkspaceProfileGuard');
    }

    const candidate = path.resolve(this.realRootDir, relPath);
    if (!isWithinRoot(this.realRootDir, candidate)) {
      throw new Error('Path traversal outside workspace root is forbidden');
    }

    if (fs.existsSync(candidate)) {
      const realCandidate = fs.realpathSync(candidate);
      if (!isWithinRoot(this.realRootDir, realCandidate)) {
        throw new Error('Symlink escape outside workspace root is forbidden');
      }
      return realCandidate;
    }

    // Walk up to verify the nearest existing ancestor is not a symlink escaping root.
    let ancestor = path.dirname(candidate);
    while (!fs.existsSync(ancestor)) {
      const parent = path.dirname(ancestor);
      if (parent === ancestor) break;
      ancestor = parent;
    }
    if (fs.existsSync(ancestor)) {
      const realAncestor = fs.realpathSync(ancestor);
      if (!isWithinRoot(this.realRootDir, realAncestor)) {
        throw new Error('Ancestor symlink escape outside workspace root is forbidden');
      }
    }
    return candidate;
  }

  public toRelativePath(absPath: string): string {
    const rel = path.relative(this.realRootDir, absPath);
    return rel.replaceAll('\\', '/');
  }

  public redactText(text: string): string {
    let out = text;
    for (const pattern of SECRET_PATTERNS) {
      out = out.replace(pattern, (match) =>
        match.toLowerCase().startsWith('bearer ') ? 'Bearer [REDACTED]' : '[REDACTED_KEY]',
      );
    }
    for (const sensitive of this.redactPaths) {
      const escaped = sensitive.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
      const re = new RegExp(escaped, process.platform === 'win32' ? 'gi' : 'g');
      out = out.replace(re, '<workspace>');
    }
    return out;
  }

  public getPublicRootLabel(): string {
    return this.profile === 'stage-demo' ? 'examples/demo-workspace' : '<home-workspace>';
  }
}
