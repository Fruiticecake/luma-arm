function normalizeGlob(pattern: string): string {
  return pattern.trim().replaceAll('\\', '/').replace(/^\.\//, '');
}

function getPrefix(pattern: string): { prefix: string; isWildcard: boolean } {
  const norm = normalizeGlob(pattern);
  const starIdx = norm.indexOf('*');
  if (starIdx === -1) {
    return { prefix: norm, isWildcard: false };
  }
  return { prefix: norm.slice(0, starIdx), isWildcard: true };
}

/**
 * Checks whether two scope glob patterns may touch overlapping files.
 * Mirrors @oxgeneral/orch's prefix-based scope overlap semantics.
 */
export function scopePatternsOverlap(a: string, b: string): boolean {
  const pa = getPrefix(a);
  const pb = getPrefix(b);

  if (!pa.prefix || !pb.prefix) return true;
  if (pa.prefix === pb.prefix) return true;

  if (pa.isWildcard && pb.prefix.startsWith(pa.prefix)) return true;
  if (pb.isWildcard && pa.prefix.startsWith(pb.prefix)) return true;

  if (pa.prefix.endsWith('/') && pb.prefix.startsWith(pa.prefix)) return true;
  if (pb.prefix.endsWith('/') && pa.prefix.startsWith(pb.prefix)) return true;

  return false;
}

export function scopesOverlap(a?: readonly string[], b?: readonly string[]): boolean {
  if (!a?.length || !b?.length) return false;
  for (const pa of a) {
    for (const pb of b) {
      if (scopePatternsOverlap(pa, pb)) return true;
    }
  }
  return false;
}

/**
 * Tracks active task scopes for immediate lock conflict inspection and queueing visibility.
 */
export class ScopeLockManager {
  private readonly active = new Map<string, string[]>();

  public canAcquire(taskId: string, scopes: readonly string[]): { ok: boolean; conflictTaskId?: string } {
    for (const [holderId, holderScopes] of this.active.entries()) {
      if (holderId === taskId) continue;
      if (scopesOverlap(scopes, holderScopes)) {
        return { ok: false, conflictTaskId: holderId };
      }
    }
    return { ok: true };
  }

  public tryAcquire(taskId: string, scopes: readonly string[]): { ok: boolean; conflictTaskId?: string } {
    const check = this.canAcquire(taskId, scopes);
    if (!check.ok) return check;
    this.active.set(taskId, [...scopes]);
    return { ok: true };
  }

  public release(taskId: string): void {
    this.active.delete(taskId);
  }

  public getActiveLocks(): Array<{ taskId: string; scopes: string[] }> {
    return [...this.active.entries()].map(([taskId, scopes]) => ({ taskId, scopes: [...scopes] }));
  }
}
