import { DatabaseSync } from 'node:sqlite';
import type {
  DeskObjectEntry,
  DeskObjectsMsg,
  SceneStateMsg,
  SkillDomainEvent,
} from '@luma/contracts';

export type CoordMapper = (uNorm: number, vNorm: number) => { x_mm: number; y_mm: number; z_mm?: number };

export interface DeskMemoryStoreOptions {
  /** File path for SQLite database, or ":memory:" for ephemeral/test usage. */
  dbPath?: string;
  /** Minimum XY movement in mm before recording a history displacement. */
  debounceMm?: number;
  /** Consecutive missing frames before an object is marked absent (last pose preserved). */
  absenceFrames?: number;
  /** Missing duration in ms before an object is marked absent (last pose preserved). */
  absenceMs?: number;
}

export interface DeskObjectRecord {
  label: string;
  x_mm: number;
  y_mm: number;
  z_mm: number;
  confidence: number;
  present: boolean;
  first_seen_ms: number;
  last_seen_ms: number;
}

export interface DeskActivitySummary {
  readingMinutes: number;
  tidyCount: number;
  tidyItemsTotal: number;
  safetyTrips: number;
}

export interface DeskMemoryQueryResult {
  query: string;
  objects: DeskObjectRecord[];
  activity: DeskActivitySummary;
  spokenSummary: string;
}

const BILINGUAL_ALIAS_GROUPS: readonly (readonly string[])[] = [
  ['orange_bottle', 'bottle', '橙色瓶子', '橙瓶', '瓶子', '水瓶', '饮料瓶'],
  ['phone', 'cellphone', 'smartphone', '手机'],
  ['book', 'textbook', '书', '书本', '书籍', '读物'],
  ['cup', 'mug', '杯子', '水杯', '马克杯'],
  ['laptop', 'notebook', '笔记本', '电脑', '笔记本电脑'],
  ['pen', 'pencil', '笔', '签字笔'],
  ['glasses', '眼镜'],
];

const LABEL_DISPLAY_ZH: Record<string, string> = {
  orange_bottle: '橙色瓶子',
  bottle: '瓶子',
  phone: '手机',
  book: '书本',
  cup: '杯子',
  laptop: '笔记本',
  pen: '笔',
  glasses: '眼镜',
};

function expandQueryAliases(query: string): string[] {
  const lower = query.toLowerCase().trim();
  const terms = new Set<string>();
  if (lower) terms.add(lower);

  for (const group of BILINGUAL_ALIAS_GROUPS) {
    const matched = group.some((alias) => lower.includes(alias.toLowerCase()));
    if (matched) {
      for (const alias of group) terms.add(alias.toLowerCase());
    }
  }
  return [...terms];
}

function isActivityQuery(query: string): boolean {
  return /(看书|阅读|伴读|学习|多久|整理|收拾|安全|熔断|异常|今天|今日|reading|tidy|safety|today)/i.test(
    query,
  );
}

export function defaultDeskCoordMapper(uNorm: number, vNorm: number): { x_mm: number; y_mm: number; z_mm: number } {
  // Simple normalized fallback projection when no calibrated homography mapper is injected.
  const x_mm = 120 + (1 - vNorm) * 280;
  const y_mm = (0.5 - uNorm) * 320;
  return { x_mm: Math.round(x_mm * 10) / 10, y_mm: Math.round(y_mm * 10) / 10, z_mm: 0 };
}

export class DeskMemoryStore {
  private readonly db: DatabaseSync;
  private readonly debounceMm: number;
  private readonly absenceFrames: number;
  private readonly absenceMs: number;
  private readonly missingFrameCounts = new Map<string, number>();
  private readingActiveStartMs: number | null = null;
  private closed = false;

  constructor(opts: DeskMemoryStoreOptions = {}) {
    this.db = new DatabaseSync(opts.dbPath ?? ':memory:');
    this.debounceMm = opts.debounceMm ?? 15;
    this.absenceFrames = opts.absenceFrames ?? 2;
    this.absenceMs = opts.absenceMs ?? 5000;
    this.initSchema();
  }

  private initSchema(): void {
    this.db.exec(`
      CREATE TABLE IF NOT EXISTS desk_objects (
        label TEXT PRIMARY KEY,
        x_mm REAL NOT NULL,
        y_mm REAL NOT NULL,
        z_mm REAL NOT NULL DEFAULT 0,
        confidence REAL NOT NULL,
        present INTEGER NOT NULL DEFAULT 1,
        first_seen_ms INTEGER NOT NULL,
        last_seen_ms INTEGER NOT NULL
      );

      CREATE TABLE IF NOT EXISTS desk_object_history (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        label TEXT NOT NULL,
        x_mm REAL NOT NULL,
        y_mm REAL NOT NULL,
        z_mm REAL NOT NULL DEFAULT 0,
        confidence REAL NOT NULL,
        event TEXT NOT NULL,
        timestamp_ms INTEGER NOT NULL
      );

      CREATE TABLE IF NOT EXISTS embodied_events (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        kind TEXT NOT NULL,
        timestamp_ms INTEGER NOT NULL,
        duration_ms INTEGER NOT NULL DEFAULT 0,
        count INTEGER NOT NULL DEFAULT 0,
        detail TEXT NOT NULL DEFAULT ''
      );
    `);
  }

  public ingestDeskObjects(msg: DeskObjectsMsg, coordMapper: CoordMapper = defaultDeskCoordMapper): void {
    const seenLabels = new Set<string>();
    const selectStmt = this.db.prepare(
      'SELECT label, x_mm, y_mm, z_mm, confidence, present, first_seen_ms, last_seen_ms FROM desk_objects WHERE label = ?',
    );
    const insertStmt = this.db.prepare(`
      INSERT INTO desk_objects (label, x_mm, y_mm, z_mm, confidence, present, first_seen_ms, last_seen_ms)
      VALUES (?, ?, ?, ?, ?, 1, ?, ?)
    `);
    const updateStmt = this.db.prepare(`
      UPDATE desk_objects
      SET x_mm = ?, y_mm = ?, z_mm = ?, confidence = ?, present = 1, last_seen_ms = ?
      WHERE label = ?
    `);
    const historyStmt = this.db.prepare(`
      INSERT INTO desk_object_history (label, x_mm, y_mm, z_mm, confidence, event, timestamp_ms)
      VALUES (?, ?, ?, ?, ?, ?, ?)
    `);

    for (const item of msg.items) {
      this.upsertObjectItem(item, msg.timestamp_ms, coordMapper, seenLabels, selectStmt, insertStmt, updateStmt, historyStmt);
    }

    // Track missing objects and mark absent after threshold WITHOUT erasing last-seen pose.
    const presentRows = this.db
      .prepare('SELECT label, x_mm, y_mm, z_mm, confidence, last_seen_ms FROM desk_objects WHERE present = 1')
      .all() as Array<{
      label: string;
      x_mm: number;
      y_mm: number;
      z_mm: number;
      confidence: number;
      last_seen_ms: number;
    }>;

    const markAbsentStmt = this.db.prepare('UPDATE desk_objects SET present = 0 WHERE label = ?');

    for (const row of presentRows) {
      if (seenLabels.has(row.label)) {
        this.missingFrameCounts.delete(row.label);
        continue;
      }
      const misses = (this.missingFrameCounts.get(row.label) ?? 0) + 1;
      this.missingFrameCounts.set(row.label, misses);
      const elapsedMs = msg.timestamp_ms - Number(row.last_seen_ms);
      if (misses >= this.absenceFrames || elapsedMs >= this.absenceMs) {
        markAbsentStmt.run(row.label);
        historyStmt.run(
          row.label,
          row.x_mm,
          row.y_mm,
          row.z_mm,
          row.confidence,
          'disappeared',
          msg.timestamp_ms,
        );
        this.missingFrameCounts.delete(row.label);
      }
    }
  }

  private upsertObjectItem(
    item: DeskObjectEntry,
    timestampMs: number,
    coordMapper: CoordMapper,
    seenLabels: Set<string>,
    selectStmt: ReturnType<DatabaseSync['prepare']>,
    insertStmt: ReturnType<DatabaseSync['prepare']>,
    updateStmt: ReturnType<DatabaseSync['prepare']>,
    historyStmt: ReturnType<DatabaseSync['prepare']>,
  ): void {
    const label = item.label.trim().toLowerCase();
    if (!label) return;
    seenLabels.add(label);

    const mapped =
      typeof item.x_mm === 'number' && typeof item.y_mm === 'number'
        ? { x_mm: item.x_mm, y_mm: item.y_mm, z_mm: item.z_mm ?? 0 }
        : coordMapper(item.u_norm, item.v_norm);

    const zMm = mapped.z_mm ?? 0;
    const existing = selectStmt.get(label) as
      | {
          label: string;
          x_mm: number;
          y_mm: number;
          z_mm: number;
          confidence: number;
          present: number;
          first_seen_ms: number;
          last_seen_ms: number;
        }
      | undefined;

    if (!existing) {
      insertStmt.run(label, mapped.x_mm, mapped.y_mm, zMm, item.confidence, timestampMs, timestampMs);
      historyStmt.run(label, mapped.x_mm, mapped.y_mm, zMm, item.confidence, 'appeared', timestampMs);
      return;
    }

    const dx = mapped.x_mm - Number(existing.x_mm);
    const dy = mapped.y_mm - Number(existing.y_mm);
    const dist = Math.hypot(dx, dy);
    const wasAbsent = Number(existing.present) === 0;

    if (wasAbsent || dist >= this.debounceMm) {
      updateStmt.run(mapped.x_mm, mapped.y_mm, zMm, item.confidence, timestampMs, label);
      historyStmt.run(
        label,
        mapped.x_mm,
        mapped.y_mm,
        zMm,
        item.confidence,
        wasAbsent ? 'reappeared' : 'moved',
        timestampMs,
      );
    } else {
      // Spatial debounce: preserve stabilized coordinates while updating timestamp and confidence.
      updateStmt.run(existing.x_mm, existing.y_mm, existing.z_mm, item.confidence, timestampMs, label);
    }
  }

  public ingestSceneState(msg: SceneStateMsg): void {
    if (msg.reading_debounced) {
      if (this.readingActiveStartMs === null) {
        this.readingActiveStartMs = msg.timestamp_ms;
      }
    } else if (this.readingActiveStartMs !== null) {
      const durationMs = Math.max(0, msg.timestamp_ms - this.readingActiveStartMs);
      this.readingActiveStartMs = null;
      if (durationMs > 0) {
        this.insertEvent('reading_session', msg.timestamp_ms, durationMs, 1, `lux=${msg.ambient_lux}`);
      }
    }
  }

  public ingestSkillEvent(event: SkillDomainEvent): void {
    switch (event.kind) {
      case 'reading_session':
        this.insertEvent('reading_session', event.timestamp_ms, event.duration_ms, 1, event.detail ?? '');
        break;
      case 'tidy_desk':
        this.insertEvent('tidy_desk', event.timestamp_ms, 0, event.items_moved, event.status);
        break;
      case 'safety_trip':
        this.insertEvent('safety_trip', event.timestamp_ms, 0, 1, `${event.code}: ${event.detail ?? ''}`.trim());
        break;
      case 'spotlight_point':
        this.insertEvent(
          'spotlight_point',
          event.timestamp_ms,
          event.ttl_ms,
          1,
          `(${event.x_mm}, ${event.y_mm})`,
        );
        break;
      case 'holding_object':
        this.insertEvent(
          'holding_object',
          event.timestamp_ms,
          0,
          event.holding ? 1 : 0,
          event.label ?? '',
        );
        break;
    }
  }

  private insertEvent(
    kind: string,
    timestampMs: number,
    durationMs: number,
    count: number,
    detail: string,
  ): void {
    this.db
      .prepare('INSERT INTO embodied_events (kind, timestamp_ms, duration_ms, count, detail) VALUES (?, ?, ?, ?, ?)')
      .run(kind, timestampMs, durationMs, count, detail);
  }

  public getAllObjects(): DeskObjectRecord[] {
    const rows = this.db
      .prepare(
        'SELECT label, x_mm, y_mm, z_mm, confidence, present, first_seen_ms, last_seen_ms FROM desk_objects ORDER BY last_seen_ms DESC',
      )
      .all() as Array<{
      label: string;
      x_mm: number;
      y_mm: number;
      z_mm: number;
      confidence: number;
      present: number;
      first_seen_ms: number;
      last_seen_ms: number;
    }>;

    return rows.map((row) => ({
      label: row.label,
      x_mm: Number(row.x_mm),
      y_mm: Number(row.y_mm),
      z_mm: Number(row.z_mm),
      confidence: Number(row.confidence),
      present: Number(row.present) === 1,
      first_seen_ms: Number(row.first_seen_ms),
      last_seen_ms: Number(row.last_seen_ms),
    }));
  }

  public getActivitySummary(sinceMs = 0, nowMs?: number): DeskActivitySummary {
    const rows = this.db
      .prepare('SELECT kind, duration_ms, count FROM embodied_events WHERE timestamp_ms >= ?')
      .all(sinceMs) as Array<{ kind: string; duration_ms: number; count: number }>;

    let readingMs = 0;
    let tidyCount = 0;
    let tidyItemsTotal = 0;
    let safetyTrips = 0;

    for (const row of rows) {
      if (row.kind === 'reading_session') readingMs += Number(row.duration_ms);
      if (row.kind === 'tidy_desk') {
        tidyCount += 1;
        tidyItemsTotal += Number(row.count);
      }
      if (row.kind === 'safety_trip') safetyTrips += 1;
    }

    if (this.readingActiveStartMs !== null && typeof nowMs === 'number' && nowMs > this.readingActiveStartMs) {
      readingMs += nowMs - this.readingActiveStartMs;
    }

    return {
      readingMinutes: Math.round((readingMs / 60000) * 10) / 10,
      tidyCount,
      tidyItemsTotal,
      safetyTrips,
    };
  }

  public queryDeskMemory(query: string, nowMs?: number): DeskMemoryQueryResult {
    const allObjects = this.getAllObjects();
    const terms = expandQueryAliases(query);

    const objects = allObjects.filter((obj) => {
      const lowerLabel = obj.label.toLowerCase();
      return terms.some((t) => lowerLabel.includes(t) || t.includes(lowerLabel));
    });

    const activity = this.getActivitySummary(0, nowMs);
    const wantsActivity = isActivityQuery(query);

    const spokenParts: string[] = [];
    if (objects.length > 0) {
      const obj = objects[0];
      const name = LABEL_DISPLAY_ZH[obj.label] ?? obj.label;
      const status = obj.present ? '目前在桌面上' : '当前已被移走或遮挡，最后记录';
      spokenParts.push(`${name}${status}坐标约 (${Math.round(obj.x_mm)}, ${Math.round(obj.y_mm)}) mm`);
    }
    if (wantsActivity || objects.length === 0) {
      spokenParts.push(
        `累计伴读 ${activity.readingMinutes} 分钟，整理 ${activity.tidyCount} 次（共 ${activity.tidyItemsTotal} 件物品），安全触发 ${activity.safetyTrips} 次`,
      );
    }

    return {
      query,
      objects,
      activity,
      spokenSummary: spokenParts.join('；') + '。',
    };
  }

  public close(): void {
    if (this.closed) return;
    this.closed = true;
    this.db.close();
  }
}
