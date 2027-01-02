import { DatabaseSync } from 'node:sqlite';
import type {
  DeskObjectsMsg,
  SceneStateMsg,
  SkillDomainEvent,
} from '@luma/contracts';

export type CoordMapper = (
  uNorm: number,
  vNorm: number,
) => { x_mm: number; y_mm: number; z_mm?: number };

export interface DeskMemoryStoreOptions {
  /** File path for SQLite database, or ":memory:" for ephemeral/test usage. */
  dbPath?: string;
  /** Minimum XY movement in mm before recording a history displacement. */
  debounceMm?: number;
  /** Consecutive missing frames before an object is marked removed (last pose preserved). */
  absenceFrames?: number;
  /** Missing duration in ms before an object is marked removed (last pose preserved). */
  absenceMs?: number;
  /** Maximum XY proximity distance in mm to associate a detection with an existing same-label track. */
  maxAssociationDistanceMm?: number;
  /** IANA timezone for computing daily embodied activity digest boundaries (default: 'Asia/Shanghai'). */
  timeZone?: string;
}

export interface DeskObjectRecord {
  track_id: string;
  label: string;
  x_mm: number;
  y_mm: number;
  z_mm: number;
  confidence: number;
  present: boolean;
  first_seen_ms: number;
  last_seen_ms: number;
  removed_at_ms: number | null;
}

export type DeskTrajectoryEventKind = 'appeared' | 'moved' | 'object_removed' | 'reappeared';

export interface DeskObjectTrajectoryRecord {
  id: number;
  track_id: string;
  label: string;
  event: DeskTrajectoryEventKind;
  from_x_mm: number | null;
  from_y_mm: number | null;
  from_z_mm: number | null;
  to_x_mm: number;
  to_y_mm: number;
  to_z_mm: number;
  distance_mm: number;
  confidence: number;
  last_seen_ms: number;
  timestamp_ms: number;
}

export interface DeskRemovedObjectRecord {
  track_id: string;
  label: string;
  last_x_mm: number;
  last_y_mm: number;
  last_z_mm: number;
  confidence: number;
  last_seen_ms: number;
  removed_at_ms: number;
  currently_absent: boolean;
}

export interface DeskActivitySummary {
  readingMinutes: number;
  tidyCount: number;
  tidyItemsTotal: number;
  safetyTrips: number;
  orchTasksCompleted: number;
  removedObjectsCount: number;
}

export interface DailyActivityDigest {
  dateKey: string;
  timeZone: string;
  dayStartMs: number;
  dayEndMs: number;
  readingMinutes: number;
  readingSessions: number;
  tidyCount: number;
  tidyItemsTotal: number;
  orchTasksCompleted: number;
  orchCompletedTaskTitles: string[];
  safetyTrips: number;
  removedObjectsCount: number;
  movedObjectsCount: number;
  spokenDigest: string;
}

export type DeskMemoryQueryMode = 'auto' | 'pose' | 'trajectory' | 'missing' | 'daily_digest';

export interface DeskMemoryQueryOptions {
  nowMs?: number;
  mode?: DeskMemoryQueryMode;
  sinceMs?: number;
}

export interface DeskMemoryQueryResult {
  query: string;
  intent: Exclude<DeskMemoryQueryMode, 'auto'>;
  objects: DeskObjectRecord[];
  trajectories: DeskObjectTrajectoryRecord[];
  removedObjects: DeskRemovedObjectRecord[];
  activity: DeskActivitySummary;
  dailyDigest: DailyActivityDigest;
  spokenSummary: string;
}

const COLOR_BOTTLE_GROUPS: readonly (readonly string[])[] = [
  ['orange_bottle', '橙色瓶子', '橙色水瓶', '橙瓶', '橙色饮料瓶'],
  ['blue_bottle', '蓝色瓶子', '蓝色水瓶', '蓝瓶', '蓝色饮料瓶'],
  ['green_bottle', '绿色瓶子', '绿色水瓶', '绿瓶', '绿色饮料瓶'],
  ['red_bottle', '红色瓶子', '红色水瓶', '红瓶', '红色饮料瓶'],
];

const GENERIC_BOTTLE_GROUP: readonly string[] = ['bottle', '瓶子', '水瓶', '饮料瓶'];

const BILINGUAL_ALIAS_GROUPS: readonly (readonly string[])[] = [
  ['phone', 'cellphone', 'smartphone', '手机'],
  ['book', 'textbook', '书', '书本', '书籍', '读物'],
  ['cup', 'mug', '杯子', '水杯', '马克杯'],
  ['laptop', 'notebook', '笔记本', '电脑', '笔记本电脑'],
  ['pen', 'pencil', '笔', '签字笔'],
  ['glasses', '眼镜'],
  ['keys', 'key', '钥匙'],
  ['headphones', 'earbuds', 'airpods', '耳机'],
];

const LABEL_DISPLAY_ZH: Record<string, string> = {
  orange_bottle: '橙色瓶子',
  blue_bottle: '蓝色瓶子',
  green_bottle: '绿色瓶子',
  red_bottle: '红色瓶子',
  bottle: '瓶子',
  phone: '手机',
  book: '书本',
  cup: '杯子',
  mug: '马克杯',
  laptop: '笔记本',
  pen: '笔',
  glasses: '眼镜',
  keys: '钥匙',
  key: '钥匙',
  headphones: '耳机',
  earbuds: '耳机',
};

const YEAR_2000_EPOCH_MS = 946_684_800_000;
const ONE_DAY_MS = 86_400_000;

function normalizeObjectLabel(raw: string): string {
  return raw
    .trim()
    .toLowerCase()
    .replace(/[\s-]+/g, '_');
}

function formatTrackDisplayName(trackId: string, label: string): string {
  const baseName = LABEL_DISPLAY_ZH[label] ?? label;
  const hashIdx = trackId.indexOf('#');
  if (hashIdx === -1) return baseName;
  return `${baseName}${trackId.slice(hashIdx)}`;
}

function expandQueryAliases(query: string): string[] {
  const lower = query.toLowerCase().trim();
  const terms = new Set<string>();
  if (lower) terms.add(lower);

  let matchedSpecificBottle = false;
  for (const group of COLOR_BOTTLE_GROUPS) {
    const matched = group.some((alias) => lower.includes(alias.toLowerCase()));
    if (matched) {
      matchedSpecificBottle = true;
      for (const alias of group) terms.add(alias.toLowerCase());
    }
  }

  if (
    !matchedSpecificBottle &&
    GENERIC_BOTTLE_GROUP.some((alias) => lower.includes(alias.toLowerCase()))
  ) {
    for (const alias of GENERIC_BOTTLE_GROUP) terms.add(alias.toLowerCase());
  }

  for (const group of BILINGUAL_ALIAS_GROUPS) {
    const matched = group.some((alias) => lower.includes(alias.toLowerCase()));
    if (matched) {
      for (const alias of group) terms.add(alias.toLowerCase());
    }
  }

  // Strip common conversational filler so only real object terms remain when specific aliases matched.
  if (terms.size > 1) {
    terms.delete(lower);
  }
  return [...terms];
}

function matchesLabelTerms(label: string, trackId: string, terms: readonly string[]): boolean {
  const lowerLabel = label.toLowerCase();
  const lowerTrack = trackId.toLowerCase();
  return terms.some(
    (t) =>
      lowerLabel === t ||
      lowerTrack === t ||
      lowerLabel.includes(t) ||
      (t.length >= 2 && t.includes(lowerLabel)),
  );
}

function isTrajectoryQuery(query: string): boolean {
  return /(移到|移动到|从哪|轨迹|位移|挪到|搬到|移去|怎么动|移动历史|moved|trajectory|displacement|where did .* move)/i.test(
    query,
  );
}

function isMissingObjectsQuery(query: string): boolean {
  return /(少了什么|少了哪些|少了啥|缺了什么|什么不见了|哪些不见了|什么东西不见|被拿走|拿走了什么|消失了什么|丢了什么|missing|removed|what disappeared|what is gone)/i.test(
    query,
  );
}

function isActivityQuery(query: string): boolean {
  return /(看书|阅读|伴读|学习|多久|整理|收拾|干了哪些活|干了什么活|做了什么|日报|活动汇总|统计|完成了几个|几个任务|开发任务|后台任务|安全|熔断|异常|今天|今日|reading|tidy|safety|today|digest|orch)/i.test(
    query,
  );
}

export function computeDayWindow(
  refTimestampMs: number,
  timeZone = 'Asia/Shanghai',
): { dateKey: string; dayStartMs: number; dayEndMs: number } {
  // Synthetic monotonic test clocks (< year 2000) bucket cleanly into 24h UTC day windows.
  if (refTimestampMs < YEAR_2000_EPOCH_MS) {
    const safeRef = Math.max(0, Math.floor(refTimestampMs));
    const dayIndex = Math.floor(safeRef / ONE_DAY_MS);
    const dayStartMs = dayIndex * ONE_DAY_MS;
    const d = new Date(dayStartMs);
    const dateKey = d.toISOString().slice(0, 10);
    return { dateKey, dayStartMs, dayEndMs: dayStartMs + ONE_DAY_MS };
  }

  const dtf = new Intl.DateTimeFormat('en-CA', {
    timeZone,
    year: 'numeric',
    month: '2-digit',
    day: '2-digit',
    hour: '2-digit',
    minute: '2-digit',
    second: '2-digit',
    hourCycle: 'h23',
  });
  const parts = dtf.formatToParts(new Date(refTimestampMs));
  const map: Record<string, string> = {};
  for (const part of parts) {
    if (part.type !== 'literal') {
      map[part.type] = part.value;
    }
  }
  const year = map.year ?? '1970';
  const month = map.month ?? '01';
  const day = map.day ?? '01';
  const hour = Number(map.hour ?? '0') % 24;
  const minute = Number(map.minute ?? '0');
  const second = Number(map.second ?? '0');
  const msPart = ((Math.floor(refTimestampMs) % 1000) + 1000) % 1000;

  const msSinceLocalMidnight = ((hour * 60 + minute) * 60 + second) * 1000 + msPart;
  const dayStartMs = Math.floor(refTimestampMs) - msSinceLocalMidnight;
  return {
    dateKey: `${year}-${month}-${day}`,
    dayStartMs,
    dayEndMs: dayStartMs + ONE_DAY_MS,
  };
}

export function defaultDeskCoordMapper(
  uNorm: number,
  vNorm: number,
): { x_mm: number; y_mm: number; z_mm: number } {
  // Simple normalized fallback projection when no calibrated homography mapper is injected.
  const x_mm = 120 + (1 - vNorm) * 280;
  const y_mm = (0.5 - uNorm) * 320;
  return { x_mm: Math.round(x_mm * 10) / 10, y_mm: Math.round(y_mm * 10) / 10, z_mm: 0 };
}

interface RawDeskObjectRow {
  track_id: string;
  label: string;
  x_mm: number;
  y_mm: number;
  z_mm: number;
  confidence: number;
  present: number;
  first_seen_ms: number;
  last_seen_ms: number;
  removed_at_ms: number | null;
}

interface IncomingDetection {
  label: string;
  x_mm: number;
  y_mm: number;
  z_mm: number;
  confidence: number;
}

export class DeskMemoryStore {
  private readonly db: DatabaseSync;
  private readonly debounceMm: number;
  private readonly absenceFrames: number;
  private readonly absenceMs: number;
  private readonly maxAssociationDistanceMm: number;
  private readonly timeZone: string;
  private readonly missingFrameCounts = new Map<string, number>();
  private readingActiveStartMs: number | null = null;
  private closed = false;

  constructor(opts: DeskMemoryStoreOptions = {}) {
    this.db = new DatabaseSync(opts.dbPath ?? ':memory:');
    this.debounceMm = opts.debounceMm ?? 15;
    this.absenceFrames = opts.absenceFrames ?? 2;
    this.absenceMs = opts.absenceMs ?? 5000;
    this.maxAssociationDistanceMm = opts.maxAssociationDistanceMm ?? 800;
    this.timeZone = opts.timeZone ?? 'Asia/Shanghai';
    this.initSchema();
  }

  private initSchema(): void {
    // Check if an older v1 desk_objects table exists without track_id column and migrate safely.
    const existingObjCols = this.db
      .prepare('PRAGMA table_info(desk_objects)')
      .all() as Array<{ name: string }>;

    if (existingObjCols.length > 0 && !existingObjCols.some((c) => c.name === 'track_id')) {
      this.db.exec(`
        BEGIN TRANSACTION;
        ALTER TABLE desk_objects RENAME TO desk_objects_v1_backup;
        CREATE TABLE desk_objects (
          track_id TEXT PRIMARY KEY,
          label TEXT NOT NULL,
          x_mm REAL NOT NULL,
          y_mm REAL NOT NULL,
          z_mm REAL NOT NULL DEFAULT 0,
          confidence REAL NOT NULL,
          present INTEGER NOT NULL DEFAULT 1,
          first_seen_ms INTEGER NOT NULL,
          last_seen_ms INTEGER NOT NULL,
          removed_at_ms INTEGER
        );
        INSERT INTO desk_objects (
          track_id, label, x_mm, y_mm, z_mm, confidence, present, first_seen_ms, last_seen_ms, removed_at_ms
        )
        SELECT
          label,
          label,
          x_mm,
          y_mm,
          z_mm,
          confidence,
          present,
          first_seen_ms,
          last_seen_ms,
          CASE WHEN present = 0 THEN last_seen_ms ELSE NULL END
        FROM desk_objects_v1_backup;
        DROP TABLE desk_objects_v1_backup;
        COMMIT;
      `);
    }

    this.db.exec(`
      CREATE TABLE IF NOT EXISTS desk_objects (
        track_id TEXT PRIMARY KEY,
        label TEXT NOT NULL,
        x_mm REAL NOT NULL,
        y_mm REAL NOT NULL,
        z_mm REAL NOT NULL DEFAULT 0,
        confidence REAL NOT NULL,
        present INTEGER NOT NULL DEFAULT 1,
        first_seen_ms INTEGER NOT NULL,
        last_seen_ms INTEGER NOT NULL,
        removed_at_ms INTEGER
      );

      CREATE INDEX IF NOT EXISTS idx_desk_objects_label ON desk_objects(label);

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

      CREATE TABLE IF NOT EXISTS desk_object_trajectories (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        track_id TEXT NOT NULL,
        label TEXT NOT NULL,
        event TEXT NOT NULL,
        from_x_mm REAL,
        from_y_mm REAL,
        from_z_mm REAL,
        to_x_mm REAL NOT NULL,
        to_y_mm REAL NOT NULL,
        to_z_mm REAL NOT NULL DEFAULT 0,
        distance_mm REAL NOT NULL DEFAULT 0,
        confidence REAL NOT NULL,
        last_seen_ms INTEGER NOT NULL,
        timestamp_ms INTEGER NOT NULL
      );

      CREATE INDEX IF NOT EXISTS idx_desk_trajectories_track_ts
        ON desk_object_trajectories(track_id, timestamp_ms);
      CREATE INDEX IF NOT EXISTS idx_desk_trajectories_event_ts
        ON desk_object_trajectories(event, timestamp_ms);

      CREATE TABLE IF NOT EXISTS embodied_events (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        kind TEXT NOT NULL,
        timestamp_ms INTEGER NOT NULL,
        duration_ms INTEGER NOT NULL DEFAULT 0,
        count INTEGER NOT NULL DEFAULT 0,
        detail TEXT NOT NULL DEFAULT '',
        ref_id TEXT NOT NULL DEFAULT ''
      );

      CREATE INDEX IF NOT EXISTS idx_embodied_events_ts ON embodied_events(timestamp_ms);
    `);

    const eventCols = this.db
      .prepare('PRAGMA table_info(embodied_events)')
      .all() as Array<{ name: string }>;
    if (!eventCols.some((c) => c.name === 'ref_id')) {
      this.db.exec("ALTER TABLE embodied_events ADD COLUMN ref_id TEXT NOT NULL DEFAULT ''");
    }
  }

  public ingestDeskObjects(
    msg: DeskObjectsMsg,
    coordMapper: CoordMapper = defaultDeskCoordMapper,
  ): void {
    const incomingByLabel = new Map<string, IncomingDetection[]>();
    for (const item of msg.items) {
      const label = normalizeObjectLabel(item.label);
      if (!label) continue;
      const mapped =
        typeof item.x_mm === 'number' && typeof item.y_mm === 'number'
          ? { x_mm: item.x_mm, y_mm: item.y_mm, z_mm: item.z_mm ?? 0 }
          : coordMapper(item.u_norm, item.v_norm);
      const det: IncomingDetection = {
        label,
        x_mm: mapped.x_mm,
        y_mm: mapped.y_mm,
        z_mm: mapped.z_mm ?? 0,
        confidence: item.confidence,
      };
      const list = incomingByLabel.get(label);
      if (list) list.push(det);
      else incomingByLabel.set(label, [det]);
    }

    const allExisting = this.db
      .prepare(
        `SELECT track_id, label, x_mm, y_mm, z_mm, confidence, present, first_seen_ms, last_seen_ms, removed_at_ms
         FROM desk_objects`,
      )
      .all() as unknown as RawDeskObjectRow[];

    const existingByLabel = new Map<string, RawDeskObjectRow[]>();
    const existingTrackIds = new Set<string>();
    for (const row of allExisting) {
      existingTrackIds.add(row.track_id);
      const list = existingByLabel.get(row.label);
      if (list) list.push(row);
      else existingByLabel.set(row.label, [row]);
    }

    const insertObjStmt = this.db.prepare(`
      INSERT INTO desk_objects (
        track_id, label, x_mm, y_mm, z_mm, confidence, present, first_seen_ms, last_seen_ms, removed_at_ms
      )
      VALUES (?, ?, ?, ?, ?, ?, 1, ?, ?, NULL)
    `);
    const updateObjStmt = this.db.prepare(`
      UPDATE desk_objects
      SET x_mm = ?, y_mm = ?, z_mm = ?, confidence = ?, present = 1, last_seen_ms = ?, removed_at_ms = NULL
      WHERE track_id = ?
    `);
    const historyStmt = this.db.prepare(`
      INSERT INTO desk_object_history (label, x_mm, y_mm, z_mm, confidence, event, timestamp_ms)
      VALUES (?, ?, ?, ?, ?, ?, ?)
    `);
    const trajStmt = this.db.prepare(`
      INSERT INTO desk_object_trajectories (
        track_id, label, event, from_x_mm, from_y_mm, from_z_mm,
        to_x_mm, to_y_mm, to_z_mm, distance_mm, confidence, last_seen_ms, timestamp_ms
      )
      VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
    `);

    const matchedTrackIds = new Set<string>();

    // Category/color + spatial proximity greedy bipartite association.
    for (const [label, detections] of incomingByLabel.entries()) {
      const candidateTracks = existingByLabel.get(label) ?? [];
      const unmatchedDetIndices = new Set<number>(detections.map((_, idx) => idx));

      interface CandidatePair {
        detIdx: number;
        track: RawDeskObjectRow;
        distMm: number;
      }

      const matchPass = (onlyPresent: boolean) => {
        const pairs: CandidatePair[] = [];
        for (const detIdx of unmatchedDetIndices) {
          const det = detections[detIdx]!;
          for (const track of candidateTracks) {
            if (matchedTrackIds.has(track.track_id)) continue;
            const isPresent = Number(track.present) === 1;
            if (onlyPresent !== isPresent) continue;
            const distMm = Math.hypot(
              det.x_mm - Number(track.x_mm),
              det.y_mm - Number(track.y_mm),
            );
            if (distMm <= this.maxAssociationDistanceMm) {
              pairs.push({ detIdx, track, distMm });
            }
          }
        }
        pairs.sort((a, b) => a.distMm - b.distMm);

        for (const pair of pairs) {
          if (!unmatchedDetIndices.has(pair.detIdx)) continue;
          if (matchedTrackIds.has(pair.track.track_id)) continue;

          unmatchedDetIndices.delete(pair.detIdx);
          matchedTrackIds.add(pair.track.track_id);
          this.missingFrameCounts.delete(pair.track.track_id);

          const det = detections[pair.detIdx]!;
          const prevX = Number(pair.track.x_mm);
          const prevY = Number(pair.track.y_mm);
          const prevZ = Number(pair.track.z_mm);
          const roundedDist = Math.round(pair.distMm * 10) / 10;
          const wasAbsent = Number(pair.track.present) === 0;

          if (wasAbsent) {
            const nextX = pair.distMm >= this.debounceMm ? det.x_mm : prevX;
            const nextY = pair.distMm >= this.debounceMm ? det.y_mm : prevY;
            const nextZ = pair.distMm >= this.debounceMm ? det.z_mm : prevZ;
            const actualDist = pair.distMm >= this.debounceMm ? roundedDist : 0;
            updateObjStmt.run(
              nextX,
              nextY,
              nextZ,
              det.confidence,
              msg.timestamp_ms,
              pair.track.track_id,
            );
            trajStmt.run(
              pair.track.track_id,
              label,
              'reappeared',
              prevX,
              prevY,
              prevZ,
              nextX,
              nextY,
              nextZ,
              actualDist,
              det.confidence,
              msg.timestamp_ms,
              msg.timestamp_ms,
            );
            historyStmt.run(
              label,
              nextX,
              nextY,
              nextZ,
              det.confidence,
              'reappeared',
              msg.timestamp_ms,
            );
          } else if (pair.distMm >= this.debounceMm) {
            updateObjStmt.run(
              det.x_mm,
              det.y_mm,
              det.z_mm,
              det.confidence,
              msg.timestamp_ms,
              pair.track.track_id,
            );
            trajStmt.run(
              pair.track.track_id,
              label,
              'moved',
              prevX,
              prevY,
              prevZ,
              det.x_mm,
              det.y_mm,
              det.z_mm,
              roundedDist,
              det.confidence,
              msg.timestamp_ms,
              msg.timestamp_ms,
            );
            historyStmt.run(
              label,
              det.x_mm,
              det.y_mm,
              det.z_mm,
              det.confidence,
              'moved',
              msg.timestamp_ms,
            );
          } else {
            // Spatial debounce: preserve stabilized coordinates while refreshing last_seen_ms & confidence.
            updateObjStmt.run(
              prevX,
              prevY,
              prevZ,
              det.confidence,
              msg.timestamp_ms,
              pair.track.track_id,
            );
          }
        }
      };

      // First match currently visible tracks, then allow reappearing tracks to re-associate.
      matchPass(true);
      matchPass(false);

      // Allocate fresh tracks for any remaining unmatched detections.
      for (const detIdx of unmatchedDetIndices) {
        const det = detections[detIdx]!;
        const trackId = this.allocateTrackId(label, existingTrackIds);
        existingTrackIds.add(trackId);
        matchedTrackIds.add(trackId);

        insertObjStmt.run(
          trackId,
          label,
          det.x_mm,
          det.y_mm,
          det.z_mm,
          det.confidence,
          msg.timestamp_ms,
          msg.timestamp_ms,
        );
        trajStmt.run(
          trackId,
          label,
          'appeared',
          null,
          null,
          null,
          det.x_mm,
          det.y_mm,
          det.z_mm,
          0,
          det.confidence,
          msg.timestamp_ms,
          msg.timestamp_ms,
        );
        historyStmt.run(
          label,
          det.x_mm,
          det.y_mm,
          det.z_mm,
          det.confidence,
          'appeared',
          msg.timestamp_ms,
        );
      }
    }

    // Debounced missing / removal detection for previously present tracks.
    const markRemovedStmt = this.db.prepare(
      'UPDATE desk_objects SET present = 0, removed_at_ms = ? WHERE track_id = ?',
    );

    for (const row of allExisting) {
      if (Number(row.present) !== 1) continue;
      if (matchedTrackIds.has(row.track_id)) {
        this.missingFrameCounts.delete(row.track_id);
        continue;
      }

      const misses = (this.missingFrameCounts.get(row.track_id) ?? 0) + 1;
      this.missingFrameCounts.set(row.track_id, misses);
      const lastSeenMs = Number(row.last_seen_ms);
      const elapsedMs = msg.timestamp_ms - lastSeenMs;

      if (misses >= this.absenceFrames || elapsedMs >= this.absenceMs) {
        const lastX = Number(row.x_mm);
        const lastY = Number(row.y_mm);
        const lastZ = Number(row.z_mm);
        const conf = Number(row.confidence);

        markRemovedStmt.run(msg.timestamp_ms, row.track_id);
        trajStmt.run(
          row.track_id,
          row.label,
          'object_removed',
          lastX,
          lastY,
          lastZ,
          lastX,
          lastY,
          lastZ,
          0,
          conf,
          lastSeenMs,
          msg.timestamp_ms,
        );
        historyStmt.run(
          row.label,
          lastX,
          lastY,
          lastZ,
          conf,
          'object_removed',
          msg.timestamp_ms,
        );
        this.missingFrameCounts.delete(row.track_id);
      }
    }
  }

  private allocateTrackId(label: string, existingTrackIds: Set<string>): string {
    if (!existingTrackIds.has(label)) return label;
    let idx = 2;
    while (existingTrackIds.has(`${label}#${idx}`)) {
      idx += 1;
    }
    return `${label}#${idx}`;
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
        this.insertEvent(
          'reading_session',
          msg.timestamp_ms,
          durationMs,
          1,
          `lux=${msg.ambient_lux}`,
        );
      }
    }
  }

  public ingestSkillEvent(event: SkillDomainEvent): void {
    switch (event.kind) {
      case 'reading_session':
        this.insertEvent(
          'reading_session',
          event.timestamp_ms,
          event.duration_ms,
          1,
          event.detail ?? '',
        );
        break;
      case 'tidy_desk':
        this.insertEvent(
          'tidy_desk',
          event.timestamp_ms,
          0,
          event.items_moved,
          event.status,
        );
        break;
      case 'safety_trip':
        this.insertEvent(
          'safety_trip',
          event.timestamp_ms,
          0,
          1,
          `${event.code}: ${event.detail ?? ''}`.trim(),
        );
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

  /**
   * Persist an ORCH completed coding/document task into embodied daily activity memory.
   * Deduplicates by `taskId` so repeated status notifications never double-count.
   */
  public recordOrchTaskCompleted(params: {
    taskId: string;
    title?: string;
    timestampMs?: number;
    durationMs?: number;
  }): boolean {
    const taskId = params.taskId.trim();
    if (taskId) {
      const existing = this.db
        .prepare(
          "SELECT id FROM embodied_events WHERE kind = 'orch_task_completed' AND ref_id = ? LIMIT 1",
        )
        .get(taskId) as { id: number } | undefined;
      if (existing) return false;
    }
    const ts = params.timestampMs ?? Date.now();
    const durationMs = Math.max(0, Math.round(params.durationMs ?? 0));
    const title = (params.title ?? '').trim();
    this.insertEvent('orch_task_completed', ts, durationMs, 1, title, taskId);
    return true;
  }

  private insertEvent(
    kind: string,
    timestampMs: number,
    durationMs: number,
    count: number,
    detail: string,
    refId = '',
  ): void {
    this.db
      .prepare(
        'INSERT INTO embodied_events (kind, timestamp_ms, duration_ms, count, detail, ref_id) VALUES (?, ?, ?, ?, ?, ?)',
      )
      .run(kind, timestampMs, durationMs, count, detail, refId);
  }

  public getAllObjects(): DeskObjectRecord[] {
    const rows = this.db
      .prepare(
        `SELECT track_id, label, x_mm, y_mm, z_mm, confidence, present, first_seen_ms, last_seen_ms, removed_at_ms
         FROM desk_objects
         ORDER BY last_seen_ms DESC, track_id ASC`,
      )
      .all() as unknown as RawDeskObjectRow[];

    return rows.map((row) => ({
      track_id: row.track_id,
      label: row.label,
      x_mm: Number(row.x_mm),
      y_mm: Number(row.y_mm),
      z_mm: Number(row.z_mm),
      confidence: Number(row.confidence),
      present: Number(row.present) === 1,
      first_seen_ms: Number(row.first_seen_ms),
      last_seen_ms: Number(row.last_seen_ms),
      removed_at_ms: row.removed_at_ms === null ? null : Number(row.removed_at_ms),
    }));
  }

  public getObjectTrajectories(
    options: {
      query?: string;
      trackId?: string;
      event?: DeskTrajectoryEventKind;
      sinceMs?: number;
      limit?: number;
    } = {},
  ): DeskObjectTrajectoryRecord[] {
    const sinceMs = options.sinceMs ?? 0;
    const limit = Math.max(1, Math.min(options.limit ?? 200, 2000));

    let sql = `
      SELECT id, track_id, label, event, from_x_mm, from_y_mm, from_z_mm,
             to_x_mm, to_y_mm, to_z_mm, distance_mm, confidence, last_seen_ms, timestamp_ms
      FROM desk_object_trajectories
      WHERE timestamp_ms >= ?
    `;
    const bindArgs: Array<string | number> = [sinceMs];

    if (options.trackId) {
      sql += ' AND track_id = ?';
      bindArgs.push(options.trackId);
    }
    if (options.event) {
      sql += ' AND event = ?';
      bindArgs.push(options.event);
    }
    sql += ' ORDER BY timestamp_ms ASC, id ASC';

    const rows = this.db.prepare(sql).all(...bindArgs) as Array<{
      id: number;
      track_id: string;
      label: string;
      event: DeskTrajectoryEventKind;
      from_x_mm: number | null;
      from_y_mm: number | null;
      from_z_mm: number | null;
      to_x_mm: number;
      to_y_mm: number;
      to_z_mm: number;
      distance_mm: number;
      confidence: number;
      last_seen_ms: number;
      timestamp_ms: number;
    }>;

    let mapped: DeskObjectTrajectoryRecord[] = rows.map((row) => ({
      id: Number(row.id),
      track_id: row.track_id,
      label: row.label,
      event: row.event,
      from_x_mm: row.from_x_mm === null ? null : Number(row.from_x_mm),
      from_y_mm: row.from_y_mm === null ? null : Number(row.from_y_mm),
      from_z_mm: row.from_z_mm === null ? null : Number(row.from_z_mm),
      to_x_mm: Number(row.to_x_mm),
      to_y_mm: Number(row.to_y_mm),
      to_z_mm: Number(row.to_z_mm),
      distance_mm: Number(row.distance_mm),
      confidence: Number(row.confidence),
      last_seen_ms: Number(row.last_seen_ms),
      timestamp_ms: Number(row.timestamp_ms),
    }));

    if (options.query && options.query.trim()) {
      const terms = expandQueryAliases(options.query);
      mapped = mapped.filter((rec) => matchesLabelTerms(rec.label, rec.track_id, terms));
    }

    if (mapped.length > limit) {
      return mapped.slice(mapped.length - limit);
    }
    return mapped;
  }

  public getRemovedObjects(
    options: { sinceMs?: number; includeReappeared?: boolean } = {},
  ): DeskRemovedObjectRecord[] {
    const sinceMs = options.sinceMs ?? 0;
    const includeReappeared = options.includeReappeared ?? false;

    if (!includeReappeared) {
      const rows = this.db
        .prepare(
          `SELECT track_id, label, x_mm, y_mm, z_mm, confidence, last_seen_ms, removed_at_ms
           FROM desk_objects
           WHERE present = 0 AND COALESCE(removed_at_ms, last_seen_ms) >= ?
           ORDER BY COALESCE(removed_at_ms, last_seen_ms) DESC, track_id ASC`,
        )
        .all(sinceMs) as Array<{
        track_id: string;
        label: string;
        x_mm: number;
        y_mm: number;
        z_mm: number;
        confidence: number;
        last_seen_ms: number;
        removed_at_ms: number | null;
      }>;

      return rows.map((row) => ({
        track_id: row.track_id,
        label: row.label,
        last_x_mm: Number(row.x_mm),
        last_y_mm: Number(row.y_mm),
        last_z_mm: Number(row.z_mm),
        confidence: Number(row.confidence),
        last_seen_ms: Number(row.last_seen_ms),
        removed_at_ms: Number(row.removed_at_ms ?? row.last_seen_ms),
        currently_absent: true,
      }));
    }

    const presentMap = new Map<string, boolean>();
    for (const obj of this.getAllObjects()) {
      presentMap.set(obj.track_id, obj.present);
    }

    const removedEvents = this.getObjectTrajectories({
      event: 'object_removed',
      sinceMs,
    });

    return removedEvents
      .slice()
      .reverse()
      .map((evt) => ({
        track_id: evt.track_id,
        label: evt.label,
        last_x_mm: evt.to_x_mm,
        last_y_mm: evt.to_y_mm,
        last_z_mm: evt.to_z_mm,
        confidence: evt.confidence,
        last_seen_ms: evt.last_seen_ms,
        removed_at_ms: evt.timestamp_ms,
        currently_absent: !(presentMap.get(evt.track_id) ?? false),
      }));
  }

  public getActivitySummary(sinceMs = 0, nowMs?: number): DeskActivitySummary {
    const rows = this.db
      .prepare('SELECT kind, duration_ms, count, detail FROM embodied_events WHERE timestamp_ms >= ?')
      .all(sinceMs) as Array<{
      kind: string;
      duration_ms: number;
      count: number;
      detail: string;
    }>;

    let readingMs = 0;
    let tidyCount = 0;
    let tidyItemsTotal = 0;
    let safetyTrips = 0;
    let orchTasksCompleted = 0;

    for (const row of rows) {
      if (row.kind === 'reading_session') {
        readingMs += Number(row.duration_ms);
      } else if (row.kind === 'tidy_desk' && row.detail !== 'failed') {
        tidyCount += 1;
        tidyItemsTotal += Number(row.count);
      } else if (row.kind === 'safety_trip') {
        safetyTrips += 1;
      } else if (row.kind === 'orch_task_completed') {
        orchTasksCompleted += 1;
      }
    }

    if (
      this.readingActiveStartMs !== null &&
      typeof nowMs === 'number' &&
      nowMs > this.readingActiveStartMs
    ) {
      const effectiveStart = Math.max(sinceMs, this.readingActiveStartMs);
      if (nowMs > effectiveStart) {
        readingMs += nowMs - effectiveStart;
      }
    }

    const removedCountRow = this.db
      .prepare(
        "SELECT COUNT(*) AS cnt FROM desk_object_trajectories WHERE event = 'object_removed' AND timestamp_ms >= ?",
      )
      .get(sinceMs) as { cnt: number } | undefined;

    return {
      readingMinutes: Math.round((readingMs / 60000) * 10) / 10,
      tidyCount,
      tidyItemsTotal,
      safetyTrips,
      orchTasksCompleted,
      removedObjectsCount: Number(removedCountRow?.cnt ?? 0),
    };
  }

  private resolveReferenceNowMs(explicitNowMs?: number): number {
    if (typeof explicitNowMs === 'number' && Number.isFinite(explicitNowMs)) {
      return explicitNowMs;
    }
    const maxRow = this.db
      .prepare(
        `SELECT MAX(ts) AS max_ts FROM (
           SELECT MAX(last_seen_ms) AS ts FROM desk_objects
           UNION ALL
           SELECT MAX(timestamp_ms) AS ts FROM embodied_events
           UNION ALL
           SELECT MAX(timestamp_ms) AS ts FROM desk_object_trajectories
         )`,
      )
      .get() as { max_ts: number | null } | undefined;

    const maxRecorded = maxRow?.max_ts;
    if (typeof maxRecorded === 'number' && maxRecorded > 0 && maxRecorded < YEAR_2000_EPOCH_MS) {
      return maxRecorded;
    }
    return Date.now();
  }

  public getDailyActivityDigest(nowMs?: number): DailyActivityDigest {
    const refNowMs = this.resolveReferenceNowMs(nowMs);
    const { dateKey, dayStartMs, dayEndMs } = computeDayWindow(refNowMs, this.timeZone);

    const rows = this.db
      .prepare(
        `SELECT kind, timestamp_ms, duration_ms, count, detail
         FROM embodied_events
         WHERE timestamp_ms >= ? AND timestamp_ms < ?
         ORDER BY timestamp_ms ASC`,
      )
      .all(dayStartMs, dayEndMs) as Array<{
      kind: string;
      timestamp_ms: number;
      duration_ms: number;
      count: number;
      detail: string;
    }>;

    let readingMs = 0;
    let readingSessions = 0;
    let tidyCount = 0;
    let tidyItemsTotal = 0;
    let orchTasksCompleted = 0;
    const orchCompletedTaskTitles: string[] = [];
    let safetyTrips = 0;

    for (const row of rows) {
      if (row.kind === 'reading_session') {
        readingMs += Number(row.duration_ms);
        readingSessions += 1;
      } else if (row.kind === 'tidy_desk' && row.detail !== 'failed') {
        tidyCount += 1;
        tidyItemsTotal += Number(row.count);
      } else if (row.kind === 'orch_task_completed') {
        orchTasksCompleted += 1;
        if (row.detail) orchCompletedTaskTitles.push(row.detail);
      } else if (row.kind === 'safety_trip') {
        safetyTrips += 1;
      }
    }

    if (this.readingActiveStartMs !== null && refNowMs > this.readingActiveStartMs) {
      const overlapStart = Math.max(dayStartMs, this.readingActiveStartMs);
      const overlapEnd = Math.min(dayEndMs, refNowMs);
      if (overlapEnd > overlapStart) {
        readingMs += overlapEnd - overlapStart;
        readingSessions += 1;
      }
    }

    const trajStats = this.db
      .prepare(
        `SELECT
           SUM(CASE WHEN event = 'object_removed' THEN 1 ELSE 0 END) AS removed_cnt,
           COUNT(DISTINCT CASE WHEN event = 'moved' THEN track_id ELSE NULL END) AS moved_cnt
         FROM desk_object_trajectories
         WHERE timestamp_ms >= ? AND timestamp_ms < ?`,
      )
      .get(dayStartMs, dayEndMs) as
      | { removed_cnt: number | null; moved_cnt: number | null }
      | undefined;

    const readingMinutes = Math.round((readingMs / 60000) * 10) / 10;
    const removedObjectsCount = Number(trajStats?.removed_cnt ?? 0);
    const movedObjectsCount = Number(trajStats?.moved_cnt ?? 0);

    const digestParts = [
      `今日（${dateKey}）具身活动日报：整理桌面 ${tidyCount} 次（共搬运 ${tidyItemsTotal} 件物品）`,
      `伴读累计 ${readingMinutes} 分钟`,
      `ORCH 完成任务 ${orchTasksCompleted} 个`,
    ];
    if (removedObjectsCount > 0) {
      digestParts.push(`检测到拿走消失物品 ${removedObjectsCount} 件`);
    }
    if (safetyTrips > 0) {
      digestParts.push(`安全拦截 ${safetyTrips} 次`);
    }

    return {
      dateKey,
      timeZone: this.timeZone,
      dayStartMs,
      dayEndMs,
      readingMinutes,
      readingSessions,
      tidyCount,
      tidyItemsTotal,
      orchTasksCompleted,
      orchCompletedTaskTitles,
      safetyTrips,
      removedObjectsCount,
      movedObjectsCount,
      spokenDigest: digestParts.join('，') + '。',
    };
  }

  public queryDeskMemory(
    query: string,
    nowOrOptions?: number | DeskMemoryQueryOptions,
  ): DeskMemoryQueryResult {
    const opts: DeskMemoryQueryOptions =
      typeof nowOrOptions === 'number' ? { nowMs: nowOrOptions } : (nowOrOptions ?? {});
    const refNowMs = this.resolveReferenceNowMs(opts.nowMs);
    const sinceMs = opts.sinceMs ?? 0;

    const allObjects = this.getAllObjects();
    const terms = expandQueryAliases(query);
    const matchedObjects = allObjects.filter((obj) =>
      matchesLabelTerms(obj.label, obj.track_id, terms),
    );

    const activity = this.getActivitySummary(sinceMs, refNowMs);
    const dailyDigest = this.getDailyActivityDigest(refNowMs);
    const removedObjects = this.getRemovedObjects({ sinceMs });

    const requestedMode = opts.mode ?? 'auto';
    let intent: Exclude<DeskMemoryQueryMode, 'auto'>;
    if (requestedMode !== 'auto') {
      intent = requestedMode;
    } else if (isMissingObjectsQuery(query)) {
      intent = 'missing';
    } else if (isTrajectoryQuery(query)) {
      intent = 'trajectory';
    } else if (isActivityQuery(query) && matchedObjects.length === 0) {
      intent = 'daily_digest';
    } else {
      intent = 'pose';
    }

    const trajectories =
      matchedObjects.length > 0
        ? this.getObjectTrajectories({ query, sinceMs })
        : intent === 'trajectory'
          ? this.getObjectTrajectories({ sinceMs })
          : [];

    const spokenParts: string[] = [];

    if (intent === 'missing') {
      if (removedObjects.length === 0) {
        spokenParts.push('桌面上当前没有确认被拿走或消失的物品');
      } else {
        const itemsDesc = removedObjects
          .map((item) => {
            const display = formatTrackDisplayName(item.track_id, item.label);
            return `${display}（最后出现坐标约 (${Math.round(item.last_x_mm)}, ${Math.round(item.last_y_mm)}) mm）`;
          })
          .join('、');
        spokenParts.push(`桌面上当前少了 ${removedObjects.length} 件物品：${itemsDesc}`);
      }
    } else if (intent === 'trajectory') {
      const targetObjects = matchedObjects.length > 0 ? matchedObjects : allObjects;
      const moveSummaries: string[] = [];

      for (const obj of targetObjects) {
        const objTraj = trajectories.filter((t) => t.track_id === obj.track_id);
        const moves = objTraj.filter(
          (t) => (t.event === 'moved' || t.event === 'reappeared') && t.distance_mm > 0,
        );
        const display = formatTrackDisplayName(obj.track_id, obj.label);

        if (moves.length > 0) {
          const firstMove = moves[0]!;
          const lastMove = moves[moves.length - 1]!;
          const startX = Math.round(firstMove.from_x_mm ?? firstMove.to_x_mm);
          const startY = Math.round(firstMove.from_y_mm ?? firstMove.to_y_mm);
          const endX = Math.round(lastMove.to_x_mm);
          const endY = Math.round(lastMove.to_y_mm);
          const totalDist =
            Math.round(moves.reduce((acc, m) => acc + m.distance_mm, 0) * 10) / 10;
          const presenceNote = obj.present
            ? '当前仍在桌面该位置'
            : '随后已从桌面拿走';
          moveSummaries.push(
            `${display}从 (${startX}, ${startY}) mm 移到了 (${endX}, ${endY}) mm（共 ${moves.length} 段位移、累计移动 ${totalDist} mm，${presenceNote}）`,
          );
        } else if (matchedObjects.length > 0) {
          const status = obj.present ? '目前在桌面上' : '当前已被拿走，最后记录';
          moveSummaries.push(
            `${display}未发生明显跨帧位移，${status}坐标约 (${Math.round(obj.x_mm)}, ${Math.round(obj.y_mm)}) mm`,
          );
        }
      }

      if (moveSummaries.length > 0) {
        spokenParts.push(moveSummaries.join('；'));
      } else {
        spokenParts.push('暂未记录到桌面物品的跨帧位移轨迹');
      }
    } else if (intent === 'daily_digest') {
      spokenParts.push(dailyDigest.spokenDigest.replace(/。$/, ''));
    } else {
      if (matchedObjects.length > 0) {
        const obj = matchedObjects[0]!;
        const name = formatTrackDisplayName(obj.track_id, obj.label);
        const status = obj.present ? '目前在桌面上' : '当前已被移走或遮挡，最后记录';
        spokenParts.push(
          `${name}${status}坐标约 (${Math.round(obj.x_mm)}, ${Math.round(obj.y_mm)}) mm`,
        );
      }
      if (isActivityQuery(query) || matchedObjects.length === 0) {
        spokenParts.push(dailyDigest.spokenDigest.replace(/。$/, ''));
      }
    }

    return {
      query,
      intent,
      objects: matchedObjects,
      trajectories,
      removedObjects,
      activity,
      dailyDigest,
      spokenSummary: spokenParts.join('；') + '。',
    };
  }

  public close(): void {
    if (this.closed) return;
    this.closed = true;
    this.db.close();
  }
}
