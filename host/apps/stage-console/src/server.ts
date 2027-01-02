import { EventEmitter } from 'node:events';
import http from 'node:http';
import type { Duplex } from 'node:stream';
import { WebSocketServer, type WebSocket } from 'ws';
import type {
  DualBrainEvent,
  SkydiveAnnotationItem,
  SkydiveAnnotationSurface,
  SkydiveCollaborationMode,
} from '@luma/contracts';
import type { FlightRecorder } from '@luma/flight-recorder';
import { renderStageConsoleHtml } from './render-html.js';

export interface StageConsoleControlCommand {
  action: 'set_audio_mode' | 'set_ptt' | 'set_headset_mute';
  mode?: 'embodied-farfield' | 'stage-headset' | 'stage-ptt';
  pressed?: boolean;
  muted?: boolean;
}

export type StageConsoleClientCommand =
  | {
      type: 'skydive.set_mode';
      mode: SkydiveCollaborationMode;
      reason?: string;
    }
  | {
      type: 'skydive.clear_annotations';
      surface?: SkydiveAnnotationSurface;
      reason?: string;
    }
  | {
      type: 'omnibox.text_input';
      text: string;
      clientMsgId?: string;
    }
  | {
      type: 'omnibox.slash_command';
      raw: string;
      clientMsgId?: string;
    }
  | {
      type: 'human_override';
      source?: string;
      reason?: string;
    }
  | {
      type: 'skydive.resume_override';
      source?: string;
      reason?: string;
    }
  | {
      type: string;
      [key: string]: unknown;
    };

export interface StageConsoleUpgradeEndpoint {
  readonly wsPath: string;
  handleUpgrade(req: http.IncomingMessage, socket: Duplex, head: Buffer): void;
}

export interface StageConsoleServerOptions {
  port?: number;
  host?: string;
  recorder?: FlightRecorder;
  initialMode?: SkydiveCollaborationMode;
  onControlCommand?: (cmd: StageConsoleControlCommand) => void;
  headsetUpgradeEndpoint?: StageConsoleUpgradeEndpoint;
}

export class StageConsoleServer extends EventEmitter {
  private readonly host: string;
  private readonly port: number;
  private readonly recorder?: FlightRecorder;
  private readonly onControlCommand?: (cmd: StageConsoleControlCommand) => void;
  private readonly server: http.Server;
  private readonly wss: WebSocketServer;
  private readonly clients = new Set<WebSocket>();
  private currentMode: SkydiveCollaborationMode;
  private readonly activeAnnotations = new Map<string, SkydiveAnnotationItem>();
  private headsetUpgradeEndpoint?: StageConsoleUpgradeEndpoint;

  constructor(opts: StageConsoleServerOptions = {}) {
    super();
    this.host = opts.host ?? '127.0.0.1';
    this.port = opts.port ?? 0;
    this.recorder = opts.recorder;
    this.currentMode = opts.initialMode ?? 'guidance';
    this.onControlCommand = opts.onControlCommand;
    this.headsetUpgradeEndpoint = opts.headsetUpgradeEndpoint;

    this.server = http.createServer((req, res) => {
      const urlPath = (req.url ?? '/').split('?')[0];
      if (urlPath === '/' || urlPath === '/index.html') {
        res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
        res.end(
          renderStageConsoleHtml({
            offline: false,
            initialMode: this.currentMode,
          }),
        );
        return;
      }
      if (urlPath === '/api/flight-recorder.lumarec.zst' && this.recorder) {
        const zst = this.recorder.exportZst();
        res.writeHead(200, {
          'Content-Type': 'application/zstd',
          'Content-Disposition': 'attachment; filename="luma-session.lumarec.zst"',
        });
        res.end(zst);
        return;
      }
      if (urlPath === '/api/replay-offline.html' && this.recorder) {
        res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
        res.end(
          renderStageConsoleHtml({
            offline: true,
            embeddedArchive: this.recorder.buildArchive(),
            initialMode: this.currentMode,
          }),
        );
        return;
      }
      res.writeHead(404);
      res.end('Not found');
    });

    this.wss = new WebSocketServer({ noServer: true });
    this.server.on('upgrade', (req, socket, head) => {
      const urlPath = (req.url ?? '/').split('?')[0];
      if (urlPath === '/ws') {
        this.wss.handleUpgrade(req, socket, head, (ws) => {
          this.wss.emit('connection', ws, req);
        });
        return;
      }
      if (this.headsetUpgradeEndpoint && urlPath === this.headsetUpgradeEndpoint.wsPath) {
        this.headsetUpgradeEndpoint.handleUpgrade(req, socket, head);
        return;
      }
      socket.destroy();
    });
    this.wss.on('connection', (ws) => {
      this.clients.add(ws);
      const nowMs = Date.now();
      ws.send(
        JSON.stringify({
          type: 'skydive.mode_changed',
          mode: this.currentMode,
          previousMode: this.currentMode,
          source: 'init',
          timestampMs: nowMs,
        }),
      );
      this.pruneExpiredAnnotations(nowMs);
      for (const ann of this.activeAnnotations.values()) {
        ws.send(
          JSON.stringify({
            type: 'skydive.annotation_upserted',
            annotation: ann,
            activeCount: this.activeAnnotations.size,
            timestampMs: nowMs,
          }),
        );
      }

      ws.on('message', (raw, isBinary) => {
        if (isBinary) return;
        try {
          const text = typeof raw === 'string' ? raw : raw.toString('utf8');
          const parsed = JSON.parse(text) as Record<string, unknown>;
          if (
            this.onControlCommand &&
            parsed &&
            (parsed.action === 'set_audio_mode' ||
              parsed.action === 'set_ptt' ||
              parsed.action === 'set_headset_mute')
          ) {
            this.onControlCommand(parsed as unknown as StageConsoleControlCommand);
          }
          if (parsed && typeof parsed.type === 'string') {
            this.emit('client_command', parsed as StageConsoleClientCommand, ws);
          }
        } catch {
          // Ignore malformed browser frames.
        }
      });

      ws.on('close', () => this.clients.delete(ws));
    });
  }

  public get collaborationMode(): SkydiveCollaborationMode {
    return this.currentMode;
  }

  public setCollaborationMode(mode: SkydiveCollaborationMode): void {
    this.currentMode = mode;
  }

  public attachHeadsetUpgradeEndpoint(endpoint: StageConsoleUpgradeEndpoint): void {
    this.headsetUpgradeEndpoint = endpoint;
  }

  public async start(): Promise<{ url: string; port: number }> {
    await new Promise<void>((resolve) => {
      this.server.listen(this.port, this.host, () => resolve());
    });
    const addr = this.server.address() as { port: number };
    return {
      url: `http://${this.host}:${addr.port}`,
      port: addr.port,
    };
  }

  private pruneExpiredAnnotations(nowMs = Date.now()): void {
    for (const [id, item] of this.activeAnnotations.entries()) {
      if (item.expiresAtMs <= nowMs) {
        this.activeAnnotations.delete(id);
      }
    }
  }

  public getActiveAnnotations(nowMs = Date.now()): SkydiveAnnotationItem[] {
    this.pruneExpiredAnnotations(nowMs);
    return [...this.activeAnnotations.values()];
  }

  public broadcast(event: DualBrainEvent | Record<string, unknown>): void {
    if (event && typeof event === 'object' && 'type' in event) {
      if (
        event.type === 'skydive.mode_changed' &&
        'mode' in event &&
        (event.mode === 'guidance' || event.mode === 'execution')
      ) {
        this.currentMode = event.mode;
      } else if (event.type === 'skydive.annotation_upserted' && 'annotation' in event) {
        const ann = event.annotation as SkydiveAnnotationItem;
        if (ann && typeof ann.id === 'string') {
          this.pruneExpiredAnnotations(Date.now());
          this.activeAnnotations.set(ann.id, ann);
        }
      } else if (event.type === 'skydive.annotations_cleared') {
        const surface =
          'surface' in event && (event.surface === 'desk' || event.surface === 'code')
            ? event.surface
            : undefined;
        if (!surface) {
          this.activeAnnotations.clear();
        } else {
          for (const [id, item] of this.activeAnnotations.entries()) {
            if (item.surface === surface) {
              this.activeAnnotations.delete(id);
            }
          }
        }
      }
    }
    const payload = JSON.stringify(event);
    for (const ws of this.clients) {
      if (ws.readyState === ws.OPEN) {
        ws.send(payload);
      }
    }
  }

  public async stop(): Promise<void> {
    for (const ws of this.clients) {
      ws.close();
    }
    this.clients.clear();
    await new Promise<void>((resolve) => this.wss.close(() => resolve()));
    await new Promise<void>((resolve) => this.server.close(() => resolve()));
  }
}
