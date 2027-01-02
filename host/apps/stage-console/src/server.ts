import { EventEmitter } from 'node:events';
import http from 'node:http';
import { WebSocketServer, type WebSocket } from 'ws';
import type { DualBrainEvent, SkydiveCollaborationMode } from '@luma/contracts';
import type { FlightRecorder } from '@luma/flight-recorder';
import { renderStageConsoleHtml } from './render-html.js';

export interface StageConsoleControlCommand {
  action: 'set_audio_mode' | 'set_ptt';
  mode?: 'embodied-farfield' | 'stage-headset' | 'stage-ptt';
  pressed?: boolean;
}

export type StageConsoleClientCommand =
  | {
      type: 'skydive.set_mode';
      mode: SkydiveCollaborationMode;
      reason?: string;
    }
  | {
      type: string;
      [key: string]: unknown;
    };

export interface StageConsoleServerOptions {
  port?: number;
  host?: string;
  recorder?: FlightRecorder;
  initialMode?: SkydiveCollaborationMode;
  onControlCommand?: (cmd: StageConsoleControlCommand) => void;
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

  constructor(opts: StageConsoleServerOptions = {}) {
    super();
    this.host = opts.host ?? '127.0.0.1';
    this.port = opts.port ?? 0;
    this.recorder = opts.recorder;
    this.currentMode = opts.initialMode ?? 'guidance';
    this.onControlCommand = opts.onControlCommand;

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

    this.wss = new WebSocketServer({ server: this.server, path: '/ws' });
    this.wss.on('connection', (ws) => {
      this.clients.add(ws);
      ws.send(
        JSON.stringify({
          type: 'skydive.mode_changed',
          mode: this.currentMode,
          previousMode: this.currentMode,
          source: 'init',
          timestampMs: Date.now(),
        }),
      );

      ws.on('message', (raw, isBinary) => {
        if (isBinary) return;
        try {
          const text = typeof raw === 'string' ? raw : raw.toString('utf8');
          const parsed = JSON.parse(text) as Record<string, unknown>;
          if (
            this.onControlCommand &&
            parsed &&
            (parsed.action === 'set_audio_mode' || parsed.action === 'set_ptt')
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

  public broadcast(event: DualBrainEvent | Record<string, unknown>): void {
    if (
      event &&
      typeof event === 'object' &&
      'type' in event &&
      event.type === 'skydive.mode_changed' &&
      'mode' in event &&
      (event.mode === 'guidance' || event.mode === 'execution')
    ) {
      this.currentMode = event.mode;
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
