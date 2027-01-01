import http from 'node:http';
import { WebSocketServer, type WebSocket } from 'ws';
import type { DualBrainEvent } from '@luma/contracts';
import type { FlightRecorder } from '@luma/flight-recorder';
import { renderStageConsoleHtml } from './render-html.js';

export interface StageConsoleServerOptions {
  port?: number;
  host?: string;
  recorder?: FlightRecorder;
}

export class StageConsoleServer {
  private readonly host: string;
  private readonly port: number;
  private readonly recorder?: FlightRecorder;
  private readonly server: http.Server;
  private readonly wss: WebSocketServer;
  private readonly clients = new Set<WebSocket>();

  constructor(opts: StageConsoleServerOptions = {}) {
    this.host = opts.host ?? '127.0.0.1';
    this.port = opts.port ?? 0;
    this.recorder = opts.recorder;

    this.server = http.createServer((req, res) => {
      const urlPath = (req.url ?? '/').split('?')[0];
      if (urlPath === '/' || urlPath === '/index.html') {
        res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
        res.end(renderStageConsoleHtml({ offline: false }));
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
      ws.on('close', () => this.clients.delete(ws));
    });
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
