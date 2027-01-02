import fs from 'node:fs';
import http from 'node:http';
import os from 'node:os';
import path from 'node:path';
import { afterEach, describe, expect, it } from 'vitest';
import {
  discoverAntigravityConnectEndpoint,
  LUMA_ANTIGRAVITY_TAG,
  LumaAntigravityAdapter,
  OrchBridge,
  sanitizeAntigravityDiagnostic,
} from '@luma/orch-bridge';

const tempDirs: string[] = [];
const httpServers: http.Server[] = [];

function makeTempDir(prefix: string): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), prefix));
  tempDirs.push(dir);
  return dir;
}

interface MockConnectRequestRecord {
  method: string;
  headers: http.IncomingHttpHeaders;
  body: Record<string, unknown>;
}

async function startMockConnectServer(opts: {
  expectedCsrf: string;
  onRpc: (
    rpcMethod: string,
    body: Record<string, unknown>,
    reqRecord: MockConnectRequestRecord,
  ) => Promise<{ status?: number; payload: unknown }> | { status?: number; payload: unknown };
}): Promise<{ address: string; requests: MockConnectRequestRecord[] }> {
  const requests: MockConnectRequestRecord[] = [];

  const server = http.createServer(async (req, res) => {
    const chunks: Buffer[] = [];
    for await (const chunk of req) {
      chunks.push(Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk));
    }
    const rawBody = Buffer.concat(chunks).toString('utf8');
    const parsedBody = rawBody.trim()
      ? (JSON.parse(rawBody) as Record<string, unknown>)
      : {};

    const urlPath = req.url ?? '';
    const prefix = '/product.v1.ConversationService/';
    const rpcMethod = urlPath.startsWith(prefix) ? urlPath.slice(prefix.length) : urlPath;

    const record: MockConnectRequestRecord = {
      method: rpcMethod,
      headers: req.headers,
      body: parsedBody,
    };
    requests.push(record);

    if (req.headers['connect-protocol-version'] !== '1') {
      res.writeHead(400, { 'Content-Type': 'application/json' });
      res.end(JSON.stringify({ code: 'invalid_argument', message: 'Missing Connect-Protocol-Version: 1' }));
      return;
    }

    if (req.headers['x-antigravity-csrf-token'] !== opts.expectedCsrf) {
      const callerToken = String(req.headers['x-antigravity-csrf-token'] ?? '');
      res.writeHead(403, { 'Content-Type': 'application/json' });
      res.end(
        JSON.stringify({
          code: 'permission_denied',
          message: `Invalid token ${callerToken}`,
        }),
      );
      return;
    }

    const result = await opts.onRpc(rpcMethod, parsedBody, record);
    res.writeHead(result.status ?? 200, { 'Content-Type': 'application/json' });
    res.end(JSON.stringify(result.payload));
  });

  httpServers.push(server);
  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', () => resolve()));
  const addr = server.address() as { port: number };
  return {
    address: `127.0.0.1:${addr.port}`,
    requests,
  };
}

afterEach(async () => {
  while (httpServers.length) {
    const srv = httpServers.pop()!;
    await new Promise<void>((resolve) => srv.close(() => resolve()));
  }
  while (tempDirs.length) {
    const dir = tempDirs.pop()!;
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

describe('LumaAntigravityAdapter (F08)', () => {
  it('discovers Connect endpoint from env and redacts CSRF tokens from diagnostics', () => {
    const endpoint = discoverAntigravityConnectEndpoint({}, {
      ANTIGRAVITY_LS_ADDRESS: 'localhost:27903',
      ANTIGRAVITY_CSRF_TOKEN: 'csrf-secret-xyz-999',
      ANTIGRAVITY_PROJECT_ID: 'proj_luma',
    });
    expect(endpoint).toEqual({
      baseUrl: 'http://localhost:27903',
      csrfToken: 'csrf-secret-xyz-999',
      projectId: 'proj_luma',
      environmentId: undefined,
    });

    const dirty = 'Failed with csrf-secret-xyz-999 and x-antigravity-csrf-token: csrf-secret-xyz-999';
    const clean = sanitizeAntigravityDiagnostic(dirty, 'csrf-secret-xyz-999');
    expect(clean).not.toContain('csrf-secret-xyz-999');
    expect(clean).toContain('[REDACTED_CSRF]');
  });

  it('creates ["luma-orch"] tagged conversation over Connect HTTP+JSON, polls RUN_STATE_IDLE, filters --scope changes, and populates TaskProof in OrchBridge', async () => {
    const workspace = makeTempDir('luma-agy-connect-ws-');
    fs.mkdirSync(path.join(workspace, 'src'), { recursive: true });
    fs.mkdirSync(path.join(workspace, 'other'), { recursive: true });
    fs.writeFileSync(path.join(workspace, 'src', 'existing.ts'), 'export const v = 1;\n', 'utf8');
    fs.writeFileSync(path.join(workspace, 'other', 'noise.txt'), 'before\n', 'utf8');

    const secretCsrf = 'super-secret-csrf-token-4242';
    let pollCount = 0;

    const mockServer = await startMockConnectServer({
      expectedCsrf: secretCsrf,
      onRpc: (rpcMethod) => {
        if (rpcMethod === 'ListConversations') {
          return { payload: { conversations: [] } };
        }
        if (rpcMethod === 'CreateConversation') {
          return {
            payload: {
              conversation: {
                id: 'conv_orch_001',
                metadata: { tags: [LUMA_ANTIGRAVITY_TAG] },
                state: { runState: 'RUN_STATE_RUNNING' },
              },
            },
          };
        }
        if (rpcMethod === 'GetConversation') {
          pollCount += 1;
          if (pollCount === 1) {
            return {
              payload: {
                id: 'conv_orch_001',
                state: { runState: 'RUN_STATE_RUNNING', summary: 'Editing files...' },
              },
            };
          }
          // Simulate agent editing in-scope files and one out-of-scope file before going IDLE
          fs.writeFileSync(path.join(workspace, 'src', 'existing.ts'), 'export const v = 2;\n', 'utf8');
          fs.writeFileSync(path.join(workspace, 'src', 'feature.ts'), 'export const ok = true;\n', 'utf8');
          fs.writeFileSync(path.join(workspace, 'other', 'noise.txt'), 'out-of-scope edit\n', 'utf8');
          return {
            payload: {
              id: 'conv_orch_001',
              metadata: { tags: [LUMA_ANTIGRAVITY_TAG] },
              state: {
                runState: 'RUN_STATE_IDLE',
                summary: 'Implemented src/feature.ts and updated src/existing.ts cleanly',
              },
            },
          };
        }
        return { status: 404, payload: { error: 'unknown method' } };
      },
    });

    const bridge = new OrchBridge({
      workspaceRoot: workspace,
      projectName: 'agy-connect-e2e',
      defaultAdapter: 'antigravity',
      pollIntervalMs: 100,
      wrapWin32Adapters: false,
      antigravityOptions: {
        lsAddress: mockServer.address,
        csrfToken: secretCsrf,
        projectId: 'proj_123',
        tags: ['wave-b'],
        pollIntervalMs: 25,
        initialSettleMs: 10,
        enableCliFallback: false,
      },
      defaultWorkers: [{ name: 'antigravity-dev', adapter: 'antigravity', role: 'coder' }],
    });

    await bridge.init();
    try {
      const agyAdapter = bridge.getAdapter('antigravity') as LumaAntigravityAdapter;
      expect(agyAdapter).toBeInstanceOf(LumaAntigravityAdapter);

      const testRes = await agyAdapter.test();
      expect(testRes.ok).toBe(true);
      expect(testRes.details?.mode).toBe('connect-http');
      expect(JSON.stringify(testRes)).not.toContain(secretCsrf);

      const receipt = await bridge.dispatchTask({
        title: 'Add feature module',
        description: 'Implement feature.ts and bump v',
        scope: 'src/**',
      });

      const deadline = Date.now() + 8000;
      let task = await bridge.getTask(receipt.task_id);
      while (task.status !== 'review' && Date.now() < deadline) {
        await new Promise((r) => setTimeout(r, 40));
        task = await bridge.getTask(receipt.task_id);
      }

      expect(task.status).toBe('review');
      expect(pollCount).toBeGreaterThanOrEqual(2);

      // Verify CreateConversation carried mandatory ["luma-orch"] tag & projectId
      const createReq = mockServer.requests.find((r) => r.method === 'CreateConversation');
      expect(createReq).toBeDefined();
      expect(createReq?.body.tags).toContain(LUMA_ANTIGRAVITY_TAG);
      expect(createReq?.body.tags).toContain('wave-b');
      expect(createReq?.body.projectId).toBe('proj_123');

      // Verify TaskProof has only --scope ('src/**') files, excluding 'other/noise.txt'
      expect(task.proof?.files_changed).toEqual(['src/existing.ts', 'src/feature.ts']);
      expect(task.proof?.agent_summary).toContain('Implemented src/feature.ts');
      expect(agyAdapter.getLastConversationId()).toBe('conv_orch_001');
      expect(agyAdapter.getProofForConversation('conv_orch_001')?.files_changed).toEqual([
        'src/existing.ts',
        'src/feature.ts',
      ]);
    } finally {
      await bridge.dispose();
    }
  });

  it('falls back silently to agy CLI shim (windowsHide=true) when Connect HTTP server is unavailable', async () => {
    const workspace = makeTempDir('luma-agy-cli-ws-');
    const binDir = makeTempDir('luma-agy-cli-bin-');
    fs.mkdirSync(path.join(workspace, 'docs'), { recursive: true });

    const mockAgyJs = path.join(binDir, 'mock-agy.cjs');
    fs.writeFileSync(
      mockAgyJs,
      [
        'const fs = require("node:fs");',
        'const path = require("node:path");',
        'if (process.argv.includes("--version")) {',
        '  console.log("agy-cli 2.4.0-mock");',
        '  process.exit(0);',
        '}',
        'fs.mkdirSync(path.join(process.cwd(), "docs"), { recursive: true });',
        'fs.writeFileSync(path.join(process.cwd(), "docs", "guide.md"), "# Updated via agy CLI\\n", "utf8");',
        'console.log("Updated docs/guide.md via agy CLI fallback");',
      ].join('\n'),
      'utf8',
    );

    const agyCmd = path.join(binDir, 'agy.cmd');
    fs.writeFileSync(
      agyCmd,
      '@ECHO off\r\n"%_prog%"  "%dp0%\\mock-agy.cjs" %*\r\n',
      'utf8',
    );
    if (process.platform !== 'win32') {
      fs.writeFileSync(
        path.join(binDir, 'agy'),
        `#!/usr/bin/env sh\nexec "${process.execPath}" "${mockAgyJs}" "$@"\n`,
        { encoding: 'utf8', mode: 0o755 },
      );
    }

    const adapter = new LumaAntigravityAdapter({
      // Point Connect HTTP to an unused closed port so Connect probe fails cleanly
      lsAddress: '127.0.0.1:1',
      csrfToken: 'unused-secret-token',
      httpTimeoutMs: 500,
      enableCliFallback: true,
      env: {
        ...process.env,
        PATH: `${binDir}${path.delimiter}${process.env.PATH ?? ''}`,
        PATHEXT: '.EXE;.CMD;.BAT',
      },
    });

    const probe = await adapter.test();
    expect(probe.ok).toBe(true);
    expect(probe.version).toContain('2.4.0-mock');
    expect(probe.details?.mode).toBe('agy-cli');
    expect(JSON.stringify(probe)).not.toContain('unused-secret-token');

    const handle = adapter.execute({
      prompt: 'Task: t_cli_1 - Write guide\nScope: docs/**\nDescription:\nUpdate guide.md',
      workspace,
      config: {},
    });

    const events = [];
    for await (const evt of handle.events) {
      events.push(evt);
    }

    expect(adapter.getLastTransportMode()).toBe('agy-cli');
    expect(adapter.getLastProof()?.files_changed).toEqual(['docs/guide.md']);
    expect(adapter.getLastProof()?.agent_summary).toContain('Updated docs/guide.md via agy CLI fallback');
    expect(events.some((e) => e.type === 'file_change')).toBe(true);
    expect(events.some((e) => e.type === 'done')).toBe(true);
  });

  it('handles timeout / AbortSignal cancellation cleanly, archives cancelled Connect conversation, and never leaks CSRF on 403 error', async () => {
    const workspace = makeTempDir('luma-agy-abort-ws-');
    const secretCsrf = 'csrf-never-leak-token-8888';
    let archivedOnStop = false;

    const mockServer = await startMockConnectServer({
      expectedCsrf: secretCsrf,
      onRpc: (rpcMethod, body) => {
        if (rpcMethod === 'ListConversations') {
          return { payload: { conversations: [] } };
        }
        if (rpcMethod === 'CreateConversation') {
          return {
            payload: {
              conversation: {
                id: 'conv_stuck_99',
                state: { runState: 'RUN_STATE_RUNNING' },
              },
            },
          };
        }
        if (rpcMethod === 'GetConversation') {
          return {
            payload: {
              id: 'conv_stuck_99',
              state: { runState: 'RUN_STATE_RUNNING' },
            },
          };
        }
        if (rpcMethod === 'UpdateConversation') {
          const ann = body.annotations as { archived?: boolean } | undefined;
          if (body.conversationId === 'conv_stuck_99' && ann?.archived === true) {
            archivedOnStop = true;
          }
          return { payload: { id: 'conv_stuck_99', annotations: { archived: true } } };
        }
        return { status: 404, payload: {} };
      },
    });

    // 1. Verify stop(pid) cancels polling and archives conversation
    const adapter = new LumaAntigravityAdapter({
      lsAddress: mockServer.address,
      csrfToken: secretCsrf,
      pollIntervalMs: 30,
      initialSettleMs: 10,
      enableCliFallback: false,
    });

    const handle = adapter.execute({
      prompt: 'Long running task',
      workspace,
      config: {},
    });

    const consumePromise = (async () => {
      const collected = [];
      for await (const evt of handle.events) {
        collected.push(evt);
        if (collected.length === 1) {
          await adapter.stop(handle.pid);
        }
      }
      return collected;
    })();

    const collected = await consumePromise;
    expect(collected).toHaveLength(1);
    expect(archivedOnStop).toBe(true);

    // 2. Verify timeout throws TIMEOUT errorKind cleanly
    const timeoutHandle = adapter.execute({
      prompt: 'Timeout task',
      workspace,
      config: { timeout_ms: 120 },
    });
    await expect(async () => {
      for await (const _evt of timeoutHandle.events) {
        // wait for timeout
      }
    }).rejects.toThrow(/timed out/i);

    // 3. Verify 403 error redacts any echoed token
    const badTokenAdapter = new LumaAntigravityAdapter({
      lsAddress: mockServer.address,
      csrfToken: 'wrong-token-value',
      enableCliFallback: false,
    });
    const badRes = await badTokenAdapter.test();
    expect(badRes.ok).toBe(false);
    expect(badRes.error).not.toContain('wrong-token-value');
    expect(badRes.error).toContain('[REDACTED_CSRF]');
  });
});
