import { describe, expect, it } from 'vitest';
import { FlightRecorder } from '@luma/flight-recorder';
import { renderStageConsoleHtml, StageConsoleServer } from '@luma/stage-console';

describe('@luma/stage-console', () => {
  it('renders offline standalone HTML with connect-src none and zero external CDN links', () => {
    const rec = new FlightRecorder({ profile: 'stage-demo' });
    rec.record('orch', { taskId: 'tsk_demo', title: 'Stage Demo', status: 'review', scope: 'docs/**' });

    const html = renderStageConsoleHtml({
      offline: true,
      embeddedArchive: rec.buildArchive(),
    });
    expect(html).toContain("connect-src 'none'");
    expect(html).not.toMatch(/https?:\/\/(?!127\.0\.0\.1|localhost)/i);
    expect(html).toContain('OFFLINE REPLAY');
    expect(html).toContain('tsk_demo');
    expect(html).toContain('id="ttfbLatencyBadge"');
    expect(html).toContain('id="toolRttLatencyBadge"');
    expect(html).toContain('id="bargeClearLatencyBadge"');
    expect(html).toContain('id="slowTurnAlertBadge"');
  });

  it('serves live HTML and downloadable .lumarec.zst archive over local HTTP server', async () => {
    const rec = new FlightRecorder({ profile: 'stage-demo' });
    rec.record('voice', { role: 'user', text: '橙色瓶子在哪' });

    const server = new StageConsoleServer({ port: 0, recorder: rec });
    const { url } = await server.start();
    try {
      const htmlRes = await fetch(`${url}/`);
      expect(htmlRes.status).toBe(200);
      expect(await htmlRes.text()).toContain('Luma-Arm V4 Stage Console');

      const zstRes = await fetch(`${url}/api/flight-recorder.lumarec.zst`);
      expect(zstRes.status).toBe(200);
      expect(zstRes.headers.get('content-type')).toBe('application/zstd');
      expect((await zstRes.arrayBuffer()).byteLength).toBeGreaterThan(0);

      const offRes = await fetch(`${url}/api/replay-offline.html`);
      expect(offRes.status).toBe(200);
      expect(await offRes.text()).toContain("connect-src 'none'");
    } finally {
      await server.stop();
    }
  });
});
