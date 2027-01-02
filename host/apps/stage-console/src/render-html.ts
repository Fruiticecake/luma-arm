import type { SkydiveCollaborationMode } from '@luma/contracts';
import type { FlightArchive } from '@luma/flight-recorder';

export interface RenderStageConsoleOptions {
  /** When true, embeds strict `connect-src 'none'` CSP and optional inline replay archive. */
  offline?: boolean;
  embeddedArchive?: FlightArchive;
  title?: string;
  initialMode?: SkydiveCollaborationMode;
}

/**
 * Generates the zero-external-CDN, high-contrast dark 4-quadrant stage console HTML:
 *   Q1: Full-Duplex Voice (mode badge, barge-in indicator, transcript stream)
 *   Q2: ORCH Slow Brain (todo -> in_progress -> review -> done cards, --scope lock)
 *   Q3: Desk Vision & Spatiotemporal Memory (top-down (x_mm, y_mm) canvas HUD)
 *   Q4: Embodied Safety Customs (active skill, Skydive mode gate, epoch, Tool RPC log, SafetyGuard blocks)
 */
export function renderStageConsoleHtml(opts: RenderStageConsoleOptions = {}): string {
  const title = opts.title ?? 'Luma-Arm V4 Stage Console';
  const offline = opts.offline ?? false;
  const initialMode = opts.initialMode ?? 'guidance';
  const csp = offline
    ? "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'none'; img-src data:;"
    : "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self' ws: wss:; img-src 'self' data:;";

  const archiveJson = opts.embeddedArchive
    ? JSON.stringify(opts.embeddedArchive).replace(/</g, '\\u003c')
    : 'null';

  return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <title>${title}</title>
  <style>
    :root { --bg:#0b0f17; --card:#131a26; --border:#243146; --text:#e6edf7; --muted:#8fa3be; --accent:#4cc9f0; --ok:#3ddc97; --warn:#ffb703; --danger:#ff5c77; }
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body { background: var(--bg); color: var(--text); font-family: ui-sans-serif, system-ui, -apple-system, sans-serif; height: 100vh; display: flex; flex-direction: column; overflow: hidden; }
    header { display:flex; align-items:center; justify-content:space-between; padding:10px 18px; border-bottom:1px solid var(--border); background:#0f1520; }
    header h1 { font-size:16px; letter-spacing:0.3px; }
    .badge { padding:3px 9px; border-radius:999px; font-size:12px; font-weight:600; background:#1c2738; color:var(--accent); border:1px solid var(--border); margin-left:8px; }
    .badge.ok { color:var(--ok); }
    .badge.warn { color:var(--warn); }
    .badge.danger { color:var(--danger); }
    main { flex:1; display:grid; grid-template-columns:1fr 1fr; grid-template-rows:1fr 1fr; gap:10px; padding:10px; min-height:0; }
    section { background:var(--card); border:1px solid var(--border); border-radius:10px; padding:12px; display:flex; flex-direction:column; min-height:0; overflow:hidden; }
    section h2 { font-size:13px; color:var(--muted); text-transform:uppercase; letter-spacing:0.6px; margin-bottom:8px; display:flex; justify-content:space-between; }
    .scroll { flex:1; overflow:auto; font-size:13px; line-height:1.45; }
    .task { border:1px solid var(--border); border-radius:8px; padding:8px 10px; margin-bottom:6px; background:#0f1520; }
    .task .meta { color:var(--muted); font-size:11px; margin-top:3px; }
    canvas { width:100%; height:100%; background:#0a1019; border-radius:8px; border:1px solid var(--border); }
    footer { display:flex; align-items:center; gap:10px; padding:8px 18px; border-top:1px solid var(--border); background:#0f1520; font-size:12px; color:var(--muted); }
    footer input[type=range] { flex:1; }
    button { background:#1c2738; color:var(--text); border:1px solid var(--border); padding:4px 10px; border-radius:6px; cursor:pointer; }
  </style>
</head>
<body>
  <header>
    <div><h1>Luma-Arm V4 Stage Console</h1></div>
    <div>
      <span id="modeBadge" class="badge">${offline ? 'OFFLINE REPLAY' : 'LIVE WS'}</span>
      <span id="skydiveModeBadge" class="badge ${initialMode === 'guidance' ? 'warn' : 'ok'}">${initialMode === 'guidance' ? 'MODE: GUIDANCE (指点)' : 'MODE: EXECUTION (接管)'}</span>
      ${offline ? '' : '<button id="toggleSkydiveModeBtn" style="margin-left:6px;">切指点/接管</button>'}
      <span id="audioBadge" class="badge ok">embodied-farfield</span>
      ${offline ? '' : '<button id="toggleModeBtn" style="margin-left:8px;">切 PTT 防噪</button><button id="pttHoldBtn" style="margin-left:6px;">按住说话 (Space)</button>'}
      <span id="epochBadge" class="badge">epoch 0</span>
    </div>
  </header>
  <main>
    <section>
      <h2><span>1. Full-Duplex Voice (MOSS-Live)</span><span id="bargeBadge">barge-in: 0</span></h2>
      <div id="voiceLog" class="scroll"></div>
    </section>
    <section>
      <h2><span>2. ORCH Slow Brain (manual review)</span><span id="orchCount">0 tasks</span></h2>
      <div id="orchList" class="scroll"></div>
    </section>
    <section>
      <h2><span>3. Desk Spatiotemporal Memory</span><span id="deskCount">0 objects</span></h2>
      <canvas id="deskCanvas" width="480" height="240"></canvas>
    </section>
    <section>
      <h2><span>4. Embodied Safety Customs</span><span id="safetyBadge">blocks: 0</span></h2>
      <div id="safetyLog" class="scroll"></div>
    </section>
  </main>
  <footer>
    <button id="playBtn">Play</button>
    <input id="scrubber" type="range" min="0" max="100" value="0" />
    <span id="timeLabel">0.0s</span>
  </footer>
  <script>
    const EMBEDDED_ARCHIVE = ${archiveJson};
    const state = { barge: 0, blocks: 0, tasks: {}, objects: {}, epoch: 0, skydiveMode: '${initialMode}' };
    const voiceLog = document.getElementById('voiceLog');
    const orchList = document.getElementById('orchList');
    const safetyLog = document.getElementById('safetyLog');
    const skydiveBadge = document.getElementById('skydiveModeBadge');
    const canvas = document.getElementById('deskCanvas');
    const ctx = canvas.getContext('2d');

    function renderSkydiveBadge() {
      const isGuidance = state.skydiveMode === 'guidance';
      skydiveBadge.textContent = isGuidance ? 'MODE: GUIDANCE (指点)' : 'MODE: EXECUTION (接管)';
      skydiveBadge.className = 'badge ' + (isGuidance ? 'warn' : 'ok');
    }

    function drawDesk() {
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.strokeStyle = '#243146';
      ctx.strokeRect(20, 20, canvas.width - 40, canvas.height - 40);
      Object.values(state.objects).forEach((o) => {
        const px = 40 + ((o.x_mm - 80) / 340) * (canvas.width - 80);
        const py = canvas.height / 2 - (o.y_mm / 260) * (canvas.height / 2 - 28);
        ctx.fillStyle = o.present === false ? '#ffb703' : '#4cc9f0';
        ctx.beginPath(); ctx.arc(px, py, 8, 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = '#e6edf7'; ctx.font = '12px sans-serif';
        ctx.fillText(o.label + ' (' + Math.round(o.x_mm) + ',' + Math.round(o.y_mm) + ')', px + 12, py + 4);
      });
      document.getElementById('deskCount').textContent = Object.keys(state.objects).length + ' objects';
    }

    function applyEvent(evt) {
      if (!evt) return;
      const p = evt.payload || evt;
      if (evt.kind === 'voice' || p.type === 'voice.transcript') {
        const div = document.createElement('div');
        div.textContent = (p.role || 'voice') + ': ' + (p.text || p.event || '');
        voiceLog.prepend(div);
      }
      if (evt.kind === 'orch' || p.type === 'orch.task_status') {
        if (p.taskId) state.tasks[p.taskId] = p;
        orchList.innerHTML = Object.values(state.tasks).map((t) =>
          '<div class="task"><strong>' + t.title + '</strong> [' + t.status + ']' +
          '<div class="meta">' + t.taskId + ' | scope: ' + (t.scope || '-') + '</div></div>'
        ).join('');
        document.getElementById('orchCount').textContent = Object.keys(state.tasks).length + ' tasks';
      }
      if (evt.kind === 'telemetry' && evt.payload && Array.isArray(evt.payload.items)) {
        evt.payload.items.forEach((o) => { state.objects[o.label] = o; });
        drawDesk();
      }
      if (p.type === 'skydive.mode_changed' && (p.mode === 'guidance' || p.mode === 'execution')) {
        state.skydiveMode = p.mode;
        renderSkydiveBadge();
      }
      if (evt.kind === 'safety' || p.type === 'skydive.tool_blocked') {
        state.blocks += 1;
        document.getElementById('safetyBadge').textContent = 'blocks: ' + state.blocks;
        const div = document.createElement('div');
        div.textContent = p.type === 'skydive.tool_blocked'
          ? ('GUIDANCE-GATE [' + p.toolName + ']: ' + p.reason)
          : ('BLOCK: ' + JSON.stringify(p));
        safetyLog.prepend(div);
      }
      if (p.type === 'voice.audio_mode_changed') {
        document.getElementById('audioBadge').textContent = p.mode;
      }
      if (p.type === 'voice.barge_in') {
        state.barge += 1;
        document.getElementById('bargeBadge').textContent = 'barge-in: ' + state.barge;
      }
    }

    if (EMBEDDED_ARCHIVE && Array.isArray(EMBEDDED_ARCHIVE.events)) {
      const evs = EMBEDDED_ARCHIVE.events;
      const scrubber = document.getElementById('scrubber');
      scrubber.max = String(Math.max(0, evs.length - 1));
      const renderUpTo = (idx) => {
        state.blocks = 0; state.tasks = {}; state.objects = {}; voiceLog.innerHTML = ''; safetyLog.innerHTML = '';
        for (let i = 0; i <= idx && i < evs.length; i++) applyEvent(evs[i]);
      };
      scrubber.addEventListener('input', () => renderUpTo(Number(scrubber.value)));
      if (evs.length > 0) renderUpTo(evs.length - 1);
    } else if (${offline ? 'false' : 'true'}) {
      const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
      const ws = new WebSocket(proto + '//' + location.host + '/ws');
      ws.onmessage = (m) => { try { applyEvent(JSON.parse(m.data)); } catch {} };
      const toggleSkydiveBtn = document.getElementById('toggleSkydiveModeBtn');
      if (toggleSkydiveBtn) {
        toggleSkydiveBtn.addEventListener('click', () => {
          const nextMode = state.skydiveMode === 'guidance' ? 'execution' : 'guidance';
          if (ws.readyState === WebSocket.OPEN) {
            ws.send(JSON.stringify({ type: 'skydive.set_mode', mode: nextMode, reason: 'stage_console_button' }));
          }
        });
      }
      const toggleBtn = document.getElementById('toggleModeBtn');
      const pttBtn = document.getElementById('pttHoldBtn');
      let curMode = 'embodied-farfield';
      if (toggleBtn) {
        toggleBtn.addEventListener('click', () => {
          curMode = curMode === 'stage-ptt' ? 'embodied-farfield' : 'stage-ptt';
          if (ws.readyState === WebSocket.OPEN) {
            ws.send(JSON.stringify({ action: 'set_audio_mode', mode: curMode }));
          }
        });
      }
      const sendPtt = (pressed) => {
        if (pttBtn) pttBtn.style.borderColor = pressed ? '#3ddc97' : '#243146';
        if (ws.readyState === WebSocket.OPEN) {
          ws.send(JSON.stringify({ action: 'set_ptt', pressed }));
        }
      };
      if (pttBtn) {
        pttBtn.addEventListener('mousedown', () => sendPtt(true));
        pttBtn.addEventListener('mouseup', () => sendPtt(false));
        pttBtn.addEventListener('mouseleave', () => sendPtt(false));
      }
      window.addEventListener('keydown', (e) => { if (e.code === 'Space' && !e.repeat) sendPtt(true); });
      window.addEventListener('keyup', (e) => { if (e.code === 'Space') sendPtt(false); });
    }
    renderSkydiveBadge();
    drawDesk();
  </script>
</body>
</html>`;
}
