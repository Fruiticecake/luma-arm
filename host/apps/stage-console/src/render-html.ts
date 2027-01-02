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
 *   Q2: ORCH Slow Brain (todo -> in_progress -> review -> done cards + code AR step callouts)
 *   Q3: Desk Vision & Spatiotemporal Memory + AR HUD Overlay (circle / arrow / bbox / step_card)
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
    section { background:var(--card); border:1px solid var(--border); border-radius:10px; padding:12px; display:flex; flex-direction:column; min-height:0; overflow:hidden; position:relative; }
    section h2 { font-size:13px; color:var(--muted); text-transform:uppercase; letter-spacing:0.6px; margin-bottom:8px; display:flex; justify-content:space-between; align-items:center; }
    .scroll { flex:1; overflow:auto; font-size:13px; line-height:1.45; }
    .task { border:1px solid var(--border); border-radius:8px; padding:8px 10px; margin-bottom:6px; background:#0f1520; }
    .task .meta { color:var(--muted); font-size:11px; margin-top:3px; }
    .hud-stage { position:relative; flex:1; min-height:0; display:flex; }
    canvas { width:100%; height:100%; background:#0a1019; border-radius:8px; border:1px solid var(--border); display:block; }
    .ar-step-layer { position:absolute; inset:8px; pointer-events:none; overflow:hidden; }
    .ar-step-card { position:absolute; max-width:210px; background:rgba(15,21,32,0.92); border:1px solid var(--accent); border-radius:8px; padding:6px 8px; font-size:11px; color:var(--text); box-shadow:0 4px 12px rgba(0,0,0,0.45); transform:translate(-50%, -100%); }
    .ar-step-card .step-pill { display:inline-block; background:var(--accent); color:#0b0f17; font-weight:700; border-radius:4px; padding:1px 5px; margin-right:5px; font-size:10px; }
    .ar-step-card .detail { color:var(--muted); margin-top:3px; font-size:10px; }
    .code-ar-list { margin-bottom:6px; }
    .code-ar-card { border-left:3px solid var(--accent); background:#101928; border-radius:6px; padding:6px 8px; margin-bottom:5px; font-size:12px; }
    .code-ar-card .detail { color:var(--muted); font-size:11px; margin-top:2px; }
    .omnibox-bar { display:flex; gap:6px; margin-top:8px; padding-top:8px; border-top:1px solid var(--border); }
    .omnibox-bar input { flex:1; background:#0b0f17; color:var(--text); border:1px solid var(--border); border-radius:6px; padding:6px 10px; font-size:12px; outline:none; }
    .omnibox-bar input:focus { border-color:var(--accent); }
    .omnibox-chips { display:flex; gap:4px; margin-top:5px; flex-wrap:wrap; }
    .omnibox-chip { font-size:11px; padding:2px 7px; border-radius:999px; background:#0f1520; color:var(--muted); border:1px solid var(--border); cursor:pointer; }
    .omnibox-chip:hover { color:var(--accent); border-color:var(--accent); }
    .omni-entry { color:var(--accent); font-size:12px; margin-bottom:3px; }
    .omni-entry.rejected { color:var(--warn); }
    .latency-strip { display:flex; flex-wrap:wrap; gap:6px; margin-bottom:8px; padding-bottom:6px; border-bottom:1px solid var(--border); align-items:center; }
    .latency-strip .badge { margin-left:0; font-size:11px; padding:2px 8px; }
    .slow-turn-entry { color:var(--warn); font-size:11px; margin-bottom:3px; }
    .slow-turn-entry.danger { color:var(--danger); font-weight:600; }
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
      ${offline ? '' : '<button id="toggleSkydiveModeBtn" style="margin-left:6px;">切指点/接管</button><button id="humanOverrideBtn" style="margin-left:6px;border-color:#ff5c77;color:#ff5c77;">紧急接管 (Esc)</button>'}
      <span id="audioBadge" class="badge ok">embodied-farfield</span>
      ${offline ? '' : '<button id="toggleModeBtn" style="margin-left:8px;">切音源 (Far/PTT/Headset)</button><button id="pttHoldBtn" style="margin-left:6px;">按住说话 (Space)</button>'}
      <span id="epochBadge" class="badge">epoch 0</span>
    </div>
  </header>
  <main>
    <section>
      <h2><span>1. Full-Duplex Voice &amp; Omnibox (MOSS-Live)</span><span id="bargeBadge">barge-in: 0</span></h2>
      <div id="latencyStrip" class="latency-strip">
        <span id="ttfbLatencyBadge" class="badge">TTFB P50/P95: -- / -- ms</span>
        <span id="toolRttLatencyBadge" class="badge">Tool RTT P50/P95: -- / -- ms</span>
        <span id="bargeClearLatencyBadge" class="badge">Flush P50/P95: -- / -- ms</span>
        <span id="slowTurnAlertBadge" class="badge warn" style="display:none;">SLOW TURN</span>
      </div>
      <div id="voiceLog" class="scroll"></div>
      ${
        offline
          ? ''
          : `<form id="omniboxForm" class="omnibox-bar" autocomplete="off">
        <input id="omniboxInput" type="text" placeholder="输入文本指令或斜杠命令 (/mode guidance, /stop, /review approve, /clear-annotations)..." />
        <button id="omniboxSendBtn" type="submit">发送</button>
      </form>
      <div class="omnibox-chips">
        <button type="button" class="omnibox-chip" data-slash="/mode toggle">/mode toggle</button>
        <button type="button" class="omnibox-chip" data-slash="/clear-annotations">/clear-annotations</button>
        <button type="button" class="omnibox-chip" data-slash="/review approve">/review approve</button>
        <button type="button" class="omnibox-chip" data-slash="/stop">/stop</button>
      </div>`
      }
    </section>
    <section>
      <h2><span>2. ORCH Slow Brain (manual review)</span><span id="orchCount">0 tasks</span></h2>
      <div id="codeStepCards" class="code-ar-list"></div>
      <div id="orchList" class="scroll"></div>
    </section>
    <section>
      <h2>
        <span>3. Desk Spatiotemporal Memory &amp; AR HUD</span>
        <span>
          <span id="deskCount">0 objects</span>
          <span id="annotationCountBadge" class="badge">AR: 0</span>
          <span id="visualPushBadge" class="badge">VLM: 0</span>
          ${offline ? '' : '<button id="clearAnnotationsBtn" style="margin-left:6px;padding:2px 7px;font-size:11px;">清空标注</button>'}
        </span>
      </h2>
      <div class="hud-stage">
        <canvas id="deskCanvas" width="480" height="240"></canvas>
        <div id="deskStepCards" class="ar-step-layer"></div>
      </div>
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
    const COLOR_MAP = { accent: '#4cc9f0', ok: '#3ddc97', warn: '#ffb703', danger: '#ff5c77' };
    const state = { barge: 0, blocks: 0, tasks: {}, objects: {}, annotations: {}, epoch: 0, skydiveMode: '${initialMode}', overrideActive: false, visualPushes: 0, latency: null };
    const voiceLog = document.getElementById('voiceLog');
    const ttfbLatencyBadge = document.getElementById('ttfbLatencyBadge');
    const toolRttLatencyBadge = document.getElementById('toolRttLatencyBadge');
    const bargeClearLatencyBadge = document.getElementById('bargeClearLatencyBadge');
    const slowTurnAlertBadge = document.getElementById('slowTurnAlertBadge');
    const orchList = document.getElementById('orchList');
    const safetyLog = document.getElementById('safetyLog');
    const skydiveBadge = document.getElementById('skydiveModeBadge');
    const humanOverrideBtn = document.getElementById('humanOverrideBtn');
    const deskStepCards = document.getElementById('deskStepCards');
    const codeStepCards = document.getElementById('codeStepCards');
    const annotationBadge = document.getElementById('annotationCountBadge');
    const canvas = document.getElementById('deskCanvas');
    const ctx = canvas.getContext('2d');

    function escapeHtml(s) {
      return String(s || '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
    }

    function renderSkydiveBadge() {
      if (state.overrideActive) {
        skydiveBadge.textContent = 'OVERRIDE SUSPENDED (人工挂起)';
        skydiveBadge.className = 'badge danger';
      } else {
        const isGuidance = state.skydiveMode === 'guidance';
        skydiveBadge.textContent = isGuidance ? 'MODE: GUIDANCE (指点)' : 'MODE: EXECUTION (接管)';
        skydiveBadge.className = 'badge ' + (isGuidance ? 'warn' : 'ok');
      }
      if (humanOverrideBtn) {
        humanOverrideBtn.textContent = state.overrideActive ? '解除挂起 (Resume)' : '紧急接管 (Esc)';
      }
    }

    function normToCanvas(u, v) {
      return {
        x: 40 + Math.min(1, Math.max(0, Number(u) || 0)) * (canvas.width - 80),
        y: 28 + Math.min(1, Math.max(0, Number(v) || 0)) * (canvas.height - 56),
      };
    }

    function drawArrow(x1, y1, x2, y2, color) {
      const headLen = 10;
      const angle = Math.atan2(y2 - y1, x2 - x1);
      ctx.strokeStyle = color;
      ctx.fillStyle = color;
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(x2, y2);
      ctx.lineTo(x2 - headLen * Math.cos(angle - Math.PI / 6), y2 - headLen * Math.sin(angle - Math.PI / 6));
      ctx.lineTo(x2 - headLen * Math.cos(angle + Math.PI / 6), y2 - headLen * Math.sin(angle + Math.PI / 6));
      ctx.closePath();
      ctx.fill();
    }

    function renderStepOverlays() {
      const all = Object.values(state.annotations);
      annotationBadge.textContent = 'AR: ' + all.length;

      const deskCards = all.filter((a) => a.surface !== 'code' && a.shape === 'step_card');
      deskStepCards.innerHTML = deskCards.map((a) => {
        const col = COLOR_MAP[a.color] || COLOR_MAP.accent;
        const leftPct = Math.round(Math.min(0.92, Math.max(0.08, a.u_norm)) * 100);
        const topPct = Math.round(Math.min(0.92, Math.max(0.14, a.v_norm)) * 100);
        const stepBadge = a.step ? ('<span class="step-pill" style="background:' + col + '">#' + Number(a.step) + '</span>') : '';
        return '<div class="ar-step-card" style="left:' + leftPct + '%;top:' + topPct + '%;border-color:' + col + '">' +
          '<div>' + stepBadge + '<strong>' + escapeHtml(a.label || '指引步骤') + '</strong></div>' +
          (a.detail ? ('<div class="detail">' + escapeHtml(a.detail) + '</div>') : '') +
          '</div>';
      }).join('');

      const codeCards = all.filter((a) => a.surface === 'code');
      codeStepCards.innerHTML = codeCards.map((a) => {
        const col = COLOR_MAP[a.color] || COLOR_MAP.accent;
        const prefix = a.step ? ('[Step ' + Number(a.step) + '] ') : '[AR] ';
        return '<div class="code-ar-card" style="border-left-color:' + col + '">' +
          '<strong>' + prefix + escapeHtml(a.label || a.shape) + '</strong>' +
          (a.detail ? ('<div class="detail">' + escapeHtml(a.detail) + '</div>') : '') +
          '</div>';
      }).join('');
    }

    function drawDesk() {
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.lineWidth = 1;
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

      // Draw spatial AR annotations (circle / arrow / bbox)
      Object.values(state.annotations).forEach((a) => {
        if (a.surface === 'code') return;
        const col = COLOR_MAP[a.color] || COLOR_MAP.accent;
        const p1 = normToCanvas(a.u_norm, a.v_norm);
        ctx.save();
        if (a.shape === 'circle') {
          const rPx = Math.max(12, (a.radius_norm || 0.075) * canvas.height);
          ctx.strokeStyle = col;
          ctx.lineWidth = 2.5;
          ctx.beginPath();
          ctx.arc(p1.x, p1.y, rPx, 0, Math.PI * 2);
          ctx.stroke();
          if (a.label) {
            ctx.fillStyle = col;
            ctx.font = 'bold 12px sans-serif';
            ctx.fillText(a.label, p1.x + rPx + 6, p1.y + 4);
          }
        } else if (a.shape === 'arrow') {
          const p2 = normToCanvas(a.to_u_norm ?? (a.u_norm + 0.12), a.to_v_norm ?? (a.v_norm - 0.08));
          drawArrow(p1.x, p1.y, p2.x, p2.y, col);
          if (a.label) {
            ctx.fillStyle = col;
            ctx.font = 'bold 12px sans-serif';
            ctx.fillText(a.label, p1.x + 6, p1.y - 6);
          }
        } else if (a.shape === 'bbox') {
          const wPx = Math.max(18, (a.width_norm || 0.16) * (canvas.width - 80));
          const hPx = Math.max(18, (a.height_norm || 0.18) * (canvas.height - 56));
          ctx.strokeStyle = col;
          ctx.lineWidth = 2;
          ctx.setLineDash([6, 4]);
          ctx.strokeRect(p1.x, p1.y, wPx, hPx);
          ctx.setLineDash([]);
          if (a.label) {
            ctx.fillStyle = col;
            ctx.font = 'bold 11px sans-serif';
            ctx.fillText(a.label, p1.x + 4, Math.max(14, p1.y - 5));
          }
        }
        ctx.restore();
      });

      document.getElementById('deskCount').textContent = Object.keys(state.objects).length + ' objects';
      renderStepOverlays();
    }

    function fmtLatencyStat(prefix, summary) {
      if (!summary || !summary.count) return prefix + ' P50/P95: -- / -- ms';
      return prefix + ' P50/P95: ' + Math.round(summary.p50Ms) + ' / ' + Math.round(summary.p95Ms) + ' ms';
    }

    function applyLatencyBadgeStyle(el, summary) {
      if (!el) return;
      if (!summary || !summary.count) {
        el.className = 'badge';
        return;
      }
      if (summary.p95Ms > summary.warnThresholdMs * 2 || summary.lastMs > summary.warnThresholdMs * 2) {
        el.className = 'badge danger';
      } else if (summary.exceededWarn) {
        el.className = 'badge warn';
      } else {
        el.className = 'badge ok';
      }
    }

    function renderLatencyBadges() {
      const snap = state.latency;
      if (!snap) {
        if (ttfbLatencyBadge) { ttfbLatencyBadge.textContent = 'TTFB P50/P95: -- / -- ms'; ttfbLatencyBadge.className = 'badge'; }
        if (toolRttLatencyBadge) { toolRttLatencyBadge.textContent = 'Tool RTT P50/P95: -- / -- ms'; toolRttLatencyBadge.className = 'badge'; }
        if (bargeClearLatencyBadge) { bargeClearLatencyBadge.textContent = 'Flush P50/P95: -- / -- ms'; bargeClearLatencyBadge.className = 'badge'; }
        if (slowTurnAlertBadge) slowTurnAlertBadge.style.display = 'none';
        return;
      }
      if (ttfbLatencyBadge) {
        ttfbLatencyBadge.textContent = fmtLatencyStat('TTFB', snap.ttfb);
        applyLatencyBadgeStyle(ttfbLatencyBadge, snap.ttfb);
      }
      if (toolRttLatencyBadge) {
        toolRttLatencyBadge.textContent = fmtLatencyStat('Tool RTT', snap.toolRtt);
        applyLatencyBadgeStyle(toolRttLatencyBadge, snap.toolRtt);
      }
      if (bargeClearLatencyBadge) {
        bargeClearLatencyBadge.textContent = fmtLatencyStat('Flush', snap.bargeInClear);
        applyLatencyBadgeStyle(bargeClearLatencyBadge, snap.bargeInClear);
      }
      if (slowTurnAlertBadge) {
        if (snap.lastSlowAlert && snap.health !== 'ok') {
          const a = snap.lastSlowAlert;
          slowTurnAlertBadge.style.display = 'inline-block';
          slowTurnAlertBadge.className = 'badge ' + (snap.health === 'danger' ? 'danger' : 'warn');
          slowTurnAlertBadge.textContent = 'SLOW ' + a.metric + ': ' + Math.round(a.valueMs) + 'ms (> ' + Math.round(a.thresholdMs) + 'ms)';
        } else {
          slowTurnAlertBadge.style.display = 'none';
        }
      }
    }

    function applyEvent(evt) {
      if (!evt) return;
      const p = evt.payload || evt;
      if (p.type === 'voice.latency_metrics' && p.snapshot) {
        state.latency = p.snapshot;
        renderLatencyBadges();
        if (p.slowTurn) {
          const div = document.createElement('div');
          div.className = 'slow-turn-entry' + (p.snapshot.health === 'danger' ? ' danger' : '');
          div.textContent = '[SLOW-TURN ' + p.metricUpdated + '] ' + Math.round(p.sampleMs) + 'ms' + (p.label ? (' (' + p.label + ')') : '');
          voiceLog.prepend(div);
        }
        return;
      }
      if (evt.kind === 'voice' || p.type === 'voice.transcript') {
        const div = document.createElement('div');
        div.textContent = (p.role || 'voice') + ': ' + (p.text || p.event || '');
        voiceLog.prepend(div);
      }
      if (p.type === 'omnibox.submitted' && p.kind === 'slash') {
        const div = document.createElement('div');
        div.className = 'omni-entry' + (p.status === 'rejected' ? ' rejected' : '');
        div.textContent = '[OMNIBOX ' + (p.text || ('/' + (p.command || ''))) + '] ' + (p.detail || '');
        voiceLog.prepend(div);
      }
      if (evt.kind === 'orch' || p.type === 'orch.task_status') {
        if (p.taskId) state.tasks[p.taskId] = p;
        orchList.innerHTML = Object.values(state.tasks).map((t) =>
          '<div class="task"><strong>' + escapeHtml(t.title) + '</strong> [' + escapeHtml(t.status) + ']' +
          '<div class="meta">' + escapeHtml(t.taskId) + ' | scope: ' + escapeHtml(t.scope || '-') + '</div></div>'
        ).join('');
        document.getElementById('orchCount').textContent = Object.keys(state.tasks).length + ' tasks';
      }
      if (evt.kind === 'telemetry' && evt.payload && Array.isArray(evt.payload.items)) {
        evt.payload.items.forEach((o) => { state.objects[o.label] = o; });
        drawDesk();
      }
      if (p.type === 'skydive.mode_changed' && (p.mode === 'guidance' || p.mode === 'execution')) {
        state.skydiveMode = p.mode;
        if (p.mode === 'execution') state.overrideActive = false;
        renderSkydiveBadge();
      }
      if (p.type === 'skydive.human_override') {
        state.overrideActive = true;
        state.skydiveMode = 'guidance';
        renderSkydiveBadge();
        const div = document.createElement('div');
        div.textContent = 'HUMAN-OVERRIDE [' + (p.source || 'esc') + ']: ' + (p.elapsedMs ?? 0) + 'ms | claw_preserved=' + Boolean(p.preserveClaw);
        safetyLog.prepend(div);
      }
      if (p.type === 'skydive.human_override_resumed') {
        state.overrideActive = false;
        renderSkydiveBadge();
      }
      if (p.type === 'skydive.visual_keyframe_pushed') {
        state.visualPushes += 1;
        const vb = document.getElementById('visualPushBadge');
        if (vb) vb.textContent = 'VLM: ' + state.visualPushes;
      }
      if (p.type === 'skydive.annotation_upserted' && p.annotation && p.annotation.id) {
        state.annotations[p.annotation.id] = p.annotation;
        drawDesk();
      }
      if (p.type === 'skydive.annotations_cleared') {
        if (!p.surface) {
          state.annotations = {};
        } else {
          Object.keys(state.annotations).forEach((k) => {
            if (state.annotations[k].surface === p.surface) delete state.annotations[k];
          });
        }
        drawDesk();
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
        state.barge = 0; state.blocks = 0; state.tasks = {}; state.objects = {}; state.annotations = {}; state.latency = null; voiceLog.innerHTML = ''; safetyLog.innerHTML = '';
        for (let i = 0; i <= idx && i < evs.length; i++) applyEvent(evs[i]);
        renderLatencyBadges();
        drawDesk();
      };
      scrubber.addEventListener('input', () => renderUpTo(Number(scrubber.value)));
      if (evs.length > 0) renderUpTo(evs.length - 1);
    } else if (${offline ? 'false' : 'true'}) {
      const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
      const ws = new WebSocket(proto + '//' + location.host + '/ws');
      ws.onmessage = (m) => { try { applyEvent(JSON.parse(m.data)); } catch {} };

      setInterval(() => {
        const now = Date.now();
        let expired = false;
        Object.keys(state.annotations).forEach((id) => {
          if (state.annotations[id].expiresAtMs <= now) {
            delete state.annotations[id];
            expired = true;
          }
        });
        if (expired) drawDesk();
      }, 250);

      const clearAnnBtn = document.getElementById('clearAnnotationsBtn');
      if (clearAnnBtn) {
        clearAnnBtn.addEventListener('click', () => {
          if (ws.readyState === WebSocket.OPEN) {
            ws.send(JSON.stringify({ type: 'skydive.clear_annotations', reason: 'stage_console_button' }));
          }
        });
      }
      const omniboxForm = document.getElementById('omniboxForm');
      const omniboxInput = document.getElementById('omniboxInput');
      const sendOmniboxValue = (rawVal) => {
        const trimmed = String(rawVal || '').trim();
        if (!trimmed || ws.readyState !== WebSocket.OPEN) return;
        if (trimmed.startsWith('/')) {
          ws.send(JSON.stringify({ type: 'omnibox.slash_command', raw: trimmed }));
        } else {
          ws.send(JSON.stringify({ type: 'omnibox.text_input', text: trimmed }));
        }
      };
      if (omniboxForm && omniboxInput) {
        omniboxForm.addEventListener('submit', (e) => {
          e.preventDefault();
          sendOmniboxValue(omniboxInput.value);
          omniboxInput.value = '';
        });
      }
      document.querySelectorAll('.omnibox-chip').forEach((chip) => {
        chip.addEventListener('click', () => {
          const cmd = chip.getAttribute('data-slash');
          if (cmd) sendOmniboxValue(cmd);
        });
      });
      const toggleSkydiveBtn = document.getElementById('toggleSkydiveModeBtn');
      if (toggleSkydiveBtn) {
        toggleSkydiveBtn.addEventListener('click', () => {
          const nextMode = state.skydiveMode === 'guidance' ? 'execution' : 'guidance';
          if (ws.readyState === WebSocket.OPEN) {
            ws.send(JSON.stringify({ type: 'skydive.set_mode', mode: nextMode, reason: 'stage_console_button' }));
          }
        });
      }
      if (humanOverrideBtn) {
        humanOverrideBtn.addEventListener('click', () => {
          if (ws.readyState !== WebSocket.OPEN) return;
          if (state.overrideActive) {
            ws.send(JSON.stringify({ type: 'skydive.resume_override', source: 'ui_button' }));
          } else {
            ws.send(JSON.stringify({ type: 'human_override', source: 'ui_button' }));
          }
        });
      }
      window.addEventListener('keydown', (e) => {
        if (e.key === 'Escape') {
          e.preventDefault();
          if (ws.readyState === WebSocket.OPEN) {
            ws.send(JSON.stringify({ type: 'human_override', source: 'esc_hotkey' }));
          }
        }
      });
      const toggleBtn = document.getElementById('toggleModeBtn');
      const pttBtn = document.getElementById('pttHoldBtn');
      const audioModes = ['embodied-farfield', 'stage-ptt', 'stage-headset'];
      let curMode = 'embodied-farfield';
      if (toggleBtn) {
        toggleBtn.addEventListener('click', () => {
          const nextIdx = (audioModes.indexOf(curMode) + 1) % audioModes.length;
          curMode = audioModes[nextIdx];
          if (ws.readyState === WebSocket.OPEN) {
            ws.send(JSON.stringify({ action: 'set_audio_mode', mode: curMode }));
            ws.send(JSON.stringify({ type: 'voice.set_audio_mode', mode: curMode }));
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
