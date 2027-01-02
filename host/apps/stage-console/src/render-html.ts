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
    footer { display:flex; align-items:center; gap:8px; padding:8px 16px; border-top:1px solid var(--border); background:#0f1520; font-size:12px; color:var(--muted); }
    .timeline-wrap { flex:1; display:flex; flex-direction:column; gap:3px; min-width:160px; }
    .timeline-wrap input[type=range] { width:100%; cursor:pointer; }
    .markers-track { position:relative; height:12px; background:#0b0f17; border:1px solid var(--border); border-radius:4px; overflow:hidden; }
    .marker-pin { position:absolute; top:1px; bottom:1px; width:4px; min-width:4px; padding:0; border:none; border-radius:2px; transform:translateX(-50%); cursor:pointer; opacity:0.92; }
    .marker-pin.accent { background:var(--accent); }
    .marker-pin.warn { background:var(--warn); width:5px; z-index:2; }
    .marker-pin.danger { background:var(--danger); width:6px; z-index:3; }
    .speed-group { display:inline-flex; gap:3px; }
    .speed-btn { padding:3px 7px; font-size:11px; }
    .speed-btn.active { border-color:var(--accent); color:var(--accent); font-weight:700; }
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
        <span>3. Desk Twin 2D Radar &amp; AR HUD</span>
        <span>
          <span id="radarSafetyBadge" class="badge ok">TCP R=180mm Yaw=0° [OK]</span>
          <span id="deskCount">0 objects</span>
          <span id="keepOutBadge" class="badge">Fence: 0</span>
          <span id="annotationCountBadge" class="badge">AR: 0</span>
          <span id="visualPushBadge" class="badge">VLM: 0</span>
          ${offline ? '' : '<button id="clearAnnotationsBtn" style="margin-left:6px;padding:2px 7px;font-size:11px;">清空标注</button>'}
        </span>
      </h2>
      <div class="hud-stage">
        <canvas id="deskCanvas" width="560" height="300"></canvas>
        <div id="deskStepCards" class="ar-step-layer"></div>
      </div>
    </section>
    <section>
      <h2><span>4. Embodied Safety Customs</span><span id="safetyBadge">blocks: 0</span></h2>
      <div id="safetyLog" class="scroll"></div>
    </section>
  </main>
  <footer>
    <input id="replayFileInput" type="file" accept=".lumarec.zst,.json" style="display:none;" />
    <button id="loadArchiveBtn" type="button">加载归档</button>
    ${offline ? '' : '<button id="exitReplayBtn" type="button" style="display:none;border-color:#ffb703;color:#ffb703;">退出回放</button>'}
    <button id="stepBackBtn" type="button" title="单步后退">⏮</button>
    <button id="playBtn" type="button">▶ Play</button>
    <button id="stepFwdBtn" type="button" title="单步前进">⏭</button>
    <div id="replaySpeedGroup" class="speed-group">
      <button type="button" class="speed-btn" data-replay-speed="0.5">0.5x</button>
      <button type="button" class="speed-btn active" data-replay-speed="1">1x</button>
      <button type="button" class="speed-btn" data-replay-speed="2">2x</button>
      <button type="button" class="speed-btn" data-replay-speed="4">4x</button>
    </div>
    <div class="timeline-wrap">
      <input id="scrubber" type="range" min="0" max="0" value="0" />
      <div id="replayMarkersTrack" class="markers-track"></div>
    </div>
    <button id="nextSafetyMarkerBtn" type="button" title="跳至下一安全海关/急停拦截事件">⚠ 安全锚点 (0)</button>
    <span id="timeLabel">0.0s / 0.0s</span>
  </footer>
  <script>
    const EMBEDDED_ARCHIVE = ${archiveJson};
    const COLOR_MAP = { accent: '#4cc9f0', ok: '#3ddc97', warn: '#ffb703', danger: '#ff5c77' };
    const RADAR_LIMITS = { lowTorqueRadiusMm: 250, maxReachRadiusMm: 420, yawMinDeg: -115, yawMaxDeg: 28, yawWarnMarginDeg: 4, zMinFloorMm: 60, maxTrailPoints: 120, minTrailStepMm: 1.5 };
    const RADAR_BOUNDS = { viewXMinMm: -135, viewXMaxMm: 445, viewYMinMm: -300, viewYMaxMm: 380, paddingPx: 16 };
    const DROP_SLOTS = [
      { id: 'slot_0', label: 'Slot A', x_mm: 300, y_mm: -20, radius_mm: 35 },
      { id: 'slot_1', label: 'Slot B', x_mm: 300, y_mm: 70, radius_mm: 35 },
    ];
    const state = {
      barge: 0,
      blocks: 0,
      tasks: {},
      objects: {},
      annotations: {},
      keepOutZones: {},
      gripperPose: { x_mm: 180, y_mm: 0, z_mm: 180, pitch_deg: -45, roll_deg: 0, claw_deg: 25 },
      lampPose: { x_mm: 120, y_mm: 0, z_mm: 240, pitch_deg: -45, roll_deg: 0, claw_deg: 25 },
      holdingObject: false,
      spotlight: { active: false, x_mm: 220, y_mm: 0, light_pct: 0, cone_radius_mm: 70 },
      tcpTrail: [],
      epoch: 0,
      skydiveMode: '${initialMode}',
      overrideActive: false,
      visualPushes: 0,
      latency: null,
    };
    const voiceLog = document.getElementById('voiceLog');
    const ttfbLatencyBadge = document.getElementById('ttfbLatencyBadge');
    const toolRttLatencyBadge = document.getElementById('toolRttLatencyBadge');
    const bargeClearLatencyBadge = document.getElementById('bargeClearLatencyBadge');
    const slowTurnAlertBadge = document.getElementById('slowTurnAlertBadge');
    const radarSafetyBadge = document.getElementById('radarSafetyBadge');
    const keepOutBadge = document.getElementById('keepOutBadge');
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

    function computeRadarViewport() {
      const xSpan = RADAR_BOUNDS.viewXMaxMm - RADAR_BOUNDS.viewXMinMm;
      const ySpan = RADAR_BOUNDS.viewYMaxMm - RADAR_BOUNDS.viewYMinMm;
      const usableW = Math.max(32, canvas.width - RADAR_BOUNDS.paddingPx * 2);
      const usableH = Math.max(32, canvas.height - RADAR_BOUNDS.paddingPx * 2);
      const pxPerMm = Math.min(usableW / ySpan, usableH / xSpan);
      const leftMargin = (canvas.width - ySpan * pxPerMm) * 0.5;
      const topMargin = (canvas.height - xSpan * pxPerMm) * 0.5;
      return {
        pxPerMm,
        originX: leftMargin + RADAR_BOUNDS.viewYMaxMm * pxPerMm,
        originY: topMargin + RADAR_BOUNDS.viewXMaxMm * pxPerMm,
      };
    }

    function mmToRadarPx(vp, xMm, yMm) {
      return {
        x: vp.originX - Number(yMm || 0) * vp.pxPerMm,
        y: vp.originY - Number(xMm || 0) * vp.pxPerMm,
      };
    }

    function yawDegToRad(yawDeg) {
      return (yawDeg * Math.PI) / 180 - Math.PI * 0.5;
    }

    function computeYawDeg(xMm, yMm) {
      if (Math.abs(xMm) < 1e-6 && Math.abs(yMm) < 1e-6) return 0;
      return (Math.atan2(-yMm, xMm) * 180) / Math.PI;
    }

    function evaluateTcpSafety(gp) {
      const rMm = Math.hypot(gp.x_mm, gp.y_mm);
      const yawDeg = computeYawDeg(gp.x_mm, gp.y_mm);
      let level = 'ok';
      const promote = (lv) => { if (lv === 'danger') level = 'danger'; else if (level === 'ok') level = 'warn'; };
      if (rMm > RADAR_LIMITS.maxReachRadiusMm) promote('danger');
      else if (rMm > RADAR_LIMITS.lowTorqueRadiusMm) promote('warn');
      if (rMm > 1e-3) {
        if (yawDeg > RADAR_LIMITS.yawMaxDeg || yawDeg < RADAR_LIMITS.yawMinDeg) promote('danger');
        else if (yawDeg >= RADAR_LIMITS.yawMaxDeg - RADAR_LIMITS.yawWarnMarginDeg || yawDeg <= RADAR_LIMITS.yawMinDeg + RADAR_LIMITS.yawWarnMarginDeg) promote('warn');
      }
      if (gp.z_mm < RADAR_LIMITS.zMinFloorMm) promote('danger');
      else if (gp.z_mm < RADAR_LIMITS.zMinFloorMm + 15) promote('warn');

      const zones = Object.values(state.keepOutZones);
      for (let i = 0; i < zones.length; i++) {
        const z = zones[i];
        if (z.kind === 'circle' && Math.hypot(gp.x_mm - z.x_mm, gp.y_mm - z.y_mm) <= z.radius_mm) {
          promote('danger');
          break;
        }
        if (z.kind === 'rect' && gp.x_mm >= Math.min(z.x_min_mm, z.x_max_mm) && gp.x_mm <= Math.max(z.x_min_mm, z.x_max_mm) && gp.y_mm >= Math.min(z.y_min_mm, z.y_max_mm) && gp.y_mm <= Math.max(z.y_min_mm, z.y_max_mm)) {
          promote('danger');
          break;
        }
      }
      return { level, rMm, yawDeg };
    }

    function pushTcpTrail(gp, tsMs) {
      const n = state.tcpTrail.length;
      if (n > 0) {
        const prev = state.tcpTrail[n - 1];
        const dist = Math.hypot(gp.x_mm - prev.x_mm, gp.y_mm - prev.y_mm, gp.z_mm - prev.z_mm);
        if (dist < RADAR_LIMITS.minTrailStepMm && prev.holding === state.holdingObject) return;
      }
      state.tcpTrail.push({ x_mm: gp.x_mm, y_mm: gp.y_mm, z_mm: gp.z_mm, ts_ms: tsMs || Date.now(), holding: state.holdingObject });
      if (state.tcpTrail.length > RADAR_LIMITS.maxTrailPoints) {
        state.tcpTrail.shift();
      }
    }

    function applyZoneMutation(rawArgs) {
      if (!rawArgs || typeof rawArgs !== 'object') return;
      const action = String(rawArgs.action || 'add').toLowerCase();
      if (action === 'clear' || action === 'clear_all') { state.keepOutZones = {}; return; }
      const id = String(rawArgs.zone_id || rawArgs.id || rawArgs.name || ('zone_' + (Object.keys(state.keepOutZones).length + 1)));
      if (action === 'remove' || action === 'delete') { delete state.keepOutZones[id]; return; }
      const shape = String(rawArgs.shape || rawArgs.kind || '').toLowerCase();
      const label = typeof rawArgs.label === 'string' ? rawArgs.label : id;
      if (shape === 'rect' || shape === 'rectangle' || typeof rawArgs.x_min_mm === 'number' || typeof rawArgs.width_mm === 'number') {
        if (typeof rawArgs.x_min_mm === 'number' && typeof rawArgs.x_max_mm === 'number') {
          state.keepOutZones[id] = { id, kind: 'rect', x_min_mm: Number(rawArgs.x_min_mm), x_max_mm: Number(rawArgs.x_max_mm), y_min_mm: Number(rawArgs.y_min_mm ?? -50), y_max_mm: Number(rawArgs.y_max_mm ?? 50), label };
        } else {
          const cx = Number(rawArgs.x_mm ?? rawArgs.center_x_mm ?? 240);
          const cy = Number(rawArgs.y_mm ?? rawArgs.center_y_mm ?? 0);
          const hw = Math.abs(Number(rawArgs.width_mm ?? 80)) * 0.5;
          const hh = Math.abs(Number(rawArgs.height_mm ?? 80)) * 0.5;
          state.keepOutZones[id] = { id, kind: 'rect', x_min_mm: cx - hw, x_max_mm: cx + hw, y_min_mm: cy - hh, y_max_mm: cy + hh, label };
        }
      } else {
        state.keepOutZones[id] = { id, kind: 'circle', x_mm: Number(rawArgs.x_mm ?? rawArgs.center_x_mm ?? 240), y_mm: Number(rawArgs.y_mm ?? rawArgs.center_y_mm ?? 0), radius_mm: Math.max(5, Number(rawArgs.radius_mm ?? 45)), label };
      }
    }

    function annotationAnchorPx(vp, a) {
      if (typeof a.x_mm === 'number' && typeof a.y_mm === 'number') {
        return mmToRadarPx(vp, a.x_mm, a.y_mm);
      }
      return normToCanvas(a.u_norm, a.v_norm);
    }

    function drawDesk() {
      const vp = computeRadarViewport();
      ctx.clearRect(0, 0, canvas.width, canvas.height);

      const safety = evaluateTcpSafety(state.gripperPose);
      if (radarSafetyBadge) {
        const tag = safety.level === 'danger' ? 'VIOLATION' : (safety.level === 'warn' ? 'WARN' : 'OK');
        radarSafetyBadge.textContent = 'TCP R=' + Math.round(safety.rMm) + 'mm Yaw=' + Math.round(safety.yawDeg) + '° [' + tag + ']';
        radarSafetyBadge.className = 'badge ' + safety.level;
      }
      const zonesList = Object.values(state.keepOutZones);
      if (keepOutBadge) {
        keepOutBadge.textContent = 'Fence: ' + zonesList.length;
        keepOutBadge.className = zonesList.length > 0 ? 'badge warn' : 'badge';
      }

      const startRad = yawDegToRad(RADAR_LIMITS.yawMinDeg);
      const endRad = yawDegToRad(RADAR_LIMITS.yawMaxDeg);
      const rLowPx = RADAR_LIMITS.lowTorqueRadiusMm * vp.pxPerMm;
      const rMaxPx = RADAR_LIMITS.maxReachRadiusMm * vp.pxPerMm;

      // 1. Forbidden yaw dead-zone shading outside [-115°, +28°]
      ctx.save();
      ctx.fillStyle = 'rgba(255, 92, 119, 0.07)';
      ctx.beginPath();
      ctx.moveTo(vp.originX, vp.originY);
      ctx.arc(vp.originX, vp.originY, rMaxPx, endRad, startRad, false);
      ctx.closePath();
      ctx.fill();

      // 2. Allowed max-reach workspace sector (R <= 420mm, [-115°, +28°])
      ctx.fillStyle = 'rgba(76, 201, 240, 0.04)';
      ctx.strokeStyle = '#263850';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(vp.originX, vp.originY);
      ctx.arc(vp.originX, vp.originY, rMaxPx, startRad, endRad, false);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      // 3. Concentric millimeter range rings (150mm, 250mm low-torque comfort ring, 350mm)
      [150, 350].forEach((rMm) => {
        ctx.strokeStyle = 'rgba(36, 49, 70, 0.65)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.arc(vp.originX, vp.originY, rMm * vp.pxPerMm, startRad, endRad, false);
        ctx.stroke();
      });

      // R <= 250mm low-torque comfort ring
      ctx.strokeStyle = 'rgba(61, 220, 151, 0.72)';
      ctx.lineWidth = 1.6;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.arc(vp.originX, vp.originY, rLowPx, startRad, endRad, false);
      ctx.stroke();
      ctx.setLineDash([]);

      // Coordinate crosshairs (+X forward up, +Y left / -Y right)
      ctx.strokeStyle = 'rgba(36, 49, 70, 0.8)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(vp.originX, vp.originY + 35 * vp.pxPerMm);
      ctx.lineTo(vp.originX, vp.originY - rMaxPx);
      ctx.moveTo(vp.originX - rMaxPx * 0.9, vp.originY);
      ctx.lineTo(vp.originX + rMaxPx * 0.7, vp.originY);
      ctx.stroke();

      // 4. [-115°, +28°] Base Yaw Safety Walls
      const yawViolated = safety.rMm > 1e-3 && (safety.yawDeg > RADAR_LIMITS.yawMaxDeg || safety.yawDeg < RADAR_LIMITS.yawMinDeg);
      const minWallPt = {
        x: vp.originX + Math.cos(startRad) * rMaxPx,
        y: vp.originY + Math.sin(startRad) * rMaxPx,
      };
      const maxWallPt = {
        x: vp.originX + Math.cos(endRad) * rMaxPx,
        y: vp.originY + Math.sin(endRad) * rMaxPx,
      };
      ctx.strokeStyle = yawViolated ? '#ff5c77' : 'rgba(255, 183, 3, 0.85)';
      ctx.lineWidth = yawViolated ? 2.6 : 1.8;
      ctx.beginPath();
      ctx.moveTo(vp.originX, vp.originY);
      ctx.lineTo(minWallPt.x, minWallPt.y);
      ctx.moveTo(vp.originX, vp.originY);
      ctx.lineTo(maxWallPt.x, maxWallPt.y);
      ctx.stroke();

      ctx.font = '10px sans-serif';
      ctx.fillStyle = '#8fa3be';
      ctx.fillText('+X 420mm', vp.originX + 5, Math.max(12, vp.originY - rMaxPx + 10));
      ctx.fillStyle = '#3ddc97';
      ctx.fillText('R<=250mm 低力矩圈', vp.originX - 92, vp.originY - rLowPx - 4);
      ctx.fillStyle = yawViolated ? '#ff5c77' : '#ffb703';
      ctx.fillText('+28° Wall', maxWallPt.x + 4, maxWallPt.y + 10);
      ctx.fillText('-115° Wall', Math.max(6, minWallPt.x - 52), Math.min(canvas.height - 6, minWallPt.y + 12));

      // 5. Drop-zone slots
      DROP_SLOTS.forEach((slot) => {
        const sp = mmToRadarPx(vp, slot.x_mm, slot.y_mm);
        const sr = slot.radius_mm * vp.pxPerMm;
        ctx.strokeStyle = 'rgba(143, 163, 190, 0.45)';
        ctx.lineWidth = 1.2;
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, sr, 0, Math.PI * 2);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = 'rgba(143, 163, 190, 0.7)';
        ctx.font = '9px sans-serif';
        ctx.fillText(slot.label, sp.x - 14, sp.y - sr - 3);
      });

      // 6. Dynamic Virtual Keep-Out Zones (F29 define_desk_zone)
      zonesList.forEach((z) => {
        ctx.fillStyle = 'rgba(255, 92, 119, 0.18)';
        ctx.strokeStyle = '#ff5c77';
        ctx.lineWidth = 1.8;
        ctx.setLineDash([4, 3]);
        if (z.kind === 'circle') {
          const zp = mmToRadarPx(vp, z.x_mm, z.y_mm);
          const zr = z.radius_mm * vp.pxPerMm;
          ctx.beginPath();
          ctx.arc(zp.x, zp.y, zr, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();
          ctx.setLineDash([]);
          ctx.fillStyle = '#ff5c77';
          ctx.font = 'bold 10px sans-serif';
          ctx.fillText('⛔ ' + (z.label || z.id), zp.x - zr, zp.y - zr - 4);
        } else {
          const pTopLeft = mmToRadarPx(vp, Math.max(z.x_min_mm, z.x_max_mm), Math.max(z.y_min_mm, z.y_max_mm));
          const pBotRight = mmToRadarPx(vp, Math.min(z.x_min_mm, z.x_max_mm), Math.min(z.y_min_mm, z.y_max_mm));
          const rw = Math.max(4, pBotRight.x - pTopLeft.x);
          const rh = Math.max(4, pBotRight.y - pTopLeft.y);
          ctx.fillRect(pTopLeft.x, pTopLeft.y, rw, rh);
          ctx.strokeRect(pTopLeft.x, pTopLeft.y, rw, rh);
          ctx.setLineDash([]);
          ctx.fillStyle = '#ff5c77';
          ctx.font = 'bold 10px sans-serif';
          ctx.fillText('⛔ ' + (z.label || z.id), pTopLeft.x + 2, Math.max(12, pTopLeft.y - 4));
        }
      });

      // 7. Virtual Spotlight Projection Cone
      if (state.spotlight.active && state.spotlight.light_pct > 0) {
        const srcPx = mmToRadarPx(vp, state.lampPose.x_mm || 0, state.lampPose.y_mm || 0);
        const tgtPx = mmToRadarPx(vp, state.spotlight.x_mm, state.spotlight.y_mm);
        const coneR = Math.max(8, (state.spotlight.cone_radius_mm || 70) * vp.pxPerMm);
        const ang = Math.atan2(tgtPx.y - srcPx.y, tgtPx.x - srcPx.x) + Math.PI * 0.5;
        const alpha = Math.min(0.32, 0.1 + (state.spotlight.light_pct / 100) * 0.22);
        ctx.fillStyle = 'rgba(255, 209, 102, ' + alpha.toFixed(2) + ')';
        ctx.beginPath();
        ctx.moveTo(srcPx.x, srcPx.y);
        ctx.lineTo(tgtPx.x + Math.cos(ang) * coneR, tgtPx.y + Math.sin(ang) * coneR);
        ctx.lineTo(tgtPx.x - Math.cos(ang) * coneR, tgtPx.y - Math.sin(ang) * coneR);
        ctx.closePath();
        ctx.fill();
        ctx.strokeStyle = 'rgba(255, 209, 102, 0.75)';
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.arc(tgtPx.x, tgtPx.y, coneR, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }

      // 8. Desktop Objects (Orange & Blue Bottles, Toppled / Missing Indicators)
      Object.values(state.objects).forEach((o) => {
        const op = mmToRadarPx(vp, o.x_mm, o.y_mm);
        const isOrange = String(o.label || '').toLowerCase().indexOf('orange') !== -1;
        const baseColor = o.present === false ? '#8fa3be' : (isOrange ? '#ff8c42' : '#4cc9f0');
        const rPx = Math.max(6, (o.radius_mm || 28) * vp.pxPerMm * 0.45);
        ctx.strokeStyle = baseColor;
        ctx.fillStyle = baseColor;
        ctx.lineWidth = 2;
        if (o.present === false) {
          ctx.setLineDash([3, 3]);
          ctx.beginPath(); ctx.arc(op.x, op.y, rPx, 0, Math.PI * 2); ctx.stroke();
          ctx.setLineDash([]);
        } else if (o.toppled) {
          ctx.beginPath();
          ctx.ellipse(op.x, op.y, rPx * 1.9, rPx * 0.85, 0, 0, Math.PI * 2);
          ctx.fill();
        } else {
          ctx.beginPath(); ctx.arc(op.x, op.y, rPx, 0, Math.PI * 2); ctx.fill();
        }
        ctx.fillStyle = '#e6edf7';
        ctx.font = '11px sans-serif';
        const suffix = o.present === false ? ' [gone]' : (o.toppled ? ' [toppled]' : '');
        ctx.fillText(o.label + ' (' + Math.round(o.x_mm) + ',' + Math.round(o.y_mm) + ')' + suffix, op.x + rPx + 5, op.y + 4);
      });

      // 9. Spatial AR Annotations (circle / arrow / bbox)
      Object.values(state.annotations).forEach((a) => {
        if (a.surface === 'code') return;
        const col = COLOR_MAP[a.color] || COLOR_MAP.accent;
        const p1 = annotationAnchorPx(vp, a);
        ctx.save();
        if (a.shape === 'circle') {
          const rPx = Math.max(12, (a.radius_norm || 0.075) * canvas.height);
          ctx.strokeStyle = col;
          ctx.lineWidth = 2.4;
          ctx.beginPath();
          ctx.arc(p1.x, p1.y, rPx, 0, Math.PI * 2);
          ctx.stroke();
          if (a.label) {
            ctx.fillStyle = col;
            ctx.font = 'bold 11px sans-serif';
            ctx.fillText(a.label, p1.x + rPx + 5, p1.y + 4);
          }
        } else if (a.shape === 'arrow') {
          const p2 = (typeof a.to_x_mm === 'number' && typeof a.to_y_mm === 'number')
            ? mmToRadarPx(vp, a.to_x_mm, a.to_y_mm)
            : normToCanvas(a.to_u_norm ?? (a.u_norm + 0.12), a.to_v_norm ?? (a.v_norm - 0.08));
          drawArrow(p1.x, p1.y, p2.x, p2.y, col);
          if (a.label) {
            ctx.fillStyle = col;
            ctx.font = 'bold 11px sans-serif';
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

      // 10. Bounded TCP Historical Trajectory Trail
      if (state.tcpTrail.length > 1) {
        for (let i = 1; i < state.tcpTrail.length; i++) {
          const pt0 = mmToRadarPx(vp, state.tcpTrail[i - 1].x_mm, state.tcpTrail[i - 1].y_mm);
          const pt1 = mmToRadarPx(vp, state.tcpTrail[i].x_mm, state.tcpTrail[i].y_mm);
          const alpha = 0.18 + (i / state.tcpTrail.length) * 0.72;
          ctx.strokeStyle = state.tcpTrail[i].holding
            ? ('rgba(61, 220, 151, ' + alpha.toFixed(2) + ')')
            : ('rgba(76, 201, 240, ' + alpha.toFixed(2) + ')');
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.moveTo(pt0.x, pt0.y);
          ctx.lineTo(pt1.x, pt1.y);
          ctx.stroke();
        }
      }

      // 11. Base Origin (0, 0) & Current Gripper TCP Reticle
      ctx.fillStyle = '#1c2738';
      ctx.strokeStyle = '#8fa3be';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(vp.originX, vp.originY, 7, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = '#8fa3be';
      ctx.font = 'bold 10px sans-serif';
      ctx.fillText('BASE (0,0)', vp.originX - 26, vp.originY + 19);

      const tcpPx = mmToRadarPx(vp, state.gripperPose.x_mm, state.gripperPose.y_mm);
      const tcpColor = safety.level === 'danger' ? '#ff5c77' : (state.holdingObject ? '#3ddc97' : (safety.level === 'warn' ? '#ffb703' : '#4cc9f0'));
      ctx.strokeStyle = 'rgba(230, 237, 247, 0.35)';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(vp.originX, vp.originY);
      ctx.lineTo(tcpPx.x, tcpPx.y);
      ctx.stroke();

      ctx.strokeStyle = tcpColor;
      ctx.fillStyle = tcpColor;
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.arc(tcpPx.x, tcpPx.y, 6, 0, Math.PI * 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(tcpPx.x - 9, tcpPx.y); ctx.lineTo(tcpPx.x + 9, tcpPx.y);
      ctx.moveTo(tcpPx.x, tcpPx.y - 9); ctx.lineTo(tcpPx.x, tcpPx.y + 9);
      ctx.stroke();
      ctx.font = 'bold 10px sans-serif';
      ctx.fillText('TCP Z=' + Math.round(state.gripperPose.z_mm) + (state.holdingObject ? ' [HOLD]' : ''), tcpPx.x + 10, tcpPx.y - 6);

      ctx.restore();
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
      if (evt.kind === 'telemetry' && evt.payload) {
        let needsRadarRedraw = false;
        if (Array.isArray(evt.payload.items)) {
          evt.payload.items.forEach((o) => { state.objects[o.label] = o; });
          needsRadarRedraw = true;
        }
        if (typeof evt.payload.holding_object === 'boolean') {
          state.holdingObject = evt.payload.holding_object;
          needsRadarRedraw = true;
        }
        if (evt.payload.gripper_pose && typeof evt.payload.gripper_pose === 'object') {
          state.gripperPose = Object.assign({}, state.gripperPose, evt.payload.gripper_pose);
          pushTcpTrail(state.gripperPose, evt.ts_ms);
          needsRadarRedraw = true;
        }
        if (evt.payload.lamp_pose && typeof evt.payload.lamp_pose === 'object') {
          state.lampPose = Object.assign({}, state.lampPose, evt.payload.lamp_pose);
          needsRadarRedraw = true;
        }
        if (typeof evt.payload.light_percent === 'number') {
          state.spotlight.light_pct = evt.payload.light_percent;
          state.spotlight.active = evt.payload.light_percent > 0;
          needsRadarRedraw = true;
        }
        if (evt.payload.kind === 'spotlight_point') {
          state.spotlight = {
            active: Number(evt.payload.light_pct ?? 85) > 0,
            x_mm: Number(evt.payload.x_mm ?? state.spotlight.x_mm),
            y_mm: Number(evt.payload.y_mm ?? state.spotlight.y_mm),
            light_pct: Number(evt.payload.light_pct ?? 85),
            cone_radius_mm: 70,
          };
          needsRadarRedraw = true;
        }
        if (Array.isArray(evt.payload.keep_out_zones)) {
          state.keepOutZones = {};
          evt.payload.keep_out_zones.forEach((z) => applyZoneMutation(Object.assign({ action: 'add' }, z)));
          needsRadarRedraw = true;
        }
        if (typeof evt.payload.epoch === 'number') {
          state.epoch = evt.payload.epoch;
          const eb = document.getElementById('epochBadge');
          if (eb) eb.textContent = 'epoch ' + state.epoch;
        }
        if (needsRadarRedraw) drawDesk();
      }
      const invokedTool = String(evt.key || p.toolName || '');
      const invokedArgs = (p.args && typeof p.args === 'object') ? p.args : p;
      if (invokedTool === 'spotlight_point') {
        const pct = Number(invokedArgs.light_pct ?? 85);
        state.spotlight = {
          active: pct > 0,
          x_mm: Number(invokedArgs.x_mm ?? state.spotlight.x_mm),
          y_mm: Number(invokedArgs.y_mm ?? state.spotlight.y_mm),
          light_pct: pct,
          cone_radius_mm: Number(invokedArgs.cone_radius_mm ?? 70),
        };
        drawDesk();
      } else if (invokedTool === 'define_desk_zone') {
        applyZoneMutation(invokedArgs);
        drawDesk();
      } else if (p.type === 'embodied.cue' && p.gesture === 'lamp_set' && typeof p.light_pct === 'number') {
        state.spotlight.light_pct = p.light_pct;
        state.spotlight.active = p.light_pct > 0;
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
        state.spotlight.light_pct = 0;
        state.spotlight.active = false;
        renderSkydiveBadge();
        drawDesk();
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

    const IS_OFFLINE_BUILD = ${offline ? 'true' : 'false'};
    const replay = {
      active: IS_OFFLINE_BUILD || Boolean(EMBEDDED_ARCHIVE),
      events: [],
      markers: [],
      safetyMarkers: [],
      speed: 1,
      playing: false,
      startMs: 0,
      durationMs: 0,
      offsetMs: 0,
      eventIdx: -1,
    };
    const modeBadge = document.getElementById('modeBadge');
    const scrubber = document.getElementById('scrubber');
    const playBtn = document.getElementById('playBtn');
    const stepBackBtn = document.getElementById('stepBackBtn');
    const stepFwdBtn = document.getElementById('stepFwdBtn');
    const replayMarkersTrack = document.getElementById('replayMarkersTrack');
    const nextSafetyMarkerBtn = document.getElementById('nextSafetyMarkerBtn');
    const timeLabel = document.getElementById('timeLabel');
    const loadArchiveBtn = document.getElementById('loadArchiveBtn');
    const replayFileInput = document.getElementById('replayFileInput');
    const exitReplayBtn = document.getElementById('exitReplayBtn');
    let liveWs = null;

    function sendLiveControl(payload) {
      // Hard replay outbound quarantine: never emit live physical/ORCH RPCs during replay!
      if (replay.active || IS_OFFLINE_BUILD) return false;
      if (liveWs && liveWs.readyState === WebSocket.OPEN) {
        liveWs.send(JSON.stringify(payload));
        return true;
      }
      return false;
    }

    function updateReplayModeUi() {
      if (modeBadge) {
        if (IS_OFFLINE_BUILD) {
          modeBadge.textContent = 'OFFLINE REPLAY';
          modeBadge.className = 'badge warn';
        } else if (replay.active) {
          modeBadge.textContent = 'REPLAY QUARANTINED (离线隔离)';
          modeBadge.className = 'badge warn';
        } else {
          modeBadge.textContent = 'LIVE WS';
          modeBadge.className = 'badge';
        }
      }
      if (exitReplayBtn) {
        exitReplayBtn.style.display = (!IS_OFFLINE_BUILD && replay.active) ? 'inline-block' : 'none';
      }
      if (playBtn) {
        playBtn.textContent = replay.playing ? '⏸ Pause' : '▶ Play';
      }
    }

    function extractArchiveMarkers(evs, startMs, durationMs) {
      const out = [];
      for (let i = 0; i < evs.length; i++) {
        const evt = evs[i];
        const p = evt.payload || {};
        const dualType = typeof p.type === 'string' ? p.type : '';
        const toolName = String(evt.key || p.toolName || p.tool || '');
        const args = (p.args && typeof p.args === 'object') ? p.args : {};
        const code = typeof p.code === 'string' ? p.code : '';
        const offsetMs = Math.max(0, evt.ts_ms - startMs);
        const ratio = durationMs > 0 ? Math.min(1, Math.max(0, offsetMs / durationMs)) : (evs.length > 1 ? i / (evs.length - 1) : 0);

        if ((toolName === 'run_skill' && (args.skill === 'stop' || p.skill === 'stop')) || code === 'estop' || p.event === 'kws_stop' || p.skill === 'stop') {
          out.push({ id: 'm_' + evt.seq, eventIndex: i, offsetMs, ratio, category: 'emergency_stop', severity: 'danger', label: 'E-STOP 急停' });
        } else if (dualType === 'skydive.human_override' || toolName === 'human_override') {
          out.push({ id: 'm_' + evt.seq, eventIndex: i, offsetMs, ratio, category: 'human_override', severity: 'danger', label: 'HUMAN OVERRIDE' });
        } else if ((evt.kind === 'safety' && dualType !== 'skydive.human_override_resumed') || dualType === 'skydive.tool_blocked' || (evt.kind === 'tool_rpc' && ((code && code !== 'ok') || p.ok === false))) {
          out.push({ id: 'm_' + evt.seq, eventIndex: i, offsetMs, ratio, category: 'safety_block', severity: 'warn', label: 'SAFETY INTERCEPT: ' + (toolName || code || 'block') });
        } else if (evt.kind === 'tool_rpc' || dualType === 'embodied.tool_invoked') {
          out.push({ id: 'm_' + evt.seq, eventIndex: i, offsetMs, ratio, category: 'tool_rpc', severity: 'accent', label: 'TOOL: ' + (toolName || 'rpc') });
        }
      }
      return out;
    }

    function resetVisualState() {
      state.barge = 0;
      state.blocks = 0;
      state.tasks = {};
      state.objects = {};
      state.annotations = {};
      state.keepOutZones = {};
      state.gripperPose = { x_mm: 180, y_mm: 0, z_mm: 180, pitch_deg: -45, roll_deg: 0, claw_deg: 25 };
      state.lampPose = { x_mm: 120, y_mm: 0, z_mm: 240, pitch_deg: -45, roll_deg: 0, claw_deg: 25 };
      state.holdingObject = false;
      state.spotlight = { active: false, x_mm: 220, y_mm: 0, light_pct: 0, cone_radius_mm: 70 };
      state.tcpTrail = [];
      state.latency = null;
      state.visualPushes = 0;
      state.overrideActive = false;
      voiceLog.innerHTML = '';
      safetyLog.innerHTML = '';
      orchList.innerHTML = '';
      document.getElementById('bargeBadge').textContent = 'barge-in: 0';
      document.getElementById('safetyBadge').textContent = 'blocks: 0';
      document.getElementById('orchCount').textContent = '0 tasks';
      const vb = document.getElementById('visualPushBadge');
      if (vb) vb.textContent = 'VLM: 0';
    }

    function renderReplayAtIndex(targetIdx, customOffsetMs) {
      const evs = replay.events;
      const clamped = Math.max(-1, Math.min(evs.length - 1, targetIdx));
      resetVisualState();
      for (let i = 0; i <= clamped; i++) {
        applyEvent(evs[i]);
      }
      replay.eventIdx = clamped;
      if (typeof customOffsetMs === 'number') {
        replay.offsetMs = Math.max(0, Math.min(replay.durationMs, customOffsetMs));
      } else {
        replay.offsetMs = clamped >= 0 ? Math.max(0, evs[clamped].ts_ms - replay.startMs) : 0;
      }
      if (scrubber) scrubber.value = String(Math.round(replay.offsetMs));
      if (timeLabel) {
        timeLabel.textContent = (replay.offsetMs / 1000).toFixed(1) + 's / ' + (replay.durationMs / 1000).toFixed(1) + 's (' + (clamped + 1) + '/' + evs.length + ')';
      }
      renderSkydiveBadge();
      renderLatencyBadges();
      drawDesk();
    }

    function seekReplayOffset(offsetMs) {
      const evs = replay.events;
      const clampedOffset = Math.max(0, Math.min(replay.durationMs, offsetMs));
      const targetTs = replay.startMs + clampedOffset;
      let lo = 0, hi = evs.length - 1, ans = -1;
      while (lo <= hi) {
        const mid = (lo + hi) >> 1;
        if (evs[mid].ts_ms <= targetTs) { ans = mid; lo = mid + 1; }
        else { hi = mid - 1; }
      }
      renderReplayAtIndex(ans, clampedOffset);
    }

    function loadArchiveIntoReplay(archive) {
      if (!archive || !Array.isArray(archive.events)) return;
      replay.playing = false;
      replay.active = true;
      if (liveWs && liveWs.readyState === WebSocket.OPEN) {
        liveWs.send(JSON.stringify({ type: 'replay.set_active', active: true }));
      }
      const evs = archive.events.slice().sort((a, b) => (a.ts_ms - b.ts_ms) || (a.seq - b.seq));
      replay.events = evs;
      replay.startMs = evs.length ? evs[0].ts_ms : (archive.start_ms || 0);
      const endMs = evs.length ? evs[evs.length - 1].ts_ms : (archive.end_ms || replay.startMs);
      replay.durationMs = Math.max(0, endMs - replay.startMs);
      replay.markers = extractArchiveMarkers(evs, replay.startMs, replay.durationMs);
      replay.safetyMarkers = replay.markers.filter((m) => m.category !== 'tool_rpc');

      if (scrubber) {
        scrubber.min = '0';
        scrubber.max = String(Math.max(1, Math.round(replay.durationMs)));
      }
      if (nextSafetyMarkerBtn) {
        nextSafetyMarkerBtn.textContent = '⚠ 安全锚点 (' + replay.safetyMarkers.length + ')';
      }
      if (replayMarkersTrack) {
        replayMarkersTrack.innerHTML = replay.markers.map((m) =>
          '<button type="button" class="marker-pin ' + m.severity + '" data-marker-idx="' + m.eventIndex + '" style="left:' + (m.ratio * 100).toFixed(2) + '%" title="' + escapeHtml(m.label + ' @ ' + (m.offsetMs / 1000).toFixed(2) + 's') + '"></button>'
        ).join('');
        replayMarkersTrack.querySelectorAll('.marker-pin').forEach((pin) => {
          pin.addEventListener('click', () => {
            replay.playing = false;
            updateReplayModeUi();
            renderReplayAtIndex(Number(pin.getAttribute('data-marker-idx')));
          });
        });
      }
      updateReplayModeUi();
      renderReplayAtIndex(evs.length - 1, replay.durationMs);
    }

    if (scrubber) {
      scrubber.addEventListener('input', () => {
        if (!replay.active) return;
        replay.playing = false;
        updateReplayModeUi();
        seekReplayOffset(Number(scrubber.value));
      });
    }
    if (playBtn) {
      playBtn.addEventListener('click', () => {
        if (!replay.active || replay.events.length === 0) return;
        if (!replay.playing && replay.offsetMs >= replay.durationMs && replay.eventIdx >= replay.events.length - 1) {
          renderReplayAtIndex(-1, 0);
        }
        replay.playing = !replay.playing;
        updateReplayModeUi();
      });
    }
    if (stepBackBtn) {
      stepBackBtn.addEventListener('click', () => {
        if (!replay.active) return;
        replay.playing = false;
        updateReplayModeUi();
        renderReplayAtIndex(Math.max(-1, replay.eventIdx - 1));
      });
    }
    if (stepFwdBtn) {
      stepFwdBtn.addEventListener('click', () => {
        if (!replay.active || replay.events.length === 0) return;
        replay.playing = false;
        updateReplayModeUi();
        renderReplayAtIndex(Math.min(replay.events.length - 1, replay.eventIdx + 1));
      });
    }
    document.querySelectorAll('[data-replay-speed]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const sp = Number(btn.getAttribute('data-replay-speed'));
        if ([0.5, 1, 2, 4].indexOf(sp) === -1) return;
        replay.speed = sp;
        document.querySelectorAll('[data-replay-speed]').forEach((b) => b.classList.toggle('active', b === btn));
      });
    });
    if (nextSafetyMarkerBtn) {
      nextSafetyMarkerBtn.addEventListener('click', () => {
        if (!replay.active || replay.safetyMarkers.length === 0) return;
        replay.playing = false;
        updateReplayModeUi();
        const next = replay.safetyMarkers.find((m) => m.eventIndex > replay.eventIdx) || replay.safetyMarkers[0];
        renderReplayAtIndex(next.eventIndex);
      });
    }
    if (loadArchiveBtn && replayFileInput) {
      loadArchiveBtn.addEventListener('click', () => replayFileInput.click());
      replayFileInput.addEventListener('change', async () => {
        const file = replayFileInput.files && replayFileInput.files[0];
        if (!file) return;
        const buf = await file.arrayBuffer();
        const bytes = new Uint8Array(buf);
        if (bytes.length > 0 && bytes[0] === 0x7b) {
          const parsed = JSON.parse(new TextDecoder().decode(bytes));
          loadArchiveIntoReplay(parsed);
          return;
        }
        if (!IS_OFFLINE_BUILD) {
          const resp = await fetch('/api/replay/decode-zst', { method: 'POST', body: bytes });
          const json = await resp.json();
          if (json && json.ok && json.archive) {
            loadArchiveIntoReplay(json.archive);
          }
        }
      });
    }
    if (exitReplayBtn) {
      exitReplayBtn.addEventListener('click', () => {
        if (IS_OFFLINE_BUILD) return;
        replay.playing = false;
        replay.active = false;
        if (liveWs && liveWs.readyState === WebSocket.OPEN) {
          liveWs.send(JSON.stringify({ type: 'replay.set_active', active: false }));
        }
        resetVisualState();
        updateReplayModeUi();
        renderSkydiveBadge();
        renderLatencyBadges();
        drawDesk();
      });
    }

    let lastTickMs = performance.now();
    setInterval(() => {
      const now = performance.now();
      const dt = Math.max(0, now - lastTickMs);
      lastTickMs = now;
      if (!replay.active || !replay.playing) return;
      if (replay.durationMs <= 0) {
        renderReplayAtIndex(replay.events.length - 1, 0);
        replay.playing = false;
        updateReplayModeUi();
        return;
      }
      const nextOff = Math.min(replay.durationMs, replay.offsetMs + dt * replay.speed);
      seekReplayOffset(nextOff);
      if (nextOff >= replay.durationMs) {
        replay.playing = false;
        updateReplayModeUi();
      }
    }, 33);

    if (EMBEDDED_ARCHIVE && Array.isArray(EMBEDDED_ARCHIVE.events)) {
      loadArchiveIntoReplay(EMBEDDED_ARCHIVE);
    }
    if (!IS_OFFLINE_BUILD) {
      const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
      const ws = new WebSocket(proto + '//' + location.host + '/ws');
      liveWs = ws;
      ws.onmessage = (m) => {
        if (replay.active) return;
        try { applyEvent(JSON.parse(m.data)); } catch {}
      };

      setInterval(() => {
        if (replay.active) return;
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
          sendLiveControl({ type: 'skydive.clear_annotations', reason: 'stage_console_button' });
        });
      }
      const omniboxForm = document.getElementById('omniboxForm');
      const omniboxInput = document.getElementById('omniboxInput');
      const sendOmniboxValue = (rawVal) => {
        const trimmed = String(rawVal || '').trim();
        if (!trimmed) return;
        if (trimmed.startsWith('/')) {
          sendLiveControl({ type: 'omnibox.slash_command', raw: trimmed });
        } else {
          sendLiveControl({ type: 'omnibox.text_input', text: trimmed });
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
          sendLiveControl({ type: 'skydive.set_mode', mode: nextMode, reason: 'stage_console_button' });
        });
      }
      if (humanOverrideBtn) {
        humanOverrideBtn.addEventListener('click', () => {
          if (state.overrideActive) {
            sendLiveControl({ type: 'skydive.resume_override', source: 'ui_button' });
          } else {
            sendLiveControl({ type: 'human_override', source: 'ui_button' });
          }
        });
      }
      window.addEventListener('keydown', (e) => {
        if (e.key === 'Escape') {
          e.preventDefault();
          sendLiveControl({ type: 'human_override', source: 'esc_hotkey' });
        }
      });
      const toggleBtn = document.getElementById('toggleModeBtn');
      const pttBtn = document.getElementById('pttHoldBtn');
      const audioModes = ['embodied-farfield', 'stage-ptt', 'stage-headset'];
      let curMode = 'embodied-farfield';
      if (toggleBtn) {
        toggleBtn.addEventListener('click', () => {
          if (replay.active) return;
          const nextIdx = (audioModes.indexOf(curMode) + 1) % audioModes.length;
          curMode = audioModes[nextIdx];
          sendLiveControl({ action: 'set_audio_mode', mode: curMode });
          sendLiveControl({ type: 'voice.set_audio_mode', mode: curMode });
        });
      }
      const sendPtt = (pressed) => {
        if (replay.active) return;
        if (pttBtn) pttBtn.style.borderColor = pressed ? '#3ddc97' : '#243146';
        sendLiveControl({ action: 'set_ptt', pressed });
      };
      if (pttBtn) {
        pttBtn.addEventListener('mousedown', () => sendPtt(true));
        pttBtn.addEventListener('mouseup', () => sendPtt(false));
        pttBtn.addEventListener('mouseleave', () => sendPtt(false));
      }
      window.addEventListener('keydown', (e) => { if (e.code === 'Space' && !e.repeat) sendPtt(true); });
      window.addEventListener('keyup', (e) => { if (e.code === 'Space') sendPtt(false); });
    }
    updateReplayModeUi();
    renderSkydiveBadge();
    if (!replay.active) drawDesk();
  </script>
</body>
</html>`;
}
