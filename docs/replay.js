(function () {
  "use strict";

  const DATA = window.F1TENTH_REPLAY_DATA;
  if (!DATA || !DATA.scenarios || !DATA.scenarios.length) return;

  const I18N = {
    en: {
      pageTitle: "F1TENTH Real-Time Frenet Overtaking",
      pageSub: 'Interactive replay from verified 10 Hz simulator runs (engine <code>9b24294</code>, offline 5 mm / 1 mm domains, three-disc collision checking).',
      linkRepo: "GitHub",
      linkRos2: "ROS 2 vehicle repo",
      langBtn: "繁體中文",
      play: "Play",
      pause: "Pause",
      reset: "Reset",
      follow: "Follow",
      overview: "Overview",
      cands: "5 candidates (C1-C5)",
      discs: "3-disc envelopes",
      corridor: "Safe corridor",
      pred: "Lead rollout",
      chartSpeed: "Speed (m/s) · Ego vs Lead",
      chartClr: "3-Disc Clearance (cm · 9 / 20 cm guards)",
      chartLat: "Lateral Offset d (m) & Decision Mode",
      chartTime: "Cycle & Plan+Dec Latency (ms · 10 Hz = 100 ms)",
      footer: "Click or drag any chart to seek. Keyboard: Space play/pause, Left/Right step frame, R reset. Scroll to zoom, drag to pan.",
      statPasses: "Passes",
      statEvents: "Events",
      statP50: "Cycle p50",
      statMinClr: "Min 3-disc clr",
      hudArc: "Arc s / Gap",
      hudSpeed: "Speed (Ego / Lead)",
      hudClr: "3-Disc Clearance",
      hudStep: "Cycle / Selected",
      legEgo: "Ego & selected path",
      legLead: "Lead & rollout",
      legValid: "Valid candidates",
      legRej: "Rejected candidates",
      legRace: "Raceline (8 m/s)",
      legWait: "Hairpin wait zone",
      modes: {
        cruise: "CRUISE",
        pass: "PASS",
        return: "RETURN",
        follow: "FOLLOW",
        raceline: "RACELINE",
        yield: "YIELD",
      },
    },
    zh: {
      pageTitle: "F1TENTH 即時 Frenet 雙車超車規劃",
      pageSub: '基於已驗證 10 Hz 模擬器實測資料（核心版本 <code>9b24294</code>、5 mm / 1 mm 離線安全域、三圓車體碰撞檢查）之互動回放。',
      linkRepo: "GitHub",
      linkRos2: "ROS 2 實車倉庫",
      langBtn: "English",
      play: "播放",
      pause: "暫停",
      reset: "重設",
      follow: "跟車視角",
      overview: "全圖視角",
      cands: "五候選路徑 (C1–C5)",
      discs: "三圓外包圓",
      corridor: "安全走廊",
      pred: "前車預測軌跡",
      chartSpeed: "車速（m/s）· 自車 vs 前車",
      chartClr: "三圓車間淨空（cm · 9 / 20 cm 門檻）",
      chartLat: "橫向偏移 d（m）與決策模式",
      chartTime: "單步與規劃決策耗時（ms · 10 Hz = 100 ms）",
      footer: "點擊或拖曳任一遙測圖表即可跳轉時間。快捷鍵：空白鍵播放／暫停、左右方向鍵單步微調、R 重設視角。滾輪縮放、拖曳平移。",
      statPasses: "完成超車",
      statEvents: "碰撞事件",
      statP50: "週期中位",
      statMinClr: "最小淨空",
      hudArc: "弧長 s / 前後距",
      hudSpeed: "車速（自 / 前）",
      hudClr: "三圓車間淨空",
      hudStep: "單步耗時 / 選路",
      legEgo: "自車與選定路徑",
      legLead: "前車與預測",
      legValid: "可行候選",
      legRej: "拒絕候選",
      legRace: "最佳化線 (8 m/s)",
      legWait: "急彎等待區",
      modes: {
        cruise: "巡航 CRUISE",
        pass: "超車 PASS",
        return: "回中線 RETURN",
        follow: "跟車 FOLLOW",
        raceline: "最佳化線 RACELINE",
        yield: "讓行 YIELD",
      },
    },
  };

  const MODE_COLORS = {
    cruise: "#475569",
    pass: "#2563eb",
    return: "#0d9488",
    follow: "#d97706",
    raceline: "#7c3aed",
    yield: "#e11d48",
  };

  const MODE_BANDS = {
    cruise: "rgba(148,163,184,0.08)",
    pass: "rgba(37,99,235,0.14)",
    return: "rgba(13,148,136,0.14)",
    follow: "rgba(217,119,6,0.14)",
    raceline: "rgba(124,58,237,0.13)",
    yield: "rgba(225,29,72,0.18)",
  };

  const params = new URLSearchParams(window.location.search);
  let lang = (params.get("lang") || "").toLowerCase().startsWith("zh") ? "zh" : "en";
  let scIndex = 0;
  let frameIdx = 0;
  let playing = true;
  let speedMul = 1.0;
  let camMode = "follow";
  let userZoom = 1.0;
  let panOffset = [0, 0];
  let smoothCam = null;
  let lastTick = 0;
  let accTime = 0;

  const els = {
    pageTitle: document.getElementById("pageTitle"),
    pageSub: document.getElementById("pageSub"),
    linkRepo: document.getElementById("linkRepo"),
    linkRos2: document.getElementById("linkRos2"),
    langToggle: document.getElementById("langToggle"),
    tabs: document.getElementById("scenarioTabs"),
    scTitle: document.getElementById("scenarioTitle"),
    scSummary: document.getElementById("scenarioSummary"),
    scStats: document.getElementById("scenarioStats"),
    btnPlay: document.getElementById("btnPlay"),
    btnReset: document.getElementById("btnReset"),
    camFollow: document.getElementById("camFollow"),
    camOverview: document.getElementById("camOverview"),
    trackCanvas: document.getElementById("trackCanvas"),
    modeBadge: document.getElementById("modeBadge"),
    scrubber: document.getElementById("scrubber"),
    timeReadout: document.getElementById("timeReadout"),
    chkCands: document.getElementById("chkCands"),
    chkDiscs: document.getElementById("chkDiscs"),
    chkCorridor: document.getElementById("chkCorridor"),
    chkPred: document.getElementById("chkPred"),
    lblCands: document.getElementById("lblCands"),
    lblDiscs: document.getElementById("lblDiscs"),
    lblCorridor: document.getElementById("lblCorridor"),
    lblPred: document.getElementById("lblPred"),
    liveHud: document.getElementById("liveHud"),
    legendBar: document.getElementById("legendBar"),
    chartSpeed: document.getElementById("chartSpeed"),
    chartClr: document.getElementById("chartClr"),
    chartLat: document.getElementById("chartLat"),
    chartTime: document.getElementById("chartTime"),
    chartTitleSpeed: document.getElementById("chartTitleSpeed"),
    chartTitleClr: document.getElementById("chartTitleClr"),
    chartTitleLat: document.getElementById("chartTitleLat"),
    chartTitleTime: document.getElementById("chartTitleTime"),
    chartValSpeed: document.getElementById("chartValSpeed"),
    chartValClr: document.getElementById("chartValClr"),
    chartValLat: document.getElementById("chartValLat"),
    chartValTime: document.getElementById("chartValTime"),
    footerNote: document.getElementById("footerNote"),
  };

  function sc() { return DATA.scenarios[scIndex]; }
  function track() { return DATA.tracks[sc().track]; }
  function t() { return I18N[lang]; }

  function applyLang() {
    const tr = t();
    document.documentElement.lang = lang === "zh" ? "zh-Hant" : "en";
    els.pageTitle.textContent = tr.pageTitle;
    els.pageSub.innerHTML = tr.pageSub;
    els.linkRepo.textContent = tr.linkRepo;
    els.linkRos2.textContent = tr.linkRos2;
    els.langToggle.textContent = tr.langBtn;
    els.btnPlay.textContent = playing ? tr.pause : tr.play;
    els.btnReset.textContent = tr.reset;
    els.camFollow.textContent = tr.follow;
    els.camOverview.textContent = tr.overview;
    els.lblCands.textContent = tr.cands;
    els.lblDiscs.textContent = tr.discs;
    els.lblCorridor.textContent = tr.corridor;
    els.lblPred.textContent = tr.pred;
    els.chartTitleSpeed.textContent = tr.chartSpeed;
    els.chartTitleClr.textContent = tr.chartClr;
    els.chartTitleLat.textContent = tr.chartLat;
    els.chartTitleTime.textContent = tr.chartTime;
    els.footerNote.textContent = tr.footer;

    renderTabs();
    renderScenarioMeta();
    renderLegend();
    drawAll();
  }

  function renderTabs() {
    els.tabs.innerHTML = "";
    DATA.scenarios.forEach((s, idx) => {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "tab-btn" + (idx === scIndex ? " active" : "");
      btn.textContent = lang === "zh" ? s.tab_zh : s.tab_en;
      btn.addEventListener("click", () => selectScenario(idx));
      els.tabs.appendChild(btn);
    });
  }

  function renderScenarioMeta() {
    const s = sc();
    const tr = t();
    els.scTitle.textContent = lang === "zh" ? s.title_zh : s.title_en;
    els.scSummary.textContent = lang === "zh" ? s.summary_zh : s.summary_en;
    const m = s.meta;
    els.scStats.innerHTML = `
      <span class="stat-pill">${tr.statPasses}<strong>${m.passes}</strong></span>
      <span class="stat-pill">${tr.statEvents}<strong>${m.events}</strong></span>
      <span class="stat-pill">${tr.statP50}<strong>${m.p50_ms.toFixed(2)} ms</strong></span>
      <span class="stat-pill">${tr.statMinClr}<strong>${m.min_clr_cm.toFixed(1)} cm</strong></span>
    `;
  }

  function renderLegend() {
    const tr = t();
    const items = [
      ["#2563eb", tr.legEgo],
      ["#f59e0b", tr.legLead],
      ["#64748b", tr.legValid],
      ["#e11d48", tr.legRej],
      ["#7c3aed", tr.legRace],
      ["#f59e0b", tr.legWait],
    ];
    els.legendBar.innerHTML = items
      .map(([c, label]) => `<span class="legend-item"><span class="swatch" style="background:${c}"></span>${label}</span>`)
      .join("");
  }

  function selectScenario(idx) {
    scIndex = idx;
    frameIdx = 0;
    accTime = 0;
    userZoom = 1.0;
    panOffset = [0, 0];
    smoothCam = null;
    camMode = sc().cam_mode || "follow";
    updateCamButtons();
    els.scrubber.max = Math.max(0, sc().frames.length - 1);
    els.scrubber.value = "0";
    renderTabs();
    renderScenarioMeta();
    drawAll();
  }

  function updateCamButtons() {
    document.querySelectorAll(".cam-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.cam === camMode);
    });
  }

  function setupCanvas(canvas) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(10, Math.round(rect.width * dpr));
    const h = Math.max(10, Math.round(rect.height * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w: rect.width, h: rect.height };
  }

  function trackBounds(trData) {
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const arr of [trData.left, trData.right]) {
      for (let i = 0; i < arr.length; i++) {
        const [x, y] = arr[i];
        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
      }
    }
    return { minX, maxX, minY, maxY };
  }

  function drawTrack() {
    const { ctx, w, h } = setupCanvas(els.trackCanvas);
    const s = sc();
    const trData = track();
    const fr = s.frames[frameIdx];
    const body = DATA.body;

    // Camera center & scale (px per meter)
    let cx, cy, scale;
    if (camMode === "overview") {
      const b = trackBounds(trData);
      cx = (b.minX + b.maxX) * 0.5 + panOffset[0];
      cy = (b.minY + b.maxY) * 0.5 + panOffset[1];
      const pad = 1.2;
      const sx = w / (b.maxX - b.minX + pad * 2);
      const sy = h / (b.maxY - b.minY + pad * 2);
      scale = Math.min(sx, sy) * userZoom;
    } else {
      const ex = fr.ego[0], ey = fr.ego[1], yaw = fr.ego[2];
      const lx = fr.lead[0], ly = fr.lead[1];
      const dCar = Math.hypot(ex - lx, ey - ly);
      const aheadX = Math.cos(yaw) * 1.4;
      const aheadY = Math.sin(yaw) * 1.4;
      const tx = dCar < 6.5 ? 0.65 * ex + 0.35 * lx + 0.6 * aheadX : ex + aheadX;
      const ty = dCar < 6.5 ? 0.65 * ey + 0.35 * ly + 0.6 * aheadY : ey + aheadY;
      if (!smoothCam) smoothCam = [tx, ty];
      else {
        smoothCam[0] = smoothCam[0] * 0.72 + tx * 0.28;
        smoothCam[1] = smoothCam[1] * 0.72 + ty * 0.28;
      }
      cx = smoothCam[0] + panOffset[0];
      cy = smoothCam[1] + panOffset[1];
      const halfSpanM = s.track === "my_map" ? 4.4 : 6.4;
      scale = (w / (halfSpanM * 2)) * userZoom;
    }

    const toX = (x) => w * 0.5 + (x - cx) * scale;
    const toY = (y) => h * 0.5 - (y - cy) * scale;

    ctx.fillStyle = "#e8ecf0";
    ctx.fillRect(0, 0, w, h);

    // Road polygon
    const drawBand = (leftArr, rightArr, fillStyle, strokeStyle, lw) => {
      if (!leftArr.length || !rightArr.length) return;
      ctx.beginPath();
      ctx.moveTo(toX(leftArr[0][0]), toY(leftArr[0][1]));
      for (let i = 1; i < leftArr.length; i++) ctx.lineTo(toX(leftArr[i][0]), toY(leftArr[i][1]));
      ctx.lineTo(toX(leftArr[0][0]), toY(leftArr[0][1]));
      ctx.lineTo(toX(rightArr[0][0]), toY(rightArr[0][1]));
      for (let i = rightArr.length - 1; i >= 0; i--) ctx.lineTo(toX(rightArr[i][0]), toY(rightArr[i][1]));
      ctx.closePath();
      if (fillStyle) { ctx.fillStyle = fillStyle; ctx.fill(); }
      if (strokeStyle) { ctx.strokeStyle = strokeStyle; ctx.lineWidth = lw || 1; ctx.stroke(); }
    };

    const drawPoly = (arr, closed, color, lw, dash) => {
      if (!arr || arr.length < 2) return;
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(toX(arr[0][0]), toY(arr[0][1]));
      for (let i = 1; i < arr.length; i++) ctx.lineTo(toX(arr[i][0]), toY(arr[i][1]));
      if (closed) ctx.closePath();
      ctx.strokeStyle = color;
      ctx.lineWidth = lw;
      if (dash) ctx.setLineDash(dash);
      ctx.stroke();
      ctx.restore();
    };

    drawBand(trData.left, trData.right, "#ffffff", null);

    if (els.chkCorridor.checked) {
      drawBand(trData.corr_left, trData.corr_right, "#e6f7f0", null);
      drawPoly(trData.corr_left, true, "rgba(16,185,129,0.55)", 0.9, [3, 3]);
      drawPoly(trData.corr_right, true, "rgba(16,185,129,0.55)", 0.9, [3, 3]);
    }

    // Hairpin wait zone highlight on ESP
    if (trData.wait_zone && s.id === "e4a") {
      const wl = trData.wait_zone.left;
      const wr = trData.wait_zone.right;
      ctx.beginPath();
      ctx.moveTo(toX(wl[0][0]), toY(wl[0][1]));
      for (let i = 1; i < wl.length; i++) ctx.lineTo(toX(wl[i][0]), toY(wl[i][1]));
      for (let i = wr.length - 1; i >= 0; i--) ctx.lineTo(toX(wr[i][0]), toY(wr[i][1]));
      ctx.closePath();
      ctx.fillStyle = "rgba(254,243,199,0.85)";
      ctx.fill();
      ctx.strokeStyle = "#f59e0b";
      ctx.lineWidth = 1.2;
      ctx.setLineDash([5, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    drawPoly(trData.left, true, "#1e293b", 1.8);
    drawPoly(trData.right, true, "#1e293b", 1.8);
    drawPoly(trData.center, true, "#cbd5e1", 1.0, [5, 5]);

    if (trData.raceline && s.id === "e4a") {
      drawPoly(trData.raceline, true, "rgba(124,58,237,0.35)", 1.1, [3, 4]);
    }

    if (trData.seam) {
      drawPoly(trData.seam, false, "#dc2626", 2.2, [5, 4]);
    }

    // Lead predicted rollout
    if (els.chkPred.checked && fr.lpred && fr.lpred.length >= 2) {
      drawPoly(fr.lpred, false, "#f59e0b", 1.8, [3, 3]);
    }

    // 5 candidates
    if (els.chkCands.checked && fr.cands) {
      for (const c of fr.cands) {
        if (fr.mode !== "raceline" && c.id === fr.sel) continue;
        if (c.ok) drawPoly(c.pts, false, "rgba(100,116,139,0.62)", 1.3);
        else drawPoly(c.pts, false, "rgba(225,29,72,0.42)", 1.05, [4, 3]);
      }
      if (fr.mode !== "raceline") {
        const chosen = fr.cands.find((c) => c.id === fr.sel);
        if (chosen) drawPoly(chosen.pts, false, MODE_COLORS[fr.mode] || "#2563eb", 3.0);
      }
    }

    if (fr.mode === "raceline" && fr.race && fr.race.length >= 2) {
      drawPoly(fr.race, false, "#7c3aed", 3.0);
    }

    // Draw both cars + 3-disc footprints
    const drawCar = (pose, fill, edge) => {
      const [x, y, yaw] = pose;
      const cos = Math.cos(yaw), sin = Math.sin(yaw);
      if (els.chkDiscs.checked) {
        const offsets = [-body.length_m / 3, 0, body.length_m / 3];
        for (const off of offsets) {
          const dx = x + off * cos;
          const dy = y + off * sin;
          ctx.beginPath();
          ctx.arc(toX(dx), toY(dy), body.disc_radius_m * scale, 0, Math.PI * 2);
          ctx.fillStyle = fill + "28";
          ctx.fill();
          ctx.strokeStyle = edge + "77";
          ctx.lineWidth = 0.9;
          ctx.stroke();

          ctx.beginPath();
          ctx.arc(toX(dx), toY(dy), (body.disc_radius_m + 0.05) * scale, 0, Math.PI * 2);
          ctx.strokeStyle = edge + "44";
          ctx.setLineDash([2, 2]);
          ctx.lineWidth = 0.7;
          ctx.stroke();
          ctx.setLineDash([]);
        }
      }
      ctx.save();
      ctx.translate(toX(x), toY(y));
      ctx.rotate(-yaw);
      const pw = body.length_m * scale;
      const ph = body.width_m * scale;
      ctx.fillStyle = fill;
      ctx.strokeStyle = edge;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.roundRect(-pw * 0.5, -ph * 0.5, pw, ph, Math.min(4, ph * 0.25));
      ctx.fill();
      ctx.stroke();
      // Heading indicator
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(pw * 0.45, 0);
      ctx.stroke();
      ctx.restore();
    };

    drawCar(fr.lead, "#f59e0b", "#b45309");
    drawCar(fr.ego, "#2563eb", "#1e3a8a");

    // Mode badge & HUD
    const tr = t();
    els.modeBadge.textContent = tr.modes[fr.mode] || fr.mode.toUpperCase();
    els.modeBadge.style.background = MODE_COLORS[fr.mode] || "#475569";

    const tEnd = s.frames[s.frames.length - 1].t;
    els.timeReadout.textContent = `${fr.t.toFixed(1)} s / ${tEnd.toFixed(1)} s`;
    els.scrubber.value = String(frameIdx);

    const candTxt = fr.mode === "raceline" ? (lang === "zh" ? "最佳化線" : "Raceline")
      : (fr.sel != null ? `C${fr.sel}` : "STOP");

    els.liveHud.innerHTML = `
      <div class="hud-item"><div class="hud-label">${tr.hudArc}</div><div class="hud-value">${fr.s.toFixed(1)} m · ${fr.gap >= 0 ? "+" : ""}${fr.gap.toFixed(2)} m</div></div>
      <div class="hud-item"><div class="hud-label">${tr.hudSpeed}</div><div class="hud-value">${fr.ve.toFixed(2)} / ${fr.vl.toFixed(2)} m/s</div></div>
      <div class="hud-item"><div class="hud-label">${tr.hudClr}</div><div class="hud-value">${fr.clr.toFixed(1)} cm</div></div>
      <div class="hud-item"><div class="hud-label">${tr.hudStep}</div><div class="hud-value">${fr.cyc.toFixed(2)} ms · ${candTxt}</div></div>
    `;
  }

  function drawLineChart(canvas, opts) {
    const { ctx, w, h } = setupCanvas(canvas);
    const frames = sc().frames;
    const n = frames.length;
    const padL = 36, padR = 10, padT = 8, padB = 18;
    const pw = w - padL - padR;
    const ph = h - padT - padB;
    const t0 = frames[0].t, t1 = frames[n - 1].t || 1;
    const xOf = (i) => padL + (n <= 1 ? 0 : (i / (n - 1)) * pw);
    const yOf = (v) => padT + ph - ((v - opts.yMin) / (opts.yMax - opts.yMin)) * ph;

    ctx.clearRect(0, 0, w, h);

    // Optional mode shading bands
    if (opts.shadeModes) {
      let start = 0;
      for (let i = 1; i <= n; i++) {
        if (i === n || frames[i].mode !== frames[start].mode) {
          const x0 = xOf(start);
          const x1 = xOf(Math.min(i, n - 1));
          ctx.fillStyle = MODE_BANDS[frames[start].mode] || "transparent";
          ctx.fillRect(x0, padT, Math.max(1, x1 - x0), ph);
          start = i;
        }
      }
    }

    // Horizontal grid & y-axis labels
    ctx.font = "10px ui-monospace, monospace";
    ctx.fillStyle = "#94a3b8";
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (const tick of opts.yTicks) {
      const y = yOf(tick);
      ctx.strokeStyle = "#f1f5f9";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(w - padR, y);
      ctx.stroke();
      ctx.fillText(String(tick), padL - 5, y);
    }

    // Reference horizontal lines
    if (opts.refLines) {
      for (const rl of opts.refLines) {
        if (rl.v < opts.yMin || rl.v > opts.yMax) continue;
        const y = yOf(rl.v);
        ctx.save();
        ctx.strokeStyle = rl.color;
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        ctx.moveTo(padL, y);
        ctx.lineTo(w - padR, y);
        ctx.stroke();
        ctx.restore();
      }
    }

    // Data series
    for (const ser of opts.series) {
      ctx.save();
      ctx.strokeStyle = ser.color;
      ctx.lineWidth = ser.lw || 1.7;
      if (ser.dash) ctx.setLineDash(ser.dash);
      ctx.beginPath();
      for (let i = 0; i < n; i++) {
        const val = Math.max(opts.yMin, Math.min(opts.yMax, ser.get(frames[i])));
        const x = xOf(i), y = yOf(val);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();
    }

    // Playhead cursor
    const cx = xOf(frameIdx);
    ctx.strokeStyle = "#18181b";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(cx, padT);
    ctx.lineTo(cx, padT + ph);
    ctx.stroke();

    // Active dot on primary series
    const v0 = Math.max(opts.yMin, Math.min(opts.yMax, opts.series[0].get(frames[frameIdx])));
    ctx.fillStyle = opts.series[0].color;
    ctx.beginPath();
    ctx.arc(cx, yOf(v0), 3.4, 0, Math.PI * 2);
    ctx.fill();

    // X-axis end labels
    ctx.fillStyle = "#94a3b8";
    ctx.textBaseline = "top";
    ctx.textAlign = "left";
    ctx.fillText(`${t0.toFixed(0)}s`, padL, padT + ph + 4);
    ctx.textAlign = "right";
    ctx.fillText(`${t1.toFixed(1)}s`, w - padR, padT + ph + 4);
  }

  function drawCharts() {
    const frames = sc().frames;
    const fr = frames[frameIdx];
    const maxV = Math.ceil(Math.max(4.5, ...frames.map((f) => f.ve)) * 1.1);
    els.chartValSpeed.textContent = `${fr.ve.toFixed(2)} / ${fr.vl.toFixed(2)} m/s`;
    drawLineChart(els.chartSpeed, {
      yMin: 0,
      yMax: maxV,
      yTicks: [0, Math.round(maxV * 0.5), maxV],
      series: [
        { color: "#2563eb", lw: 1.9, get: (f) => f.ve },
        { color: "#f59e0b", lw: 1.3, dash: [4, 3], get: (f) => f.vl },
      ],
    });

    const maxClr = Math.min(200, Math.max(60, Math.ceil(Math.max(...frames.map((f) => f.clr)) / 20) * 20));
    els.chartValClr.textContent = `${fr.clr.toFixed(1)} cm`;
    drawLineChart(els.chartClr, {
      yMin: 0,
      yMax: maxClr,
      yTicks: [0, 20, Math.round(maxClr * 0.5), maxClr],
      refLines: [
        { v: 9, color: "#e11d48" },
        { v: 20, color: "#f59e0b" },
      ],
      series: [{ color: "#0d9488", lw: 1.9, get: (f) => f.clr }],
    });

    els.chartValLat.textContent = `d = ${fr.d >= 0 ? "+" : ""}${fr.d.toFixed(2)} m`;
    drawLineChart(els.chartLat, {
      yMin: -0.9,
      yMax: 0.9,
      yTicks: [-0.8, 0, 0.8],
      shadeModes: true,
      refLines: [{ v: 0, color: "#94a3b8" }],
      series: [{ color: "#18181b", lw: 1.8, get: (f) => f.d }],
    });

    const maxMs = Math.max(20, Math.ceil(Math.max(...frames.map((f) => f.cyc)) * 1.25 / 5) * 5);
    els.chartValTime.textContent = `${fr.cyc.toFixed(2)} ms (plan+dec ${fr.pd.toFixed(2)} ms)`;
    drawLineChart(els.chartTime, {
      yMin: 0,
      yMax: maxMs,
      yTicks: [0, Math.round(maxMs * 0.5), maxMs],
      refLines: [{ v: 100, color: "#e11d48" }],
      series: [
        { color: "#18181b", lw: 1.7, get: (f) => f.cyc },
        { color: "#2563eb", lw: 1.3, dash: [3, 2], get: (f) => f.pd },
      ],
    });
  }

  function drawAll() {
    drawTrack();
    drawCharts();
  }

  // Click / drag seeking on charts
  function bindChartSeek(canvas) {
    let dragging = false;
    const seek = (clientX) => {
      const rect = canvas.getBoundingClientRect();
      const padL = 36, padR = 10;
      const frac = Math.max(0, Math.min(1, (clientX - rect.left - padL) / (rect.width - padL - padR)));
      frameIdx = Math.round(frac * (sc().frames.length - 1));
      smoothCam = null;
      drawAll();
    };
    canvas.addEventListener("pointerdown", (e) => {
      dragging = true;
      canvas.setPointerCapture(e.pointerId);
      seek(e.clientX);
    });
    canvas.addEventListener("pointermove", (e) => { if (dragging) seek(e.clientX); });
    canvas.addEventListener("pointerup", () => { dragging = false; });
    canvas.addEventListener("pointercancel", () => { dragging = false; });
  }

  [els.chartSpeed, els.chartClr, els.chartLat, els.chartTime].forEach(bindChartSeek);

  // Canvas wheel zoom & drag pan
  let panning = false, panStart = [0, 0], panBase = [0, 0];
  els.trackCanvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const factor = e.deltaY < 0 ? 1.12 : 0.89;
    userZoom = Math.max(0.45, Math.min(5.0, userZoom * factor));
    drawTrack();
  }, { passive: false });

  els.trackCanvas.addEventListener("pointerdown", (e) => {
    panning = true;
    panStart = [e.clientX, e.clientY];
    panBase = panOffset.slice();
    els.trackCanvas.setPointerCapture(e.pointerId);
  });
  els.trackCanvas.addEventListener("pointermove", (e) => {
    if (!panning) return;
    const rect = els.trackCanvas.getBoundingClientRect();
    const spanM = (camMode === "overview" ? 30 : 12.8) / userZoom;
    const mPerPx = spanM / Math.max(100, rect.width);
    panOffset[0] = panBase[0] - (e.clientX - panStart[0]) * mPerPx;
    panOffset[1] = panBase[1] + (e.clientY - panStart[1]) * mPerPx;
    drawTrack();
  });
  els.trackCanvas.addEventListener("pointerup", () => { panning = false; });
  els.trackCanvas.addEventListener("pointercancel", () => { panning = false; });

  // Controls
  els.langToggle.addEventListener("click", () => {
    lang = lang === "en" ? "zh" : "en";
    const u = new URL(window.location.href);
    if (lang === "zh") u.searchParams.set("lang", "zh-TW");
    else u.searchParams.delete("lang");
    window.history.replaceState({}, "", u);
    applyLang();
  });

  els.btnPlay.addEventListener("click", () => {
    playing = !playing;
    els.btnPlay.textContent = playing ? t().pause : t().play;
  });

  els.btnReset.addEventListener("click", () => {
    frameIdx = 0;
    accTime = 0;
    userZoom = 1.0;
    panOffset = [0, 0];
    smoothCam = null;
    drawAll();
  });

  document.querySelectorAll(".speed-btn").forEach((b) => {
    b.addEventListener("click", () => {
      speedMul = parseFloat(b.dataset.speed) || 1.0;
      document.querySelectorAll(".speed-btn").forEach((x) => x.classList.toggle("active", x === b));
    });
  });

  document.querySelectorAll(".cam-btn").forEach((b) => {
    b.addEventListener("click", () => {
      camMode = b.dataset.cam;
      userZoom = 1.0;
      panOffset = [0, 0];
      smoothCam = null;
      updateCamButtons();
      drawTrack();
    });
  });

  els.scrubber.addEventListener("input", () => {
    frameIdx = parseInt(els.scrubber.value, 10) || 0;
    smoothCam = null;
    drawAll();
  });

  [els.chkCands, els.chkDiscs, els.chkCorridor, els.chkPred].forEach((c) => {
    c.addEventListener("change", () => drawTrack());
  });

  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT") return;
    if (e.code === "Space") {
      e.preventDefault();
      playing = !playing;
      els.btnPlay.textContent = playing ? t().pause : t().play;
    } else if (e.code === "ArrowRight") {
      playing = false;
      els.btnPlay.textContent = t().play;
      frameIdx = Math.min(sc().frames.length - 1, frameIdx + 1);
      drawAll();
    } else if (e.code === "ArrowLeft") {
      playing = false;
      els.btnPlay.textContent = t().play;
      frameIdx = Math.max(0, frameIdx - 1);
      drawAll();
    } else if (e.key === "r" || e.key === "R") {
      els.btnReset.click();
    }
  });

  window.addEventListener("resize", () => drawAll());

  function tick(ts) {
    if (!lastTick) lastTick = ts;
    const dt = Math.min(0.1, (ts - lastTick) / 1000.0);
    lastTick = ts;
    if (playing) {
      const stepDt = sc().meta.dt_s || 0.1;
      accTime += dt * speedMul;
      while (accTime >= stepDt) {
        accTime -= stepDt;
        frameIdx = (frameIdx + 1) % sc().frames.length;
        if (frameIdx === 0) smoothCam = null;
      }
      drawAll();
    }
    requestAnimationFrame(tick);
  }

  selectScenario(0);
  applyLang();
  requestAnimationFrame(tick);
})();
