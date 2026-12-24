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
  let playPos = 0.0; // Continuous frame index [0, n-1] for silky 60 FPS pose interpolation
  let lastHudIdx = -1;
  let playing = true;
  let speedMul = 1.0;
  let camMode = "follow";
  let userZoom = 1.0;
  let panOffset = [0, 0];
  let smoothCam = null;
  let lastTick = 0;
  let dirty = true;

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

  // Cached DOM value nodes inside HUD (zero innerHTML churn during playback)
  let hudVals = null;

  // Cached canvas geometry & offscreen chart bitmaps (zero getBoundingClientRect in rAF)
  const canvasSize = new Map();
  const trackCache = new Map();
  const chartCaches = {};

  function sc() { return DATA.scenarios[scIndex]; }
  function track() { return DATA.tracks[sc().track]; }
  function t() { return I18N[lang]; }

  function lerpAngle(a, b, f) {
    let diff = b - a;
    while (diff > Math.PI) diff -= Math.PI * 2;
    while (diff < -Math.PI) diff += Math.PI * 2;
    return a + diff * f;
  }

  function lerpPose(p0, p1, f) {
    return [
      p0[0] + (p1[0] - p0[0]) * f,
      p0[1] + (p1[1] - p0[1]) * f,
      lerpAngle(p0[2], p1[2], f),
    ];
  }

  // Build world-space Path2D cache ONCE per track (y flipped to -y for Canvas orientation)
  function getTrackCache(trackKey) {
    if (trackCache.has(trackKey)) return trackCache.get(trackKey);
    const tr = DATA.tracks[trackKey];
    const hasPath2D = typeof Path2D !== "undefined";

    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const arr of [tr.left, tr.right]) {
      for (let i = 0; i < arr.length; i++) {
        const x = arr[i][0], y = arr[i][1];
        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
      }
    }

    const addPoly = (p, arr, closed) => {
      if (!arr || arr.length < 2) return;
      p.moveTo(arr[0][0], -arr[0][1]);
      for (let i = 1; i < arr.length; i++) p.lineTo(arr[i][0], -arr[i][1]);
      if (closed) p.closePath();
    };

    const makeBand = (leftArr, rightArr) => {
      if (!hasPath2D || !leftArr.length || !rightArr.length) return null;
      const p = new Path2D();
      addPoly(p, leftArr, true);
      p.moveTo(rightArr[rightArr.length - 1][0], -rightArr[rightArr.length - 1][1]);
      for (let i = rightArr.length - 2; i >= 0; i--) p.lineTo(rightArr[i][0], -rightArr[i][1]);
      p.closePath();
      return p;
    };

    const makeLine = (arr, closed) => {
      if (!hasPath2D || !arr || arr.length < 2) return null;
      const p = new Path2D();
      addPoly(p, arr, closed);
      return p;
    };

    let waitPath = null;
    if (hasPath2D && tr.wait_zone && tr.wait_zone.left.length > 1) {
      waitPath = new Path2D();
      const wl = tr.wait_zone.left, wr = tr.wait_zone.right;
      waitPath.moveTo(wl[0][0], -wl[0][1]);
      for (let i = 1; i < wl.length; i++) waitPath.lineTo(wl[i][0], -wl[i][1]);
      for (let i = wr.length - 1; i >= 0; i--) waitPath.lineTo(wr[i][0], -wr[i][1]);
      waitPath.closePath();
    }

    let wallPath = null;
    if (hasPath2D) {
      wallPath = new Path2D();
      addPoly(wallPath, tr.left, true);
      addPoly(wallPath, tr.right, true);
    }

    let corrEdgePath = null;
    if (hasPath2D) {
      corrEdgePath = new Path2D();
      addPoly(corrEdgePath, tr.corr_left, true);
      addPoly(corrEdgePath, tr.corr_right, true);
    }

    const entry = {
      bounds: { minX, maxX, minY, maxY },
      roadBand: makeBand(tr.left, tr.right),
      corrBand: makeBand(tr.corr_left, tr.corr_right),
      corrEdge: corrEdgePath,
      walls: wallPath,
      center: makeLine(tr.center, true),
      raceline: makeLine(tr.raceline, true),
      seam: makeLine(tr.seam, false),
      waitZone: waitPath,
    };
    trackCache.set(trackKey, entry);
    return entry;
  }

  function measureAllCanvases() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const list = [els.trackCanvas, els.chartSpeed, els.chartClr, els.chartLat, els.chartTime];
    for (const canvas of list) {
      const rect = canvas.getBoundingClientRect();
      const cssW = Math.max(10, rect.width || 300);
      const cssH = Math.max(10, rect.height || 112);
      const pxW = Math.round(cssW * dpr);
      const pxH = Math.round(cssH * dpr);
      if (canvas.width !== pxW || canvas.height !== pxH) {
        canvas.width = pxW;
        canvas.height = pxH;
      }
      canvasSize.set(canvas, { w: cssW, h: cssH, dpr, pxW, pxH });
    }
    rebuildChartCaches();
    dirty = true;
  }

  function buildHudSkeleton() {
    const tr = t();
    els.liveHud.innerHTML = `
      <div class="hud-item"><div class="hud-label">${tr.hudArc}</div><div class="hud-value" id="hudValArc">—</div></div>
      <div class="hud-item"><div class="hud-label">${tr.hudSpeed}</div><div class="hud-value" id="hudValSpeed">—</div></div>
      <div class="hud-item"><div class="hud-label">${tr.hudClr}</div><div class="hud-value" id="hudValClr">—</div></div>
      <div class="hud-item"><div class="hud-label">${tr.hudStep}</div><div class="hud-value" id="hudValStep">—</div></div>
    `;
    hudVals = {
      arc: document.getElementById("hudValArc"),
      speed: document.getElementById("hudValSpeed"),
      clr: document.getElementById("hudValClr"),
      step: document.getElementById("hudValStep"),
    };
    lastHudIdx = -1;
  }

  function updateHudForIndex(i0) {
    if (i0 === lastHudIdx || !hudVals) return;
    lastHudIdx = i0;
    const s = sc();
    const fr = s.frames[i0];
    const tr = t();

    els.modeBadge.textContent = tr.modes[fr.mode] || fr.mode.toUpperCase();
    els.modeBadge.style.background = MODE_COLORS[fr.mode] || "#475569";

    const tEnd = s.frames[s.frames.length - 1].t;
    els.timeReadout.textContent = `${fr.t.toFixed(1)} s / ${tEnd.toFixed(1)} s`;
    els.scrubber.value = String(i0);

    const candTxt = fr.mode === "raceline"
      ? (lang === "zh" ? "最佳化線" : "Raceline")
      : (fr.sel != null ? `C${fr.sel}` : "STOP");

    hudVals.arc.textContent = `${fr.s.toFixed(1)} m · ${fr.gap >= 0 ? "+" : ""}${fr.gap.toFixed(2)} m`;
    hudVals.speed.textContent = `${fr.ve.toFixed(2)} / ${fr.vl.toFixed(2)} m/s`;
    hudVals.clr.textContent = `${fr.clr.toFixed(1)} cm`;
    hudVals.step.textContent = `${fr.cyc.toFixed(2)} ms · ${candTxt}`;

    els.chartValSpeed.textContent = `${fr.ve.toFixed(2)} / ${fr.vl.toFixed(2)} m/s`;
    els.chartValClr.textContent = `${fr.clr.toFixed(1)} cm`;
    els.chartValLat.textContent = `d = ${fr.d >= 0 ? "+" : ""}${fr.d.toFixed(2)} m`;
    els.chartValTime.textContent = `${fr.cyc.toFixed(2)} ms (plan+dec ${fr.pd.toFixed(2)} ms)`;
  }

  function buildStaticChartCache(key, canvas, opts) {
    const sz = canvasSize.get(canvas);
    if (!sz) return;
    const { w, h, dpr, pxW, pxH } = sz;
    const off = document.createElement("canvas");
    off.width = pxW;
    off.height = pxH;
    const ctx = off.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const frames = sc().frames;
    const n = frames.length;
    const padL = 36, padR = 10, padT = 8, padB = 18;
    const pw = w - padL - padR;
    const ph = h - padT - padB;
    const t0 = frames[0].t, t1 = frames[n - 1].t || 1;
    const xOf = (i) => padL + (n <= 1 ? 0 : (i / (n - 1)) * pw);
    const yOf = (v) => padT + ph - ((v - opts.yMin) / (opts.yMax - opts.yMin)) * ph;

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

    ctx.fillStyle = "#94a3b8";
    ctx.textBaseline = "top";
    ctx.textAlign = "left";
    ctx.fillText(`${t0.toFixed(0)}s`, padL, padT + ph + 4);
    ctx.textAlign = "right";
    ctx.fillText(`${t1.toFixed(1)}s`, w - padR, padT + ph + 4);

    // Precompute primary y-array for O(1) dot lookup during playback
    const primaryY = frames.map((f) => yOf(Math.max(opts.yMin, Math.min(opts.yMax, opts.series[0].get(f)))));
    chartCaches[key] = {
      canvas,
      off,
      padL,
      padT,
      pw,
      ph,
      n,
      dotColor: opts.series[0].color,
      primaryY,
    };
  }

  function rebuildChartCaches() {
    const frames = sc().frames;
    let maxV = 4.5, maxClrRaw = 60, maxMsRaw = 16;
    for (let i = 0; i < frames.length; i++) {
      if (frames[i].ve > maxV) maxV = frames[i].ve;
      if (frames[i].clr > maxClrRaw) maxClrRaw = frames[i].clr;
      if (frames[i].cyc > maxMsRaw) maxMsRaw = frames[i].cyc;
    }
    maxV = Math.ceil(maxV * 1.1);
    const maxClr = Math.min(200, Math.max(60, Math.ceil(maxClrRaw / 20) * 20));
    const maxMs = Math.max(20, Math.ceil((maxMsRaw * 1.25) / 5) * 5);

    buildStaticChartCache("speed", els.chartSpeed, {
      yMin: 0,
      yMax: maxV,
      yTicks: [0, Math.round(maxV * 0.5), maxV],
      series: [
        { color: "#2563eb", lw: 1.9, get: (f) => f.ve },
        { color: "#f59e0b", lw: 1.3, dash: [4, 3], get: (f) => f.vl },
      ],
    });
    buildStaticChartCache("clr", els.chartClr, {
      yMin: 0,
      yMax: maxClr,
      yTicks: [0, 20, Math.round(maxClr * 0.5), maxClr],
      refLines: [{ v: 9, color: "#e11d48" }, { v: 20, color: "#f59e0b" }],
      series: [{ color: "#0d9488", lw: 1.9, get: (f) => f.clr }],
    });
    buildStaticChartCache("lat", els.chartLat, {
      yMin: -0.9,
      yMax: 0.9,
      yTicks: [-0.8, 0, 0.8],
      shadeModes: true,
      refLines: [{ v: 0, color: "#94a3b8" }],
      series: [{ color: "#18181b", lw: 1.8, get: (f) => f.d }],
    });
    buildStaticChartCache("time", els.chartTime, {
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

  function blitCharts(pos) {
    const i0 = Math.min(sc().frames.length - 1, Math.floor(pos));
    const i1 = Math.min(sc().frames.length - 1, i0 + 1);
    const frac = pos - i0;
    for (const key in chartCaches) {
      const c = chartCaches[key];
      const sz = canvasSize.get(c.canvas);
      if (!sz) continue;
      const ctx = c.canvas.getContext("2d");
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.clearRect(0, 0, sz.pxW, sz.pxH);
      ctx.drawImage(c.off, 0, 0);
      ctx.setTransform(sz.dpr, 0, 0, sz.dpr, 0, 0);

      const cx = c.padL + (c.n <= 1 ? 0 : (pos / (c.n - 1)) * c.pw);
      const cy = c.primaryY[i0] + (c.primaryY[i1] - c.primaryY[i0]) * frac;
      ctx.strokeStyle = "#18181b";
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(cx, c.padT);
      ctx.lineTo(cx, c.padT + c.ph);
      ctx.stroke();

      ctx.fillStyle = c.dotColor;
      ctx.beginPath();
      ctx.arc(cx, cy, 3.4, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  function drawTrack(pos) {
    const sz = canvasSize.get(els.trackCanvas);
    if (!sz) return;
    const { w, h, dpr } = sz;
    const ctx = els.trackCanvas.getContext("2d");
    const s = sc();
    const n = s.frames.length;
    const i0 = Math.min(n - 1, Math.floor(pos));
    const i1 = Math.min(n - 1, i0 + 1);
    const frac = pos - i0;
    const fr = s.frames[i0];
    const frNext = s.frames[i1];

    const egoPose = i0 === i1 ? fr.ego : lerpPose(fr.ego, frNext.ego, frac);
    const leadPose = i0 === i1 ? fr.lead : lerpPose(fr.lead, frNext.lead, frac);
    const tc = getTrackCache(s.track);
    const body = DATA.body;

    // Camera center & scale (px per meter)
    let cx, cy, scale;
    if (camMode === "overview") {
      const b = tc.bounds;
      cx = (b.minX + b.maxX) * 0.5 + panOffset[0];
      cy = (b.minY + b.maxY) * 0.5 + panOffset[1];
      const pad = 1.2;
      scale = Math.min(w / (b.maxX - b.minX + pad * 2), h / (b.maxY - b.minY + pad * 2)) * userZoom;
    } else {
      const ex = egoPose[0], ey = egoPose[1], yaw = egoPose[2];
      const lx = leadPose[0], ly = leadPose[1];
      const dCar = Math.hypot(ex - lx, ey - ly);
      const aheadX = Math.cos(yaw) * 1.4;
      const aheadY = Math.sin(yaw) * 1.4;
      const tx = dCar < 6.5 ? 0.65 * ex + 0.35 * lx + 0.6 * aheadX : ex + aheadX;
      const ty = dCar < 6.5 ? 0.65 * ey + 0.35 * ly + 0.6 * aheadY : ey + aheadY;
      if (!smoothCam) smoothCam = [tx, ty];
      else {
        smoothCam[0] += (tx - smoothCam[0]) * 0.16;
        smoothCam[1] += (ty - smoothCam[1]) * 0.16;
      }
      cx = smoothCam[0] + panOffset[0];
      cy = smoothCam[1] + panOffset[1];
      const halfSpanM = s.track === "my_map" ? 4.4 : 6.4;
      scale = (w / (halfSpanM * 2)) * userZoom;
    }

    // Clear background in screen space
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = "#e8ecf0";
    ctx.fillRect(0, 0, w, h);

    // Switch ONCE to world-space transform (x right, -y down) -> GPU renders cached Path2D directly!
    const txPx = w * 0.5 - cx * scale;
    const tyPx = h * 0.5 + cy * scale;
    ctx.setTransform(dpr * scale, 0, 0, dpr * scale, dpr * txPx, dpr * tyPx);
    const invS = 1.0 / scale;

    if (tc.roadBand) {
      ctx.fillStyle = "#ffffff";
      ctx.fill(tc.roadBand, "evenodd");
    }

    if (els.chkCorridor.checked && tc.corrBand) {
      ctx.fillStyle = "#e6f7f0";
      ctx.fill(tc.corrBand, "evenodd");
      if (tc.corrEdge) {
        ctx.strokeStyle = "rgba(16,185,129,0.55)";
        ctx.lineWidth = 0.9 * invS;
        ctx.setLineDash([3 * invS, 3 * invS]);
        ctx.stroke(tc.corrEdge);
        ctx.setLineDash([]);
      }
    }

    if (tc.waitZone && s.id === "e4a") {
      ctx.fillStyle = "rgba(254,243,199,0.85)";
      ctx.fill(tc.waitZone);
      ctx.strokeStyle = "#f59e0b";
      ctx.lineWidth = 1.2 * invS;
      ctx.setLineDash([5 * invS, 4 * invS]);
      ctx.stroke(tc.waitZone);
      ctx.setLineDash([]);
    }

    if (tc.walls) {
      ctx.strokeStyle = "#1e293b";
      ctx.lineWidth = 1.8 * invS;
      ctx.stroke(tc.walls);
    }

    if (tc.center) {
      ctx.strokeStyle = "#cbd5e1";
      ctx.lineWidth = 1.0 * invS;
      ctx.setLineDash([5 * invS, 5 * invS]);
      ctx.stroke(tc.center);
      ctx.setLineDash([]);
    }

    if (tc.raceline && s.id === "e4a") {
      ctx.strokeStyle = "rgba(124,58,237,0.35)";
      ctx.lineWidth = 1.1 * invS;
      ctx.setLineDash([3 * invS, 4 * invS]);
      ctx.stroke(tc.raceline);
      ctx.setLineDash([]);
    }

    if (tc.seam) {
      ctx.strokeStyle = "#dc2626";
      ctx.lineWidth = 2.2 * invS;
      ctx.setLineDash([5 * invS, 4 * invS]);
      ctx.stroke(tc.seam);
      ctx.setLineDash([]);
    }

    const strokeWorldPoly = (pts, color, pxW, dashPx) => {
      if (!pts || pts.length < 2) return;
      ctx.beginPath();
      ctx.moveTo(pts[0][0], -pts[0][1]);
      for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], -pts[i][1]);
      ctx.strokeStyle = color;
      ctx.lineWidth = pxW * invS;
      if (dashPx) ctx.setLineDash([dashPx[0] * invS, dashPx[1] * invS]);
      ctx.stroke();
      if (dashPx) ctx.setLineDash([]);
    };

    if (els.chkPred.checked && fr.lpred && fr.lpred.length >= 2) {
      strokeWorldPoly(fr.lpred, "#f59e0b", 1.8, [3, 3]);
    }

    if (els.chkCands.checked && fr.cands) {
      for (let i = 0; i < fr.cands.length; i++) {
        const c = fr.cands[i];
        if (fr.mode !== "raceline" && c.id === fr.sel) continue;
        if (c.ok) strokeWorldPoly(c.pts, "rgba(100,116,139,0.62)", 1.3);
        else strokeWorldPoly(c.pts, "rgba(225,29,72,0.42)", 1.05, [4, 3]);
      }
      if (fr.mode !== "raceline") {
        for (let i = 0; i < fr.cands.length; i++) {
          if (fr.cands[i].id === fr.sel) {
            strokeWorldPoly(fr.cands[i].pts, MODE_COLORS[fr.mode] || "#2563eb", 3.0);
            break;
          }
        }
      }
    }

    if (fr.mode === "raceline" && fr.race && fr.race.length >= 2) {
      strokeWorldPoly(fr.race, "#7c3aed", 3.0);
    }

    const drawCar = (pose, fill, edge) => {
      const x = pose[0], y = pose[1], yaw = pose[2];
      const cos = Math.cos(yaw), sin = Math.sin(yaw);
      if (els.chkDiscs.checked) {
        const offsets = [-body.length_m / 3, 0, body.length_m / 3];
        for (let k = 0; k < 3; k++) {
          const dx = x + offsets[k] * cos;
          const dy = y + offsets[k] * sin;
          ctx.beginPath();
          ctx.arc(dx, -dy, body.disc_radius_m, 0, Math.PI * 2);
          ctx.fillStyle = fill + "28";
          ctx.fill();
          ctx.strokeStyle = edge + "77";
          ctx.lineWidth = 0.9 * invS;
          ctx.stroke();

          ctx.beginPath();
          ctx.arc(dx, -dy, body.disc_radius_m + 0.05, 0, Math.PI * 2);
          ctx.strokeStyle = edge + "44";
          ctx.setLineDash([2 * invS, 2 * invS]);
          ctx.lineWidth = 0.7 * invS;
          ctx.stroke();
          ctx.setLineDash([]);
        }
      }
      ctx.save();
      ctx.translate(x, -y);
      ctx.rotate(-yaw);
      const pw = body.length_m, ph = body.width_m;
      ctx.fillStyle = fill;
      ctx.strokeStyle = edge;
      ctx.lineWidth = 1.4 * invS;
      ctx.beginPath();
      if (ctx.roundRect) ctx.roundRect(-pw * 0.5, -ph * 0.5, pw, ph, Math.min(4 * invS, ph * 0.25));
      else ctx.rect(-pw * 0.5, -ph * 0.5, pw, ph);
      ctx.fill();
      ctx.stroke();

      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.6 * invS;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(pw * 0.45, 0);
      ctx.stroke();
      ctx.restore();
    };

    drawCar(leadPose, "#f59e0b", "#b45309");
    drawCar(egoPose, "#2563eb", "#1e3a8a");

    updateHudForIndex(i0);
  }

  function renderFrame() {
    drawTrack(playPos);
    blitCharts(playPos);
    dirty = false;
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

  function updateCamButtons() {
    document.querySelectorAll(".cam-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.cam === camMode);
    });
  }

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

    buildHudSkeleton();
    renderTabs();
    renderScenarioMeta();
    renderLegend();
    dirty = true;
    renderFrame();
  }

  function selectScenario(idx) {
    scIndex = idx;
    playPos = 0.0;
    lastHudIdx = -1;
    userZoom = 1.0;
    panOffset = [0, 0];
    smoothCam = null;
    camMode = sc().cam_mode || "follow";
    updateCamButtons();
    els.scrubber.max = String(Math.max(0, sc().frames.length - 1));
    els.scrubber.value = "0";
    renderTabs();
    renderScenarioMeta();
    rebuildChartCaches();
    dirty = true;
    renderFrame();
  }

  function bindChartSeek(canvas) {
    let dragging = false;
    const seek = (clientX) => {
      const rect = canvas.getBoundingClientRect();
      const padL = 36, padR = 10;
      const frac = Math.max(0, Math.min(1, (clientX - rect.left - padL) / (rect.width - padL - padR)));
      playPos = frac * (sc().frames.length - 1);
      smoothCam = null;
      dirty = true;
      renderFrame();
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

  let panning = false, panStart = [0, 0], panBase = [0, 0];
  els.trackCanvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    userZoom = Math.max(0.45, Math.min(5.0, userZoom * (e.deltaY < 0 ? 1.12 : 0.89)));
    dirty = true;
    if (!playing) renderFrame();
  }, { passive: false });

  els.trackCanvas.addEventListener("pointerdown", (e) => {
    panning = true;
    panStart = [e.clientX, e.clientY];
    panBase = panOffset.slice();
    els.trackCanvas.setPointerCapture(e.pointerId);
  });
  els.trackCanvas.addEventListener("pointermove", (e) => {
    if (!panning) return;
    const sz = canvasSize.get(els.trackCanvas);
    const spanM = (camMode === "overview" ? 30 : 12.8) / userZoom;
    const mPerPx = spanM / Math.max(100, sz ? sz.w : 600);
    panOffset[0] = panBase[0] - (e.clientX - panStart[0]) * mPerPx;
    panOffset[1] = panBase[1] + (e.clientY - panStart[1]) * mPerPx;
    dirty = true;
    if (!playing) renderFrame();
  });
  els.trackCanvas.addEventListener("pointerup", () => { panning = false; });
  els.trackCanvas.addEventListener("pointercancel", () => { panning = false; });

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
    playPos = 0.0;
    lastHudIdx = -1;
    userZoom = 1.0;
    panOffset = [0, 0];
    smoothCam = null;
    dirty = true;
    renderFrame();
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
      dirty = true;
      if (!playing) renderFrame();
    });
  });

  els.scrubber.addEventListener("input", () => {
    playPos = parseFloat(els.scrubber.value) || 0;
    smoothCam = null;
    dirty = true;
    renderFrame();
  });

  [els.chkCands, els.chkDiscs, els.chkCorridor, els.chkPred].forEach((c) => {
    c.addEventListener("change", () => {
      dirty = true;
      if (!playing) renderFrame();
    });
  });

  window.addEventListener("keydown", (e) => {
    if (e.target && e.target.tagName === "INPUT") return;
    if (e.code === "Space") {
      e.preventDefault();
      playing = !playing;
      els.btnPlay.textContent = playing ? t().pause : t().play;
    } else if (e.code === "ArrowRight") {
      playing = false;
      els.btnPlay.textContent = t().play;
      playPos = Math.min(sc().frames.length - 1, Math.floor(playPos) + 1);
      renderFrame();
    } else if (e.code === "ArrowLeft") {
      playing = false;
      els.btnPlay.textContent = t().play;
      playPos = Math.max(0, Math.floor(playPos) - 1);
      renderFrame();
    } else if (e.key === "r" || e.key === "R") {
      els.btnReset.click();
    }
  });

  let resizeTimer = null;
  window.addEventListener("resize", () => {
    if (resizeTimer) clearTimeout(resizeTimer);
    resizeTimer = setTimeout(() => {
      measureAllCanvases();
      renderFrame();
    }, 80);
  });

  function tick(ts) {
    if (!lastTick) lastTick = ts;
    const dt = Math.min(0.08, (ts - lastTick) / 1000.0);
    lastTick = ts;
    if (playing) {
      const stepDt = sc().meta.dt_s || 0.1;
      const n = sc().frames.length;
      playPos += (dt * speedMul) / stepDt;
      if (playPos >= n - 1) {
        playPos = 0.0;
        smoothCam = null;
      }
      renderFrame();
    } else if (dirty) {
      renderFrame();
    }
    requestAnimationFrame(tick);
  }

  measureAllCanvases();
  selectScenario(0);
  applyLang();
  requestAnimationFrame(tick);
})();
