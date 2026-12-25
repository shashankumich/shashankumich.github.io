(function () {
  "use strict";

  var root = document.documentElement;
  function el(id) { return document.getElementById(id); }
  function each(selector, f) { Array.prototype.forEach.call(document.querySelectorAll(selector), f); }

  /* Theme ------------------------------------------------------------- */
  var themeBtn = el("theme");
  var systemDark = matchMedia("(prefers-color-scheme: dark)");

  function isDark() {
    return root.dataset.theme ? root.dataset.theme === "dark" : systemDark.matches;
  }
  function labelTheme() { themeBtn.textContent = isDark() ? "Light" : "Dark"; }

  /* The plot, shared by both modes ------------------------------------- */
  var demo = document.querySelector(".demo");
  var canvas = el("plot");
  var ctx = canvas.getContext("2d");
  var TRAIL = 3;               // seconds of history drawn in live flight
  var W = 0, H = 0, colors = {};

  function readColors() {
    var s = getComputedStyle(root);
    ["ink", "muted", "line", "plot", "radar", "standard", "invariant"].forEach(function (k) {
      colors[k] = s.getPropertyValue("--" + k).trim();
    });
  }

  // Match the canvas to its size on screen, sharp on high-density displays.
  function fit(c, context) {
    var box = c.getBoundingClientRect();
    var dpr = Math.min(window.devicePixelRatio || 1, 2);
    c.width = Math.round(box.width * dpr);
    c.height = Math.round(box.height * dpr);
    context.setTransform(dpr, 0, 0, dpr, 0, 0);
    return box;
  }

  function drawRadar(x, y, spacing, off) {
    ctx.strokeStyle = colors.line;
    ctx.lineWidth = 1;
    for (var r = spacing; r < Math.hypot(W, H); r += spacing) {
      ctx.beginPath(); ctx.arc(x, y, r, 0, 2 * Math.PI); ctx.stroke();
    }
    ctx.fillStyle = off ? colors.muted : colors.radar;
    ctx.beginPath();
    ctx.moveTo(x, y - 8); ctx.lineTo(x + 7, y + 6); ctx.lineTo(x - 7, y + 6);
    ctx.closePath(); ctx.fill();
  }

  // age runs from 0, just received, to 1, about to disappear
  function drawReturn(x, y, age) {
    ctx.globalAlpha = 0.75 * Math.max(0, 1 - age);
    ctx.fillStyle = colors.radar;
    ctx.beginPath(); ctx.arc(x, y, 2.5, 0, 2 * Math.PI); ctx.fill();
    ctx.globalAlpha = 1;
  }

  function drawPath(points, color, width, dash) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = "round";
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    points.forEach(function (p) { ctx.lineTo(p.x, p.y); });
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawAircraft(x, y, heading, on) {
    var c = on || ctx;
    c.save();
    c.translate(x, y);
    c.rotate(heading);
    c.fillStyle = colors.ink;
    c.beginPath();
    c.moveTo(10, 0); c.lineTo(-7, 6); c.lineTo(-3.5, 0); c.lineTo(-7, -6);
    c.closePath(); c.fill();
    c.restore();
  }

  // Real-world scale: a 30 m/s aircraft banking up to 45 degrees turns in about 93 m.
  var TIGHTEST_TURN = 92.7, RING = 150;                   // meters
  var SPEEDUP = 7.21;          // seconds of flight per second on screen
  function meters(v) { return v.toFixed(1) + " m"; }

  /* Mode 1: fly it yourself, with the standard filter running live ------ */
  var radarBtn = el("radar");
  var noiseInput = el("noise");
  var DT = 1 / 60;             // simulation step, s
  var SCAN = 3;                // one radar return every 3 steps (20 Hz)
  var Q = 12000;               // acceleration PSD at a cruise speed of 144 px/s, see test/estimator.test.js

  var world, ekf, returns = [], trail = [], pointer = null, lastSeen = 0;
  var trackStart = 0;          // time the current track began
  var steps = 0, cut = false, acc = 0;
  var scale = 1.5;             // meters per pixel; depends on the size of the plot

  function setNoise() {
    var n = Number(noiseInput.value);
    ekf.sigmaR = 3 * n;
    ekf.sigmaB = 0.012 * n;
  }

  function setCut(off) {
    cut = off;
    radarBtn.textContent = cut ? "Restore radar" : "Cut radar";
    radarBtn.dataset.cut = cut;
  }

  function resetFlight() {
    setCut(false);             // a new flight needs the radar to start its track
    world = new Estimator.World({ width: W, height: H });
    scale = TIGHTEST_TURN / world.minRadius;
    ekf = new Estimator.RadarEKF({ station: world.station, q: Q * Math.pow(world.cruise / 144, 2), sigmaR: 1, sigmaB: 1 });
    setNoise();
    returns = []; trail = []; steps = 0; lastSeen = 0; trackStart = 0;
    for (var i = 0; i < 60 * TRAIL; i++) flyStep();   // never open on an empty plot
  }

  function sq(a, b) { return a * a + b * b; }

  function flyStep() {
    world.step(DT, pointer);
    ekf.predict(DT);
    var used = steps % SCAN === 0 && !cut;
    if (used) {
      var z = world.measure(ekf.sigmaR, ekf.sigmaB);
      // After a long gap the old track is useless, so start a new one.
      if (world.t - lastSeen > 1) { ekf.init(z); trackStart = world.t; } else ekf.update(z);
      lastSeen = world.t;
      returns.push({ t: world.t, x: z.x, y: z.y, e2: sq(z.x - world.p.x, z.y - world.p.y) });
    }
    steps++;
    if (ekf.x) {
      trail.push({
        t: world.t, x: world.p.x, y: world.p.y, ex: ekf.x[0], ey: ekf.x[1], used: used || cut,
        e2: sq(ekf.x[0] - world.p.x, ekf.x[1] - world.p.y)
      });
    }
    while (returns.length && world.t - returns[0].t > TRAIL) returns.shift();
    while (trail.length && world.t - trail[0].t > TRAIL) trail.shift();
  }

  function rms(list) {
    var s = 0;
    for (var i = 0; i < list.length; i++) s += list[i].e2;
    return Math.sqrt(s / list.length);
  }
  function current(d) { return d.t >= trackStart; }

  function drawFly() {
    ctx.clearRect(0, 0, W, H);
    drawRadar(world.station.x, world.station.y, RING / scale, cut);
    returns.forEach(function (r) { drawReturn(r.x, r.y, (world.t - r.t) / TRAIL); });
    drawPath(trail, colors.ink, 1.25, [4, 4]);
    // The current track, at the instants a return was used (every step while coasting)
    drawPath(trail.filter(function (d, i) { return current(d) && (d.used || i === trail.length - 1); })
      .map(function (d) { return { x: d.ex, y: d.ey }; }), colors.standard, 2);
    var e = ekf.ellipse(2);
    ctx.beginPath();
    ctx.ellipse(ekf.x[0], ekf.x[1], e.major, e.minor, e.angle, 0, 2 * Math.PI);
    ctx.fillStyle = colors.standard;
    ctx.globalAlpha = 0.14; ctx.fill();
    ctx.globalAlpha = 1; ctx.lineWidth = 1.5; ctx.stroke();
    drawAircraft(world.p.x, world.p.y, world.heading);
  }

  function showFlyErrors() {
    el("err-radar").textContent = returns.length ? meters(scale * rms(returns)) : "no data";
    el("err-filter").textContent = trail.length ? meters(scale * rms(trail.filter(current))) : "–";
  }

  /* Mode 2: play back recorded flights with both filters' results -------- */
  var SERIES = ["truth", "radar", "standard", "invariant"];
  var FILTERS = ["standard", "invariant"];
  var AXIS = 44;               // px left of the error chart for its scale; #scrub in the CSS starts there too
  var chart = el("errors"), ectx = chart.getContext("2d");
  var spread = el("spread"), sctx = spread.getContext("2d"), backdrop = document.createElement("canvas");
  var scrub = el("scrub"), flightSel = el("flight"), levelSel = el("level");
  var tape = null, run = null;
  var TAIL = 6.5;              // seconds of history drawn in a recording
  var clock = TAIL;            // open that far in, so there is a full trail to look at

  // Positions are stored as 16-bit integers in tenths of a pixel: x, y, x, y...
  function decode(text) {
    var raw = atob(text), bytes = new Uint8Array(raw.length);
    for (var i = 0; i < raw.length; i++) bytes[i] = raw.charCodeAt(i);
    return new Int16Array(bytes.buffer);
  }

  function at(series, u) {
    var i = Math.min(Math.floor(u), series.length / 2 - 2), f = u - i;
    return {
      x: (series[2 * i] * (1 - f) + series[2 * i + 2] * f) / 10,
      y: (series[2 * i + 1] * (1 - f) + series[2 * i + 3] * f) / 10
    };
  }

  // Error over time, as a running RMS over one second so the lines are readable.
  function runningError(series) {
    var n = series.length / 2, half = Math.round(tape.rate / 2), out = [], i, j, s, c;
    for (i = 0; i < n; i++) {
      for (j = Math.max(0, i - half), s = 0, c = 0; j <= Math.min(n - 1, i + half); j++, c++) {
        s += sq(series[2 * j] - run.truth[2 * j], series[2 * j + 1] - run.truth[2 * j + 1]) / 100;
      }
      out.push(tape.metersPerPixel * Math.sqrt(s / c));
    }
    return out;
  }

  function lower(rms) { return Math.round(100 * (1 - rms.invariant / rms.standard)); }

  function pick() {
    var alike = tape.runs.filter(function (x) { return x.noise === levelSel.value; });
    var r = alike.filter(function (x) { return x.flight === flightSel.value; })[0], gap = lower(r.rms);
    run = { rms: r.rms };
    SERIES.forEach(function (k) { run[k] = decode(r[k]); });
    run.standardError = runningError(run.standard);
    run.invariantError = runningError(run.invariant);
    // Same scale for every flight at this noise level, so they can be compared
    run.reach = 2.3 * tape.metersPerPixel * Math.max.apply(null, alike.map(function (x) { return Math.max(x.rms.standard, x.rms.invariant); }));
    ["radar", "standard", "invariant"].forEach(function (k) { el("avg-" + k).textContent = meters(tape.metersPerPixel * r.rms[k]); });
    el("verdict").textContent = "On this flight, the " + (gap < 0 ? "standard" : "invariant") + " filter's error is " + Math.abs(gap) + "% lower.";
    drawSpread();
    drawChart();
  }

  // Each filter's error as seen from the aircraft: a dot for every recorded instant and a ring at the average.
  function drawSpread() {
    if (!run) return;
    var c = fit(spread, sctx).width / 2, k = c / run.reach, m = tape.metersPerPixel;
    var step = [2, 5, 10, 20, 50].filter(function (s) { return run.reach / s <= 3; })[0] || 100, r;
    if (!c) return;
    sctx.strokeStyle = colors.line; sctx.lineWidth = 1;
    for (r = step; r < run.reach; r += step) { sctx.beginPath(); sctx.arc(c, c, r * k, 0, 2 * Math.PI); sctx.stroke(); }
    FILTERS.forEach(function (name) {
      sctx.fillStyle = colors[name]; sctx.globalAlpha = 0.34;
      for (var i = 0; i < run.truth.length; i += 2) {
        sctx.beginPath();
        sctx.arc(c + k * m * (run[name][i] - run.truth[i]) / 10, c + k * m * (run[name][i + 1] - run.truth[i + 1]) / 10, 1.4, 0, 2 * Math.PI);
        sctx.fill();
      }
    });
    sctx.globalAlpha = 1;
    FILTERS.forEach(function (name) {
      sctx.beginPath(); sctx.arc(c, c, k * m * run.rms[name], 0, 2 * Math.PI);
      sctx.strokeStyle = colors.plot; sctx.lineWidth = 5; sctx.stroke();
      sctx.strokeStyle = colors[name]; sctx.lineWidth = 2.5; sctx.stroke();
    });
    sctx.font = "13px " + getComputedStyle(document.body).fontFamily;
    sctx.textAlign = "center"; sctx.fillStyle = colors.muted;
    r = step * Math.floor(run.reach / step - 0.01);
    var wide = sctx.measureText(r + " m").width;
    sctx.fillStyle = colors.plot; sctx.fillRect(c - wide / 2 - 4, c + r * k - 8, wide + 8, 16);
    sctx.fillStyle = colors.muted; sctx.fillText(r + " m", c, c + r * k + 4);
    backdrop.width = spread.width; backdrop.height = spread.height;
    backdrop.getContext("2d").drawImage(spread, 0, 0);
  }

  // The same picture with where both filters are now
  function drawSpreadNow(u, heading) {
    var c = spread.clientWidth / 2, k = c / run.reach, m = tape.metersPerPixel, last = Math.floor(u);
    if (!c) return;
    function off(name, j) {
      var e = at(run[name], j), t = at(run.truth, j);
      return { x: c + k * m * (e.x - t.x), y: c + k * m * (e.y - t.y) };
    }
    sctx.save();
    sctx.setTransform(1, 0, 0, 1, 0, 0);
    sctx.clearRect(0, 0, spread.width, spread.height);
    sctx.drawImage(backdrop, 0, 0);
    sctx.restore();
    drawAircraft(c, c, heading, sctx);
    FILTERS.forEach(function (name) {
      var p = off(name, u);
      sctx.beginPath();
      for (var j = Math.max(0, last - tape.rate / 2); j <= last; j++) { var q = off(name, j); sctx.lineTo(q.x, q.y); }
      sctx.lineTo(p.x, p.y);
      sctx.strokeStyle = colors[name]; sctx.lineWidth = 1.5; sctx.lineJoin = "round"; sctx.stroke();
      dot(sctx, p, name);
    });
  }

  function dot(c, p, name) {
    c.beginPath(); c.arc(p.x, p.y, 4.5, 0, 2 * Math.PI);
    c.fillStyle = colors[name]; c.fill();
    c.lineWidth = 2; c.strokeStyle = colors.plot; c.stroke();
  }

  function drawCompare() {
    ctx.clearRect(0, 0, W, H);
    if (!run) return;
    var k = Math.min(W / tape.width, H / tape.height);
    var u = clock * tape.rate, last = Math.floor(u), first = Math.max(0, Math.ceil(u - TAIL * tape.rate)), i, p;
    function place(q) { return { x: q.x * k, y: q.y * k }; }
    function tail(series) {
      var pts = [];
      for (var j = first; j <= last; j++) pts.push(place(at(series, j)));
      pts.push(place(at(series, u)));
      return pts;
    }
    drawRadar(tape.station.x * k, tape.station.y * k, RING / tape.metersPerPixel * k, false);
    for (i = first; i <= last; i++) { p = place(at(run.radar, i)); drawReturn(p.x, p.y, (u - i) / tape.rate / TAIL); }
    drawPath(tail(run.truth), colors.ink, 1.25, [4, 4]);
    drawPath(tail(run.standard), colors.standard, 4);      // wider, so it still shows where the two overlap
    drawPath(tail(run.invariant), colors.invariant, 2);
    var here = place(at(run.truth, u)), next = place(at(run.truth, u + 0.5));
    var heading = Math.atan2(next.y - here.y, next.x - here.x);
    drawAircraft(here.x, here.y, heading);
    FILTERS.forEach(function (name) { dot(ctx, place(at(run[name], u)), name); });
    drawSpreadNow(u, heading);
  }

  function drawChart() {
    if (!run) return;
    var box = fit(chart, ectx), w = box.width, h = box.height, foot = 20;
    var top = Math.max.apply(null, run.standardError.concat(run.invariantError));
    var step = [1, 2, 5, 10, 20, 50].filter(function (s) { return top / s <= 3; })[0] || 100;
    var most = step * Math.ceil(top / step);
    function y(v) { return 8 + (h - foot - 8) * (1 - v / most); }
    function x(share) { return AXIS + (w - AXIS) * share; }
    ectx.clearRect(0, 0, w, h);
    ectx.font = "13px " + getComputedStyle(document.body).fontFamily;
    ectx.lineWidth = 1;
    ectx.strokeStyle = colors.line;
    ectx.fillStyle = colors.muted;
    ectx.textAlign = "right";
    for (var v = 0; v <= most; v += step) {
      ectx.beginPath(); ectx.moveTo(AXIS, y(v)); ectx.lineTo(w, y(v)); ectx.stroke();
      ectx.fillText(v + " m", AXIS - 8, y(v) + 4);
    }
    for (var min = 0; 60 * min <= SPEEDUP * tape.seconds; min++) {
      ectx.textAlign = min ? "center" : "left";
      ectx.fillText(min ? min + " min" : "0", x(60 * min / (SPEEDUP * tape.seconds)), h - 4);
    }
    FILTERS.forEach(function (name) {
      var e = run[name + "Error"];
      ectx.strokeStyle = colors[name];
      ectx.lineWidth = 2;
      ectx.lineJoin = "round";
      ectx.beginPath();
      e.forEach(function (q, i) { ectx.lineTo(x(i / (e.length - 1)), y(q)); });
      ectx.stroke();
    });
  }

  function showTime() {
    var s = Math.round(SPEEDUP * clock);
    scrub.value = clock;
    scrub.setAttribute("aria-valuetext", Math.floor(s / 60) + " min " + s % 60 + " s into the flight");
  }

  function options(select, key) {
    var seen = [];
    tape.runs.forEach(function (r) { if (seen.indexOf(r[key]) < 0) { seen.push(r[key]); select.add(new Option(r[key])); } });
  }

  function loadTape() {
    return fetch("data/flights.json").then(function (r) {
      if (!r.ok) throw new Error("HTTP " + r.status);
      return r.json();
    }).then(function (d) {
      tape = d;
      options(flightSel, "flight");
      options(levelSel, "noise");
      flightSel.value = "S-turns";                                    // what visitors see first
      levelSel.value = "Medium";
      scrub.max = d.seconds;
      if (d.standIn) {
        var banner = document.createElement("p");
        banner.className = "stand-in";
        banner.dataset.mode = "compare";
        banner.textContent = "Test data. This is a stand-in, not the invariant filter.";
        document.querySelector(".plot").appendChild(banner);
      }
      d.runs.forEach(function (r) {
        var row = el("results").tBodies[0].insertRow();
        [r.flight, r.noise].concat(["radar", "standard", "invariant"].map(function (k) { return (tape.metersPerPixel * r.rms[k]).toFixed(1); }), lower(r.rms) + "%").forEach(function (v) { row.insertCell().textContent = v; });
      });
      pick();
      showTime();
    });
  }

  /* Both modes ---------------------------------------------------------- */
  var mode = "compare", playing = false, visible = true, raf = 0, prev = 0;

  function draw() { if (mode === "fly") drawFly(); else drawCompare(); }

  function resize() {
    var box = fit(canvas, ctx);
    W = box.width; H = box.height;
    if (mode === "fly") { resetFlight(); showFlyErrors(); } else { drawSpread(); drawChart(); }
    draw();
  }

  function setMode(next) {
    mode = next;
    demo.dataset.view = next;
    each("[data-mode]", function (n) { n.hidden = n.dataset.mode !== next; });
    each("[data-set]", function (b) { b.setAttribute("aria-pressed", String(b.dataset.set === next)); });
    pointer = null;
    resize();
  }

  function frame(now) {
    raf = requestAnimationFrame(frame);
    var dt = Math.min((now - prev) / 1000, 0.1);
    prev = now;
    if (mode === "fly") {
      acc += dt;
      while (acc >= DT) {
        flyStep(); acc -= DT;
        if (steps % 15 === 0) showFlyErrors();
      }
    } else if (tape) {
      clock += dt;
      if (clock >= tape.seconds) clock = 0;
      showTime();
    }
    draw();
  }

  function sync() {
    var going = playing && visible;
    if (going && !raf) { prev = performance.now(); raf = requestAnimationFrame(frame); }
    if (!going && raf) { cancelAnimationFrame(raf); raf = 0; }
    each(".play", function (b) { b.textContent = playing ? "Pause" : "Play"; });
  }

  canvas.addEventListener("pointermove", function (ev) {
    if (mode !== "fly") return;
    var box = canvas.getBoundingClientRect();
    pointer = {
      x: Math.min(Math.max(ev.clientX - box.left, 60), W - 10),
      y: Math.min(Math.max(ev.clientY - box.top, 10), H - 10)
    };
  });
  ["pointerleave", "pointercancel"].forEach(function (n) {
    canvas.addEventListener(n, function () { pointer = null; });
  });

  radarBtn.addEventListener("click", function () {
    setCut(!cut);
    if (!playing) { playing = true; sync(); }
  });
  noiseInput.addEventListener("input", setNoise);
  scrub.addEventListener("input", function () { clock = Math.min(Number(scrub.value), tape.seconds - 0.01); showTime(); draw(); });
  [flightSel, levelSel].forEach(function (s) { s.addEventListener("change", function () { pick(); draw(); }); });
  each(".play", function (b) { b.addEventListener("click", function () { playing = !playing; sync(); }); });
  each("[data-set]", function (b) {
    b.addEventListener("click", function () {
      setMode(b.dataset.set);
      if (mode === "fly") { playing = true; sync(); }     // choosing to fly starts the flight
    });
  });

  function restyle() {
    labelTheme(); readColors();
    if (mode === "compare") { drawSpread(); drawChart(); }
    draw();
  }
  // The video starts from its own button or from the link under the photo
  var film = el("film"), filmStart = el("film-start");
  [filmStart, document.querySelector(".watch")].forEach(function (b) { b.addEventListener("click", function () { film.play().catch(function () {}); }); });
  film.controls = false;                                             // one clear button until it has started
  film.addEventListener("play", function () { filmStart.hidden = true; film.controls = true; });

  themeBtn.addEventListener("click", function () {
    root.dataset.theme = isDark() ? "light" : "dark";
    try { localStorage.setItem("theme", root.dataset.theme); } catch (e) {}
    restyle();
  });
  systemDark.addEventListener("change", restyle);

  readColors();
  labelTheme();
  setMode("compare");
  playing = !matchMedia("(prefers-reduced-motion: reduce)").matches;
  sync();
  // Without the recordings, fall back to the live mode alone.
  loadTape().then(draw).catch(function () {
    document.querySelector(".modes").hidden = true;
    setMode("fly");
  });
  if (document.fonts) document.fonts.ready.then(function () { if (mode === "compare") { drawSpread(); drawChart(); draw(); } });

  new ResizeObserver(function () {
    var box = canvas.getBoundingClientRect();
    if (Math.round(box.width) !== Math.round(W) || Math.round(box.height) !== Math.round(H)) resize();
  }).observe(canvas);
  new IntersectionObserver(function (es) { visible = es[0].isIntersecting; sync(); }).observe(demo);
})();
