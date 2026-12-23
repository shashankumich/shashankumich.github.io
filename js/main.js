(function () {
  "use strict";

  /* Theme ------------------------------------------------------------- */
  var root = document.documentElement;
  var themeBtn = document.getElementById("theme");
  var systemDark = matchMedia("(prefers-color-scheme: dark)");

  function isDark() {
    return root.dataset.theme ? root.dataset.theme === "dark" : systemDark.matches;
  }
  function labelTheme() { themeBtn.textContent = isDark() ? "Light" : "Dark"; }

  /* Tracking demo ------------------------------------------------------ */
  var canvas = document.getElementById("plot");
  var ctx = canvas.getContext("2d");
  var radarBtn = document.getElementById("radar");
  var playBtn = document.getElementById("play");
  var noiseInput = document.getElementById("noise");
  var outRadar = document.getElementById("err-radar");
  var outFilter = document.getElementById("err-filter");

  var DT = 1 / 60;             // simulation step, s
  var SCAN = 3;                // one radar return every 3 steps (20 Hz)
  var Q = 12000;               // acceleration PSD at a cruise speed of 144 px/s, see test/estimator.test.js
  var TRAIL = 3;               // seconds of history drawn and averaged

  var world, ekf, colors, W, H;
  var returns = [], trail = [], pointer = null, lastSeen = 0;
  var trackStart = 0;          // time the current track began
  var steps = 0, cut = false, playing = false, visible = true, raf = 0, prev = 0, acc = 0;

  function readColors() {
    var s = getComputedStyle(root);
    colors = {};
    ["ink", "muted", "line", "blue", "magenta"].forEach(function (k) {
      colors[k] = s.getPropertyValue("--" + k).trim();
    });
  }

  function setNoise() {
    var n = Number(noiseInput.value);
    ekf.sigmaR = 3 * n;
    ekf.sigmaB = 0.012 * n;
  }

  function reset() {
    var box = canvas.getBoundingClientRect();
    var dpr = Math.min(window.devicePixelRatio || 1, 2);
    W = box.width; H = box.height;
    canvas.width = Math.round(W * dpr);
    canvas.height = Math.round(H * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    world = new Estimator.World({ width: W, height: H });
    ekf = new Estimator.RadarEKF({ station: world.station, q: Q * Math.pow(world.cruise / 144, 2), sigmaR: 1, sigmaB: 1 });
    setNoise();
    returns = []; trail = []; steps = 0; lastSeen = 0; trackStart = 0;
    for (var i = 0; i < 60 * TRAIL; i++) step();   // never open on an empty plot
  }

  function step() {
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

  function sq(a, b) { return a * a + b * b; }
  function rms(list) {
    var s = 0;
    for (var i = 0; i < list.length; i++) s += list[i].e2;
    return Math.sqrt(s / list.length);
  }

  function current(d) { return d.t >= trackStart; }
  function polyline(list, xk, yk) {
    ctx.beginPath();
    for (var i = 0; i < list.length; i++) ctx.lineTo(list[i][xk], list[i][yk]);
    ctx.stroke();
  }

  function draw() {
    ctx.clearRect(0, 0, W, H);
    var st = world.station, i;

    // Range rings
    ctx.strokeStyle = colors.line;
    ctx.lineWidth = 1;
    for (var r = 100; r < Math.hypot(W, H); r += 100) {
      ctx.beginPath(); ctx.arc(st.x, st.y, r, 0, 2 * Math.PI); ctx.stroke();
    }

    // Radar station
    ctx.fillStyle = cut ? colors.muted : colors.blue;
    ctx.beginPath();
    ctx.moveTo(st.x, st.y - 8); ctx.lineTo(st.x + 7, st.y + 6); ctx.lineTo(st.x - 7, st.y + 6);
    ctx.closePath(); ctx.fill();

    // Radar returns fade with age
    ctx.fillStyle = colors.blue;
    for (i = 0; i < returns.length; i++) {
      ctx.globalAlpha = 0.75 * (1 - (world.t - returns[i].t) / TRAIL);
      ctx.beginPath(); ctx.arc(returns[i].x, returns[i].y, 2.5, 0, 2 * Math.PI); ctx.fill();
    }
    ctx.globalAlpha = 1;

    // True path
    ctx.strokeStyle = colors.ink;
    ctx.lineWidth = 1.25;
    ctx.setLineDash([4, 4]);
    polyline(trail, "x", "y");
    ctx.setLineDash([]);

    // Estimated path and 2-sigma ellipse
    ctx.strokeStyle = colors.magenta;
    ctx.lineWidth = 2;
    ctx.lineJoin = "round";
    // Only the current track, at the instants a return was used (every step while coasting)
    polyline(trail.filter(function (d, i) { return current(d) && (d.used || i === trail.length - 1); }), "ex", "ey");
    var e = ekf.ellipse(2);
    ctx.beginPath();
    ctx.ellipse(ekf.x[0], ekf.x[1], e.major, e.minor, e.angle, 0, 2 * Math.PI);
    ctx.fillStyle = colors.magenta;
    ctx.globalAlpha = 0.14; ctx.fill();
    ctx.globalAlpha = 1; ctx.lineWidth = 1.5; ctx.stroke();

    // Aircraft
    ctx.save();
    ctx.translate(world.p.x, world.p.y);
    ctx.rotate(Math.atan2(world.v.y, world.v.x));
    ctx.fillStyle = colors.ink;
    ctx.beginPath();
    ctx.moveTo(10, 0); ctx.lineTo(-7, 6); ctx.lineTo(-3.5, 0); ctx.lineTo(-7, -6);
    ctx.closePath(); ctx.fill();
    ctx.restore();
  }

  function showErrors() {
    outRadar.textContent = returns.length ? rms(returns).toFixed(1) + " px" : "no data";
    outFilter.textContent = trail.length ? rms(trail.filter(current)).toFixed(1) + " px" : "–";
  }

  function frame(now) {
    raf = requestAnimationFrame(frame);
    acc += Math.min((now - prev) / 1000, 0.1);
    prev = now;
    while (acc >= DT) {
      step(); acc -= DT;
      if (steps % 15 === 0) showErrors();
    }
    draw();
  }

  function sync() {
    var run = playing && visible;
    if (run && !raf) { prev = performance.now(); raf = requestAnimationFrame(frame); }
    if (!run && raf) { cancelAnimationFrame(raf); raf = 0; }
    playBtn.textContent = playing ? "Pause" : "Play";
  }

  canvas.addEventListener("pointermove", function (ev) {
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
    cut = !cut;
    radarBtn.textContent = cut ? "Restore radar" : "Cut radar";
    radarBtn.dataset.cut = cut;
    if (!playing) { playing = true; sync(); }
  });
  playBtn.addEventListener("click", function () { playing = !playing; sync(); });
  noiseInput.addEventListener("input", setNoise);

  function restyle() { labelTheme(); readColors(); draw(); }
  themeBtn.addEventListener("click", function () {
    root.dataset.theme = isDark() ? "light" : "dark";
    try { localStorage.setItem("theme", root.dataset.theme); } catch (e) {}
    restyle();
  });
  systemDark.addEventListener("change", restyle);

  new ResizeObserver(function () {
    var box = canvas.getBoundingClientRect();
    if (Math.round(box.width) !== Math.round(W) || Math.round(box.height) !== Math.round(H)) { reset(); draw(); }
  }).observe(canvas);
  new IntersectionObserver(function (es) { visible = es[0].isIntersecting; sync(); }).observe(canvas);

  readColors();
  labelTheme();
  reset();
  draw();
  showErrors();
  playing = !matchMedia("(prefers-reduced-motion: reduce)").matches;
  sync();
})();
