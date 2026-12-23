const test = require("node:test");
const assert = require("node:assert");
const { RadarEKF, World } = require("../js/estimator.js");

function mulberry32(a) {
  return () => { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a);
    t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; };
}
const Q = 12000, DT = 1 / 60;

function run({ seed = 1, noise = 2.5, seconds = 60, width = 780, height = 340, steer = null, cut = null }) {
  const rng = mulberry32(seed);
  const w = new World({ width, height, rng });
  const f = new RadarEKF({ station: w.station, q: Q * (w.cruise / 144) ** 2, sigmaR: 3 * noise, sigmaB: 0.012 * noise });
  let mz = 0, me = 0, n = 0, inside = 0, last = 0;
  const trace = [];
  for (let k = 0; k < seconds * 60; k++) {
    const t = k * DT;
    w.step(DT, steer ? steer(t, w) : null);
    f.predict(DT);
    const blocked = cut && t >= cut[0] && t < cut[1];
    if (k % 3 === 0 && !blocked) {
      const z = w.measure(f.sigmaR, f.sigmaB);
      if (t - last > 1) f.init(z); else f.update(z);
      last = t;
      if (t > 2) {
        const ex = f.x[0] - w.p.x, ey = f.x[1] - w.p.y;
        mz += (z.x - w.p.x) ** 2 + (z.y - w.p.y) ** 2; me += ex * ex + ey * ey; n++;
        const [a, b, d] = [f.P[0][0], f.P[0][1], f.P[1][1]];
        if ((d * ex * ex - 2 * b * ex * ey + a * ey * ey) / (a * d - b * b) <= 4) inside++;
      }
    }
    if (f.x) trace.push({ t, major: f.ellipse(2).major, err: Math.hypot(f.x[0] - w.p.x, f.x[1] - w.p.y) });
  }
  return { radar: Math.sqrt(mz / n), filter: Math.sqrt(me / n), inside: inside / n, trace };
}
const hop = (t, w) => ({ x: w.width * (0.2 + 0.7 * ((Math.floor(t / 1.5) * 0.618) % 1)), y: w.height * (0.15 + 0.7 * ((Math.floor(t / 1.5) * 0.381) % 1)) });

for (const noise of [1, 2.5, 5]) for (const [name, steer, width] of [["autopilot", null, 780], ["autopilot, phone", null, 340], ["jumpy cursor", hop, 780]]) {
  test(`filter beats raw radar: ${name}, noise ${noise}`, () => {
    let r = 0, f = 0, c = 0; const N = 10;
    for (let s = 1; s <= N; s++) { const o = run({ seed: s, noise, steer, width }); r += o.radar / N; f += o.filter / N; c += o.inside / N; }
    console.log(`${name.padEnd(17)} noise ${noise}: radar ${r.toFixed(1)} px, filter ${f.toFixed(1)} px, inside 2-sigma ${(100 * c).toFixed(0)}%`);
    assert.ok(f < r);
  });
}
test("2-sigma ellipse is honest on autopilot (ideal 86.5%)", () => {
  const c = [1, 2, 3, 4, 5].map(s => run({ seed: s }).inside).reduce((a, b) => a + b) / 5;
  assert.ok(c > 0.8 && c < 0.95, `coverage ${c}`);
});
test("uncertainty grows while the radar is cut and recovers after", () => {
  // Compare with an uninterrupted run at the same instant: ellipse size also
  // depends on distance from the radar, so different times are not comparable.
  const cut = run({ seconds: 20, cut: [8, 12] }).trace, base = run({ seconds: 20 }).trace;
  const at = (tr, t) => tr.reduce((a, b) => Math.abs(b.t - t) < Math.abs(a.t - t) ? b : a);
  for (const t of [7.9, 11.9, 12.5, 13, 14]) console.log(`t=${t}: 2-sigma major, cut ${at(cut, t).major.toFixed(1)} px, uninterrupted ${at(base, t).major.toFixed(1)} px`);
  assert.ok(at(cut, 11.9).major > 5 * at(base, 11.9).major);
  assert.ok(Math.abs(at(cut, 14).major / at(base, 14).major - 1) < 0.05);
});
const still = (t, w) => ({ x: w.width * 0.7, y: w.height * 0.4 });
const scribble = (t, w) => ({ x: w.width * (0.5 + 0.48 * Math.sin(1.3 * t)), y: w.height * (0.5 + 0.48 * Math.sin(3.1 * t)) });
for (const [width, height] of [[780, 340], [339, 280]]) for (const [name, steer] of [["autopilot", () => null], ["still cursor", still], ["jumpy cursor", hop], ["scribbling", scribble]]) {
  test(`flies like an aircraft: ${name}, ${width}x${height}`, () => {
    const w = new World({ width, height, rng: mulberry32(5) });
    let slowest = Infinity, tightest = Infinity, outside = 0;
    for (let k = 0; k < 120 * 60; k++) {
      const p = { ...w.p }, h = w.heading;
      w.step(DT, steer(k * DT, w));
      const d = Math.hypot(w.p.x - p.x, w.p.y - p.y), dh = Math.abs(Math.atan2(Math.sin(w.heading - h), Math.cos(w.heading - h)));
      slowest = Math.min(slowest, d / DT);
      if (dh > 1e-9) tightest = Math.min(tightest, d / dh);
      if (w.p.x < 0 || w.p.x > width || w.p.y < 0 || w.p.y > height) outside++;
    }
    assert.ok(slowest > 0.99 * w.cruise, "never stops or crawls");
    assert.ok(tightest > 0.99 * w.minRadius, "never turns too tightly");
    assert.ok(outside < 0.02 * 120 * 60, `outside the plot for ${outside} steps`);
  });
}
test("covariance stays finite and positive over ten minutes", () => {
  const { trace } = run({ seconds: 600, steer: hop });
  assert.ok(trace.every(s => Number.isFinite(s.major) && s.major > 0));
});
