/*
 * Extended Kalman filter for a target seen by a range/bearing radar.
 *
 * State        x = [px, py, vx, vy]        (canvas pixels, pixels/second)
 * Process      constant velocity, driven by white-noise acceleration (PSD q)
 * Measurement  z = [range, bearing] from a fixed station
 *
 * Plain script: attaches to window in the browser and exports in Node for tests.
 */
(function (root) {
  "use strict";

  function wrapAngle(a) {
    return Math.atan2(Math.sin(a), Math.cos(a));
  }

  // Standard normal sample (Box-Muller). rng returns uniform [0, 1).
  function gaussian(rng) {
    var u = 1 - rng();
    var v = rng();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }

  function RadarEKF(opts) {
    this.station = opts.station;   // {x, y}
    this.q = opts.q;               // acceleration noise PSD
    this.sigmaR = opts.sigmaR;     // range noise, 1 sigma
    this.sigmaB = opts.sigmaB;     // bearing noise, 1 sigma, radians
    this.x = null;
    this.P = null;
  }

  // Start (or restart) a track from one measurement: position from the radar
  // return, velocity unknown.
  RadarEKF.prototype.init = function (z) {
    var c = Math.cos(z.bearing), s = Math.sin(z.bearing);
    var r2 = this.sigmaR * this.sigmaR;
    var t2 = z.range * z.range * this.sigmaB * this.sigmaB;
    var pxx = c * c * r2 + s * s * t2;
    var pyy = s * s * r2 + c * c * t2;
    var pxy = c * s * (r2 - t2);
    var v2 = 200 * 200;
    this.x = [this.station.x + z.range * c, this.station.y + z.range * s, 0, 0];
    this.P = [
      [pxx, pxy, 0, 0],
      [pxy, pyy, 0, 0],
      [0, 0, v2, 0],
      [0, 0, 0, v2]
    ];
  };

  RadarEKF.prototype.predict = function (dt) {
    if (!this.x) return;
    var x = this.x, P = this.P, i, j;
    x[0] += dt * x[2];
    x[1] += dt * x[3];

    // P <- F P F'
    for (j = 0; j < 4; j++) {
      P[0][j] += dt * P[2][j];
      P[1][j] += dt * P[3][j];
    }
    for (i = 0; i < 4; i++) {
      P[i][0] += dt * P[i][2];
      P[i][1] += dt * P[i][3];
    }

    // P <- P + Q
    var a = this.q * dt * dt * dt / 3, b = this.q * dt * dt / 2, c = this.q * dt;
    P[0][0] += a; P[1][1] += a;
    P[0][2] += b; P[2][0] += b;
    P[1][3] += b; P[3][1] += b;
    P[2][2] += c; P[3][3] += c;
  };

  RadarEKF.prototype.update = function (z) {
    if (!this.x) { this.init(z); return; }
    var x = this.x, P = this.P, i, j;
    var dx = x[0] - this.station.x, dy = x[1] - this.station.y;
    var r = Math.max(Math.hypot(dx, dy), 1);

    // H is zero in the velocity columns.
    var H = [[dx / r, dy / r], [-dy / (r * r), dx / (r * r)]];
    var nu = [z.range - r, wrapAngle(z.bearing - Math.atan2(dy, dx))];

    var PHt = [];
    for (i = 0; i < 4; i++) {
      PHt.push([
        P[i][0] * H[0][0] + P[i][1] * H[0][1],
        P[i][0] * H[1][0] + P[i][1] * H[1][1]
      ]);
    }
    var s00 = H[0][0] * PHt[0][0] + H[0][1] * PHt[1][0] + this.sigmaR * this.sigmaR;
    var s01 = H[0][0] * PHt[0][1] + H[0][1] * PHt[1][1];
    var s11 = H[1][0] * PHt[0][1] + H[1][1] * PHt[1][1] + this.sigmaB * this.sigmaB;
    var det = s00 * s11 - s01 * s01;

    var K = PHt.map(function (row) {
      return [
        (row[0] * s11 - row[1] * s01) / det,
        (row[1] * s00 - row[0] * s01) / det
      ];
    });

    for (i = 0; i < 4; i++) x[i] += K[i][0] * nu[0] + K[i][1] * nu[1];

    // P <- P - K S K' = P - K (P H')', then symmetrize.
    var N = [];
    for (i = 0; i < 4; i++) {
      N.push([]);
      for (j = 0; j < 4; j++) {
        N[i].push(P[i][j] - K[i][0] * PHt[j][0] - K[i][1] * PHt[j][1]);
      }
    }
    for (i = 0; i < 4; i++) {
      for (j = 0; j < 4; j++) P[i][j] = 0.5 * (N[i][j] + N[j][i]);
    }
  };

  // Semi-axes and orientation of the k-sigma position ellipse.
  RadarEKF.prototype.ellipse = function (k) {
    var a = this.P[0][0], b = this.P[0][1], d = this.P[1][1];
    var mean = (a + d) / 2;
    var diff = Math.sqrt((a - d) * (a - d) / 4 + b * b);
    return {
      major: k * Math.sqrt(Math.max(mean + diff, 0)),
      minor: k * Math.sqrt(Math.max(mean - diff, 0)),
      angle: 0.5 * Math.atan2(2 * b, a - d)
    };
  };

  /*
   * The simulated world: a target that chases a reference point with limited
   * acceleration, and a radar that samples it.
   */
  function World(opts) {
    this.rng = opts.rng || Math.random;
    this.t = 0;
    this.resize(opts.width, opts.height);
    var ref = this.autopilot(0);
    this.p = { x: ref.x, y: ref.y };
    this.v = { x: 0, y: 0 };
  }

  World.prototype.resize = function (w, h) {
    this.width = w;
    this.height = h;
    this.station = { x: 26, y: h - 26 };
  };

  // Slow figure-eight flown when nobody is steering.
  World.prototype.autopilot = function (t) {
    return {
      x: this.width * (0.54 + 0.36 * Math.sin(0.55 * t)),
      y: this.height * (0.46 + 0.30 * Math.sin(1.1 * t + 0.4))
    };
  };

  World.prototype.step = function (dt, ref) {
    var w = 5, aMax = 1400;
    var ax = w * w * (ref.x - this.p.x) - 2 * w * this.v.x;
    var ay = w * w * (ref.y - this.p.y) - 2 * w * this.v.y;
    var a = Math.hypot(ax, ay);
    if (a > aMax) { ax *= aMax / a; ay *= aMax / a; }
    this.v.x += ax * dt;
    this.v.y += ay * dt;
    this.p.x += this.v.x * dt;
    this.p.y += this.v.y * dt;
    this.t += dt;
  };

  World.prototype.measure = function (sigmaR, sigmaB) {
    var dx = this.p.x - this.station.x, dy = this.p.y - this.station.y;
    var range = Math.hypot(dx, dy) + sigmaR * gaussian(this.rng);
    var bearing = Math.atan2(dy, dx) + sigmaB * gaussian(this.rng);
    return {
      range: range,
      bearing: bearing,
      x: this.station.x + range * Math.cos(bearing),
      y: this.station.y + range * Math.sin(bearing)
    };
  };

  var api = { RadarEKF: RadarEKF, World: World, wrapAngle: wrapAngle, gaussian: gaussian };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.Estimator = api;
})(typeof window !== "undefined" ? window : globalThis);
