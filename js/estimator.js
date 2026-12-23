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
   * The simulated world: an aircraft with realistic limits, and a radar that
   * samples it. The aircraft can't stop, reverse or turn on the spot: speed stays
   * in a band, turns are limited by sideways acceleration, and rolling into a turn
   * takes time. Sizes scale with the plot so it handles alike on any screen.
   */
  function World(opts) {
    this.rng = opts.rng || Math.random;
    this.t = 0;
    this.resize(opts.width, opts.height);
    var a = this.route(0), b = this.route(0.01);
    this.p = { x: a.x, y: a.y };
    this.heading = Math.atan2(b.y - a.y, b.x - a.x);
    this.speed = this.cruise;
    this.turn = 0;       // turn rate, rad/s
    this.phase = 0;      // progress along the autopilot's route
    this.led = false;    // was it following the pointer on the last step?
    this.side = 1;       // which way it circles the pointer
    this.v = { x: this.speed * Math.cos(this.heading), y: this.speed * Math.sin(this.heading) };
  }

  World.prototype.resize = function (w, h) {
    var s = Math.sqrt(w * h);
    this.width = w;
    this.height = h;
    this.station = { x: 26, y: h - 26 };
    this.cruise = 0.28 * s;                                       // px/s, also the slowest it can fly
    this.minRadius = 0.12 * s;                                    // tightest turn, at cruise speed
    this.orbit = 0.16 * s;                                        // radius of its circle around the pointer
    this.maxLateral = this.cruise * this.cruise / this.minRadius; // px/s^2
  };

  // The autopilot's route: a slow figure-eight.
  World.prototype.route = function (phase) {
    return {
      x: this.width * (0.54 + 0.36 * Math.sin(phase)),
      y: this.height * (0.47 + 0.30 * Math.sin(2 * phase + 0.4))
    };
  };

  // Turn rate that follows the route, aiming at a point a fixed distance ahead.
  World.prototype.followRoute = function () {
    var ahead = 1.3 * this.minRadius, i, q, best, d;
    if (this.led) {                                               // rejoin at the nearest point in front
      var fx = this.p.x + ahead * Math.cos(this.heading), fy = this.p.y + ahead * Math.sin(this.heading);
      for (i = 0, best = Infinity; i < 180; i++) {
        q = this.route(i * Math.PI / 90);
        d = Math.hypot(q.x - fx, q.y - fy);
        if (d < best) { best = d; this.phase = i * Math.PI / 90; }
      }
    }
    q = this.route(this.phase);
    for (i = 0; i < 400 && Math.hypot(q.x - this.p.x, q.y - this.p.y) < ahead; i++) {
      this.phase += 0.005;
      q = this.route(this.phase);
    }
    d = Math.max(Math.hypot(q.x - this.p.x, q.y - this.p.y), ahead);
    return 2 * this.speed * Math.sin(this.aimError(q)) / d + (Math.cos(this.aimError(q)) < 0 ? Math.sign(this.aimError(q)) * 9 : 0);
  };

  World.prototype.aimError = function (q) {
    return wrapAngle(Math.atan2(q.y - this.p.y, q.x - this.p.x) - this.heading);
  };

  // Turn rate that flies to the pointer and then circles it.
  World.prototype.circle = function (q) {
    var pad = this.orbit + 12, r = this.orbit, dx, dy, d;
    var c = {
      x: Math.min(Math.max(q.x, pad), this.width - pad),
      y: Math.min(Math.max(q.y, pad), this.height - pad)
    };
    dx = c.x - this.station.x; dy = c.y - this.station.y;         // stay clear of the radar itself
    d = Math.max(Math.hypot(dx, dy), 1);
    if (d < 2 * r) { c.x = this.station.x + dx * 2 * r / d; c.y = this.station.y + dy * 2 * r / d; }
    dx = this.p.x - c.x; dy = this.p.y - c.y;
    d = Math.max(Math.hypot(dx, dy), 1);
    if (d > 2 * r || !this.led) this.side = Math.sin(this.aimError(c)) >= 0 ? 1 : -1;
    this.away = d;
    var course = Math.atan2(dy, dx) + this.side * (Math.PI / 2 + Math.atan(1.8 * (d - r) / r));
    return 3.2 * wrapAngle(course - this.heading) + (d < 1.6 * r ? this.side * this.speed / d : 0);
  };

  // Keep it in view: test-fly the hardest turn to one side and report how close
  // that would come to an edge of the plot, or to the radar.
  World.prototype.room = function (side) {
    var x = this.p.x, y = this.p.y, h = this.heading, w = this.turn, dt = 1 / 30;
    var limit = this.maxLateral / this.speed, roll = limit * dt / 0.3, turned = 0, least = Infinity;
    var clear = 0.6 * this.minRadius;
    for (var i = 0; i < 120 && turned < Math.PI; i++) {
      w += Math.max(-roll, Math.min(roll, side * limit - w));
      h += w * dt;
      turned += side * w * dt;
      x += this.speed * Math.cos(h) * dt;
      y += this.speed * Math.sin(h) * dt;
      least = Math.min(least, x, this.width - x, y, this.height - y,
        Math.hypot(x - this.station.x, y - this.station.y) - clear);
    }
    return least;
  };

  // Advance one step. With a pointer the aircraft follows it; without one it flies its route.
  World.prototype.step = function (dt, pointer) {
    var want = pointer ? this.circle(pointer) : this.followRoute();
    var far = pointer ? Math.min(Math.max(this.away / this.orbit - 3, 0) / 3, 1) : 0;
    var left = this.room(1), right = this.room(-1);
    this.led = !!pointer;
    if (Math.max(left, right) < 14) {                             // last chance to turn back
      want = left > right ? 99 : -99;
      far = 0;
    }
    var dv = this.cruise * (1 + 0.25 * far) - this.speed, most = 0.3 * this.cruise * dt;
    this.speed += Math.max(-most, Math.min(most, dv));
    var limit = this.maxLateral / this.speed, roll = limit * dt / 0.3;
    want = Math.max(-limit, Math.min(limit, want));
    this.turn += Math.max(-roll, Math.min(roll, want - this.turn));
    this.turn = Math.max(-limit, Math.min(limit, this.turn));
    this.heading = wrapAngle(this.heading + this.turn * dt);
    this.v.x = this.speed * Math.cos(this.heading);
    this.v.y = this.speed * Math.sin(this.heading);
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
