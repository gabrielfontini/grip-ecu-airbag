// Top-down race-track animation driven by the plant snapshot.
//
// The car stays fixed on screen and the world scrolls under it at the
// simulated vehicle speed. Everything visual is derived from plant data:
// road colour from per-wheel μ, tread motion from wheel speed, smoke and
// rubber marks from slip, tyre colour from tread temperature, the cyan pulse
// from TC activity and exhaust flames from the TSC1 torque cut.

const BODY = {
  formula: { length: 5.5, width: 1.9, wheelbase: 3.6, track: 1.62, tyreW: [0.32, 0.40], tyreL: [0.66, 0.72], open: true },
  gt3: { length: 4.65, width: 2.02, wheelbase: 2.65, track: 1.66, tyreW: [0.30, 0.34], tyreL: [0.68, 0.70], open: false },
  rally: { length: 4.1, width: 1.86, wheelbase: 2.53, track: 1.58, tyreW: [0.24, 0.24], tyreL: [0.64, 0.64], open: false },
};

const ROAD_HALF_M = 5.2;
const VIEW_M = 15;
const SLICE_PX = 5;

const lerp = (a, b, k) => a + (b - a) * k;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

function heatColor(celsius, alpha = 1) {
  // 40 °C blue → 80 green → 110 amber → 140+ red
  const stops = [[40, [59, 130, 246]], [80, [52, 211, 153]], [110, [251, 191, 36]], [140, [255, 77, 94]], [220, [255, 255, 255]]];
  let c = stops[stops.length - 1][1];
  for (let i = 0; i < stops.length - 1; i++) {
    const [t0, c0] = stops[i];
    const [t1, c1] = stops[i + 1];
    if (celsius <= t0) { c = c0; break; }
    if (celsius <= t1) {
      const k = (celsius - t0) / (t1 - t0);
      c = c0.map((v, j) => Math.round(lerp(v, c1[j], k)));
      break;
    }
  }
  return `rgba(${c[0]},${c[1]},${c[2]},${alpha})`;
}

export class Stage {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.state = null;
    this.view = {
      speed: 0, throttle: 0, cap: 100, steer: 0, yaw: 0,
      muL: 0.9, muR: 0.9, wheelPhase: [0, 0, 0, 0], slip: [0, 0, 0, 0],
      temp: [60, 60, 60, 60], tc: 0, cut: 0, brake: 0, kappa: 0,
    };
    this.distance = 0;          // metres travelled (visual)
    this.time = 0;
    this.particles = [];
    this.marks = [[], [], [], []];
    this.patches = [];
    this.rain = [];
    this.pulses = [];
    this.lastPulse = 0;
    this.prevLowMu = false;
    this.crash = { active: false, t: 0, dirs: 0, mask: 0 };   // extra: airbag
    this.resize();
    new ResizeObserver(() => this.resize()).observe(canvas);
  }

  resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = this.canvas.getBoundingClientRect();
    this.w = Math.max(1, rect.width);
    this.h = Math.max(1, rect.height);
    this.canvas.width = Math.round(this.w * dpr);
    this.canvas.height = Math.round(this.h * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this.ppm = this.h / VIEW_M;
  }

  setState(state) {
    this.state = state;
  }

  // --------------------------------------------------------------- update
  update(dt) {
    const s = this.state;
    if (!s) return;
    const v = this.view;
    const k = clamp(dt * 10, 0, 1);
    const running = s.running;
    v.speed = lerp(v.speed, running ? s.vehicle_speed_kph / 3.6 : 0, k);
    v.throttle = lerp(v.throttle, s.throttle_pct, k);
    v.cap = lerp(v.cap, s.torque_limit_pct, k);
    v.steer = lerp(v.steer, s.steering_deg, k);
    v.brake = lerp(v.brake, s.brake_pct, k);
    // car follows the road tangent; only a small drift angle is drawn
    v.yaw = lerp(v.yaw, clamp(s.lateral_g * 0.025 + Math.max(...v.slip) * 0.2 * Math.sign(s.steering_deg), -0.12, 0.12), k * 0.5);
    const speed = Math.max(s.vehicle_speed_kph / 3.6, 3);
    const kappa = running ? ((s.yaw_rate_dps * Math.PI) / 180) / speed : v.kappa;
    v.kappa = lerp(v.kappa, clamp(kappa, -0.08, 0.08), clamp(dt * 2.5, 0, 1));
    v.tc = lerp(v.tc, s.control_active ? 1 : 0, clamp(dt * 6, 0, 1));
    v.cut = lerp(v.cut, clamp((s.throttle_pct - s.actual_torque_pct) / 40, 0, 1), k);
    const wheels = s.wheels;
    v.muL = lerp(v.muL, wheels[0].friction, k * 0.4);
    v.muR = lerp(v.muR, wheels[1].friction, k * 0.4);
    for (let i = 0; i < 4; i++) {
      v.slip[i] = lerp(v.slip[i], running ? wheels[i].slip_pct / 100 : 0, k);
      v.temp[i] = lerp(v.temp[i], wheels[i].temperature_c, k);
      const wheelSpeed = running ? wheels[i].speed_kph / 3.6 : 0;
      v.wheelPhase[i] = (v.wheelPhase[i] + wheelSpeed * dt * 9) % 1000;
    }

    this.time += dt;
    this.distance += v.speed * dt;

    // Sporadic low-μ event: a patch that starts just behind the rear axle and
    // keeps extending in front of the car while the plant flag is set.
    const lowMu = !!s.low_mu_event;
    if (lowMu && !this.prevLowMu) {
      this.patches.push({ from: this.distance - 4, to: this.distance + 3, open: true });
    }
    for (const patch of this.patches) {
      if (patch.open) patch.to = this.distance + 3;
      if (!lowMu) patch.open = false;
    }
    this.prevLowMu = lowMu;
    this.patches = this.patches.filter((p) => p.to > this.distance - VIEW_M);

    this.updateCrash(dt, s);
    this.updateParticles(dt, s);
  }

  // ------------------------------------------------------- extra: airbag
  updateCrash(dt, s) {
    const c = s.crash || {};
    if (c.deployed && !this.crash.active) {
      this.crash = { active: true, t: 0, dirs: c.directions, mask: c.deployed_mask };
      this.spawnDebris();
    } else if (!c.deployed) {
      this.crash.active = false;
      this.crash.t = 0;
    }
    if (this.crash.active) this.crash.t += dt;
  }

  // unit vectors (screen, nose up) from the car centre to each hit side
  hitVectors() {
    return [[1, 0, -1], [2, 0, 1], [4, -1, 0], [8, 1, 0]]
      .filter(([bit]) => this.crash.dirs & bit).map(([, x, y]) => [x, y]);
  }

  hitPoint(x, y) {
    const g = this.carGeometry();
    return { x: this.w / 2 + x * (g.width / 2) * this.ppm, y: this.h * 0.56 + y * (g.length / 2) * this.ppm };
  }

  spawnDebris() {
    for (const [x, y] of this.hitVectors()) {
      const p = this.hitPoint(x, y);
      for (let n = 0; n < 45; n++) {
        const a = Math.atan2(y, x) + (Math.random() - 0.5) * 2.4;
        const v = 80 + Math.random() * 320;
        this.particles.push({
          kind: n % 3 ? 'debris' : 'smoke', x: p.x, y: p.y, vx: Math.cos(a) * v, vy: Math.sin(a) * v,
          r: n % 3 ? 1.5 + Math.random() * 2.5 : 7, life: 0, max: 0.5 + Math.random() * 0.9, heat: 60,
        });
      }
    }
  }

  // Car frame (centre, nose up), metres: where each airbag inflates.
  drawAirbags() {
    const { active, t, mask } = this.crash;
    if (!active) return;
    const ctx = this.ctx;
    const p = this.ppm;
    const W = this.carGeometry().width / 2;
    const k = clamp(t / 0.12, 0, 1);
    const grow = k * (1 + 0.15 * Math.sin(Math.min(t, 0.5) * 24) * Math.exp(-t * 8));
    const bags = [
      [1, -W * 0.34, -0.55, W * 0.34, 0.3], [2, W * 0.34, -0.55, W * 0.34, 0.3],
      [4, -W * 0.8, 0.15, W * 0.2, 0.85], [8, W * 0.8, 0.15, W * 0.2, 0.85],
    ];
    ctx.shadowColor = 'rgba(255, 255, 255, 0.8)';
    ctx.shadowBlur = 14;
    for (const [bit, x, y, rx, ry] of bags) {
      if (!(mask & bit)) continue;
      ctx.fillStyle = 'rgba(245, 248, 252, 0.96)';
      ctx.strokeStyle = 'rgba(120, 140, 160, 0.9)';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.ellipse(x * p, y * p, rx * p * grow, ry * p * grow, 0, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    }
    ctx.shadowBlur = 0;
    if (mask & 16) {                       // belt pretensioner: belts pull tight
      ctx.strokeStyle = `rgba(251, 191, 36, ${0.6 + 0.4 * Math.sin(this.time * 10)})`;
      ctx.lineWidth = 3;
      for (const side of [-1, 1]) {
        ctx.beginPath();
        ctx.moveTo((side * W * 0.34 - 0.16) * p, -0.2 * p);
        ctx.lineTo((side * W * 0.34 + 0.16 * k) * p, (-0.2 + 0.55 * k) * p);
        ctx.stroke();
      }
    }
  }

  drawImpact() {
    const { active, t } = this.crash;
    if (!active) return;
    const ctx = this.ctx;
    for (const [x, y] of this.hitVectors()) {
      const p = this.hitPoint(x, y);
      if (t < 0.7) {                       // shock wave
        ctx.strokeStyle = `rgba(255, 120, 60, ${0.9 * (1 - t / 0.7)})`;
        ctx.lineWidth = 5 * (1 - t / 0.7) + 1;
        ctx.beginPath();
        ctx.arc(p.x, p.y, (0.3 + t * 5) * this.ppm, 0, Math.PI * 2);
        ctx.stroke();
      }
      // arrow that keeps showing which side was hit
      const gap = 22 + 5 * Math.sin(this.time * 6);
      const tip = { x: p.x + x * gap, y: p.y + y * gap };
      ctx.fillStyle = '#ff4d5e';
      ctx.beginPath();
      ctx.moveTo(tip.x, tip.y);
      ctx.lineTo(tip.x + x * 26 - y * 15, tip.y + y * 26 + x * 15);
      ctx.lineTo(tip.x + x * 26 + y * 15, tip.y + y * 26 - x * 15);
      ctx.closePath();
      ctx.fill();
    }
    if (t < 0.18) {
      ctx.fillStyle = `rgba(255, 255, 255, ${0.55 * (1 - t / 0.18)})`;
      ctx.fillRect(0, 0, this.w, this.h);
    }
  }

  carGeometry() {
    const key = this.state?.profile?.key ?? 'formula';
    return BODY[key] ?? BODY.formula;
  }

  wheelScreen(i) {
    const g = this.carGeometry();
    const cx = this.w / 2;
    const cy = this.h * 0.56;
    const front = i < 2;
    const x = (i % 2 === 0 ? -1 : 1) * (g.track / 2) * this.ppm;
    const y = (front ? -g.wheelbase / 2 : g.wheelbase / 2) * this.ppm;
    const c = Math.cos(this.view.yaw);
    const sn = Math.sin(this.view.yaw);
    return { x: cx + x * c - y * sn, y: cy + x * sn + y * c };
  }

  updateParticles(dt, s) {
    const v = this.view;
    const ppm = this.ppm;
    const scroll = v.speed * ppm;

    // smoke / spray and rubber marks from slipping wheels
    for (let i = 0; i < 4; i++) {
      const slip = v.slip[i];
      const pos = this.wheelScreen(i);
      const wet = (i % 2 === 0 ? v.muL : v.muR) < 0.75;
      const emit = slip > 0.05 ? Math.min(5, slip * 22) * dt * 60 : 0;
      for (let n = 0; n < emit; n++) {
        if (this.particles.length > 700) break;
        this.particles.push({
          kind: wet ? 'spray' : 'smoke',
          x: pos.x + (Math.random() - 0.5) * 10,
          y: pos.y + 18,
          vx: (Math.random() - 0.5) * 40 + (i % 2 === 0 ? -20 : 20),
          vy: scroll * (0.55 + Math.random() * 0.25) + 40,
          r: wet ? 2 + Math.random() * 2 : 6 + Math.random() * 8,
          life: 0, max: wet ? 0.5 : 1.1 + Math.random() * 0.8,
          heat: v.temp[i],
        });
      }
      if (v.temp[i] > 140 && Math.random() < dt * 30) {
        this.particles.push({ kind: 'steam', x: pos.x, y: pos.y, vx: (Math.random() - 0.5) * 20, vy: scroll * 0.4 - 30, r: 5, life: 0, max: 0.9, heat: v.temp[i] });
      }
      const marks = this.marks[i];
      const offsetX = pos.x - this.w / 2;
      if (slip > 0.1 && !wet) {
        const last = marks[marks.length - 1];
        const alpha = clamp(slip * 1.4, 0.15, 0.6);
        if (last && last.open) {
          last.to = this.distance;
          last.alpha = Math.max(last.alpha, alpha);
        } else {
          marks.push({ x: offsetX, from: this.distance, to: this.distance, alpha, open: true });
        }
      } else if (marks.length) {
        marks[marks.length - 1].open = false;
      }
      this.marks[i] = marks.filter((m) => m.to > this.distance - VIEW_M);
    }

    // exhaust flames when the ECU cuts torque below the pedal demand
    if (v.cut > 0.15 && s.running && Math.random() < v.cut * dt * 40) {
      const g = this.carGeometry();
      const rear = this.h * 0.56 + (g.length / 2) * ppm;
      for (const side of [-1, 1]) {
        this.particles.push({ kind: 'flame', x: this.w / 2 + side * 0.18 * ppm, y: rear, vx: side * 10, vy: scroll * 0.3 + 120, r: 5 + Math.random() * 6, life: 0, max: 0.18 + Math.random() * 0.12, heat: 0 });
      }
    }

    for (const p of this.particles) {
      p.life += dt;
      p.x += p.vx * dt;
      p.y += p.vy * dt;
      p.r += (p.kind === 'debris' ? 0 : p.kind === 'smoke' ? 26 : p.kind === 'steam' ? 14 : 4) * dt;
    }
    this.particles = this.particles.filter((p) => p.life < p.max && p.y < this.h + 80);

    // TC pulses from the rear axle
    if (s.control_active && this.time - this.lastPulse > 0.35) {
      this.pulses.push({ t: 0 });
      this.lastPulse = this.time;
    }
    for (const p of this.pulses) p.t += dt;
    this.pulses = this.pulses.filter((p) => p.t < 0.9);

    // rain for wet surfaces
    const wetness = clamp((0.8 - Math.min(v.muL, v.muR)) / 0.25, 0, 1);
    const isWetScenario = s.scenario?.key === 'wet_exit';
    const target = isWetScenario ? Math.round(160 * wetness) : 0;
    while (this.rain.length < target) {
      this.rain.push({ x: Math.random() * this.w, y: Math.random() * this.h, l: 8 + Math.random() * 14, s: 500 + Math.random() * 300 });
    }
    if (this.rain.length > target) this.rain.length = target;
    for (const r of this.rain) {
      r.y += (r.s + scroll * 0.3) * dt;
      r.x -= 60 * dt;
      if (r.y > this.h) { r.y = -r.l; r.x = Math.random() * this.w; }
      if (r.x < 0) r.x += this.w;
    }
  }

  // ----------------------------------------------------------------- draw
  draw() {
    const ctx = this.ctx;
    const { w, h } = this;
    ctx.clearRect(0, 0, w, h);
    if (!this.state) return;
    const v = this.view;
    const hit = this.crash.active ? Math.max(0, 1 - this.crash.t / 0.6) : 0;
    const shake = clamp(Math.max(...v.slip) - 0.15, 0, 0.5) * 6 + hit * 22;
    ctx.save();
    ctx.translate((Math.random() - 0.5) * shake, (Math.random() - 0.5) * shake);
    this.drawRoad();
    this.drawMarks();
    this.drawParticles(['spray', 'smoke']);
    this.drawPulses();
    this.drawCar();
    this.drawParticles(['flame', 'steam', 'debris']);
    this.drawImpact();
    this.drawRain();
    ctx.restore();
    this.drawVignette();
  }


  // Lateral offset of the road centre at screen row y: a circular arc of
  // curvature κ = yaw rate / speed, tangent to the car at the rear axle.
  roadShift(y) {
    const ahead = (this.h * 0.56 - y) / this.ppm;
    return clamp(0.5 * this.view.kappa * ahead * Math.abs(ahead) * this.ppm, -this.w * 0.7, this.w * 0.7);
  }

  // world distance (m, rear-axle reference) shown at screen row y
  yToWorld(y) {
    const g = this.carGeometry();
    const rearAxleY = this.h * 0.56 + (g.wheelbase / 2) * this.ppm;
    return this.distance + (rearAxleY - y) / this.ppm;
  }

  drawRoad() {
    const ctx = this.ctx;
    const { w, h, ppm } = this;
    const v = this.view;
    const half = ROAD_HALF_M * ppm;
    const kerb = 0.7 * ppm;
    const left = this.surfaceStyle(v.muL);
    const right = this.surfaceStyle(v.muR);
    const streakAlpha = clamp((v.speed - 25) / 60, 0, 0.3);

    ctx.fillStyle = '#0b1810';
    ctx.fillRect(0, 0, w, h);

    for (let y = 0; y < h; y += SLICE_PX) {
      const cx = w / 2 + this.roadShift(y + SLICE_PX / 2);
      const s = this.yToWorld(y + SLICE_PX / 2);
      const sliceH = SLICE_PX + 0.5;

      // run-off grass bands
      if (Math.floor(s / 4) % 2 === 0) {
        ctx.fillStyle = 'rgba(120, 180, 120, 0.06)';
        ctx.fillRect(0, y, cx - half - kerb, sliceH);
        ctx.fillRect(cx + half + kerb, y, w, sliceH);
      }
      if (streakAlpha > 0) {
        ctx.fillStyle = `rgba(200, 230, 255, ${streakAlpha})`;
        for (let i = 0; i < 3; i++) {
          if (((s * (1 + i * 0.17)) % 9) < 3.5) {
            ctx.fillRect(cx - half - kerb - 30 - i * 41, y, 1, sliceH);
            ctx.fillRect(cx + half + kerb + 30 + i * 41, y, 1, sliceH);
          }
        }
      }

      // asphalt halves coloured by μ: dry grey → wet dark/blue → ice pale
      for (const [x0, style] of [[cx - half, left], [cx, right]]) {
        const base = Math.round(lerp(46, 24, style.wet));
        ctx.fillStyle = `rgb(${base}, ${base + 3}, ${base + 8})`;
        ctx.fillRect(x0, y, half, sliceH);
        if (style.wet > 0.05) {
          ctx.fillStyle = `rgba(110, 175, 255, ${0.10 * style.wet})`;
          ctx.fillRect(x0, y, half, sliceH);
          const cell = Math.floor(s / 1.6);
          for (let i = 0; i < 4; i++) {
            const r = Math.abs(Math.sin(cell * 91.7 + i * 17.3 + x0 * 0.01)) % 1;
            if (r > 0.55) {
              ctx.fillStyle = `rgba(200, 230, 255, ${0.16 * style.wet})`;
              ctx.fillRect(x0 + (i + r) * (half / 4.2), y, 3, sliceH);
            }
          }
        }
        if (style.ice > 0.02) this.paintIceSlice(x0, y, half, sliceH, s, style.ice);
      }
      // aggregate grain
      ctx.fillStyle = 'rgba(255, 255, 255, 0.03)';
      const grainRow = Math.floor(s * 3);
      for (let i = 0; i < 9; i++) {
        const r = Math.abs(Math.sin(grainRow * 12.9898 + i * 4.1)) % 1;
        ctx.fillRect(cx - half + r * half * 2, y, 2, 2);
      }

      // sporadic low-μ patches (world coordinates)
      for (const patch of this.patches) {
        if (s >= patch.from && s <= patch.to) {
          this.paintIceSlice(cx - half, y, half * 2, sliceH, s, 0.95);
          if (s - patch.from < 0.25 || patch.to - s < 0.25) {
            ctx.fillStyle = 'rgba(147, 197, 253, 0.9)';
            ctx.fillRect(cx - half, y, half * 2, 2);
          }
        }
      }

      // kerbs, edge lines, centre dashes
      const kerbOn = Math.floor(s / 1.2) % 2 === 0;
      ctx.fillStyle = kerbOn ? '#d1293d' : '#e8edf2';
      ctx.fillRect(cx - half - kerb, y, kerb, sliceH);
      ctx.fillRect(cx + half, y, kerb, sliceH);
      ctx.fillStyle = 'rgba(240, 245, 250, 0.85)';
      ctx.fillRect(cx - half, y, 3, sliceH);
      ctx.fillRect(cx + half - 3, y, 3, sliceH);
      if ((s % 9) < 4) {
        ctx.fillStyle = 'rgba(240, 245, 250, 0.5)';
        ctx.fillRect(cx - 2, y, 4, sliceH);
      }
      // start/finish chequers at every lap boundary
      const lapLength = this.state?.lap_length_m || 3000;
      const lapPos = ((s % lapLength) + lapLength) % lapLength;
      if (lapPos < 1.6) {
        const squares = 16;
        const sq = (half * 2) / squares;
        const row = Math.floor(lapPos / 0.8);
        for (let i = 0; i < squares; i++) {
          ctx.fillStyle = (i + row) % 2 ? '#f1f5f9' : '#0b0d10';
          ctx.fillRect(cx - half + i * sq, y, sq + 0.5, sliceH);
        }
      }
    }

    const tag = this.patches.find((p) => p.open);
    if (tag) {
      ctx.fillStyle = 'rgba(219, 234, 254, 0.95)';
      ctx.font = '700 11px ui-monospace, monospace';
      ctx.textAlign = 'center';
      ctx.fillText('μ 0,20 · EVENTO ESPORÁDICO', w / 2 + this.roadShift(this.h * 0.2), this.h * 0.2);
      ctx.textAlign = 'left';
    }
  }

  surfaceStyle(mu) {
    // dry asphalt → wet (dark, reflective) → ice (pale blue)
    const wet = clamp((0.85 - mu) / 0.3, 0, 1);
    const ice = clamp((0.42 - mu) / 0.2, 0, 1);
    return { wet, ice };
  }

  paintIceSlice(x, y, width, height, s, strength) {
    const ctx = this.ctx;
    ctx.fillStyle = `rgba(196, 228, 255, ${0.45 * strength})`;
    ctx.fillRect(x, y, width, height);
    const cell = Math.floor(s / 0.9);
    for (let i = 0; i < 6; i++) {
      const r = Math.abs(Math.sin(cell * 43.1 + i * 7.7)) % 1;
      if (r > 0.6) {
        const twinkle = 0.5 + 0.5 * Math.sin(this.time * 7 + cell + i);
        ctx.fillStyle = `rgba(255, 255, 255, ${0.55 * strength * twinkle})`;
        ctx.fillRect(x + ((i + r) / 6.5) * width, y, 2, 2);
      } else if (r < 0.12) {
        ctx.fillStyle = `rgba(255, 255, 255, ${0.25 * strength})`;
        ctx.fillRect(x + ((i + r) / 6.5) * width, y, 14, 1);
      }
    }
  }

  worldToY(distance) {
    const g = this.carGeometry();
    const rearAxleY = this.h * 0.56 + (g.wheelbase / 2) * this.ppm;
    return rearAxleY - (distance - this.distance) * this.ppm;
  }

  drawMarks() {
    const ctx = this.ctx;
    const g = this.carGeometry();
    const carX = this.w / 2;
    for (let i = 0; i < 4; i++) {
      const tyreW = g.tyreW[i < 2 ? 0 : 1] * this.ppm;
      const frontOffset = i < 2 ? g.wheelbase * this.ppm : 0;
      for (const m of this.marks[i]) {
        const yTop = Math.max(0, this.worldToY(m.to) - frontOffset);
        const yBottom = Math.min(this.h, this.worldToY(m.from) - frontOffset);
        for (let y = yTop; y < yBottom; y += SLICE_PX) {
          const k = (y - yTop) / Math.max(1, yBottom - yTop);
          ctx.fillStyle = `rgba(8, 8, 10, ${m.alpha * (1 - 0.6 * k)})`;
          const x = carX + m.x + this.roadShift(y) - this.roadShift(this.h * 0.56);
          ctx.fillRect(x - tyreW * 0.45, y, tyreW * 0.9, SLICE_PX + 0.5);
        }
      }
    }
  }

  drawParticles(kinds) {
    const ctx = this.ctx;
    for (const p of this.particles) {
      if (!kinds.includes(p.kind)) continue;
      const k = p.life / p.max;
      if (p.kind === 'smoke') {
        const hot = clamp((p.heat - 100) / 100, 0, 1);
        const g = Math.round(lerp(210, 150, hot));
        ctx.fillStyle = `rgba(${g}, ${g}, ${g + 8}, ${0.32 * (1 - k)})`;
      } else if (p.kind === 'spray') {
        ctx.fillStyle = `rgba(190, 220, 255, ${0.5 * (1 - k)})`;
      } else if (p.kind === 'debris') {
        ctx.fillStyle = `rgba(255, 190, 120, ${1 - k})`;
      } else if (p.kind === 'steam') {
        ctx.fillStyle = `rgba(255, 255, 255, ${0.35 * (1 - k)})`;
      } else {
        const g = Math.round(lerp(230, 80, k));
        ctx.fillStyle = `rgba(255, ${g}, 40, ${0.9 * (1 - k)})`;
      }
      ctx.beginPath();
      ctx.arc(p.x, p.y, p.r, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  drawPulses() {
    const ctx = this.ctx;
    const g = this.carGeometry();
    const cx = this.w / 2;
    const rearY = this.h * 0.56 + (g.wheelbase / 2) * this.ppm;
    for (const p of this.pulses) {
      const k = p.t / 0.9;
      ctx.strokeStyle = `rgba(34, 211, 238, ${0.7 * (1 - k)})`;
      ctx.lineWidth = 3 * (1 - k) + 1;
      ctx.beginPath();
      ctx.ellipse(cx, rearY, (g.track * 0.6 + k * 3) * this.ppm, (0.8 + k * 1.6) * this.ppm, 0, 0, Math.PI * 2);
      ctx.stroke();
    }
  }

  drawCar() {
    const ctx = this.ctx;
    const g = this.carGeometry();
    const ppm = this.ppm;
    const v = this.view;
    const s = this.state;
    const key = s.profile?.key ?? 'formula';
    ctx.save();
    ctx.translate(this.w / 2, this.h * 0.56);
    ctx.rotate(v.yaw);

    // drop shadow
    ctx.fillStyle = 'rgba(0, 0, 0, 0.45)';
    ctx.beginPath();
    ctx.ellipse(6, 10, g.width * 0.62 * ppm, g.length * 0.52 * ppm, 0, 0, Math.PI * 2);
    ctx.fill();

    const wheelsUnder = !g.open;
    if (wheelsUnder) this.drawWheels(g);
    if (key === 'formula') this.drawFormula(g);
    else if (key === 'gt3') this.drawGT(g);
    else this.drawRally(g);
    if (!wheelsUnder) this.drawWheels(g);
    this.drawAirbags();

    // brake lights
    if (v.brake > 2) {
      ctx.fillStyle = `rgba(255, 40, 60, ${clamp(v.brake / 40, 0.3, 1)})`;
      ctx.shadowColor = '#ff2840';
      ctx.shadowBlur = 18;
      ctx.fillRect(-0.12 * ppm, (g.length / 2 - 0.08) * ppm, 0.24 * ppm, 0.08 * ppm);
      ctx.shadowBlur = 0;
    }
    ctx.restore();
  }

  drawWheels(g) {
    const ctx = this.ctx;
    const ppm = this.ppm;
    const v = this.view;
    const s = this.state;
    for (let i = 0; i < 4; i++) {
      const front = i < 2;
      const x = (i % 2 === 0 ? -1 : 1) * (g.track / 2) * ppm;
      const y = (front ? -g.wheelbase / 2 : g.wheelbase / 2) * ppm;
      const tw = g.tyreW[front ? 0 : 1] * ppm;
      const tl = g.tyreL[front ? 0 : 1] * ppm;
      ctx.save();
      ctx.translate(x, y);
      if (front) ctx.rotate((v.steer * Math.PI) / 180 * 0.6);
      const slip = v.slip[i];
      const temp = v.temp[i];
      // heat / slip glow
      const glow = clamp((temp - 90) / 60, 0, 1);
      if (glow > 0 || slip > 0.12) {
        ctx.shadowColor = slip > 0.12 ? 'rgba(255, 110, 40, 0.9)' : heatColor(temp);
        ctx.shadowBlur = 8 + 18 * Math.max(glow, clamp(slip * 2, 0, 1));
      }
      ctx.fillStyle = '#121418';
      ctx.beginPath();
      ctx.roundRect(-tw / 2, -tl / 2, tw, tl, tw * 0.28);
      ctx.fill();
      ctx.shadowBlur = 0;
      // tread grooves moving with wheel speed
      ctx.save();
      ctx.beginPath();
      ctx.roundRect(-tw / 2, -tl / 2, tw, tl, tw * 0.28);
      ctx.clip();
      const groove = tl / 5;
      const phase = (v.wheelPhase[i] * ppm * 0.12) % groove;
      ctx.fillStyle = 'rgba(255,255,255,0.10)';
      for (let yy = -tl / 2 - groove + phase; yy < tl / 2; yy += groove) {
        ctx.fillRect(-tw / 2, yy, tw, 2);
      }
      // tread temperature band
      ctx.fillStyle = heatColor(temp, 0.55);
      ctx.fillRect(-tw * 0.18, -tl / 2, tw * 0.36, tl);
      ctx.restore();
      // driven-wheel TC outline
      if (s.wheels[i].driven && v.tc > 0.05) {
        ctx.strokeStyle = `rgba(34, 211, 238, ${0.9 * v.tc})`;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.roundRect(-tw / 2 - 3, -tl / 2 - 3, tw + 6, tl + 6, tw * 0.35);
        ctx.stroke();
      }
      ctx.restore();
    }
  }

  livery() {
    return { body: '#0f1b26', panel: '#16293a', accent: '#22d3ee', accent2: '#a3e635' };
  }

  drawFormula(g) {
    const ctx = this.ctx;
    const p = this.ppm;
    const L = g.length / 2;
    const c = this.livery();
    // suspension arms
    ctx.strokeStyle = '#2b3b49';
    ctx.lineWidth = 2;
    for (const side of [-1, 1]) {
      for (const yy of [-g.wheelbase / 2, g.wheelbase / 2]) {
        ctx.beginPath();
        ctx.moveTo(side * 0.25 * p, (yy - 0.25) * p); ctx.lineTo(side * (g.track / 2) * p, yy * p);
        ctx.moveTo(side * 0.25 * p, (yy + 0.25) * p); ctx.lineTo(side * (g.track / 2) * p, yy * p);
        ctx.stroke();
      }
    }
    // front wing
    ctx.fillStyle = c.panel;
    ctx.fillRect(-0.95 * p, -L * p, 1.9 * p, 0.32 * p);
    ctx.fillStyle = c.accent;
    ctx.fillRect(-0.95 * p, -L * p, 1.9 * p, 0.06 * p);
    ctx.fillRect(-0.98 * p, (-L + 0.02) * p, 0.06 * p, 0.38 * p);
    ctx.fillRect(0.92 * p, (-L + 0.02) * p, 0.06 * p, 0.38 * p);
    // monocoque: nose → sidepods → engine cover
    ctx.fillStyle = c.body;
    ctx.beginPath();
    ctx.moveTo(-0.09 * p, (-L + 0.25) * p);
    ctx.lineTo(0.09 * p, (-L + 0.25) * p);
    ctx.lineTo(0.28 * p, -0.9 * p);
    ctx.lineTo(0.72 * p, -0.25 * p);
    ctx.lineTo(0.66 * p, 0.9 * p);
    ctx.lineTo(0.30 * p, 1.75 * p);
    ctx.lineTo(0.22 * p, (L - 0.45) * p);
    ctx.lineTo(-0.22 * p, (L - 0.45) * p);
    ctx.lineTo(-0.30 * p, 1.75 * p);
    ctx.lineTo(-0.66 * p, 0.9 * p);
    ctx.lineTo(-0.72 * p, -0.25 * p);
    ctx.lineTo(-0.28 * p, -0.9 * p);
    ctx.closePath();
    ctx.fill();
    // livery stripes
    ctx.fillStyle = c.accent;
    ctx.beginPath();
    ctx.moveTo(-0.05 * p, (-L + 0.3) * p); ctx.lineTo(0.05 * p, (-L + 0.3) * p);
    ctx.lineTo(0.08 * p, 1.8 * p); ctx.lineTo(-0.08 * p, 1.8 * p); ctx.closePath(); ctx.fill();
    ctx.fillStyle = c.accent2;
    ctx.fillRect(0.5 * p, -0.2 * p, 0.12 * p, 0.9 * p);
    ctx.fillRect(-0.62 * p, -0.2 * p, 0.12 * p, 0.9 * p);
    // cockpit + halo
    ctx.fillStyle = '#05080b';
    ctx.beginPath(); ctx.ellipse(0, -0.25 * p, 0.24 * p, 0.5 * p, 0, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#f5c518';
    ctx.beginPath(); ctx.arc(0, -0.15 * p, 0.13 * p, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = '#7f8c99';
    ctx.lineWidth = 0.07 * p;
    ctx.beginPath(); ctx.ellipse(0, -0.25 * p, 0.27 * p, 0.45 * p, 0, Math.PI * 1.05, Math.PI * 1.95); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0, -0.7 * p); ctx.lineTo(0, -0.45 * p); ctx.stroke();
    // airbox
    ctx.fillStyle = '#1d3346';
    ctx.beginPath(); ctx.ellipse(0, 0.45 * p, 0.16 * p, 0.28 * p, 0, 0, Math.PI * 2); ctx.fill();
    // rear wing
    ctx.fillStyle = c.panel;
    ctx.fillRect(-0.55 * p, (L - 0.42) * p, 1.1 * p, 0.38 * p);
    ctx.fillStyle = c.accent;
    ctx.fillRect(-0.55 * p, (L - 0.42) * p, 1.1 * p, 0.07 * p);
    ctx.fillStyle = '#e6eef5';
    ctx.font = `800 ${0.22 * p}px ui-monospace, monospace`;
    ctx.textAlign = 'center';
    ctx.fillText('21', 0, (-L + 0.95) * p);
  }

  drawGT(g) {
    const ctx = this.ctx;
    const p = this.ppm;
    const L = g.length / 2;
    const W = g.width / 2;
    const c = this.livery();
    ctx.fillStyle = c.body;
    ctx.beginPath();
    ctx.moveTo(-W * 0.78 * p, -L * p);
    ctx.quadraticCurveTo(0, (-L - 0.15) * p, W * 0.78 * p, -L * p);
    ctx.quadraticCurveTo(W * 1.02 * p, (-L + 0.4) * p, W * p, (-g.wheelbase / 2) * p);
    ctx.lineTo(W * 0.9 * p, 0);
    ctx.lineTo(W * p, (g.wheelbase / 2) * p);
    ctx.quadraticCurveTo(W * 1.02 * p, (L - 0.3) * p, W * 0.85 * p, L * p);
    ctx.lineTo(-W * 0.85 * p, L * p);
    ctx.quadraticCurveTo(-W * 1.02 * p, (L - 0.3) * p, -W * p, (g.wheelbase / 2) * p);
    ctx.lineTo(-W * 0.9 * p, 0);
    ctx.lineTo(-W * p, (-g.wheelbase / 2) * p);
    ctx.quadraticCurveTo(-W * 1.02 * p, (-L + 0.4) * p, -W * 0.78 * p, -L * p);
    ctx.fill();
    // stripes
    ctx.fillStyle = c.accent;
    ctx.fillRect(-0.28 * p, -L * p, 0.16 * p, g.length * p);
    ctx.fillRect(0.12 * p, -L * p, 0.16 * p, g.length * p);
    // glasshouse
    ctx.fillStyle = '#0a1a26';
    ctx.beginPath();
    ctx.moveTo(-W * 0.62 * p, -0.75 * p); ctx.lineTo(W * 0.62 * p, -0.75 * p);
    ctx.lineTo(W * 0.55 * p, 0.6 * p); ctx.lineTo(-W * 0.55 * p, 0.6 * p); ctx.closePath(); ctx.fill();
    ctx.fillStyle = 'rgba(120, 200, 255, 0.25)';
    ctx.fillRect(-W * 0.58 * p, -0.72 * p, W * 1.16 * p, 0.32 * p);
    // bonnet vents
    ctx.fillStyle = '#081018';
    ctx.fillRect(-0.6 * p, (-L + 0.55) * p, 0.35 * p, 0.25 * p);
    ctx.fillRect(0.25 * p, (-L + 0.55) * p, 0.35 * p, 0.25 * p);
    // rear wing
    ctx.fillStyle = c.panel;
    ctx.fillRect(-W * 0.95 * p, (L - 0.35) * p, W * 1.9 * p, 0.28 * p);
    ctx.fillStyle = c.accent2;
    ctx.fillRect(-W * 0.95 * p, (L - 0.35) * p, W * 1.9 * p, 0.05 * p);
    ctx.fillStyle = '#e6eef5';
    ctx.font = `800 ${0.34 * p}px ui-monospace, monospace`;
    ctx.textAlign = 'center';
    ctx.fillText('43', 0, 1.25 * p);
  }

  drawRally(g) {
    const ctx = this.ctx;
    const p = this.ppm;
    const L = g.length / 2;
    const W = g.width / 2;
    const c = this.livery();
    ctx.fillStyle = '#e6eef5';
    ctx.beginPath();
    ctx.roundRect(-W * p, -L * p, W * 2 * p, g.length * p, 0.35 * p);
    ctx.fill();
    ctx.fillStyle = c.body;
    ctx.beginPath();
    ctx.roundRect(-W * 0.92 * p, (-L + 0.05) * p, W * 1.84 * p, (g.length - 0.1) * p, 0.3 * p);
    ctx.fill();
    ctx.fillStyle = c.accent;
    ctx.beginPath();
    ctx.moveTo(-W * 0.92 * p, -0.2 * p); ctx.lineTo(W * 0.92 * p, -0.9 * p);
    ctx.lineTo(W * 0.92 * p, -0.5 * p); ctx.lineTo(-W * 0.92 * p, 0.2 * p); ctx.closePath(); ctx.fill();
    ctx.fillStyle = '#0a1a26';
    ctx.fillRect(-W * 0.7 * p, -0.9 * p, W * 1.4 * p, 1.7 * p);
    ctx.fillStyle = c.panel;
    ctx.fillRect(-W * 0.55 * p, -0.55 * p, W * 1.1 * p, 1.1 * p);
    ctx.fillStyle = '#f5c518';
    ctx.fillRect(-0.18 * p, -0.35 * p, 0.36 * p, 0.12 * p);
    // light pod
    ctx.fillStyle = '#fff7cc';
    for (const xx of [-0.55, -0.2, 0.2, 0.55]) {
      ctx.beginPath(); ctx.arc(xx * p, (-L + 0.25) * p, 0.1 * p, 0, Math.PI * 2); ctx.fill();
    }
    ctx.fillStyle = c.panel;
    ctx.fillRect(-W * 0.9 * p, (L - 0.25) * p, W * 1.8 * p, 0.2 * p);
    ctx.fillStyle = '#e6eef5';
    ctx.font = `800 ${0.3 * p}px ui-monospace, monospace`;
    ctx.textAlign = 'center';
    ctx.fillText('7', 0, 1.25 * p);
  }

  drawRain() {
    if (!this.rain.length) return;
    const ctx = this.ctx;
    ctx.strokeStyle = 'rgba(190, 220, 255, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (const r of this.rain) {
      ctx.moveTo(r.x, r.y);
      ctx.lineTo(r.x + 4, r.y - r.l);
    }
    ctx.stroke();
  }

  drawVignette() {
    const ctx = this.ctx;
    const grad = ctx.createRadialGradient(this.w / 2, this.h * 0.55, this.h * 0.3, this.w / 2, this.h * 0.55, this.h * 0.95);
    grad.addColorStop(0, 'rgba(0,0,0,0)');
    grad.addColorStop(1, 'rgba(0,0,0,0.55)');
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, this.w, this.h);
    const s = this.state;
    if (s.failsafe_active || s.control_source === 'STM32 TIMEOUT') {
      ctx.strokeStyle = `rgba(255, 77, 94, ${0.5 + 0.3 * Math.sin(this.time * 8)})`;
      ctx.lineWidth = 6;
      ctx.strokeRect(3, 3, this.w - 6, this.h - 6);
    }
  }
}
