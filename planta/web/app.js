import { Stage } from './stage.js';
import { BusLane } from './bus.js';
import { StripChart, drawDeadline } from './charts.js';

const $ = (id) => document.getElementById(id);
const fmt = (v, d = 0) => (Number.isFinite(v) ? v.toFixed(d) : '—');

const stage = new Stage($('stage-canvas'));
const bus = new BusLane($('bus-canvas'));
const controlChart = new StripChart($('chart-control'), {
  min: 0, max: 100, unit: '%',
  bands: [{ from: 8, to: 12, color: 'rgba(251, 191, 36, 0.14)' }],
  series: [
    { key: 'torque', color: '#a3e635', width: 1.6 },
    { key: 'slip', color: '#ff4d5e', width: 2 },
  ],
});
const speedChart = new StripChart($('chart-speed'), {
  min: 0, max: 100, autoMax: true, unit: 'km/h',
  series: [
    { key: 'wheel', color: '#ff4d5e', width: 1.4 },
    { key: 'speed', color: '#22d3ee', width: 2 },
  ],
});

let state = null;
const history = [];
let lastElapsed = -1;

// ------------------------------------------------------------------ backend
async function command(payload) {
  try {
    const response = await fetch('/api/control', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
    if (response.ok) onState(await response.json());
  } catch {
    setLink(false);
  }
}

let pending = {};
let pendingTimer = null;
function commandThrottled(payload) {
  Object.assign(pending, payload);
  if (pendingTimer) return;
  pendingTimer = setTimeout(() => {
    const body = pending;
    pending = {};
    pendingTimer = null;
    void command(body);
  }, 40);
}

function setLink(ok) {
  const pill = $('pill-link');
  pill.className = `pill ${ok ? 'ok' : 'bad'}`;
  pill.querySelector('b').textContent = ok ? 'PLANTA 100 Hz' : 'BACKEND OFFLINE';
}

async function seedHistory() {
  try {
    const response = await fetch('/api/state');
    const snapshot = await response.json();
    history.length = 0;
    for (const point of snapshot.history || []) {
      history.push({ t: point.time, slip: point.slip, torque: point.torque, speed: point.speed, wheel: point.wheel });
    }
    onState(snapshot);
  } catch {
    setLink(false);
  }
}

function connect() {
  void seedHistory();
  const source = new EventSource('/api/stream');
  source.onmessage = (event) => {
    setLink(true);
    onState(JSON.parse(event.data));
  };
  source.onerror = () => {
    setLink(false);
    source.close();
    setTimeout(connect, 1000);
  };
}

// ------------------------------------------------------------------- state
function onState(next) {
  state = next;
  stage.setState(next);
  bus.setState(next);
  if (next.elapsed_s < lastElapsed) history.length = 0;
  if (next.elapsed_s !== lastElapsed) {
    const rl = next.wheels[2];
    const driven = next.wheels.filter((w) => w.driven);
    history.push({
      t: next.elapsed_s,
      slip: Math.max(...driven.map((w) => w.slip_pct)),
      torque: next.torque_limit_pct,
      speed: next.vehicle_speed_kph,
      wheel: rl.driven ? rl.speed_kph : Math.max(...driven.map((w) => w.speed_kph)),
    });
    while (history.length && history[0].t < next.elapsed_s - 16) history.shift();
    lastElapsed = next.elapsed_s;
  }
  renderPanels(next);
}

function sessionTime(seconds) {
  const m = Math.floor(seconds / 60);
  return `${String(m).padStart(2, '0')}:${(seconds - m * 60).toFixed(3).padStart(6, '0')}`;
}

// extra: airbag (0x87 / 0x88)
const BAGS = { 1: 'motorista', 2: 'passageiro', 4: 'lateral esq', 8: 'lateral dir', 16: 'cinto' };
const HIT = { 1: 'frontal', 2: 'traseira', 4: 'lateral esq', 8: 'lateral dir' };
const bits = (mask, names) => Object.entries(names).filter(([b]) => mask & b).map(([, n]) => n).join(' + ') || '—';
const SENSOR = { ok: 'GY-521 ok', absent: 'GY-521 ausente', no_int: 'GY-521 sem INT (PC6)', virtual: 'ECU virtual' };
let gPeak = 0;

function renderCrash(s, c) {
  $('rearm').disabled = !c.deployed;
  if (c.sensor === undefined) return;
  const sensor = $('crash-sensor');
  sensor.textContent = `extra · ${SENSOR[c.sensor] ?? c.sensor}`;
  sensor.style.color = c.sensor === 'absent' || c.sensor === 'no_int' ? 'var(--amber)' : '';
  $('airbags').innerHTML = Object.entries(BAGS).map(([b, name]) =>
    `<div class="airbag ${c.deployed_mask & b ? 'on' : ''}"><i></i>${name}</div>`).join('');
  const state = $('crash-state');
  state.textContent = c.deployed ? 'DISPARADO' : c.armed ? 'ARMADO' : 'DESARMADO';
  state.style.color = c.deployed ? 'var(--red)' : c.armed ? 'var(--lime)' : 'var(--muted)';
  $('crash-peak').textContent = `${fmt(c.event_peak_g, 1)} g`;
  $('crash-dv').textContent = `${fmt(c.event_dv_mps[0], 2)} / ${fmt(c.event_dv_mps[1], 2)}`;
  $('crash-lat').textContent = c.deployed ? `${c.event_ms} ms / ${c.deploy_latency_us} µs` : '—';
  $('crash-rej').textContent = `${c.rejected_events} leves · ${c.unarmed_events} desarm.`;
  $('crash-i2c').textContent = c.i2c_errors;
  gPeak = Math.max(c.window_peak_g, gPeak * 0.93);
  drawG($('g-canvas'), c, gPeak);
}

// Top view, car nose up: the dot is the accelerometer reading (X up, Y left).
function drawG(canvas, c, peak) {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const size = canvas.clientWidth || 110;
  if (canvas.width !== Math.round(size * dpr)) canvas.width = canvas.height = Math.round(size * dpr);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, size, size);
  const mid = size / 2;
  // square-root scale so 1 g tilt and 16 g hits are both readable
  const radius = (g) => Math.sqrt(Math.min(16, g) / 16) * (mid - 4);
  ctx.lineWidth = 1;
  for (const g of [1, 3, 8, 16]) {
    ctx.strokeStyle = g === 3 ? 'rgba(251, 191, 36, 0.6)' : 'rgba(148, 178, 204, 0.2)';
    ctx.beginPath(); ctx.arc(mid, mid, radius(g), 0, Math.PI * 2); ctx.stroke();
  }
  ctx.strokeStyle = 'rgba(148, 178, 204, 0.15)';
  ctx.beginPath(); ctx.moveTo(mid, 4); ctx.lineTo(mid, size - 4); ctx.moveTo(4, mid); ctx.lineTo(size - 4, mid); ctx.stroke();
  if (peak > 0.3) {
    ctx.strokeStyle = peak >= 3 ? 'rgba(255, 77, 94, 0.9)' : 'rgba(34, 211, 238, 0.6)';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(mid, mid, radius(peak), 0, Math.PI * 2); ctx.stroke();
  }
  const [ax, ay] = c.accel_g;
  const g = Math.hypot(ax, ay);
  const r = radius(g);
  const x = mid - (g ? (ay / g) * r : 0);
  const y = mid - (g ? (ax / g) * r : 0);
  ctx.fillStyle = g >= 3 ? '#ff4d5e' : '#22d3ee';
  ctx.beginPath(); ctx.arc(x, y, 4, 0, Math.PI * 2); ctx.fill();
}

let builtLists = '';
function buildLists(s) {
  const signature = `${s.scenario.key}|${s.profile.key}`;
  if (builtLists === signature) return;
  builtLists = signature;
  const muText = { wet_exit: 'μ 0,6 · chuva', launch: 'μ 1,0 · seco', split_mu: 'μ 0,9 | 0,3', ice_patch: 'gelo periódico' };
  $('scenarios').innerHTML = s.available_scenarios.map((sc) => `
    <button class="chip ${sc.key === s.scenario.key ? 'active' : ''}" data-scenario="${sc.key}">
      ${sc.name}<small>${muText[sc.key] ?? ''}</small></button>`).join('');
  $('profiles').innerHTML = s.available_profiles.map((p, i) => `
    <button class="profile ${p.key === s.profile.key ? 'active' : ''}" data-profile="${p.key}">
      <em>${String(i + 1).padStart(2, '0')}</em>
      <span><b>${p.name}</b><small>${p.drivetrain} · ${p.mass_kg.toLocaleString('pt-BR')} kg · ${p.max_power_kw.toFixed(0)} kW</small></span>
    </button>`).join('');
}

const dragging = new Set();
function syncSlider(id, outId, value, text) {
  const input = $(id);
  if (!dragging.has(id) && document.activeElement !== input) input.value = value;
  $(outId).textContent = text;
}

function renderPanels(s) {
  buildLists(s);
  $('session-time').textContent = sessionTime(s.elapsed_s);

  const can = $('pill-can');
  if (s.connected.can) {
    const timeout = s.control_source === 'STM32 TIMEOUT';
    can.className = `pill ${timeout ? 'bad' : 'ok'}`;
    can.querySelector('b').textContent = timeout ? `${s.can_interface} · ECU MUDA` : `${s.can_interface} · STM32`;
  } else {
    can.className = 'pill virtual';
    can.querySelector('b').textContent = 'ECU VIRTUAL';
  }
  const hil = $('pill-hil');
  hil.className = `pill ${s.connected.hil ? 'ok' : ''}`;
  hil.querySelector('b').textContent = s.connected.hil ? `VCP ${s.hil_stats.rx_frames} rx` : 'VCP —';

  syncSlider('in-throttle', 'out-throttle', s.throttle_pct, `${fmt(s.throttle_pct)}%`);
  syncSlider('in-brake', 'out-brake', s.brake_pct, `${fmt(s.brake_pct)}%`);
  syncSlider('in-steer', 'out-steer', s.steering_deg, `${s.steering_deg >= 0 ? '+' : ''}${fmt(s.steering_deg, 1)}°`);

  $('autopilot').classList.toggle('on', !!s.autopilot);

  // HUD
  $('hud-speed').textContent = fmt(s.vehicle_speed_kph);
  $('hud-lap').textContent = `VOLTA ${s.lap} · ${fmt(s.lap_position_m / 1000, 2)}/${fmt(s.lap_length_m / 1000, 1)} km`;
  $('lap-progress').style.width = `${(100 * s.lap_position_m) / s.lap_length_m}%`;
  $('hud-gear').textContent = `G${s.gear}`;
  $('hud-rpm').textContent = `${Math.round(s.engine_rpm).toLocaleString('pt-BR')} rpm`;
  $('hud-torque').textContent = `${fmt(s.actual_torque_pct)}%`;
  $('bar-demand').style.width = `${s.throttle_pct}%`;
  $('bar-actual').style.width = `${s.actual_torque_pct}%`;
  $('bar-cap').style.left = `calc(${Math.min(100, s.torque_limit_pct)}% - 1px)`;
  const driven = s.wheels.filter((w) => w.driven);
  const slip = Math.max(...driven.map((w) => w.slip_pct));
  $('hud-slip').textContent = `${fmt(slip, 1)}%`;
  $('slip-fill').style.width = `${Math.min(100, (slip / 30) * 100)}%`;

  const crash = s.crash || {};
  renderCrash(s, crash);
  const banner = $('banner');
  let text = '';
  let cls = '';
  if (crash.deployed) text = `COLISÃO ${bits(crash.directions, HIT).toUpperCase()} · AIRBAG ${bits(crash.deployed_mask, BAGS).toUpperCase()}`;
  else if (s.control_source === 'STM32 TIMEOUT') text = 'ECU SEM RESPOSTA · TORQUE SEM LIMITE';
  else if (s.tyre_overheat) text = 'FALHA FÍSICA · PNEU > 140 °C';
  else if (s.control_active) { text = `CONTROLE DE TRAÇÃO · CORTE ${fmt(Math.max(0, s.throttle_pct - s.actual_torque_pct))}%`; cls = 'tc'; }
  $('road-tag').hidden = !!crash.deployed;
  banner.hidden = !text;
  banner.textContent = text;
  banner.className = `banner ${cls}`;
  const muL = Math.min(s.wheels[0].friction, s.wheels[2].friction);
  const muR = Math.min(s.wheels[1].friction, s.wheels[3].friction);
  $('road-tag').textContent = `μ esq ${fmt(muL, 2)} · dir ${fmt(muR, 2)} · ${s.scenario.name}`;

  // TSC1 deadline monitor
  const t = s.tsc1;
  $('tsc-rx').textContent = t.received.toLocaleString('pt-BR');
  $('tsc-late').textContent = t.late;
  $('tsc-late').style.color = t.late ? 'var(--amber)' : '';
  $('tsc-timeout').textContent = t.timeouts;
  $('tsc-timeout').style.color = t.timeouts ? 'var(--red)' : '';
  $('tsc-max').textContent = t.max_interval_ms ? `${fmt(t.max_interval_ms, 1)} ms` : '—';

  // ECU timing (HIL message 0x83) and diagnostics (0x82)
  const timing = s.ecu_timing || {};
  const diag = s.ecu_diagnostics || {};
  const stacks = diag.stack_high_water || [];
  const runtime = s.ecu_runtime || {};
  const cpu = runtime.task_cpu_pct || {};
  $('cpu-load').textContent = runtime.cpu_load_pct !== undefined ? `${fmt(runtime.cpu_load_pct, 1)}%` : '—';
  if (timing.tasks) {
    $('timing-src').textContent = 'medido na NUCLEO (DWT/TIM2)';
    const exec = (s.ecu_exec || {}).tasks || [];
    $('task-rows').innerHTML = timing.tasks.map((task, i) => `
      <tr><td>${task.name}</td><td>${exec[i] ? fmt(exec[i].exec_max_us, 1) : '—'}</td>
      <td>${exec[i] ? exec[i].response_max_us : task.wcet_us}</td><td>${task.jitter_us}</td>
      <td>${cpu[task.name] !== undefined ? fmt(cpu[task.name], 1) : '—'}</td>
      <td class="${stacks[i] !== undefined && stacks[i] < 40 ? 'warn' : ''}">${stacks[i] ?? '—'}</td></tr>`).join('');
    const ct = s.ecu_crash_task || {};
    if (ct.name) {
      $('task-rows').innerHTML += `<tr><td>${ct.name}</td><td>${fmt(ct.exec_max_us, 1)}</td><td>${ct.response_max_us}</td>
        <td>—</td><td>${fmt(ct.cpu_pct, 1)}</td><td class="${ct.stack_high_water < 40 ? 'warn' : ''}">${ct.stack_high_water}</td></tr>`;
    }
    $('e2e-max').textContent = `${timing.e2e_latency_us_max} µs`;
    $('deadline-miss').textContent = timing.control_deadline_misses;
    $('bus-ec').textContent = `${timing.can_tec} / ${timing.can_rec}`;
    $('bus-state').textContent = timing.can_bus_off ? 'BUS-OFF' : timing.can_error_passive ? 'PASSIVE' : 'ACTIVE';
  } else if (!s.connected.hil) {
    $('task-rows').innerHTML = '<tr><td colspan="6" style="color:var(--faint);text-align:left">Conecte a VCP (--serial-port) para ver WCET, jitter e pilhas.</td></tr>';
  }
  $('heap-min').textContent = diag.minimum_free_heap_bytes !== undefined ? `${diag.minimum_free_heap_bytes} B` : '—';
  $('btn-lat').textContent = diag.button_latency_us_max ? `${diag.button_latency_us_max} µs` : '—';
  $('bus-load').textContent = `${fmt(s.can_stats.bus_load_pct, 1)}%`;
  $('bus-loss').textContent = s.can_stats.loss;

  $('frames').innerHTML = s.frames.slice(0, 6).map((f) => `
    <div class="frame ${f.direction === 'TX' ? 'tx' : ''}"><span class="dir">${f.direction === 'TX' ? '◀' : '▶'}</span>
    <b>${f.name}</b><span>${f.identifier}</span><span>${f.data}</span></div>`).join('');

  $('alerts').innerHTML = s.alerts.slice(0, 5).map((a) => `
    <div class="alert ${a.severity}"><time>${a.timestamp.toFixed(1)} s</time><b>${a.title}</b><p>${a.detail}</p></div>`).join('');

  // tyres
  $('tyres').innerHTML = s.wheels.map((w) => {
    const pct = Math.min(100, Math.max(0, ((w.temperature_c - 25) / (180 - 25)) * 100));
    const color = w.temperature_c > 140 ? 'var(--red)' : w.temperature_c > 110 ? 'var(--amber)' : w.temperature_c > 80 ? 'var(--lime)' : 'var(--cyan)';
    return `<div class="tyre ${w.overheated ? 'hot' : ''}"><header><span>${w.code}${w.driven ? ' · motriz' : ''}</span><span>μ ${fmt(w.friction, 2)}</span></header>
      <b style="color:${color}">${fmt(w.temperature_c)}°</b> <small>slip ${fmt(w.slip_pct, 1)}%</small>
      <div class="bar"><i style="width:${pct}%;background:${color}"></i></div></div>`;
  }).join('');
}

// ------------------------------------------------------------------- input
document.addEventListener('click', (event) => {
  const target = event.target.closest('[data-action],[data-crash],[data-scenario],[data-profile],[data-autopilot]');
  if (!target) return;
  if (target.hasAttribute('data-autopilot')) {
    void command({ autopilot: !(state && state.autopilot) });
  } else if (target.dataset.crash) {
    void command({ action: 'crash', kind: target.dataset.crash });
  } else if (target.dataset.action) {
    void command({ action: target.dataset.action, duration_s: 2.0 });
    if (target.dataset.action === 'inject_slip') flashEvent();
  } else if (target.dataset.scenario) {
    void command({ scenario: target.dataset.scenario });
  } else if (target.dataset.profile) {
    void command({ profile: target.dataset.profile });
  }
});

function flashEvent() {
  const button = document.querySelector('.btn-event');
  button.classList.remove('armed');
  void button.offsetWidth;
  button.classList.add('armed');
}

for (const [id, key] of [['in-throttle', 'throttle_pct'], ['in-brake', 'brake_pct'], ['in-steer', 'steering_deg']]) {
  const input = $(id);
  input.addEventListener('pointerdown', () => dragging.add(id));
  input.addEventListener('pointerup', () => dragging.delete(id));
  input.addEventListener('input', () => commandThrottled({ [key]: Number(input.value) }));
}

const keys = new Set();
window.addEventListener('keydown', (event) => {
  if (event.target instanceof HTMLInputElement && event.target.type !== 'range') return;
  if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', ' '].includes(event.key)) {
    event.preventDefault();
    if (event.key === ' ' && !event.repeat) {
      void command({ action: 'inject_slip', duration_s: 2.0 });
      flashEvent();
    }
    keys.add(event.key);
  }
});
window.addEventListener('keyup', (event) => {
  keys.delete(event.key);
  if (event.key === 'ArrowDown') commandThrottled({ brake_pct: 0 });
});

function applyKeys(dt) {
  if (!state || !keys.size) {
    if (state && Math.abs(state.steering_deg) > 0.2 && !dragging.has('in-steer') && keyboardSteered) {
      const next = state.steering_deg * Math.max(0, 1 - dt * 6);
      commandThrottled({ steering_deg: Math.abs(next) < 0.3 ? 0 : next });
      if (Math.abs(next) < 0.3) keyboardSteered = false;
    }
    return;
  }
  const payload = {};
  if (keys.has('ArrowUp')) payload.throttle_pct = Math.min(100, state.throttle_pct + 70 * dt);
  if (keys.has('ArrowDown')) { payload.brake_pct = 100; payload.throttle_pct = Math.max(0, state.throttle_pct - 120 * dt); }
  if (keys.has('ArrowLeft')) { payload.steering_deg = Math.max(-30, state.steering_deg - 40 * dt); keyboardSteered = true; }
  if (keys.has('ArrowRight')) { payload.steering_deg = Math.min(30, state.steering_deg + 40 * dt); keyboardSteered = true; }
  if (Object.keys(payload).length) commandThrottled(payload);
}
let keyboardSteered = false;

// -------------------------------------------------------------------- loop
let last = performance.now();
let chartClock = 1;
function frame(now) {
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;
  applyKeys(dt);
  stage.update(dt);
  stage.draw();
  bus.draw();
  chartClock += dt;
  if (chartClock > 0.1 && state) {
    chartClock = 0;
    controlChart.draw(history);
    speedChart.draw(history);
    drawDeadline($('deadline-canvas'), state.tsc1.intervals_ms);
  }
  requestAnimationFrame(frame);
}

setLink(false);
connect();
requestAnimationFrame(frame);
