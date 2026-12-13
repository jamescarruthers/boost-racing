// Boost Racing page shell: boots the WebAssembly game, runs the frame loop,
// reads keys / gamepad / touch, and draws the DOM HUD and minimap.
import init, { App } from './pkg/boost_racing.js';
import { Sound } from './audio.js';

const $ = (id) => document.getElementById(id);
// Mirrors `hud_index` in crates/web/src/lib.rs.
const H = {
  PHASE: 0, COUNTDOWN: 1, SPEED: 2, RPM: 3, MAX_RPM: 4, GEAR: 5, THROTTLE: 6, BRAKE: 7, STEER: 8,
  LAP: 9, TOTAL_LAPS: 10, LAP_TIME: 11, LAST_LAP: 12, BEST_LAP: 13, RACE_TIME: 14, POSITION: 15,
  CAR_COUNT: 16, PROGRESS: 17, OFF_TRACK: 18, WRONG_WAY: 19, SLIP: 20, FINISHED_POSITION: 24, CAMERA: 25,
};
const CAR_STRIDE = 5;

let app = null;
let canvas = $('view');
let running = false; // the player has started
let paused = false;
let last = 0;
let hud = new Float32Array(32);
const sound = new Sound();

// ---------------------------------------------------------------- input
const keys = new Set();
const touch = new Set();
let steer = 0;
let pad = { steer: 0, gas: 0, brake: 0, hand: 0, buttons: [] };

const KEYMAP = {
  ArrowUp: 'gas', KeyW: 'gas', ArrowDown: 'brake', KeyS: 'brake',
  ArrowLeft: 'left', KeyA: 'left', ArrowRight: 'right', KeyD: 'right', Space: 'hand',
};

addEventListener('keydown', (e) => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  if (KEYMAP[e.code]) { keys.add(KEYMAP[e.code]); e.preventDefault(); }
  if (e.repeat) return;
  if (!running) { if (app && e.code !== 'Escape') begin(); return; }
  switch (e.code) {
    case 'KeyR': app.recover(); break;
    case 'Enter': case 'Backspace': restart(); e.preventDefault(); break;
    case 'KeyC': app.cycle_camera(); break;
    case 'KeyP': case 'Escape': setPaused(!paused); break;
    case 'KeyM': sound.setMuted(!sound.muted); break;
  }
});
addEventListener('keyup', (e) => { if (KEYMAP[e.code]) keys.delete(KEYMAP[e.code]); });
addEventListener('blur', () => keys.clear());

const coarse = matchMedia('(pointer: coarse)').matches || 'ontouchstart' in window;
if (coarse) {
  $('touch').hidden = false;
  $('touch-note').hidden = false;
  for (const b of document.querySelectorAll('#touch button')) {
    const k = b.dataset.k;
    const down = (e) => { e.preventDefault(); b.setPointerCapture?.(e.pointerId); touch.add(k); b.classList.add('down'); if (!running && app) begin(); };
    const up = () => { touch.delete(k); b.classList.remove('down'); };
    b.addEventListener('pointerdown', down);
    b.addEventListener('pointerup', up);
    b.addEventListener('pointercancel', up);
    b.addEventListener('lostpointercapture', up);
  }
}

function pollGamepad() {
  const pads = navigator.getGamepads ? navigator.getGamepads() : [];
  const gp = [...pads].find((p) => p && p.connected);
  const prev = pad.buttons;
  if (!gp) { pad = { steer: 0, gas: 0, brake: 0, hand: 0, buttons: [] }; return; }
  const btn = (i) => (gp.buttons[i] ? gp.buttons[i].value : 0);
  const pressed = gp.buttons.map((b) => b.pressed);
  const edge = (i) => pressed[i] && !prev[i];
  let x = gp.axes[0] || 0;
  x = Math.abs(x) < 0.08 ? 0 : Math.sign(x) * (Math.abs(x) - 0.08) / 0.92;
  pad = { steer: x, gas: btn(7), brake: btn(6), hand: btn(0), buttons: pressed };
  if (pressed.some((p, i) => p && !prev[i]) && !running && app) { begin(); return; }
  if (!running) return;
  if (edge(3)) app.recover();
  if (edge(5)) app.cycle_camera();
  if (edge(9)) setPaused(!paused);
  if (edge(8)) restart();
}

function controls(dt) {
  const k = (n) => keys.has(n) || touch.has(n);
  const target = (k('right') ? 1 : 0) - (k('left') ? 1 : 0);
  // Keys steer with a short ramp; the stick passes through.
  const rate = target === 0 || Math.sign(target) !== Math.sign(steer) ? 8 : 4;
  steer += Math.max(-rate * dt, Math.min(rate * dt, target - steer));
  const s = Math.abs(pad.steer) > Math.abs(steer) ? pad.steer : steer;
  const gas = Math.max(k('gas') ? 1 : 0, pad.gas);
  const brake = Math.max(k('brake') ? 1 : 0, pad.brake);
  const hand = Math.max(k('hand') ? 1 : 0, pad.hand);
  return [gas, brake, hand, s];
}

// ---------------------------------------------------------------- flow
function begin() {
  running = true;
  sound.unlock();
  $('overlay').hidden = true;
  $('hud').hidden = false;
  last = performance.now();
}

function setPaused(p) {
  if (!running || p === paused) return;
  paused = p;
  sound.suspend(p);
  $('overlay').hidden = !p;
  $('ov-sub').textContent = p ? 'Paused — press P or Esc to carry on' : 'Silverstone · F40 · 3 laps against the field';
  $('go').textContent = 'Resume';
  last = performance.now();
}

function restart() {
  app.restart();
  $('finish').hidden = true;
  finishShown = false;
  lightsDone = false;
  countdownStart = 0;
}

document.addEventListener('visibilitychange', () => { if (document.hidden) setPaused(true); });
$('go').addEventListener('click', () => { if (!running) begin(); else setPaused(false); });
$('again').addEventListener('click', () => restart());

// ---------------------------------------------------------------- HUD
const fmt = (t) => {
  if (!(t >= 0)) return '–';
  const m = Math.floor(t / 60);
  const s = t - m * 60;
  return `${m}:${s.toFixed(3).padStart(6, '0')}`;
};
const ordinal = (n) => n + (['th', 'st', 'nd', 'rd'][(n % 100 - 20) % 10] || ['th', 'st', 'nd', 'rd'][n % 100] || 'th');
const text = (() => { const cache = new Map(); return (id, v) => { if (cache.get(id) !== v) { cache.set(id, v); $(id).textContent = v; } }; })();

let countdownStart = 0;
let lightsDone = false;
let goUntil = 0;
let finishShown = false;

function updateHud(now) {
  text('speed', Math.round(Math.abs(hud[H.SPEED])));
  const g = Math.round(hud[H.GEAR]);
  text('gear', g < 0 ? 'R' : g === 0 ? 'N' : String(g));
  const frac = hud[H.MAX_RPM] > 0 ? Math.min(1, hud[H.RPM] / hud[H.MAX_RPM]) : 0;
  $('rpm').style.width = `${(frac * 100).toFixed(1)}%`;
  $('rpm').parentElement.classList.toggle('limit', frac > 0.88);
  text('pos', Math.max(1, hud[H.POSITION]));
  text('cars', Math.max(1, hud[H.CAR_COUNT]));
  text('lap', Math.min(hud[H.LAP], hud[H.TOTAL_LAPS]) || 1);
  text('laps', hud[H.TOTAL_LAPS]);
  text('t-lap', fmt(hud[H.LAP_TIME]));
  text('t-last', fmt(hud[H.LAST_LAP]));
  text('t-best', fmt(hud[H.BEST_LAP]));

  // Start lights: on one by one through the countdown, all out at the start.
  const phase = hud[H.PHASE];
  const lights = $('lights');
  if (phase === 0) {
    const c = hud[H.COUNTDOWN];
    if (c > countdownStart) countdownStart = c;
    const on = Math.max(0, Math.min(5, Math.floor(((countdownStart - c) / Math.max(0.1, countdownStart - 0.5)) * 5 + 1)));
    lights.hidden = false;
    lights.classList.remove('go');
    lights.querySelectorAll('i').forEach((el, i) => el.classList.toggle('on', i < on));
    lightsDone = false;
  } else if (!lightsDone) {
    lightsDone = true;
    goUntil = now + 1200;
    lights.querySelectorAll('i').forEach((el) => el.classList.remove('on'));
    lights.classList.add('go');
  } else if (now > goUntil) {
    lights.hidden = true;
  }

  const hint = $('hint');
  if (phase === 1 && hud[H.WRONG_WAY] > 0.5) { text('hint', 'WRONG WAY'); hint.className = ''; }
  else if (phase === 1 && hud[H.OFF_TRACK] > 0.5) { text('hint', 'Off track — R to recover'); hint.className = 'soft'; }
  else text('hint', '');

  if (phase === 2 && !finishShown) {
    finishShown = true;
    const p = hud[H.FINISHED_POSITION] || hud[H.POSITION];
    text('f-pos', ordinal(Math.round(p)));
    text('f-time', fmt(hud[H.RACE_TIME]));
    text('f-best', fmt(hud[H.BEST_LAP]));
    $('finish').hidden = false;
  }
}

// ---------------------------------------------------------------- minimap
const map = $('map');
const mctx = map.getContext('2d');
let mapBase = null;
let mapXf = null;

function buildMap() {
  const pts = app.track_outline();
  const dpr = Math.min(devicePixelRatio || 1, 2);
  const size = map.clientWidth || 200;
  map.width = map.height = Math.round(size * dpr);
  if (pts.length < 4) { mapBase = null; return; }
  let x0 = Infinity, z0 = Infinity, x1 = -Infinity, z1 = -Infinity;
  for (let i = 0; i < pts.length; i += 2) {
    x0 = Math.min(x0, pts[i]); x1 = Math.max(x1, pts[i]);
    z0 = Math.min(z0, pts[i + 1]); z1 = Math.max(z1, pts[i + 1]);
  }
  const pad = 12 * dpr;
  const s = (map.width - 2 * pad) / Math.max(x1 - x0, z1 - z0, 1);
  const ox = pad + ((map.width - 2 * pad) - (x1 - x0) * s) / 2;
  const oy = pad + ((map.height - 2 * pad) - (z1 - z0) * s) / 2;
  // x right, z up: a right turn on the road is a right turn on the map.
  mapXf = { tx: (x) => ox + (x - x0) * s, ty: (z) => oy + (z1 - z) * s, dpr };
  mapBase = document.createElement('canvas');
  mapBase.width = map.width; mapBase.height = map.height;
  const c = mapBase.getContext('2d');
  c.lineJoin = c.lineCap = 'round';
  const path = () => {
    c.beginPath();
    for (let i = 0; i < pts.length; i += 2) c[i ? 'lineTo' : 'moveTo'](mapXf.tx(pts[i]), mapXf.ty(pts[i + 1]));
    c.closePath();
  };
  path(); c.strokeStyle = 'rgba(0,0,0,0.6)'; c.lineWidth = 7 * dpr; c.stroke();
  path(); c.strokeStyle = '#d7dde4'; c.lineWidth = 3.5 * dpr; c.stroke();
  // Start/finish.
  c.fillStyle = '#fff';
  c.fillRect(mapXf.tx(pts[0]) - 3 * dpr, mapXf.ty(pts[1]) - 3 * dpr, 6 * dpr, 6 * dpr);
}

function drawMap() {
  mctx.clearRect(0, 0, map.width, map.height);
  if (!mapBase) return;
  mctx.drawImage(mapBase, 0, 0);
  const cars = app.cars();
  const d = mapXf.dpr;
  let player = -1;
  for (let i = 0; i < cars.length; i += CAR_STRIDE) {
    if (cars[i + 3] % 2 >= 1) { player = i; continue; }
    mctx.fillStyle = '#ffb020';
    mctx.beginPath();
    mctx.arc(mapXf.tx(cars[i]), mapXf.ty(cars[i + 1]), 3.5 * d, 0, Math.PI * 2);
    mctx.fill();
  }
  if (player >= 0) {
    const x = mapXf.tx(cars[player]), y = mapXf.ty(cars[player + 1]);
    mctx.fillStyle = '#ff3b30';
    mctx.strokeStyle = '#fff';
    mctx.lineWidth = 2 * d;
    mctx.beginPath();
    mctx.arc(x, y, 5.5 * d, 0, Math.PI * 2);
    mctx.fill();
    mctx.stroke();
  }
}

// ---------------------------------------------------------------- loop
function resize() {
  if (!app) return;
  const dpr = Math.min(devicePixelRatio || 1, 2);
  const w = canvas.clientWidth, h = canvas.clientHeight;
  canvas.width = Math.max(1, Math.round(w * dpr));
  canvas.height = Math.max(1, Math.round(h * dpr));
  app.resize(w, h, dpr);
  buildMap();
  if (!running || paused) app.frame(0);
}
addEventListener('resize', resize);

function loop(now) {
  requestAnimationFrame(loop);
  pollGamepad();
  if (!running || paused) {
    if (!running) app.frame(0);
    last = now;
    return;
  }
  const dt = Math.min(0.1, Math.max(0, (now - last) / 1000));
  last = now;
  const [gas, brake, hand, st] = controls(dt);
  app.set_input(gas, brake, hand, st);
  app.frame(dt);
  hud = app.hud();
  updateHud(now);
  drawMap();
  const slip = Math.max(hud[H.SLIP], hud[H.SLIP + 1], hud[H.SLIP + 2], hud[H.SLIP + 3]);
  sound.update(hud[H.RPM], hud[H.THROTTLE], slip, Math.abs(hud[H.SPEED]) / 3.6);
}

function fail(e) {
  console.error(e);
  $('overlay').hidden = true;
  $('error').hidden = false;
  $('error').textContent = `Boost Racing could not start.\n\n${e && e.message ? e.message : e}\n\nIt needs a browser with WebGPU or WebGL2.`;
}

async function boot() {
  await init();
  const size = () => {
    const dpr = Math.min(devicePixelRatio || 1, 2);
    canvas.width = Math.max(1, Math.round(canvas.clientWidth * dpr));
    canvas.height = Math.max(1, Math.round(canvas.clientHeight * dpr));
  };
  size();
  try {
    app = await App.start(canvas, true);
  } catch (e) {
    // A canvas that got a WebGPU context cannot get a WebGL one: use a fresh one.
    console.warn('WebGPU unavailable, using WebGL2:', e);
    const fresh = canvas.cloneNode(false);
    canvas.replaceWith(fresh);
    canvas = fresh;
    size();
    app = await App.start(canvas, false);
  }
  window.boost = app; // for debugging from the console
  const backend = app.backend();
  $('backend').textContent = `Renderer: ${/gpu/i.test(backend) ? 'WebGPU' : 'WebGL2'}${app.msaa() > 1 ? ` · ${app.msaa()}× MSAA` : ''}`;
  $('laps').textContent = app.hud()[H.TOTAL_LAPS];
  resize();
  $('go').disabled = false;
  $('go').textContent = coarse ? 'Tap to race' : 'Press any key to race';
  requestAnimationFrame((t) => { last = t; loop(t); });
}

boot().catch(fail);
