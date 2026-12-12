// Draw a plan: walls are painted on a grid, blocks are numbered at once, and a worker
// recomputes all shortest paths and the centralities.

import { Grid, DIM, FULL_CODE, SYMMETRIES } from './engine.js';
import { loadLddb, fontsReady, COLORS, heatCss, drawTile, hatchPattern, setCellText, sizeCanvas, el, FONT_MONO, formatDist } from './ui.js';

const LAYERS = [
  { id: 'tiles', title: 'Blocks', sub: 'the number of every 3×3 block',
    note: 'Each 3×3 block is one number: its nine cells read as bits, a wall is 1. Hatched blocks are disconnected: some of their cells cannot reach each other inside the block.' },
  { id: 'closeness', title: 'Closeness', sub: 'the same for both solvers', gamma: 1, range: true,
    note: 'Closeness needs distances only, so the blocked and the classical Dijkstra give exactly the same map.' },
  { id: 'bcBlocked', title: 'Betweenness', sub: 'blocked 3×3 paths', gamma: 0.5,
    note: 'Every pair of cells adds one path: the one the blocked solver stored. These paths are built block by block, so the tracks are more spread.' },
  { id: 'bcClassic', title: 'Betweenness', sub: 'Classical Dijkstra paths', gamma: 0.5,
    note: 'The same count over the paths that the classical Dijkstra stored.' },
  { id: 'bcBrandes', title: 'Betweenness', sub: 'by Brandes, over all equal paths', gamma: 0.5,
    note: 'Every pair shares 1 among all its equal shortest paths (Brandes 2001). The shares are counted from the distances.' },
  { id: 'bcRange', title: 'Betweenness', sub: 'ranges of all shortest paths', gamma: 0.7,
    note: 'Every pair adds all cells that lie on any of its shortest paths (Figure 7e of the paper).' },
  { id: 'bcAny', title: 'Betweenness', sub: 'any-angle paths, rasterised', gamma: 0.5,
    note: 'Every pair adds the cells of its any-angle shortest path, drawn into the grid with Bresenham’s line (Figure 7a of the paper).' },
  { id: 'bcFw', title: 'Betweenness', sub: 'Floyd–Warshall paths', gamma: 0.5,
    note: 'The same count over the paths of the Floyd–Warshall algorithm. Its distances are the same again, and its paths are its own. It takes a few seconds, and it is left out on the largest plan.' },
];

const $ = (id) => document.getElementById(id);
const board = $('board');

let W = 48, H = 30;
let cells, grid, lddb, buffers;
let view = 'tiles';
let cellPx = 20;
let A = 0, B = 0;                 // grid ids of the two marks
let showPaths = true;
let focusPath = null;             // the path whose name in the legend is under the pointer

let worker = null, busy = false, solveId = 0, solveTimer = 0;
let sentInnerIds = null;          // free cells of the grid that was sent, in matrix order
const layerStore = {};            // layer id -> { values, innerIds, id }
let timing = {};
let paths = null;

const flashes = new Map();        // block -> time of its last change
let hoverTile = -1;
let frame = 0;

// ---- plans ---------------------------------------------------------------------------------

function wall(x0, y0, x1, y1) {
  for (let y = Math.max(0, y0); y <= Math.min(H - 1, y1); y++) {
    for (let x = Math.max(0, x0); x <= Math.min(W - 1, x1); x++) cells[y * W + x] = 1;
  }
}

function outline() {
  wall(0, 0, W - 1, 0); wall(0, H - 1, W - 1, H - 1); wall(0, 0, 0, H - 1); wall(W - 1, 0, W - 1, H - 1);
}

const PLANS = {
  empty() { outline(); },

  rooms() {
    outline();
    const fx = (f) => Math.round(f * (W - 1)), fy = (f) => Math.round(f * (H - 1));
    const y = fy(0.6);
    // the wall between the rooms and the hall, with three doors
    wall(0, y, fx(0.12), y); wall(fx(0.19), y, fx(0.47), y); wall(fx(0.54), y, fx(0.8), y); wall(fx(0.87), y, W - 1, y);
    wall(fx(0.33), y, fx(0.33), H - 1);
    wall(fx(0.66), y, fx(0.66), H - 1);
    // furniture in the hall
    wall(fx(0.26), fy(0.14), fx(0.26), fy(0.42));
    wall(fx(0.5), fy(0.26), fx(0.74), fy(0.26));
    wall(fx(0.74), fy(0.26), fx(0.74), fy(0.4));
    // and in a room
    wall(fx(0.42), fy(0.78), fx(0.56), fy(0.78));
  },

  columns() {
    outline();
    for (let y = 5; y < H - 5; y += 7) {
      for (let x = 6; x < W - 6; x += 8) wall(x, y, x + 1, y + 1);
    }
  },

  maze() {
    outline();
    let bottom = true;
    for (let x = 5; x < W - 4; x += 5) {
      if (bottom) wall(x, 0, x, H - 6); else wall(x, 5, x, H - 1);
      bottom = !bottom;
    }
  },
};

function nearestFree(x, y) {
  let best = -1, bestDist = Infinity;
  for (let i = 0; i < cells.length; i++) {
    if (cells[i]) continue;
    const d = (i % W - x) ** 2 + (((i / W) | 0) - y) ** 2;
    if (d < bestDist) { bestDist = d; best = i; }
  }
  return best;
}

function loadPlan(name) {
  cells = new Uint8Array(W * H);
  PLANS[name]();
  grid = new Grid(W, H, cells);
  A = nearestFree(3, 3);
  B = nearestFree(W - 4, H - 4);
  for (const key of Object.keys(layerStore)) delete layerStore[key];
  paths = null;
  timing = {};
  flashes.clear();
  layout();
  updateFacts();
  updateTiming();
  scheduleSolve(0);
}

// ---- worker --------------------------------------------------------------------------------

function spawnWorker() {
  if (worker) worker.terminate();
  worker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
  worker.onmessage = onWorkerMessage;
  worker.postMessage({ type: 'init', buffers });
  busy = false;
}

function scheduleSolve(delay = 70) {
  clearTimeout(solveTimer);
  solveTimer = setTimeout(startSolve, delay);
}

function startSolve() {
  if (busy || !worker) spawnWorker();   // a running solve is for an older plan: drop it
  solveId++;
  const innerIds = [];
  for (let i = 0; i < cells.length; i++) if (!cells[i]) innerIds.push(i);
  sentInnerIds = Int32Array.from(innerIds);
  busy = true;
  timing.measuring = true;   // the old times stay on the page, dimmed, until the new ones are measured
  updateTiming();
  worker.postMessage({ type: 'solve', id: solveId, w: W, h: H, cells: cells.slice(), a: A, b: B });
  markThumbs();
}

function requestPaths() {
  if (!worker || !sentInnerIds) return;
  if (cells[A] || cells[B]) return;
  worker.postMessage({ type: 'paths', id: solveId, a: A, b: B });
}

function storeLayer(name, values, id) {
  layerStore[name] = { values, innerIds: sentInnerIds, id };
  drawThumb(name);
  if (view === name) draw();
}

function onWorkerMessage(event) {
  const m = event.data;
  if (m.id !== solveId) return;

  if (m.type === 'blocked') {
    storeLayer('closeness', m.closeness, m.id);
    storeLayer('bcBlocked', m.bcBlocked, m.id);
  } else if (m.type === 'classic') {
    timing.maxDiff = m.maxDiff;
    storeLayer('bcClassic', m.bcClassic, m.id);
    updateTiming();
  } else if (m.type === 'timing') {
    // one run of a solver is noisy, so the worker times several and reports the best of each
    timing = { blockedMs: m.blockedMs, classicMs: m.classicMs, runs: m.runs, maxDiff: timing.maxDiff, measuring: false };
    updateTiming();
  } else if (m.type === 'layer') {
    storeLayer(m.name, m.values, m.id);
  } else if (m.type === 'skipped') {
    delete layerStore[m.name];
    drawThumb(m.name);
    if (view === m.name) draw();
  } else if (m.type === 'paths') {
    if (m.a === A && m.b === B) { paths = m; updatePathNote(); draw(); }
  } else if (m.type === 'done') {
    busy = false;
  }
  markThumbs();
}

// ---- numbers in the panel ------------------------------------------------------------------

function updateTiming() {
  const { blockedMs, classicMs, maxDiff, measuring, runs } = timing;
  const top = Math.max(blockedMs || 0, classicMs || 0, 1);
  $('msBlocked').textContent = blockedMs === undefined ? '–' : `${blockedMs.toFixed(0)} ms`;
  $('msClassic').textContent = classicMs === undefined ? '–' : `${classicMs.toFixed(0)} ms`;
  $('barBlocked').style.width = blockedMs === undefined ? '0' : `${(100 * blockedMs) / top}%`;
  $('barClassic').style.width = classicMs === undefined ? '0' : `${(100 * classicMs) / top}%`;
  setCellText($('speedup'), blockedMs === undefined ? '–' : `${(classicMs / blockedMs).toFixed(1)}×`, 8);

  $('speedBox').classList.toggle('measuring', Boolean(measuring));
  $('speedNote').innerHTML = measuring
    ? 'measuring: each solver runs<br>several times on this plan…'
    : `classical ÷ blocked time,<br>best of ${runs ?? 'several'} runs each, in this browser`;

  $('equal').textContent = maxDiff === undefined ? ''
    : maxDiff < 1e-3
      ? `Both give the same distances (largest difference ${maxDiff === 0 ? '0' : maxDiff.toExponential(1)}).`
      : `The distances differ by up to ${maxDiff}.`;
}

function updateFacts() {
  let free = 0;
  for (let i = 0; i < cells.length; i++) if (!cells[i]) free++;
  const codes = new Set(), canonical = new Set();
  let tiles = 0, disconnected = 0;
  for (const code of grid.tileCodes) {
    if (code === FULL_CODE) continue;
    tiles++;
    codes.add(code);
    canonical.add(lddb.toReduced[code]);
    if (lddb.isDisconnected(code)) disconnected++;
  }
  $('factCells').textContent = free;
  $('factTiles').textContent = tiles;
  $('factCodes').textContent = codes.size;
  $('factCanonical').textContent = canonical.size;
  $('factDisconnected').textContent = disconnected;
}

function updateInspect() {
  const box = $('inspect');
  if (hoverTile < 0) return;
  const code = grid.tileCodes[hoverTile];
  const canonical = lddb.canonical(code), mod = lddb.mod[code];

  const make = (c) => {
    const canvas = el('canvas');
    const ctx = sizeCanvas(canvas, 60, 60);
    drawTile(ctx, c, 0, 0, 60);
    return canvas;
  };

  const text = el('p');
  if (mod === 0) {
    text.innerHTML = `Block <code>#${code}</code> is a canonical block: its 9×9 table of distances is stored in the database.`;
    box.replaceChildren(make(code), text);
  } else {
    text.innerHTML = `Block <code>#${code}</code> is read from the stored block <code>#${canonical}</code>: ${SYMMETRIES[mod].name}.`;
    box.replaceChildren(make(code), el('span', { class: 'arrow', text: '←' }), make(canonical), text);
  }
  text.append(' ', el('a', { href: `tiles.html#${code}`, text: 'Open in the database' }));
}

function updateLayerNote() {
  const layer = LAYERS.find((l) => l.id === view);
  $('layerTitle').textContent = `${layer.title}: ${layer.sub}`;
  $('layerNote').textContent = layer.note;
  $('rampBox').hidden = view === 'tiles';
}

function updatePathNote() {
  const note = $('pathNote');
  $('pathBox').hidden = !showPaths;
  if (!showPaths || !paths || paths.length === undefined) { note.textContent = ''; return; }
  if (paths.length === Infinity) { note.textContent = 'There is no way between A and B.'; return; }
  let text = `Grid distance between A and B: ${formatDist(paths.length)} cells, the same for every grid path drawn here.`;
  if (paths.anyAngle && paths.anyAngle.length > 1) {
    let length = 0;
    for (let i = 1; i < paths.anyAngle.length; i++) {
      const p = paths.anyAngle[i - 1], q = paths.anyAngle[i];
      length += Math.hypot((p % W) - (q % W), ((p / W) | 0) - ((q / W) | 0));
    }
    text += ` The any-angle path from cell to cell is ${formatDist(length)} long.`;
  }
  if (paths.blockAStarLength !== undefined) text += ` Block A* finds a path of ${formatDist(paths.blockAStarLength)}.`;
  note.textContent = text;
}

// ---- drawing -------------------------------------------------------------------------------

let hatch = null;

function layout() {
  const available = $('stage').clientWidth - 4;   // the border of the board
  cellPx = Math.max(7, Math.min(26, Math.floor(available / W)));
  sizeCanvas(board, W * cellPx, H * cellPx);
  hatch = hatchPattern(board.getContext('2d'));
  buildThumbs();
  draw();
}

/** Colour of every free cell for a heat layer; null where the layer has no value yet. */
function layerColors(name) {
  const stored = layerStore[name];
  if (!stored) return null;
  const layer = LAYERS.find((l) => l.id === name);
  const { values, innerIds } = stored;
  let min = Infinity, max = -Infinity;
  for (let i = 0; i < values.length; i++) {
    const v = values[i];
    if (layer.range && v === 0) continue;
    if (v < min) min = v;
    if (v > max) max = v;
  }
  if (!layer.range) min = 0;
  const span = max - min || 1;
  const colors = new Array(W * H).fill(null);
  for (let i = 0; i < values.length; i++) {
    const t = Math.max(0, (values[i] - min) / span);
    colors[innerIds[i]] = heatCss(Math.pow(t, layer.gamma));
  }
  return colors;
}

/** Walls in ink. Free cells stay paper in the layer of blocks and take a colour in the others. */
function drawCells(ctx, px, name) {
  const colors = name === 'tiles' ? null : layerColors(name);
  ctx.fillStyle = name === 'tiles' ? COLORS.sheet : COLORS.faint;
  ctx.fillRect(0, 0, W * px, H * px);

  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const id = y * W + x;
      if (cells[id]) ctx.fillStyle = COLORS.ink;
      else if (colors && colors[id]) ctx.fillStyle = colors[id];
      else continue;
      ctx.fillRect(x * px, (H - 1 - y) * px, px, px);
    }
  }

  // a disconnected block is hatched
  if (name === 'tiles' && hatch) {
    ctx.fillStyle = hatch;
    for (let t = 0; t < grid.tileCodes.length; t++) {
      if (!lddb.isDisconnected(grid.tileCodes[t])) continue;
      for (let local = 0; local < 9; local++) {
        const id = grid.cellOfTileLocal(t, local);
        if (!cells[id]) ctx.fillRect((id % W) * px, (H - 1 - ((id / W) | 0)) * px, px, px);
      }
    }
  }
}

function centre(id) {
  return [((id % W) + 0.5) * cellPx, (H - 1 - ((id / W) | 0) + 0.5) * cellPx];
}

const FW_COLOR = '#6a4bd6';
const BLOCK_A_STAR_COLOR = '#0f9d58';

/** Points given in cell units (a corner has whole coordinates) as points of the canvas. */
function cornerPoints(flat) {
  if (!flat) return null;
  const points = [];
  for (let i = 0; i < flat.length; i += 2) points.push([flat[i] * cellPx, (H - flat[i + 1]) * cellPx]);
  return points;
}

function strokePoints(ctx, points, color, width, halo, dash = []) {
  if (!points || points.length < 2) return;
  ctx.beginPath();
  points.forEach(([x, y], i) => {
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  });
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';
  ctx.strokeStyle = halo;
  ctx.lineWidth = width + 2.5;
  ctx.stroke();
  ctx.setLineDash(dash);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke();
  ctx.setLineDash([]);
}

function drawMark(ctx, id, letter) {
  const [x, y] = centre(id);
  const r = Math.max(9, cellPx * 0.6);
  ctx.beginPath();
  ctx.arc(x, y, r, 0, Math.PI * 2);
  ctx.fillStyle = COLORS.ink;
  ctx.fill();
  ctx.lineWidth = 2;
  ctx.strokeStyle = '#fff';
  ctx.stroke();
  ctx.fillStyle = '#fff';
  ctx.font = `600 ${Math.round(r * 1.1)}px ${FONT_MONO}`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(letter, x, y + 1);
}

function draw() {
  cancelAnimationFrame(frame);
  const ctx = board.getContext('2d');
  const px = cellPx, tile = px * DIM;
  const tileLeft = (t) => (t % grid.tilesW) * tile, tileTop = (t) => (grid.tilesH - 1 - ((t / grid.tilesW) | 0)) * tile;
  const blocks = view === 'tiles';
  drawCells(ctx, px, view);

  // the lines of the cells, then of the blocks
  ctx.lineWidth = 1;
  if (blocks) {
    ctx.strokeStyle = 'rgba(14,28,36,.09)';
    ctx.beginPath();
    for (let x = 1; x < W; x++) { ctx.moveTo(x * px + 0.5, 0); ctx.lineTo(x * px + 0.5, H * px); }
    for (let y = 1; y < H; y++) { ctx.moveTo(0, y * px + 0.5); ctx.lineTo(W * px, y * px + 0.5); }
    ctx.stroke();
  }
  ctx.strokeStyle = blocks ? 'rgba(14,28,36,.5)' : 'rgba(14,28,36,.14)';
  ctx.beginPath();
  for (let x = 1; x < grid.tilesW; x++) { ctx.moveTo(x * tile + 0.5, 0); ctx.lineTo(x * tile + 0.5, H * px); }
  for (let y = 1; y < grid.tilesH; y++) { ctx.moveTo(0, y * tile + 0.5); ctx.lineTo(W * px, y * tile + 0.5); }
  ctx.stroke();

  // the number of every block that has a wall
  if (blocks && px >= 11) {
    ctx.font = `600 ${Math.max(9, Math.round(px * 0.62))}px ${FONT_MONO}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.lineJoin = 'round';
    for (let t = 0; t < grid.tileCodes.length; t++) {
      const code = grid.tileCodes[t];
      if (code === 0 || code === FULL_CODE) continue;
      const cx = tileLeft(t) + tile / 2 + 0.5, cy = tileTop(t) + tile / 2 + 1;
      ctx.lineWidth = 4;
      ctx.strokeStyle = '#fff';
      ctx.strokeText(code, cx, cy);
      ctx.fillStyle = COLORS.ink;
      ctx.fillText(code, cx, cy);
    }
  }

  // paths between the two marks; a path named in the legend under the pointer stands out
  if (showPaths && paths && !cells[A] && !cells[B]) {
    const dim = (key) => (focusPath && focusPath !== key ? 0.12 : 1);
    const extra = (key) => (focusPath === key ? 1.5 : 0);

    if (paths.range) {
      const strong = focusPath === 'range';
      ctx.globalAlpha = dim('range');
      ctx.fillStyle = blocks ? `rgba(72,196,204,${strong ? 0.6 : 0.3})` : `rgba(255,255,255,${strong ? 0.6 : 0.34})`;
      for (const id of paths.range) {
        if (!cells[id]) ctx.fillRect((id % W) * px, (H - 1 - ((id / W) | 0)) * px, px, px);
      }
    }

    const lines = [
      ['fwBack', FW_COLOR, 1.5, 'rgba(255,255,255,.9)', [5, 4]],
      ['fw', FW_COLOR, 2.5, 'rgba(255,255,255,.9)', []],
      ['blockAStar', BLOCK_A_STAR_COLOR, 2.5, 'rgba(255,255,255,.9)', []],
      ['anyAngle', COLORS.orange, 2.5, 'rgba(255,255,255,.9)', []],
      ['classicBack', '#ffffff', 1.5, COLORS.ink, [5, 4]],
      ['classic', '#ffffff', 2.5, COLORS.ink, []],
      ['blockedBack', COLORS.ink, 1.5, 'rgba(255,255,255,.9)', [5, 4]],
      ['blocked', COLORS.ink, 2.5, 'rgba(255,255,255,.9)', []],
    ];
    // the path in focus is drawn last, over the others
    lines.sort((a, b) => (a[0] === focusPath) - (b[0] === focusPath));
    for (const [key, color, width, halo, dash] of lines) {
      ctx.globalAlpha = dim(key);
      // Block A* runs over the corners of the cells: its path is a list of points, not of cells
      const points = key === 'blockAStar' ? cornerPoints(paths.blockAStar) : paths[key] && Array.from(paths[key], centre);
      strokePoints(ctx, points, color, width + extra(key), halo, dash);
    }
    ctx.globalAlpha = 1;
  }
  if (showPaths) {
    drawMark(ctx, A, 'A');
    drawMark(ctx, B, 'B');
  }

  // the block under the pointer, and the blocks whose number has just changed
  if (hoverTile >= 0) {
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = COLORS.accent;
    ctx.strokeRect(tileLeft(hoverTile) + 1.5, tileTop(hoverTile) + 1.5, tile - 2, tile - 2);
  }
  const now = performance.now();
  let animating = false;
  for (const [t, time] of flashes) {
    const age = (now - time) / 700;
    if (age >= 1) { flashes.delete(t); continue; }
    animating = true;
    ctx.fillStyle = `rgba(214,66,150,${0.5 * (1 - age)})`;
    ctx.fillRect(tileLeft(t), tileTop(t), tile, tile);
  }
  if (animating) frame = requestAnimationFrame(draw);
}

// ---- the row of layers under the grid ------------------------------------------------------

const thumbs = {};

function buildThumbs() {
  const row = $('thumbs');
  row.replaceChildren();
  const px = Math.max(2, Math.round(190 / W));
  for (const layer of LAYERS) {
    const canvas = el('canvas', { width: W * px, height: H * px });
    const button = el('button', { class: 'thumb', 'aria-pressed': String(view === layer.id), onclick: () => setView(layer.id) },
      canvas, el('span', {}, el('b', { text: layer.title }), layer.sub));
    thumbs[layer.id] = { canvas, button, px };
    row.append(button);
    drawThumb(layer.id);
  }
  markThumbs();
}

function drawThumb(name) {
  const thumb = thumbs[name];
  if (!thumb) return;
  drawCells(thumb.canvas.getContext('2d'), thumb.px, name);
}

function markThumbs() {
  for (const layer of LAYERS) {
    const thumb = thumbs[layer.id];
    if (!thumb) continue;
    const stored = layerStore[layer.id];
    thumb.button.classList.toggle('waiting', layer.id !== 'tiles' && (!stored || stored.id !== solveId));
  }
}

function setView(name) {
  view = name;
  for (const layer of LAYERS) thumbs[layer.id].button.setAttribute('aria-pressed', String(layer.id === name));
  updateLayerNote();
  draw();
}

// ---- pointer -------------------------------------------------------------------------------

let drag = null;   // { kind: 'paint', value, last } or { kind: 'mark', which }

function cellAt(event) {
  const rect = board.getBoundingClientRect();
  const x = Math.floor(((event.clientX - rect.left) / rect.width) * W);
  const y = H - 1 - Math.floor(((event.clientY - rect.top) / rect.height) * H);
  if (x < 0 || x >= W || y < 0 || y >= H) return -1;
  return y * W + x;
}

function setCell(id, value) {
  if (id === A || id === B || cells[id] === value) return false;
  cells[id] = value;
  const t = grid.tileOfCell(id);
  const code = grid.computeTileCode(t);
  if (code !== grid.tileCodes[t]) {
    grid.tileCodes[t] = code;
    flashes.set(t, performance.now());
  }
  return true;
}

function paintLine(from, to, value) {
  let x0 = from % W, y0 = (from / W) | 0;
  const x1 = to % W, y1 = (to / W) | 0;
  const dx = Math.abs(x1 - x0), sx = x0 < x1 ? 1 : -1, dy = -Math.abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  let err = dx + dy, changed = false;
  while (true) {
    if (setCell(y0 * W + x0, value)) changed = true;
    if (x0 === x1 && y0 === y1) break;
    const e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
  return changed;
}

function afterEdit() {
  drawThumb('tiles');
  updateFacts();
  scheduleSolve();
  draw();
}

board.addEventListener('pointerdown', (event) => {
  if (!grid) return;
  const id = cellAt(event);
  if (id < 0) return;
  try { board.setPointerCapture(event.pointerId); } catch { /* a synthetic pointer cannot be captured */ }
  if (showPaths && (id === A || id === B)) {
    drag = { kind: 'mark', which: id === A ? 'A' : 'B' };
    return;
  }
  drag = { kind: 'paint', value: cells[id] ? 0 : 1, last: id };
  if (setCell(id, drag.value)) afterEdit();
});

board.addEventListener('pointermove', (event) => {
  if (!grid) return;
  const id = cellAt(event);
  if (id < 0) return;

  const t = grid.tileOfCell(id);
  if (t !== hoverTile) { hoverTile = t; updateInspect(); if (!drag) draw(); }

  if (!drag) return;
  if (drag.kind === 'paint') {
    if (id !== drag.last && paintLine(drag.last, id, drag.value)) afterEdit();
    drag.last = id;
    updateInspect();
  } else if (!cells[id] && id !== A && id !== B) {
    if (drag.which === 'A') A = id; else B = id;
    paths = null;
    requestPaths();
    draw();
  }
});

const endDrag = () => { drag = null; };
board.addEventListener('pointerup', endDrag);
board.addEventListener('pointercancel', endDrag);
board.addEventListener('pointerleave', () => { if (grid && !drag) { hoverTile = -1; draw(); } });

// ---- controls ------------------------------------------------------------------------------

$('preset').addEventListener('change', (event) => loadPlan(event.target.value));

$('size').addEventListener('change', (event) => {
  [W, H] = event.target.value.split('x').map(Number);
  loadPlan($('preset').value);
});

$('clear').addEventListener('click', () => { $('preset').value = 'empty'; loadPlan('empty'); });

$('showPaths').addEventListener('change', (event) => {
  showPaths = event.target.checked;
  updatePathNote();
  draw();
});

// a name in the legend brings its path forward on the plan
for (const item of document.querySelectorAll('[data-path]')) {
  const focus = (key) => { if (focusPath !== key) { focusPath = key; if (grid) draw(); } };
  item.addEventListener('pointerenter', () => focus(item.dataset.path));
  item.addEventListener('pointerleave', () => focus(null));
  item.addEventListener('focus', () => focus(item.dataset.path));
  item.addEventListener('blur', () => focus(null));
}

window.addEventListener('resize', () => { if (grid) layout(); });

// ---- start ---------------------------------------------------------------------------------

({ lddb, buffers } = await loadLddb());
await fontsReady();
updateLayerNote();
loadPlan('rooms');
