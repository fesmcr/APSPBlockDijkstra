// Step by step: the tile Dijkstra of the blocked solver on a small grid, one expanded block
// per step, with the queue of blocks and the distances from one source cell.

import { Grid, DIM, traceBlocked } from './engine.js';
import { loadLddb, fontsReady, COLORS, heatCss, heatInk, hatchPattern, setCellText, sizeCanvas, el, formatDist, FONT_MONO } from './ui.js';

const ROWS = [
  '..................',
  '..................',
  '.......#..........',
  '.......#....###...',
  '.......#......#...',
  '.......#......#...',
  '.......#..#####...',
  '.......#..........',
  '..................',
  '..................',
  '..######..........',
  '..................',
];
const SOURCE = { x: 1, y: 4 };

const $ = (id) => document.getElementById(id);
const board = $('board');
const { lddb } = await loadLddb();
await fontsReady();

let grid, source, trace;
let stepIndex = 0;
let cellPx = 44;
let hover = -1;
let wallMode = false;
let timer = 0;
let hatch = null;
let farthest = 1;   // the largest final distance from the source: the top of the colour scale

// ---- trace ---------------------------------------------------------------------------------

function reset() {
  grid = Grid.fromRows(ROWS);
  source = SOURCE.y * grid.w + SOURCE.x;
  retrace();
}

function retrace() {
  trace = traceBlocked(grid, lddb, grid.tileOfCell(source));

  // which visit of its block every step is
  const visits = new Map();
  for (const step of trace.steps) {
    if (step.kind !== 'expand') continue;
    visits.set(step.tile, (visits.get(step.tile) || 0) + 1);
    step.visit = visits.get(step.tile);
  }

  stepIndex = 0;
  $('slider').max = trace.steps.length - 1;
  stop();
  layout();
}

const rowsOf = (index) => trace.steps[index].rows[grid.innerIndex[source]];

// ---- drawing -------------------------------------------------------------------------------

function layout() {
  cellPx = Math.max(20, Math.min(54, Math.floor(($('stage').clientWidth - 4) / grid.w)));
  sizeCanvas(board, grid.w * cellPx, grid.h * cellPx);
  hatch = hatchPattern(board.getContext('2d'));
  render();
}

const cellX = (id) => (id % grid.w) * cellPx;
const cellY = (id) => (grid.h - 1 - ((id / grid.w) | 0)) * cellPx;
const tileX = (t) => (t % grid.tilesW) * cellPx * DIM;
const tileY = (t) => (grid.tilesH - 1 - ((t / grid.tilesW) | 0)) * cellPx * DIM;

function arrow(ctx, x0, y0, x1, y1, color, width) {
  const angle = Math.atan2(y1 - y0, x1 - x0), head = 7 + width * 2;
  ctx.strokeStyle = ctx.fillStyle = color;
  ctx.lineWidth = width;
  ctx.lineCap = 'butt';
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1 - Math.cos(angle) * head * 0.7, y1 - Math.sin(angle) * head * 0.7);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - Math.cos(angle - 0.45) * head, y1 - Math.sin(angle - 0.45) * head);
  ctx.lineTo(x1 - Math.cos(angle + 0.45) * head, y1 - Math.sin(angle + 0.45) * head);
  ctx.closePath();
  ctx.fill();
}

function draw() {
  const ctx = board.getContext('2d');
  const { w, h, cells } = grid;
  const px = cellPx, tile = px * DIM;
  const step = trace.steps[stepIndex];
  const now = rowsOf(stepIndex), before = stepIndex > 0 ? rowsOf(stepIndex - 1) : null;

  ctx.fillStyle = COLORS.sheet;
  ctx.fillRect(0, 0, w * px, h * px);

  // walls in ink; a cell that has a distance takes its colour; the rest stays paper
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  for (let id = 0; id < cells.length; id++) {
    if (cells[id]) {
      ctx.fillStyle = COLORS.ink;
      ctx.fillRect(cellX(id), cellY(id), px, px);
      continue;
    }
    const inner = grid.innerIndex[id];
    const d = now.dist[inner];
    if (d === Infinity) {
      if (lddb.isDisconnected(grid.tileCodes[grid.tileOfCell(id)])) {
        ctx.fillStyle = hatch;
        ctx.fillRect(cellX(id), cellY(id), px, px);
      }
      continue;
    }
    const t = d / farthest;
    const improved = !before || d < before.dist[inner];
    ctx.fillStyle = heatCss(t);
    ctx.fillRect(cellX(id), cellY(id), px, px);
    if (id === source) continue;

    const label = formatDist(d);
    ctx.fillStyle = heatInk(t);
    ctx.font = `${improved ? 600 : 400} ${Math.round(px * (label.length > 4 ? 0.23 : 0.27))}px ${FONT_MONO}`;
    ctx.fillText(label, cellX(id) + px / 2, cellY(id) + px / 2 + 1);
    if (improved && before) {
      ctx.beginPath();
      ctx.arc(cellX(id) + px - px * 0.16, cellY(id) + px * 0.16, Math.max(2, px * 0.055), 0, Math.PI * 2);
      ctx.fill();
    }
  }

  // lines of the cells, then of the blocks
  ctx.lineWidth = 1;
  ctx.strokeStyle = 'rgba(14,28,36,.12)';
  ctx.beginPath();
  for (let x = 1; x < w; x++) { ctx.moveTo(x * px + 0.5, 0); ctx.lineTo(x * px + 0.5, h * px); }
  for (let y = 1; y < h; y++) { ctx.moveTo(0, y * px + 0.5); ctx.lineTo(w * px, y * px + 0.5); }
  ctx.stroke();
  ctx.lineWidth = 1.5;
  ctx.strokeStyle = COLORS.ink;
  ctx.beginPath();
  for (let x = 1; x < grid.tilesW; x++) { ctx.moveTo(x * tile, 0); ctx.lineTo(x * tile, h * px); }
  for (let y = 1; y < grid.tilesH; y++) { ctx.moveTo(0, y * tile); ctx.lineTo(w * px, y * tile); }
  ctx.stroke();

  // the name of every block, in its corner
  ctx.font = `600 ${Math.max(10, Math.round(px * 0.25))}px ${FONT_MONO}`;
  ctx.textAlign = 'left';
  ctx.textBaseline = 'top';
  ctx.lineJoin = 'round';
  for (let t = 0; t < grid.tileCodes.length; t++) {
    ctx.lineWidth = 3.5;
    ctx.strokeStyle = '#fff';
    ctx.strokeText(t, tileX(t) + 7, tileY(t) + 7);
    ctx.fillStyle = COLORS.ink;
    ctx.fillText(t, tileX(t) + 7, tileY(t) + 7);
  }
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';

  // the blocks of the queue: a dashed frame and the place in the queue
  const badge = Math.max(13, Math.round(px * 0.34));
  step.queue.forEach((entry, place) => {
    const x = tileX(entry.tile), y = tileY(entry.tile);
    ctx.setLineDash([5, 4]);
    ctx.lineWidth = 2;
    ctx.strokeStyle = COLORS.ink;
    ctx.strokeRect(x + 4, y + 4, tile - 8, tile - 8);
    ctx.setLineDash([]);
    ctx.fillStyle = COLORS.ink;
    ctx.fillRect(x + tile - badge - 4, y + 4, badge, badge);
    ctx.fillStyle = '#fff';
    ctx.font = `600 ${Math.round(badge * 0.68)}px ${FONT_MONO}`;
    ctx.fillText(place + 1, x + tile - badge / 2 - 4, y + 4 + badge / 2 + 1);
  });

  // the expanded block, and arrows into the neighbours that got shorter distances
  const current = step.tile;
  ctx.lineWidth = 4;
  ctx.strokeStyle = COLORS.ink;
  ctx.strokeRect(tileX(current) + 2, tileY(current) + 2, tile - 4, tile - 4);
  const cx = tileX(current) + tile / 2, cy = tileY(current) + tile / 2;
  for (const r of step.relax) {
    if (r.result !== 'improved') continue;
    const nx = tileX(r.tile) + tile / 2, ny = tileY(r.tile) + tile / 2;
    const ends = [cx + (nx - cx) * 0.3, cy + (ny - cy) * 0.3, cx + (nx - cx) * 0.7, cy + (ny - cy) * 0.7];
    arrow(ctx, ...ends, '#fff', 6);
    arrow(ctx, ...ends, COLORS.ink, 2.5);
  }

  // the path to the cell under the pointer
  if (hover >= 0 && !cells[hover] && now.dist[grid.innerIndex[hover]] !== Infinity) {
    const sourceInner = grid.innerIndex[source];
    ctx.beginPath();
    let cell = grid.innerIndex[hover], guard = 0;
    ctx.moveTo(cellX(hover) + px / 2, cellY(hover) + px / 2);
    while (cell !== sourceInner && guard++ < grid.n) {
      cell = now.next[cell];
      const id = grid.innerIds[cell];
      ctx.lineTo(cellX(id) + px / 2, cellY(id) + px / 2);
    }
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.lineWidth = 6;
    ctx.strokeStyle = '#fff';
    ctx.stroke();
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = COLORS.accent;
    ctx.stroke();
  }

  // the source
  ctx.beginPath();
  ctx.arc(cellX(source) + px / 2, cellY(source) + px / 2, px * 0.26, 0, Math.PI * 2);
  ctx.fillStyle = COLORS.accent;
  ctx.fill();
  ctx.lineWidth = 2;
  ctx.strokeStyle = '#fff';
  ctx.stroke();
}

// ---- the queue and the text of the step ----------------------------------------------------

function renderQueue() {
  const step = trace.steps[stepIndex];
  const box = $('queue');
  box.replaceChildren();
  if (step.queue.length === 0) {
    box.append(el('span', { class: 'empty', text: 'The queue is empty.' }));
    return;
  }
  for (const entry of step.queue) {
    const idle = entry.priority > 1e30;
    const chip = el('span', { class: `chip${idle ? ' idle' : ''}`, title: idle ? 'No shorter path into this block was found yet' : `Block ${entry.tile}` },
      el('b', { text: entry.tile }), el('small', { text: idle ? '–' : formatDist(entry.priority) }));
    if (!idle) {
      const t = entry.priority / farthest;
      chip.style.background = heatCss(t);
      chip.style.color = heatInk(t);
    }
    box.append(chip);
  }
}

const list = (tiles) => tiles.map((t) => `block ${t}`).join(', ');

function renderStory() {
  const step = trace.steps[stepIndex];
  const parts = [];

  if (step.kind === 'seed') {
    parts.push(`<p>The source lies in <b>block ${step.tile}</b>, a block with the number <code>#${grid.tileCodes[step.tile]}</code>. ` +
      `The distances between the cells of this block are not searched: they are copied from the database.</p>` +
      `<p>The block enters the queue with distance 0.</p>`);
  } else {
    parts.push(`<p><b>Block ${step.tile}</b> leaves the queue` +
      (step.priority > 1e30 ? '' : ` at distance ${formatDist(step.priority)}`) + '.' +
      (step.visit > 1 ? ` <span class="again">It is expanded again:</span> a shorter way into it was found after its first visit.` : '') +
      '</p>');

    const improved = step.relax.filter((r) => r.result === 'improved');
    const same = step.relax.filter((r) => r.result === 'same').map((r) => r.tile);
    const closed = step.relax.filter((r) => r.result === 'closed').map((r) => r.tile);

    if (improved.length) {
      const items = improved.map((r) => {
        const what = r.action === 'enqueue' ? 'joins the queue'
          : r.action === 'reopen' ? '<span class="again">returns to the queue</span>'
          : 'is already in the queue';
        return `<li><b>block ${r.tile}</b> gets shorter distances` +
          (r.minDist !== null ? `, the nearest of its border cells is at ${formatDist(r.minDist)}` : '') + `; it ${what}</li>`;
      });
      parts.push(`<p>Its distances go over the borders and spread through the tables of the neighbours:</p><ul>${items.join('')}</ul>`);
    }
    if (same.length) parts.push(`<p class="dimmed">Nothing shorter into ${list(same)}.</p>`);
    if (closed.length) parts.push(`<p class="dimmed">No passage to ${list(closed)}.</p>`);
    if (!improved.length && !same.length) parts.push('<p class="dimmed">It has no open neighbours.</p>');

    if (stepIndex === trace.steps.length - 1) {
      parts.push(`<p><b>The queue is empty.</b> The distances from all free cells of block ${trace.startTile} are final.</p>`);
    }
  }
  $('story').innerHTML = parts.join('');
}

function render() {
  const last = trace.steps.length - 1;
  farthest = 1;
  for (const d of rowsOf(last).dist) if (d !== Infinity && d > farthest) farthest = d;

  $('slider').value = stepIndex;
  setCellText($('stepNow'), stepIndex, 9);
  $('stepOf').textContent = `of ${last}`;
  $('prev').disabled = $('first').disabled = stepIndex === 0;
  $('next').disabled = $('last').disabled = stepIndex === last;
  draw();
  renderQueue();
  renderStory();
}

// ---- controls ------------------------------------------------------------------------------

function go(index) {
  stepIndex = Math.max(0, Math.min(trace.steps.length - 1, index));
  render();
}

function stop() {
  clearInterval(timer);
  timer = 0;
  $('play').textContent = 'Play';
  $('play').setAttribute('aria-pressed', 'false');
}

function play() {
  if (timer) { stop(); return; }
  if (stepIndex === trace.steps.length - 1) go(0);
  $('play').textContent = 'Pause';
  $('play').setAttribute('aria-pressed', 'true');
  timer = setInterval(() => {
    if (stepIndex === trace.steps.length - 1) stop(); else go(stepIndex + 1);
  }, 900);
}

$('first').addEventListener('click', () => { stop(); go(0); });
$('prev').addEventListener('click', () => { stop(); go(stepIndex - 1); });
$('next').addEventListener('click', () => { stop(); go(stepIndex + 1); });
$('last').addEventListener('click', () => { stop(); go(trace.steps.length - 1); });
$('play').addEventListener('click', play);
$('slider').addEventListener('input', (event) => { stop(); go(Number(event.target.value)); });
$('reset').addEventListener('click', reset);

function setMode(walls) {
  wallMode = walls;
  $('modeSource').setAttribute('aria-pressed', String(!walls));
  $('modeWalls').setAttribute('aria-pressed', String(walls));
}
$('modeSource').addEventListener('click', () => setMode(false));
$('modeWalls').addEventListener('click', () => setMode(true));

document.addEventListener('keydown', (event) => {
  if (event.target.matches('input, select')) return;
  if (event.key === 'ArrowRight') { stop(); go(stepIndex + 1); }
  if (event.key === 'ArrowLeft') { stop(); go(stepIndex - 1); }
});

function cellAt(event) {
  const rect = board.getBoundingClientRect();
  const x = Math.floor(((event.clientX - rect.left) / rect.width) * grid.w);
  const y = grid.h - 1 - Math.floor(((event.clientY - rect.top) / rect.height) * grid.h);
  return x < 0 || x >= grid.w || y < 0 || y >= grid.h ? -1 : y * grid.w + x;
}

board.addEventListener('click', (event) => {
  const id = cellAt(event);
  if (id < 0) return;
  if (wallMode) {
    if (id === source) return;
    grid.cells[id] = grid.cells[id] ? 0 : 1;
    grid.rebuild();
    retrace();
  } else if (!grid.cells[id] && id !== source) {
    const sameBlock = grid.tileOfCell(id) === grid.tileOfCell(source);
    source = id;
    if (sameBlock) render(); else retrace();   // one run serves all cells of the source block
  }
});

board.addEventListener('pointermove', (event) => {
  const id = cellAt(event);
  if (id !== hover) { hover = id; draw(); }
});
board.addEventListener('pointerleave', () => { hover = -1; draw(); });

window.addEventListener('resize', layout);

reset();
