// The block database: all 512 blocks of 3x3 cells, the symmetric versions of the selected
// block and its table of shortest distances.

import { DIM, DSQ, MODS, SYMMETRIES, bitAt } from './engine.js';
import { loadLddb, fontsReady, drawTile, sizeCanvas, setCellText, el, formatDist, heatCss, heatInk, COLORS } from './ui.js';

const $ = (id) => document.getElementById(id);
const { lddb } = await loadLddb();
await fontsReady();

const LONGEST = 2.828;      // the longest shortest path inside a block: two diagonal steps

let selected = 30;
let origin = -1;            // local id of the origin cell on the big block
let showCanonical = false;
const glyphs = new Map();   // code -> canvas in the gallery

// ---- gallery -------------------------------------------------------------------------------

function buildGallery() {
  const gallery = $('gallery');
  gallery.classList.toggle('canonical', showCanonical);
  gallery.replaceChildren();
  glyphs.clear();

  const codes = showCanonical ? Array.from(lddb.reduced) : Array.from({ length: 1 << DSQ }, (_, code) => code);
  for (const code of codes) {
    const canvas = el('canvas', { width: 60, height: 60, title: `#${code}`, onclick: () => select(code) });
    drawTile(canvas.getContext('2d'), code, 0, 0, 60, { frame: 3, line: 2 });
    glyphs.set(code, canvas);
    gallery.append(canvas);
  }

  $('galleryNote').textContent = showCanonical
    ? 'Only these blocks have a table in the database.'
    : 'The number of a block is its nine cells read as bits, row by row; a wall is 1.';
  markGallery();
}

function markGallery() {
  const orbit = new Set(lddb.orbit(selected));
  for (const [code, canvas] of glyphs) {
    canvas.className = code === selected ? 'selected' : orbit.has(code) ? 'orbit' : 'dim';
  }
}

// ---- the selected block --------------------------------------------------------------------

function cellCentre(local, size) {
  const cell = size / DIM;
  return [((local % DIM) + 0.5) * cell, (((local / DIM) | 0) + 0.5) * cell];
}

/** The block with its shortest paths from the origin cell, each end coloured by its distance. */
function drawBig() {
  const size = 150;
  const ctx = sizeCanvas($('big'), size, size);
  drawTile(ctx, selected, 0, 0, size, { labels: true });
  if (origin < 0 || bitAt(selected, origin)) return;

  const dist = lddb.distMatrix(selected);
  ctx.lineWidth = 2.5;
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  ctx.strokeStyle = COLORS.ink;
  for (let to = 0; to < DSQ; to++) {
    if (to === origin || dist[origin * DSQ + to] === Infinity) continue;
    ctx.beginPath();
    lddb.localPath(selected, origin, to).forEach((local, i) => {
      const [x, y] = cellCentre(local, size);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }
  for (let to = 0; to < DSQ; to++) {
    const d = dist[origin * DSQ + to];
    if (bitAt(selected, to) || d === Infinity) continue;
    const [x, y] = cellCentre(to, size);
    ctx.beginPath();
    ctx.arc(x, y, to === origin ? 10 : 8, 0, Math.PI * 2);
    ctx.fillStyle = to === origin ? COLORS.accent : heatCss(d / LONGEST);
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = COLORS.ink;
    ctx.stroke();
  }
}

/** The dashed mirror axis over a small block. */
function drawAxis(ctx, size, axis) {
  const m = size / 2, e = size * 0.1;
  const line = {
    vertical: [m, -e, m, size + e], horizontal: [-e, m, size + e, m],
    diag: [-e, -e, size + e, size + e], anti: [size + e, -e, -e, size + e],
  }[axis];
  if (!line) return;
  ctx.save();
  ctx.setLineDash([5, 4]);
  ctx.lineWidth = 4.5;
  ctx.strokeStyle = '#fff';
  ctx.beginPath(); ctx.moveTo(line[0], line[1]); ctx.lineTo(line[2], line[3]); ctx.stroke();
  ctx.lineWidth = 2;
  ctx.strokeStyle = COLORS.accent;
  ctx.beginPath(); ctx.moveTo(line[0], line[1]); ctx.lineTo(line[2], line[3]); ctx.stroke();
  ctx.restore();
}

const SHORT = { cw: 'turned 90° right', half: 'turned 180°', ccw: 'turned 90° left' };

function buildOrbit() {
  const row = $('orbit');
  row.replaceChildren();
  const canonical = lddb.canonical(selected);
  const orbit = lddb.orbit(selected);

  for (const code of orbit) {
    const symmetry = SYMMETRIES[lddb.mod[code]];
    const canvas = el('canvas');
    const ctx = sizeCanvas(canvas, 78, 78);
    ctx.translate(7, 7);
    drawTile(ctx, code, 0, 0, 64);
    drawAxis(ctx, 64, symmetry.axis);
    if (code === selected) {
      ctx.strokeStyle = COLORS.accent;
      ctx.lineWidth = 3;
      ctx.strokeRect(-4.5, -4.5, 73, 73);
    }
    const caption = code === canonical ? 'stored' : (SHORT[symmetry.axis] ?? 'mirrored');
    row.append(el('figure', { onclick: () => select(code), title: code === canonical ? 'The stored block' : symmetry.name },
      canvas, el('figcaption', {}, el('b', { text: `#${code}` }), caption)));
  }

  $('orbitNote').textContent = orbit.length === 1
    ? 'This block is its own image under every rotation and mirror.'
    : `${orbit.length} blocks share the one table of block #${canonical}.` +
      (orbit.length < 8 ? ' The block is symmetric itself, so some of its eight images are the same.' : '');
}

function buildTable() {
  const table = $('dist');
  table.replaceChildren();
  const dist = lddb.distMatrix(selected);

  const head = el('tr', {}, el('th'));
  for (let j = 0; j < DSQ; j++) head.append(el('th', { text: j }));
  table.append(head);

  for (let i = 0; i < DSQ; i++) {
    const row = el('tr', { class: i === origin ? 'on' : '', onmouseenter: () => setOrigin(i) }, el('th', { text: i }));
    for (let j = 0; j < DSQ; j++) {
      const d = dist[i * DSQ + j];
      const cell = el('td', { class: d === Infinity ? 'inf' : '', text: d === Infinity ? '·' : formatDist(d) });
      if (d !== Infinity) {
        cell.style.background = heatCss(d / LONGEST);
        cell.style.color = heatInk(d / LONGEST);
      }
      row.append(cell);
    }
    table.append(row);
  }

  const mod = lddb.mod[selected];
  $('distNote').textContent = mod === 0
    ? 'This table is stored in the database. A straight step costs 1, a diagonal step 1.414. A dot means that there is no path inside the block.'
    : `Not stored: it is read from the table of block #${lddb.canonical(selected)}. ` +
      `Cells 0…8 of this block are looked up there as cells ${MODS[mod].join(', ')}.`;
}

function setOrigin(local) {
  if (bitAt(selected, local) || local === origin) return;
  origin = local;
  drawBig();
  [...$('dist').rows].forEach((row, i) => row.classList.toggle('on', i - 1 === origin));
}

function select(code) {
  selected = code;
  origin = -1;
  for (let local = 0; local < DSQ; local++) if (!bitAt(code, local)) { origin = local; break; }

  const bits = code.toString(2).padStart(DSQ, '0');
  let free = 0;
  for (let local = 0; local < DSQ; local++) if (!bitAt(code, local)) free++;

  setCellText($('tileTitle'), `#${code}`, 9);
  $('tileFacts').innerHTML =
    `<span class="bits">${bits.slice(0, 3)} ${bits.slice(3, 6)} ${bits.slice(6)}</span>` +
    `${free} free ${free === 1 ? 'cell' : 'cells'}` +
    (free > 1 ? (lddb.isDisconnected(code) ? ', disconnected: some cannot reach each other inside the block.' : ', all connected.') : '.') +
    (free > 1 ? ' Move over a free cell to start the paths from it.' : '');

  drawBig();
  buildOrbit();
  buildTable();
  markGallery();
  if (location.hash !== `#${code}`) history.replaceState(null, '', `#${code}`);
}

// ---- controls ------------------------------------------------------------------------------

$('big').addEventListener('pointermove', (event) => {
  const rect = $('big').getBoundingClientRect();
  const x = Math.floor(((event.clientX - rect.left) / rect.width) * DIM);
  const y = Math.floor(((event.clientY - rect.top) / rect.height) * DIM);
  if (x >= 0 && x < DIM && y >= 0 && y < DIM) setOrigin(y * DIM + x);
});

function setMode(canonical) {
  showCanonical = canonical;
  $('showAll').setAttribute('aria-pressed', String(!canonical));
  $('showCanonical').setAttribute('aria-pressed', String(canonical));
  buildGallery();
}

$('showAll').addEventListener('click', () => setMode(false));
$('showCanonical').addEventListener('click', () => setMode(true));

function fromHash() {
  const code = Number.parseInt(location.hash.slice(1), 10);
  return Number.isInteger(code) && code >= 0 && code < 1 << DSQ ? code : null;
}

window.addEventListener('hashchange', () => { const code = fromHash(); if (code !== null && code !== selected) select(code); });

buildGallery();
select(fromHash() ?? 30);
