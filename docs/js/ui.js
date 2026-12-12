// Shared helpers of the three pages: loading the block database, colours, drawing a block.
//
// One rule runs through the pages. What you give is drawn in ink on paper: walls, cells, the
// nine bits of a block. What is computed is drawn in colour: distances, closeness, betweenness.

import { Lddb, LDDB_FILES, bitAt, DSQ, DIM } from './engine.js';

/** The five binary files of the 3x3 database, or null when they cannot be fetched (file://). */
export async function fetchLddbBuffers() {
  try {
    const buffers = {};
    await Promise.all(LDDB_FILES.map(async (name) => {
      const response = await fetch(new URL(`../lddb/${name}.bin`, import.meta.url));
      if (!response.ok) throw new Error(response.statusText);
      buffers[name] = await response.arrayBuffer();
    }));
    return buffers;
  } catch {
    return null;
  }
}

/** The database from the files; computed in the browser when the files are not reachable. */
export async function loadLddb() {
  const buffers = await fetchLddbBuffers();
  return { lddb: buffers ? Lddb.fromBuffers(buffers) : Lddb.generate(), buffers };
}

export const COLORS = {
  ink: '#0e1c24',
  paper: '#f3f5f5',
  sheet: '#ffffff',
  mute: '#5d6c75',
  faint: '#e2e7e9',
  accent: '#d64296',
  orange: '#ff8a00',
};

export const FONT_MONO = '"IBM Plex Mono", ui-monospace, Consolas, monospace';

/** Waits for the web fonts that the canvases draw with (a canvas does not redraw by itself). */
export async function fontsReady() {
  try {
    await Promise.race([
      Promise.all([document.fonts.load(`600 12px ${FONT_MONO}`), document.fonts.load(`400 12px ${FONT_MONO}`)]),
      new Promise((resolve) => setTimeout(resolve, 1500)),
    ]);
  } catch { /* the fallback fonts are fine */ }
}

// The colours of everything computed: blue, cyan, mint, cream, pink, magenta.
const RAMP = [
  [0.0, [52, 134, 170]],
  [0.25, [72, 196, 204]],
  [0.5, [168, 240, 214]],
  [0.7, [253, 251, 217]],
  [0.86, [246, 165, 189]],
  [1.0, [214, 66, 150]],
];

export function heat(t) {
  if (!(t > 0)) return RAMP[0][1];
  if (t >= 1) return RAMP[RAMP.length - 1][1];
  for (let i = 1; i < RAMP.length; i++) {
    if (t <= RAMP[i][0]) {
      const [t0, a] = RAMP[i - 1], [t1, b] = RAMP[i];
      const k = (t - t0) / (t1 - t0);
      return [a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k, a[2] + (b[2] - a[2]) * k];
    }
  }
  return RAMP[RAMP.length - 1][1];
}

export function heatCss(t) {
  const [r, g, b] = heat(t);
  return `rgb(${r | 0},${g | 0},${b | 0})`;
}

/** Colour of a text over a cell of the heat map. */
export function heatInk(t) {
  return t < 0.1 || t > 0.95 ? '#ffffff' : COLORS.ink;
}

export function formatDist(d) {
  if (d === Infinity || d === null || d === undefined) return '∞';
  return (Math.round(d * 100) / 100).toString();
}

/**
 * Draws one 3x3 block the way the plan is drawn: a sheet of paper in a thin frame, faint lines
 * between the cells, and the wall cells filled with ink, so that walls join into one shape.
 */
export function drawTile(ctx, code, x, y, size, options = {}) {
  const frame = options.frame ?? Math.max(1.5, size * 0.025);
  const edge = (k) => Math.round((k * size) / DIM);   // whole pixels, so that walls meet without a seam

  ctx.fillStyle = COLORS.sheet;
  ctx.fillRect(x, y, size, size);

  ctx.fillStyle = COLORS.ink;
  for (let local = 0; local < DSQ; local++) {
    if (!bitAt(code, local)) continue;
    const col = local % DIM, row = (local / DIM) | 0;
    ctx.fillRect(x + edge(col), y + edge(row), edge(col + 1) - edge(col), edge(row + 1) - edge(row));
  }

  ctx.strokeStyle = 'rgba(14,28,36,.16)';
  ctx.lineWidth = options.line ?? 1;
  ctx.beginPath();
  for (let k = 1; k < DIM; k++) {
    ctx.moveTo(x + edge(k), y); ctx.lineTo(x + edge(k), y + size);
    ctx.moveTo(x, y + edge(k)); ctx.lineTo(x + size, y + edge(k));
  }
  ctx.stroke();

  ctx.strokeStyle = COLORS.ink;
  ctx.lineWidth = frame;
  ctx.strokeRect(x + frame / 2, y + frame / 2, size - frame, size - frame);

  if (options.labels) {
    const cell = size / DIM;
    ctx.font = `400 ${Math.round(cell * 0.25)}px ${FONT_MONO}`;
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    for (let local = 0; local < DSQ; local++) {
      ctx.fillStyle = bitAt(code, local) ? 'rgba(255,255,255,.55)' : 'rgba(14,28,36,.5)';
      ctx.fillText(local, x + (local % DIM) * cell + cell * 0.14, y + ((local / DIM) | 0) * cell + cell * 0.12);
    }
  }
}

/** A hatch of thin ink lines: the mark of a disconnected block. */
export function hatchPattern(ctx, color = 'rgba(14,28,36,.38)') {
  const tile = document.createElement('canvas');
  const ratio = window.devicePixelRatio || 1;
  tile.width = tile.height = Math.round(6 * ratio);
  const c = tile.getContext('2d');
  c.scale(ratio, ratio);
  c.strokeStyle = color;
  c.lineWidth = 1;
  c.beginPath();
  c.moveTo(-1, 7); c.lineTo(7, -1);
  c.moveTo(-1, 1); c.lineTo(1, -1);
  c.moveTo(5, 7); c.lineTo(7, 5);
  c.stroke();
  const pattern = ctx.createPattern(tile, 'repeat');
  if (pattern.setTransform) pattern.setTransform(new DOMMatrix().scale(1 / ratio));
  return pattern;
}

// ---- letters and numbers made of cells -------------------------------------------------------
// The name of the project and its large numbers are set in a 3x5 face: every letter is as wide
// as a block and is built from the same square cells as the plan.

const GLYPHS = {
  A: '010101111101101', B: '110101110101110', C: '011100100100011', D: '110101101101110',
  E: '111100110100111', I: '111010010010111', J: '001001001101010', K: '101101110101101',
  L: '100100100100111', O: '111101101101111', P: '110101110100100', R: '110101110101101',
  S: '011100010001110', T: '111010010010010',
  0: '111101101101111', 1: '010110010010111', 2: '110001010100111', 3: '110001010001110',
  4: '101101111001001', 5: '111100110001110', 6: '011100111101111', 7: '111001010010010',
  8: '111101111101111', 9: '111101111001110',
  '#': '101111101111101', '×': '000101010101000', '/': '001001010100100', '–': '000000111000000',
};
const NARROW = { '.': '00001', ' ': '00000' };

/** An SVG of a text in the 3x5 face; `cell` is the side of one cell in pixels. */
export function cellText(text, cell, label = text) {
  const gap = Math.max(1, Math.round(cell * 0.14));
  let x = 0, rects = '';
  for (const char of String(text).toUpperCase()) {
    const narrow = NARROW[char];
    const bits = narrow ?? GLYPHS[char];
    if (!bits) continue;
    const width = narrow ? 1 : 3;
    for (let i = 0; i < bits.length; i++) {
      if (bits[i] !== '1') continue;
      rects += `<rect x="${(x + (i % width)) * cell}" y="${((i / width) | 0) * cell}" width="${cell - gap}" height="${cell - gap}"/>`;
    }
    x += width + 1;
  }
  const w = Math.max(0, (x - 1) * cell - gap), h = 5 * cell - gap;
  return `<svg class="cells" role="img" aria-label="${label}" viewBox="0 0 ${w} ${h}" width="${w}" height="${h}" fill="currentColor">${rects}</svg>`;
}

/** Fills every element that has a data-cells attribute with its text in the 3x5 face. */
export function setCellText(node, text, cell = Number(node.dataset.cells) || 6) {
  node.innerHTML = cellText(text, cell);
}

/** A canvas sized in CSS pixels and sharp on high-density screens. */
export function sizeCanvas(canvas, width, height) {
  const ratio = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * ratio);
  canvas.height = Math.round(height * ratio);
  canvas.style.width = `${width}px`;
  canvas.style.height = `${height}px`;
  const ctx = canvas.getContext('2d');
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  return ctx;
}

export function el(tag, attrs = {}, ...children) {
  const node = document.createElement(tag);
  for (const [key, value] of Object.entries(attrs)) {
    if (key === 'class') node.className = value;
    else if (key === 'text') node.textContent = value;
    else if (key.startsWith('on')) node.addEventListener(key.slice(2), value);
    else node.setAttribute(key, value);
  }
  for (const child of children) node.append(child);
  return node;
}

// the name in the header of every page
if (typeof document !== 'undefined') {
  for (const node of document.querySelectorAll('[data-cells]')) {
    if (node.textContent.trim()) setCellText(node, node.textContent.trim());
  }
}
