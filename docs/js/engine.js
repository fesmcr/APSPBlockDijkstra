// Blocked APSP Dijkstra on an 8-neighbour grid — a JavaScript port of the C# library in /src
// (BlockDijkstra.Core) for the 3x3 block. No DOM here: the same file runs in the page, in a
// worker and in Node.
//
// Conventions are those of the C# code:
//   - grid cell id = y * w + x, with y growing upwards; cells[id] = 1 is an obstacle;
//   - "inner" index = position of a free cell in the list of free cells (the matrix index space);
//   - tile code = 9 bits, most significant bit first, over the local ids 0..8,
//     local id 0 is the top-left cell of the tile, 8 the bottom-right one;
//   - next[from * n + to] is the cell before `to` on the path from `from`.

export const DIRECT = 1;
export const DIAGONAL = Math.fround(1.414);

const fr = Math.fround;
const FLOAT_MAX = 3.4028234663852886e38;

// ---------------------------------------------------------------------------------------------
// Tile math
// ---------------------------------------------------------------------------------------------

/** Symmetry permutations of the 3x3 tile: MODS[m][local] = local id in the canonical tile. */
export const MODS = [
  null,
  [0, 3, 6, 1, 4, 7, 2, 5, 8],
  [2, 1, 0, 5, 4, 3, 8, 7, 6],
  [8, 5, 2, 7, 4, 1, 6, 3, 0],
  [6, 7, 8, 3, 4, 5, 0, 1, 2],
  [6, 3, 0, 7, 4, 1, 8, 5, 2],
  [8, 7, 6, 5, 4, 3, 2, 1, 0],
  [2, 5, 8, 1, 4, 7, 0, 3, 6],
];

export const SYMMETRIES = [
  { name: 'identity', axis: null },
  { name: 'mirror, main diagonal', axis: 'diag' },
  { name: 'mirror, vertical axis', axis: 'vertical' },
  { name: 'mirror, anti-diagonal', axis: 'anti' },
  { name: 'mirror, horizontal axis', axis: 'horizontal' },
  { name: 'rotation 90° clockwise', axis: 'cw' },
  { name: 'rotation 180°', axis: 'half' },
  { name: 'rotation 90° counter-clockwise', axis: 'ccw' },
];

const MODS_INVERSE = MODS.map((perm) => {
  if (!perm) return null;
  const inv = new Array(perm.length);
  for (let i = 0; i < perm.length; i++) inv[perm[i]] = i;
  return inv;
});

export const DIM = 3;
export const DSQ = 9;
export const FULL_CODE = 511;

export const UP_IDS = [0, 1, 2];
export const DOWN_IDS = [6, 7, 8];
export const LEFT_IDS = [0, 3, 6];
export const RIGHT_IDS = [2, 5, 8];

export function bitAt(code, local) {
  return (code >> (DSQ - 1 - local)) & 1;
}

/** image[k] = tile bit at perm[k]. */
export function permute(code, perm) {
  let result = 0;
  for (let k = 0; k < DSQ; k++) result = (result << 1) | bitAt(code, perm[k]);
  return result;
}

function borderCode(code, ids) {
  let b = 0;
  for (let i = 0; i < DIM; i++) b = (b << 1) | bitAt(code, ids[i]);
  return b;
}

/** Local all-pairs Dist/Next of one tile configuration (Floyd-Warshall over its 9 cells). */
export function localFloydWarshall(code) {
  const n = DSQ;
  const dist = new Float32Array(n * n).fill(Infinity);
  const next = new Uint8Array(n * n);
  for (let i = 0; i < n * n; i++) next[i] = (i / n) | 0;

  for (let i = 0; i < n; i++) {
    if (bitAt(code, i)) continue;
    const xi = i % DIM, yi = (i / DIM) | 0;
    for (let j = 0; j < n; j++) {
      if (bitAt(code, j)) continue;
      if (i === j) { dist[i * n + j] = 0; continue; }
      const dx = Math.abs(xi - (j % DIM)), dy = Math.abs(yi - ((j / DIM) | 0));
      if ((dx === 1 && dy === 0) || (dx === 0 && dy === 1)) dist[i * n + j] = DIRECT;
      else if (dx === 1 && dy === 1) dist[i * n + j] = DIAGONAL;
    }
  }

  for (let k = 0; k < n; k++) {
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) {
        if (i === j) continue;
        const through = fr(dist[i * n + k] + dist[k * n + j]);
        if (through < dist[i * n + j]) {
          dist[i * n + j] = through;
          next[i * n + j] = next[k * n + j];
        }
      }
    }
  }
  return { dist, next };
}

// ---------------------------------------------------------------------------------------------
// Local Distance Database (LDDB) of the 3x3 block
// ---------------------------------------------------------------------------------------------

function readInts(buffer) {
  const view = new DataView(buffer);
  const count = view.getInt32(0, true);
  const out = new Int32Array(count);
  for (let i = 0; i < count; i++) out[i] = view.getInt32(4 + i * 4, true);
  return out;
}

function readFloats(buffer) {
  const view = new DataView(buffer);
  const count = view.getInt32(0, true);
  const out = new Float32Array(count);
  for (let i = 0; i < count; i++) out[i] = view.getFloat32(4 + i * 4, true);
  return out;
}

function readBytes(buffer) {
  const count = new DataView(buffer).getInt32(0, true);
  return new Uint8Array(buffer, 4, count);
}

export const LDDB_FILES = ['tiles_3x3', 'tiles_mod_3x3', 'tiles_reduced_3x3', 'tiles_dist_3x3', 'tiles_next_3x3'];

export class Lddb {
  /**
   * toReduced: code -> index of the canonical tile; mod: code -> symmetry (0 = canonical itself);
   * reduced: index -> canonical code; dist/next: 81 values per canonical tile.
   */
  constructor(toReduced, mod, reduced, dist, next) {
    this.toReduced = toReduced;
    this.mod = mod;
    this.reduced = reduced;
    this.dist = dist;
    this.next = next;
    this._distCache = new Map();
    this._nextCache = new Map();
  }

  /** From the five binary files of the C# library (int32 count + little-endian payload). */
  static fromBuffers(buffers) {
    return new Lddb(
      readInts(buffers.tiles_3x3),
      readInts(buffers.tiles_mod_3x3),
      readInts(buffers.tiles_reduced_3x3),
      readFloats(buffers.tiles_dist_3x3),
      readBytes(buffers.tiles_next_3x3),
    );
  }

  /** The same tables computed here, as the generator in /src/BlockDijkstra.TileGen does. */
  static generate() {
    const total = 1 << DSQ;
    const toReduced = new Int32Array(total);
    const mod = new Int32Array(total);
    const reduced = [];
    const indexByCode = new Map();
    const dist = [];
    const next = [];

    for (let code = 0; code < total; code++) {
      let canonical = code;
      for (let m = 1; m <= 7; m++) {
        const image = permute(code, MODS[m]);
        if (image < canonical) canonical = image;
      }

      if (canonical === code) {
        toReduced[code] = reduced.length;
        indexByCode.set(code, reduced.length);
        reduced.push(code);
        const local = localFloydWarshall(code);
        dist.push(...local.dist);
        next.push(...local.next);
      } else {
        toReduced[code] = indexByCode.get(canonical);
        for (let m = 1; m <= 7; m++) {
          if (permute(canonical, MODS[m]) === code) { mod[code] = m; break; }
        }
      }
    }

    return new Lddb(toReduced, mod, Int32Array.from(reduced), Float32Array.from(dist), Uint8Array.from(next));
  }

  canonical(code) { return this.reduced[this.toReduced[code]]; }

  /** All codes that are a rotation or a mirror image of this one (the code itself included). */
  orbit(code) {
    const set = new Set([code]);
    for (let m = 1; m <= 7; m++) set.add(permute(code, MODS[m]));
    return [...set].sort((a, b) => a - b);
  }

  /** Local 9x9 distance matrix of a tile code, read from the canonical tile through its symmetry. */
  distMatrix(code) {
    let result = this._distCache.get(code);
    if (result) return result;

    const base = this.toReduced[code] * DSQ * DSQ;
    const perm = MODS[this.mod[code]];
    result = new Float32Array(DSQ * DSQ);
    for (let i = 0; i < DSQ; i++) {
      for (let j = i; j < DSQ; j++) {
        const value = perm ? this.dist[base + perm[i] * DSQ + perm[j]] : this.dist[base + i * DSQ + j];
        result[i * DSQ + j] = result[j * DSQ + i] = value;
      }
    }
    this._distCache.set(code, result);
    return result;
  }

  /** Local 9x9 next matrix of a tile code (values are local ids). */
  nextMatrix(code) {
    let result = this._nextCache.get(code);
    if (result) return result;

    const base = this.toReduced[code] * DSQ * DSQ;
    const m = this.mod[code];
    result = new Uint8Array(DSQ * DSQ);
    if (m === 0) {
      for (let i = 0; i < DSQ * DSQ; i++) result[i] = this.next[base + i];
    } else {
      const perm = MODS[m], inv = MODS_INVERSE[m];
      for (let i = 0; i < DSQ; i++) {
        for (let j = 0; j < DSQ; j++) result[i * DSQ + j] = inv[this.next[base + perm[i] * DSQ + perm[j]]];
      }
    }
    this._nextCache.set(code, result);
    return result;
  }

  /** A tile is disconnected when some free cell cannot reach another free cell inside the tile. */
  isDisconnected(code) {
    const dist = this.distMatrix(code);
    for (let i = 0; i < DSQ; i++) {
      if (bitAt(code, i)) continue;
      for (let j = 0; j < DSQ; j++) {
        if (bitAt(code, j)) continue;
        if (dist[i * DSQ + j] === Infinity) return true;
      }
    }
    return false;
  }

  /** Cells of the local shortest path from one local id to another, both ends included. */
  localPath(code, from, to) {
    const dist = this.distMatrix(code), next = this.nextMatrix(code);
    if (dist[from * DSQ + to] === Infinity) return [];
    const path = [to];
    let current = to, guard = 0;
    while (current !== from && guard++ < DSQ) {
      current = next[from * DSQ + current];
      path.push(current);
    }
    return path.reverse();
  }
}

// ---------------------------------------------------------------------------------------------
// Grid
// ---------------------------------------------------------------------------------------------

export class Grid {
  /** w and h are multiples of 3; cells is a Uint8Array of w*h values, 1 = obstacle. */
  constructor(w, h, cells) {
    if (w % DIM !== 0 || h % DIM !== 0) throw new Error('Grid size must be a multiple of 3.');
    this.w = w;
    this.h = h;
    this.cells = cells;
    this.tilesW = w / DIM;
    this.tilesH = h / DIM;
    this.rebuild();
  }

  /** Rows are given top to bottom, '#' is an obstacle. */
  static fromRows(rows) {
    const h = rows.length, w = rows[0].length;
    const cells = new Uint8Array(w * h);
    for (let r = 0; r < h; r++) {
      for (let x = 0; x < w; x++) if (rows[r][x] === '#') cells[(h - 1 - r) * w + x] = 1;
    }
    return new Grid(w, h, cells);
  }

  rebuild() {
    const { w, h, cells } = this;
    const innerIds = [];
    this.innerIndex = new Int32Array(w * h).fill(-1);
    for (let i = 0; i < cells.length; i++) {
      if (cells[i] === 0) { this.innerIndex[i] = innerIds.length; innerIds.push(i); }
    }
    this.innerIds = Int32Array.from(innerIds);
    this.n = innerIds.length;

    this.tileCodes = new Int32Array(this.tilesW * this.tilesH);
    for (let t = 0; t < this.tileCodes.length; t++) this.tileCodes[t] = this.computeTileCode(t);
  }

  computeTileCode(tileId) {
    const ox = (tileId % this.tilesW) * DIM, oy = ((tileId / this.tilesW) | 0) * DIM;
    let code = 0;
    for (let local = 0; local < DSQ; local++) {
      const px = ox + (local % DIM), py = oy + (DIM - 1 - ((local / DIM) | 0));
      code = (code << 1) | this.cells[py * this.w + px];
    }
    return code;
  }

  tileOfCell(gridId) {
    const x = gridId % this.w, y = (gridId / this.w) | 0;
    return ((y / DIM) | 0) * this.tilesW + ((x / DIM) | 0);
  }

  cellOfTileLocal(tileId, local) {
    const tx = tileId % this.tilesW, ty = (tileId / this.tilesW) | 0;
    return (ty * DIM + (DIM - 1 - ((local / DIM) | 0))) * this.w + tx * DIM + (local % DIM);
  }

  /** The 8 neighbours of every free cell as inner indices (-1 = none), in the order of the C# code. */
  neighbours() {
    if (this._neighbours && this._neighboursFor === this.innerIds) return this._neighbours;
    const { w, h, cells, innerIds, innerIndex, n } = this;
    // down, up, left, right, up-right, up-left, down-left, down-right
    const dx = [0, 0, -1, 1, 1, -1, -1, 1];
    const dy = [-1, 1, 0, 0, 1, 1, -1, -1];
    const out = new Int32Array(n * 8).fill(-1);
    for (let i = 0; i < n; i++) {
      const x = innerIds[i] % w, y = (innerIds[i] / w) | 0;
      for (let k = 0; k < 8; k++) {
        const nx = x + dx[k], ny = y + dy[k];
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
        if (cells[ny * w + nx] === 1) continue;
        out[i * 8 + k] = innerIndex[ny * w + nx];
      }
    }
    this._neighbours = out;
    this._neighboursFor = innerIds;
    return out;
  }
}

// ---------------------------------------------------------------------------------------------
// Classical APSP: one Dijkstra per source cell
// ---------------------------------------------------------------------------------------------

export function classicApsp(grid) {
  const n = grid.n;
  const dist = new Float32Array(n * n).fill(Infinity);
  const next = new Int32Array(n * n);
  for (let i = 0; i < n; i++) next.fill(i, i * n, i * n + n);

  const neighbours = grid.neighbours();
  const visited = new Uint8Array(n);
  // no decrease-key: improved cells are pushed again
  const heapKey = new Float32Array(n * 8 + 2);
  const heapVal = new Int32Array(n * 8 + 2);

  for (let source = 0; source < n; source++) {
    const row = source * n;
    visited.fill(0);
    let size = 0;

    dist[row + source] = 0;
    heapKey[1] = 0; heapVal[1] = source; size = 1;

    while (size > 0) {
      const current = heapVal[1];
      // pop
      const lastKey = heapKey[size], lastVal = heapVal[size];
      size--;
      if (size > 0) {
        let i = 1;
        while (true) {
          let child = i * 2;
          if (child > size) break;
          if (child < size && heapKey[child + 1] < heapKey[child]) child++;
          if (heapKey[child] >= lastKey) break;
          heapKey[i] = heapKey[child]; heapVal[i] = heapVal[child];
          i = child;
        }
        heapKey[i] = lastKey; heapVal[i] = lastVal;
      }

      if (visited[current]) continue;

      const base = dist[row + current];
      for (let k = 0; k < 8; k++) {
        const v = neighbours[current * 8 + k];
        if (v === -1 || visited[v]) continue;
        const candidate = fr(base + (k < 4 ? DIRECT : DIAGONAL));
        if (candidate < dist[row + v]) {
          dist[row + v] = candidate;
          next[row + v] = current;
          // push
          let i = ++size;
          while (i > 1) {
            const parent = i >> 1;
            if (heapKey[parent] <= candidate) break;
            heapKey[i] = heapKey[parent]; heapVal[i] = heapVal[parent];
            i = parent;
          }
          heapKey[i] = candidate; heapVal[i] = v;
        }
      }
      visited[current] = 1;
    }
  }

  return { dist, next, n };
}

// ---------------------------------------------------------------------------------------------
// Floyd-Warshall APSP: the dense baseline, O(n^3)
// ---------------------------------------------------------------------------------------------

/**
 * The same distances once more, and paths of its own: among paths of equal length it keeps the
 * one found through the cell with the smallest index.
 */
export function floydWarshallApsp(grid) {
  const n = grid.n;
  const dist = new Float32Array(n * n).fill(Infinity);
  const next = new Int32Array(n * n);
  for (let i = 0; i < n; i++) next.fill(i, i * n, i * n + n);

  const neighbours = grid.neighbours();
  for (let i = 0; i < n; i++) {
    dist[i * n + i] = 0;
    for (let k = 0; k < 8; k++) {
      const v = neighbours[i * 8 + k];
      if (v !== -1) dist[i * n + v] = k < 4 ? DIRECT : DIAGONAL;
    }
  }

  for (let k = 0; k < n; k++) {
    const kRow = k * n;
    for (let i = 0; i < n; i++) {
      const dik = dist[i * n + k];
      if (dik === Infinity) continue;
      const iRow = i * n;
      for (let j = 0; j < n; j++) {
        const through = fr(dik + dist[kRow + j]);
        if (through < dist[iRow + j]) {
          dist[iRow + j] = through;
          next[iRow + j] = next[kRow + j];
        }
      }
    }
  }

  return { dist, next, n };
}

// ---------------------------------------------------------------------------------------------
// Blocked APSP: a Dijkstra over tiles
// ---------------------------------------------------------------------------------------------

/** Binary heap of tile nodes with update of a priority (the queue of blocks). */
class TileQueue {
  constructor(capacity) {
    this.nodes = new Array(capacity + 2);
    this.count = 0;
  }

  contains(node) { return this.nodes[node.queueIndex] === node; }

  enqueue(node, priority) {
    node.priority = priority;
    this.count++;
    this.nodes[this.count] = node;
    node.queueIndex = this.count;
    this._up(node);
  }

  dequeue() {
    const nodes = this.nodes;
    const top = nodes[1];
    if (this.count === 1) {
      nodes[1] = undefined;
      this.count = 0;
      return top;
    }
    const last = nodes[this.count];
    nodes[1] = last;
    last.queueIndex = 1;
    nodes[this.count] = undefined;
    this.count--;
    this._down(last);
    return top;
  }

  updatePriority(node, priority) {
    node.priority = priority;
    const parent = node.queueIndex >> 1;
    if (parent > 0 && node.priority < this.nodes[parent].priority) this._up(node);
    else this._down(node);
  }

  _up(node) {
    const nodes = this.nodes;
    let index = node.queueIndex;
    while (index > 1) {
      const parent = index >> 1;
      const parentNode = nodes[parent];
      if (parentNode.priority <= node.priority) break;
      nodes[index] = parentNode;
      parentNode.queueIndex = index;
      index = parent;
    }
    nodes[index] = node;
    node.queueIndex = index;
  }

  _down(node) {
    const nodes = this.nodes, count = this.count;
    let index = node.queueIndex;
    while (true) {
      const left = index * 2;
      if (left > count) break;
      const right = left + 1;
      let child;
      if (nodes[left].priority < node.priority) {
        child = right > count || nodes[left].priority < nodes[right].priority ? left : right;
      } else if (right > count) {
        break;
      } else if (nodes[right].priority < node.priority) {
        child = right;
      } else {
        break;
      }
      const childNode = nodes[child];
      nodes[index] = childNode;
      childNode.queueIndex = index;
      index = child;
    }
    nodes[index] = node;
    node.queueIndex = index;
  }

  /** Tiles in the queue, the nearest first. */
  snapshot() {
    const out = [];
    for (let i = 1; i <= this.count; i++) out.push({ tile: this.nodes[i].tileId, priority: this.nodes[i].priority });
    return out.sort((a, b) => a.priority - b.priority);
  }
}

/**
 * For every pair of facing border codes (b1 = side of the current tile, b2 = side of the
 * neighbour): which border cells of the neighbour each free border cell of the current tile
 * steps to, and at what cost. Bit k of a border code is border cell k, most significant first.
 */
function buildBorderCombos() {
  const ln = 1 << DIM, li = DIM - 1;
  const combos = new Array(ln * ln).fill(null);

  for (let i = 0; i < ln; i++) {
    for (let j = 0; j < ln; j++) {
      const combo = new Array(DIM).fill(null);
      let any = false;

      for (let l = 0; l < DIM; l++) {
        if ((i >> (li - l)) & 1) continue;

        const cur = (j >> (li - l)) & 1;
        const prev = l > 0 ? (j >> (li - (l - 1))) & 1 : 1;
        const nxt = l < li ? (j >> (li - (l + 1))) & 1 : 1;
        let pair = null;

        if (l === 0) {
          if (cur === 0 && nxt === 0) pair = { cells: [0, 1], weights: [DIRECT, DIAGONAL] };
          else if (cur === 1 && nxt === 0) pair = { cells: [1], weights: [DIAGONAL] };
          else if (cur === 0 && nxt === 1) pair = { cells: [0], weights: [DIRECT] };
        } else if (l === li) {
          if (prev === 0 && cur === 0) pair = { cells: [li, li - 1], weights: [DIRECT, DIAGONAL] };
          else if (prev === 1 && cur === 0) pair = { cells: [li], weights: [DIRECT] };
          else if (prev === 0 && cur === 1) pair = { cells: [li - 1], weights: [DIAGONAL] };
        } else {
          if (prev === 0 && cur === 0 && nxt === 0) pair = { cells: [l - 1, l, l + 1], weights: [DIAGONAL, DIRECT, DIAGONAL] };
          else if (prev === 1 && cur === 0 && nxt === 0) pair = { cells: [l, l + 1], weights: [DIRECT, DIAGONAL] };
          else if (prev === 0 && cur === 1 && nxt === 0) pair = { cells: [l - 1, l + 1], weights: [DIAGONAL, DIAGONAL] };
          else if (prev === 0 && cur === 0 && nxt === 1) pair = { cells: [l - 1, l], weights: [DIAGONAL, DIRECT] };
          else if (prev === 1 && cur === 1 && nxt === 0) pair = { cells: [l + 1], weights: [DIAGONAL] };
          else if (prev === 1 && cur === 0 && nxt === 1) pair = { cells: [l], weights: [DIRECT] };
          else if (prev === 0 && cur === 1 && nxt === 1) pair = { cells: [l - 1], weights: [DIAGONAL] };
        }

        if (pair) { combo[l] = pair; any = true; }
      }

      combos[i * ln + j] = any ? combo : null;
    }
  }
  return combos;
}

const BORDER_COMBOS = buildBorderCombos();
const BORDER_LN = 1 << DIM;
const SIDE_UP = 0, SIDE_DOWN = 1, SIDE_LEFT = 2, SIDE_RIGHT = 3;

// Order in which a tile looks at its neighbours: [dx, dy, kind, ...].
const TILE_NEIGHBOURS = [
  { dx: 0, dy: -1, name: 'down', side: SIDE_DOWN, facing: SIDE_UP, own: DOWN_IDS, their: UP_IDS },
  { dx: 1, dy: 0, name: 'right', side: SIDE_RIGHT, facing: SIDE_LEFT, own: RIGHT_IDS, their: LEFT_IDS },
  { dx: 0, dy: 1, name: 'up', side: SIDE_UP, facing: SIDE_DOWN, own: UP_IDS, their: DOWN_IDS },
  { dx: -1, dy: 0, name: 'left', side: SIDE_LEFT, facing: SIDE_RIGHT, own: LEFT_IDS, their: RIGHT_IDS },
  { dx: 1, dy: -1, name: 'down-right', corner: 8, theirCorner: 0 },
  { dx: 1, dy: 1, name: 'up-right', corner: 2, theirCorner: 6 },
  { dx: -1, dy: 1, name: 'up-left', corner: 0, theirCorner: 8 },
  { dx: -1, dy: -1, name: 'down-left', corner: 6, theirCorner: 2 },
];

export class BlockedSolver {
  constructor(grid, lddb) {
    this.grid = grid;
    this.lddb = lddb;
    this.n = grid.n;
    this.tilesN = grid.tileCodes.length;
    this.prepareMs = 0;
    this.solveMs = 0;
  }

  /** All pairs: the tile Dijkstra is run once from every tile that has a free cell. */
  run() {
    let t0 = performance.now();
    this.prepare();
    this.prepareMs = performance.now() - t0;

    t0 = performance.now();
    for (let tile = 0; tile < this.tilesN; tile++) {
      if (this.grid.tileCodes[tile] !== FULL_CODE) this.runTile(tile, null);
    }
    this.solveMs = performance.now() - t0;

    return { dist: this.dist, next: this.next, n: this.n };
  }

  prepare() {
    const { grid, lddb, n, tilesN } = this;
    this.dist = new Float32Array(n * n).fill(Infinity);
    this.next = new Int32Array(n * n);
    for (let i = 0; i < n; i++) this.next.fill(i, i * n, i * n + n);

    this.tileInner = new Int32Array(tilesN * DSQ);     // tile * 9 + local -> inner index or -1
    this.tileBorders = new Int32Array(tilesN * 4);     // tile * 4 + side -> 3-bit border code
    this.tileDist = new Array(tilesN);
    this.tileNext = new Array(tilesN);
    this.disconnected = new Uint8Array(tilesN);

    for (let t = 0; t < tilesN; t++) {
      const code = grid.tileCodes[t];
      this.tileDist[t] = lddb.distMatrix(code);
      this.tileNext[t] = lddb.nextMatrix(code);
      this.disconnected[t] = lddb.isDisconnected(code) ? 1 : 0;

      for (let local = 0; local < DSQ; local++) {
        this.tileInner[t * DSQ + local] = grid.innerIndex[grid.cellOfTileLocal(t, local)];
      }

      this.tileBorders[t * 4 + SIDE_UP] = borderCode(code, UP_IDS);
      this.tileBorders[t * 4 + SIDE_DOWN] = borderCode(code, DOWN_IDS);
      this.tileBorders[t * 4 + SIDE_LEFT] = borderCode(code, LEFT_IDS);
      this.tileBorders[t * 4 + SIDE_RIGHT] = borderCode(code, RIGHT_IDS);
    }

    this.visited = new Uint8Array(tilesN);
  }

  /**
   * The tile Dijkstra from one start tile. It fills the rows of all free cells of the start tile.
   * With a trace object, every step is recorded for the step-by-step page.
   */
  runTile(start, trace) {
    const { grid, tilesN } = this;
    const queue = new TileQueue(tilesN);
    const nodeOf = new Array(tilesN);
    this.visited.fill(0);

    this.seed(start);

    const first = { tileId: start, priority: 0, queueIndex: 0 };
    queue.enqueue(first, 0);
    nodeOf[start] = first;

    if (trace) trace.steps.push({ kind: 'seed', tile: start, queue: queue.snapshot(), relax: [], rows: this.snapshotRows(start) });

    while (queue.count > 0) {
      const current = queue.dequeue();
      if (this.visited[current.tileId]) continue;

      const relax = trace ? [] : null;
      const tx = current.tileId % grid.tilesW, ty = (current.tileId / grid.tilesW) | 0;

      for (let k = 0; k < 8; k++) {
        const nb = TILE_NEIGHBOURS[k];
        const nx = tx + nb.dx, ny = ty + nb.dy;
        if (nx < 0 || nx >= grid.tilesW || ny < 0 || ny >= grid.tilesH) continue;
        const neighbour = ny * grid.tilesW + nx;

        if (grid.tileCodes[neighbour] === FULL_CODE) {
          if (relax) relax.push({ tile: neighbour, dir: nb.name, result: 'wall' });
          continue;
        }

        let valid;
        if (k < 4) {
          const b1 = this.tileBorders[current.tileId * 4 + nb.side];
          const b2 = this.tileBorders[neighbour * 4 + nb.facing];
          const borders = BORDER_COMBOS[b1 * BORDER_LN + b2];
          valid = borders !== null;
          if (valid) this.relaxAcrossBorder(start, current.tileId, neighbour, borders, nb.own, nb.their);
        } else {
          valid = this.relaxAcrossCorner(start, current.tileId, neighbour, nb.corner, nb.theirCorner);
        }

        if (!valid) {
          if (relax) relax.push({ tile: neighbour, dir: nb.name, result: 'closed' });
          continue;
        }

        const action = this.addOrUpdateQueue(queue, nodeOf, neighbour, this.minDist, this.isMinimized);
        if (relax) {
          relax.push({
            tile: neighbour, dir: nb.name, result: this.isMinimized ? 'improved' : 'same',
            minDist: this.minDist === FLOAT_MAX ? null : this.minDist, action,
          });
        }
      }

      this.visited[current.tileId] = 1;

      if (trace) {
        trace.steps.push({
          kind: 'expand', tile: current.tileId, priority: current.priority, queue: queue.snapshot(),
          relax, rows: this.snapshotRows(start),
        });
      }
    }
  }

  /** Copies of the distance and next rows of the free cells of the start tile (for the trace). */
  snapshotRows(start) {
    const rows = {};
    for (let local = 0; local < DSQ; local++) {
      const inner = this.tileInner[start * DSQ + local];
      if (inner === -1) continue;
      rows[inner] = {
        dist: this.dist.slice(inner * this.n, inner * this.n + this.n),
        next: this.next.slice(inner * this.n, inner * this.n + this.n),
      };
    }
    return rows;
  }

  /** Seeds the global matrices with the local Dist/Next of the start tile. */
  seed(tile) {
    const { n, dist, next, tileInner } = this;
    const distTile = this.tileDist[tile], nextTile = this.tileNext[tile];

    for (let ci = 0; ci < DSQ; ci++) {
      const innerCi = tileInner[tile * DSQ + ci];
      if (innerCi === -1) continue;
      for (let cj = ci; cj < DSQ; cj++) {
        const innerCj = tileInner[tile * DSQ + cj];
        if (innerCj === -1) continue;

        dist[innerCi * n + innerCj] = dist[innerCj * n + innerCi] = distTile[ci * DSQ + cj];
        next[innerCi * n + innerCj] = tileInner[tile * DSQ + nextTile[ci * DSQ + cj]];
        next[innerCj * n + innerCi] = tileInner[tile * DSQ + nextTile[cj * DSQ + ci]];
      }
    }
  }

  /**
   * For every free cell of the start tile: if stepping over the border improves the distance to
   * a facing border cell of the neighbour, the improvement is propagated to all cells of the
   * neighbour tile through its local distance matrix.
   */
  relaxAcrossBorder(start, cur, neighbour, borders, ownIds, theirIds) {
    const { n, dist, next, tileInner } = this;
    const distN = this.tileDist[neighbour], nextN = this.tileNext[neighbour];
    let minDist = FLOAT_MAX, isMinimized = false;

    for (let l = 0; l < DIM; l++) {
      const pair = borders[l];
      if (pair === null) continue;

      const borderCell = tileInner[cur * DSQ + ownIds[l]];

      for (let bi = 0; bi < pair.cells.length; bi++) {
        const local = theirIds[pair.cells[bi]];
        const neighbourBorderCell = tileInner[neighbour * DSQ + local];
        const step = pair.weights[bi];

        for (let i = 0; i < DSQ; i++) {
          const startCell = tileInner[start * DSQ + i];
          if (startCell === -1) continue;
          const row = startCell * n;

          const toBorder = dist[row + borderCell];
          if (toBorder === Infinity) continue;

          const overBorder = fr(toBorder + step);
          if (overBorder < dist[row + neighbourBorderCell]) {
            dist[row + neighbourBorderCell] = overBorder;
            next[row + neighbourBorderCell] = borderCell;
            if (overBorder < minDist) minDist = overBorder;
            isMinimized = true;
          } else {
            continue;
          }

          for (let j = 0; j < DSQ; j++) {
            if (j === local) continue;
            const cell = tileInner[neighbour * DSQ + j];
            if (cell === -1) continue;

            const candidate = fr(fr(toBorder + distN[local * DSQ + j]) + step);
            if (candidate < dist[row + cell]) {
              dist[row + cell] = candidate;
              next[row + cell] = tileInner[neighbour * DSQ + nextN[local * DSQ + j]];
              isMinimized = true;
            }
          }
        }
      }
    }

    this.minDist = minDist;
    this.isMinimized = isMinimized;
  }

  /** The same relaxation for a diagonal neighbour: one corner cell on each side. */
  relaxAcrossCorner(start, cur, neighbour, ownLocal, theirLocal) {
    const { n, dist, next, tileInner } = this;
    const distN = this.tileDist[neighbour], nextN = this.tileNext[neighbour];
    this.minDist = FLOAT_MAX;
    this.isMinimized = false;

    const borderCell = tileInner[cur * DSQ + ownLocal];
    if (borderCell === -1) return false;
    const neighbourBorderCell = tileInner[neighbour * DSQ + theirLocal];
    if (neighbourBorderCell === -1) return false;

    let minDist = FLOAT_MAX, isMinimized = false;

    for (let i = 0; i < DSQ; i++) {
      const startCell = tileInner[start * DSQ + i];
      if (startCell === -1) continue;
      const row = startCell * n;

      const toBorder = dist[row + borderCell];
      if (toBorder === Infinity) continue;

      const overBorder = fr(toBorder + DIAGONAL);
      if (overBorder < dist[row + neighbourBorderCell]) {
        dist[row + neighbourBorderCell] = overBorder;
        next[row + neighbourBorderCell] = borderCell;
        if (overBorder < minDist) minDist = overBorder;
        isMinimized = true;
      } else {
        continue;
      }

      for (let j = 0; j < DSQ; j++) {
        if (j === theirLocal) continue;
        const cell = tileInner[neighbour * DSQ + j];
        if (cell === -1) continue;

        const candidate = fr(fr(toBorder + distN[theirLocal * DSQ + j]) + DIAGONAL);
        if (candidate < dist[row + cell]) {
          dist[row + cell] = candidate;
          next[row + cell] = tileInner[neighbour * DSQ + nextN[theirLocal * DSQ + j]];
          isMinimized = true;
        }
      }
    }

    this.minDist = minDist;
    this.isMinimized = isMinimized;
    return true;
  }

  /**
   * Puts a neighbour tile into the queue with the smallest distance reached on its border.
   * A tile that was already expanded is opened again when its distances improved (this happens
   * around disconnected tiles).
   */
  addOrUpdateQueue(queue, nodeOf, neighbour, minDist, isMinimized) {
    let node = nodeOf[neighbour];
    if (node) {
      if (isMinimized || node.priority > minDist) {
        const priority = Math.min(minDist, node.priority);
        if (queue.contains(node)) {
          queue.updatePriority(node, priority);
          return 'update';
        }
        queue.enqueue(node, priority);
        this.visited[neighbour] = 0;
        return 'reopen';
      }
      return 'none';
    }

    node = { tileId: neighbour, priority: 0, queueIndex: 0 };
    queue.enqueue(node, minDist);
    nodeOf[neighbour] = node;
    return 'enqueue';
  }
}

export function blockedApsp(grid, lddb) {
  const solver = new BlockedSolver(grid, lddb);
  const result = solver.run();
  result.prepareMs = solver.prepareMs;
  result.solveMs = solver.solveMs;
  return result;
}

/** The recorded steps of the tile Dijkstra from the tile of one cell. */
export function traceBlocked(grid, lddb, startTile) {
  const solver = new BlockedSolver(grid, lddb);
  solver.prepare();
  const trace = { startTile, steps: [] };
  solver.runTile(startTile, trace);
  return trace;
}

// ---------------------------------------------------------------------------------------------
// Paths
// ---------------------------------------------------------------------------------------------

/** Cells of the stored path, from `from` to `to`. Empty when there is no path. */
export function getPath(result, from, to) {
  const { dist, next, n } = result;
  if (from === to) return [from];
  if (dist[from * n + to] === Infinity) return [];
  const path = [];
  let current = to, guard = 0;
  while (current !== from) {
    if (guard++ > n) return [];
    path.push(current);
    current = next[from * n + current];
  }
  path.push(from);
  return path.reverse();
}

/** All cells that lie on any shortest path between two cells (the range of the pair). */
export function rangeCells(result, from, to, epsilon = 1e-3) {
  const { dist, n } = result;
  const total = dist[from * n + to];
  const cells = [];
  if (total === Infinity) return cells;
  for (let v = 0; v < n; v++) {
    const a = dist[from * n + v], b = dist[v * n + to];
    if (a === Infinity || b === Infinity) continue;
    if (Math.abs(a + b - total) <= epsilon) cells.push(v);
  }
  return cells;
}

// ---------------------------------------------------------------------------------------------
// Centralities
// ---------------------------------------------------------------------------------------------

/** Closeness: 1 / sum of the distances to all reachable cells. */
export function closeness(result) {
  const { dist, n } = result;
  const out = new Float32Array(n);
  for (let i = 0; i < n; i++) {
    let sum = 0;
    for (let j = 0; j < n; j++) {
      if (i === j) continue;
      const d = dist[i * n + j];
      if (d !== Infinity) sum = fr(sum + d);
    }
    out[i] = sum > 0 ? fr(1 / sum) : 0;
  }
  return out;
}

/**
 * Betweenness over the one path per pair that the solver stored in its Next matrix.
 * It follows the geometry of these paths, so it is different for different solvers.
 */
export function pathBetweenness(result) {
  const { dist, next, n } = result;
  const bc = new Float32Array(n);
  const delta = new Int32Array(n);
  const keys = new Float64Array(n);

  for (let source = 0; source < n; source++) {
    const row = source * n;
    delta.fill(0);

    let count = 0;
    for (let j = 0; j < n; j++) {
      const d = dist[row + j];
      // distance and cell id packed into one number, so that a plain numeric sort orders them
      if (d !== Infinity) keys[count++] = Math.round(d * 1024) * 65536 + j;
    }
    const sorted = keys.subarray(0, count).sort();

    // from the farthest cell to the nearest, pushing the counts towards the source
    for (let c = count - 1; c >= 0; c--) {
      const cell = sorted[c] % 65536;
      delta[next[row + cell]] += 1 + delta[cell];
      bc[cell] += delta[cell];
    }
  }
  return bc;
}

/**
 * Betweenness by Brandes (2001): every pair shares 1 among all its equal shortest paths. The paths
 * are read from the distances: a cell u comes before v on a shortest path from s when
 * d(s,u) + w(u,v) = d(s,v).
 */
export function brandesBetweenness(grid, result, epsilon = 1e-3) {
  const { dist, n } = result;
  const neighbours = grid.neighbours();
  const bc = new Float64Array(n), sigma = new Float64Array(n), delta = new Float64Array(n);
  const keys = new Float64Array(n);
  for (let s = 0; s < n; s++) {
    const row = s * n;
    let count = 0;
    for (let j = 0; j < n; j++) if (dist[row + j] !== Infinity) keys[count++] = Math.round(dist[row + j] * 1024) * 65536 + j;
    const sorted = keys.subarray(0, count).sort();
    const before = (v, k) => {
      const u = neighbours[v * 8 + k];
      return u !== -1 && Math.abs(dist[row + u] + (k < 4 ? DIRECT : DIAGONAL) - dist[row + v]) <= epsilon ? u : -1;
    };
    sigma.fill(0); delta.fill(0);
    sigma[s] = 1;
    // nearer cells first: the number of shortest paths from the source to every cell
    for (let c = 0; c < count; c++) {
      const v = sorted[c] % 65536;
      if (v === s) continue;
      for (let k = 0; k < 8; k++) { const u = before(v, k); if (u !== -1) sigma[v] += sigma[u]; }
    }
    // farther cells first: every cell passes its share back along these paths
    for (let c = count - 1; c >= 0; c--) {
      const v = sorted[c] % 65536;
      if (v === s) continue;
      for (let k = 0; k < 8; k++) { const u = before(v, k); if (u !== -1) delta[u] += sigma[u] / sigma[v] * (1 + delta[v]); }
      bc[v] += delta[v];
    }
  }
  return bc;
}

function popCount(x) {
  x -= (x >>> 1) & 0x55555555;
  x = (x & 0x33333333) + ((x >>> 2) & 0x33333333);
  x = (x + (x >>> 4)) & 0x0f0f0f0f;
  return Math.imul(x, 0x01010101) >>> 24;
}

/**
 * Betweenness by overlapping ranges: every pair adds 1 to each cell between its ends that lies
 * on any of its shortest paths. Needs distances only, so it is the same for both solvers.
 */
export function rangeBetweenness(grid, result, epsilon = 1e-3) {
  const { dist, n } = result;
  const neighbours = grid.neighbours();
  const words = (n + 31) >> 5;
  const bc = new Float32Array(n);
  const reach = new Uint32Array(n * words);   // reach[v] = cells behind v on shortest paths from the source
  const keys = new Float64Array(n);

  for (let s = 0; s < n; s++) {
    const row = s * n;
    let count = 0;
    for (let j = 0; j < n; j++) {
      const d = dist[row + j];
      if (d !== Infinity) keys[count++] = Math.round(d * 1024) * 65536 + j;
    }
    const sorted = keys.subarray(0, count).sort();

    // farther cells first: their sets are ready when a nearer cell collects them
    for (let c = count - 1; c >= 0; c--) {
      const v = sorted[c] % 65536;
      const vBase = v * words;
      reach.fill(0, vBase, vBase + words);
      const dv = dist[row + v];

      for (let k = 0; k < 8; k++) {
        const child = neighbours[v * 8 + k];
        if (child === -1) continue;
        const dc = dist[row + child];
        if (dc === Infinity) continue;
        if (Math.abs(dc - (dv + (k < 4 ? DIRECT : DIAGONAL))) > epsilon) continue;

        const cBase = child * words;
        for (let w = 0; w < words; w++) reach[vBase + w] |= reach[cBase + w];
        reach[vBase + (child >> 5)] |= 1 << (child & 31);
      }

      if (v === s) continue;
      let total = 0;
      for (let w = 0; w < words; w++) total += popCount(reach[vBase + w]);
      bc[v] += total;
    }
  }
  return bc;
}

// ---------------------------------------------------------------------------------------------
// Any-angle paths, drawn back into the grid by Bresenham's line
// ---------------------------------------------------------------------------------------------

/**
 * Shortest paths that may run at any angle between cell centres. Two cells see each other when
 * every cell of Bresenham's line between them is free. A path bends only at corner cells of the
 * obstacles, so the search runs on the graph of these corners.
 */
export class AnyAngle {
  constructor(grid) {
    this.grid = grid;
    const { w, h, cells, innerIds, n } = grid;
    this.n = n;
    const xs = this.xs = new Int32Array(n), ys = this.ys = new Int32Array(n);
    for (let i = 0; i < n; i++) { xs[i] = innerIds[i] % w; ys[i] = (innerIds[i] / w) | 0; }
    const free = (x, y) => x >= 0 && x < w && y >= 0 && y < h && cells[y * w + x] === 0;

    // visibility between all pairs of free cells; the line is always walked from the smaller id
    const vis = this.vis = new Uint8Array(n * n);
    for (let a = 0; a < n; a++) {
      vis[a * n + a] = 1;
      for (let b = a + 1; b < n; b++) {
        let x = xs[a], y = ys[a];
        const x1 = xs[b], y1 = ys[b];
        const dx = Math.abs(x1 - x), sx = x < x1 ? 1 : -1;
        const dy = -Math.abs(y1 - y), sy = y < y1 ? 1 : -1;
        let err = dx + dy, clear = true;
        while (x !== x1 || y !== y1) {
          const e2 = 2 * err;
          if (e2 >= dy) { err += dy; x += sx; }
          if (e2 <= dx) { err += dx; y += sy; }
          if (cells[y * w + x] === 1) { clear = false; break; }
        }
        if (clear) vis[a * n + b] = vis[b * n + a] = 1;
      }
    }

    // corner cells, where a path may bend: the cells around a convex corner of an obstacle.
    // In the 2x2 block towards a diagonal neighbour, either only the diagonal cell is an obstacle,
    // or the diagonal cell is free and a side cell is an obstacle (a diagonal step cuts this corner).
    const corners = [];
    const cornerIndex = this.cornerIndex = new Int32Array(n).fill(-1);
    for (let i = 0; i < n; i++) {
      const x = xs[i], y = ys[i];
      let corner = false;
      for (const [dx, dy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
        const inside = x + dx >= 0 && x + dx < w && y + dy >= 0 && y + dy < h;
        const diagonal = free(x + dx, y + dy), sideA = free(x + dx, y), sideB = free(x, y + dy);
        if (inside && !diagonal && sideA && sideB) corner = true;
        if (diagonal && (!sideA || !sideB)) corner = true;
      }
      if (corner) { cornerIndex[i] = corners.length; corners.push(i); }
    }
    this.corners = corners;
    const K = this.K = corners.length;

    // all-pairs distances between the corners (Floyd-Warshall), with the corner before the target
    const d = this.cornerDist = new Float64Array(K * K).fill(Infinity);
    const pred = this.cornerPred = new Int32Array(K * K).fill(-1);
    for (let a = 0; a < K; a++) {
      d[a * K + a] = 0;
      for (let b = a + 1; b < K; b++) {
        if (!vis[corners[a] * n + corners[b]]) continue;
        d[a * K + b] = d[b * K + a] = this.euclid(corners[a], corners[b]);
        pred[a * K + b] = a;
        pred[b * K + a] = b;
      }
    }
    for (let k = 0; k < K; k++) {
      for (let a = 0; a < K; a++) {
        const ak = d[a * K + k];
        if (ak === Infinity) continue;
        for (let b = 0; b < K; b++) {
          const through = ak + d[k * K + b];
          if (through < d[a * K + b] - 1e-9) {
            d[a * K + b] = through;
            pred[a * K + b] = pred[k * K + b];
          }
        }
      }
    }

    // for every cell: the corners it sees, and how far they are
    this.seenCorners = new Array(n);
    this.seenDist = new Array(n);
    for (let i = 0; i < n; i++) {
      const seen = [], far = [];
      for (let c = 0; c < K; c++) {
        if (vis[i * n + corners[c]]) { seen.push(c); far.push(this.euclid(i, corners[c])); }
      }
      this.seenCorners[i] = Int32Array.from(seen);
      this.seenDist[i] = Float64Array.from(far);
    }

    this._tree = null;
  }

  euclid(a, b) {
    const dx = this.xs[a] - this.xs[b], dy = this.ys[a] - this.ys[b];
    return Math.sqrt(dx * dx + dy * dy);
  }

  /**
   * The tree of any-angle shortest paths from one cell: for every corner its distance and the
   * point before it (a corner, or -1 for the source itself).
   */
  tree(s) {
    if (this._tree && this._tree.source === s) return this._tree;
    const { K, cornerDist, cornerPred } = this;
    const dist = new Float64Array(K).fill(Infinity);
    const parent = new Int32Array(K).fill(-2);
    const seen = this.seenCorners[s], far = this.seenDist[s];

    for (let i = 0; i < seen.length; i++) {
      const a = seen[i], direct = far[i], base = a * K;
      for (let c = 0; c < K; c++) {
        const total = direct + cornerDist[base + c];
        if (total < dist[c] - 1e-9) {
          dist[c] = total;
          parent[c] = a === c ? -1 : cornerPred[base + c];
        }
      }
    }
    this._tree = { source: s, dist, parent };
    return this._tree;
  }

  /**
   * The corner before `t` on the path from the source of a tree: -1 when the source sees `t`,
   * -2 when the corner graph does not reach `t`.
   */
  lastCorner(tree, t) {
    if (this.vis[tree.source * this.n + t]) return -1;

    const own = this.cornerIndex[t];
    if (own !== -1) return tree.dist[own] === Infinity ? -2 : tree.parent[own];

    const seen = this.seenCorners[t], far = this.seenDist[t];
    let best = -2, bestDist = Infinity;
    for (let i = 0; i < seen.length; i++) {
      const total = tree.dist[seen[i]] + far[i];
      if (total < bestDist - 1e-9) { bestDist = total; best = seen[i]; }
    }
    return best;
  }

  /** The any-angle path between two cells as the cells where it starts, bends and ends. */
  path(s, t) {
    if (s === t) return [s];
    const tree = this.tree(s);
    let corner = this.lastCorner(tree, t);
    if (corner === -2) return [];
    const points = [t];
    while (corner >= 0) {
      points.push(this.corners[corner]);
      corner = tree.parent[corner];
    }
    points.push(s);
    return points.reverse();
  }

  /** Adds `weight` to the cells of the line between two cells, without the first and/or the last. */
  addLine(bc, a, b, weight, skipA, skipB) {
    const { grid, xs, ys } = this;
    const lo = Math.min(a, b), hi = Math.max(a, b);
    let x = xs[lo], y = ys[lo];
    const x1 = xs[hi], y1 = ys[hi];
    const dx = Math.abs(x1 - x), sx = x < x1 ? 1 : -1;
    const dy = -Math.abs(y1 - y), sy = y < y1 ? 1 : -1;
    let err = dx + dy;
    const w = grid.w, innerIndex = grid.innerIndex;
    while (x !== x1 || y !== y1) {
      const e2 = 2 * err;
      if (e2 >= dy) { err += dy; x += sx; }
      if (e2 <= dx) { err += dx; y += sy; }
      if (x !== x1 || y !== y1) bc[innerIndex[y * w + x]] += weight;
    }
    if (a !== b) {
      if (!skipA) bc[a] += weight;
      if (!skipB) bc[b] += weight;
    }
  }

  /**
   * Betweenness over the any-angle paths drawn into the grid: every pair adds 1 to each cell
   * between its ends that its line passes. `fallback` (an APSP result) gives a grid path for the
   * rare pair that the corner graph does not connect.
   */
  betweenness(fallback) {
    const { n, K, corners } = this;
    const bc = new Float32Array(n);
    const through = new Float64Array(K);
    const order = new Int32Array(K);

    for (let s = 0; s < n; s++) {
      const tree = this.tree(s);
      through.fill(0);

      for (let t = 0; t < n; t++) {
        if (t === s) continue;
        const corner = this.lastCorner(tree, t);
        if (corner === -1) {
          this.addLine(bc, s, t, 1, true, true);
        } else if (corner >= 0) {
          this.addLine(bc, corners[corner], t, 1, true, true);
          through[corner] += 1;
        } else if (fallback && fallback.dist[s * n + t] !== Infinity) {
          const path = getPath(fallback, s, t);
          for (let i = 1; i < path.length - 1; i++) bc[path[i]] += 1;
        }
      }

      // corners from the farthest to the nearest: each hands its count of paths to the point before it
      let count = 0;
      for (let c = 0; c < K; c++) if (tree.dist[c] !== Infinity) order[count++] = c;
      const sorted = order.subarray(0, count).sort((a, b) => tree.dist[b] - tree.dist[a]);
      for (let i = 0; i < count; i++) {
        const c = sorted[i];
        if (through[c] === 0) continue;
        const parent = tree.parent[c];
        if (parent === -1) {
          this.addLine(bc, s, corners[c], through[c], true, false);
        } else {
          this.addLine(bc, corners[parent], corners[c], through[c], true, false);
          through[parent] += through[c];
        }
      }
    }
    return bc;
  }
}

// ---------------------------------------------------------------------------------------------
// Block A* with an any-angle database (Yap, Burch, Holte and Schaeffer 2011, section 4)
// ---------------------------------------------------------------------------------------------
//
// This is the search that the blocks come from: one path between two points, not all pairs.
// In its any-angle form it works on the vertices of the grid (the corners of the cells), while the
// obstacles are still cells. A block of 3x3 cells has 4x4 vertices; the 12 of them on its border
// are shared with the neighbour blocks. The database holds, for every pattern of walls, the
// length of the shortest any-angle path inside the block between its vertices, with the points
// where this path bends. The search itself is A* over blocks.
//
// The paper does not say how the local paths are found. Here two points of a block see each other
// when the segment between them does not enter a wall cell, and the local paths are the shortest
// paths over these segments. A segment along a grid line needs a free cell of the block beside it.

const VERTS = DIM + 1;
const VSQ = VERTS * VERTS;

/** Local ids of the vertices on the border of a block, and the place of each in that list. */
const BORDER_VERTICES = [];
const BORDER_PLACE = new Int32Array(VSQ).fill(-1);
for (let v = 0; v < VSQ; v++) {
  const vx = v % VERTS, vy = (v / VERTS) | 0;
  if (vx === 0 || vx === DIM || vy === 0 || vy === DIM) { BORDER_PLACE[v] = BORDER_VERTICES.length; BORDER_VERTICES.push(v); }
}
const BORDER_COUNT = BORDER_VERTICES.length;

/** Is the cell (lx, ly) of a block a wall? ly grows upwards, as on the plan. Outside the block: null. */
function localWall(code, lx, ly) {
  if (lx < 0 || lx >= DIM || ly < 0 || ly >= DIM) return null;
  return bitAt(code, (DIM - 1 - ly) * DIM + lx) === 1;
}

/** Does the segment stay out of the wall cells of the block? */
function segmentClear(code, x0, y0, x1, y1) {
  const dx = x1 - x0, dy = y1 - y0;

  for (let cy = 0; cy < DIM; cy++) {
    for (let cx = 0; cx < DIM; cx++) {
      if (!localWall(code, cx, cy)) continue;
      // the part of the segment inside the closed cell (Liang-Barsky)
      let t0 = 0, t1 = 1, outside = false;
      const p = [-dx, dx, -dy, dy], q = [x0 - cx, cx + 1 - x0, y0 - cy, cy + 1 - y0];
      for (let i = 0; i < 4 && !outside; i++) {
        if (p[i] === 0) { if (q[i] < 0) outside = true; continue; }
        const t = q[i] / p[i];
        if (p[i] < 0) { if (t > t0) t0 = t; } else if (t < t1) t1 = t;
        if (t0 > t1) outside = true;
      }
      if (outside || t1 - t0 < 1e-9) continue;
      // it is blocked when this part runs through the inside of the cell, not along its edge
      const mx = x0 + dx * (t0 + t1) / 2, my = y0 + dy * (t0 + t1) / 2;
      if (mx > cx + 1e-9 && mx < cx + 1 - 1e-9 && my > cy + 1e-9 && my < cy + 1 - 1e-9) return false;
    }
  }

  // along a grid line: every unit of it needs a free cell of this block on one side
  const free = (lx, ly) => localWall(code, lx, ly) === false;
  if (dy === 0 && Number.isInteger(y0)) {
    for (let x = Math.min(x0, x1); x < Math.max(x0, x1); x++) if (!free(x, y0) && !free(x, y0 - 1)) return false;
  } else if (dx === 0 && Number.isInteger(x0)) {
    for (let y = Math.min(y0, y1); y < Math.max(y0, y1); y++) if (!free(x0, y) && !free(x0 - 1, y)) return false;
  }
  return true;
}

const anyAngleTables = new Map();

/**
 * The any-angle table of a block pattern: the distances between its 16 vertices inside the block,
 * and for every pair the vertex before the target (the points where the path bends).
 */
export function anyAngleTable(code) {
  let table = anyAngleTables.get(code);
  if (table) return table;

  const dist = new Float64Array(VSQ * VSQ).fill(Infinity);
  const next = new Int32Array(VSQ * VSQ);
  for (let a = 0; a < VSQ; a++) {
    next.fill(a, a * VSQ, a * VSQ + VSQ);
    dist[a * VSQ + a] = 0;
    for (let b = a + 1; b < VSQ; b++) {
      const ax = a % VERTS, ay = (a / VERTS) | 0, bx = b % VERTS, by = (b / VERTS) | 0;
      if (!segmentClear(code, ax, ay, bx, by)) continue;
      dist[a * VSQ + b] = dist[b * VSQ + a] = Math.hypot(ax - bx, ay - by);
    }
  }
  for (let k = 0; k < VSQ; k++) {
    for (let a = 0; a < VSQ; a++) {
      const ak = dist[a * VSQ + k];
      if (ak === Infinity) continue;
      for (let b = 0; b < VSQ; b++) {
        const through = ak + dist[k * VSQ + b];
        if (through < dist[a * VSQ + b] - 1e-12) {
          dist[a * VSQ + b] = through;
          next[a * VSQ + b] = next[k * VSQ + b];
        }
      }
    }
  }

  table = { dist, next };
  anyAngleTables.set(code, table);
  return table;
}

/** From a point inside a block to all its vertices: the distance and the first vertex on the way. */
function fromPoint(code, px, py) {
  const { dist } = anyAngleTable(code);
  const out = new Float64Array(VSQ).fill(Infinity);
  const first = new Int32Array(VSQ).fill(-1);
  for (let u = 0; u < VSQ; u++) {
    const ux = u % VERTS, uy = (u / VERTS) | 0;
    if (!segmentClear(code, px, py, ux, uy)) continue;
    const direct = Math.hypot(px - ux, py - uy);
    for (let v = 0; v < VSQ; v++) {
      const total = direct + dist[u * VSQ + v];
      if (total < out[v] - 1e-12) { out[v] = total; first[v] = u; }
    }
  }
  return { dist: out, first };
}

/** The vertices of the local path between two vertices of a block, both ends included. */
function localVertexPath(code, from, to) {
  const { next } = anyAngleTable(code);
  const path = [to];
  let current = to, guard = 0;
  while (current !== from && guard++ < VSQ) {
    current = next[from * VSQ + current];
    path.push(current);
  }
  return path.reverse();
}

/**
 * Block A* between the centres of two free cells. Returns the path as points [x, y] in cell
 * units (a vertex has whole coordinates, the centre of a cell halves), its length and the number
 * of expanded blocks; null when there is no path.
 */
export function blockAStar(grid, fromId, toId) {
  const { w, h, tilesW, tilesH, tileCodes } = grid;
  const vw = w + 1;
  const sx = (fromId % w) + 0.5, sy = ((fromId / w) | 0) + 0.5;
  const gx = (toId % w) + 0.5, gy = ((toId / w) | 0) + 0.5;
  const startBlock = grid.tileOfCell(fromId), goalBlock = grid.tileOfCell(toId);

  const originX = (block) => (block % tilesW) * DIM, originY = (block) => ((block / tilesW) | 0) * DIM;
  const globalVertex = (block, local) => (originY(block) + ((local / VERTS) | 0)) * vw + originX(block) + (local % VERTS);
  const heuristic = (vertex) => Math.hypot((vertex % vw) - gx, ((vertex / vw) | 0) - gy);

  const g = new Float64Array(vw * (h + 1)).fill(Infinity);
  const parent = new Int32Array(g.length).fill(-1);        // the vertex before this one; -2: the start point
  const parentBlock = new Int32Array(g.length).fill(-1);   // the block that the way from the parent runs through
  const heapValue = new Float64Array(tileCodes.length).fill(Infinity);
  const seen = new Float64Array(tileCodes.length * BORDER_COUNT).fill(Infinity);   // g at the last expansion
  const open = new Set();

  // init(start) and init(goal): the local paths between the point and the border of its block
  const start = fromPoint(tileCodes[startBlock], sx - originX(startBlock), sy - originY(startBlock));
  const goal = fromPoint(tileCodes[goalBlock], gx - originX(goalBlock), gy - originY(goalBlock));
  for (const local of BORDER_VERTICES) {
    if (start.dist[local] === Infinity) continue;
    const vertex = globalVertex(startBlock, local);
    g[vertex] = start.dist[local];
    parent[vertex] = -2;
    heapValue[startBlock] = Math.min(heapValue[startBlock], g[vertex] + heuristic(vertex));
  }
  open.add(startBlock);

  let length = Infinity, goalVertex = -1;
  let direct = null;   // both points in one block: the path that does not leave it
  if (startBlock === goalBlock) {
    const code = tileCodes[startBlock], ox = originX(startBlock), oy = originY(startBlock);
    if (segmentClear(code, sx - ox, sy - oy, gx - ox, gy - oy)) {
      length = Math.hypot(sx - gx, sy - gy);
      direct = [];
    } else {
      for (let v = 0; v < VSQ; v++) {
        if (start.dist[v] + goal.dist[v] < length - 1e-12) { length = start.dist[v] + goal.dist[v]; direct = [v]; }
      }
    }
  }

  let expanded = 0;
  while (open.size > 0) {
    let current = -1;
    for (const block of open) if (current === -1 || heapValue[block] < heapValue[current]) current = block;
    if (heapValue[current] >= length) break;
    open.delete(current);
    heapValue[current] = Infinity;
    expanded++;

    // the ingress vertices: those of its border that changed since the block was expanded last
    const table = anyAngleTable(tileCodes[current]);
    const ingress = [];
    for (let i = 0; i < BORDER_COUNT; i++) {
      if (g[globalVertex(current, BORDER_VERTICES[i])] < seen[current * BORDER_COUNT + i] - 1e-12) ingress.push(BORDER_VERTICES[i]);
    }

    if (current === goalBlock) {
      for (const y of ingress) {
        const total = g[globalVertex(current, y)] + goal.dist[y];
        if (total < length - 1e-12) { length = total; goalVertex = globalVertex(current, y); direct = null; }
      }
    }

    // through the table of the block to all vertices of its border
    for (const x of BORDER_VERTICES) {
      const vertex = globalVertex(current, x);
      for (const y of ingress) {
        const total = g[globalVertex(current, y)] + table.dist[y * VSQ + x];
        if (total < g[vertex] - 1e-12) {
          g[vertex] = total;
          parent[vertex] = globalVertex(current, y);
          parentBlock[vertex] = current;
        }
      }
    }
    for (let i = 0; i < BORDER_COUNT; i++) seen[current * BORDER_COUNT + i] = g[globalVertex(current, BORDER_VERTICES[i])];

    // a vertex of the border is a vertex of the neighbours too: they are opened by the values new to them
    const tx = current % tilesW, ty = (current / tilesW) | 0;
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        const nx = tx + dx, ny = ty + dy;
        if ((dx === 0 && dy === 0) || nx < 0 || nx >= tilesW || ny < 0 || ny >= tilesH) continue;
        const neighbour = ny * tilesW + nx;
        if (tileCodes[neighbour] === FULL_CODE) continue;

        let best = Infinity;
        for (let i = 0; i < BORDER_COUNT; i++) {
          const local = BORDER_VERTICES[i];
          // the same vertex in the frame of the block that is expanded
          const cx = (local % VERTS) + dx * DIM, cy = ((local / VERTS) | 0) + dy * DIM;
          if (cx < 0 || cx > DIM || cy < 0 || cy > DIM) continue;
          const vertex = globalVertex(neighbour, local);
          if (g[vertex] < seen[neighbour * BORDER_COUNT + i] - 1e-12) best = Math.min(best, g[vertex] + heuristic(vertex));
        }
        if (best < heapValue[neighbour]) {
          heapValue[neighbour] = best;
          open.add(neighbour);
        }
      }
    }
  }

  if (length === Infinity) return null;

  // the path, from the goal back to the start
  const points = [[gx, gy]];
  const push = (block, local) => points.push([originX(block) + (local % VERTS), originY(block) + ((local / VERTS) | 0)]);
  const pushLocalPath = (block, from, to) => {   // the bends between two vertices of a block, `to` itself left out
    const path = localVertexPath(tileCodes[block], from, to);
    for (let i = path.length - 2; i >= 0; i--) push(block, path[i]);
  };
  const localOf = (block, vertex) => ((((vertex / vw) | 0) - originY(block)) * VERTS) + (vertex % vw) - originX(block);

  if (direct) {
    if (direct.length) {
      const v = direct[0];
      push(goalBlock, v);
      if (goal.first[v] !== v) { points.pop(); push(goalBlock, goal.first[v]); pushLocalPath(goalBlock, v, goal.first[v]); }
      if (start.first[v] !== v) pushLocalPath(startBlock, start.first[v], v);
    }
  } else {
    // from the goal to the vertex where the path enters its block
    let local = localOf(goalBlock, goalVertex);
    push(goalBlock, goal.first[local]);
    if (goal.first[local] !== local) pushLocalPath(goalBlock, local, goal.first[local]);

    let vertex = goalVertex, guard = 0;
    while (parent[vertex] !== -2 && guard++ < g.length) {
      const block = parentBlock[vertex];
      pushLocalPath(block, localOf(block, parent[vertex]), localOf(block, vertex));
      vertex = parent[vertex];
    }
    local = localOf(startBlock, vertex);
    if (start.first[local] !== local) pushLocalPath(startBlock, start.first[local], local);
  }
  points.push([sx, sy]);
  points.reverse();

  // the same point twice in a row says nothing
  const path = points.filter((p, i) => i === 0 || p[0] !== points[i - 1][0] || p[1] !== points[i - 1][1]);
  return { points: path, length, expanded };
}
