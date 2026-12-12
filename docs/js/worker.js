// The solvers run here, away from the page, so that drawing stays smooth.
// Messages in:  init { buffers }, solve { id, w, h, cells, a, b }, paths { id, a, b }
// Messages out: one message per finished part, each with the id of its solve.

import {
  Lddb, Grid, classicApsp, blockedApsp, closeness, pathBetweenness, brandesBetweenness, rangeBetweenness,
  AnyAngle, getPath, rangeCells, floydWarshallApsp, blockAStar,
} from './engine.js';

const FLOYD_WARSHALL_LIMIT = 1600;   // free cells

let lddb = null;
let state = null;   // the last solved grid with its results

function toGridIds(grid, inner) {
  return Int32Array.from(inner, (i) => grid.innerIds[i]);
}

function maxAbsDiff(a, b) {
  let max = 0;
  for (let i = 0; i < a.length; i++) {
    if (a[i] === b[i]) continue;
    if (a[i] === Infinity || b[i] === Infinity) return Infinity;
    const diff = Math.abs(a[i] - b[i]);
    if (diff > max) max = diff;
  }
  return max;
}

function sendPaths(id, a, b) {
  if (!state || state.id !== id) return;
  const { grid, blocked, classic } = state;
  const from = grid.innerIndex[a], to = grid.innerIndex[b];
  if (from === -1 || to === -1 || from === undefined || to === undefined) return;

  const message = { type: 'paths', id, a, b };
  if (blocked) {
    message.blocked = toGridIds(grid, getPath(blocked, from, to));
    message.blockedBack = toGridIds(grid, getPath(blocked, to, from));
    message.range = toGridIds(grid, rangeCells(blocked, from, to));
    message.length = blocked.dist[from * grid.n + to];
  }
  if (classic) {
    message.classic = toGridIds(grid, getPath(classic, from, to));
    message.classicBack = toGridIds(grid, getPath(classic, to, from));
  }
  if (state.anyAngle) message.anyAngle = toGridIds(grid, state.anyAngle.path(from, to));
  if (state.fw) {
    message.fw = toGridIds(grid, getPath(state.fw, from, to));
    message.fwBack = toGridIds(grid, getPath(state.fw, to, from));
  }

  // Block A* looks for this one path only, so it runs anew for every pair of marks
  const found = blockAStar(grid, a, b);
  if (found) {
    message.blockAStar = Float32Array.from(found.points.flat());
    message.blockAStarLength = found.length;
  }
  postMessage(message);
}

function solve({ id, w, h, cells, a, b }) {
  const grid = new Grid(w, h, cells);
  state = { id, grid, a, b };
  const n = grid.n;
  if (n === 0) { postMessage({ type: 'done', id }); return; }

  // the blocked solver first: it is the one the page is about
  const blocked = blockedApsp(grid, lddb);
  state.blocked = blocked;
  postMessage({
    type: 'blocked', id, n, solveMs: blocked.solveMs, prepareMs: blocked.prepareMs,
    closeness: closeness(blocked), bcBlocked: pathBetweenness(blocked),
  });
  sendPaths(id, a, b);

  const classic = classicApsp(grid);
  state.classic = classic;
  postMessage({
    type: 'classic', id, maxDiff: maxAbsDiff(classic.dist, blocked.dist),
    bcClassic: pathBetweenness(classic),
  });
  postMessage({ type: 'layer', id, name: 'bcBrandes', values: brandesBetweenness(grid, classic) });

  state.anyAngle = new AnyAngle(grid);
  sendPaths(id, state.a, state.b);
  postMessage({ type: 'layer', id, name: 'bcAny', values: state.anyAngle.betweenness(classic) });

  postMessage({ type: 'timing', id, ...measure(grid) });

  postMessage({ type: 'layer', id, name: 'bcRange', values: rangeBetweenness(grid, classic) });

  // Floyd-Warshall is cubic, so it comes last and is left out on the largest plans
  if (n <= FLOYD_WARSHALL_LIMIT) {
    state.fw = floydWarshallApsp(grid);
    postMessage({ type: 'layer', id, name: 'bcFw', values: pathBetweenness(state.fw) });
    sendPaths(id, state.a, state.b);
  } else {
    postMessage({ type: 'skipped', id, name: 'bcFw' });
  }
  postMessage({ type: 'done', id });
}

/**
 * Times of the two solvers on one grid. A single run is noisy: the first runs are slow until the
 * browser has compiled the code, and a pause of the memory manager can fall into any run. So the
 * solvers run in turn several times, and the best time of each is taken.
 */
function measure(grid) {
  const started = performance.now();
  let classicMs = Infinity, blockedMs = Infinity, runs = 0;
  while (runs < 3 || (runs < 7 && performance.now() - started < 1500)) {
    const t0 = performance.now();
    classicApsp(grid);
    classicMs = Math.min(classicMs, performance.now() - t0);

    const blocked = blockedApsp(grid, lddb);
    blockedMs = Math.min(blockedMs, blocked.solveMs + blocked.prepareMs);
    runs++;
  }
  return { classicMs, blockedMs, runs };
}

onmessage = (event) => {
  const message = event.data;
  if (message.type === 'init') {
    lddb = message.buffers ? Lddb.fromBuffers(message.buffers) : Lddb.generate();
  } else if (message.type === 'solve') {
    solve(message);
  } else if (message.type === 'paths') {
    if (state) { state.a = message.a; state.b = message.b; }
    sendPaths(message.id, message.a, message.b);
  }
};
