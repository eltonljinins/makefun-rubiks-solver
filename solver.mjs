// A two-phase (Kociemba) solver in the min2phase style: full corner- and edge-permutation coordinates in
// phase 2, queue-BFS pruning tables built at startup (including the joint twist/flip table), and a
// total-length optimising search: phase 1 is enumerated by increasing depth and every phase-1 solution
// is completed by a shortest phase 2 within the remaining length, so when a view's enumeration finishes
// the best solution found is that view's optimum over phase-1 prefixes up to the depth cap. The driver
// (solveBest) runs six views of the cube (three two-phase axis choices, each also inverted) under fixed
// node budgets. Deterministic: budgets count search nodes, never the clock.

import { BASIC, Cube } from './cube.mjs';

// ---------------------------------------------------------------- move cubies: the 18 moves as cubie arrays

const ID_CP = [0, 1, 2, 3, 4, 5, 6, 7];
const ID_EP = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const Z8 = [0, 0, 0, 0, 0, 0, 0, 0];
const Z12 = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

/** c = a after b (apply b's turn to a): cubie composition in cubejs's convention. */
function composeInto(a, b, out) {
  for (let to = 0; to < 8; to++) {
    const from = b.cp[to];
    out.cp[to] = a.cp[from];
    out.co[to] = (a.co[from] + b.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = b.ep[to];
    out.ep[to] = a.ep[from];
    out.eo[to] = (a.eo[from] + b.eo[to]) % 2;
  }
  return out;
}

const MOVES = []; // MOVES[m] = {cp, co, ep, eo} for move m = face*3 + power
for (let face = 0; face < 6; face++) {
  for (let power = 0; power < 3; power++) {
    const c = { cp: ID_CP.slice(), co: Z8.slice(), ep: ID_EP.slice(), eo: Z12.slice() };
    const tmp = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
    for (let k = 0; k <= power; k++) {
      composeInto(c, BASIC[face], tmp);
      [c.cp, tmp.cp] = [tmp.cp, c.cp];
      [c.co, tmp.co] = [tmp.co, c.co];
      [c.ep, tmp.ep] = [tmp.ep, c.ep];
      [c.eo, tmp.eo] = [tmp.eo, c.eo];
    }
    MOVES.push(c);
  }
}

// ---------------------------------------------------------------- coordinates

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
const Cnk = (n, k) => (k < 0 || n < k ? 0 : FACT[n] / (FACT[k] * FACT[n - k]));

/** Factorial rank of a permutation array (values 0..n-1). */
function rankPerm(p, n) {
  let rank = 0;
  for (let i = 0; i < n; i++) {
    let cnt = 0;
    const v = p[i];
    for (let j = i + 1; j < n; j++) if (p[j] < v) cnt++;
    rank = rank * (n - i) + cnt;
  }
  return rank;
}

function unrankPerm(rank, n, out) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (rank / f) | 0;
    rank -= d * f;
    out[i] = avail[d];
    avail.splice(d, 1);
  }
  return out;
}

function getTwist(co) {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + co[i];
  return v;
}
function setTwist(v, co) {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = v % 3;
    parity += co[i];
    v = (v / 3) | 0;
  }
  co[7] = (3 - (parity % 3)) % 3;
  return co;
}
function getFlip(eo) {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + eo[i];
  return v;
}
function setFlip(v, eo) {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = v % 2;
    parity += eo[i];
    v = (v / 2) | 0;
  }
  eo[11] = (2 - (parity % 2)) % 2;
  return eo;
}

/** FRtoBR coordinate: colex rank of the slice edges' position set (x24) + rank of their order. Goal set
 *  {8,9,10,11} has colex rank 494, so a phase-2 (slice solved position-wise) state has coord 494*24 + perm. */
const SLICE_GOAL = 494;
function getFRtoBR(ep) {
  const qs = [];
  const vals = [];
  for (let pos = 0; pos < 12; pos++) {
    if (ep[pos] >= 8) {
      qs.push(pos);
      vals.push(ep[pos] - 8);
    }
  }
  const comb = Cnk(qs[0], 1) + Cnk(qs[1], 2) + Cnk(qs[2], 3) + Cnk(qs[3], 4);
  return comb * 24 + rankPerm(vals, 4);
}
function setFRtoBR(coord, ep) {
  let comb = (coord / 24) | 0;
  const perm = coord % 24;
  const qs = [0, 0, 0, 0];
  for (let k = 4; k >= 1; k--) {
    let q = k - 1;
    while (Cnk(q + 1, k) <= comb) q++;
    qs[k - 1] = q;
    comb -= Cnk(q, k);
  }
  const vals = unrankPerm(perm, 4, [0, 0, 0, 0]);
  const used = new Array(12).fill(false);
  for (let k = 0; k < 4; k++) {
    ep[qs[k]] = 8 + vals[k];
    used[qs[k]] = true;
  }
  let e = 0;
  for (let pos = 0; pos < 12; pos++) if (!used[pos]) ep[pos] = e++;
  return ep;
}

// ---------------------------------------------------------------- sizes and move restrictions

const N_TWIST = 2187;
const N_FLIP = 2048;
const N_SLICE = 495;
const N_FRTOBR = 11880;
const N_PERM = 40320;
const N_SP = 24;

/** Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
const ALL_MOVES = Array.from({ length: 18 }, (_, m) => m);

/** Moves allowed after a move of face `last` (6 = start): no face twice running, opposite faces only in
 *  the order U D, R L, F B. */
function nextTable(moves) {
  return Array.from({ length: 7 }, (_, last) => {
    const out = [];
    for (const m of moves) {
      const face = (m / 3) | 0;
      if (last === 6 || (face !== last && face !== last - 3)) out.push(m);
    }
    return Int8Array.from(out);
  });
}
const NEXT1 = nextTable(ALL_MOVES);
const NEXT2 = nextTable(MOVES2);

// ---------------------------------------------------------------- tables

const T = {};

function buildMoveTables() {
  const co = new Array(8);
  const eo = new Array(12);
  const ep = new Array(12);
  const perm = new Array(8);
  const nco = new Array(8);
  const neo = new Array(12);
  const nep = new Array(12);

  T.twistMove = new Int32Array(N_TWIST * 18);
  for (let i = 0; i < N_TWIST; i++) {
    setTwist(i, co);
    for (let m = 0; m < 18; m++) {
      const M = MOVES[m];
      for (let to = 0; to < 8; to++) nco[to] = (co[M.cp[to]] + M.co[to]) % 3;
      T.twistMove[i * 18 + m] = getTwist(nco);
    }
  }

  T.flipMove = new Int32Array(N_FLIP * 18);
  for (let i = 0; i < N_FLIP; i++) {
    setFlip(i, eo);
    for (let m = 0; m < 18; m++) {
      const M = MOVES[m];
      for (let to = 0; to < 12; to++) neo[to] = eo[M.ep[to]] ^ M.eo[to];
      T.flipMove[i * 18 + m] = getFlip(neo);
    }
  }

  T.frtobrMove = new Int32Array(N_FRTOBR * 18);
  for (let i = 0; i < N_FRTOBR; i++) {
    setFRtoBR(i, ep);
    for (let m = 0; m < 18; m++) {
      const M = MOVES[m];
      for (let to = 0; to < 12; to++) nep[to] = ep[M.ep[to]];
      T.frtobrMove[i * 18 + m] = getFRtoBR(nep);
    }
  }

  T.cpermMove = new Int32Array(N_PERM * 18);
  for (let i = 0; i < N_PERM; i++) {
    unrankPerm(i, 8, perm);
    for (let m = 0; m < 18; m++) {
      const M = MOVES[m];
      for (let to = 0; to < 8; to++) nco[to] = perm[M.cp[to]];
      T.cpermMove[i * 18 + m] = rankPerm(nco, 8);
    }
  }

  // Edge permutation of the eight U/D edges. Only meaningful for phase-2 moves (the subgroup keeps the
  // eight U/D edges on the U/D positions); other entries are never read.
  T.epermMove = new Int32Array(N_PERM * 18);
  for (let i = 0; i < N_PERM; i++) {
    unrankPerm(i, 8, perm);
    for (let to = 0; to < 8; to++) ep[to] = perm[to];
    for (let m = 0; m < 18; m++) {
      if (!IN_MOVES2[m]) continue;
      const M = MOVES[m];
      for (let to = 0; to < 8; to++) nep[to] = ep[M.ep[to]];
      T.epermMove[i * 18 + m] = rankPerm(nep, 8);
    }
  }
}

/** Breadth-first distances over a product coordinate (a, b) whose components transition independently:
 *  index = a * nB + b, seeded at (0, seedB). Transitions are inlined table lookups. Unreached states
 *  (unreachable combinations) keep 255 and are never queried by the search. */
function bfsCoordSlice(coordMove, nCoord) {
  const table = new Uint8Array(nCoord * N_SLICE).fill(255);
  const queue = new Int32Array(nCoord * N_SLICE);
  const frtobrMove = T.frtobrMove;
  let head = 0;
  let tail = 0;
  table[SLICE_GOAL] = 0;
  queue[tail++] = SLICE_GOAL;
  while (head < tail) {
    const s = queue[head++];
    const coord = (s / N_SLICE) | 0;
    const slice = s % N_SLICE;
    const d = table[s] + 1;
    const cBase = coord * 18;
    const sBase = slice * 24 * 18;
    for (let m = 0; m < 18; m++) {
      const idx = coordMove[cBase + m] * N_SLICE + ((frtobrMove[sBase + m] / 24) | 0);
      if (table[idx] === 255) {
        table[idx] = d;
        queue[tail++] = idx;
      }
    }
  }
  return table;
}

function bfsTwistFlip() {
  const table = new Uint8Array(N_TWIST * N_FLIP).fill(255);
  const queue = new Int32Array(N_TWIST * N_FLIP);
  const twistMove = T.twistMove;
  const flipMove = T.flipMove;
  let head = 0;
  let tail = 0;
  table[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const s = queue[head++];
    const twist = (s / N_FLIP) | 0;
    const flip = s % N_FLIP;
    const d = table[s] + 1;
    const tBase = twist * 18;
    const fBase = flip * 18;
    for (let m = 0; m < 18; m++) {
      const idx = twistMove[tBase + m] * N_FLIP + flipMove[fBase + m];
      if (table[idx] === 255) {
        table[idx] = d;
        queue[tail++] = idx;
      }
    }
  }
  return table;
}

function bfsPermSlice(permMove) {
  const table = new Uint8Array(N_PERM * N_SP).fill(255);
  const queue = new Int32Array(N_PERM * N_SP);
  const frtobrMove = T.frtobrMove;
  let head = 0;
  let tail = 0;
  table[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const s = queue[head++];
    const perm = (s / N_SP) | 0;
    const sp = s % N_SP;
    const d = table[s] + 1;
    const pBase = perm * 18;
    const sBase = (SLICE_GOAL * 24 + sp) * 18;
    for (let k = 0; k < MOVES2.length; k++) {
      const m = MOVES2[k];
      const idx = permMove[pBase + m] * N_SP + (frtobrMove[sBase + m] % 24);
      if (table[idx] === 255) {
        table[idx] = d;
        queue[tail++] = idx;
      }
    }
  }
  return table;
}

function buildPruningTables() {
  T.twistSlicePrun = bfsCoordSlice(T.twistMove, N_TWIST);
  T.flipSlicePrun = bfsCoordSlice(T.flipMove, N_FLIP);
  T.twistFlipPrun = bfsTwistFlip();
  T.cpermSlicePrun = bfsPermSlice(T.cpermMove);
  T.epermSlicePrun = bfsPermSlice(T.epermMove);
}

export function initTables() {
  if (T.ready) return;
  buildMoveTables();
  buildPruningTables();
  T.ready = true;
}

// ---------------------------------------------------------------- the search

const BUDGET_OUT = Symbol('budget');

/**
 * Two-phase search on one view of a cube. With first=true it returns the first solution of length
 * <= maxLength; otherwise it enumerates phase 1 by increasing depth (up to maxDepth1), completing each
 * phase-1 solution with a shortest phase 2 under the current best length, and returns the shortest
 * solution found within the node budget. Returns {moves, nodes}; moves null when nothing fits.
 */
export function solveView(cube, { maxLength = 22, nodes = Infinity, first = false, maxDepth1 = 12 } = {}) {
  initTables();
  const flipMove = T.flipMove;
  const twistMove = T.twistMove;
  const frtobrMove = T.frtobrMove;
  const cpermMove = T.cpermMove;
  const epermMove = T.epermMove;
  const tsp = T.twistSlicePrun;
  const fsp = T.flipSlicePrun;
  const tfp = T.twistFlipPrun;
  const cpsp = T.cpermSlicePrun;
  const epsp = T.epermSlicePrun;

  const flip0 = getFlip(cube.eo);
  const twist0 = getTwist(cube.co);
  const slice0 = (getFRtoBR(cube.ep) / 24) | 0;
  const dist1Of = (flip, twist, slice) =>
    Math.max(tsp[twist * N_SLICE + slice], fsp[flip * N_SLICE + slice], tfp[twist * N_FLIP + flip]);
  const lb1 = dist1Of(flip0, twist0, slice0);

  const path = new Int8Array(64);
  // Scratch buffers for replaying the phase-1 path at a leaf (phase-1 solutions are rare next to
  // phase-1 nodes, so replay is far cheaper than maintaining cubies along the whole search path).
  const cpA = new Array(8);
  const cpB = new Array(8);
  const epA = new Array(12);
  const epB = new Array(12);

  let best = null;
  let bestLen = maxLength + 1;
  let spent = 0;
  let stop = false;

  function phase2(depth, togo, cperm, eperm, sp, last) {
    if (++spent > nodes) throw BUDGET_OUT;
    if (togo === 0) return cperm === 0 && eperm === 0 && sp === 0;
    const h = Math.max(cpsp[cperm * N_SP + sp], epsp[eperm * N_SP + sp]);
    if (h > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, cpermMove[cperm * 18 + m], epermMove[eperm * 18 + m], frtobrMove[(SLICE_GOAL * 24 + sp) * 18 + m] % 24, (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let curCp = cpA;
    let nxtCp = cpB;
    let curEp = epA;
    let nxtEp = epB;
    for (let i = 0; i < 8; i++) curCp[i] = cube.cp[i];
    for (let i = 0; i < 12; i++) curEp[i] = cube.ep[i];
    for (let i = 0; i < d1; i++) {
      const M = MOVES[path[i]];
      const Mcp = M.cp;
      const Mep = M.ep;
      for (let to = 0; to < 8; to++) nxtCp[to] = curCp[Mcp[to]];
      for (let to = 0; to < 12; to++) nxtEp[to] = curEp[Mep[to]];
      const t1 = curCp; curCp = nxtCp; nxtCp = t1;
      const t2 = curEp; curEp = nxtEp; nxtEp = t2;
    }
    const cperm = rankPerm(curCp, 8);
    const eperm = rankPerm(curEp, 8);
    const sp = getFRtoBR(curEp) % 24;
    const lb2 = Math.max(cpsp[cperm * N_SP + sp], epsp[eperm * N_SP + sp]);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    for (let d2 = lb2; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, cperm, eperm, sp, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first) stop = true;
        return;
      }
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodes) throw BUDGET_OUT;
    if (togo === 0) {
      if (flip === 0 && twist === 0 && slice === SLICE_GOAL && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1Of(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, flipMove[flip * 18 + m], twistMove[twist * 18 + m], (frtobrMove[(slice * 24) * 18 + m] / 24) | 0, (m / 3) | 0);
      if (stop) return;
    }
  }

  try {
    for (let d1 = lb1; d1 < bestLen && d1 <= maxDepth1 && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  } catch (e) {
    if (e !== BUDGET_OUT) throw e;
  }
  return { moves: best, nodes: Math.min(spent, nodes) };
}

// ---------------------------------------------------------------- views: rotations and inversion

// Facelet geometry (the kit's net): each facelet has a 3D position and an outward normal.
function posNormal(idx) {
  const f = (idx / 9) | 0;
  const r = ((idx % 9) / 3) | 0;
  const c = idx % 3;
  switch (f) {
    case 0: return [[c - 1, 1, r - 1], [0, 1, 0]];
    case 1: return [[1, 1 - r, 1 - c], [1, 0, 0]];
    case 2: return [[c - 1, 1 - r, 1], [0, 0, 1]];
    case 3: return [[c - 1, -1, 1 - r], [0, -1, 0]];
    case 4: return [[-1, 1 - r, c - 1], [-1, 0, 0]];
    default: return [[1 - c, 1 - r, -1], [0, 0, -1]];
  }
}
function idxOf(pos, n) {
  const [x, y, z] = pos;
  let f, r, c;
  if (n[1] === 1) { f = 0; r = z + 1; c = x + 1; }
  else if (n[0] === 1) { f = 1; r = 1 - y; c = 1 - z; }
  else if (n[2] === 1) { f = 2; r = 1 - y; c = x + 1; }
  else if (n[1] === -1) { f = 3; r = 1 - z; c = x + 1; }
  else if (n[0] === -1) { f = 4; r = 1 - y; c = z + 1; }
  else { f = 5; r = 1 - y; c = 1 - x; }
  return f * 9 + r * 3 + c;
}
const FACE_OF_NORMAL = (n) => (n[1] === 1 ? 0 : n[0] === 1 ? 1 : n[2] === 1 ? 2 : n[1] === -1 ? 3 : n[0] === -1 ? 4 : 5);
const NORMAL_OF_FACE = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const FACE_CHARS = 'URFDLB';

/** A whole-cube rotation as a view: rotate the facelet string, relabel colours so the centres are home
 *  again (conjugation), solve there, and map the solution's faces back through the inverse rotation. */
function makeRotation(R, Rinv) {
  const dest = new Array(54);
  for (let i = 0; i < 54; i++) {
    const [p, n] = posNormal(i);
    dest[idxOf(R(p), R(n))] = i;
  }
  const relabel = new Array(6);
  for (let f = 0; f < 6; f++) relabel[f] = FACE_OF_NORMAL(R(NORMAL_OF_FACE[f]));
  const backFace = new Array(6);
  for (let f = 0; f < 6; f++) backFace[f] = FACE_OF_NORMAL(Rinv(NORMAL_OF_FACE[f]));
  return {
    apply(facelets) {
      let out = '';
      for (let j = 0; j < 54; j++) out += FACE_CHARS[relabel[FACE_CHARS.indexOf(facelets[dest[j]])]];
      return out;
    },
    unmap(moves) {
      return moves.map((m) => backFace[(m / 3) | 0] * 3 + (m % 3));
    },
  };
}

const ROT_ID = { apply: (s) => s, unmap: (moves) => moves };
const ROT_A = makeRotation(([x, y, z]) => [y, -x, z], ([x, y, z]) => [-y, x, z]); // U/D axis -> R/L axis
const ROT_B = makeRotation(([x, y, z]) => [x, z, -y], ([x, y, z]) => [x, -z, y]); // U/D axis -> F/B axis
export const ROTATIONS = [ROT_ID, ROT_A, ROT_B];

/** The inverse cube in cubie form. */
export function inverseCube(cube) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) inv.cp[cube.cp[i]] = i;
  for (let i = 0; i < 12; i++) inv.ep[cube.ep[i]] = i;
  for (let i = 0; i < 8; i++) inv.co[i] = (3 - cube.co[inv.cp[i]]) % 3;
  for (let i = 0; i < 12; i++) inv.eo[i] = cube.eo[inv.ep[i]];
  return inv;
}

/** Invert a move sequence: reverse order, swap quarter and counter-quarter turns. */
export function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    const p = m % 3;
    out[i] = m - p + (p === 1 ? 1 : 2 - p);
  }
  return out;
}

/**
 * Solve a facelet string as well as the budgets allow: a guaranteed first solution, then the
 * total-length optimising search across the six views (3 rotations x normal/inverse), each view
 * capped at the current best length and its own node budget. Returns a move-number array.
 */
export function solveBest(facelets, { guaranteeNodes = 3000000, viewNodes = 6000000 } = {}) {
  initTables();
  const base = Cube.fromFacelets(facelets);
  if (base === null) return null;
  if (base.isSolved()) return [];

  let best = solveView(base, { maxLength: 22, nodes: guaranteeNodes, first: true, maxDepth1: 22 }).moves;
  if (best === null) best = solveView(base, { maxLength: 26, nodes: guaranteeNodes * 4, first: true, maxDepth1: 22 }).moves;
  if (best === null) return null;

  const views = [];
  for (const rot of ROTATIONS) {
    const rotated = Cube.fromFacelets(rot.apply(facelets));
    views.push({ cube: rotated, unmap: (ms) => rot.unmap(ms) });
    views.push({ cube: inverseCube(rotated), unmap: (ms) => rot.unmap(invertMoves(ms)) });
  }
  for (const view of views) {
    if (best.length <= 15) break;
    const found = solveView(view.cube, { maxLength: best.length - 1, nodes: viewNodes }).moves;
    if (found !== null) {
      const mapped = view.unmap(found);
      if (mapped.length < best.length) best = mapped;
    }
  }
  return best;
}
