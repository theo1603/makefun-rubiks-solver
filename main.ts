// Rubik's Cube solver — my own two-phase (Kociemba-style) solver, written from
// scratch for make.fun's rubiks-cube-solver-01-run-20261129 bounty.
//
// Approach: a cube is held in cubie form (corner/edge permutation + orientation).
// Phase 1 drives the cube into the subgroup G1 (all corners/edges oriented and
// the four UD-slice edges in the middle layer), tracked by three coordinates
// (corner twist, edge flip, slice position) with combined BFS pruning tables
// (slice position x twist, slice position x flip). Phase 2 solves inside G1,
// tracked by corner permutation, UD-edge permutation and slice-edge
// permutation, again with combined BFS pruning tables. The search is an
// iterative-deepening DFS over phase-1 depth, budgeted by node count only
// (never by the wall clock), so two runs write byte-identical output. Each
// cube is also solved from its inverse, whose two-phase optimum differs from
// the forward one, and the shorter answer is kept.
// Node 22, stdlib only, no network, deterministic.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// Cube model (cubie form). Faces U R F D L B; corners URF UFL ULB UBR DFR DLF
// DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR. A move is face*3+power
// (power 0 = quarter turn, 1 = half, 2 = counter-quarter), the half-turn metric.
// ---------------------------------------------------------------------------

const FACES = 'URFDLB';
const MOVE_NAME = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// Quarter-turn permutations, in "new[to] = old[perm[to]]" form, with the
// orientation change added at the destination. Derived from the geometry of a
// face turn as seen looking at that face (the kit's cube.mjs defines the same
// turns; these tables are the move definitions themselves).
const CP = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const CO = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

// Facelet layout (Kociemba order U,R,F,D,L,B, nine facelets per face, row by row).
const fl = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fl('U', 9), fl('R', 1), fl('F', 3)],
  [fl('U', 7), fl('F', 1), fl('L', 3)],
  [fl('U', 1), fl('L', 1), fl('B', 3)],
  [fl('U', 3), fl('B', 1), fl('R', 3)],
  [fl('D', 3), fl('F', 9), fl('R', 7)],
  [fl('D', 1), fl('L', 9), fl('F', 7)],
  [fl('D', 7), fl('B', 9), fl('L', 7)],
  [fl('D', 9), fl('R', 9), fl('B', 7)],
];
const EDGE_FACELET = [
  [fl('U', 6), fl('R', 2)], [fl('U', 8), fl('F', 2)], [fl('U', 4), fl('L', 2)], [fl('U', 2), fl('B', 2)],
  [fl('D', 6), fl('R', 8)], [fl('D', 2), fl('F', 8)], [fl('D', 4), fl('L', 8)], [fl('D', 8), fl('B', 8)],
  [fl('F', 6), fl('R', 4)], [fl('F', 4), fl('L', 6)], [fl('B', 6), fl('L', 4)], [fl('B', 4), fl('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// A cubie cube: cp/co (8 corners), ep/eo (12 edges). Identity = solved.
function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
           ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}
// Apply one quarter turn of face f (0..5) in place.
function turnFace(c, f) {
  const p = CP[f], o = CO[f], q = EP[f], r = EO[f];
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = c.cp[p[i]]; co[i] = (c.co[p[i]] + o[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = c.ep[q[i]]; eo[i] = (c.eo[q[i]] + r[i]) % 2; }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}
// Apply move m (0..17) in place.
function applyMove(c, m) {
  const f = (m / 3) | 0;
  const n = (m % 3) + 1; // quarter=1, half=2, prime=3 quarter turns
  for (let k = 0; k < n; k++) turnFace(c, f);
  return c;
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// The inverse of a cubie cube: piece p that C sends to position i comes back.
function inverseCube(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}
// Invert a move list: reverse the order and invert each move (quarter <->
// prime, half stays half). If `moves` solves the inverse cube, the result
// solves the original cube.
function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    out[i] = (m - (m % 3)) + (m % 3 === 0 ? 2 : m % 3 === 2 ? 0 : 1);
  }
  return out;
}

// Parse a 54-letter facelet string into a cubie cube, or null if invalid.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set(), seenE = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j); c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j); c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}

// ---------------------------------------------------------------------------
// Coordinates. twist in [0,2187), flip in [0,2048), slice in [0,11880),
// corner perm / UD-edge perm in [0,40320), slice perm in [0,24).
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
const POW3 = [1, 3, 9, 27, 81, 243, 729, 2187];

function twistOf(c) { let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + c.co[i]; return t; }
function flipOf(c) { let f = 0; for (let i = 10; i >= 0; i--) f = f * 2 + c.eo[i]; return f; }
// Lehmer rank of a permutation of 0..n-1.
function permRank(a) {
  let r = 0; const n = a.length;
  for (let i = 0; i < n; i++) { let k = 0; for (let j = i + 1; j < n; j++) if (a[j] < a[i]) k++; r += k * FACT[n - 1 - i]; }
  return r;
}
function permUnrank(rank, n, out) {
  const pool = []; for (let i = 0; i < n; i++) pool.push(i);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const k = (rank / f) | 0; rank -= k * f; out[i] = pool.splice(k, 1)[0]; }
  return out;
}
// Combination rank of 4 sorted positions out of 12 (combinatorial number system).
function comboRank4(p) { return binom(p[0], 1) + binom(p[1], 2) + binom(p[2], 3) + binom(p[3], 4); }
function binom(n, k) {
  if (k < 0 || k > n) return 0;
  let r = 1; for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}
function comboUnrank4(rank, out) {
  // largest p3 with C(p3,4) <= rank, then p2, p1, p0
  let rem = rank;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (binom(p + 1, k) <= rem) p++;
    out[k - 1] = p; rem -= binom(p, k);
  }
  return out;
}
// Slice position only: which 4 of the 12 slots hold a UD-slice edge (0..494),
// relabelled so 0 means the slice edges sit in the middle layer (slots
// 8..11) — that, with twist 0 and flip 0, is exactly the subgroup G1.
function slicePosOf(c) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) pos.push(i);
  return 494 - comboRank4(pos);
}
function cpRankOf(c) { return permRank(c.cp); }
function epRankOf(c) { return permRank(c.ep.slice(0, 8)); }
function spRankOf(c) { return permRank(c.ep.slice(8, 12).map((v) => v - 8)); }

// Representative cubes: a cube realising one coordinate, everything else solved.
function cubeFromTwist(t) {
  const c = solvedCube(); let sum = 0;
  for (let i = 0; i < 7; i++) { c.co[i] = t % 3; t = (t / 3) | 0; sum += c.co[i]; }
  c.co[7] = (3 - (sum % 3)) % 3; return c;
}
function cubeFromFlip(f) {
  const c = solvedCube(); let sum = 0;
  for (let i = 0; i < 11; i++) { c.eo[i] = f % 2; f = (f / 2) | 0; sum += c.eo[i]; }
  c.eo[11] = sum % 2; return c;
}
function cubeFromSlicePos(sp) {
  const c = solvedCube();
  const pos = comboUnrank4(494 - sp, [0, 0, 0, 0]);
  const rest = [0, 1, 2, 3, 4, 5, 6, 7]; let ri = 0, vi = 0;
  for (let i = 0; i < 12; i++) {
    if (vi < 4 && pos[vi] === i) { c.ep[i] = 8 + vi; vi++; }
    else { c.ep[i] = rest[ri++]; }
  }
  return c;
}
function cubeFromCpRank(r) { const c = solvedCube(); permUnrank(r, 8, c.cp); return c; }
function cubeFromEpRank(r) { const c = solvedCube(); permUnrank(r, 8, c.ep); c.ep[8] = 8; c.ep[9] = 9; c.ep[10] = 10; c.ep[11] = 11; return c; }
function cubeFromSpRank(r) { const c = solvedCube(); const v = permUnrank(r, 4, [0, 0, 0, 0]); for (let i = 0; i < 4; i++) c.ep[8 + i] = v[i] + 8; return c; }

// ---------------------------------------------------------------------------
// Move tables + pruning tables, built once at startup (deterministic).
// ---------------------------------------------------------------------------
// Phase-2 moves: U,U2,U', D,D2,D', R2, L2, F2, B2 (indices into the 18 moves).
const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const P2_FACE = P2.map((m) => (m / 3) | 0);
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of U,R,F,D,L,B

function buildMoveTable(size, moves, fromCoord, toCoord) {
  const t = new Int32Array(size * moves.length);
  for (let c = 0; c < size; c++) {
    for (let mi = 0; mi < moves.length; mi++) {
      const cube = fromCoord(c);
      applyMove(cube, moves[mi]);
      t[c * moves.length + mi] = toCoord(cube);
    }
  }
  return t;
}

function bfsDist(size, moves, moveTable) {
  const dist = new Int16Array(size).fill(-1);
  const q = new Int32Array(size);
  dist[0] = 0; q[0] = 0;
  let head = 0, tail = 1;
  while (head < tail) {
    const c = q[head++]; const d = dist[c] + 1;
    for (let mi = 0; mi < moves.length; mi++) {
      const n = moveTable[c * moves.length + mi];
      if (dist[n] < 0) { dist[n] = d; q[tail++] = n; }
    }
  }
  return dist;
}

const ALL18 = [...Array(18).keys()];
let TW, FL, SPOSm, CPm, EPm, SPm, TWd, FLd;
let STWd, SFWd, CPSPd, EPSPd; // combined pruning tables (see below)
function initTables() {
  TW = buildMoveTable(2187, ALL18, cubeFromTwist, twistOf);
  FL = buildMoveTable(2048, ALL18, cubeFromFlip, flipOf);
  SPOSm = buildMoveTable(495, ALL18, cubeFromSlicePos, slicePosOf);
  CPm = buildMoveTable(40320, P2, cubeFromCpRank, cpRankOf);
  EPm = buildMoveTable(40320, P2, cubeFromEpRank, epRankOf);
  SPm = buildMoveTable(24, P2, cubeFromSpRank, spRankOf);
  TWd = bfsDist(2187, ALL18, TW);
  FLd = bfsDist(2048, ALL18, FL);
  // Combined phase-1 tables: exact distance to fix (slice position, twist)
  // and (slice position, flip) together. Each is far tighter than the max of
  // the separate tables, which is what makes the phase-1 search tractable.
  STWd = bfsCombined(495, 2187, SPOSm, TW, 18);
  SFWd = bfsCombined(495, 2048, SPOSm, FL, 18);
  // Combined phase-2 tables: exact distance to fix (corner perm, slice perm)
  // and (UD-edge perm, slice perm) together.
  CPSPd = bfsCombined(40320, 24, CPm, SPm, 10);
  EPSPd = bfsCombined(40320, 24, EPm, SPm, 10);
}

// BFS distances over a product of two coordinates whose moves act on each
// coordinate independently: state index = a * sizeB + b.
function bfsCombined(sizeA, sizeB, moveA, moveB, nMoves) {
  const dist = new Int8Array(sizeA * sizeB).fill(-1);
  const q = new Int32Array(sizeA * sizeB);
  dist[0] = 0; q[0] = 0;
  let head = 0, tail = 1;
  while (head < tail) {
    const s = q[head++]; const d = dist[s] + 1;
    const a = (s / sizeB) | 0, b = s % sizeB;
    const ra = a * nMoves, rb = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const n = moveA[ra + m] * sizeB + moveB[rb + m];
      if (dist[n] < 0) { dist[n] = d; q[tail++] = n; }
    }
  }
  return dist;
}

// ---------------------------------------------------------------------------
// Search. Node budgets only — no clock anywhere, so runs are deterministic.
// ---------------------------------------------------------------------------
const BudgetAbort = {};
let nodes = 0;       // nodes visited in the current attempt
let nodeCap = 0;     // cap for the current attempt

function checkBudget() {
  if ((++nodes & 1023) === 0 && nodes > nodeCap) throw BudgetAbort;
}

// Phase-2 DFS: solve (cp,ep,sp) in exactly `depth` phase-2 moves. Returns the
// move list (indices into P2) or null. `path` is a scratch array.
function dfs2(cp, ep, sp, depth, prevFace, path, len) {
  checkBudget();
  if (depth === 0) return (cp === 0 && ep === 0 && sp === 0) ? path.slice(0, len) : null;
  if (Math.max(CPSPd[cp * 24 + sp], EPSPd[ep * 24 + sp]) > depth) return null;
  for (let mi = 0; mi < 10; mi++) {
    const f = P2_FACE[mi];
    if (f === prevFace) continue;
    if (prevFace >= 0 && OPP[f] === prevFace && f < prevFace) continue;
    path[len] = mi;
    const r = dfs2(CPm[cp * 10 + mi], EPm[ep * 10 + mi], SPm[sp * 10 + mi], depth - 1, f, path, len + 1);
    if (r) return r;
  }
  return null;
}

// Phase-1 DFS: reach G1 (tw=fl=sl=0) in exactly `depth` moves. At each leaf,
// replay the path, run phase 2 by iterative deepening up to gD2max moves, and
// keep the best full solution in gBest/gBestLen. Explores the whole tree at
// this depth (later leaves can still beat an early find), tightened as the
// best improves.
let gD1 = 0, gD2max = 0, gBest = null, gBestLen = Infinity;
function dfs1(tw, fl, sp, depth, prevFace, path, len, startCube) {
  checkBudget();
  if (depth === 0) {
    if (tw !== 0 || fl !== 0 || sp !== 0) return;
    const leaf = cloneCube(startCube);
    for (let i = 0; i < len; i++) applyMove(leaf, path[i]);
    const cp = cpRankOf(leaf), ep = epRankOf(leaf), spr = spRankOf(leaf);
    const lb2 = Math.max(CPSPd[cp * 24 + spr], EPSPd[ep * 24 + spr]);
    for (let d2 = lb2; d2 <= gD2max; d2++) {
      const p2 = dfs2(cp, ep, spr, d2, -1, new Array(d2), 0);
      if (p2) {
        const total = gD1 + d2;
        if (total < gBestLen) {
          gBestLen = total;
          gBest = path.slice(0, len).concat(p2.map((mi) => P2[mi]));
          gD2max = gBestLen - 1 - gD1; // only look for something shorter now
        }
        return;
      }
    }
    return;
  }
  const h = Math.max(STWd[sp * 2187 + tw], SFWd[sp * 2048 + fl]);
  if (h > depth) return;
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (f === prevFace) continue;
    if (prevFace >= 0 && OPP[f] === prevFace && f < prevFace) continue;
    path[len] = m;
    dfs1(TW[tw * 18 + m], FL[fl * 18 + m], SPOSm[sp * 18 + m], depth - 1, f, path, len + 1, startCube);
  }
}

// One cube, one node budget for the whole search (never the clock). Phase-1
// depths are tried ascending; each depth's tree is explored once, and the
// best solution found is kept. Phase 1 is at most 12 deep and phase 2 at
// most 18, so a 22-move ceiling covers the usual range; the budget, not a
// length cap, is the backstop.
const CUBE_NODE_BUDGET = 20000000;

// Solve one cube, looking only for totals strictly below `ceiling` (the
// first loop's ceiling; the fallback loop below reuses it). Returns the best
// two-phase solution found within the node budget, or null.
function solveCube(start, ceiling) {
  const tw0 = twistOf(start), fl0 = flipOf(start), sp0 = slicePosOf(start);
  const lb1 = Math.max(STWd[sp0 * 2187 + tw0], SFWd[sp0 * 2048 + fl0]);
  gBest = null; gBestLen = Infinity;
  nodes = 0; nodeCap = CUBE_NODE_BUDGET;
  try {
    for (let d1 = lb1; d1 <= 12; d1++) {
      if (d1 >= gBestLen) break; // a longer phase 1 cannot beat the best total
      gD1 = d1;
      gD2max = (gBestLen === Infinity ? ceiling : gBestLen - 1) - d1;
      if (gD2max < 0) break;
      if (gD2max > 18) gD2max = 18;
      dfs1(tw0, fl0, sp0, d1, -1, new Array(d1), 0, start);
    }
  } catch (e) {
    if (e !== BudgetAbort) throw e;
    // Budget spent; keep the best solution found so far, if any.
  }
  if (gBest) return gBest;
  // Last resort: a longer search with a fresh budget (phase 1 to 12, phase 2
  // to 18, same ceiling) — should never be needed for 16-18-move scrambles.
  gBest = null; gBestLen = Infinity;
  nodes = 0; nodeCap = 12000000;
  try {
    for (let d1 = lb1; d1 <= 12; d1++) {
      gD1 = d1;
      gD2max = (gBestLen === Infinity ? ceiling : gBestLen - 1) - d1;
      if (gD2max > 18) gD2max = 18;
      if (gD2max < 0) break;
      dfs1(tw0, fl0, sp0, d1, -1, new Array(d1), 0, start);
    }
  } catch (e) {
    if (e !== BudgetAbort) throw e;
  }
  return gBest;
}

// Solve a cube as well as the budget allows: forward, then — unless the
// forward answer is already short — the inverse cube, whose two-phase
// optimum differs from the forward one. The inverse answer is inverted back
// and kept when it is shorter. Either way the answer is verified by main().
function solveCubeBest(start) {
  let best = solveCube(start, 22);
  if (!best) best = solveCube(start, 30);
  if (!best) return null;
  if (best.length <= 17) return best; // near the two-phase floor; keep it
  const inv = solveCube(inverseCube(start), best.length);
  if (inv) {
    const cand = invertMoves(inv);
    if (cand.length < best.length) best = cand;
  }
  return best;
}



// ---------------------------------------------------------------------------
// Driver: one run answers every instance under the input dir.
// ---------------------------------------------------------------------------
function main() {
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  initTables();
  for (const id of readdirSync(I).sort()) {
    const text = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const cube = fromFacelets(text);
    if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
    const moves = solveCubeBest(cube);
    if (moves === null) throw new Error(`${id}: no solution found`);
    // Self-check before writing: the answer must solve the cube.
    const check = cloneCube(cube);
    for (const m of moves) applyMove(check, m);
    if (!isSolved(check)) throw new Error(`${id}: internal solution does not solve`);
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), moves.map(MOVE_NAME).join(' ') + '\n');
  }
}

main();
