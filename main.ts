// Rubik's Cube solver for make.fun bounty "Build the best Rubik's Cube solver,
// 6 December 2026" (rubiks-cube-solver-01-run-20261206).
//
// Entry point per the competition harness (program/v1): Node 22 runs
// `node /bot/main.ts`. Plain JavaScript in a .ts file (no TypeScript-only
// syntax, no dependencies beyond Node built-ins), so Node's type stripping
// runs it as-is.
//
// Input : $MAKEFUN_INPUT_DIR/<id>/cube.txt   (default /input)
//           one 54-char facelet string per instance, Kociemba order
//           U1..U9, R1..R9, F1..F9, D1..D9, L1..L9, B1..B9.
// Output: $MAKEFUN_OUTPUT_DIR/<id>/solution.txt (default /output)
//           space-separated moves in HTM (bare letter = CW 90, "2" = 180,
//           "'" = CCW 90). A solved cube gets an empty (0-byte) file.
//
// Method: classic Kociemba two-phase search.
//   Phase 1 (all 18 moves): drive (twist, flip, slice) coordinates to zero,
//     guided by BFS pruning tables over (twist x slice) and (flip x slice).
//   Phase 2 (10 moves U,U2,U',D,D2,D',R2,F2,L2,B2): drive (corner perm,
//     UD-edge perm, slice perm) to zero, guided by BFS pruning tables over
//     (cornerPerm x slicePerm) and (edgePerm x slicePerm).
//   All move/pruning tables are generated deterministically at startup.
//   The search enumerates phase-1 prefixes by increasing phase-1 depth and
//   finishes each with an IDA* phase-2 search that is optimal for that
//   prefix; a global best prunes everything that cannot improve it. The
//   whole search is run from six deterministic viewpoints - three phase
//   axes (whole-cube conjugations) x {cube, inverse cube} - and the
//   shortest solution wins. All limits are fixed NODE budgets (never wall
//   clock / randomness), so output is byte-identical across runs.

import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// Facelet <-> cubie definitions (Kociemba conventions).
// Corners order: URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB.
// Edges order:   UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
// Face indices:  U=0, R=1, F=2, D=3, L=4, B=5. Facelet index = face*9 + n.
// ---------------------------------------------------------------------------
const CORNER_FACELET = [
  [8, 9, 20],   // URF: U9 R1 F3
  [6, 18, 38],  // UFL: U7 F1 L3
  [0, 36, 47],  // ULB: U1 L1 B3
  [2, 45, 11],  // UBR: U3 B1 R3
  [29, 26, 15], // DFR: D3 F9 R7
  [27, 44, 24], // DLF: D1 L9 F7
  [33, 53, 42], // DBL: D7 B9 L7
  [35, 17, 51], // DRB: D9 R9 B7
];
const CORNER_COLOR = [
  [0, 1, 2], // URF: U R F
  [0, 2, 4], // UFL: U F L
  [0, 4, 5], // ULB: U L B
  [0, 5, 1], // UBR: U B R
  [3, 2, 1], // DFR: D F R
  [3, 4, 2], // DLF: D L F
  [3, 5, 4], // DBL: D B L
  [3, 1, 5], // DRB: D R B
];
const EDGE_FACELET = [
  [5, 10],  // UR: U6 R2
  [7, 19],  // UF: U8 F2
  [3, 37],  // UL: U4 L2
  [1, 46],  // UB: U2 B2
  [32, 16], // DR: D6 R8
  [28, 25], // DF: D2 F8
  [30, 43], // DL: D4 L8
  [34, 52], // DB: D8 B8
  [23, 12], // FR: F6 R4
  [21, 41], // FL: F4 L6
  [50, 39], // BL: B6 L4
  [48, 14], // BR: B4 R6
];
const EDGE_COLOR = [
  [0, 1], [0, 2], [0, 4], [0, 5],
  [3, 1], [3, 2], [3, 4], [3, 5],
  [2, 1], [2, 4], [5, 4], [5, 1],
];

// Basic clockwise quarter-turn move cubes (Kociemba moveCube definitions).
// cp[i] = cubie sitting at corner position i after the move, etc.
const BASIC_MOVES = [
  { // U
    cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  },
  { // R
    cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  },
  { // F
    cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  },
  { // D
    cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  },
  { // L
    cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  },
  { // B
    cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
  },
];

function solvedCubie() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

// result = a followed by b (Kociemba multiply convention).
function multiply(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = a.cp[b.cp[i]];
    co[i] = (a.co[b.cp[i]] + b.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = a.ep[b.ep[i]];
    eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

// 18 moves: index = face*3 + (power-1); power 1 = CW, 2 = 180, 3 = CCW.
const MOVE_CUBES = [];
for (let f = 0; f < 6; f++) {
  const m1 = BASIC_MOVES[f];
  const m2 = multiply(m1, m1);
  const m3 = multiply(m2, m1);
  MOVE_CUBES.push(m1, m2, m3);
}
// Phase-2 moves as indices into the 18 moves: U U2 U' R2 F2 D D2 D' L2 B2.
const P2_MOVES = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const FACE_OF = [];
for (let m = 0; m < 18; m++) FACE_OF.push((m / 3) | 0);
const OPP_FACE = [3, 4, 5, 0, 1, 2]; // U<->D, R<->L, F<->B

// ---------------------------------------------------------------------------
// Facelet string -> cubie cube.
// ---------------------------------------------------------------------------
function faceletToCubie(str) {
  const f = new Array(54);
  for (let i = 0; i < 54; i++) f[i] = 'URFDLB'.indexOf(str[i]);
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    for (; ori < 3; ori++) {
      const c = f[CORNER_FACELET[i][ori]];
      if (c === 0 || c === 3) break; // U or D colour marks the primary facelet
    }
    const c1 = f[CORNER_FACELET[i][ori]];
    const c2 = f[CORNER_FACELET[i][(ori + 1) % 3]];
    const c3 = f[CORNER_FACELET[i][(ori + 2) % 3]];
    cp[i] = -1; co[i] = ori;
    for (let j = 0; j < 8; j++) {
      if (CORNER_COLOR[j][0] === c1 && CORNER_COLOR[j][1] === c2 && CORNER_COLOR[j][2] === c3) {
        cp[i] = j; break;
      }
    }
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = -1; eo[i] = 0;
    const a = f[EDGE_FACELET[i][0]], b = f[EDGE_FACELET[i][1]];
    for (let j = 0; j < 12; j++) {
      if (EDGE_COLOR[j][0] === a && EDGE_COLOR[j][1] === b) { ep[i] = j; eo[i] = 0; break; }
      if (EDGE_COLOR[j][0] === b && EDGE_COLOR[j][1] === a) { ep[i] = j; eo[i] = 1; break; }
    }
  }
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------------------
// Coordinates.
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function cnk(n, k) {
  if (n < k || k < 0) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}

function getTwist(c) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + c.co[i];
  return t;
}
function setTwist(c, t) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) { c.co[i] = t % 3; sum += c.co[i]; t = (t / 3) | 0; }
  c.co[7] = (3 - (sum % 3)) % 3;
}
function getFlip(c) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = f * 2 + c.eo[i];
  return f;
}
function setFlip(c, f) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) { c.eo[i] = f & 1; sum += c.eo[i]; f >>= 1; }
  c.eo[11] = sum % 2;
}
// Slice coordinate: positions of the 4 slice edges (cubies 8..11), numbered
// so the solved arrangement (positions 8,9,10,11) is coordinate 0. Uses the
// combinadic of the mirrored positions r_k = 11 - p_{4-k}.
function getSlice(c) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) pos.push(i);
  let rank = 0;
  for (let k = 0; k < 4; k++) rank += cnk(11 - pos[3 - k], k + 1);
  return rank;
}
function setSlice(c, s) {
  const r = [0, 0, 0, 0];
  let rem = s;
  for (let k = 3; k >= 0; k--) {
    const cap = k === 3 ? 11 : r[k + 1] - 1;
    let chosen = k; // cnk(k, k+1) = 0 <= rem always
    for (let cand = k; cand <= cap; cand++) {
      if (cnk(cand, k + 1) <= rem) chosen = cand; else break;
    }
    r[k] = chosen;
    rem -= cnk(chosen, k + 1);
  }
  const pos = [0, 0, 0, 0];
  for (let k = 0; k < 4; k++) pos[3 - k] = 11 - r[k];
  const isSlicePos = new Array(12).fill(false);
  for (const p of pos) isSlicePos[p] = true;
  let sliceCubie = 8, otherCubie = 0;
  for (let i = 0; i < 12; i++) c.ep[i] = isSlicePos[i] ? sliceCubie++ : otherCubie++;
}
function permRank(p, n) {
  let rank = 0;
  for (let i = 0; i < n - 1; i++) {
    let cnt = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) cnt++;
    rank += cnt * FACT[n - 1 - i];
  }
  return rank;
}
function permUnrank(rank, n) {
  const p = new Array(n);
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const idx = (rank / f) | 0;
    rank -= idx * f;
    p[i] = avail.splice(idx, 1)[0];
  }
  return p;
}
function getCPerm(c) { return permRank(c.cp, 8); }
function setCPerm(c, r) { c.cp = permUnrank(r, 8); }
function getEPerm(c) { return permRank(c.ep.slice(0, 8), 8); }
function setEPerm(c, r) {
  const p = permUnrank(r, 8);
  for (let i = 0; i < 8; i++) c.ep[i] = p[i];
  for (let i = 8; i < 12; i++) c.ep[i] = i;
}
function getSPerm(c) {
  return permRank([c.ep[8] - 8, c.ep[9] - 8, c.ep[10] - 8, c.ep[11] - 8], 4);
}
function setSPerm(c, r) {
  const p = permUnrank(r, 4);
  for (let i = 0; i < 8; i++) c.ep[i] = i;
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + p[i];
}

// ---------------------------------------------------------------------------
// Move tables and pruning tables (generated deterministically at startup).
// ---------------------------------------------------------------------------
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_PERM = 40320, N_SPERM = 24;
let twistMove, flipMove, sliceMove;       // [coord*18 + move]
let cPermMove, ePermMove, sPermMove;     // phase 2: [coord*10 + p2move]
let pruneTS, pruneFS;                    // [twist*495+slice], [flip*495+slice]
let pruneCP, pruneEP;                    // [perm*24+sperm]

function buildTables() {
  twistMove = new Uint16Array(N_TWIST * 18);
  flipMove = new Uint16Array(N_FLIP * 18);
  sliceMove = new Uint16Array(N_SLICE * 18);
  for (let t = 0; t < N_TWIST; t++) {
    const c = solvedCubie(); setTwist(c, t);
    for (let m = 0; m < 18; m++) twistMove[t * 18 + m] = getTwist(multiply(c, MOVE_CUBES[m]));
  }
  for (let t = 0; t < N_FLIP; t++) {
    const c = solvedCubie(); setFlip(c, t);
    for (let m = 0; m < 18; m++) flipMove[t * 18 + m] = getFlip(multiply(c, MOVE_CUBES[m]));
  }
  for (let t = 0; t < N_SLICE; t++) {
    const c = solvedCubie(); setSlice(c, t);
    for (let m = 0; m < 18; m++) sliceMove[t * 18 + m] = getSlice(multiply(c, MOVE_CUBES[m]));
  }
  cPermMove = new Uint16Array(N_PERM * 10);
  ePermMove = new Uint16Array(N_PERM * 10);
  sPermMove = new Uint8Array(N_SPERM * 10);
  for (let t = 0; t < N_PERM; t++) {
    const c = solvedCubie(); setCPerm(c, t);
    for (let k = 0; k < 10; k++) cPermMove[t * 10 + k] = getCPerm(multiply(c, MOVE_CUBES[P2_MOVES[k]]));
  }
  for (let t = 0; t < N_PERM; t++) {
    const c = solvedCubie(); setEPerm(c, t);
    for (let k = 0; k < 10; k++) ePermMove[t * 10 + k] = getEPerm(multiply(c, MOVE_CUBES[P2_MOVES[k]]));
  }
  for (let t = 0; t < N_SPERM; t++) {
    const c = solvedCubie(); setSPerm(c, t);
    for (let k = 0; k < 10; k++) sPermMove[t * 10 + k] = getSPerm(multiply(c, MOVE_CUBES[P2_MOVES[k]]));
  }

  // Pruning tables by BFS from the solved coordinate pair.
  pruneTS = bfsPrune(N_TWIST * N_SLICE, 18, (state, m) => {
    const tw = (state / N_SLICE) | 0, sl = state % N_SLICE;
    return twistMove[tw * 18 + m] * N_SLICE + sliceMove[sl * 18 + m];
  });
  pruneFS = bfsPrune(N_FLIP * N_SLICE, 18, (state, m) => {
    const fl = (state / N_SLICE) | 0, sl = state % N_SLICE;
    return flipMove[fl * 18 + m] * N_SLICE + sliceMove[sl * 18 + m];
  });
  pruneCP = bfsPrune(N_PERM * N_SPERM, 10, (state, k) => {
    const cp = (state / N_SPERM) | 0, sp = state % N_SPERM;
    return cPermMove[cp * 10 + k] * N_SPERM + sPermMove[sp * 10 + k];
  });
  pruneEP = bfsPrune(N_PERM * N_SPERM, 10, (state, k) => {
    const ep = (state / N_SPERM) | 0, sp = state % N_SPERM;
    return ePermMove[ep * 10 + k] * N_SPERM + sPermMove[sp * 10 + k];
  });
}

function bfsPrune(nStates, nMoves, trans) {
  const table = new Uint8Array(nStates).fill(255);
  const queue = new Int32Array(nStates);
  let head = 0, tail = 0;
  table[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const state = queue[head++];
    const d = table[state] + 1;
    for (let m = 0; m < nMoves; m++) {
      const ns = trans(state, m);
      if (table[ns] === 255) {
        table[ns] = d;
        queue[tail++] = ns;
      }
    }
  }
  return table;
}

// ---------------------------------------------------------------------------
// Two-phase search with a deterministic node budget.
//   Outer loop: phase-1 depth d1, increasing from its lower bound.
//   Each phase-1 prefix that reaches G1 is finished with an IDA* phase-2
//   search (depth iterated from its own lower bound, so the phase-2 part is
//   optimal for that prefix). A global best solution prunes later rounds:
//   nothing that cannot beat it is explored. All limits are node counters,
//   never wall clock, so results are byte-identical across runs.
// ---------------------------------------------------------------------------
const ABORT = { aborted: true };
const NODE_BUDGET_PER_INSTANCE = 3000000;
let nodeCount = 0;
let nodeBudget = 0;

// Path stacks (index = depth; coords are the state after `depth` moves).
const p1Move = new Int32Array(48);
const p1Twist = new Int32Array(48);
const p1Flip = new Int32Array(48);
const p1Slice = new Int32Array(48);
const p2Move = new Int32Array(48); // indices into P2_MOVES
const p2CP = new Int32Array(48);
const p2EP = new Int32Array(48);
const p2SP = new Int32Array(48);

let startCubie = null;   // cube being solved
let bestSol = null;      // best move list found so far
let bestLen = Infinity;  // its length
let p1GoalCap = 0;       // max phase-1 goals to finish per d1 round
let p1GoalCount = 0;
let p2LimitCap = 0;      // max phase-2 depth allowed in this pass

function dfs2(depth, maxDepth, lastFace1) {
  if (++nodeCount > nodeBudget) throw ABORT;
  const cp = p2CP[depth], ep = p2EP[depth], sp = p2SP[depth];
  const rem = maxDepth - depth;
  const est = Math.max(pruneCP[cp * 24 + sp], pruneEP[ep * 24 + sp]);
  if (est > rem) return false;
  if (cp === 0 && ep === 0 && sp === 0) return true;
  if (rem === 0) return false;
  const lastFace = depth > 0 ? FACE_OF[P2_MOVES[p2Move[depth - 1]]] : lastFace1;
  for (let k = 0; k < 10; k++) {
    const m = P2_MOVES[k];
    const f = FACE_OF[m];
    if (f === lastFace) continue;
    if (lastFace >= 0 && f === OPP_FACE[lastFace] && f < lastFace) continue;
    p2Move[depth] = k;
    p2CP[depth + 1] = cPermMove[cp * 10 + k];
    p2EP[depth + 1] = ePermMove[ep * 10 + k];
    p2SP[depth + 1] = sPermMove[sp * 10 + k];
    if (dfs2(depth + 1, maxDepth, lastFace1)) return true;
  }
  return false;
}

// Solve phase 2 for the cube obtained by applying the first n1 phase-1 moves
// to startCubie. Only solutions with total length < bestLen are of interest.
// Returns true (and updates bestSol/bestLen) on improvement.
function tryPhase2(n1) {
  let c = {
    cp: startCubie.cp.slice(), co: startCubie.co.slice(),
    ep: startCubie.ep.slice(), eo: startCubie.eo.slice(),
  };
  for (let i = 0; i < n1; i++) c = multiply(c, MOVE_CUBES[p1Move[i]]);
  const cp = getCPerm(c), ep = getEPerm(c), sp = getSPerm(c);
  const lb2 = Math.max(pruneCP[cp * 24 + sp], pruneEP[ep * 24 + sp]);
  const limit = Math.min(bestLen - 1 - n1, p2LimitCap);
  if (lb2 > limit) return false;
  p2CP[0] = cp; p2EP[0] = ep; p2SP[0] = sp;
  const lastFace1 = n1 > 0 ? FACE_OF[p1Move[n1 - 1]] : -1;
  for (let d = lb2; d <= limit; d++) {
    if (dfs2(0, d, lastFace1)) {
      const sol = [];
      for (let i = 0; i < n1; i++) sol.push(p1Move[i]);
      for (let i = 0; i < d; i++) sol.push(P2_MOVES[p2Move[i]]);
      bestSol = sol;
      bestLen = sol.length;
      return true;
    }
  }
  return false;
}

// Enumerate phase-1 prefixes of length <= d1 that reach G1, finishing each
// with tryPhase2. Pruning: phase-1 lower bound must fit in the moves left.
function dfs1(depth, d1) {
  if (++nodeCount > nodeBudget) throw ABORT;
  const twist = p1Twist[depth], flip = p1Flip[depth], slice = p1Slice[depth];
  const est = Math.max(pruneTS[twist * 495 + slice], pruneFS[flip * 495 + slice]);
  if (est > d1 - depth) return;
  if (twist === 0 && flip === 0 && slice === 0) {
    if (depth < bestLen) {
      p1GoalCount++;
      tryPhase2(depth);
      if (p1GoalCount >= p1GoalCap) throw ABORT;
    }
    return; // first G1 hit on this path: do not extend past it (see header)
  }
  if (depth === d1) return;
  const lastFace = depth > 0 ? FACE_OF[p1Move[depth - 1]] : -1;
  for (let m = 0; m < 18; m++) {
    const f = FACE_OF[m];
    if (f === lastFace) continue;
    if (lastFace >= 0 && f === OPP_FACE[lastFace] && f < lastFace) continue;
    p1Move[depth] = m;
    p1Twist[depth + 1] = twistMove[twist * 18 + m];
    p1Flip[depth + 1] = flipMove[flip * 18 + m];
    p1Slice[depth + 1] = sliceMove[slice * 18 + m];
    dfs1(depth + 1, d1);
  }
}

function solvePass(cubie, maxD1, goalCap, limitCap, budget) {
  nodeCount = 0;
  nodeBudget = budget;
  p1GoalCap = goalCap;
  p2LimitCap = limitCap;
  p1Twist[0] = getTwist(cubie);
  p1Flip[0] = getFlip(cubie);
  p1Slice[0] = getSlice(cubie);
  const lb1 = Math.max(pruneTS[p1Twist[0] * 495 + p1Slice[0]],
    pruneFS[p1Flip[0] * 495 + p1Slice[0]]);
  try {
    for (let d1 = lb1; d1 <= maxD1; d1++) {
      if (bestLen <= d1) break; // longer phase 1 cannot improve the total
      p1GoalCount = 0;
      try {
        dfs1(0, d1);
      } catch (e) {
        if (e !== ABORT) throw e;
        // Goal cap for this round reached (or budget exhausted): if the node
        // budget is spent we are done; otherwise continue with the next d1.
        if (nodeCount > nodeBudget) break;
      }
    }
  } catch (e) {
    if (e !== ABORT) throw e;
  }
}

// Inverse of a cubie state (C * C^-1 = identity under multiply()).
function inverseCubie(c) {
  const inv = solvedCubie();
  for (let i = 0; i < 8; i++) inv.cp[c.cp[i]] = i;
  for (let i = 0; i < 8; i++) inv.co[i] = (3 - c.co[inv.cp[i]]) % 3;
  for (let i = 0; i < 12; i++) inv.ep[c.ep[i]] = i;
  for (let i = 0; i < 12; i++) inv.eo[i] = c.eo[inv.ep[i]];
  return inv;
}
// Inverse of a move sequence: reverse order, each move inverted (1<->3, 2<->2).
function inverseSequence(sol) {
  const out = [];
  for (let i = sol.length - 1; i >= 0; i--) {
    const m = sol[i];
    out.push(m - (m % 3) + (2 - (m % 3)));
  }
  return out;
}

// Run the two-phase search on one cubie; returns the best move list or null.
function runSearch(cubie) {
  startCubie = cubie;
  bestSol = null;
  bestLen = Infinity;
  // Main pass: phase-1 depth up to 14, up to 5000 finished phase-1 prefixes
  // per round, phase-2 depth up to 24, all inside the node budget.
  solvePass(cubie, 14, 5000, 24, NODE_BUDGET_PER_INSTANCE);
  if (!bestSol) {
    // Emergency fallback (not expected for legal inputs): wider and deeper,
    // effectively unbounded budget, still fully deterministic.
    solvePass(cubie, 16, 100000, 26, Number.POSITIVE_INFINITY);
  }
  return bestSol;
}

function cubiesEqual(a, b) {
  for (let i = 0; i < 8; i++) if (a.cp[i] !== b.cp[i] || a.co[i] !== b.co[i]) return false;
  for (let i = 0; i < 12; i++) if (a.ep[i] !== b.ep[i] || a.eo[i] !== b.eo[i]) return false;
  return true;
}

// Whole-cube rotations used as alternative search viewpoints: conjugating the
// cube by a rotation makes a different face pair play the U/D (phase) axis,
// which explores different two-phase decompositions. A rotation state is just
// the facelet->cubie parse of a rotated solved cube; the move map sends each
// move m to R*m*R^-1, again a single face move.
let rotCache = null;
function getRotations() {
  if (rotCache) return rotCache;
  const mk = (str) => {
    const R = faceletToCubie(str);
    const invR = inverseCubie(R);
    const map = new Array(18).fill(-1);
    for (let m = 0; m < 18; m++) {
      const conj = multiply(multiply(R, MOVE_CUBES[m]), invR);
      for (let n = 0; n < 18; n++) {
        if (cubiesEqual(conj, MOVE_CUBES[n])) { map[m] = n; break; }
      }
    }
    return { R, invR, map };
  };
  const identity = {
    R: solvedCubie(), invR: solvedCubie(),
    map: Array.from({ length: 18 }, (_, i) => i),
  };
  // Axis A (phase axis = F-B): U shows F, F shows D, D shows B, B shows U.
  const strA = 'F'.repeat(9) + 'R'.repeat(9) + 'D'.repeat(9) + 'B'.repeat(9) + 'L'.repeat(9) + 'U'.repeat(9);
  // Axis B (phase axis = R-L): U shows R, R shows D, D shows L, L shows U.
  const strB = 'R'.repeat(9) + 'D'.repeat(9) + 'F'.repeat(9) + 'L'.repeat(9) + 'U'.repeat(9) + 'B'.repeat(9);
  rotCache = [identity, mk(strA), mk(strB)];
  return rotCache;
}

function solveCubie(cubie) {
  const twist = getTwist(cubie), flip = getFlip(cubie), slice = getSlice(cubie);
  if (twist === 0 && flip === 0 && slice === 0 &&
      getCPerm(cubie) === 0 && getEPerm(cubie) === 0 && getSPerm(cubie) === 0) {
    return [];
  }
  // Six deterministic viewpoints: 3 phase axes x {cube, inverse cube}.
  // Each explores different phase-1 prefixes; keep the shortest solution.
  let best = null;
  for (const rot of getRotations()) {
    const conj = multiply(multiply(rot.invR, cubie), rot.R);
    const s1 = runSearch(conj);
    if (s1) {
      const mapped = s1.map((m) => rot.map[m]);
      if (!best || mapped.length < best.length) best = mapped;
    }
    const s2raw = runSearch(inverseCubie(conj));
    if (s2raw) {
      const mapped = inverseSequence(s2raw).map((m) => rot.map[m]);
      if (!best || mapped.length < best.length) best = mapped;
    }
  }
  return best || [];
}

const MOVE_NAME = [];
for (let f = 0; f < 6; f++) {
  const L = 'URFDLB'[f];
  MOVE_NAME.push(L, L + '2', L + "'");
}

function solveFaceletString(str) {
  const cubie = faceletToCubie(str);
  const sol = solveCubie(cubie);
  return sol.map((m) => MOVE_NAME[m]).join(' ');
}

// ---------------------------------------------------------------------------
// Main: solve i001..i010.
// ---------------------------------------------------------------------------
function main() {
  buildTables();
  const inDir = process.env.MAKEFUN_INPUT_DIR || '/input';
  const outDir = process.env.MAKEFUN_OUTPUT_DIR || '/output';
  for (let i = 1; i <= 10; i++) {
    const id = 'i' + String(i).padStart(3, '0');
    const raw = readFileSync(join(inDir, id, 'cube.txt'), 'utf8');
    const str = raw.replace(/\s+/g, '');
    const solution = solveFaceletString(str);
    mkdirSync(join(outDir, id), { recursive: true });
    writeFileSync(join(outDir, id, 'solution.txt'), solution);
  }
}

main();
