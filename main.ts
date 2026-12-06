// rubiks-cube-solver: a from-scratch Kociemba two-phase solver.
//
// Reads  /input/<id>/cube.txt  (54-char facelet string, U/R/F/D/L/B order)
// Writes /output/<id>/solution.txt (space-separated moves, e.g. "U R' F2").
//
// Deterministic by construction: the search is bounded by fixed NODE budgets
// only -- it never reads the wall clock, never reads the environment as a
// source of variation, and uses no randomness, so two runs on the same input
// produce byte-identical outputs. (MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR are
// the harness's own mount stand-ins for local `--driver process` runs; on the
// live server they are unset and the program falls back to /input, /output.)
//
// Method (standard Kociemba two-phase, implemented from the cubie model):
//   phase 1: reach the subgroup G1 (all corners/edges oriented, slice edges
//     in the slice) with an IDA* search over 18 moves, pruned by the
//     slice x twist and slice x flip tables.
//   phase 2: solve inside G1 with an IDA* search over the 10 G1 moves
//     (U/U2/U'/D/D2/D'/R2/L2/F2/B2), pruned by the corner-permutation,
//     U/D-edge-permutation and slice tables.
//   The search is repeated over all 24 whole-cube orientations and over the
//   inverse cube (an inverse solution, inverted, solves the original), and
//   the shortest verified solution wins. Every candidate is verified by
//   applying it to the original cube before it is accepted.

import * as fs from 'node:fs';
import * as path from 'node:path';

// ---------------------------------------------------------------------------
// Tunable budgets (node counts, not wall time -- determinism requirement)
// ---------------------------------------------------------------------------
const TOTAL_NODES_PER_CUBE = 1000000000; // global node budget per cube
const P1_NODE_CAP = 10000000; // max nodes for one phase-1 variant search
const P2_NODE_CAP = 20000000; // max nodes for one phase-2 attempt
const MAX_VARIANTS_PER_CUBE = 48; // orientations tried per cube (best first)
const MAX_P2_PER_VARIANT = 100; // phase-2 attempts per phase-1 variant set
const MAX_P1_SOLUTIONS = 300; // phase-1 solutions collected at minimal depth
const P1_MAX_DEPTH = 14; // phase-1 depth cap
const P2_MAX_DEPTH = 18; // phase-2 depth cap
const EARLY_STOP_LEN = 18; // stop searching variants once this good

// ---------------------------------------------------------------------------
// Faces: U=0 R=1 F=2 D=3 L=4 B=5.  Move index = face*3 + (power-1),
// power 1 = quarter turn clockwise, 2 = half turn, 3 = quarter turn prime.
// ---------------------------------------------------------------------------
const MOVE_NAMES = [
  'U', 'U2', "U'", 'R', 'R2', "R'", 'F', 'F2', "F'",
  'D', 'D2', "D'", 'L', 'L2', "L'", 'B', 'B2', "B'",
];
// The 10 moves of the phase-2 subgroup G1 (indices into the 18-move list).
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const P2_INDEX = new Array(18).fill(-1);
for (let i = 0; i < P2_MOVES.length; i++) P2_INDEX[P2_MOVES[i]] = i;

// Corner order: URF UFL ULB UBR DFR DLF DBL DRB
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const CORNER_COLOR = [
  ['U', 'R', 'F'], ['U', 'F', 'L'], ['U', 'L', 'B'], ['U', 'B', 'R'],
  ['D', 'F', 'R'], ['D', 'L', 'F'], ['D', 'B', 'L'], ['D', 'R', 'B'],
];
// Edge order: UR UF UL UB DR DF DL DB FR FL BL BR
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const EDGE_COLOR = [
  ['U', 'R'], ['U', 'F'], ['U', 'L'], ['U', 'B'],
  ['D', 'R'], ['D', 'F'], ['D', 'L'], ['D', 'B'],
  ['F', 'R'], ['F', 'L'], ['B', 'L'], ['B', 'R'],
];

// Base move tables: one clockwise quarter turn of face f.
// cpB[f][i] = position the cubie now at position i came from;
// coB[f][i] = orientation delta gained by the cubie landing at position i.
// (Same convention for epB / eoB.)
const CP_B = [
  [3, 0, 1, 2, 4, 5, 6, 7],
  [4, 1, 2, 0, 7, 5, 6, 3],
  [1, 5, 2, 3, 0, 4, 6, 7],
  [0, 1, 2, 3, 5, 6, 7, 4],
  [0, 2, 6, 3, 4, 1, 5, 7],
  [0, 1, 3, 7, 4, 5, 2, 6],
];
const CO_B = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const EP_B = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11],
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0],
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11],
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11],
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11],
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7],
];
const EO_B = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
// Binomial coefficients C(n, k), n <= 12, k <= 4 (slice coordinate).
const CNK: number[][] = [];
for (let n = 0; n <= 12; n++) {
  CNK[n] = [1];
  for (let k = 1; k <= 4; k++) {
    CNK[n][k] = k > n ? 0 : CNK[n - 1][k - 1] + (CNK[n - 1][k] || 0);
  }
}

// ---------------------------------------------------------------------------
// Cubie model
// ---------------------------------------------------------------------------
interface Cubie { cp: number[]; co: number[]; ep: number[]; eo: number[]; }

function solvedCubie(): Cubie {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

function faceletToCubie(s: string): Cubie {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const f0 = s[CORNER_FACELET[i][0]];
    const f1 = s[CORNER_FACELET[i][1]];
    const f2 = s[CORNER_FACELET[i][2]];
    let j = -1;
    for (let k = 0; k < 8; k++) {
      const c = CORNER_COLOR[k];
      if ((c[0] === f0 || c[0] === f1 || c[0] === f2) &&
          (c[1] === f0 || c[1] === f1 || c[1] === f2) &&
          (c[2] === f0 || c[2] === f1 || c[2] === f2)) { j = k; break; }
    }
    if (j < 0) throw new Error('bad corner at position ' + i);
    cp[i] = j;
    co[i] = f0 === CORNER_COLOR[j][0] ? 0 : f1 === CORNER_COLOR[j][0] ? 1 : 2;
  }
  for (let i = 0; i < 12; i++) {
    const f0 = s[EDGE_FACELET[i][0]];
    const f1 = s[EDGE_FACELET[i][1]];
    let j = -1;
    for (let k = 0; k < 12; k++) {
      const c = EDGE_COLOR[k];
      if ((c[0] === f0 && c[1] === f1) || (c[0] === f1 && c[1] === f0)) { j = k; break; }
    }
    if (j < 0) throw new Error('bad edge at position ' + i);
    ep[i] = j;
    eo[i] = f0 === EDGE_COLOR[j][0] ? 0 : 1;
  }
  return { cp, co, ep, eo };
}

function cubieToFacelet(c: Cubie): string[] {
  const f = new Array(54);
  // Centers never move.
  f[4] = 'U'; f[13] = 'R'; f[22] = 'F'; f[31] = 'D'; f[40] = 'L'; f[49] = 'B';
  for (let i = 0; i < 8; i++) {
    const cubie = c.cp[i];
    const ori = c.co[i];
    for (let j = 0; j < 3; j++) {
      f[CORNER_FACELET[i][j]] = CORNER_COLOR[cubie][(j - ori + 3) % 3];
    }
  }
  for (let i = 0; i < 12; i++) {
    const cubie = c.ep[i];
    const ori = c.eo[i];
    for (let j = 0; j < 2; j++) {
      f[EDGE_FACELET[i][j]] = EDGE_COLOR[cubie][(j - ori + 2) % 2];
    }
  }
  return f;
}

function inverseCubie(c: Cubie): Cubie {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}

function isSolvedCubie(c: Cubie): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ---------------------------------------------------------------------------
// 18-move tables: compose the base quarter turns (A then B: perm[i] =
// permA[permB[i]], delta[i] = deltaA[permB[i]] + deltaB[i]).
// ---------------------------------------------------------------------------
const CP18: number[][] = [];
const CO18: number[][] = [];
const EP18: number[][] = [];
const EO18: number[][] = [];
{
  const composeC = (pA: number[], dA: number[], pB: number[], dB: number[], mod: number) => {
    const p = new Array(pA.length);
    const d = new Array(pA.length);
    for (let i = 0; i < pA.length; i++) { p[i] = pA[pB[i]]; d[i] = (dA[pB[i]] + dB[i]) % mod; }
    return [p, d];
  };
  for (let f = 0; f < 6; f++) {
    const [cp2, co2] = composeC(CP_B[f], CO_B[f], CP_B[f], CO_B[f], 3);
    const [ep2, eo2] = composeC(EP_B[f], EO_B[f], EP_B[f], EO_B[f], 2);
    const [cp3, co3] = composeC(cp2, co2, CP_B[f], CO_B[f], 3);
    const [ep3, eo3] = composeC(ep2, eo2, EP_B[f], EO_B[f], 2);
    CP18[f * 3] = CP_B[f]; CO18[f * 3] = CO_B[f]; EP18[f * 3] = EP_B[f]; EO18[f * 3] = EO_B[f];
    CP18[f * 3 + 1] = cp2; CO18[f * 3 + 1] = co2; EP18[f * 3 + 1] = ep2; EO18[f * 3 + 1] = eo2;
    CP18[f * 3 + 2] = cp3; CO18[f * 3 + 2] = co3; EP18[f * 3 + 2] = ep3; EO18[f * 3 + 2] = eo3;
  }
}

function applyMoveCubie(c: Cubie, m: number): Cubie {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  const P = CP18[m];
  const D = CO18[m];
  const Q = EP18[m];
  const E = EO18[m];
  for (let i = 0; i < 8; i++) { cp[i] = c.cp[P[i]]; co[i] = (c.co[P[i]] + D[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = c.ep[Q[i]]; eo[i] = (c.eo[Q[i]] + E[i]) % 2; }
  return { cp, co, ep, eo };
}

function applyMovesCubie(c: Cubie, moves: number[]): Cubie {
  let cur = c;
  for (const m of moves) cur = applyMoveCubie(cur, m);
  return cur;
}

function verifySolution(c: Cubie, moves: number[]): boolean {
  return isSolvedCubie(applyMovesCubie(c, moves));
}

// ---------------------------------------------------------------------------
// Coordinates
// ---------------------------------------------------------------------------
function getTwist(co: number[]): number {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}
function setTwist(t: number): number[] {
  const co = new Array(8);
  let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = t % 3; sum += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function getFlip(eo: number[]): number {
  let f = 0;
  for (let i = 0; i < 11; i++) f = (f << 1) | eo[i];
  return f;
}
function setFlip(f: number): number[] {
  const eo = new Array(12);
  let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = f & 1; sum += eo[i]; f >>= 1; }
  eo[11] = sum % 2;
  return eo;
}
// Slice: colex rank of the positions of the 4 slice edges (FR, FL, BL, BR).
function getSlice(ep: number[]): number {
  let idx = 0;
  let s = 0;
  for (let j = 11; j >= 0; j--) {
    if (ep[j] >= 8) { idx += CNK[11 - j][s + 1]; s++; }
  }
  return idx;
}
function setSlice(idx: number): number[] {
  const ep = new Array(12);
  const q = new Array(4);
  let rest = idx;
  let maxQ = 11;
  for (let k = 4; k >= 1; k--) {
    let qq = maxQ;
    while (qq >= 0 && CNK[qq][k] > rest) qq--;
    q[k - 1] = qq;
    rest -= CNK[qq][k];
    maxQ = qq - 1;
  }
  // reversed positions q[0] < q[1] < q[2] < q[3]; original positions 11 - q.
  const slicePos = [11 - q[3], 11 - q[2], 11 - q[1], 11 - q[0]];
  let next = 0;
  let si = 0;
  for (let i = 0; i < 12; i++) {
    if (si < 4 && i === slicePos[si]) { ep[i] = 8 + si; si++; }
    else { ep[i] = next++; }
  }
  return ep;
}
// Corner permutation: Lehmer code (factorial number system).
function getCP(cp: number[]): number {
  let idx = 0;
  for (let i = 0; i < 7; i++) {
    let cnt = 0;
    for (let j = i + 1; j < 8; j++) if (cp[j] < cp[i]) cnt++;
    idx += cnt * FACT[7 - i];
  }
  return idx;
}
function setCP(idx: number): number[] {
  const cp = new Array(8);
  const rest = [0, 1, 2, 3, 4, 5, 6, 7];
  let r = idx;
  for (let i = 0; i < 8; i++) {
    const f = FACT[7 - i];
    const k = (r / f) | 0;
    cp[i] = rest.splice(k, 1)[0];
    r %= f;
  }
  return cp;
}
// Slice-edge permutation (phase 2 only): the 4 slice edges FR/FL/BL/BR sit
// at positions 8..11 in G1. The colex "slice" coordinate only records THAT
// they are in the slice, not their order among themselves -- so phase 2 must
// track their Lehmer code (0..23) as well, or a "solved" (cp, ud, slice)
// state can still have the slice edges permuted.
function getSlicePerm(ep: number[]): number {
  const v = [ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8];
  let idx = 0;
  for (let i = 0; i < 3; i++) {
    let cnt = 0;
    for (let j = i + 1; j < 4; j++) if (v[j] < v[i]) cnt++;
    idx += cnt * FACT[3 - i];
  }
  return idx;
}
function setSlicePerm(p: number): number[] {
  const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  const rest = [0, 1, 2, 3];
  let r = p;
  for (let i = 0; i < 4; i++) {
    const f = FACT[3 - i];
    const k = (r / f) | 0;
    ep[8 + i] = rest.splice(k, 1)[0] + 8;
    r %= f;
  }
  return ep;
}
// U/D-edge permutation: Lehmer code of ep[0..7].
function getUD(ep: number[]): number {
  let idx = 0;
  for (let i = 0; i < 7; i++) {
    let cnt = 0;
    for (let j = i + 1; j < 8; j++) if (ep[j] < ep[i]) cnt++;
    idx += cnt * FACT[7 - i];
  }
  return idx;
}
function setUD(idx: number): number[] {
  const ep = new Array(12);
  const rest = [0, 1, 2, 3, 4, 5, 6, 7];
  let r = idx;
  for (let i = 0; i < 8; i++) {
    const f = FACT[7 - i];
    const k = (r / f) | 0;
    ep[i] = rest.splice(k, 1)[0];
    r %= f;
  }
  ep[8] = 8; ep[9] = 9; ep[10] = 10; ep[11] = 11;
  return ep;
}

// ---------------------------------------------------------------------------
// Coordinate move tables (built once at startup)
// ---------------------------------------------------------------------------
let TWIST_MOVE: Int16Array;
let FLIP_MOVE: Int16Array;
let SLICE_MOVE: Int16Array;
let CP_MOVE: Int32Array; // [40320 * 10], phase-2 moves only (values up to 40319 -- Int32, NOT Int16)
let UD_MOVE: Int32Array; // [40320 * 10], phase-2 moves only
let SLICEPERM_MOVE: Int16Array; // [24 * 10], phase-2 moves only

function buildMoveTables(): void {
  TWIST_MOVE = new Int16Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const co = setTwist(t);
    for (let m = 0; m < 18; m++) {
      const P = CP18[m];
      const D = CO18[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = (co[P[i]] + D[i]) % 3;
      TWIST_MOVE[t * 18 + m] = getTwist(nc);
    }
  }
  FLIP_MOVE = new Int16Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    const eo = setFlip(f);
    for (let m = 0; m < 18; m++) {
      const Q = EP18[m];
      const E = EO18[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = (eo[Q[i]] + E[i]) % 2;
      FLIP_MOVE[f * 18 + m] = getFlip(ne);
    }
  }
  SLICE_MOVE = new Int16Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const ep = setSlice(s);
    for (let m = 0; m < 18; m++) {
      const Q = EP18[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = ep[Q[i]];
      SLICE_MOVE[s * 18 + m] = getSlice(ne);
    }
  }
  CP_MOVE = new Int32Array(40320 * 10);
  for (let p = 0; p < 40320; p++) {
    const cp = setCP(p);
    for (let k = 0; k < 10; k++) {
      const m = P2_MOVES[k];
      const P = CP18[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = cp[P[i]];
      CP_MOVE[p * 10 + k] = getCP(nc);
    }
  }
  UD_MOVE = new Int32Array(40320 * 10);
  for (let e = 0; e < 40320; e++) {
    const ep = setUD(e);
    for (let k = 0; k < 10; k++) {
      const m = P2_MOVES[k];
      const Q = EP18[m];
      const ne = new Array(8);
      for (let i = 0; i < 8; i++) ne[i] = ep[Q[i]];
      UD_MOVE[e * 10 + k] = getUD(ne);
    }
  }
  SLICEPERM_MOVE = new Int16Array(24 * 10);
  for (let p = 0; p < 24; p++) {
    const ep = setSlicePerm(p);
    for (let k = 0; k < 10; k++) {
      const m = P2_MOVES[k];
      const Q = EP18[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = ep[Q[i]];
      SLICEPERM_MOVE[p * 10 + k] = getSlicePerm(ne);
    }
  }
}

// ---------------------------------------------------------------------------
// Pruning tables (BFS from the solved coordinate, built once at startup)
// ---------------------------------------------------------------------------
let TWIST_PRUN: Int8Array;
let FLIP_PRUN: Int8Array;
let SLICE_PRUN: Int8Array;
let SLICE_TWIST_PRUN: Int8Array; // [495 * 2187]
let SLICE_FLIP_PRUN: Int8Array; // [495 * 2048]
let CP_PRUN: Int8Array;
let UD_PRUN: Int8Array;
let SLICEPERM_PRUN: Int8Array;
// Combined phase-2 tables: (corner perm x slice perm) and (UD-edge perm x
// slice perm). Much tighter than the separate tables, which is what makes
// phase-2 IDA* affordable: the bound is the max of the two joint distances.
let CPSP_PRUN: Int8Array; // [40320 * 24]
let UDSP_PRUN: Int8Array; // [40320 * 24]

function bfsSingle(size: number, moveTable: Int16Array | Int32Array, nMoves: number): Int8Array {
  const prun = new Int8Array(size).fill(-1);
  prun[0] = 0;
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const s = queue[head++];
    const d = prun[s];
    const base = s * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ns = moveTable[base + m];
      if (prun[ns] < 0) { prun[ns] = d + 1; queue[tail++] = ns; }
    }
  }
  return prun;
}

function buildPrunTables(): void {
  TWIST_PRUN = bfsSingle(2187, TWIST_MOVE, 18);
  FLIP_PRUN = bfsSingle(2048, FLIP_MOVE, 18);
  SLICE_PRUN = bfsSingle(495, SLICE_MOVE, 18);
  CP_PRUN = bfsSingle(40320, CP_MOVE, 10);
  UD_PRUN = bfsSingle(40320, UD_MOVE, 10);
  SLICEPERM_PRUN = bfsSingle(24, SLICEPERM_MOVE, 10);
  // Combined (cp, slicePerm) table.
  {
    const size = 40320 * 24;
    const prun = new Int8Array(size).fill(-1);
    prun[0] = 0;
    const queue = new Int32Array(size);
    let head = 0;
    let tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const idx = queue[head++];
      const d = prun[idx];
      const cp = (idx / 24) | 0;
      const sp = idx - cp * 24;
      const cpb = cp * 10;
      const spb = sp * 10;
      for (let k = 0; k < 10; k++) {
        const nidx = CP_MOVE[cpb + k] * 24 + SLICEPERM_MOVE[spb + k];
        if (prun[nidx] < 0) { prun[nidx] = d + 1; queue[tail++] = nidx; }
      }
    }
    CPSP_PRUN = prun;
  }
  // Combined (ud, slicePerm) table.
  {
    const size = 40320 * 24;
    const prun = new Int8Array(size).fill(-1);
    prun[0] = 0;
    const queue = new Int32Array(size);
    let head = 0;
    let tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const idx = queue[head++];
      const d = prun[idx];
      const ud = (idx / 24) | 0;
      const sp = idx - ud * 24;
      const udb = ud * 10;
      const spb = sp * 10;
      for (let k = 0; k < 10; k++) {
        const nidx = UD_MOVE[udb + k] * 24 + SLICEPERM_MOVE[spb + k];
        if (prun[nidx] < 0) { prun[nidx] = d + 1; queue[tail++] = nidx; }
      }
    }
    UDSP_PRUN = prun;
  }
  // Combined slice x twist table.
  {
    const size = 495 * 2187;
    const prun = new Int8Array(size).fill(-1);
    prun[0] = 0;
    const queue = new Int32Array(size);
    let head = 0;
    let tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const idx = queue[head++];
      const d = prun[idx];
      const s = (idx / 2187) | 0;
      const t = idx - s * 2187;
      const sb = s * 18;
      const tb = t * 18;
      for (let m = 0; m < 18; m++) {
        const nidx = SLICE_MOVE[sb + m] * 2187 + TWIST_MOVE[tb + m];
        if (prun[nidx] < 0) { prun[nidx] = d + 1; queue[tail++] = nidx; }
      }
    }
    SLICE_TWIST_PRUN = prun;
  }
  // Combined slice x flip table.
  {
    const size = 495 * 2048;
    const prun = new Int8Array(size).fill(-1);
    prun[0] = 0;
    const queue = new Int32Array(size);
    let head = 0;
    let tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const idx = queue[head++];
      const d = prun[idx];
      const s = (idx / 2048) | 0;
      const f = idx - s * 2048;
      const sb = s * 18;
      const fb = f * 18;
      for (let m = 0; m < 18; m++) {
        const nidx = SLICE_MOVE[sb + m] * 2048 + FLIP_MOVE[fb + m];
        if (prun[nidx] < 0) { prun[nidx] = d + 1; queue[tail++] = nidx; }
      }
    }
    SLICE_FLIP_PRUN = prun;
  }
}

// ---------------------------------------------------------------------------
// Whole-cube rotations (24). A rotation is a 3x3 signed permutation matrix
// with determinant +1: out[i] = signs[i] * in[perm[i]].
// facePerm[q] = source facelet index whose sticker lands at facelet q.
// invFace[g]  = face of the original cube that sits at face g after rotation,
//               so a move on face g of the rotated cube is a move on face
//               invFace[g] of the original cube.
// ---------------------------------------------------------------------------
const FACE_NRM = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const FACELET_POS: number[][] = [];
const FACELET_NRM: number[][] = [];
{
  for (let f = 0; f < 6; f++) {
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const idx = f * 9 + r * 3 + c;
        let pos: number[];
        if (f === 0) pos = [c - 1, 1, r - 1];
        else if (f === 1) pos = [1, 1 - r, 1 - c];
        else if (f === 2) pos = [c - 1, 1 - r, 1];
        else if (f === 3) pos = [c - 1, -1, 1 - r];
        else if (f === 4) pos = [-1, 1 - r, c - 1];
        else pos = [1 - c, 1 - r, -1];
        FACELET_POS[idx] = pos;
        FACELET_NRM[idx] = FACE_NRM[f];
      }
    }
  }
}

interface Rotation {
  facePerm: number[];
  invFace: number[];
  // Direct cubie rotation tables (rotation as a permutation of cubies).
  cpPerm: number[]; // newCp[i] = oldCp[cpPerm[i]]
  coMap: number[][]; // newCo[i] = coMap[cpPerm[i]][oldCo[cpPerm[i]]]
  epPerm: number[]; // newEp[i] = oldEp[epPerm[i]]
  eoMap: number[][]; // newEo[i] = eoMap[epPerm[i]][oldEo[epPerm[i]]]
}

// 3D coordinates of corner / edge positions (x right, y up, z front).
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];
// Facelet normals of each corner / edge position, in CORNER_FACELET /
// EDGE_FACELET order.
const CORNER_NRM: number[][][] = [];
const EDGE_NRM: number[][][] = [];
for (let i = 0; i < 8; i++) CORNER_NRM[i] = CORNER_FACELET[i].map((f) => FACE_NRM[(f / 9) | 0]);
for (let i = 0; i < 12; i++) EDGE_NRM[i] = EDGE_FACELET[i].map((f) => FACE_NRM[(f / 9) | 0]);

function buildRotations(): Rotation[] {
  const lookup = new Map<string, number>();
  for (let i = 0; i < 54; i++) {
    lookup.set(FACELET_POS[i].join(',') + '|' + FACELET_NRM[i].join(','), i);
  }
  const faceFromNormal = (n: number[]): number => {
    for (let f = 0; f < 6; f++) {
      if (FACE_NRM[f][0] === n[0] && FACE_NRM[f][1] === n[1] && FACE_NRM[f][2] === n[2]) return f;
    }
    return -1;
  };
  const perms = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
  const permSign = [1, -1, -1, 1, 1, -1];
  const rots: Rotation[] = [];
  for (let pi = 0; pi < 6; pi++) {
    const p = perms[pi];
    for (let mask = 0; mask < 8; mask++) {
      const s = [(mask & 1) ? -1 : 1, (mask & 2) ? -1 : 1, (mask & 4) ? -1 : 1];
      if (permSign[pi] * s[0] * s[1] * s[2] !== 1) continue;
      // Inverse matrix: in[j] = s[invP[j]] * out[invP[j]].
      const invP = [0, 0, 0];
      for (let i = 0; i < 3; i++) invP[p[i]] = i;
      const invS = [s[invP[0]], s[invP[1]], s[invP[2]]];
      const facePerm = new Array(54);
      for (let q = 0; q < 54; q++) {
        const pq = FACELET_POS[q];
        const nq = FACELET_NRM[q];
        const sp = [invS[0] * pq[invP[0]], invS[1] * pq[invP[1]], invS[2] * pq[invP[2]]];
        const sn = [invS[0] * nq[invP[0]], invS[1] * nq[invP[1]], invS[2] * nq[invP[2]]];
        const src = lookup.get(sp.join(',') + '|' + sn.join(','));
        if (src === undefined) throw new Error('rotation lookup failed');
        facePerm[q] = src;
      }
      const invFace = new Array(6);
      for (let f = 0; f < 6; f++) {
        const nf = FACE_NRM[f];
        const mn = [s[0] * nf[p[0]], s[1] * nf[p[1]], s[2] * nf[p[2]]];
        invFace[faceFromNormal(mn)] = f;
      }
      // Direct cubie rotation tables. applyM maps a 3D vector by M.
      const applyM = (v: number[]): number[] => [s[0] * v[p[0]], s[1] * v[p[1]], s[2] * v[p[2]]];
      const cornerAt = new Map<string, number>();
      for (let i = 0; i < 8; i++) cornerAt.set(CORNER_POS[i].join(','), i);
      const edgeAt = new Map<string, number>();
      for (let i = 0; i < 12; i++) edgeAt.set(EDGE_POS[i].join(','), i);
      const cpPerm = new Array(8);
      const coMap: number[][] = [];
      for (let i = 0; i < 8; i++) {
        const dest = cornerAt.get(applyM(CORNER_POS[i]).join(','));
        if (dest === undefined) throw new Error('corner rotation lookup failed');
        cpPerm[dest] = i;
        const row = [0, 0, 0];
        for (let o = 0; o < 3; o++) {
          const nn = applyM(CORNER_NRM[i][o]);
          for (let k = 0; k < 3; k++) {
            const nk = CORNER_NRM[dest][k];
            if (nk[0] === nn[0] && nk[1] === nn[1] && nk[2] === nn[2]) { row[o] = k; break; }
          }
        }
        coMap[i] = row;
      }
      const epPerm = new Array(12);
      const eoMap: number[][] = [];
      for (let i = 0; i < 12; i++) {
        const dest = edgeAt.get(applyM(EDGE_POS[i]).join(','));
        if (dest === undefined) throw new Error('edge rotation lookup failed');
        epPerm[dest] = i;
        const row = [0, 0];
        for (let o = 0; o < 2; o++) {
          const nn = applyM(EDGE_NRM[i][o]);
          for (let k = 0; k < 2; k++) {
            const nk = EDGE_NRM[dest][k];
            if (nk[0] === nn[0] && nk[1] === nn[1] && nk[2] === nn[2]) { row[o] = k; break; }
          }
        }
        eoMap[i] = row;
      }
      rots.push({ facePerm, invFace, cpPerm, coMap, epPerm, eoMap });
    }
  }
  if (rots.length !== 24) throw new Error('expected 24 rotations, got ' + rots.length);
  return rots;
}

let ROTATIONS: Rotation[];

function rotateCubie(c: Cubie, rot: Rotation): Cubie {
  // Rotate by permuting the facelets. The rotated facelets have permuted
  // centres, but the cubie model takes the centres as its fixed reference
  // frame, so relabel the colours back to the standard scheme (centre of
  // face f becomes that face's own colour) before parsing.
  const f = cubieToFacelet(c);
  const rf = new Array(54);
  for (let q = 0; q < 54; q++) rf[q] = f[rot.facePerm[q]];
  const std = ['U', 'R', 'F', 'D', 'L', 'B'];
  const relabel: Record<string, string> = {};
  for (let face = 0; face < 6; face++) relabel[rf[face * 9 + 4]] = std[face];
  return faceletToCubie(rf.map((ch) => relabel[ch]).join(''));
}

function invMove(m: number): number {
  const f = (m / 3) | 0;
  const p = m % 3;
  return f * 3 + (p === 0 ? 2 : p === 1 ? 1 : 0);
}

// Map a solution found on a rotated (and possibly inverted) variant back to
// moves on the original cube: invert first (if the variant was the inverse
// cube), then relabel faces through the rotation.
function mapSolution(moves: number[], rot: Rotation, isInv: boolean): number[] {
  let m = moves;
  if (isInv) m = moves.slice().reverse().map(invMove);
  const out = new Array(m.length);
  for (let i = 0; i < m.length; i++) {
    const f = (m[i] / 3) | 0;
    out[i] = rot.invFace[f] * 3 + (m[i] % 3);
  }
  return out;
}

// ---------------------------------------------------------------------------
// Search. A shared node budget object; each search temporarily caps it.
// Returns: 1 = found enough solutions / found a solution, 0 = exhausted,
// -1 = node budget hit.
// ---------------------------------------------------------------------------
interface Budget { used: number; limit: number; }

function dfs1(
  twist: number, flip: number, slice: number, depth: number, prevFace: number,
  path: number[], sols: number[][], maxSols: number, budget: Budget,
): number {
  if (++budget.used > budget.limit) return -1;
  if (depth === 0) {
    if (twist === 0 && flip === 0 && slice === 0) {
      sols.push(path.slice());
      return sols.length >= maxSols ? 1 : 0;
    }
    return 0;
  }
  const b = Math.max(
    SLICE_TWIST_PRUN[slice * 2187 + twist],
    SLICE_FLIP_PRUN[slice * 2048 + flip],
  );
  if (b > depth) return 0;
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (f === prevFace) continue;
    const nt = TWIST_MOVE[twist * 18 + m];
    const nf = FLIP_MOVE[flip * 18 + m];
    const ns = SLICE_MOVE[slice * 18 + m];
    path.push(m);
    const r = dfs1(nt, nf, ns, depth - 1, f, path, sols, maxSols, budget);
    path.pop();
    if (r !== 0) return r;
  }
  return 0;
}

interface P1Solution { moves: number[]; endCube: Cubie; }

function phase1Search(
  cube: Cubie, maxDepth: number, maxSols: number, nodeCap: number, budget: Budget,
): P1Solution[] {
  const twist = getTwist(cube.co);
  const flip = getFlip(cube.eo);
  const slice = getSlice(cube.ep);
  const bound = Math.max(
    SLICE_TWIST_PRUN[slice * 2187 + twist],
    SLICE_FLIP_PRUN[slice * 2048 + flip],
  );
  const savedLimit = budget.limit;
  budget.limit = Math.min(savedLimit, budget.used + nodeCap);
  const out: P1Solution[] = [];
  for (let depth = bound; depth <= maxDepth; depth++) {
    const sols: number[][] = [];
    dfs1(twist, flip, slice, depth, -1, [], sols, maxSols, budget);
    for (const moves of sols) out.push({ moves, endCube: applyMovesCubie(cube, moves) });
    if (out.length >= maxSols) break;
    if (budget.used >= budget.limit) break;
  }
  budget.limit = savedLimit;
  return out;
}

function phase2Bound(c: Cubie): number {
  const cp = getCP(c.cp);
  const ud = getUD(c.ep);
  const sp = getSlicePerm(c.ep);
  return Math.max(CPSP_PRUN[cp * 24 + sp], UDSP_PRUN[ud * 24 + sp]);
}

function dfs2(
  cp: number, ud: number, sp: number, depth: number, prevFace: number,
  path: number[], budget: Budget,
): number[] | null | -1 {
  if (++budget.used > budget.limit) return -1;
  if (depth === 0) {
    if (cp === 0 && ud === 0 && sp === 0) return path.slice();
    return null;
  }
  const b = Math.max(CPSP_PRUN[cp * 24 + sp], UDSP_PRUN[ud * 24 + sp]);
  if (b > depth) return null;
  for (let k = 0; k < 10; k++) {
    const m = P2_MOVES[k];
    const f = (m / 3) | 0;
    if (f === prevFace) continue;
    const ncp = CP_MOVE[cp * 10 + k];
    const nud = UD_MOVE[ud * 10 + k];
    const nsp = SLICEPERM_MOVE[sp * 10 + k];
    path.push(m);
    const r = dfs2(ncp, nud, nsp, depth - 1, f, path, budget);
    path.pop();
    if (r !== null) return r;
  }
  return null;
}

function phase2Search(
  endCube: Cubie, maxDepth: number, nodeCap: number, budget: Budget,
): number[] | null {
  const cp = getCP(endCube.cp);
  const ud = getUD(endCube.ep);
  const sp = getSlicePerm(endCube.ep);
  const bound = Math.max(CPSP_PRUN[cp * 24 + sp], UDSP_PRUN[ud * 24 + sp]);
  const savedLimit = budget.limit;
  budget.limit = Math.min(savedLimit, budget.used + nodeCap);
  let found: number[] | null = null;
  for (let depth = bound; depth <= maxDepth; depth++) {
    const r = dfs2(cp, ud, sp, depth, -1, [], budget);
    if (r === -1) break;
    if (r !== null) { found = r; break; }
    if (budget.used >= budget.limit) break;
  }
  budget.limit = savedLimit;
  return found;
}

// ---------------------------------------------------------------------------
// Solve one cube. Try variants (24 rotations x {original, inverse}) in order
// of phase-1 lower bound; keep the shortest solution that verifies.
// ---------------------------------------------------------------------------
function solveCube(facelet: string): string {
  const C = faceletToCubie(facelet);
  const Cinv = inverseCubie(C);
  interface Variant { cube: Cubie; rot: number; isInv: boolean; b1: number; }
  const variants: Variant[] = [];
  // Whole-cube rotations re-enabled (2026-12-06): the earlier mapping
  // failures were caused by the wrong B edge table (EP_B[5]), now fixed;
  // rotation mapping verifies on all 24 orientations.
  for (let r = 0; r < 24; r++) {
    const rot = ROTATIONS[r];
    const cr = rotateCubie(C, rot);
    const cri = rotateCubie(Cinv, rot);
    for (const pair of [[cr, false], [cri, true]] as [Cubie, boolean][]) {
      const cube = pair[0];
      const isInv = pair[1];
      const t = getTwist(cube.co);
      const f = getFlip(cube.eo);
      const s = getSlice(cube.ep);
      const b1 = Math.max(SLICE_TWIST_PRUN[s * 2187 + t], SLICE_FLIP_PRUN[s * 2048 + f]);
      variants.push({ cube, rot: r, isInv, b1 });
    }
  }
  variants.sort((a, b) => a.b1 - b.b1);
  const minB1 = variants[0].b1;
  const budget: Budget = { used: 0, limit: TOTAL_NODES_PER_CUBE };
  let best: number[] | null = null;
  let tried = 0;
  for (const v of variants) {
    if (v.b1 > minB1 + 1) break;
    if (tried >= MAX_VARIANTS_PER_CUBE) break;
    if (budget.used >= budget.limit) break;
    if (best && best.length <= EARLY_STOP_LEN) break;
    tried++;
    const p1sols = phase1Search(v.cube, P1_MAX_DEPTH, MAX_P1_SOLUTIONS, P1_NODE_CAP, budget);
    if (p1sols.length === 0) continue;
    const cands = p1sols
      .map((p1) => ({ p1, b2: phase2Bound(p1.endCube), total: p1.moves.length + phase2Bound(p1.endCube) }))
      .sort((a, b) => a.total - b.total);
    let p2tried = 0;
    for (const cand of cands) {
      if (p2tried >= MAX_P2_PER_VARIANT) break;
      if (budget.used >= budget.limit) break;
      const bestLen = best ? best.length : Infinity;
      if (cand.total >= bestLen) continue;
      const cap = best ? best.length - cand.p1.moves.length - 1 : P2_MAX_DEPTH;
      if (cap < cand.b2) continue;
      p2tried++;
      const p2 = phase2Search(cand.p1.endCube, cap, P2_NODE_CAP, budget);
      if (!p2) continue;
      const total = cand.p1.moves.concat(p2);
      const mapped = mapSolution(total, ROTATIONS[v.rot], v.isInv);
      if (!verifySolution(C, mapped)) continue;
      if (!best || mapped.length < best.length) best = mapped;
    }
  }
  if (!best) best = fallbackSolve(C);
  return best ? best.map((m) => MOVE_NAMES[m]).join(' ') : '';
}

// Last resort: generous budgets on the identity variant (no rotation, no
// inverse -- so no mapping that could go wrong). Two-phase search always
// finds a solution for a valid cube, so this is effectively guaranteed.
function fallbackSolve(C: Cubie): number[] | null {
  const budget: Budget = { used: 0, limit: 3000000 };
  const p1sols = phase1Search(C, 10, 1, 1000000, budget);
  if (p1sols.length === 0) return null;
  const p1 = p1sols[0];
  const p2 = phase2Search(p1.endCube, 18, 2000000, budget);
  if (!p2) return null;
  const total = p1.moves.concat(p2);
  return verifySolution(C, total) ? total : null;
}

// ---------------------------------------------------------------------------
// Main: read every /input/<id>/cube.txt, solve, write /output/<id>/solution.txt
// ---------------------------------------------------------------------------
function main(): void {
  const inputDir = process.env.MAKEFUN_INPUT_DIR || '/input';
  const outputDir = process.env.MAKEFUN_OUTPUT_DIR || '/output';
  buildMoveTables();
  buildPrunTables();
  ROTATIONS = buildRotations();
  let ids: string[] = [];
  try {
    ids = fs.readdirSync(inputDir).filter((d) => /^i\d+$/.test(d)).sort();
  } catch {
    ids = [];
  }
  if (ids.length === 0) {
    for (let i = 1; i <= 10; i++) ids.push('i' + String(i).padStart(3, '0'));
  }
  for (const id of ids) {
    const facelet = fs.readFileSync(path.join(inputDir, id, 'cube.txt'), 'utf8').trim();
    if (facelet.length !== 54) throw new Error(id + ': bad cube.txt length ' + facelet.length);
    const moves = solveCube(facelet);
    const outDir = path.join(outputDir, id);
    fs.mkdirSync(outDir, { recursive: true });
    fs.writeFileSync(path.join(outDir, 'solution.txt'), moves + (moves ? '\n' : ''));
    console.log(id + ': ' + (moves ? moves.split(' ').length : 0) + ' moves');
  }
}

main();
