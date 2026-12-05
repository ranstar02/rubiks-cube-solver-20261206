// main.ts — Rubik's Cube 3x3x3 solver (two-phase Kociemba, written from scratch).
//
// Reads $MAKEFUN_INPUT_DIR/<id>/cube.txt (54-letter Kociemba facelet strings,
// faces U,R,F,D,L,B) and writes $MAKEFUN_OUTPUT_DIR/<id>/solution.txt with a
// move string (U, U2, U', ...) that solves the cube, as short as the search
// budget allows. Node 22, no dependencies, deterministic: the search is cut
// off by a fixed node budget, never by the wall clock.
//
// Method: classic two-phase search.
//   Phase 1 drives the cube into the subgroup G1 (corners and edges oriented,
//   the four middle-slice edges in the middle slice) using coordinates
//   (corner twist, edge flip, slice-edge positions) with joint pruning tables.
//   Phase 2 solves inside G1 with the 10 G1 moves (U/D quarter turns and
//   R/L/F/B half turns) using (corner permutation, U/D edge permutation,
//   slice-edge permutation) coordinates with joint pruning tables.
//   All move tables and pruning tables are computed at startup by BFS from
//   the solved state, so the repository ships no lookup data. The driver
//   first finds a solution quickly, then spends the remaining node budget
//   trying shorter total lengths, keeping the best solution found.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube model
// Faces U,R,F,D,L,B. A move number m is face (m/3|0) x power (m%3):
// 0 = quarter turn clockwise, 1 = half turn, 2 = quarter turn counter-clockwise.
const FACES = 'URFDLB';
const MOVE_NAMES = ['U', 'U2', "U'", 'R', 'R2', "R'", 'F', 'F2', "F'", 'D', 'D2', "D'", 'L', 'L2', "L'", 'B', 'B2', "B'"];

// The six face turns as cubie permutations + orientation deltas.
// Corners URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB (0..7); edges
// UR,UF,UL,UB,DR,DF,DL,DB,FR,FL,BL,BR (0..11). A state (cp,co,ep,eo) times a
// turn M gives cp'[to] = cp[M.cp[to]], co'[to] = (co[M.cp[to]] + M.co[to]) % 3
// (and likewise for the edges, mod 2). These are the subject's definitions.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// The 18 moves composed into (permutation, orientation-delta) form, so that
// applying move m to a state is: cp'[to] = cp[CP18[m][to]],
// co'[to] = (co[CP18[m][to]] + CO18[m][to]) % 3 (edges likewise, mod 2).
const CP18 = [];
const CO18 = [];
const EP18 = [];
const EO18 = [];
for (let m = 0; m < 18; m++) {
  const face = (m / 3) | 0;
  const pow = m % 3;
  let cp = [0, 1, 2, 3, 4, 5, 6, 7];
  let co = [0, 0, 0, 0, 0, 0, 0, 0];
  let ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  let eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (let k = 0; k <= pow; k++) {
    const b = BASIC[face];
    const ncp = new Array(8);
    const nco = new Array(8);
    for (let to = 0; to < 8; to++) { ncp[to] = cp[b.cp[to]]; nco[to] = (co[b.cp[to]] + b.co[to]) % 3; }
    const nep = new Array(12);
    const neo = new Array(12);
    for (let to = 0; to < 12; to++) { nep[to] = ep[b.ep[to]]; neo[to] = (eo[b.ep[to]] + b.eo[to]) % 2; }
    cp = ncp; co = nco; ep = nep; eo = neo;
  }
  CP18.push(cp); CO18.push(co); EP18.push(ep); EO18.push(eo);
}

// Facelet tables of the Kociemba string (faces U,R,F,D,L,B, 9 facelets each).
const _f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [_f('U', 9), _f('R', 1), _f('F', 3)], [_f('U', 7), _f('F', 1), _f('L', 3)],
  [_f('U', 1), _f('L', 1), _f('B', 3)], [_f('U', 3), _f('B', 1), _f('R', 3)],
  [_f('D', 3), _f('F', 9), _f('R', 7)], [_f('D', 1), _f('L', 9), _f('F', 7)],
  [_f('D', 7), _f('B', 9), _f('L', 7)], [_f('D', 9), _f('R', 9), _f('B', 7)],
];
const EDGE_FACELET = [
  [_f('U', 6), _f('R', 2)], [_f('U', 8), _f('F', 2)], [_f('U', 4), _f('L', 2)], [_f('U', 2), _f('B', 2)],
  [_f('D', 6), _f('R', 8)], [_f('D', 2), _f('F', 8)], [_f('D', 4), _f('L', 8)], [_f('D', 8), _f('B', 8)],
  [_f('F', 6), _f('R', 4)], [_f('F', 4), _f('L', 6)], [_f('B', 6), _f('L', 4)], [_f('B', 4), _f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Parse a 54-letter facelet string into cubie form, or null if it names no cube.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// Apply move m to a cubie state in place (temp arrays reused by the caller).
function applyMove(state, m, tcp, tco, tep, teo) {
  const cp = CP18[m], co = CO18[m], ep = EP18[m], eo = EO18[m];
  for (let to = 0; to < 8; to++) { tcp[to] = state.cp[cp[to]]; tco[to] = (state.co[cp[to]] + co[to]) % 3; }
  for (let to = 0; to < 12; to++) { tep[to] = state.ep[ep[to]]; teo[to] = (state.eo[ep[to]] + eo[to]) % 2; }
  state.cp = tcp; state.co = tco; state.ep = tep; state.eo = teo;
}

function isSolved(state) {
  for (let i = 0; i < 8; i++) if (state.cp[i] !== i || state.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (state.ep[i] !== i || state.eo[i] !== 0) return false;
  return true;
}

// ------------------------------------------------------------ combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const POW3 = [1, 3, 9, 27, 81, 243, 729];
const POW2 = [1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048];
function Cnk(n, k) {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}

// Corner twist: co[0..6] as a base-3 number (co[7] follows from sum = 0 mod 3).
function twistOf(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t += co[i] * POW3[6 - i];
  return t;
}
function coFromTwist(t, co) {
  let r = t;
  let s = 0;
  for (let i = 0; i < 7; i++) {
    const p = POW3[6 - i];
    co[i] = ((r / p) | 0) % 3;
    r -= co[i] * p;
    s += co[i];
  }
  co[7] = (3 - (s % 3)) % 3;
}

// Edge flip: eo[0..10] as a base-2 number (eo[11] follows from sum = 0 mod 2).
function flipOf(eo) {
  let f = 0;
  for (let i = 0; i < 11; i++) f += eo[i] * POW2[10 - i];
  return f;
}
function eoFromFlip(f, eo) {
  let r = f;
  let s = 0;
  for (let i = 0; i < 11; i++) {
    const p = POW2[10 - i];
    eo[i] = ((r / p) | 0) % 2;
    r -= eo[i] * p;
    s += eo[i];
  }
  eo[11] = s % 2;
}

// Slice positions: which 4 of the 12 edge slots hold a middle-slice edge
// (ep value 8..11), ranked by the combinadic. Solved = positions 8,9,10,11.
const GOAL_SP = 494; // C(8,1)+C(9,2)+C(10,3)+C(11,4)
function slicePosOf(ep) {
  const p = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  return Cnk(p[0], 1) + Cnk(p[1], 2) + Cnk(p[2], 3) + Cnk(p[3], 4);
}
function slicePosUnrank(s, pos) {
  let r = s;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (Cnk(p + 1, k) <= r) p++;
    pos[k - 1] = p;
    r -= Cnk(p, k);
  }
}

// Factorial (Lehmer) rank of a permutation of 0..n-1, and its inverse.
function permRank(a, n) {
  let r = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++;
    r += c * FACT[n - 1 - i];
  }
  return r;
}
function permUnrank(r, n, a) {
  const used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    let idx = (r / f) | 0;
    r -= idx * f;
    let v = -1;
    for (let k = 0; k < n; k++) {
      if (!used[k]) {
        if (idx === 0) { v = k; break; }
        idx--;
      }
    }
    used[v] = true;
    a[i] = v;
  }
}
const cpRank = (cp) => permRank(cp, 8);
const ep8Rank = (ep) => permRank(ep, 8); // ep[0..7], values 0..7 (G1 states)
const slicePermRank = (ep) => { // ep[8..11] minus 8, values 0..3
  const a = [ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8];
  return permRank(a, 4);
};

// ------------------------------------------------------------- move tables
// Phase 1 (18 moves): twist (2187), flip (2048), slice positions (495).
// Phase 2 (10 G1 moves): corner perm (40320), U/D edge perm (40320),
// slice-edge perm (24). The G1 moves are U,U2,U',D,D2,D',R2,L2,F2,B2.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // as 0..17 move numbers
const P2_FACE = [0, 0, 0, 3, 3, 3, 1, 4, 2, 5];
// OPP[f] = the face opposite f (U<->D, R<->L, F<->B).
const OPP = [3, 4, 5, 0, 1, 2];

let TW_MOVE;
let FL_MOVE;
let SP_MOVE;
let CP_MOVE;
let EP_MOVE;
let SP2_MOVE;

function buildMoveTables() {
  const co = new Array(8);
  const eo = new Array(12);
  const nco = new Array(8);
  const neo = new Array(12);
  const cp = new Array(8);
  const ncp = new Array(8);
  const ep = new Array(12);
  const nep = new Array(12);
  const pos = new Array(4);
  const inSlice = new Array(12);

  TW_MOVE = new Uint16Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    coFromTwist(t, co);
    for (let m = 0; m < 18; m++) {
      for (let to = 0; to < 8; to++) nco[to] = (co[CP18[m][to]] + CO18[m][to]) % 3;
      TW_MOVE[t * 18 + m] = twistOf(nco);
    }
  }
  FL_MOVE = new Uint16Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    eoFromFlip(f, eo);
    for (let m = 0; m < 18; m++) {
      for (let to = 0; to < 12; to++) neo[to] = (eo[EP18[m][to]] + EO18[m][to]) % 2;
      FL_MOVE[f * 18 + m] = flipOf(neo);
    }
  }
  SP_MOVE = new Uint16Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    slicePosUnrank(s, pos);
    for (let i = 0; i < 12; i++) inSlice[i] = false;
    for (let k = 0; k < 4; k++) inSlice[pos[k]] = true;
    for (let m = 0; m < 18; m++) {
      // After the move, slot `to` holds a slice edge iff the edge it came
      // from (slot EP18[m][to]) was a slice slot.
      const q = [];
      for (let to = 0; to < 12; to++) if (inSlice[EP18[m][to]]) q.push(to);
      SP_MOVE[s * 18 + m] = Cnk(q[0], 1) + Cnk(q[1], 2) + Cnk(q[2], 3) + Cnk(q[3], 4);
    }
  }
  CP_MOVE = new Uint16Array(40320 * 10);
  for (let c = 0; c < 40320; c++) {
    permUnrank(c, 8, cp);
    for (let m2 = 0; m2 < 10; m2++) {
      const mv = P2_MOVES[m2];
      for (let to = 0; to < 8; to++) ncp[to] = cp[CP18[mv][to]];
      CP_MOVE[c * 10 + m2] = cpRank(ncp);
    }
  }
  EP_MOVE = new Uint16Array(40320 * 10);
  for (let e = 0; e < 40320; e++) {
    permUnrank(e, 8, ep);
    for (let m2 = 0; m2 < 10; m2++) {
      const mv = P2_MOVES[m2];
      for (let to = 0; to < 8; to++) nep[to] = ep[EP18[mv][to]];
      EP_MOVE[e * 10 + m2] = ep8Rank(nep);
    }
  }
  SP2_MOVE = new Uint16Array(24 * 10);
  for (let s = 0; s < 24; s++) {
    permUnrank(s, 4, ep); // ep[0..3] holds a permutation of 0..3
    for (let m2 = 0; m2 < 10; m2++) {
      const mv = P2_MOVES[m2];
      for (let to = 0; to < 4; to++) nep[to] = ep[EP18[mv][to + 8] - 8];
      SP2_MOVE[s * 10 + m2] = permRank(nep, 4);
    }
  }
}

// ---------------------------------------------------------- pruning tables
// BFS from the goal over a pair of coordinates. The move set is closed under
// inversion, so distance from the goal equals distance to the goal. Each
// table entry is a lower bound on the moves still needed to satisfy both
// coordinates at once; taking the max of several such bounds stays a valid
// lower bound. Any coordinate pair the BFS never reaches (there should be
// none) is left at 0, which is still admissible.
let SP_FLIP; // [slicePos][flip]   495 x 2048
let SP_TWIST; // [slicePos][twist] 495 x 2187
let TW_FLIP; // [flip][twist]     2048 x 2187
let CP_SLICE; // [cornerPerm][slicePerm] 40320 x 24
let EP_SLICE; // [udEdgePerm][slicePerm] 40320 x 24

function bfs2(sizeA, sizeB, moveA, moveB, nMoves, goalA, goalB) {
  const N = sizeA * sizeB;
  const table = new Uint8Array(N);
  table.fill(255);
  const queue = new Int32Array(N);
  let qh = 0;
  let qt = 0;
  const start = goalA * sizeB + goalB;
  table[start] = 0;
  queue[qt++] = start;
  let depth = 0;
  while (qh < qt) {
    const end = qt;
    depth++;
    for (; qh < end; qh++) {
      const s = queue[qh];
      const a = (s / sizeB) | 0;
      const b = s - a * sizeB;
      const ra = a * nMoves;
      const rb = b * nMoves;
      for (let m = 0; m < nMoves; m++) {
        const ns = moveA[ra + m] * sizeB + moveB[rb + m];
        if (table[ns] === 255) { table[ns] = depth; queue[qt++] = ns; }
      }
    }
    if (depth > 30) break; // safety; the real maxima are far below this
  }
  for (let i = 0; i < N; i++) if (table[i] === 255) table[i] = 0;
  return table;
}

function buildPruningTables() {
  SP_FLIP = bfs2(495, 2048, SP_MOVE, FL_MOVE, 18, GOAL_SP, 0);
  SP_TWIST = bfs2(495, 2187, SP_MOVE, TW_MOVE, 18, GOAL_SP, 0);
  TW_FLIP = bfs2(2048, 2187, FL_MOVE, TW_MOVE, 18, 0, 0);
  CP_SLICE = bfs2(40320, 24, CP_MOVE, SP2_MOVE, 10, 0, 0);
  EP_SLICE = bfs2(40320, 24, EP_MOVE, SP2_MOVE, 10, 0, 0);
}

// ------------------------------------------------------------------ search
// Search state (per cube): the start cubie state and its phase-1 coordinates.
let S0 = null;
let TW0 = 0;
let FL0 = 0;
let SP0 = 0;
let P1BOUND = 0;

// Node budget accounting (deterministic: counts, never the clock).
let nodes = 0;
let nodeLimit = 0;
let aborted = false;
const DEBUG = !!process.env.SOLVER_DEBUG;
function dbg(...a) { if (DEBUG) console.error('[dbg]', ...a); }

// Current search: total-length target, phase-1 sequence, phase-2 sequence.
let targetTotal = 0;
let curD1 = 0;
let curP2Limit = 0;
const seq1 = new Array(28);
const seq2 = new Array(28);
let foundMoves = null;

// Temp cubie arrays for replaying a phase-1 sequence.
const _tA = [new Array(8), new Array(8), new Array(12), new Array(12)];
const _tB = [new Array(8), new Array(8), new Array(12), new Array(12)];

// Phase 2: depth-limited DFS inside G1. Coordinates (cp, ep, sp) fully
// determine the cube once in G1. Returns true when a solution is found.
function dfs2(depth, maxDepth, cp, ep, sp, prevFace) {
  if (++nodes > nodeLimit) { aborted = true; return false; }
  if (cp === 0 && ep === 0 && sp === 0) {
    foundMoves = [];
    for (let i = 0; i < curD1; i++) foundMoves.push(seq1[i]);
    for (let i = 0; i < depth; i++) foundMoves.push(P2_MOVES[seq2[i]]);
    return true;
  }
  const rem = maxDepth - depth;
  if (rem === 0) return false;
  let b = CP_SLICE[cp * 24 + sp];
  const b2 = EP_SLICE[ep * 24 + sp];
  if (b2 > b) b = b2;
  if (b > rem) return false;
  const baseCp = cp * 10;
  const baseEp = ep * 10;
  const baseSp = sp * 10;
  for (let m2 = 0; m2 < 10; m2++) {
    const f = P2_FACE[m2];
    if (f === prevFace) continue;
    // Opposite faces commute: only allow them in increasing face order,
    // so each state is reached once (U before D, R before L, F before B).
    if (prevFace >= 0 && OPP[f] === prevFace && prevFace > f) continue;
    seq2[depth] = m2;
    if (dfs2(depth + 1, maxDepth, CP_MOVE[baseCp + m2], EP_MOVE[baseEp + m2], SP2_MOVE[baseSp + m2], f)) return true;
    if (aborted) return false;
  }
  return false;
}

// Try to finish from the G1 state reached by seq1[0..d1): replay the
// sequence on the start cube, read off the phase-2 coordinates, search.
function tryPhase2(d1) {
  const st = { cp: S0.cp.slice(), co: S0.co.slice(), ep: S0.ep.slice(), eo: S0.eo.slice() };
  for (let i = 0; i < d1; i++) {
    const t = i % 2 === 0 ? _tA : _tB;
    applyMove(st, seq1[i], t[0], t[1], t[2], t[3]);
  }
  curD1 = d1;
  return dfs2(0, curP2Limit, cpRank(st.cp), ep8Rank(st.ep), slicePermRank(st.ep), -1);
}

// Phase-1 depth limit: no shortest path into G1 is longer than this, and
// phase-1 prefixes longer than it never pay off against a phase-2 suffix.
const D1MAX = 12;

// Phase 1: depth-limited DFS to the subgroup G1, to an exact depth d1.
// A state already in G1 is never extended further: every solution has a
// representative whose phase-1 prefix first enters G1 at its end, and that
// prefix is enumerated here. At each such state the phase-2 search runs.
function dfs1(depth, d1, tw, fl, sp, prevFace) {
  if (++nodes > nodeLimit) { aborted = true; return false; }
  const rem = d1 - depth;
  let b = SP_FLIP[sp * 2048 + fl];
  const b2 = SP_TWIST[sp * 2187 + tw];
  if (b2 > b) b = b2;
  const b3 = TW_FLIP[fl * 2187 + tw];
  if (b3 > b) b = b3;
  if (b > rem) return false;
  if (tw === 0 && fl === 0 && sp === GOAL_SP) {
    if (depth === d1) return tryPhase2(depth);
    return false; // reached G1 early; handled at a smaller phase-1 depth
  }
  if (rem === 0) return false;
  const baseTw = tw * 18;
  const baseFl = fl * 18;
  const baseSp = sp * 18;
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (f === prevFace) continue;
    if (prevFace >= 0 && OPP[f] === prevFace && prevFace > f) continue;
    seq1[depth] = m;
    if (dfs1(depth + 1, d1, TW_MOVE[baseTw + m], FL_MOVE[baseFl + m], SP_MOVE[baseSp + m], f)) return true;
    if (aborted) return false;
  }
  return false;
}

// Search for a solution of total length <= target, spending at most `cap`
// nodes. Returns the move list, or null. Sets `aborted` when the cap ran
// out (null then means "unknown", not "no solution"); when it returns null
// with aborted false, no solution of that length exists (within the
// phase-1 depth limit).
function searchTotal(target, cap) {
  targetTotal = target;
  nodeLimit = nodes + cap;
  aborted = false;
  foundMoves = null;
  const d1hi = Math.min(D1MAX, target - 4);
  const n0 = nodes;
  for (let d1 = P1BOUND; d1 <= d1hi; d1++) {
    curP2Limit = target - d1;
    const nd0 = nodes;
    if (dfs1(0, d1, TW0, FL0, SP0, -1)) { dbg('target', target, 'FOUND len', foundMoves.length, 'at d1', d1, 'nodes', nodes - n0); return foundMoves; }
    if (aborted) { dbg('target', target, 'ABORTED at d1', d1, 'nodes', nodes - n0); return null; }
    dbg('target', target, 'd1', d1, 'done nodes', nodes - nd0);
  }
  dbg('target', target, 'EXHAUSTED nodes', nodes - n0);
  return null;
}

// Point the search at one cube (its start state and phase-1 coordinates).
function setupCube(state) {
  S0 = state;
  TW0 = twistOf(state.co);
  FL0 = flipOf(state.eo);
  SP0 = slicePosOf(state.ep);
  let b = SP_FLIP[SP0 * 2048 + FL0];
  const b2 = SP_TWIST[SP0 * 2187 + TW0];
  if (b2 > b) b = b2;
  const b3 = TW_FLIP[FL0 * 2187 + TW0];
  if (b3 > b) b = b3;
  P1BOUND = b;
}

// Solve one cube within a node budget. First find any solution quickly,
// then spend what is left trying shorter total lengths, keeping the best.
function solveCube(state, budget) {
  setupCube(state);
  const endNodes = nodes + budget;
  const cubeNodes0 = nodes;
  let best = null;
  // Quick find: a generous total length first, then tighter ones.
  let sol = searchTotal(20, Math.min(300000, budget));
  if (sol) best = sol;
  if (!best && nodes < endNodes) {
    sol = searchTotal(22, Math.min(1500000, endNodes - nodes));
    if (sol) best = sol;
  }
  if (!best && nodes < endNodes) {
    sol = searchTotal(24, endNodes - nodes);
    if (sol) best = sol;
  }
  if (!best) { dbg('cube: NO SOLUTION nodes', nodes - cubeNodes0); return null; }
  dbg('cube: quick best', best.length, 'nodes', nodes - cubeNodes0);
  // Improve: try shorter and shorter totals while budget remains.
  while (nodes < endNodes) {
    const target = best.length - 1;
    if (target < P1BOUND) break;
    const cap = Math.min(8000000, endNodes - nodes);
    if (cap <= 0) break;
    const s2 = searchTotal(target, cap);
    if (s2) { best = s2; dbg('cube: improved to', best.length, 'nodes', nodes - cubeNodes0); continue; }
    break; // aborted (out of budget) or exhausted (no shorter solution)
  }
  dbg('cube: final', best.length, 'nodes', nodes - cubeNodes0);
  return best;
}

// Verify a move list really solves the start cube (own cubie model).
function verifySolution(state, moves) {
  const st = { cp: state.cp.slice(), co: state.co.slice(), ep: state.ep.slice(), eo: state.eo.slice() };
  for (let i = 0; i < moves.length; i++) {
    const t = i % 2 === 0 ? _tA : _tB;
    applyMove(st, moves[i], t[0], t[1], t[2], t[3]);
  }
  return isSolved(st);
}

// --------------------------------------------------------------------- main
// Total node budget for the whole set (10 cubes). Startup (tables) is a
// fixed cost on top; the search is bounded by this count, so the run is
// deterministic and its wall time stays far inside the 60 s budget.
const TOTAL_NODE_BUDGET = 100000000;

function main() {
  buildMoveTables();
  buildPruningTables();

  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const ids = readdirSync(I).sort();
  let cubesLeft = ids.length;
  for (const id of ids) {
    let text = '';
    try {
      const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
      const state = fromFacelets(facelets);
      if (state !== null) {
        const budget = Math.max(100000, Math.floor((TOTAL_NODE_BUDGET - nodes) / cubesLeft));
        const moves = solveCube(state, budget);
        if (moves !== null && verifySolution(state, moves)) {
          text = moves.map((m) => MOVE_NAMES[m]).join(' ');
        }
      }
    } catch (e) {
      text = '';
    }
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), text === '' ? '\n' : text + '\n');
    cubesLeft--;
  }
}

// Test hooks (no effect on the graded run: `node main.ts` just runs main()).
export { buildMoveTables, buildPruningTables, setupCube, searchTotal, solveCube, fromFacelets, verifySolution };
export function getTables() {
  return { TW_MOVE, FL_MOVE, SP_MOVE, CP_MOVE, EP_MOVE, SP2_MOVE, SP_FLIP, SP_TWIST, TW_FLIP, CP_SLICE, EP_SLICE };
}
export function getCoords() {
  return { twistOf, flipOf, slicePosOf, cpRank, ep8Rank, slicePermRank, coFromTwist, eoFromFlip, slicePosUnrank, permUnrank, GOAL_SP };
}
export function getNodes() { return nodes; }
export function getAborted() { return aborted; }
export function getP1Bound() { return P1BOUND; }

main();
