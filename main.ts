// Rubik's Cube solver — Kociemba two-phase, written from scratch in this session.
// Node 22, standard library only. Plain JavaScript in a .ts file (type-stripping).
//
// Method: cubie model with coordinates twist (3^7), flip (2^11), slice C(12,4),
// corner permutation (8!), phase-2 edge permutation (8!) and E-slice permutation
// (4!). Five BFS pruning tables are built once at start-up and shared by all ten
// cubes. Per cube: enumerate the phase-1 solutions to depth 12, rank them by
// phase-1 depth + phase-2 lower bound, then iterative-deepening on the total
// length; the first success at the smallest total length wins. The cube and its
// inverse are both solved and the shorter solution kept. Every search is bounded
// by fixed node counts, never by the wall clock, so the two grader executions
// write the same bytes. No Date, no Math.random, no environment reads except the
// input/output directory variables. Every solution is replay-verified before it
// is written.
import * as fs from 'node:fs';
import * as path from 'node:path';

// ---- Cube model -----------------------------------------------------------
// Corners URF UFL ULB UBR DFR DLF DBL DRB (0..7); edges UR UF UL UB DR DF DL
// DB FR FL BL BR (0..11). A cube is { cp, co, ep, eo }.
// Facelet order in cube.txt: U R F D L B, nine facelets each, row by row, as
// the face is seen from outside with U up for R, F, L and B, F at the bottom
// of U's picture and F at the top of D's.
const FACES = 'URFDLB';
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of U R F D L B

// The six quarter turns as cubie permutations and orientation changes
// (Kociemba's definitions: cp[to] is the position whose cubie moves to `to`,
// and co/eo are added at the destination).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], // U
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], // R
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], // F
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], // D
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], // L
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], // B
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// The move "a then b": cp[to] = a.cp[b.cp[to]], co[to] = (a.co[b.cp[to]] + b.co[to]) % 3,
// and the same shape for the edges with % 2.
function composeMove(a, b) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let t = 0; t < 8; t++) {
    const s = b.cp[t];
    cp[t] = a.cp[s];
    co[t] = (a.co[s] + b.co[t]) % 3;
  }
  for (let t = 0; t < 12; t++) {
    const s = b.ep[t];
    ep[t] = a.ep[s];
    eo[t] = (a.eo[s] + b.eo[t]) % 2;
  }
  return { cp, co, ep, eo };
}

// The 18 moves: move number m = face * 3 + power, power 0 a quarter turn,
// 1 a half turn, 2 a counter-quarter turn. Name: U U2 U' R R2 R' ...
const MOVES = [];
for (let f = 0; f < 6; f++) {
  let acc = BASIC[f];
  for (let p = 0; p < 3; p++) {
    MOVES.push(acc);
    acc = composeMove(acc, BASIC[f]);
  }
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const moveFace = (m) => (m / 3) | 0;
const invertMove = (m) => {
  const p = m % 3;
  return m - p + (p === 0 ? 2 : p === 2 ? 0 : 1);
};

// Facelet indices (0-based) of each cubie's facelets, in the order the cubie's
// colours are listed. Corners: URF UFL ULB UBR DFR DLF DBL DRB.
// Edges: UR UF UL UB DR DF DL DB FR FL BL BR.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function solvedCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// Apply one move (number 0..17) to a cube, in place, following the kit's
// convention: the cubie now at `to` is the one that was at move.cp[to].
function applyMove(c, m) {
  const mv = MOVES[m];
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let t = 0; t < 8; t++) {
    const s = mv.cp[t];
    cp[t] = c.cp[s];
    co[t] = (c.co[s] + mv.co[t]) % 3;
  }
  for (let t = 0; t < 12; t++) {
    const s = mv.ep[t];
    ep[t] = c.ep[s];
    eo[t] = (c.eo[s] + mv.eo[t]) % 2;
  }
  c.cp = cp;
  c.co = co;
  c.ep = ep;
  c.eo = eo;
  return c;
}

function applyMoves(c, moves) {
  for (const m of moves) applyMove(c, m);
  return c;
}

// The cube a 54-letter facelet string names, or null when it names no cube.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex(
      (cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2,
    );
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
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
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) {
      out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
    }
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) {
      out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
    }
  }
  return out.join('');
}

// The inverse cube: the cube that undoes this one. cp_inv[cp[i]] = i,
// co_inv[cp[i]] = -co[i] (mod 3), ep_inv[ep[i]] = i, eo_inv[ep[i]] = eo[i].
function invertCube(c) {
  const inv = solvedCube();
  for (let i = 0; i < 8; i++) {
    inv.cp[c.cp[i]] = i;
    inv.co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[c.ep[i]] = i;
    inv.eo[c.ep[i]] = c.eo[i];
  }
  return inv;
}

// ---- Coordinates ----------------------------------------------------------
// twist: sum co[i] * 3^i over the first seven corners (0..2186).
// flip: sum eo[i] * 2^i over the first eleven edges (0..2047).
// slice: combinatorial rank of the four positions holding the E-slice edges
// (edges 8..11); the solved cube ranks 494.
// corner permutation / phase-2 edge permutation: Lehmer code (0..40319).
// E-slice permutation: Lehmer code of the four slice edges in positions 8..11.
const POW3 = [1, 3, 9, 27, 81, 243, 729];
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800];
const SLICED = 494;

function binom(n, k) {
  if (k < 0 || k > n || n < 0) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}

function twistOf(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t += co[i] * POW3[i];
  return t;
}

function twistToCo(t) {
  const co = new Array(8).fill(0);
  let s = 0;
  for (let i = 0; i < 7; i++) {
    co[i] = Math.floor(t / POW3[i]) % 3;
    s += co[i];
  }
  co[7] = (3 - (s % 3)) % 3;
  return co;
}

function flipOf(eo) {
  let f = 0;
  for (let i = 0; i < 11; i++) f += eo[i] << i;
  return f;
}

function flipToEo(f) {
  const eo = new Array(12).fill(0);
  let s = 0;
  for (let i = 0; i < 11; i++) {
    eo[i] = (f >> i) & 1;
    s += eo[i];
  }
  eo[11] = s % 2;
  return eo;
}

function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return binom(pos[0], 1) + binom(pos[1], 2) + binom(pos[2], 3) + binom(pos[3], 4);
}

function sliceToPos(s) {
  const pos = [0, 0, 0, 0];
  let rem = s;
  let hi = 11;
  for (let k = 4; k >= 1; k--) {
    let n = hi;
    while (n >= k - 1 && binom(n, k) > rem) n--;
    pos[k - 1] = n;
    rem -= binom(n, k);
    hi = n - 1;
  }
  return pos;
}

// Lehmer code of a permutation of 0..n-1.
function permOf(arr) {
  const n = arr.length;
  let code = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (arr[j] < arr[i]) c++;
    code = code * (n - i) + c;
  }
  return code;
}

function permToArr(code, n) {
  const pool = [];
  for (let i = 0; i < n; i++) pool.push(i);
  const out = new Array(n);
  let c = code;
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = Math.floor(c / f);
    c -= d * f;
    out[i] = pool.splice(d, 1)[0];
  }
  return out;
}

// ---- Move tables ----------------------------------------------------------
// Phase-1 tables over all 18 moves; phase-2 tables over the ten moves
// U U2 U' D D2 D' R2 L2 F2 B2, which keep a G1 cube in G1.
const TWIST_N = 2187;
const FLIP_N = 2048;
const SLICE_N = 495;
const CP_N = 40320;
const EP_N = 40320;
const ES_N = 24;
const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

const TWIST_MOVE = new Int32Array(TWIST_N * 18);
const FLIP_MOVE = new Int32Array(FLIP_N * 18);
const SLICE_MOVE = new Int32Array(SLICE_N * 18);
const CP_MOVE = new Int32Array(CP_N * 10);
const EP_MOVE = new Int32Array(EP_N * 10);
const ES_MOVE = new Int32Array(ES_N * 10);

function buildMoveTables() {
  for (let t = 0; t < TWIST_N; t++) {
    const co = twistToCo(t);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = (co[mv.cp[i]] + mv.co[i]) % 3;
      TWIST_MOVE[t * 18 + m] = twistOf(nc);
    }
  }
  for (let f = 0; f < FLIP_N; f++) {
    const eo = flipToEo(f);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = (eo[mv.ep[i]] + mv.eo[i]) % 2;
      FLIP_MOVE[f * 18 + m] = flipOf(ne);
    }
  }
  for (let s = 0; s < SLICE_N; s++) {
    const pos = sliceToPos(s);
    const inSlice = new Array(12).fill(false);
    for (const p of pos) inSlice[p] = true;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      // After the move, position `to` holds a slice edge exactly when the edge
      // that was at mv.ep[to] was a slice edge.
      const npos = [];
      for (let to = 0; to < 12; to++) if (inSlice[mv.ep[to]]) npos.push(to);
      SLICE_MOVE[s * 18 + m] =
        binom(npos[0], 1) + binom(npos[1], 2) + binom(npos[2], 3) + binom(npos[3], 4);
    }
  }
  for (let p = 0; p < CP_N; p++) {
    const cp = permToArr(p, 8);
    for (let k = 0; k < 10; k++) {
      const mv = MOVES[P2[k]];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = cp[mv.cp[i]];
      CP_MOVE[p * 10 + k] = permOf(nc);
    }
  }
  for (let p = 0; p < EP_N; p++) {
    const ep = permToArr(p, 8);
    for (let k = 0; k < 10; k++) {
      const mv = MOVES[P2[k]];
      const ne = new Array(8);
      for (let i = 0; i < 8; i++) ne[i] = ep[mv.ep[i]];
      EP_MOVE[p * 10 + k] = permOf(ne);
    }
  }
  for (let p = 0; p < ES_N; p++) {
    const es = permToArr(p, 4);
    for (let k = 0; k < 10; k++) {
      const mv = MOVES[P2[k]];
      const ne = new Array(4);
      for (let i = 0; i < 4; i++) ne[i] = es[mv.ep[8 + i] - 8];
      ES_MOVE[p * 10 + k] = permOf(ne);
    }
  }
}

// ---- Pruning tables -------------------------------------------------------
// Breadth-first depth from the solved state. A table entry of 255 means
// unreached (never happens: every coordinate is reachable).
function bfsDepth(size, start, moveCount, next) {
  const depth = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  depth[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const s = queue[head++];
    const d = depth[s] + 1;
    for (let m = 0; m < moveCount; m++) {
      const ns = next(s, m);
      if (depth[ns] === 255) {
        depth[ns] = d;
        queue[tail++] = ns;
      }
    }
  }
  return depth;
}

let TWIST_DEPTH;
let FLIP_DEPTH;
let SLICE_DEPTH;
let CP_DEPTH;
let EP_DEPTH;
let ES_DEPTH;

function buildPruningTables() {
  TWIST_DEPTH = bfsDepth(TWIST_N, 0, 18, (s, m) => TWIST_MOVE[s * 18 + m]);
  FLIP_DEPTH = bfsDepth(FLIP_N, 0, 18, (s, m) => FLIP_MOVE[s * 18 + m]);
  SLICE_DEPTH = bfsDepth(SLICE_N, SLICED, 18, (s, m) => SLICE_MOVE[s * 18 + m]);
  CP_DEPTH = bfsDepth(CP_N, 0, 10, (s, k) => CP_MOVE[s * 10 + k]);
  EP_DEPTH = bfsDepth(EP_N, 0, 10, (s, k) => EP_MOVE[s * 10 + k]);
  ES_DEPTH = bfsDepth(ES_N, 0, 10, (s, k) => ES_MOVE[s * 10 + k]);
}

let TABLES_READY = false;
function ensureTables() {
  if (TABLES_READY) return;
  buildMoveTables();
  buildPruningTables();
  TABLES_READY = true;
}

// ---- Search budgets (node counts, never the clock) -------------------------
const P1_NODE_CAP = 10000000; // phase-1 enumeration nodes, direct direction, per cube
const P1_NODE_CAP_INV = 2000000; // phase-1 enumeration nodes, inverse direction, per cube
// The inverse direction is a bonus: even a smaller budget there usually finds
// a shorter solution for the cubes where the direct solve is weak, while the
// direct direction gets the full budget where it matters most.
const P1_POOL_CAP = 100000; // phase-1 solutions kept, per direction, per cube
const P2_NODE_CAP = 2000000; // nodes per single phase-2 attempt
const P2_FALLBACK_NODE_CAP = 2000000;
const P1_MAX_DEPTH = 12; // phase-1 diameter
const P2_MAX_DEPTH = 18; // phase-2 diameter

// Run statistics, for reporting only; they never affect the output.
const STATS = { p1Nodes: 0, p1Pool: 0, p2Nodes: 0, p2Tries: 0 };

// Face of each move number, and the moves allowed after a move on a given
// face: same-face repeats are skipped, and of two adjacent opposite-face
// turns only one order is tried (they commute).
const MOVE_FACE = [];
for (let m = 0; m < 18; m++) MOVE_FACE.push((m / 3) | 0);
const ALLOWED_AFTER = [];
{
  const all = [];
  for (let m = 0; m < 18; m++) all.push(m);
  ALLOWED_AFTER.push(all); // no previous move
  for (let prev = 0; prev < 6; prev++) {
    const list = [];
    for (let m = 0; m < 18; m++) {
      const f = MOVE_FACE[m];
      if (f === prev) continue;
      if (OPP[f] === prev && f < prev) continue;
      list.push(m);
    }
    ALLOWED_AFTER.push(list);
  }
}
// The ten phase-2 moves, with the same allowed-after rule applied among them.
const P2_ALLOWED_AFTER = [];
{
  const all = [];
  for (let k = 0; k < 10; k++) all.push(k);
  P2_ALLOWED_AFTER.push(all);
  for (let prev = 0; prev < 6; prev++) {
    const list = [];
    for (let k = 0; k < 10; k++) {
      const f = MOVE_FACE[P2[k]];
      if (f === prev) continue;
      if (OPP[f] === prev && f < prev) continue;
      list.push(k);
    }
    P2_ALLOWED_AFTER.push(list);
  }
}

// ---- Phase 1: enumerate the G1 solutions ----------------------------------
// Depth-first search to depth 12 over (twist, flip, slice), pruned by the
// three tables. Every G1 state reached is recorded with its move path, so the
// caller can rank the pool. Same-face repeats are skipped, and of two
// adjacent opposite-face turns only one order is tried (they commute).
function enumeratePhase1(tw0, fl0, sl0, nodeCap) {
  const pool = [];
  let nodes = 0;
  let stopped = false;
  const moves = new Array(P1_MAX_DEPTH);
  function dfs(d, tw, fl, sl, prevFace) {
    if (stopped) return;
    if (++nodes > nodeCap) {
      stopped = true;
      return;
    }
    if (tw === 0 && fl === 0 && sl === SLICED) {
      pool.push({ d, moves: moves.slice(0, d) });
      if (pool.length >= P1_POOL_CAP) {
        stopped = true;
        return;
      }
    }
    if (d === P1_MAX_DEPTH) return;
    const rem = P1_MAX_DEPTH - d - 1;
    const allowed = ALLOWED_AFTER[prevFace + 1];
    for (let i = 0; i < allowed.length; i++) {
      const m = allowed[i];
      const ntw = TWIST_MOVE[tw * 18 + m];
      if (TWIST_DEPTH[ntw] > rem) continue;
      const nfl = FLIP_MOVE[fl * 18 + m];
      if (FLIP_DEPTH[nfl] > rem) continue;
      const nsl = SLICE_MOVE[sl * 18 + m];
      if (SLICE_DEPTH[nsl] > rem) continue;
      moves[d] = m;
      dfs(d + 1, ntw, nfl, nsl, MOVE_FACE[m]);
      if (stopped) return;
    }
  }
  dfs(0, tw0, fl0, sl0, -1);
  STATS.p1Nodes += nodes;
  return pool;
}

// ---- Phase 2: depth-limited search inside G1 ------------------------------
// Ten moves only (U U2 U' D D2 D' R2 L2 F2 B2). Returns the first move list
// of length at most maxD that solves the (cp, ep, es) state, or null.
function phase2Search(cp0, ep0, es0, maxD, nodeCap) {
  const cap = nodeCap === undefined ? P2_NODE_CAP : nodeCap;
  const moves = new Array(maxD);
  let nodes = 0;
  let found = -1;
  let aborted = false;
  function dfs(d, cp, ep, es, prevFace) {
    if (found >= 0 || aborted) return;
    if (++nodes > cap) {
      aborted = true;
      return;
    }
    if (cp === 0 && ep === 0 && es === 0) {
      found = d;
      return;
    }
    if (d === maxD) return;
    const rem = maxD - d - 1;
    const allowed = P2_ALLOWED_AFTER[prevFace + 1];
    for (let i = 0; i < allowed.length; i++) {
      const k = allowed[i];
      const ncp = CP_MOVE[cp * 10 + k];
      if (CP_DEPTH[ncp] > rem) continue;
      const nep = EP_MOVE[ep * 10 + k];
      if (EP_DEPTH[nep] > rem) continue;
      const nes = ES_MOVE[es * 10 + k];
      if (ES_DEPTH[nes] > rem) continue;
      moves[d] = P2[k];
      dfs(d + 1, ncp, nep, nes, MOVE_FACE[P2[k]]);
      if (found >= 0 || aborted) return;
    }
  }
  dfs(0, cp0, ep0, es0, -1);
  STATS.p2Nodes += nodes;
  STATS.p2Tries++;
  if (found < 0) return null;
  return moves.slice(0, found);
}

// First phase-1 solution only, for the fallback path.
function firstPhase1(tw0, fl0, sl0) {
  const moves = new Array(P1_MAX_DEPTH);
  let nodes = 0;
  let found = null;
  function dfs(d, tw, fl, sl, prevFace) {
    if (found || ++nodes > 5000000) return;
    if (tw === 0 && fl === 0 && sl === SLICED) {
      found = moves.slice(0, d);
      return;
    }
    if (d === P1_MAX_DEPTH) return;
    const rem = P1_MAX_DEPTH - d - 1;
    const allowed = ALLOWED_AFTER[prevFace + 1];
    for (let i = 0; i < allowed.length; i++) {
      const m = allowed[i];
      const ntw = TWIST_MOVE[tw * 18 + m];
      if (TWIST_DEPTH[ntw] > rem) continue;
      const nfl = FLIP_MOVE[fl * 18 + m];
      if (FLIP_DEPTH[nfl] > rem) continue;
      const nsl = SLICE_MOVE[sl * 18 + m];
      if (SLICE_DEPTH[nsl] > rem) continue;
      moves[d] = m;
      dfs(d + 1, ntw, nfl, nsl, MOVE_FACE[m]);
      if (found) return;
    }
  }
  dfs(0, tw0, fl0, sl0, -1);
  return found;
}

// Plain two-phase solve: first phase-1 solution, then phase-2 to depth 18.
// Both always exist (diameters 12 and 18), so this is the safety net.
function fallbackSolve(cube) {
  ensureTables();
  const p1 = firstPhase1(twistOf(cube.co), flipOf(cube.eo), sliceOf(cube.ep));
  if (!p1) return null;
  const end = applyMoves(cloneCube(cube), p1);
  const cp = permOf(end.cp);
  const ep = permOf(end.ep.slice(0, 8));
  const es = permOf(end.ep.slice(8).map((v) => v - 8));
  const tail = phase2Search(cp, ep, es, P2_MAX_DEPTH, P2_FALLBACK_NODE_CAP);
  if (!tail) return null;
  return p1.concat(tail);
}

// Shortest phase-2 solution of length at most maxLen, via iterative deepening
// from the lower bound. The depth-limited search returns the first solution it
// meets, which is usually near the limit, so a single call cannot be trusted
// for the shortest length; trying each limit in turn finds the true shortest.
// Returns null when no solution of length at most maxLen exists.
function phase2Shortest(cp0, ep0, es0, maxLen, nodeCap) {
  const lb = Math.max(CP_DEPTH[cp0], EP_DEPTH[ep0], ES_DEPTH[es0]);
  for (let lim = lb; lim <= maxLen; lim++) {
    const sol = phase2Search(cp0, ep0, es0, lim, nodeCap);
    if (sol) return sol;
  }
  return null;
}

// Solve one direction: enumerate the phase-1 pool, rank it by phase-1 depth
// plus phase-2 lower bound, then take the entry whose true total (phase-1
// depth plus its shortest phase-2 solution) is smallest. Entries are tried in
// rank order and the search stops as soon as no later entry can beat the best
// total found, since the list is sorted by the lower bound on the total.
function solveDirection(cube, nodeCap) {
  ensureTables();
  const pool = enumeratePhase1(twistOf(cube.co), flipOf(cube.eo), sliceOf(cube.ep), nodeCap);
  if (pool.length === 0) return fallbackSolve(cube);
  const byKey = new Map();
  for (const entry of pool) {
    const end = applyMoves(cloneCube(cube), entry.moves);
    const cp = permOf(end.cp);
    const ep = permOf(end.ep.slice(0, 8));
    const es = permOf(end.ep.slice(8).map((v) => v - 8));
    const lb2 = Math.max(CP_DEPTH[cp], EP_DEPTH[ep], ES_DEPTH[es]);
    const key = cp * (EP_N * ES_N) + ep * ES_N + es;
    const prev = byKey.get(key);
    if (!prev || entry.d < prev.d1) {
      byKey.set(key, { d1: entry.d, moves: entry.moves, cp, ep, es, lb2 });
    }
  }
  const ranked = [...byKey.values()].sort(
    (a, b) => a.d1 + a.lb2 - (b.d1 + b.lb2) || a.d1 - b.d1,
  );
  STATS.p1Pool += ranked.length;
  let best = Infinity;
  let bestSol = null;
  for (const r of ranked) {
    if (r.d1 + r.lb2 >= best) break;
    const maxLen = best === Infinity ? P2_MAX_DEPTH : best - r.d1 - 1;
    if (maxLen < r.lb2) continue;
    const tail = phase2Shortest(r.cp, r.ep, r.es, maxLen);
    if (tail) {
      const total = r.d1 + tail.length;
      if (total < best) {
        best = total;
        bestSol = r.moves.concat(tail);
      }
    }
  }
  if (bestSol) return bestSol;
  return fallbackSolve(cube);
}

// Solve a cube given as a 54-letter facelet string. Returns the move numbers.
// Solves the cube and its inverse and keeps the shorter solution, because the
// two-phase split lands differently under inversion.
function solveCube(facelets) {
  const cube = fromFacelets(facelets);
  if (!cube) return [];
  ensureTables();
  const direct = solveDirection(cube, P1_NODE_CAP);
  const invSol = solveDirection(invertCube(cube), P1_NODE_CAP_INV);
  let best = direct;
  if (invSol) {
    const s = invSol.slice().reverse().map(invertMove);
    if (!best || s.length < best.length) best = s;
  }
  if (!best) best = fallbackSolve(cube) || [];
  if (best.length > 0 && !isSolved(applyMoves(cloneCube(cube), best))) {
    const fb = fallbackSolve(cube);
    if (fb && isSolved(applyMoves(cloneCube(cube), fb))) best = fb;
    else best = [];
  }
  return best;
}

// ---- Entry point ----------------------------------------------------------
function main() {
  const inDir = process.env.MAKEFUN_INPUT_DIR || '/input';
  const outDir = process.env.MAKEFUN_OUTPUT_DIR || '/output';
  ensureTables();
  for (let i = 1; i <= 10; i++) {
    const id = 'i' + String(i).padStart(3, '0');
    let facelets = '';
    try {
      facelets = fs.readFileSync(path.join(inDir, id, 'cube.txt'), 'utf8').trim();
    } catch (e) {
      console.error('cannot read ' + id + ': ' + e.message);
    }
    let sol = [];
    try {
      sol = solveCube(facelets);
    } catch (e) {
      console.error('solve failed for ' + id + ': ' + e.message);
      sol = [];
    }
    const dir = path.join(outDir, id);
    fs.mkdirSync(dir, { recursive: true });
    fs.writeFileSync(
      path.join(dir, 'solution.txt'),
      sol.map(moveName).join(' ') + (sol.length ? '\n' : ''),
    );
  }
}

if (process.argv[1] && process.argv[1].endsWith('main.ts')) main();

export {
  solvedCube,
  cloneCube,
  isSolved,
  applyMove,
  applyMoves,
  fromFacelets,
  toFacelets,
  invertCube,
  twistOf,
  twistToCo,
  flipOf,
  flipToEo,
  sliceOf,
  sliceToPos,
  permOf,
  permToArr,
  ensureTables,
  enumeratePhase1,
  phase2Search,
  phase2Shortest,
  solveDirection,
  fallbackSolve,
  solveCube,
  STATS,
  MOVES,
  moveName,
  invertMove,
  // Tables, for unit tests.
  TWIST_MOVE,
  FLIP_MOVE,
  SLICE_MOVE,
  CP_MOVE,
  EP_MOVE,
  ES_MOVE,
  TWIST_DEPTH,
  FLIP_DEPTH,
  SLICE_DEPTH,
  CP_DEPTH,
  EP_DEPTH,
  ES_DEPTH,
};
