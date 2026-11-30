// Rubik's Cube solver — two-phase search (Kociemba-style), written from first principles.
// Node 22, no dependencies. Deterministic: the only cutoff is a fixed node budget
// (never the wall clock), so two runs on the same set write identical bytes.
//
// Method
// ------
// Cubie model (corners + edges, Kociemba's coordinate system). Phase 1 reaches the
// subgroup G1 (all edges and corners oriented, E-slice edges inside the E-slice) using
// coordinates flip (2048), twist (2187), slice (495) with pruning tables
//   h1 = max(twistFlip, sliceTwist, sliceFlip)
// (twistFlip is the 2187x2048 combined table). Phase 2 solves inside G1 with
// coordinates corner-perm (40320), U/D-edge-perm (40320), slice-perm (24) and
//   h2 = max(cornerSlice, edgeSlice).
// Search is interleaved IDA*: phase 1 enumerates G1 states depth by depth; at each
// G1 state a phase-2 IDA* runs with a depth limit of (best total so far - d1 - 1),
// so only strictly better totals are ever accepted. A shared deterministic node
// counter bounds all work. All tables are built at startup by BFS (nothing is
// shipped: the repo stays far under the 1 MiB cap).
//
// Usage: node main.ts [--budget N] [--maxd1 N] [--maxd2 N] [--inv 0|1] [--tf 0|1]
//         [--in DIR] [--out DIR] [--table-cache DIR] [--selftest]
// Defaults read /input/<id>/cube.txt and write /output/<id>/solution.txt.
import { readFileSync, writeFileSync, mkdirSync, existsSync } from 'node:fs';
import { join } from 'node:path';

// ---------------- config ----------------
const argv = process.argv.slice(2);
const hasFlag = (f: string) => argv.includes(f);
function argVal(name: string, def: string): string {
  const i = argv.indexOf(name);
  return i >= 0 && i + 1 < argv.length ? argv[i + 1] : def;
}
const CFG = {
  // Best measured configuration on the practice set (60M nodes, both directions):
  // practice ~696.6, total ~44s on this machine (limit 60s). Defaults matter:
  // the grader runs `node main.ts` with no arguments.
  budget: Math.max(1, parseInt(argVal('--budget', '60000000'), 10) || 60000000),
  maxD1: Math.max(1, parseInt(argVal('--maxd1', '13'), 10) || 13),
  // Hard cap on phase-2 depth. Without it the first phase-2 attempt (best =
  // Infinity) would run d2 upward without bound and eat the whole budget.
  // Phase-2 solutions longer than this are useless for 16-18-move scrambles
  // anyway (they would score below the baseline).
  maxD2: Math.max(1, parseInt(argVal('--maxd2', '16'), 10) || 16),
  inv: argVal('--inv', '1') === '1',
  useTF: argVal('--tf', '1') === '1',
  // Order phase-1 moves by the resulting phase-1 heuristic (ascending) so good
  // G1 states (and a tight `best`) are found early, which prunes the rest.
  order: argVal('--order', '0') === '1',
  // Input/output dirs: --in/--out flags win; else the harness env vars
  // (MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR, set by the local grader's
  // process driver); else the standard program/v1 locations /input, /output.
  // These only locate the files — they never change the solutions.
  inDir: argVal('--in', process.env.MAKEFUN_INPUT_DIR ?? '/input'),
  outDir: argVal('--out', process.env.MAKEFUN_OUTPUT_DIR ?? '/output'),
  tableCache: argVal('--table-cache', ''),
  selftest: hasFlag('--selftest'),
};
const DEBUG = hasFlag('--debug');
let g1Seen = 0;
let p2Calls = 0;
const MODEL_VERSION = 'top2-v1';

// ---------------- cube model ----------------
// Faces: U=0 R=1 F=2 D=3 L=4 B=5. Corners: URF UFL ULB UBR DFR DLF DBL DRB.
// Edges: UR UF UL UB DR DF DL DB FR FL BL BR.
const FACE_LETTER = ['U', 'R', 'F', 'D', 'L', 'B'];
const AXIS = [0, 1, 2, 0, 1, 2]; // U/D=0, R/L=1, F/B=2
// cornerFacelet[i] = the 3 facelet indices of corner i (first one is its U/D facelet).
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
// cornerColor[j] = the 3 colours of corner cubie j (first one its U/D colour).
const CORNER_COLOR = [
  [0, 1, 2], [0, 2, 4], [0, 4, 5], [0, 5, 1],
  [3, 2, 1], [3, 4, 2], [3, 5, 4], [3, 1, 5],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const EDGE_COLOR = [
  [0, 1], [0, 2], [0, 4], [0, 5], [3, 1], [3, 2],
  [3, 4], [3, 5], [2, 1], [2, 4], [5, 4], [5, 1],
];
// Base quarter-turn moves (clockwise, viewed from outside the face).
// Convention: newCp[i] = oldCp[cp[i]], newCo[i] = (oldCo[cp[i]] + co[i]) % 3,
// same for edges with % 2.
const BASE_CP = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const BASE_CO = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const BASE_EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R (geometry-derived: UR->BR->DR->FR->UR)
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const BASE_EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

type Cubie = { cp: number[]; co: number[]; ep: number[]; eo: number[] };
function identityCubie(): Cubie {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}
function cloneCubie(s: Cubie): Cubie {
  return { cp: s.cp.slice(), co: s.co.slice(), ep: s.ep.slice(), eo: s.eo.slice() };
}
function applyBase(st: Cubie, f: number): void {
  const cp = BASE_CP[f], co = BASE_CO[f], ep = BASE_EP[f], eo = BASE_EO[f];
  const ocp = st.cp.slice(), oco = st.co.slice(), oep = st.ep.slice(), oeo = st.eo.slice();
  for (let i = 0; i < 8; i++) { st.cp[i] = ocp[cp[i]]; st.co[i] = (oco[cp[i]] + co[i]) % 3; }
  for (let i = 0; i < 12; i++) { st.ep[i] = oep[ep[i]]; st.eo[i] = (oeo[ep[i]] + eo[i]) % 2; }
}
// Move index m = face*3 + (power-1), power 1=quarter, 2=half, 3=inverse quarter.
function applyMove(st: Cubie, m: number): void {
  const f = (m / 3) | 0;
  const p = (m % 3) + 1;
  for (let t = 0; t < p; t++) applyBase(st, f);
}
function applyMoves(st: Cubie, moves: number[]): void {
  for (const m of moves) applyMove(st, m);
}
function isSolved(st: Cubie): boolean {
  for (let i = 0; i < 8; i++) if (st.cp[i] !== i || st.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (st.ep[i] !== i || st.eo[i] !== 0) return false;
  return true;
}
function invertCubie(st: Cubie): Cubie {
  const out = identityCubie();
  for (let i = 0; i < 8; i++) {
    out.cp[st.cp[i]] = i;
    out.co[st.cp[i]] = (3 - st.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    out.ep[st.ep[i]] = i;
    out.eo[st.ep[i]] = st.eo[i];
  }
  return out;
}
function invertMoves(moves: number[]): number[] {
  const out: number[] = [];
  for (let i = moves.length - 1; i >= 0; i--) {
    const m = moves[i];
    const f = (m / 3) | 0;
    const p = (m % 3) + 1;
    out.push(f * 3 + (4 - p - 1)); // power 1<->3, 2 stays
  }
  return out;
}
// Merge consecutive same-face moves (sums powers mod 4; 0 drops the pair).
function simplify(moves: number[]): number[] {
  const faces: number[] = [];
  const powers: number[] = [];
  for (const m of moves) {
    const f = (m / 3) | 0;
    const p = (m % 3) + 1;
    const n = faces.length;
    if (n > 0 && faces[n - 1] === f) {
      powers[n - 1] = (powers[n - 1] + p) % 4;
      if (powers[n - 1] === 0) { faces.pop(); powers.pop(); }
    } else { faces.push(f); powers.push(p); }
  }
  return faces.map((f, i) => f * 3 + (powers[i] - 1));
}
function moveName(m: number): string {
  const f = (m / 3) | 0;
  const p = (m % 3) + 1;
  return FACE_LETTER[f] + (p === 1 ? '' : p === 2 ? '2' : "'");
}

// ---------------- facelet <-> cubie ----------------
function faceletsToCubie(s: string): Cubie | null {
  if (s.length !== 54) return null;
  const f: number[] = new Array(54);
  for (let i = 0; i < 54; i++) {
    const c = s[i];
    const v = c === 'U' ? 0 : c === 'R' ? 1 : c === 'F' ? 2 : c === 'D' ? 3 : c === 'L' ? 4 : c === 'B' ? 5 : -1;
    if (v < 0) return null;
    f[i] = v;
  }
  const st = identityCubie();
  // Corners.
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELET[i];
    const cols = [f[fl[0]], f[fl[1]], f[fl[2]]];
    let found = -1;
    let ori = -1;
    for (let j = 0; j < 8; j++) {
      const cc = CORNER_COLOR[j];
      for (let k = 0; k < 3; k++) {
        if (cols[k] === cc[0] && cols[(k + 1) % 3] === cc[1] && cols[(k + 2) % 3] === cc[2]) {
          // Primary (U/D) colour sits in slot k, so orientation is k
          // (inverse of toFaceletCube: primary goes to slot (0+ori)%3).
          found = j; ori = k; break;
        }
      }
      if (found >= 0) break;
    }
    if (found < 0) return null;
    st.cp[i] = found;
    st.co[i] = ori;
  }
  // Edges.
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELET[i];
    const cols = [f[fl[0]], f[fl[1]]];
    let found = -1;
    let ori = -1;
    for (let j = 0; j < 12; j++) {
      const ec = EDGE_COLOR[j];
      if (cols[0] === ec[0] && cols[1] === ec[1]) { found = j; ori = 0; break; }
      if (cols[0] === ec[1] && cols[1] === ec[0]) { found = j; ori = 1; break; }
    }
    if (found < 0) return null;
    st.ep[i] = found;
    st.eo[i] = ori;
  }
  return st;
}
function cubieToFacelets(st: Cubie): string {
  const f: number[] = new Array(54).fill(-1);
  // Centres never move: U5 R5 F5 D5 L5 B5.
  f[4] = 0; f[13] = 1; f[22] = 2; f[31] = 3; f[40] = 4; f[49] = 5;
  for (let i = 0; i < 8; i++) {
    const j = st.cp[i];
    const ori = st.co[i];
    for (let k = 0; k < 3; k++) f[CORNER_FACELET[i][(k + ori) % 3]] = CORNER_COLOR[j][k];
  }
  for (let i = 0; i < 12; i++) {
    const j = st.ep[i];
    const ori = st.eo[i];
    for (let k = 0; k < 2; k++) f[EDGE_FACELET[i][(k + ori) % 2]] = EDGE_COLOR[j][k];
  }
  return f.map((v) => FACE_LETTER[v]).join('');
}

// ---------------- coordinates ----------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
// C[n][k] for n<=12, k<=4 (binomials).
const C: number[][] = [];
for (let n = 0; n <= 12; n++) {
  C.push([]);
  for (let k = 0; k <= 4; k++) {
    if (k < 0 || k > n) C[n][k] = 0;
    else if (k === 0 || k === n) C[n][k] = 1;
    else C[n][k] = C[n - 1][k - 1] + C[n - 1][k];
  }
}
function permRank(a: number[]): number {
  let r = 0;
  const n = a.length;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++;
    r += c * FACT[n - 1 - i];
  }
  return r;
}
function permUnrank(r: number, n: number, out: number[]): void {
  const avail: number[] = [];
  for (let i = 0; i < n; i++) avail.push(i);
  let rem = r;
  for (let i = 0; i < n; i++) {
    const fac = FACT[n - 1 - i];
    const d = Math.floor(rem / fac);
    rem -= d * fac;
    out[i] = avail[d];
    avail.splice(d, 1);
  }
}
function twistOf(co: number[]): number {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function flipOf(eo: number[]): number {
  let t = 0;
  for (let i = 10; i >= 0; i--) t = t * 2 + eo[i];
  return t;
}
// Slice: colex rank of the 4 slots holding E-slice edges (values 8..11).
function sliceOf(ep: number[]): number {
  const pos: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return C[pos[0]][1] + C[pos[1]][2] + C[pos[2]][3] + C[pos[3]][4];
}
const SLICE_SOLVED = C[8][1] + C[9][2] + C[10][3] + C[11][4]; // 494
function sliceUnrank(r: number, out: number[]): void {
  let rem = r;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (C[p + 1][k] <= rem) p++;
    out[k - 1] = p;
    rem -= C[p][k];
  }
}
// Phase-2 coordinates from a G1 cubie state.
function ep8Rank(ep: number[]): number {
  return permRank(ep.slice(0, 8));
}
function spRank(ep: number[]): number {
  return permRank([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8]);
}

// ---------------- move tables (built at startup) ----------------
// FLIP_MOVE[flip*18+m], TWIST_MOVE[twist*18+m], SLICE_MOVE[slice*18+m],
// CP_MOVE[cp*18+m] (all 18 moves), EP8_MOVE[ep8*10+j], SP_MOVE[sp*10+j].
// Phase-2 moves (10): U U2 U' D D2 D' R2 L2 F2 B2 as 18-move indices.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
let FLIP_MOVE: Int32Array;
let TWIST_MOVE: Int32Array;
let SLICE_MOVE: Int32Array;
let CP_MOVE: Int32Array;
let EP8_MOVE: Int32Array;
let SP_MOVE: Int32Array;

function buildCoordMoveTables(): void {
  // Compose the 18 moves (face, power) as cubie permutation/delta tables.
  const cp18: number[][] = [];
  const co18: number[][] = [];
  const ep18: number[][] = [];
  const eo18: number[][] = [];
  for (let f = 0; f < 6; f++) {
    // power 1 = base; power 2 = base twice; power 3 = base three times.
    let cp = BASE_CP[f].slice();
    let co = BASE_CO[f].slice();
    let ep = BASE_EP[f].slice();
    let eo = BASE_EO[f].slice();
    for (let p = 1; p <= 3; p++) {
      cp18.push(cp.slice()); co18.push(co.slice()); ep18.push(ep.slice()); eo18.push(eo.slice());
      // compose with base once more: new = base after current (apply current, then base).
      const ncp = new Array(8);
      const nco = new Array(8);
      const nep = new Array(12);
      const neo = new Array(12);
      for (let i = 0; i < 8; i++) { ncp[i] = cp[BASE_CP[f][i]]; nco[i] = (co[BASE_CP[f][i]] + BASE_CO[f][i]) % 3; }
      for (let i = 0; i < 12; i++) { nep[i] = ep[BASE_EP[f][i]]; neo[i] = (eo[BASE_EP[f][i]] + BASE_EO[f][i]) % 2; }
      cp = ncp; co = nco; ep = nep; eo = neo;
    }
  }
  // NOTE: cp18 index is f*3+(p-1) only if the push order matches; it does
  // (f outer, p inner), so cp18[m] with m = f*3+(p-1).
  FLIP_MOVE = new Int32Array(2048 * 18);
  TWIST_MOVE = new Int32Array(2187 * 18);
  SLICE_MOVE = new Int32Array(495 * 18);
  CP_MOVE = new Int32Array(40320 * 18);
  const eo = new Array(12);
  const co = new Array(8);
  const ep = new Array(12);
  const cp = new Array(8);
  for (let v = 0; v < 2048; v++) {
    for (let i = 0; i < 11; i++) eo[i] = (v >> i) & 1;
    eo[11] = eo.slice(0, 11).reduce((a, b) => a + b, 0) % 2;
    for (let m = 0; m < 18; m++) {
      const epm = ep18[m], eom = eo18[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = (eo[epm[i]] + eom[i]) % 2;
      FLIP_MOVE[v * 18 + m] = flipOf(ne);
    }
  }
  for (let v = 0; v < 2187; v++) {
    let rem = v;
    let sum = 0;
    for (let i = 0; i < 7; i++) { co[i] = rem % 3; rem = (rem / 3) | 0; sum += co[i]; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const cpm = cp18[m], com = co18[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = (co[cpm[i]] + com[i]) % 3;
      TWIST_MOVE[v * 18 + m] = twistOf(nc);
    }
  }
  const spos = [0, 0, 0, 0];
  for (let v = 0; v < 495; v++) {
    sliceUnrank(v, spos);
    const inSlice = new Set(spos);
    let u = 0;
    let e = 8;
    for (let i = 0; i < 12; i++) {
      if (inSlice.has(i)) ep[i] = e++;
      else ep[i] = u++;
    }
    for (let m = 0; m < 18; m++) {
      const epm = ep18[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = ep[epm[i]];
      SLICE_MOVE[v * 18 + m] = sliceOf(ne);
    }
  }
  for (let v = 0; v < 40320; v++) {
    permUnrank(v, 8, cp);
    for (let m = 0; m < 18; m++) {
      const cpm = cp18[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = cp[cpm[i]];
      CP_MOVE[v * 18 + m] = permRank(nc);
    }
  }
  // EP8 / SP: only the 10 phase-2 moves keep the U/D vs E-slice split.
  EP8_MOVE = new Int32Array(40320 * 10);
  SP_MOVE = new Int32Array(24 * 10);
  const ep8 = new Array(8);
  for (let v = 0; v < 40320; v++) {
    permUnrank(v, 8, ep8);
    for (let i = 0; i < 8; i++) ep[i] = ep8[i];
    for (let i = 0; i < 4; i++) ep[8 + i] = 8 + i;
    for (let j = 0; j < 10; j++) {
      const m = P2_MOVES[j];
      const epm = ep18[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = ep[epm[i]];
      EP8_MOVE[v * 10 + j] = permRank(ne.slice(0, 8));
    }
  }
  const sp4 = new Array(4);
  for (let v = 0; v < 24; v++) {
    permUnrank(v, 4, sp4);
    for (let i = 0; i < 8; i++) ep[i] = i;
    for (let i = 0; i < 4; i++) ep[8 + i] = 8 + sp4[i];
    for (let j = 0; j < 10; j++) {
      const m = P2_MOVES[j];
      const epm = ep18[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = ep[epm[i]];
      SP_MOVE[v * 10 + j] = permRank([ne[8] - 8, ne[9] - 8, ne[10] - 8, ne[11] - 8]);
    }
  }
}

// ---------------- pruning tables (BFS at startup) ----------------
let TF_PRUN: Int8Array; // twist*2048+flip
let ST_PRUN: Int8Array; // twist*495+slice
let SF_PRUN: Int8Array; // flip*495+slice
let CS_PRUN: Int8Array; // cp*24+sp
let ES_PRUN: Int8Array; // ep8*24+sp

function bfsGeneric(size: number, start: number, next: (s: number, m: number, out: number[]) => number, nMoves: number): Int8Array {
  const dist = new Int8Array(size).fill(-1);
  const q = new Int32Array(size);
  let head = 0, tail = 0;
  dist[start] = 0;
  q[tail++] = start;
  const tmp = [0, 0];
  while (head < tail) {
    const s = q[head++];
    const d = dist[s];
    for (let m = 0; m < nMoves; m++) {
      const ns = next(s, m, tmp);
      if (dist[ns] < 0) { dist[ns] = d + 1; q[tail++] = ns; }
    }
  }
  return dist;
}
function countUnvisited(a: Int8Array): number {
  let n = 0;
  for (let i = 0; i < a.length; i++) if (a[i] < 0) n++;
  return n;
}

function buildPruningTables(): void {
  const t0 = Date.now();
  if (CFG.useTF) {
    TF_PRUN = bfsGeneric(2187 * 2048, 0, (s, m) => {
      const tw = (s / 2048) | 0;
      const fl = s % 2048;
      return TWIST_MOVE[tw * 18 + m] * 2048 + FLIP_MOVE[fl * 18 + m];
    }, 18);
  } else {
    TF_PRUN = new Int8Array(2187 * 2048); // unused, zeros
  }
  // NB: the solved slice coordinate is SLICE_SOLVED (494), NOT 0, so the
  // slice tables' BFS must start at index 494 (twist/flip 0, slice solved).
  ST_PRUN = bfsGeneric(2187 * 495, SLICE_SOLVED, (s, m) => {
    const tw = (s / 495) | 0;
    const sl = s % 495;
    return TWIST_MOVE[tw * 18 + m] * 495 + SLICE_MOVE[sl * 18 + m];
  }, 18);
  SF_PRUN = bfsGeneric(2048 * 495, SLICE_SOLVED, (s, m) => {
    const fl = (s / 495) | 0;
    const sl = s % 495;
    return FLIP_MOVE[fl * 18 + m] * 495 + SLICE_MOVE[sl * 18 + m];
  }, 18);
  CS_PRUN = bfsGeneric(40320 * 24, 0, (s, m) => {
    const cp = (s / 24) | 0;
    const sp = s % 24;
    return CP_MOVE[cp * 18 + P2_MOVES[m]] * 24 + SP_MOVE[sp * 10 + m];
  }, 10);
  ES_PRUN = bfsGeneric(40320 * 24, 0, (s, m) => {
    const ep = (s / 24) | 0;
    const sp = s % 24;
    return EP8_MOVE[ep * 10 + m] * 24 + SP_MOVE[sp * 10 + m];
  }, 10);
}
function h1(flip: number, twist: number, slice: number): number {
  let h = 0;
  if (CFG.useTF) {
    const v = TF_PRUN[twist * 2048 + flip];
    if (v > h) h = v;
  }
  const a = ST_PRUN[twist * 495 + slice];
  if (a > h) h = a;
  const b = SF_PRUN[flip * 495 + slice];
  if (b > h) h = b;
  return h;
}
function h2(cp: number, ep8: number, sp: number): number {
  const a = CS_PRUN[cp * 24 + sp];
  const b = ES_PRUN[ep8 * 24 + sp];
  return a > b ? a : b;
}

// ---------------- search ----------------
interface Ctx {
  nodes: number;
  budget: number;
  aborted: boolean;
  best: number;
  bestMoves: number[] | null;
}
function newCtx(budget: number): Ctx {
  return { nodes: 0, budget, aborted: false, best: Infinity, bestMoves: null };
}

// Phase-2 IDA*: returns 1 found (path filled), 0 not found, 2 aborted.
function dfs2(cp: number, ep8: number, sp: number, depth: number, maxD: number,
  lastFace: number, secondLastFace: number, path: number[], ctx: Ctx): number {
  ctx.nodes++;
  if (ctx.nodes >= ctx.budget) { ctx.aborted = true; return 2; }
  if (depth === maxD) return cp === 0 && ep8 === 0 && sp === 0 ? 1 : 0;
  if (depth + h2(cp, ep8, sp) > maxD) return 0;
  for (let j = 0; j < 10; j++) {
    const m = P2_MOVES[j];
    const f = (m / 3) | 0;
    if (f === lastFace) continue;
    if (secondLastFace >= 0 && AXIS[f] === AXIS[lastFace] && AXIS[lastFace] === AXIS[secondLastFace]) continue;
    const ncp = CP_MOVE[cp * 18 + m];
    const nep = EP8_MOVE[ep8 * 10 + j];
    const nsp = SP_MOVE[sp * 10 + j];
    path.push(m);
    const r = dfs2(ncp, nep, nsp, depth + 1, maxD, f, lastFace, path, ctx);
    if (r !== 0) return r;
    path.pop();
  }
  return 0;
}

function phase2Attempt(path1: number[], ctx: Ctx, init: Cubie): void {
  const st = cloneCubie(init);
  applyMoves(st, path1);
  const cp = permRank(st.cp);
  const ep8 = ep8Rank(st.ep);
  const sp = spRank(st.ep);
  const d1 = path1.length;
  const lb2 = h2(cp, ep8, sp);
  p2Calls++;
  if (DEBUG && p2Calls <= 10) console.error(`p2 call ${p2Calls}: d1=${d1} lb2=${lb2} best=${ctx.best} cp=${cp} ep8=${ep8} sp=${sp}`);
  if (d1 + lb2 >= ctx.best) return;
  const d2Max = Math.min(ctx.best - d1 - 1, CFG.maxD2);
  for (let d2 = lb2; d2 <= d2Max; d2++) {
    if (ctx.aborted) return;
    const p2: number[] = [];
    const r = dfs2(cp, ep8, sp, 0, d2, -1, -1, p2, ctx);
    if (r === 2) return;
    if (r === 1) {
      const moves = simplify([...path1, ...p2]);
      if (moves.length < ctx.best) { ctx.best = moves.length; ctx.bestMoves = moves; }
      return;
    }
  }
}

// Phase-1 IDA* to exactly maxD; at each G1 node run phase 2. Returns true if aborted.
function dfs1(flip: number, twist: number, slice: number, depth: number, maxD: number,
  lastFace: number, secondLastFace: number, path: number[], ctx: Ctx, init: Cubie): boolean {
  ctx.nodes++;
  if (ctx.nodes >= ctx.budget) { ctx.aborted = true; return true; }
  if (depth === maxD) {
    if (flip === 0 && twist === 0 && slice === SLICE_SOLVED) {
      g1Seen++;
      phase2Attempt(path, ctx, init);
    }
    return ctx.aborted;
  }
  const h = h1(flip, twist, slice);
  if (depth + h > maxD) return false;
  // A solution through here costs at least depth + h (phase 1) + 1 (phase 2).
  if (depth + h + 1 >= ctx.best) return false;
  if (CFG.order) {
    // Ordered path: build candidates, sort by resulting heuristic, try best first.
    const cands: { m: number; nf: number; nt: number; ns: number; h: number }[] = [];
    for (let f = 0; f < 6; f++) {
      if (f === lastFace) continue;
      if (secondLastFace >= 0 && AXIS[f] === AXIS[lastFace] && AXIS[lastFace] === AXIS[secondLastFace]) continue;
      const flBase = flip * 18;
      const twBase = twist * 18;
      const slBase = slice * 18;
      for (let p = 1; p <= 3; p++) {
        const m = f * 3 + (p - 1);
        const nf = FLIP_MOVE[flBase + m];
        const nt = TWIST_MOVE[twBase + m];
        const ns = SLICE_MOVE[slBase + m];
        cands.push({ m, nf, nt, ns, h: h1(nf, nt, ns) });
      }
    }
    cands.sort((a, b) => a.h - b.h);
    for (const c of cands) {
      path.push(c.m);
      if (dfs1(c.nf, c.nt, c.ns, depth + 1, maxD, (c.m / 3) | 0, lastFace, path, ctx, init)) return true;
      path.pop();
    }
    return false;
  }
  // Fast path (default): direct loop, no allocation.
  for (let f = 0; f < 6; f++) {
    if (f === lastFace) continue;
    if (secondLastFace >= 0 && AXIS[f] === AXIS[lastFace] && AXIS[lastFace] === AXIS[secondLastFace]) continue;
    const flBase = flip * 18;
    const twBase = twist * 18;
    const slBase = slice * 18;
    for (let p = 1; p <= 3; p++) {
      const m = f * 3 + (p - 1);
      const nf = FLIP_MOVE[flBase + m];
      const nt = TWIST_MOVE[twBase + m];
      const ns = SLICE_MOVE[slBase + m];
      path.push(m);
      if (dfs1(nf, nt, ns, depth + 1, maxD, f, lastFace, path, ctx, init)) return true;
      path.pop();
    }
  }
  return false;
}

function solveOne(init: Cubie, budget: number): { moves: number[] | null; nodes: number } {
  if (isSolved(init)) return { moves: [], nodes: 0 };
  const ctx = newCtx(budget);
  const flip = flipOf(init.eo);
  const twist = twistOf(init.co);
  const slice = sliceOf(init.ep);
  const lb1 = h1(flip, twist, slice);
  if (DEBUG) console.error(`solveOne: lb1=${lb1} flip=${flip} twist=${twist} slice=${slice} tf=${CFG.useTF ? TF_PRUN[twist * 2048 + flip] : -1} st=${ST_PRUN[twist * 495 + slice]} sf=${SF_PRUN[flip * 495 + slice]}`);
  for (let d1 = lb1; d1 <= CFG.maxD1; d1++) {
    if (ctx.aborted) break;
    if (ctx.best <= d1 + 1) break; // deeper phase 1 cannot strictly improve
    const before = ctx.nodes;
    const g1Before = g1Seen;
    const path: number[] = [];
    dfs1(flip, twist, slice, 0, d1, -1, -1, path, ctx, init);
    if (DEBUG) console.error(`d1=${d1}: nodes+=${ctx.nodes - before} g1+=${g1Seen - g1Before} best=${ctx.best}`);
  }
  return { moves: ctx.bestMoves, nodes: ctx.nodes };
}

function solveCube(init: Cubie): { moves: number[] | null; nodes: number } {
  if (CFG.inv) {
    const half = Math.max(1, Math.floor(CFG.budget / 2));
    const fwd = solveOne(init, half);
    const invSt = invertCubie(init);
    const inv = solveOne(invSt, half);
    let best: number[] | null = fwd.moves;
    if (inv.moves !== null) {
      const invMoves = simplify(invertMoves(inv.moves));
      if (best === null || invMoves.length < best.length) best = invMoves;
    }
    return { moves: best, nodes: fwd.nodes + inv.nodes };
  }
  return solveOne(init, CFG.budget);
}

// ---------------- table cache (dev only) ----------------
function cachePath(name: string): string {
  return join(CFG.tableCache, MODEL_VERSION + '-' + name + '.bin');
}
function saveTables(): void {
  if (!CFG.tableCache) return;
  mkdirSync(CFG.tableCache, { recursive: true });
  writeFileSync(cachePath('tf'), Buffer.from(TF_PRUN.buffer));
  writeFileSync(cachePath('st'), Buffer.from(ST_PRUN.buffer));
  writeFileSync(cachePath('sf'), Buffer.from(SF_PRUN.buffer));
  writeFileSync(cachePath('cs'), Buffer.from(CS_PRUN.buffer));
  writeFileSync(cachePath('es'), Buffer.from(ES_PRUN.buffer));
}
function loadTables(): boolean {
  if (!CFG.tableCache) return false;
  try {
    const rd = (n: string, size: number): Int8Array | null => {
      const b = readFileSync(cachePath(n));
      if (b.length !== size) return null;
      return new Int8Array(b.buffer, b.byteOffset, size);
    };
    const tf = CFG.useTF ? rd('tf', 2187 * 2048) : new Int8Array(2187 * 2048);
    const st = rd('st', 2187 * 495);
    const sf = rd('sf', 2048 * 495);
    const cs = rd('cs', 40320 * 24);
    const es = rd('es', 40320 * 24);
    if (!tf || !st || !sf || !cs || !es) return false;
    TF_PRUN = tf; ST_PRUN = st; SF_PRUN = sf; CS_PRUN = cs; ES_PRUN = es;
    return true;
  } catch {
    return false;
  }
}

// ---------------- self-test ----------------
function assert(cond: boolean, msg: string): void {
  if (!cond) throw new Error('selftest failed: ' + msg);
}
function selfTest(): void {
  console.error('selftest: building move tables...');
  buildCoordMoveTables();
  // Group relations on the cubie model.
  const id = identityCubie();
  // Every quarter turn must be ONE 4-cycle on its face's corners and edges
  // (a table that is two 2-cycles is a half-turn in disguise and silently
  // breaks the whole search — this check catches exactly that).
  function cycleLen(p: number[], start: number): number {
    let n = 0;
    let i = start;
    do { i = p[i]; n++; } while (i !== start && n <= p.length + 1);
    return n;
  }
  for (let f = 0; f < 6; f++) {
    const cpCyc = new Set<number>();
    const epCyc = new Set<number>();
    for (let i = 0; i < 8; i++) if (BASE_CP[f][i] !== i) cpCyc.add(i);
    for (let i = 0; i < 12; i++) if (BASE_EP[f][i] !== i) epCyc.add(i);
    assert(cpCyc.size === 4, 'cp of face ' + f + ' must move exactly 4 corners');
    assert(epCyc.size === 4, 'ep of face ' + f + ' must move exactly 4 edges');
    const c0 = [...cpCyc][0];
    assert(cycleLen(BASE_CP[f], c0) === 4, 'cp of face ' + f + ' must be a single 4-cycle');
    const e0 = [...epCyc][0];
    assert(cycleLen(BASE_EP[f], e0) === 4, 'ep of face ' + f + ' must be a single 4-cycle');
  }
  for (let f = 0; f < 6; f++) {
    const s = cloneCubie(id);
    for (let t = 0; t < 4; t++) applyBase(s, f);
    assert(isSolved(s), 'move^4 != identity, face ' + f);
  }
  const pairs: [number, number][] = [[0, 3], [1, 4], [2, 5]];
  for (const [a, b] of pairs) {
    const s1 = cloneCubie(id); applyBase(s1, a); applyBase(s1, b);
    const s2 = cloneCubie(id); applyBase(s2, b); applyBase(s2, a);
    assert(JSON.stringify(s1) === JSON.stringify(s2), 'opposite faces do not commute');
  }
  // Sexy move (R U R' U') has order 6.
  const sexy = [3, 0, 5, 2]; // R=1*3+0=3, U=0, R'=1*3+2=5, U'=0*3+2=2
  const s = cloneCubie(id);
  for (let t = 0; t < 6; t++) applyMoves(s, sexy);
  assert(isSolved(s), 'sexy^6 != identity');
  // Facelet round-trip on random states.
  let seed = 123456789;
  const rnd = () => {
    seed = (seed * 1103515245 + 12345) & 0x7fffffff;
    return seed / 0x7fffffff;
  };
  for (let t = 0; t < 200; t++) {
    const st = cloneCubie(id);
    const n = 5 + Math.floor(rnd() * 20);
    for (let k = 0; k < n; k++) applyMove(st, Math.floor(rnd() * 18));
    const back = faceletsToCubie(cubieToFacelets(st));
    assert(back !== null && JSON.stringify(back) === JSON.stringify(st), 'facelet round-trip failed');
  }
  // Coordinate rank/unrank round-trips.
  for (let t = 0; t < 500; t++) {
    const v = Math.floor(rnd() * 495);
    const pos = [0, 0, 0, 0];
    sliceUnrank(v, pos);
    const ep = new Array(12);
    const inS = new Set(pos);
    let u = 0, e = 8;
    for (let i = 0; i < 12; i++) { if (inS.has(i)) ep[i] = e++; else ep[i] = u++; }
    assert(sliceOf(ep) === v, 'slice rank/unrank failed');
    const r = Math.floor(rnd() * 40320);
    const p = new Array(8);
    permUnrank(r, 8, p);
    assert(permRank(p) === r, 'perm rank/unrank failed');
  }
  // Move-table consistency: cubie move vs coordinate move agree.
  for (let t = 0; t < 200; t++) {
    const st = cloneCubie(id);
    const n = 3 + Math.floor(rnd() * 12);
    for (let k = 0; k < n; k++) applyMove(st, Math.floor(rnd() * 18));
    const m = Math.floor(rnd() * 18);
    const f0 = flipOf(st.eo), t0 = twistOf(st.co), s0 = sliceOf(st.ep);
    const c0 = permRank(st.cp);
    applyMove(st, m);
    assert(FLIP_MOVE[f0 * 18 + m] === flipOf(st.eo), 'flip table mismatch');
    assert(TWIST_MOVE[t0 * 18 + m] === twistOf(st.co), 'twist table mismatch');
    assert(SLICE_MOVE[s0 * 18 + m] === sliceOf(st.ep), 'slice table mismatch');
    assert(CP_MOVE[c0 * 18 + m] === permRank(st.cp), 'cp table mismatch');
  }
  console.error('selftest: move tables OK, building pruning tables...');
  buildPruningTables();
  for (const [name, tbl] of [['tf', TF_PRUN], ['st', ST_PRUN], ['sf', SF_PRUN], ['cs', CS_PRUN], ['es', ES_PRUN]] as const) {
    if (CFG.useTF || name !== 'tf') {
      const un = countUnvisited(tbl);
      console.error(`selftest: ${name} unvisited=${un}`);
      assert(un === 0, name + ' has unreachable states');
    }
  }
  assert(TF_PRUN[0] === 0 && ST_PRUN[SLICE_SOLVED] === 0 && SF_PRUN[SLICE_SOLVED] === 0 && CS_PRUN[0] === 0 && ES_PRUN[0] === 0, 'pruning tables start wrong');
  // Solve one practice cube with a small budget and verify.
  const kit = process.env.KIT_DIR ?? '';
  if (kit) {
    const txt = readFileSync(join(kit, 'practice/input/i001/cube.txt'), 'utf8').trim();
    const cube = faceletsToCubie(txt);
    assert(cube !== null, 'practice cube parse');
    const saved = CFG.budget;
    (CFG as { budget: number }).budget = 2000000;
    const res = solveCube(cube!);
    (CFG as { budget: number }).budget = saved;
    assert(res.moves !== null, 'no solution found for i001');
    const check = cloneCubie(cube!);
    applyMoves(check, res.moves!);
    assert(isSolved(check), 'solution does not solve i001');
    console.error(`selftest: i001 solved in ${res.moves!.length} moves`);
  }
  console.error('selftest: ALL OK');
}

// ---------------- main ----------------
function main(): void {
  if (CFG.selftest) { selfTest(); return; }
  const t0 = Date.now();
  buildCoordMoveTables();
  const t1 = Date.now();
  if (!loadTables()) {
    buildPruningTables();
    saveTables();
  }
  const t2 = Date.now();
  const ids: string[] = [];
  const idsArg = argVal('--ids', '');
  if (idsArg) {
    for (const t of idsArg.split(',')) ids.push(t.trim());
  } else {
    for (let k = 1; k <= 10; k++) ids.push('i' + String(k).padStart(3, '0'));
  }
  for (const id of ids) {
    const inPath = join(CFG.inDir, id, 'cube.txt');
    const txt = readFileSync(inPath, 'utf8').trim();
    const cube = faceletsToCubie(txt);
    if (cube === null) throw new Error('cannot parse ' + inPath);
    const s0 = Date.now();
    const { moves } = solveCube(cube);
    const s1 = Date.now();
    if (moves === null) throw new Error('no solution for ' + id);
    // Verify before writing.
    const check = cloneCubie(cube);
    applyMoves(check, moves);
    if (!isSolved(check)) throw new Error('solution fails verification for ' + id);
    const outDir = join(CFG.outDir, id);
    mkdirSync(outDir, { recursive: true });
    writeFileSync(join(outDir, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
    console.error(`${id}: ${moves.length} moves, ${s1 - s0}ms`);
  }
  console.error(`tables: move ${t1 - t0}ms, prune ${t2 - t1}ms, total ${Date.now() - t0}ms`);
}

main();
