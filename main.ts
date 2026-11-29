// Rubik's Cube solver — entry 2 (two-phase, optimal phase 2, multi-tail,
// inverse-cube pass, full-d1=12 rescue for stuck cubes).
// Single file, no dependencies, plain JS (erasable TS). Node 22 type-stripping.
// Reads MAKEFUN_INPUT_DIR/<id>/cube.txt, writes MAKEFUN_OUTPUT_DIR/<id>/solution.txt.
// Deterministic: node-count budgets only. No clock, no randomness, no file reads
// outside the input/output dirs.
//
// Design (from SPEC): Kociemba two-phase, written from scratch.
//  - Cubie move tables derived at startup from a 3D facelet model (probe method).
//  - Coordinates: twist (3^7), flip (2^11), slice (C(12,4)), CP (8!), EP (8!),
//    slicePerm (4!). Pruning tables by BFS: (twist,slice), (flip,slice),
//    (twist,flip), (CP,slicePerm), (EP,slicePerm).
//  - Search per cube: UD-axis pass, then a pass on the inverse cube (a
//    different two-phase search space; its solution, inverted, solves the
//    original), then — only for cubes still stuck at >= 21 moves — a rescue
//    pass with FULL d1=12 enumeration (forward, then inverse). Phase-1 IDA*
//    enumerates every phase-1 solution ("tail") at depths <= 11 and, at
//    depths 12-13, a per-first-move budgeted sample; each tail is tried with
//    an OPTIMAL phase-2 IDA* (shortest phase-2 length for that tail). Best
//    total over all passes wins. Node-count caps only.
//    (The RL and FB axes were tried and dropped: measured 29 Nov, their best
//    tails have optimal phase-2 lengths > 14 while UD's are ~10, so within
//    node caps they never improve on UD — the budget goes to UD + inverse.)
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- constants
const FACES = 'URFDLB';
const MOVE_NAMES = [];
for (let f = 0; f < 6; f++)
  for (let p = 0; p < 3; p++)
    MOVE_NAMES.push(FACES[f] + (p === 0 ? '' : p === 1 ? '2' : "'"));
// move index = face*3 + power (0 = quarter, 1 = half, 2 = inverse quarter)
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of U,R,F,D,L,B

// Cubie slots (Kociemba order).
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
]; // URF UFL ULB UBR DFR DLF DBL DRB  (facelet idx = face*9+pos, pos 0-based)
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
]; // UR UF UL UB DR DF DL DB FR FL BL BR
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
const C12_4 = 495; // C(12,4)
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function Cnk(n, k) {
  if (k < 0 || k > n || n < 0) return 0;
  if (k > n - k) k = n - k;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}

// ---------------------------------------------------------------- 3D model
// Facelet index = face*9 + (r*3+c), r,c in 0..2, faces U=0 R=1 F=2 D=3 L=4 B=5.
// Position (x,y,z) and outward normal per facelet, from the net in the spec.
const FPOS = new Int8Array(54 * 3);
const FNORM = new Int8Array(54 * 3);
{
  for (let f = 0; f < 6; f++) {
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const i = f * 9 + r * 3 + c;
        let x, y, z, nx, ny, nz;
        if (f === 0) { x = c - 1; y = 1; z = r - 1; nx = 0; ny = 1; nz = 0; }
        else if (f === 1) { x = 1; y = 1 - r; z = 1 - c; nx = 1; ny = 0; nz = 0; }
        else if (f === 2) { x = c - 1; y = 1 - r; z = 1; nx = 0; ny = 0; nz = 1; }
        else if (f === 3) { x = c - 1; y = -1; z = 1 - r; nx = 0; ny = -1; nz = 0; }
        else if (f === 4) { x = -1; y = 1 - r; z = c - 1; nx = -1; ny = 0; nz = 0; }
        else { x = 1 - c; y = 1 - r; z = -1; nx = 0; ny = 0; nz = -1; }
        FPOS[i * 3] = x; FPOS[i * 3 + 1] = y; FPOS[i * 3 + 2] = z;
        FNORM[i * 3] = nx; FNORM[i * 3 + 1] = ny; FNORM[i * 3 + 2] = nz;
      }
    }
  }
}
const POSNORM_TO_IDX = new Map();
for (let i = 0; i < 54; i++) {
  POSNORM_TO_IDX.set(
    FPOS[i * 3] + ',' + FPOS[i * 3 + 1] + ',' + FPOS[i * 3 + 2] + '|' +
    FNORM[i * 3] + ',' + FNORM[i * 3 + 1] + ',' + FNORM[i * 3 + 2], i);
}
// Quarter-turn rotations (clockwise seen from outside the face), from the spec.
function rotVec(kind, x, y, z) {
  switch (kind) {
    case 0: return [-z, y, x];   // U
    case 1: return [x, z, -y];   // R
    case 2: return [y, -x, z];   // F
    case 3: return [z, y, -x];   // D
    case 4: return [x, -z, y];   // L
    default: return [-y, x, z];  // B
  }
}
const LAYER_AXIS = [1, 0, 2, 1, 0, 2]; // U:y R:x F:z D:y L:x B:z
const LAYER_VAL = [1, 1, 1, -1, -1, -1];
// Apply a quarter turn of `face` to a facelet string (array of 54 chars).
function applyQuarterToFacelets(s, face) {
  const out = s.slice();
  const ax = LAYER_AXIS[face], lv = LAYER_VAL[face];
  for (let i = 0; i < 54; i++) {
    if (FPOS[i * 3 + ax] !== lv) continue;
    const p = rotVec(face, FPOS[i * 3], FPOS[i * 3 + 1], FPOS[i * 3 + 2]);
    const n = rotVec(face, FNORM[i * 3], FNORM[i * 3 + 1], FNORM[i * 3 + 2]);
    const j = POSNORM_TO_IDX.get(p[0] + ',' + p[1] + ',' + p[2] + '|' + n[0] + ',' + n[1] + ',' + n[2]);
    out[j] = s[i];
  }
  return out;
}

// ---------------------------------------------------------------- cubie model
// State: cp[8], co[8], ep[12], eo[12]. Solved: identity / zeros.
function solvedCubie() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}
function fromFacelets(s) {
  // s: string of 54 face letters, or array of 54 chars.
  const st = solvedCubie();
  for (let k = 0; k < 8; k++) {
    const fl = CORNER_FACELET[k];
    const cols = [s[fl[0]], s[fl[1]], s[fl[2]]].sort().join('');
    let cubie = -1;
    for (let c = 0; c < 8; c++) if ([...CORNER_COLOR[c]].sort().join('') === cols) { cubie = c; break; }
    if (cubie < 0) return null;
    st.cp[k] = cubie;
    const primary = CORNER_COLOR[cubie].includes('U') ? 'U' : 'D';
    const at = s[fl[0]] === primary ? 0 : s[fl[1]] === primary ? 1 : 2;
    st.co[k] = at;
  }
  for (let e = 0; e < 12; e++) {
    const fl = EDGE_FACELET[e];
    const cols = [s[fl[0]], s[fl[1]]].sort().join('');
    let cubie = -1;
    for (let c = 0; c < 12; c++) if ([...EDGE_COLOR[c]].sort().join('') === cols) { cubie = c; break; }
    if (cubie < 0) return null;
    st.ep[e] = cubie;
    const primary = EDGE_COLOR[cubie][0]; // first color of the cubie (kit's rule)
    st.eo[e] = s[fl[0]] === primary ? 0 : 1;
  }
  return st;
}
function toFacelets(st) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = FACES[f]; // centres never move
  for (let k = 0; k < 8; k++) {
    const fl = CORNER_FACELET[k], col = CORNER_COLOR[st.cp[k]], o = st.co[k];
    for (let j = 0; j < 3; j++) out[fl[(j + o) % 3]] = col[j];
  }
  for (let e = 0; e < 12; e++) {
    const fl = EDGE_FACELET[e], col = EDGE_COLOR[st.ep[e]], o = st.eo[e];
    for (let j = 0; j < 2; j++) out[fl[(j + o) % 2]] = col[j];
  }
  return out.join('');
}
// Multiply: apply move table m to cubie state st. Convention (kit cube.mjs):
// newcp[to] = cp[m.cp[to]], newco[to] = (co[m.cp[to]] + m.co[to]) % 3, same for edges.
function applyMoveCubie(st, m) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = st.cp[m.cp[i]]; co[i] = (st.co[m.cp[i]] + m.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = st.ep[m.ep[i]]; eo[i] = (st.eo[m.ep[i]] + m.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
// Compose tables: apply A first, then B. Result table R: R.cp[to] = A.cp[B.cp[to]], etc.
function composeMove(A, B) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = A.cp[B.cp[i]]; co[i] = (A.co[B.cp[i]] + B.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = A.ep[B.ep[i]]; eo[i] = (A.eo[B.ep[i]] + B.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';
// Derive the 6 quarter-turn cubie tables by probing the 3D model.
const QUARTER = [];
for (let f = 0; f < 6; f++) {
  const after = applyQuarterToFacelets([...SOLVED_FACELETS], f).join('');
  QUARTER.push(fromFacelets(after));
}
// 18 move tables (face*3+power).
const MOVE18 = [];
for (let f = 0; f < 6; f++) {
  MOVE18.push(QUARTER[f]);
  MOVE18.push(composeMove(QUARTER[f], QUARTER[f]));
  MOVE18.push(composeMove(MOVE18[MOVE18.length - 1], QUARTER[f]));
}

// ---------------------------------------------------------------- coordinates
function twistOf(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}
function twistToCo(t) {
  const co = new Array(8).fill(0);
  let s = 0;
  for (let i = 6; i >= 0; i--) { co[i] = t % 3; s += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (s % 3)) % 3;
  return co;
}
function flipOf(eo) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = (f << 1) | eo[i];
  return f;
}
function flipToEo(f) {
  const eo = new Array(12).fill(0);
  let s = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = f & 1; s += eo[i]; f >>= 1; }
  eo[11] = s % 2;
  return eo;
}
// Slice rank: slots s0<s1<s2<s3 of the 4 slice edges (ep values 8..11).
// rank = 494 - (C(s0,1)+C(s1,2)+C(s2,3)+C(s3,4)); solved slots 8,9,10,11 -> 0.
function sliceOf(ep) {
  const s = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) s.push(i);
  return C12_4 - 1 - (Cnk(s[0], 1) + Cnk(s[1], 2) + Cnk(s[2], 3) + Cnk(s[3], 4));
}
function sliceToSlots(rank) {
  let k = (C12_4 - 1) - rank;
  const s = [0, 0, 0, 0];
  for (let n = 11; n >= 0; n--) if (Cnk(n, 4) <= k) { s[3] = n; k -= Cnk(n, 4); break; }
  for (let n = s[3] - 1; n >= 0; n--) if (Cnk(n, 3) <= k) { s[2] = n; k -= Cnk(n, 3); break; }
  for (let n = s[2] - 1; n >= 0; n--) if (Cnk(n, 2) <= k) { s[1] = n; k -= Cnk(n, 2); break; }
  s[0] = k;
  return s;
}
function cpOf(cp) {
  let r = 0;
  for (let i = 0; i < 8; i++) {
    let c = 0;
    for (let j = i + 1; j < 8; j++) if (cp[j] < cp[i]) c++;
    r += c * FACT[7 - i];
  }
  return r;
}
function cpToCp(r) {
  const avail = [0, 1, 2, 3, 4, 5, 6, 7];
  const cp = new Array(8);
  for (let i = 0; i < 8; i++) {
    const f = FACT[7 - i];
    const d = (r / f) | 0;
    r -= d * f;
    cp[i] = avail.splice(d, 1)[0];
  }
  return cp;
}
function ep8Of(ep) { // Lehmer of the 8 U/D edges in slots 0..7 (valid when slice solved)
  let r = 0;
  for (let i = 0; i < 8; i++) {
    let c = 0;
    for (let j = i + 1; j < 8; j++) if (ep[j] < ep[i]) c++;
    r += c * FACT[7 - i];
  }
  return r;
}
function ep8ToEp(r) {
  const avail = [0, 1, 2, 3, 4, 5, 6, 7];
  const ep = new Array(12);
  for (let i = 0; i < 8; i++) {
    const f = FACT[7 - i];
    const d = (r / f) | 0;
    r -= d * f;
    ep[i] = avail.splice(d, 1)[0];
  }
  ep[8] = 8; ep[9] = 9; ep[10] = 10; ep[11] = 11;
  return ep;
}
function spOf(ep) { // Lehmer of the 4 slice edges in slots 8..11
  const a = [ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8];
  let r = 0;
  for (let i = 0; i < 4; i++) {
    let c = 0;
    for (let j = i + 1; j < 4; j++) if (a[j] < a[i]) c++;
    r += c * FACT[3 - i];
  }
  return r;
}
function spToEp(r) {
  const avail = [8, 9, 10, 11];
  const ep = new Array(12);
  for (let i = 0; i < 8; i++) ep[i] = i;
  for (let i = 0; i < 4; i++) {
    const f = FACT[3 - i];
    const d = (r / f) | 0;
    r -= d * f;
    ep[8 + i] = avail.splice(d, 1)[0];
  }
  return ep;
}
// Coordinate move tables, built by probing (state with only that coord set).
function buildCoordMoveTables() {
  const twistMove = [], flipMove = [], sliceMove = [];
  for (let m = 0; m < 18; m++) {
    const tw = new Uint16Array(2187), fl = new Uint16Array(2048), sl = new Uint16Array(495);
    for (let t = 0; t < 2187; t++) {
      const st = solvedCubie(); st.co = twistToCo(t);
      tw[t] = twistOf(applyMoveCubie(st, MOVE18[m]).co);
    }
    for (let f = 0; f < 2048; f++) {
      const st = solvedCubie(); st.eo = flipToEo(f);
      fl[f] = flipOf(applyMoveCubie(st, MOVE18[m]).eo);
    }
    for (let s = 0; s < 495; s++) {
      const st = solvedCubie();
      const slots = sliceToSlots(s);
      for (let i = 0; i < 4; i++) st.ep[slots[i]] = 8 + i;
      // remaining slots keep solved U/D edges in order
      const used = new Set(slots);
      const rest = [0, 1, 2, 3, 4, 5, 6, 7];
      let ri = 0;
      for (let i = 0; i < 12; i++) if (!used.has(i)) st.ep[i] = rest[ri++];
      sl[s] = sliceOf(applyMoveCubie(st, MOVE18[m]).ep);
    }
    twistMove.push(tw); flipMove.push(fl); sliceMove.push(sl);
  }
  // Phase-2 move tables for CP / EP / slicePerm (10 moves).
  const cpMove = [], epMove = [], spMove = [];
  for (let k = 0; k < 10; k++) {
    const m = P2_MOVES[k];
    const cpT = new Uint16Array(40320), epT = new Uint16Array(40320), spT = new Uint8Array(24);
    for (let c = 0; c < 40320; c++) {
      const st = solvedCubie(); st.cp = cpToCp(c);
      cpT[c] = cpOf(applyMoveCubie(st, MOVE18[m]).cp);
    }
    for (let e = 0; e < 40320; e++) {
      const st = solvedCubie(); st.ep = ep8ToEp(e);
      epT[e] = ep8Of(applyMoveCubie(st, MOVE18[m]).ep);
    }
    for (let s = 0; s < 24; s++) {
      const st = solvedCubie(); st.ep = spToEp(s);
      spT[s] = spOf(applyMoveCubie(st, MOVE18[m]).ep);
    }
    cpMove.push(cpT); epMove.push(epT); spMove.push(spT);
  }
  return { twistMove, flipMove, sliceMove, cpMove, epMove, spMove };
}

// ---------------------------------------------------------------- pruning BFS
function bfs(nStates, moves, nextFn) {
  const dist = new Uint8Array(nStates).fill(255);
  const q = new Int32Array(nStates);
  let head = 0, tail = 0;
  dist[0] = 0; q[tail++] = 0;
  while (head < tail) {
    const s = q[head++];
    const d = dist[s] + 1;
    for (let m = 0; m < moves; m++) {
      const ns = nextFn(s, m);
      if (dist[ns] === 255) { dist[ns] = d; q[tail++] = ns; }
    }
  }
  return dist;
}
function buildPruning(T) {
  const twistSlice = bfs(2187 * 495, 18, (s, m) => {
    const tw = (s / 495) | 0, sl = s % 495;
    return T.twistMove[m][tw] * 495 + T.sliceMove[m][sl];
  });
  const flipSlice = bfs(2048 * 495, 18, (s, m) => {
    const fl = (s / 495) | 0, sl = s % 495;
    return T.flipMove[m][fl] * 495 + T.sliceMove[m][sl];
  });
  const twistFlip = bfs(2187 * 2048, 18, (s, m) => {
    const tw = (s / 2048) | 0, fl = s % 2048;
    return T.twistMove[m][tw] * 2048 + T.flipMove[m][fl];
  });
  const cpSp = bfs(40320 * 24, 10, (s, m) => {
    const cp = (s / 24) | 0, sp = s % 24;
    return T.cpMove[m][cp] * 24 + T.spMove[m][sp];
  });
  const epSp = bfs(40320 * 24, 10, (s, m) => {
    const ep = (s / 24) | 0, sp = s % 24;
    return T.epMove[m][ep] * 24 + T.spMove[m][sp];
  });
  return { twistSlice, flipSlice, twistFlip, cpSp, epSp };
}

// ---------------------------------------------------------------- search
// Tunable budgets (node counts — deterministic, no clock).
const TAILS = 20000;           // max phase-1 solutions collected per depth (d1<=11: effectively all)
const TAILS12_PER_FIRST = 400;  // max tails per first-move subtree at d1>=12
const ENUM12_PER_FIRST = 90000;  // node budget per first-move subtree at d1>=12
const P2_TRIES = 1200;         // max phase-2 attempts per depth
const P2_TRIES_LOW = 5;        // max phase-2 attempts at d1<=10 (secure a solution only)
const P2_NODE_CAP = 200000;    // max nodes for one phase-2 search (abandon the tail past this)
const P2_RESERVE = 700000;     // nodes reserved for phase-2 tries at each deep depth
const FULL12_CAP = 8000000;    // node cap for the full-d1=12 rescue pass
const AXIS0_CAP = 6000000;     // node cap for the first (UD-axis) pass
const AXIS_CAP = 5000000;      // node cap for the inverse-cube pass
const TOTAL_CAP = 18000000;    // node cap per cube, all axes
const FALLBACK_CAP = 3000000;

let T = null;   // coordinate move tables
let P = null;   // pruning tables
let nodes = 0;  // nodes spent on the current cube
let capLimit = 0; // absolute node limit for the current axis pass
let aborted = false;
let enumLimit = Infinity; // absolute node limit for the current enumeration
let enumDone = false;     // enumeration budget exhausted (not fatal)
let tailCapAbs = Infinity; // absolute tails.length limit for the current enumeration
let forceFirst = -1;       // if >= 0, only this move may be used at depth 0
let p2Limit = Infinity;    // absolute node limit for the current phase-2 search
let p2Abort = false;       // current phase-2 search abandoned (tail skipped, not fatal)

function h1(tw, fl, sl) {
  const a = P.twistSlice[tw * 495 + sl];
  const b = P.flipSlice[fl * 495 + sl];
  const c = P.twistFlip[tw * 2048 + fl];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}
function h2(cp, ep, sp) {
  const a = P.cpSp[cp * 24 + sp];
  const b = P.epSp[ep * 24 + sp];
  return a > b ? a : b;
}

// Phase-2 IDA*: shortest phase-2 solution (as P2_MOVES indices) with length
// <= maxD2, or null. Tries depths from the heuristic bound upward. A single
// search is node-capped (P2_NODE_CAP): a failed exhaustive search is far more
// expensive than a successful one, so abandon over-budget tails.
function searchP2(cp, ep, sp, maxD2) {
  const path = [];
  p2Limit = nodes + P2_NODE_CAP;
  p2Abort = false;
  for (let d = h2(cp, ep, sp); d <= maxD2; d++) {
    const r = dfsP2(d, cp, ep, sp, -1, path);
    if (r) { p2Limit = Infinity; return r; }
    if (aborted || p2Abort) { p2Limit = Infinity; return null; }
  }
  p2Limit = Infinity;
  return null;
}
function dfsP2(depthLeft, cp, ep, sp, lastFace, path) {
  if (++nodes > capLimit) { aborted = true; return null; }
  if (nodes > p2Limit) { p2Abort = true; return null; }
  if (depthLeft === 0) return (cp === 0 && ep === 0 && sp === 0) ? path.slice() : null;
  if (h2(cp, ep, sp) > depthLeft) return null;
  for (let k = 0; k < 10; k++) {
    const m = P2_MOVES[k];
    const f = (m / 3) | 0;
    if (f === lastFace) continue;
    if (OPP[lastFace] === f && f > lastFace) continue;
    path.push(k);
    const r = dfsP2(depthLeft - 1, T.cpMove[k][cp], T.epMove[k][ep], T.spMove[k][sp], f, path);
    path.pop();
    if (r) return r;
    if (aborted) return null;
  }
  return null;
}

// Whole-cube rotations: axis 0 = identity, axis 1 = rotX (FB axis becomes UD),
// axis 2 = rotZ (RL axis becomes UD). rotFn maps (x,y,z) -> new position.
function rotX(x, y, z) { return [x, -z, y]; }
function rotZ(x, y, z) { return [-y, x, z]; }
function rotXInv(x, y, z) { return [x, z, -y]; }
function rotZInv(x, y, z) { return [y, -x, z]; }
const AXIS_ROT = [null, rotX, rotZ];
const AXIS_ROT_INV = [null, rotXInv, rotZInv];
// For each axis, mapFace[f] = original-frame face of rotated-frame face f.
const FACE_CENTER = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
function buildMapFace(axis) {
  if (axis === 0) return [0, 1, 2, 3, 4, 5];
  const inv = AXIS_ROT_INV[axis];
  const map = [];
  for (let f = 0; f < 6; f++) {
    const c = inv(...FACE_CENTER[f]);
    let found = -1;
    for (let g = 0; g < 6; g++)
      if (FACE_CENTER[g][0] === c[0] && FACE_CENTER[g][1] === c[1] && FACE_CENTER[g][2] === c[2]) found = g;
    map.push(found);
  }
  return map;
}
const AXIS_MAPFACE = [buildMapFace(0), buildMapFace(1), buildMapFace(2)];
function rotateFacelets(s, rotFn) {
  const out = s.slice();
  for (let i = 0; i < 54; i++) {
    const p = rotFn(FPOS[i * 3], FPOS[i * 3 + 1], FPOS[i * 3 + 2]);
    const n = rotFn(FNORM[i * 3], FNORM[i * 3 + 1], FNORM[i * 3 + 2]);
    const j = POSNORM_TO_IDX.get(p[0] + ',' + p[1] + ',' + p[2] + '|' + n[0] + ',' + n[1] + ',' + n[2]);
    out[j] = s[i];
  }
  return out;
}
function rotateCubie(st, axis) {
  if (axis === 0) return st;
  return fromFacelets(rotateFacelets([...toFacelets(st)], AXIS_ROT[axis]).join(''));
}
function applyMovesToCubie(st, moves) {
  let cur = st;
  for (const m of moves) cur = applyMoveCubie(cur, MOVE18[m]);
  return cur;
}

// Per-cube best (shared across axes).
let bestTotal = Infinity;
let bestMovesOrig = null; // move indices in the ORIGINAL frame

// Map a move list from an axis frame back to the original frame; if `invert`,
// the moves solve the INVERSE cube, so reverse the sequence and invert each
// move's power — that solves the original cube.
function finishMoves(moves, mapFace, invert) {
  const orig = moves.map(m => mapFace[(m / 3) | 0] * 3 + (m % 3));
  if (!invert) return orig;
  const out = new Array(orig.length);
  for (let i = 0; i < orig.length; i++) {
    const m = orig[orig.length - 1 - i];
    const p = m % 3;
    out[i] = (m - p) + (p === 0 ? 2 : p === 2 ? 0 : 1);
  }
  return out;
}
function invertCubie(st) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[st.cp[i]] = i; co[st.cp[i]] = (3 - st.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[st.ep[i]] = i; eo[st.ep[i]] = st.eo[i]; }
  return { cp, co, ep, eo };
}

// One axis pass: search for a solution with total < targetTotal (pass
// target=23 to secure any solution <= 22 first). Updates bestTotal /
// bestMovesOrig. `invert` marks a pass on the inverse cube. `full12` runs
// ONLY depth 12 with full (uncapped) enumeration — a rescue for cubes stuck
// at >= 21, where the partial d1=12 sample can miss the best tail.
function runAxis(rotInit, axis, targetTotal, axisCap, invert, full12) {
  const startNodes = nodes;
  capLimit = startNodes + axisCap;
  aborted = false;
  const tw0 = twistOf(rotInit.co), fl0 = flipOf(rotInit.eo), sl0 = sliceOf(rotInit.ep);
  const h1_0 = h1(tw0, fl0, sl0);
  const mapFace = AXIS_MAPFACE[axis];
  let d1 = full12 ? 12 : h1_0;
  const maxD1 = full12 ? 12 : (bestTotal === Infinity ? 14 : 13);
  while (d1 <= maxD1 && d1 < targetTotal) {
    if (aborted || nodes - startNodes > axisCap) break;
    // --- enumerate phase-1 solutions of length exactly d1 ---
    const tails = [];
    if (d1 <= 11 || (full12 && d1 === 12)) {
      // Cheap depths (and the full12 rescue): enumerate every tail.
      enumLimit = Infinity; enumDone = false; tailCapAbs = TAILS; forceFirst = -1;
      dfsP1(0, tw0, fl0, sl0, -1, [], d1, tails);
    } else {
      // d1 >= 12: full enumeration is ~7M nodes (d1=12) and ~10x more per
      // extra depth; split the budget evenly over the 18 first-move subtrees
      // so the tails stay diverse. Keep a reserve for the phase-2 tries:
      // enumeration that starves phase 2 finds nothing (measured 29 Nov).
      const remaining = axisCap - (nodes - startNodes);
      const enumBudget = Math.max(0, remaining - P2_RESERVE);
      const depthEnumLimit = nodes + Math.min(ENUM12_PER_FIRST * 18, enumBudget);
      for (let fm = 0; fm < 18; fm++) {
        if (aborted || nodes - startNodes > axisCap) break;
        if (nodes >= depthEnumLimit) break;
        enumLimit = Math.min(nodes + ENUM12_PER_FIRST, depthEnumLimit); enumDone = false;
        tailCapAbs = tails.length + TAILS12_PER_FIRST; forceFirst = fm;
        dfsP1(0, tw0, fl0, sl0, -1, [], d1, tails);
      }
      forceFirst = -1; tailCapAbs = TAILS; enumLimit = Infinity;
    }
    if (aborted) break;
    if (tails.length === 0) { d1++; continue; }
    // --- score tails by phase-2 heuristic; skip the depth if it cannot win ---
    const scored = [];
    let minH2 = 99;
    for (const mv of tails) {
      const g1 = applyMovesToCubie(rotInit, mv);
      const cp = cpOf(g1.cp), ep = ep8Of(g1.ep), sp = spOf(g1.ep);
      const h = h2(cp, ep, sp);
      if (h < minH2) minH2 = h;
      scored.push({ mv, cp, ep, sp, h });
    }
    if (d1 + minH2 >= bestTotal) { d1++; continue; }
    scored.sort((a, b) => a.h - b.h);
    let bestD2 = Infinity;
    const maxTries = d1 <= 10 ? P2_TRIES_LOW : P2_TRIES;
    let tried = 0;
    for (const t of scored) {
      if (aborted || nodes - startNodes > axisCap) break;
      if (tried >= maxTries) break;
      if (t.h >= bestD2) break; // sorted by h: no later tail can beat bestD2
      if (t.cp === 0 && t.ep === 0 && t.sp === 0) {
        if (d1 < bestTotal) { bestTotal = d1; bestMovesOrig = finishMoves(t.mv, mapFace, invert); }
        bestD2 = 0;
        continue;
      }
      // Bound the phase-2 depth by the live best (or the pass target while no
      // solution exists yet): an unbounded maxD2 lets one IDA* burn the whole
      // node cap re-exploring levels without ever reaching a solution.
      const limitTotal = bestTotal === Infinity ? targetTotal : bestTotal;
      const maxD2 = Math.min(limitTotal - 1 - d1, bestD2 - 1);
      if (maxD2 < t.h) continue;
      tried++;
      const p2 = searchP2(t.cp, t.ep, t.sp, maxD2);
      if (p2) {
        if (p2.length < bestD2) bestD2 = p2.length;
        const total = d1 + p2.length;
        if (total < bestTotal) {
          bestTotal = total;
          bestMovesOrig = finishMoves(t.mv.concat(p2.map(k => P2_MOVES[k])), mapFace, invert);
        }
      }
      if (aborted) break;
    }
    if (bestTotal <= d1 + 1) break; // deeper d1 cannot beat the current best
    d1++;
  }
}
function dfsP1(depth, tw, fl, sl, lastFace, path, target, tails) {
  if (tails.length >= tailCapAbs) return;
  if (++nodes > capLimit) { aborted = true; return; }
  if (nodes > enumLimit) { enumDone = true; return; }
  if (depth === target) {
    if (tw === 0 && fl === 0 && sl === 0) tails.push(path.slice());
    return;
  }
  if (h1(tw, fl, sl) > target - depth) return;
  for (let m = 0; m < 18; m++) {
    if (depth === 0 && forceFirst >= 0 && m !== forceFirst) continue;
    const f = (m / 3) | 0;
    if (f === lastFace) continue;
    if (OPP[lastFace] === f && f > lastFace) continue;
    path.push(m);
    dfsP1(depth + 1, T.twistMove[m][tw], T.flipMove[m][fl], T.sliceMove[m][sl], f, path, target, tails);
    path.pop();
    if (tails.length >= tailCapAbs || aborted || enumDone) return;
  }
}

function solveCube(faceletString) {
  const init = fromFacelets(faceletString);
  if (!init) return [];
  bestTotal = Infinity; bestMovesOrig = null;
  nodes = 0;
  // Pass 1: UD axis — secure a solution (<= 22) and improve it.
  runAxis(init, 0, 23, AXIS0_CAP, false, false);
  if (bestTotal === Infinity) {
    runAxis(init, 0, 27, FALLBACK_CAP, false, false); // last resort, practically unreachable
  }
  // Pass 2: the inverse cube (a genuinely different two-phase search space —
  // its solution, inverted, is a G1-first solution of the original).
  // NOTE (measured 29 Nov): the other two axes (forward and inverse) never
  // improved on axis 0 within node caps on any practice cube — their tails
  // have phase-2 optima > 14 while axis 0's are ~10 — so the budget goes to
  // axis 0 and its inverse instead.
  const lb = h1(twistOf(init.co), flipOf(init.eo), sliceOf(init.ep));
  if (bestTotal > lb && nodes < TOTAL_CAP) {
    const inv = invertCubie(init);
    runAxis(inv, 0, bestTotal === Infinity ? 27 : bestTotal, Math.min(AXIS_CAP, TOTAL_CAP - nodes), true, false);
  }
  // Pass 3 (rescue): cubes still stuck at >= 21 get a FULL d1=12 enumeration
  // (forward, then inverse if still stuck). Measured: the partial d1=12
  // sample can miss the best tail (i009: partial gives 21, full gives 20).
  if (bestTotal >= 21 && nodes < TOTAL_CAP) {
    runAxis(init, 0, bestTotal, Math.min(FULL12_CAP, TOTAL_CAP - nodes), false, true);
  }
  if (bestTotal >= 21 && nodes < TOTAL_CAP) {
    const inv = invertCubie(init);
    runAxis(inv, 0, bestTotal, Math.min(FULL12_CAP, TOTAL_CAP - nodes), true, true);
  }
  if (!bestMovesOrig) return [];
  return bestMovesOrig;
}

// ---------------------------------------------------------------- main I/O
function main() {
  T = buildCoordMoveTables();
  P = buildPruning(T);
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  for (const id of readdirSync(I).sort()) {
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const moves = solveCube(facelets);
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), moves.map(m => MOVE_NAMES[m]).join(' ') + '\n');
    console.error(`${id}: ${moves.length} moves, nodes=${nodes}`);
  }
}
main();
