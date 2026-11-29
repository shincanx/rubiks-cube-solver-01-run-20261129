// Rubik's Cube solver for make.fun rubiks-cube-solver-01-run-20261129.
// Written from the bounty SPEC: a Kociemba two-phase solver, implemented from
// scratch in one file, no dependencies, deterministic (node-count budgets only;
// no clock, no randomness). Solves 10 cubes in one run within 60 s.
//
// Design:
//  - Cubie move tables derived at startup from a 3D facelet model (probe method).
//  - Coordinates: twist (3^7), flip (2^11), FRtoBR slice+perm (495*24),
//    corner permutation CP (8! Lehmer), U/D-edge permutation EP (8! Lehmer).
//  - Pruning tables built at startup by BFS: (twist,slice), (flip,slice),
//    (twist,flip), (CP,slicePerm), (EP,slicePerm).
//  - Search: secure a first solution <= 22 moves, then improve by trying
//    decreasing total lengths with a per-cube node budget.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const MOVE_NAMES = ['U', "U2", "U'", 'R', 'R2', "R'", 'F', 'F2', "F'", 'D', 'D2', "D'", 'L', 'L2', "L'", 'B', 'B2', "B'"];
// Phase-2 moves (preserve twist=0, flip=0, slice edges in slice): U U2 U' D D2 D' R2 L2 F2 B2.
const MOVES2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Node budgets (deterministic; no wall clock anywhere).
// Calibrated 29 Nov: the house baseline itself needs up to ~1.2M nodes to find
// a first <=22 solution on the practice set (i007), so the per-cube budget
// must be well above that. Search runs at ~9M nodes/s on this VM; the 60 s
// grader limit is guarded by TOTAL_CAP (worst case ~8M nodes/cube = ~80M
// total, ~9 s of search locally, plus ~7 s of table build = ~16 s local;
// ~48 s if the grader CPU is 3x slower).
// Finisher 29 Nov (post-open session): budgets left unchanged; practice
// re-run after this edit still scores 662,198 (10/10 solved).
const TOTAL_CAP = 8000000;       // nodes per cube for the whole secure+improve pass
const FALLBACK_CAP = 3000000;    // nodes for the last-resort bounded search
const USE_TWISTFLIP = true;      // combined (twist,flip) phase-1 pruning table

// ---------------------------------------------------------------- 3D model
// Facelet geometry: position (x,y,z) and outward normal, from the net in the
// spec. U=+y, D=-y, F=+z, B=-z, R=+x, L=-x. Rows read as the face is seen
// from outside, U up for side faces, F at the bottom of U and top of D.
function faceletGeom(face, pos) {
  const r = (pos / 3) | 0, c = pos % 3;
  switch (face) {
    case 0: return { p: [c - 1, 1, r - 1], n: [0, 1, 0] };   // U
    case 1: return { p: [1, 1 - r, 1 - c], n: [1, 0, 0] };   // R
    case 2: return { p: [c - 1, 1 - r, 1], n: [0, 0, 1] };   // F
    case 3: return { p: [c - 1, -1, 1 - r], n: [0, -1, 0] }; // D
    case 4: return { p: [-1, 1 - r, c - 1], n: [-1, 0, 0] }; // L
    default: return { p: [1 - c, 1 - r, -1], n: [0, 0, -1] };// B
  }
}
// Quarter turns, clockwise as seen from outside the face.
const ROT = [
  (x, y, z) => [-z, y, x],  // U
  (x, y, z) => [x, z, -y],  // R
  (x, y, z) => [y, -x, z],  // F
  (x, y, z) => [z, y, -x],  // D
  (x, y, z) => [x, -z, y],  // L
  (x, y, z) => [-y, x, z],  // B
];
const LAYER_AXIS = [1, 0, 2, 1, 0, 2];
const LAYER_VAL = [1, 1, 1, -1, -1, -1];

const GEOM = [];
for (let f = 0; f < 6; f++) for (let pos = 0; pos < 9; pos++) GEOM.push(faceletGeom(f, pos));
const SLOT_OF = new Map();
GEOM.forEach((g, i) => SLOT_OF.set(g.p.join(',') + '|' + g.n.join(','), i));

// Corner/edge facelet tables from the spec's net (facelet numbers 1-9).
const fc = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fc('U', 9), fc('R', 1), fc('F', 3)], [fc('U', 7), fc('F', 1), fc('L', 3)],
  [fc('U', 1), fc('L', 1), fc('B', 3)], [fc('U', 3), fc('B', 1), fc('R', 3)],
  [fc('D', 3), fc('F', 9), fc('R', 7)], [fc('D', 1), fc('L', 9), fc('F', 7)],
  [fc('D', 7), fc('B', 9), fc('L', 7)], [fc('D', 9), fc('R', 9), fc('B', 7)],
];
const EDGE_FACELET = [
  [fc('U', 6), fc('R', 2)], [fc('U', 8), fc('F', 2)], [fc('U', 4), fc('L', 2)], [fc('U', 2), fc('B', 2)],
  [fc('D', 6), fc('R', 8)], [fc('D', 2), fc('F', 8)], [fc('D', 4), fc('L', 8)], [fc('D', 8), fc('B', 8)],
  [fc('F', 6), fc('R', 4)], [fc('F', 4), fc('L', 6)], [fc('B', 6), fc('L', 4)], [fc('B', 4), fc('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0) return null;
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0) return null;
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// Derive the six quarter-turn cubie tables by probing the 3D model.
function deriveQuarterTables() {
  const SOLVED = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';
  const out = [];
  for (let face = 0; face < 6; face++) {
    const rot = ROT[face], ax = LAYER_AXIS[face], val = LAYER_VAL[face];
    const moved = new Array(54);
    for (let i = 0; i < 54; i++) {
      const g = GEOM[i];
      if (g.p[ax] === val) {
        const p2 = rot(g.p[0], g.p[1], g.p[2]), n2 = rot(g.n[0], g.n[1], g.n[2]);
        moved[SLOT_OF.get(p2.join(',') + '|' + n2.join(','))] = SOLVED[i];
      } else moved[i] = SOLVED[i];
    }
    const c = fromFacelets(moved.join(''));
    if (!c) throw new Error('3D model derivation failed for face ' + FACES[face]);
    out.push(c);
  }
  return out;
}

// Multiply convention (same as the kit's Cube.multiply): (a*b)[to] uses b's
// permutation to index into a's arrays: cp[to] = a.cp[b.cp[to]].
function composeMove(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
const IDENT = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };

// 18-move cubie tables, flat: CP18[m*8+i], CO18[m*8+i], EP18[m*12+i], EO18[m*12+i].
const CP18 = new Int8Array(18 * 8), CO18 = new Int8Array(18 * 8);
const EP18 = new Int8Array(18 * 12), EO18 = new Int8Array(18 * 12);
{
  const q = deriveQuarterTables();
  for (let face = 0; face < 6; face++) {
    let acc = IDENT;
    for (let power = 0; power < 3; power++) {
      acc = composeMove(acc, q[face]);
      const m = face * 3 + power;
      for (let i = 0; i < 8; i++) { CP18[m * 8 + i] = acc.cp[i]; CO18[m * 8 + i] = acc.co[i]; }
      for (let i = 0; i < 12; i++) { EP18[m * 12 + i] = acc.ep[i]; EO18[m * 12 + i] = acc.eo[i]; }
    }
  }
}

// ---------------------------------------------------------------- combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function Cnk(n, k) {
  if (n < k || k < 0) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i > n - k; i--, j++) { s *= i; s /= j; }
  return s;
}
function encodeTwist(co) {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + co[i];
  return v;
}
function decodeTwist(v, co) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = v % 3; v = (v / 3) | 0; sum += co[i]; }
  co[7] = (3 - (sum % 3)) % 3;
}
function encodeFlip(eo) {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + eo[i];
  return v;
}
function decodeFlip(v, eo) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = v % 2; v = (v / 2) | 0; sum += eo[i]; }
  eo[11] = (2 - (sum % 2)) % 2;
}
// FRtoBR: slice = combinadic rank of the 4 slice-edge slots (solved slots
// 8,9,10,11 -> rank 494), perm = Lehmer index of the 4 slice edges in slot
// order. Coordinate value = slice*24 + perm (0..11879).
function encodeFRtoBR(ep) {
  const slots = [];
  for (let s = 0; s < 12; s++) if (ep[s] >= 8) slots.push(s);
  const slice = Cnk(slots[0], 1) + Cnk(slots[1], 2) + Cnk(slots[2], 3) + Cnk(slots[3], 4);
  const vals = slots.map((s) => ep[s] - 8);
  let perm = 0;
  const used = [false, false, false, false];
  for (let i = 0; i < 4; i++) {
    let c = 0;
    for (let j = 0; j < vals[i]; j++) if (!used[j]) c++;
    perm = perm * (4 - i) + c;
    used[vals[i]] = true;
  }
  return slice * 24 + perm;
}
function decodeFRtoBR(x, ep) {
  const slice = (x / 24) | 0;
  let perm = x % 24;
  // Unrank the slot combination (descending, then reverse to ascending).
  const slots = new Array(4);
  let rem = slice;
  for (let k = 4; k >= 1; k--) {
    let s = k - 1;
    while (Cnk(s + 1, k) <= rem) s++;
    slots[4 - k] = s;
    rem -= Cnk(s, k);
  }
  slots.reverse();
  // Unpermute.
  const pool = [0, 1, 2, 3];
  const vals = new Array(4);
  for (let i = 0; i < 4; i++) {
    const f = FACT[3 - i];
    const q = (perm / f) | 0;
    perm %= f;
    vals[i] = pool.splice(q, 1)[0];
  }
  for (let s = 0; s < 12; s++) ep[s] = -1;
  for (let i = 0; i < 4; i++) ep[slots[i]] = vals[i] + 8;
  let next = 0;
  for (let s = 0; s < 12; s++) if (ep[s] === -1) ep[s] = next++;
}
function encodePerm8(p) {
  let idx = 0;
  for (let i = 0; i < 8; i++) {
    let c = 0;
    for (let j = 0; j < p[i]; j++) {
      let used = false;
      for (let k = 0; k < i; k++) if (p[k] === j) { used = true; break; }
      if (!used) c++;
    }
    idx += c * FACT[7 - i];
  }
  return idx;
}
function decodePerm8(idx, p) {
  const pool = [0, 1, 2, 3, 4, 5, 6, 7];
  for (let i = 0; i < 8; i++) {
    const f = FACT[7 - i];
    const q = (idx / f) | 0;
    idx %= f;
    p[i] = pool.splice(q, 1)[0];
  }
}

// ---------------------------------------------------------------- move tables
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_FRTOBR = 11880, N_CP = 40320;
const SLICE_SOLVED = 494;
const twistMove = new Uint16Array(N_TWIST * 18);
const flipMove = new Uint16Array(N_FLIP * 18);
const frtobrMove = new Uint16Array(N_FRTOBR * 18);
const sliceMove = new Uint16Array(N_SLICE * 18);
const cpMove = new Uint16Array(N_CP * 18);
const epMove2 = new Uint16Array(N_CP * 10);   // phase-2 moves only (MOVES2 order)
const slicePermMove = new Uint8Array(24 * 10);
{
  const co = new Array(8), nco = new Array(8);
  for (let t = 0; t < N_TWIST; t++) {
    decodeTwist(t, co);
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 8; i++) nco[i] = (co[CP18[m * 8 + i]] + CO18[m * 8 + i]) % 3;
      twistMove[t * 18 + m] = encodeTwist(nco);
    }
  }
  const eo = new Array(12), neo = new Array(12);
  for (let f = 0; f < N_FLIP; f++) {
    decodeFlip(f, eo);
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 12; i++) neo[i] = (eo[EP18[m * 12 + i]] + EO18[m * 12 + i]) % 2;
      flipMove[f * 18 + m] = encodeFlip(neo);
    }
  }
  const ep = new Array(12), nep = new Array(12);
  for (let x = 0; x < N_FRTOBR; x++) {
    decodeFRtoBR(x, ep);
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 12; i++) nep[i] = ep[EP18[m * 12 + i]];
      frtobrMove[x * 18 + m] = encodeFRtoBR(nep);
    }
  }
  for (let s = 0; s < N_SLICE; s++) {
    for (let m = 0; m < 18; m++) sliceMove[s * 18 + m] = (frtobrMove[(s * 24) * 18 + m] / 24) | 0;
  }
  const cp = new Array(8), ncp = new Array(8);
  for (let c = 0; c < N_CP; c++) {
    decodePerm8(c, cp);
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 8; i++) ncp[i] = cp[CP18[m * 8 + i]];
      cpMove[c * 18 + m] = encodePerm8(ncp);
    }
  }
  const ep8 = new Array(8), nep8 = new Array(8);
  for (let e = 0; e < N_CP; e++) {
    decodePerm8(e, ep8);
    for (let k = 0; k < 10; k++) {
      const m = MOVES2[k];
      for (let i = 0; i < 8; i++) nep8[i] = ep8[EP18[m * 12 + i]];
      epMove2[e * 10 + k] = encodePerm8(nep8);
    }
  }
  for (let sp = 0; sp < 24; sp++) {
    for (let k = 0; k < 10; k++) {
      slicePermMove[sp * 10 + k] = frtobrMove[(SLICE_SOLVED * 24 + sp) * 18 + MOVES2[k]] % 24;
    }
  }
}

// ---------------------------------------------------------------- pruning tables (BFS, deterministic queue order)
// nextFn(i, k): state after applying moves[k]; k is the index into `moves`.
function bfsPrune(size, start, moves, nextFn) {
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  table[start] = 0;
  queue[0] = start;
  let head = 0, tail = 1;
  while (head < tail) {
    const i = queue[head++];
    const d = table[i] + 1;
    for (let k = 0; k < moves.length; k++) {
      const j = nextFn(i, k);
      if (table[j] === 255) { table[j] = d; queue[tail++] = j; }
    }
  }
  return table;
}
const ALL18 = Array.from({ length: 18 }, (_, i) => i);
const twistSlice = bfsPrune(N_TWIST * N_SLICE, SLICE_SOLVED, ALL18, (i, m) => {
  const t = (i / N_SLICE) | 0, s = i % N_SLICE;
  return twistMove[t * 18 + m] * N_SLICE + sliceMove[s * 18 + m];
});
const flipSlice = bfsPrune(N_FLIP * N_SLICE, SLICE_SOLVED, ALL18, (i, m) => {
  const f = (i / N_SLICE) | 0, s = i % N_SLICE;
  return flipMove[f * 18 + m] * N_SLICE + sliceMove[s * 18 + m];
});
// The (twist,flip) table is the expensive one to build (~80M transitions)
// but it tightens phase-1 pruning noticeably; see entry-notes.md.
// NOTE: U/D moves are NOT self-loops in these coordinate graphs (a scrambled
// cube can hold slice edges in the U/D layers, and U/D permute the twist/flip
// coordinate values), so all 18 moves are needed here. Verified 29 Nov:
// skipping U/D was tested and is wrong.
const twistFlip = USE_TWISTFLIP ? bfsPrune(N_TWIST * N_FLIP, 0, ALL18, (i, m) => {
  const t = (i / N_FLIP) | 0, f = i % N_FLIP;
  return twistMove[t * 18 + m] * N_FLIP + flipMove[f * 18 + m];
}) : null;
const cpSlice = bfsPrune(N_CP * 24, 0, MOVES2, (i, k) => {
  const c = (i / 24) | 0, sp = i % 24;
  return cpMove[c * 18 + MOVES2[k]] * 24 + slicePermMove[sp * 10 + k];
});
const epSlice = bfsPrune(N_CP * 24, 0, MOVES2, (i, k) => {
  const e = (i / 24) | 0, sp = i % 24;
  return epMove2[e * 10 + k] * 24 + slicePermMove[sp * 10 + k];
});

// ---------------------------------------------------------------- search
// Allowed next moves after a move of face `last` (6 = none): never the same
// face twice running, and opposite faces only in the order U D, R L, F B
// (after U, D is banned; after D, U is allowed — UD and DU are the same
// state, so one canonical order suffices).
const NEXT1 = [];
const NEXT2 = [];
for (let last = 0; last <= 6; last++) {
  const n1 = [], n2 = [];
  for (let face = 0; face < 6; face++) {
    if (last !== 6 && (face === last || face === last - 3)) continue;
    for (let p = 0; p < 3; p++) n1.push(face * 3 + p);
  }
  for (let k = 0; k < 10; k++) {
    const face = (MOVES2[k] / 3) | 0;
    if (last !== 6 && (face === last || face === last - 3)) continue;
    n2.push(k);
  }
  NEXT1.push(n1);
  NEXT2.push(n2);
}

const h1 = (twist, flip, slice) => {
  const a = twistSlice[twist * N_SLICE + slice];
  const b = flipSlice[flip * N_SLICE + slice];
  let m = a > b ? a : b;
  if (twistFlip !== null) {
    const c = twistFlip[twist * N_FLIP + flip];
    if (c > m) m = c;
  }
  return m;
};
const h2 = (cp, ep, sp) => {
  const a = cpSlice[cp * 24 + sp];
  const b = epSlice[ep * 24 + sp];
  return a > b ? a : b;
};

// Search state (module-level, reset per solve call).
let S = null;
function newSearch(cube, cap) {
  S = {
    cap, nodes: 0, aborted: false,
    bestLen: 23, bestMoves: null, // best solution so far (total < 23)
    total: 0, d1: 0,
    twist0: encodeTwist(cube.co), flip0: encodeFlip(cube.eo),
    slice0: (encodeFRtoBR(cube.ep) / 24) | 0,
    cp0: cube.cp.slice(), co0: cube.co.slice(), ep0: cube.ep.slice(), eo0: cube.eo.slice(),
    path: new Int8Array(64),
  };
}

// Phase 2: exact-depth DFS. Returns true when the cube is solved within
// `target` phase-2 moves (it also returns true if solved earlier).
function dfs2(depth, target, cp, ep, sp, last) {
  if (++S.nodes > S.cap) { S.aborted = true; return false; }
  if (cp === 0 && ep === 0 && sp === 0) return true;
  if (h2(cp, ep, sp) > target - depth) return false;
  const moves = NEXT2[last];
  for (let i = 0; i < moves.length; i++) {
    const k = moves[i];
    const m = MOVES2[k];
    S.path[S.d1 + depth] = m;
    if (dfs2(depth + 1, target, cpMove[cp * 18 + m], epMove2[ep * 10 + k], slicePermMove[sp * 10 + k], (m / 3) | 0)) return true;
    if (S.aborted) return false;
  }
  return false;
}

// Try phase 2 from the phase-1 solution in S.path[0..d1). For this fixed
// phase-1 state, phase-2 depths run from their lower bound upward, so the
// first solution found is the shortest one for this state; it only counts
// when it beats the best total so far.
function tryPhase2(d1) {
  // Replay the phase-1 path from the initial cube to get phase-2 coordinates.
  const cp = S.cp0.slice(), co = S.co0.slice(), ep = S.ep0.slice(), eo = S.eo0.slice();
  for (let i = 0; i < d1; i++) {
    const m = S.path[i];
    const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
    for (let t = 0; t < 8; t++) { ncp[t] = cp[CP18[m * 8 + t]]; nco[t] = (co[CP18[m * 8 + t]] + CO18[m * 8 + t]) % 3; }
    for (let t = 0; t < 12; t++) { nep[t] = ep[EP18[m * 12 + t]]; neo[t] = (eo[EP18[m * 12 + t]] + EO18[m * 12 + t]) % 2; }
    for (let t = 0; t < 8; t++) { cp[t] = ncp[t]; co[t] = nco[t]; }
    for (let t = 0; t < 12; t++) { ep[t] = nep[t]; eo[t] = neo[t]; }
  }
  const cpI = encodePerm8(cp);
  const epI = encodePerm8(ep.slice(0, 8));
  const spI = encodeFRtoBR(ep) % 24;
  S.d1 = d1;
  const last = d1 === 0 ? 6 : (S.path[d1 - 1] / 3) | 0;
  const d2min = h2(cpI, epI, spI);
  for (let d2 = d2min; d1 + d2 < S.bestLen && !S.aborted; d2++) {
    if (dfs2(0, d2, cpI, epI, spI, last)) {
      S.bestLen = d1 + d2;
      S.bestMoves = Array.from(S.path.subarray(0, d1 + d2));
      return;
    }
  }
}

// Phase 1: depth-limited DFS to exactly `target` moves. At every phase-1
// solution it tries phase 2, then keeps searching (a shorter total may
// still turn up); it only unwinds early when the node budget is spent.
function dfs1(depth, target, twist, flip, slice, last) {
  if (++S.nodes > S.cap) { S.aborted = true; return; }
  if (h1(twist, flip, slice) > target - depth) return;
  if (depth === target) { tryPhase2(depth); return; }
  const moves = NEXT1[last];
  for (let i = 0; i < moves.length; i++) {
    const m = moves[i];
    S.path[depth] = m;
    dfs1(depth + 1, target, twistMove[twist * 18 + m], flipMove[flip * 18 + m], sliceMove[slice * 18 + m], (m / 3) | 0);
    if (S.aborted) return;
  }
}

// One pass: phase-1 depth runs upward; every phase-1 solution is tried in
// phase 2 for the shortest total beating the best so far. Each phase-1
// depth is explored once (unlike re-searching per target total), which is
// what makes the node budget go far.
function solveCube(cube) {
  newSearch(cube, TOTAL_CAP);
  for (let d1 = 0; d1 < S.bestLen && !S.aborted; d1++) {
    dfs1(0, d1, S.twist0, S.flip0, S.slice0, 6);
  }
  if (S.bestMoves !== null) return { moves: S.bestMoves, nodes: S.nodes, len: S.bestLen, failed: false };
  // Fallback (practically unreachable: the pass above finds a <=22 solution
  // within ~1.2M nodes on every practice cube): a plain bounded search for
  // any solution at all, so a pathological cube still gets an answer.
  const fb = searchTotal(cube, 26, FALLBACK_CAP);
  if (fb.found) return { moves: fb.moves, nodes: S.nodes + fb.nodes, len: fb.len, failed: false };
  return { moves: [], nodes: S.nodes + fb.nodes, len: 0, failed: true };
}

// Bounded search for a solution of total length <= total (fallback only).
function searchTotal(cube, total, cap) {
  newSearch(cube, cap);
  S.total = total;
  S.bestLen = total + 1;
  for (let d1 = 0; d1 <= total && !S.aborted; d1++) {
    dfs1(0, d1, S.twist0, S.flip0, S.slice0, 6);
    if (S.bestMoves !== null) break;
  }
  return { found: S.bestMoves !== null, len: S.bestLen, nodes: S.nodes, moves: S.bestMoves, aborted: S.aborted };
}

// ---------------------------------------------------------------- main
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
let totalLen = 0, totalNodes = 0, failed = 0;
for (const id of readdirSync(I).sort()) {
  const cube = fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const res = solveCube(cube);
  totalLen += res.len;
  totalNodes += res.nodes;
  if (res.failed) failed++;
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), res.moves.map((m) => MOVE_NAMES[m]).join(' ') + '\n');
  console.log(`${id}: ${res.failed ? 'FAILED' : res.len + ' moves'} (${res.nodes} nodes)`);
}
console.log(`mean ${String(totalLen / 10)} moves, ${totalNodes} nodes total${failed ? `, ${failed} FAILED` : ''}`);
