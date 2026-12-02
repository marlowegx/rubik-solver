// Rubik's Cube solver — Kociemba two-phase search, tuned by measurement.
//
// Design (written for rubiks-cube-solver-01-run-20261129):
//   * Cubie model exactly as the competition subject defines it: corners
//     URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB and edges UR,UF,UL,UB,DR,DF,DL,DB,
//     FR,FL,BL,BR; a state is (cp, co, ep, eo); move m = face*3 + power-1
//     with faces ordered U,R,F,D,L,B and power 1,2,3 quarter turns.
//   * Phase 1 reduces (twist, flip, slice position) to the subgroup G1.
//     Its IDA* is pruned by three merged BFS tables: (twist x slice),
//     (flip x slice), and (twist x flip) — the third one captures the
//     twist/flip coupling the slice tables lose, and in measurement it
//     cut deep-level enumeration cost by roughly 2.5x. Children are
//     visited in order of child heuristic. The phase-2 coordinates of a
//     leaf are recovered by replaying the move path on the start
//     permutations (leaves are rare; tracking permutations at every node
//     is not worth its cost).
//   * Phase 2 finishes inside G1 with a bounded DFS over (corner perm,
//     UD-edge perm, slice perm), pruned by (perm x slice) tables,
//     children ordered by child heuristic, plus an open-addressing
//     transposition table whose epoch survives across all attempts of a
//     frame, so refutations stay valid from one attempt to the next.
//   * Search structure per frame: Phase A sweeps phase-1 depth upward,
//     each leaf running an IDA* phase 2, until a first solution lands;
//     Phase B then sweeps exact phase-1 depths again with every leaf
//     attempting to beat the incumbent by one move. Only strictly
//     shorter solutions are accepted.
//   * The search runs in four frames: the three choices of U/D axis
//     (whole-cube rotations of the facelet string, colours relabelled)
//     plus the inverse cube on the main axis. Frames share one node
//     pool for the whole input set; each cube's endowment is its fair
//     share of what remains, split across frames by fixed weights, and
//     unspent nodes roll forward to later cubes. All budgets are node
//     counts, never clocks, so two executions of the program produce
//     byte-identical output.

import { readFileSync, writeFileSync, mkdirSync, readdirSync } from 'node:fs';

// ---------------------------------------------------------------- cubie model

const FACE_NAME = 'URFDLB';

// The six clockwise quarter turns as cubie transforms (subject definition).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// Transform cubes for all 18 moves: TM[m] applied to a state s as s * TM[m].
const TM = [];
for (let face = 0; face < 6; face++) {
  let acc = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
  for (let p = 0; p < 3; p++) {
    acc = mulCubie(acc, BASIC[face]);
    TM.push(acc);
  }
}

// s * m on cubies, returned as a fresh object (used at setup time only).
function mulCubie(s, m) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { const f = m.cp[i]; cp[i] = s.cp[f]; co[i] = (s.co[f] + m.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const f = m.ep[i]; ep[i] = s.ep[f]; eo[i] = (s.eo[f] + m.eo[i]) & 1; }
  return { cp, co, ep, eo };
}

const moveName = (m) => FACE_NAME[(m / 3) | 0] + ['', '2', "'"][m % 3];
const invMove = (m) => { const r = m % 3; return m - r + (r === 1 ? 1 : 2 - r); };

// ------------------------------------------------------------ facelet parsing

// Facelet indices of each corner (U/D sticker first) and edge (prime first),
// in the subject's net: faces U,R,F,D,L,B, nine stickers each, row by row.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Parse a 54-letter facelet string into a cubie state, or null if invalid.
function parseFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const want = s[CORNER_FACELET[i][ori]] + s[CORNER_FACELET[i][(ori + 1) % 3]] + s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.indexOf(want);
    if (j < 0) return null;
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.indexOf(a + b), o = 0;
    if (j < 0) { j = EDGE_COLOR.indexOf(b + a); o = 1; }
    if (j < 0) return null;
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------- coordinates

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const BINOM = [];
for (let n = 0; n <= 12; n++) { BINOM.push([]); for (let k = 0; k <= 4; k++) BINOM[n][k] = (k === 0) ? 1 : (n < k ? 0 : BINOM[n - 1][k - 1] + BINOM[n - 1][k]); }

function twistOf(co) { let v = 0; for (let i = 0; i < 7; i++) v = v * 3 + co[i]; return v; }
function flipOf(eo) { let v = 0; for (let i = 0; i < 11; i++) v = v * 2 + eo[i]; return v; }

// Positions (ascending) of the four slice edges (values 8..11) in ep.
function slicePositions(ep) {
  const p = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  return p;
}
function combOf(ep) {
  const p = slicePositions(ep);
  return BINOM[p[0]][1] + BINOM[p[1]][2] + BINOM[p[2]][3] + BINOM[p[3]][4];
}
function slicePermOf(ep) {
  const p = slicePositions(ep);
  const a = [ep[p[0]] - 8, ep[p[1]] - 8, ep[p[2]] - 8, ep[p[3]] - 8];
  return permRank4(a);
}
function frtobrOf(ep) { return combOf(ep) * 24 + slicePermOf(ep); }

function permRank(a) { // Lehmer rank of a permutation array of distinct values 0..n-1 (values as given)
  const n = a.length; let rank = 0;
  for (let i = 0; i < n; i++) { let c = 0; for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++; rank += c * FACT[n - 1 - i]; }
  return rank;
}
function permRank4(a) {
  let r = 0;
  r += ((a[1] < a[0] ? 1 : 0) + (a[2] < a[0] ? 1 : 0) + (a[3] < a[0] ? 1 : 0)) * 6;
  r += ((a[2] < a[1] ? 1 : 0) + (a[3] < a[1] ? 1 : 0)) * 2;
  r += (a[3] < a[2] ? 1 : 0);
  return r;
}
function permUnrank(rank, n) {
  const a = new Array(n), used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) {
    let c = (rank / FACT[n - 1 - i]) | 0; rank -= c * FACT[n - 1 - i];
    for (let v = 0; v < n; v++) { if (used[v]) continue; if (c === 0) { a[i] = v; used[v] = true; break; } c--; }
  }
  return a;
}
function combUnrank(idx) { // inverse of combOf: the 4 ascending slice positions
  const p = [0, 0, 0, 0];
  for (let k = 4; k >= 1; k--) {
    let n = k - 1; while (BINOM[n + 1][k] <= idx) n++;
    p[k - 1] = n; idx -= BINOM[n][k];
  }
  return p;
}

// ------------------------------------------------------- coordinate move tables
//
// Each table is built from representative cubie states: for every coordinate
// value, build one state carrying it, apply every move with the cubie
// multiply, and read the new coordinate back. No hand-derived transition
// tables anywhere, so the tables cannot drift from the cubie model above.

const G1_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2

function buildTables() {
  const T = {};
  // twistMove[twist*18 + m]
  {
    const tab = new Uint16Array(2187 * 18);
    const co = new Array(8);
    for (let v = 0; v < 2187; v++) {
      let x = v, sum = 0;
      for (let i = 6; i >= 0; i--) { co[i] = x % 3; x = (x / 3) | 0; sum += co[i]; }
      co[7] = (3 - (sum % 3)) % 3;
      for (let m = 0; m < 18; m++) {
        const tm = TM[m], nc = new Array(8);
        for (let i = 0; i < 8; i++) nc[i] = (co[tm.cp[i]] + tm.co[i]) % 3;
        tab[v * 18 + m] = twistOf(nc);
      }
    }
    T.twistMove = tab;
  }
  // flipMove[flip*18 + m]
  {
    const tab = new Uint16Array(2048 * 18);
    const eo = new Array(12);
    for (let v = 0; v < 2048; v++) {
      let sum = 0;
      for (let i = 10; i >= 0; i--) { eo[i] = (v >> (10 - i)) & 1; sum += eo[i]; }
      eo[11] = sum & 1;
      for (let m = 0; m < 18; m++) {
        const tm = TM[m], ne = new Array(12);
        for (let i = 0; i < 12; i++) ne[i] = (eo[tm.ep[i]] + tm.eo[i]) & 1;
        tab[v * 18 + m] = flipOf(ne);
      }
    }
    T.flipMove = tab;
  }
  // frtobrMove[frtobr*18 + m] and combMove[comb*18 + m]
  {
    const tab = new Uint16Array(11880 * 18);
    const combTab = new Uint16Array(495 * 18);
    for (let v = 0; v < 11880; v++) {
      const comb = (v / 24) | 0, perm = permUnrank(v % 24, 4);
      const pos = combUnrank(comb);
      const ep = new Array(12);
      let ud = 0;
      for (let i = 0; i < 12; i++) ep[i] = -1;
      for (let k = 0; k < 4; k++) ep[pos[k]] = 8 + perm[k];
      for (let i = 0; i < 12; i++) if (ep[i] < 0) ep[i] = ud++;
      for (let m = 0; m < 18; m++) {
        const tm = TM[m], ne = new Array(12);
        for (let i = 0; i < 12; i++) ne[i] = ep[tm.ep[i]];
        tab[v * 18 + m] = frtobrOf(ne);
      }
      if (v % 24 === 0) for (let m = 0; m < 18; m++) combTab[comb * 18 + m] = (tab[v * 18 + m] / 24) | 0;
    }
    T.frtobrMove = tab; T.combMove = combTab;
  }
  // Phase-2 tables, G1 moves only, indexed [coord*10 + gi].
  {
    const cpTab = new Uint16Array(40320 * 10);
    for (let v = 0; v < 40320; v++) {
      const cp = permUnrank(v, 8);
      for (let gi = 0; gi < 10; gi++) {
        const tm = TM[G1_MOVES[gi]], nc = new Array(8);
        for (let i = 0; i < 8; i++) nc[i] = cp[tm.cp[i]];
        cpTab[v * 10 + gi] = permRank(nc);
      }
    }
    T.cpermMove = cpTab;
    const epTab = new Uint16Array(40320 * 10);
    for (let v = 0; v < 40320; v++) {
      const ud = permUnrank(v, 8);
      const ep = [ud[0], ud[1], ud[2], ud[3], ud[4], ud[5], ud[6], ud[7], 8, 9, 10, 11];
      for (let gi = 0; gi < 10; gi++) {
        const tm = TM[G1_MOVES[gi]], ne = new Array(12);
        for (let i = 0; i < 12; i++) ne[i] = ep[tm.ep[i]];
        epTab[v * 10 + gi] = permRank(ne.slice(0, 8));
      }
    }
    T.epermMove = epTab;
    const spTab = new Uint8Array(24 * 10);
    for (let v = 0; v < 24; v++) {
      const perm = permUnrank(v, 4);
      const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8 + perm[0], 8 + perm[1], 8 + perm[2], 8 + perm[3]];
      for (let gi = 0; gi < 10; gi++) {
        const tm = TM[G1_MOVES[gi]], ne = new Array(12);
        for (let i = 0; i < 12; i++) ne[i] = ep[tm.ep[i]];
        spTab[v * 10 + gi] = slicePermOf(ne);
      }
    }
    T.slicePermMove = spTab;
  }
  return T;
}

// BFS distance tables over coordinate pairs. dist holds 255 for unreached.
function bfsPairs(sizeA, sizeB, rootA, rootB, moveA, moveB, moves, strideA) {
  const dist = new Uint8Array(sizeA * sizeB).fill(255);
  const queue = new Int32Array(sizeA * sizeB);
  let qh = 0, qt = 0;
  const start = rootA * sizeB + rootB;
  dist[start] = 0;
  queue[qt++] = start;
  while (qh < qt) {
    const st = queue[qh++], a = (st / sizeB) | 0, b = st - a * sizeB;
    const nd = dist[st] + 1;
    for (let mi = 0; mi < moves.length; mi++) {
      const ns = moveA[a * strideA + mi] * sizeB + moveB[b * strideA + mi];
      if (dist[ns] === 255) { dist[ns] = nd; queue[qt++] = ns; }
    }
  }
  return dist;
}

function buildPruning(T) {
  const P = {};
  const allMoves = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
  const idx18 = allMoves; // move tables above are indexed by move number directly
  // (twist, comb): moves act through twistMove / combMove with stride 18.
  P.twistComb = bfsPairs(2187, 495, 0, 494, T.twistMove, T.combMove, idx18, 18);
  P.flipComb = bfsPairs(2048, 495, 0, 494, T.flipMove, T.combMove, idx18, 18);
  // The (twist, flip) projection as well: it captures the coupling between
  // the two orientation coordinates that the slice-merged tables lose, and
  // measurably shrinks the phase-1 tree at the deep levels.
  P.twistFlip = bfsPairs(2187, 2048, 0, 0, T.twistMove, T.flipMove, idx18, 18);
  // Phase-2 pairs use G1 move slots 0..9 with stride 10.
  const idx10 = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9];
  P.cpermSlice = bfsPairs(40320, 24, 0, 0, T.cpermMove, T.slicePermMove, idx10, 10);
  P.epermSlice = bfsPairs(40320, 24, 0, 0, T.epermMove, T.slicePermMove, idx10, 10);
  return P;
}

// ------------------------------------------------------------------- searching
//
// One solver object carries the tables, the path stacks, the incumbent and
// the node accounting. Everything is counted in expanded nodes; nothing in
// here reads a clock, so budgets are exact and reproducible.

const TT_BITS = 21, TT_SIZE = 1 << TT_BITS, TT_MASK = TT_SIZE - 1;

function makeSolver(T, P) {
  const S = {
    T, P,
    nodes: 0, budget: 0, aborted: false,
    bestLen: Infinity, bestMoves: null,
    startCubie: null,
    ttKey: new Float64Array(TT_SIZE), ttDepth: new Int16Array(TT_SIZE),
    ttEpoch: new Int32Array(TT_SIZE), epoch: 0,
    twSt: new Int32Array(48), flSt: new Int32Array(48), frSt: new Int32Array(48),
    mv1: new Int32Array(48), mv2: new Int32Array(48),
    attemptNodes: 0, attemptCap: 0, attemptAborted: false,
  };
  S.c1 = []; S.h1b = []; S.c2 = []; S.h2b = [];
  for (let d = 0; d < 48; d++) { S.c1.push(new Int32Array(18)); S.h1b.push(new Int32Array(18)); S.c2.push(new Int32Array(10)); S.h2b.push(new Int32Array(10)); }
  S.scp = new Uint8Array(8); S.sep = new Uint8Array(12); S.tcp = new Uint8Array(8); S.tep = new Uint8Array(12);
  S.mode = 1; S.phaseCap = 250000; S.leafTries = 0; S.levelDone = false;
  return S;
}

function ttIndex(key) {
  const lo = Math.imul(key | 0, 2654435761);
  const hi = Math.imul((key / 4294967296) | 0, 2246822519);
  return ((lo ^ hi) >>> 0) & TT_MASK;
}
// Combine adjacent same-face moves (only the phase junction can produce
// them, but the stack pass is correct for any sequence).
function simplifyMoves(moves) {
  const out = [];
  for (const m of moves) {
    const f = (m / 3) | 0;
    if (out.length > 0 && ((out[out.length - 1] / 3) | 0) === f) {
      const q = (out[out.length - 1] % 3 + 1) + (m % 3 + 1);
      out.pop();
      if (q % 4 !== 0) out.push(f * 3 + (q % 4) - 1);
    } else out.push(m);
  }
  return out;
}

// Replay moves on a cubie state (flat arrays); true iff the cube is solved.
function replaySolved(cubie, moves) {
  let { cp, co, ep, eo } = cubie;
  for (const m of moves) {
    const tm = TM[m];
    const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
    for (let i = 0; i < 8; i++) { const f = tm.cp[i]; ncp[i] = cp[f]; nco[i] = (co[f] + tm.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { const f = tm.ep[i]; nep[i] = ep[f]; neo[i] = (eo[f] + tm.eo[i]) & 1; }
    cp = ncp; co = nco; ep = nep; eo = neo;
  }
  for (let i = 0; i < 8; i++) if (cp[i] !== i || co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (ep[i] !== i || eo[i] !== 0) return false;
  return true;
}

// Accept a candidate (phase1 ++ phase2 in this frame) if it beats the best.
function consider(S, total) {
  const simp = simplifyMoves(total);
  if (simp.length >= S.bestLen) return;
  if (!replaySolved(S.startCubie, simp)) return; // paranoia: never store junk
  S.bestLen = simp.length;
  S.bestMoves = simp;
}

// Phase-2 bounded DFS. Returns the solution length found, or -1.
// State passed by value; path recorded in S.mv2.
function dfs2(S, cperm, eperm, sp, depth, rem) {
  if (S.attemptAborted) return -1;
  S.nodes++;
  if ((S.nodes & 2047) === 0 && S.nodes > S.budget) { S.aborted = true; S.attemptAborted = true; return -1; }
  if ((++S.attemptNodes & 1023) === 0 && S.attemptNodes > S.attemptCap) { S.attemptAborted = true; return -1; }
  if (cperm === 0 && eperm === 0 && sp === 0) return depth;
  const cpermMove = S.T.cpermMove, epermMove = S.T.epermMove, slicePermMove = S.T.slicePermMove;
  const cpermSlice = S.P.cpermSlice, epermSlice = S.P.epermSlice;
  const h = Math.max(cpermSlice[cperm * 24 + sp], epermSlice[eperm * 24 + sp]);
  if (h > rem) return -1;
  const prevFace = depth > 0 ? ((S.mv2[depth - 1] / 3) | 0) : -1;
  // The transposition key includes the previous face: the redundancy rules
  // restrict children by it, so two visits with different previous faces
  // have different subtrees and must not share an entry.
  const key = ((cperm * 40320 + eperm) * 24 + sp) * 8 + (prevFace + 1);
  const ti = ttIndex(key);
  if (S.ttEpoch[ti] === S.epoch && S.ttKey[ti] === key && S.ttDepth[ti] >= rem) return -1;
  // gather children ordered by heuristic
  const cand = S.c2[depth], candH = S.h2b[depth];
  let nc = 0;
  for (let gi = 0; gi < 10; gi++) {
    const m = G1_MOVES[gi], f = (m / 3) | 0;
    if (f === prevFace) continue;
    if ((prevFace === 3 && f === 0) || (prevFace === 4 && f === 1) || (prevFace === 5 && f === 2)) continue;
    const ncp = cpermMove[cperm * 10 + gi], nep = epermMove[eperm * 10 + gi], nsp = slicePermMove[sp * 10 + gi];
    const hh = Math.max(cpermSlice[ncp * 24 + nsp], epermSlice[nep * 24 + nsp]);
    if (hh > rem - 1) continue;
    cand[nc] = gi; candH[nc] = hh; nc++;
  }
  // insertion sort by h ascending
  for (let i = 1; i < nc; i++) { const g = cand[i], hh = candH[i]; let j = i - 1; while (j >= 0 && candH[j] > hh) { cand[j + 1] = cand[j]; candH[j + 1] = candH[j]; j--; } cand[j + 1] = g; candH[j + 1] = hh; }
  for (let i = 0; i < nc; i++) {
    const gi = cand[i];
    S.mv2[depth] = G1_MOVES[gi];
    const r = dfs2(S, cpermMove[cperm * 10 + gi], epermMove[eperm * 10 + gi], slicePermMove[sp * 10 + gi], depth + 1, rem - 1);
    if (r >= 0) return r;
    if (S.attemptAborted) return -1;
  }
  if (S.ttEpoch[ti] !== S.epoch || S.ttKey[ti] !== key || S.ttDepth[ti] < rem) {
    S.ttEpoch[ti] = S.epoch; S.ttKey[ti] = key; S.ttDepth[ti] = rem;
  }
  return -1;
}

// One bounded phase-2 attempt. The transposition epoch is owned by
// solveCore (one per frame), so refutations learned in one attempt stay
// valid for the next — attempts are cheap precisely because of that.
function phase2(S, cperm, eperm, sp, limit, cap) {
  S.attemptNodes = 0; S.attemptCap = cap; S.attemptAborted = false;
  const r = dfs2(S, cperm, eperm, sp, 0, limit);
  return (r >= 0 && !S.attemptAborted) ? r : -1;
}

// IDA* phase 2 for a first solution: deepen the bound from the heuristic,
// sharing the transposition table across iterations, capped in total.
function phase2First(S, cperm, eperm, sp, capTotal) {
  const startNodes = S.nodes;
  let lim = Math.max(S.P.cpermSlice[cperm * 24 + sp], S.P.epermSlice[eperm * 24 + sp]);
  for (;;) {
    const left = capTotal - (S.nodes - startNodes);
    if (left <= 0 || S.aborted) return -1;
    const r = phase2(S, cperm, eperm, sp, lim, left);
    if (r >= 0) return r;
    if (S.attemptAborted) return -1;
    lim++;
  }
}

// Phase-1 DFS over exact target depth: S.twSt/flSt/frSt and cp/ep stacks are
// maintained along the path; goal leaves hand over to phase 2.
function dfs1(S, depth, rem) {
  if (S.aborted || S.levelDone) return;
  if ((++S.nodes & 1023) === 0 && S.nodes > S.budget) { S.aborted = true; return; }  const twistMove = S.T.twistMove, flipMove = S.T.flipMove, frtobrMove = S.T.frtobrMove, combMove = S.T.combMove;
  const twistComb = S.P.twistComb, flipComb = S.P.flipComb, twistFlip = S.P.twistFlip;
  const tw = S.twSt[depth], fl = S.flSt[depth], fr = S.frSt[depth];
  const comb = (fr / 24) | 0;
  const h = Math.max(twistComb[tw * 495 + comb], flipComb[fl * 495 + comb], twistFlip[tw * 2048 + fl]);
  if (h > rem) return;
  if (rem === 0) {
    if (tw !== 0 || fl !== 0 || comb !== 494) return;
    // leaf: replay the path on the start permutations to get phase-2 coords
    const cpA = S.scp, epA = S.sep;
    cpA.set(S.startCubie.cp); epA.set(S.startCubie.ep);
    for (let i = 0; i < depth; i++) {
      const tm = TM[S.mv1[i]];
      for (let k = 0; k < 8; k++) S.tcp[k] = cpA[tm.cp[k]];
      for (let k = 0; k < 8; k++) cpA[k] = S.tcp[k];
      for (let k = 0; k < 12; k++) S.tep[k] = epA[tm.ep[k]];
      for (let k = 0; k < 12; k++) epA[k] = S.tep[k];
    }
    const cperm = permRank(cpA);
    const ud = [epA[0], epA[1], epA[2], epA[3], epA[4], epA[5], epA[6], epA[7]];
    const eperm = permRank(ud);
    const sp = fr % 24;
    const h2 = Math.max(S.P.cpermSlice[cperm * 24 + sp], S.P.epermSlice[eperm * 24 + sp]);
    let r;
    if (S.mode === 0) {
      S.leafTries++;
      const cap0 = S.leafTries === 1 ? 4000000 : 1500000;
      r = phase2First(S, cperm, eperm, sp, Math.min(S.budget - S.nodes, cap0));
      if (r < 0 && S.leafTries >= 25) S.levelDone = true; // deeper phase 1 will shrink phase 2
    } else {
      // Hunt a total length of one less than the incumbent; a leaf can only
      // help if depth + h2 fits inside it.
      if (depth + h2 >= S.bestLen) return;
      r = phase2(S, cperm, eperm, sp, S.bestLen - 1 - depth, Math.min(S.budget - S.nodes, S.phaseCap));
    }
    if (r >= 0) {
      const total = [];
      for (let i = 0; i < depth; i++) total.push(S.mv1[i]);
      for (let i = 0; i < r; i++) total.push(S.mv2[i]);
      consider(S, total);
    }
    return;
  }
  const prevFace = depth > 0 ? ((S.mv1[depth - 1] / 3) | 0) : -1;
  const cand = S.c1[depth], candH = S.h1b[depth];
  let nc = 0;
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (f === prevFace) continue;
    if ((prevFace === 3 && f === 0) || (prevFace === 4 && f === 1) || (prevFace === 5 && f === 2)) continue;
    const ntw = twistMove[tw * 18 + m], nfl = flipMove[fl * 18 + m], nfr = frtobrMove[fr * 18 + m];
    const ncomb = combMove[comb * 18 + m];
    const hh = Math.max(twistComb[ntw * 495 + ncomb], flipComb[nfl * 495 + ncomb], twistFlip[ntw * 2048 + nfl]);
    if (hh > rem - 1) continue;
    cand[nc] = m; candH[nc] = hh; nc++;
  }
  for (let i = 1; i < nc; i++) { const g = cand[i], hh = candH[i]; let j = i - 1; while (j >= 0 && candH[j] > hh) { cand[j + 1] = cand[j]; candH[j + 1] = candH[j]; j--; } cand[j + 1] = g; candH[j + 1] = hh; }
  for (let i = 0; i < nc; i++) {
    const m = cand[i];
    S.twSt[depth + 1] = twistMove[tw * 18 + m];
    S.flSt[depth + 1] = flipMove[fl * 18 + m];
    S.frSt[depth + 1] = frtobrMove[fr * 18 + m];
    S.mv1[depth] = m;
    dfs1(S, depth + 1, rem - 1);
    if (S.aborted) return;
  }
}

// Solve one cubie in its own frame. bestLenIn is the incumbent length to
// beat (Infinity when none). Returns { moves, len, nodes } — moves are in
// this frame and only set when len < bestLenIn.
function solveCore(S, cubie, nodeBudget, bestLenIn) {
  S.startCubie = cubie;
  S.nodes = 0; S.budget = nodeBudget; S.aborted = false;
  S.bestLen = bestLenIn; S.bestMoves = null;
  S.phaseCap = 250000; S.mode = 1;
  S.epoch++;
  if (S.epoch > 2000000000) { S.ttEpoch.fill(0); S.epoch = 1; }
  S.twSt[0] = twistOf(cubie.co); S.flSt[0] = flipOf(cubie.eo); S.frSt[0] = frtobrOf(cubie.ep);
  const comb0 = (S.frSt[0] / 24) | 0;
  const h1 = Math.max(S.P.twistComb[S.twSt[0] * 495 + comb0], S.P.flipComb[S.flSt[0] * 495 + comb0], S.P.twistFlip[S.twSt[0] * 2048 + S.flSt[0]]);
  // Phase A (only when no incumbent is known): sweep phase-1 depth upward;
  // each leaf runs an IDA* phase 2 (mode 0) and the first solution wins.
  // Phase-1 depth never needs to exceed 12 on any cube; 13 is margin.
  if (bestLenIn === Infinity) {
    S.mode = 0;
    for (let d1 = h1; d1 <= 13 && S.bestMoves === null && !S.aborted; d1++) {
      S.leafTries = 0; S.levelDone = false;
      dfs1(S, 0, d1);
    }
    S.mode = 1; S.levelDone = false;
  }
  // Phase B: improvement by exact-depth IDA* sweeps (mode 1). The leaf
  // hunt reads bestLen live, so every improvement tightens later attempts
  // in the same sweep. The sweep stops at d1 = min(13, bestLen - 4):
  // deeper phase-1 levels cost the most and a winning phase 2 shorter
  // than 4 is vanishingly rare. (A collect-then-attempt phase B was tried
  // and measured worse — 620k vs 728k — so the complete sweep stays.)
  if (S.bestMoves !== null || bestLenIn !== Infinity) {
    S.mode = 1; S.phaseCap = 600000;
    for (let d1 = h1; d1 <= Math.min(13, S.bestLen - 4) && !S.aborted; d1++) {
      S.leafTries = 0; S.levelDone = false;
      dfs1(S, 0, d1);
    }
  }
  return { moves: S.bestMoves, len: S.bestLen, nodes: S.nodes };
}

// ------------------------------------------------------------- frames (axes)
//
// A whole-cube rotation is built from the 3D position and outward normal of
// every sticker in the net. Rotating the facelet string re-aims the solver's
// U/D axis at another pair of faces; a move the solver plays on the rotated
// cube maps back to the face whose normal is the inverse-rotated normal
// (proper rotations preserve clockwise-ness).

function faceletGeometry() {
  const pos = [], nor = [];
  const put = (p, n) => { pos.push(p); nor.push(n); };
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) put([c - 1, 1, r - 1], [0, 1, 0]);       // U
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) put([1, 1 - r, 1 - c], [1, 0, 0]);       // R
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) put([c - 1, 1 - r, 1], [0, 0, 1]);       // F
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) put([c - 1, -1, 1 - r], [0, -1, 0]);     // D
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) put([-1, 1 - r, c - 1], [-1, 0, 0]);     // L
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) put([1 - c, 1 - r, -1], [0, 0, -1]);     // B
  return { pos, nor };
}
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const vecEq = (a, b) => a[0] === b[0] && a[1] === b[1] && a[2] === b[2];

// fwd/inv rotate a vector; returns { perm, faceMap, colorMap }. The rotated
// string is out[j] = colorMap[ in[perm[j]] ]: stickers move by the rotation
// and colours are renamed by it too, which is exactly conjugation — the
// centres land back home, and a solver move on face f is played on the
// original cube as face faceMap[f] with the same power.
function buildRotation(fwd, inv) {
  const { pos, nor } = faceletGeometry();
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const rp = fwd(pos[i]), rn = fwd(nor[i]);
    for (let j = 0; j < 54; j++) if (vecEq(pos[j], rp) && vecEq(nor[j], rn)) { perm[j] = i; break; }
  }
  const faceMap = new Array(6);
  for (let f = 0; f < 6; f++) {
    const orig = inv(FACE_NORMAL[f]);
    for (let g = 0; g < 6; g++) if (vecEq(FACE_NORMAL[g], orig)) { faceMap[f] = g; break; }
  }
  const colorMap = new Array(6);
  for (let g = 0; g < 6; g++) {
    const nn = fwd(FACE_NORMAL[g]);
    for (let f = 0; f < 6; f++) if (vecEq(FACE_NORMAL[f], nn)) { colorMap[g] = f; break; }
  }
  return { perm, faceMap, colorMap };
}

const ROTATIONS = [
  buildRotation((v) => v, (v) => v),
  buildRotation((v) => [v[0], -v[2], v[1]], (v) => [v[0], v[2], -v[1]]),   // about the R-L axis
  buildRotation((v) => [-v[1], v[0], v[2]], (v) => [v[1], -v[0], v[2]]),   // about the F-B axis
];

function rotateFacelets(s, rot) {
  const out = new Array(54);
  for (let j = 0; j < 54; j++) out[j] = FACE_NAME[rot.colorMap[FACE_NAME.indexOf(s[rot.perm[j]])]];
  return out.join('');
}

function invertCubie(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}

// ------------------------------------------------------------------- driver
//
// Node pool shared by the whole set: each cube's endowment is the pool
// divided by the cubes still to go, split over the six frames by weight;
// unspent nodes roll forward. All counts are nodes, so the split is exact
// and identical on every run.

const FRAME_WEIGHTS = [40, 24, 24, 12]; // UD, FB, RL axes plain, then UD inverse

function solveCube(S, facelets, pool) {
  const orig = parseFacelets(facelets);
  if (orig === null) return { moves: [0], nodes: 0 }; // unreachable on valid sets
  let best = null, bestLen = Infinity, used = 0;
  const frames = [
    { axis: 0, inv: false }, { axis: 1, inv: false }, { axis: 2, inv: false }, { axis: 0, inv: true },
  ];
  let weightLeft = FRAME_WEIGHTS.reduce((x, y) => x + y, 0);
  for (let fi = 0; fi < 4; fi++) {
    if (bestLen <= 14) break; // 14 never scores below the maximum (par >= 14)
    const share = Math.floor((pool - used) * FRAME_WEIGHTS[fi] / weightLeft);
    weightLeft -= FRAME_WEIGHTS[fi];
    if (share <= 0) continue;
    const { axis, inv } = frames[fi];
    const rot = ROTATIONS[axis];
    let cubie = parseFacelets(rotateFacelets(facelets, rot));
    if (inv) cubie = invertCubie(cubie);
    const r = solveCore(S, cubie, share, bestLen);
    used += r.nodes;
    if (r.moves !== null && r.len < bestLen) {
      let mapped = r.moves;
      if (inv) mapped = mapped.slice().reverse().map(invMove);
      mapped = mapped.map((m) => rot.faceMap[(m / 3) | 0] * 3 + (m % 3));
      mapped = simplifyMoves(mapped);
      if (mapped.length < bestLen && replaySolved(orig, mapped)) { best = mapped; bestLen = mapped.length; }
    }
  }
  if (best === null) { // rescue: plain frame, deep budget — must always answer
    const r = solveCore(S, orig, 15000000, Infinity);
    used += r.nodes;
    if (r.moves !== null) { best = r.moves; bestLen = r.len; }
  }
  return { moves: best === null ? [0] : best, nodes: used };
}

// ---------------------------------------------------------------------- main

const TOTAL_POOL = 42000000; // nodes for the whole set; tuned by measurement

function main() {
  const IN = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const OUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const T = buildTables();
  const P = buildPruning(T);
  const S = makeSolver(T, P);
  const ids = readdirSync(IN, { withFileTypes: true })
    .filter((e) => e.isDirectory()).map((e) => e.name).sort();
  let pool = TOTAL_POOL;
  for (let ci = 0; ci < ids.length; ci++) {
    const id = ids[ci];
    const facelets = readFileSync(IN + '/' + id + '/cube.txt', 'utf8').replace(/[^URFDLB]/g, '');
    const endowment = Math.floor(pool / (ids.length - ci));
    const r = solveCube(S, facelets, endowment);
    pool -= r.nodes;
    mkdirSync(OUT + '/' + id, { recursive: true });
    writeFileSync(OUT + '/' + id + '/solution.txt', r.moves.map(moveName).join(' '));
  }
}

import { pathToFileURL } from 'node:url';
if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) main();

export const _internals = {
  BASIC, TM, parseFacelets, twistOf, flipOf, frtobrOf, combOf, slicePermOf,
  buildTables, buildPruning, makeSolver, solveCore, solveCube, simplifyMoves,
  replaySolved, rotateFacelets, ROTATIONS, invertCubie, moveName, invMove,
};



