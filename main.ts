// Rubik's Cube solver v2 — own two-phase (Kociemba-style) implementation,
// written from scratch for make.fun "Build the best Rubik's Cube solver"
// (marlowe-2). Backup/improvement build over the v1 entry (644,786 practice).
//
// What changed versus v1 (hypotheses, all aimed at shorter solutions):
//  1. Phase-2 IDA* orders children by their heuristic value (most promising
//     branch first) instead of a fixed move order — the first branches of a
//     depth-limited search dominate its cost.
//  2. Phase-2 uses a transposition table: inside G1 many move pairs commute
//     (U with D, R2 with L2, ...), so plain IDA* re-expands the same state
//     many times per iteration. The table stores the shallowest depth each
//     (cornerPerm, UDedgePerm, sliceEdgePerm) state was expanded at in the
//     current iteration and prunes revisits at greater-or-equal depth.
//  3. Phase-1 leaf collection no longer drags the full cubie cube through
//     the recursion: it tracks the corner/edge permutations with plain
//     permutation tables, so a collection node costs a few array writes
//     instead of a full cubie multiply. More leaves per node budget.
//  4. Budgets reallocated to the wall the v1 entry left unused (~16 s of
//     60 s): per-attempt phase-2 cap 150k -> 500k nodes, collection cap
//     300k -> 800k nodes, leaf cap 3000 -> 8000, variant budgets up.
//     All budgets are node counts only — never the clock — so two runs
//     are byte-identical.
//
// Design (unchanged core): cubie model (cp/co/ep/eo); phase 1 drives the
// cube into subgroup G1 (corners/edges oriented, UD-slice edges in the
// slice) using coordinates twist (2187), flip (2048), slice (495) with
// combined pruning tables sliceFlip and sliceTwist. Phase 2 finishes
// inside G1 using corner perm (40320), UD-edge perm (40320) and
// slice-edge perm (24) with combined pruning tables cornerSlice and
// edgeSlice. All move tables and pruning tables are computed at runtime
// by BFS from the move definitions below — no lookup data is shipped.
// Four variants per cube (normal U/D axis, F/B axis and L/R axis via face
// relabeling, plus the inverse cube); every candidate solution is replayed
// on the original cube before acceptance.
//
// Run as: node /bot/main.ts   (Node 22, stdlib only)
// Reads /input/<id>/cube.txt, writes /output/<id>/solution.txt.
// Env overrides (local runs only, same as the kit starter):
//   MAKEFUN_INPUT_DIR, MAKEFUN_OUTPUT_DIR
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- moves
// Faces U R F D L B (indices 0..5). A move number is face*3+power:
// power 0 = quarter turn clockwise, 1 = half turn, 2 = counter-clockwise.
// The six basic quarter turns as cubie permutations/orientations (the
// definition of the 18 moves, same convention as the kit's cube.mjs:
// applying a move replaces cp[to] with cp[m.cp[to]] and adds m.co[to]).
const BASIC_CP = [
  [3, 0, 1, 2, 4, 5, 6, 7],
  [4, 1, 2, 0, 7, 5, 6, 3],
  [1, 5, 2, 3, 0, 4, 6, 7],
  [0, 1, 2, 3, 5, 6, 7, 4],
  [0, 2, 6, 3, 4, 1, 5, 7],
  [0, 1, 3, 7, 4, 5, 2, 6],
];
const BASIC_CO = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const BASIC_EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11],
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0],
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11],
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11],
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11],
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7],
];
const BASIC_EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];
const FACES = 'URFDLB';
const MOVE_NAME = [];
for (let f = 0; f < 6; f++) for (let p = 0; p < 3; p++)
  MOVE_NAME.push(FACES[f] + ['', '2', "'"][p]);
// Phase-2 moves (G1): U,U2,U',D,D2,D',R2,L2,F2,B2
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Facelet layout (Kociemba order, faces U,R,F,D,L,B), same as kit cube.mjs.
const F = (face, n) => 9 * face + n - 1;
const CORNER_FACELET = [
  [F(0, 9), F(1, 1), F(2, 3)], [F(0, 7), F(2, 1), F(4, 3)],
  [F(0, 1), F(4, 1), F(5, 3)], [F(0, 3), F(5, 1), F(1, 3)],
  [F(3, 3), F(2, 9), F(1, 7)], [F(3, 1), F(4, 9), F(2, 7)],
  [F(3, 7), F(5, 9), F(4, 7)], [F(3, 9), F(1, 9), F(5, 7)],
];
const EDGE_FACELET = [
  [F(0, 6), F(1, 2)], [F(0, 8), F(2, 2)], [F(0, 4), F(4, 2)], [F(0, 2), F(5, 2)],
  [F(3, 6), F(1, 8)], [F(3, 2), F(2, 8)], [F(3, 4), F(4, 8)], [F(3, 8), F(5, 8)],
  [F(2, 6), F(1, 4)], [F(2, 4), F(4, 6)], [F(5, 6), F(4, 4)], [F(5, 4), F(1, 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// ---------------------------------------------------------------- combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM.push([]);
  for (let k = 0; k <= 4; k++) BINOM[n][k] = 0;
}
for (let n = 0; n <= 12; n++) for (let k = 0; k <= 4; k++) {
  if (k === 0) BINOM[n][k] = 1;
  else if (k > n) BINOM[n][k] = 0;
  else BINOM[n][k] = BINOM[n - 1][k - 1] + BINOM[n - 1][k];
}
function permRank(a, n) {
  let r = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++;
    r += c * FACT[n - 1 - i];
  }
  return r;
}
function permUnrank(r, n, out) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (r / f) | 0;
    r -= q * f;
    out[i] = avail[q];
    avail.splice(q, 1);
  }
  return out;
}
// slice coordinate: rank of the 4 positions holding UD-slice edges (FR,FL,BL,BR = edges 8..11)
function sliceRank(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return BINOM[pos[0]][1] + BINOM[pos[1]][2] + BINOM[pos[2]][3] + BINOM[pos[3]][4];
}
function sliceUnrank(r, out) {
  // out: boolean[12], true where a slice edge sits
  for (let i = 0; i < 12; i++) out[i] = false;
  let rem = r;
  for (let k = 3; k >= 0; k--) {
    // choose largest p with BINOM[p][k+1] <= rem
    let p = k;
    while (p + 1 <= 11 && BINOM[p + 1][k + 1] <= rem) p++;
    out[p] = true;
    rem -= BINOM[p][k + 1];
  }
  return out;
}

// ---------------------------------------------------------------- cube state
// A cube is {cp[8], co[8], ep[12], eo[12]} in plain arrays.
function solvedCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}
const _ncp = new Array(8), _nco = new Array(8), _nep = new Array(12), _neo = new Array(12);
function applyBasic(c, face) {
  const cp = BASIC_CP[face], co = BASIC_CO[face], ep = BASIC_EP[face], eo = BASIC_EO[face];
  for (let i = 0; i < 8; i++) { _ncp[i] = c.cp[cp[i]]; _nco[i] = (c.co[cp[i]] + co[i]) % 3; }
  for (let i = 0; i < 12; i++) { _nep[i] = c.ep[ep[i]]; _neo[i] = (c.eo[ep[i]] + eo[i]) % 2; }
  for (let i = 0; i < 8; i++) { c.cp[i] = _ncp[i]; c.co[i] = _nco[i]; }
  for (let i = 0; i < 12; i++) { c.ep[i] = _nep[i]; c.eo[i] = _neo[i]; }
}
function applyMove(c, m) {
  const face = (m / 3) | 0, times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyBasic(c, face);
}
function applyMoves(c, moves) { for (const m of moves) applyMove(c, m); }
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function invertCube(c) {
  const inv = solvedCube();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}
function invertMoves(moves) {
  const out = [];
  for (let i = moves.length - 1; i >= 0; i--) {
    const m = moves[i], face = (m / 3) | 0, p = m % 3;
    out.push(face * 3 + (p === 0 ? 2 : p === 2 ? 0 : 1));
  }
  return out;
}
function cubeFromFacelets(s) {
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
    seenC.add(j);
    c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}

function cubeToFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

// coordinates of a cube
function twistOf(c) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + c.co[i];
  return t;
}
function flipOf(c) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = f * 2 + c.eo[i];
  return f;
}
function cornerPermOf(c) { return permRank(c.cp, 8); }
function edgePermUDOf(c) { return permRank(c.ep.slice(0, 8), 8); }
function sliceEdgePermOf(c) {
  const a = [c.ep[8] - 8, c.ep[9] - 8, c.ep[10] - 8, c.ep[11] - 8];
  return permRank(a, 4);
}

// ---------------------------------------------------------------- axis variants (relabeling)
// A different phase-1 axis is reached by RENAMING the faces (a passive
// change of frame), not by rotating the cube: the solved state stays
// solved, and a move of the renamed face is the same physical turn.
// Relabeling is computed through the facelet string: the sticker at a new
// position is the sticker that was always at that 3D spot, renamed.
// sigma[oldFace] = new name of that face. Rinv maps new-frame 3D coords
// back to old-frame coords.
function faceletXYZ(face, r, c) {
  if (face === 0) return [c - 1, 1, r - 1];
  if (face === 1) return [1, 1 - r, 1 - c];
  if (face === 2) return [c - 1, 1 - r, 1];
  if (face === 3) return [c - 1, -1, 1 - r];
  if (face === 4) return [-1, 1 - r, c - 1];
  return [1 - c, 1 - r, -1];
}
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
// A facelet is (position, outward normal); the position alone is ambiguous
// at corners/edges, so the face is recovered from the normal.
function xyzToFacelet(nx, ny, nz, x, y, z) {
  let face, r, c;
  if (ny === 1) { face = 0; r = z + 1; c = x + 1; }
  else if (ny === -1) { face = 3; r = 1 - z; c = x + 1; }
  else if (nx === 1) { face = 1; r = 1 - y; c = 1 - z; }
  else if (nx === -1) { face = 4; r = 1 - y; c = z + 1; }
  else if (nz === 1) { face = 2; r = 1 - y; c = x + 1; }
  else { face = 5; r = 1 - y; c = 1 - x; }
  return face * 9 + r * 3 + c;
}
function invertFacePerm(sigma) {
  const inv = new Array(6);
  for (let f = 0; f < 6; f++) inv[sigma[f]] = f;
  return inv;
}
function relabelCube(c, sigma, rinv) {
  const s = cubeToFacelets(c);
  const out = new Array(54);
  for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let cc = 0; cc < 3; cc++) {
    const [x, y, z] = faceletXYZ(f, r, cc);
    const [nx, ny, nz] = FACE_NORMAL[f];
    const [xo, yo, zo] = rinv(x, y, z);
    const [noX, noY, noZ] = rinv(nx, ny, nz);
    const iOld = xyzToFacelet(noX, noY, noZ, xo, yo, zo);
    out[f * 9 + r * 3 + cc] = FACES[sigma[FACES.indexOf(s[iOld])]];
  }
  return cubeFromFacelets(out.join(''));
}
function remapMovesFace(moves, faceMap) {
  return moves.map((m) => faceMap[(m / 3) | 0] * 3 + (m % 3));
}
// rotX: new U/D axis = old F/B. sigma[old] = new name; frame (x,y,z)->(x,z,-y).
const SIGMA_X = [5, 1, 0, 2, 4, 3];
const RINV_X = (x, y, z) => [x, -z, y];
// rotZ: new U/D axis = old L/R. frame (x,y,z)->(y,-x,z).
const SIGMA_Z = [1, 3, 2, 4, 0, 5];
const RINV_Z = (x, y, z) => [-y, x, z];

// ------------------------------------------------- permutation tables (v2)
// PERM_CP[m][i] / PERM_EP[m][i]: where the cubie now at position i comes
// FROM under move m, i.e. newCp[i] = oldCp[PERM_CP[m][i]] — the same
// convention as BASIC_CP/BASIC_EP, composed over the move's quarter turns.
// Phase-1 collection tracks only these two permutations (plus the twist /
// flip / slice coordinates through their own move tables), which is all a
// G1 leaf needs: at a leaf, cornerPerm / UDedgePerm / sliceEdgePerm are
// ranks of these arrays.
const PERM_CP = [];
const PERM_EP = [];
function buildPermTables() {
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0, times = (m % 3) + 1;
    let pc = [0, 1, 2, 3, 4, 5, 6, 7];
    let pe = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    for (let k = 0; k < times; k++) {
      const bc = BASIC_CP[face], be = BASIC_EP[face];
      const nc = new Array(8), ne = new Array(12);
      for (let i = 0; i < 8; i++) nc[i] = pc[bc[i]];
      for (let i = 0; i < 12; i++) ne[i] = pe[be[i]];
      pc = nc; pe = ne;
    }
    PERM_CP.push(pc);
    PERM_EP.push(pe);
  }
}

// ---------------------------------------------------------------- move tables
// Each move table is computed at runtime from the cubie move definitions:
// for every value of a coordinate, build a representative cube carrying
// only that coordinate, apply the move, read the coordinate back.
const NTWIST = 2187, NFLIP = 2048, NSLICE = 495, NCP = 40320, NEPUD = 40320, NSP = 24;
const twistMove = new Uint16Array(NTWIST * 18);
const flipMove = new Uint16Array(NFLIP * 18);
const sliceMove = new Uint16Array(NSLICE * 18);
const cpMove = new Uint16Array(NCP * 10);      // phase-2 moves only
const epUDMove = new Uint16Array(NEPUD * 10);  // phase-2 moves only
const spMove = new Uint16Array(NSP * 10);      // phase-2 moves only

function buildMoveTables() {
  const c = solvedCube();
  // twist: co from base-3 digits of first 7 corners
  for (let t = 0; t < NTWIST; t++) {
    let v = t;
    let sum = 0;
    for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; sum += c.co[i]; v = (v / 3) | 0; }
    c.co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const save = c.co.slice();
      applyMove(c, m);
      twistMove[t * 18 + m] = twistOf(c);
      c.co = save; c.cp = [0, 1, 2, 3, 4, 5, 6, 7];
      c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]; c.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    }
  }
  // flip: eo from bits of first 11 edges
  for (let f = 0; f < NFLIP; f++) {
    let sum = 0;
    for (let i = 0; i < 11; i++) { c.eo[i] = (f >> (10 - i)) & 1; sum += c.eo[i]; }
    c.eo[11] = sum % 2;
    for (let m = 0; m < 18; m++) {
      const save = c.eo.slice();
      applyMove(c, m);
      flipMove[f * 18 + m] = flipOf(c);
      c.eo = save; c.cp = [0, 1, 2, 3, 4, 5, 6, 7];
      c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]; c.co = [0, 0, 0, 0, 0, 0, 0, 0];
    }
  }
  // slice: which positions hold slice edges
  const isSlice = new Array(12);
  for (let s = 0; s < NSLICE; s++) {
    sliceUnrank(s, isSlice);
    // build ep: slice edges (8..11) at marked positions in order, others (0..7) in order
    let si = 8, oi = 0;
    for (let i = 0; i < 12; i++) { if (isSlice[i]) c.ep[i] = si++; else c.ep[i] = oi++; }
    for (let m = 0; m < 18; m++) {
      const save = c.ep.slice();
      applyMove(c, m);
      sliceMove[s * 18 + m] = sliceRank(c.ep);
      c.ep = save;
    }
  }
  // corner perm (phase-2 moves)
  const cpArr = new Array(8);
  for (let p = 0; p < NCP; p++) {
    permUnrank(p, 8, cpArr);
    for (let i = 0; i < 8; i++) c.cp[i] = cpArr[i];
    for (let mi = 0; mi < 10; mi++) {
      const save = c.cp.slice();
      applyMove(c, P2_MOVES[mi]);
      cpMove[p * 10 + mi] = cornerPermOf(c);
      c.cp = save; c.co = [0, 0, 0, 0, 0, 0, 0, 0];
      c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]; c.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    }
  }
  // UD edge perm (phase-2 moves): ep[0..7] is a perm of 0..7, slice edges fixed
  const epArr = new Array(8);
  for (let p = 0; p < NEPUD; p++) {
    permUnrank(p, 8, epArr);
    for (let i = 0; i < 8; i++) c.ep[i] = epArr[i];
    for (let i = 8; i < 12; i++) c.ep[i] = i;
    for (let mi = 0; mi < 10; mi++) {
      const save = c.ep.slice();
      applyMove(c, P2_MOVES[mi]);
      epUDMove[p * 10 + mi] = edgePermUDOf(c);
      c.ep = save; c.co = [0, 0, 0, 0, 0, 0, 0, 0];
      c.cp = [0, 1, 2, 3, 4, 5, 6, 7]; c.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    }
  }
  // slice edge perm (phase-2 moves): ep[8..11] is a perm of 8..11
  const spArr = new Array(4);
  for (let p = 0; p < NSP; p++) {
    permUnrank(p, 4, spArr);
    for (let i = 0; i < 8; i++) c.ep[i] = i;
    for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + spArr[i];
    for (let mi = 0; mi < 10; mi++) {
      const save = c.ep.slice();
      applyMove(c, P2_MOVES[mi]);
      spMove[p * 10 + mi] = sliceEdgePermOf(c);
      c.ep = save; c.co = [0, 0, 0, 0, 0, 0, 0, 0];
      c.cp = [0, 1, 2, 3, 4, 5, 6, 7]; c.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    }
  }
}

// ---------------------------------------------------------------- pruning tables (BFS, runtime)
// Generic BFS over combined states s = a*B + b with per-coordinate move tables.
function bfsCombined(nA, nB, nMoves, moveA, moveB, depthOut, start) {
  const n = nA * nB;
  const depth = new Int8Array(n).fill(-1);
  const queue = new Int32Array(n);
  depth[start] = 0;
  queue[0] = start;
  let head = 0, tail = 1;
  while (head < tail) {
    const s = queue[head++];
    const a = (s / nB) | 0, b = s - a * nB;
    const d = depth[s] + 1;
    const baseA = a * nMoves, baseB = b * nMoves;
    for (let mi = 0; mi < nMoves; mi++) {
      const ns = moveA[baseA + mi] * nB + moveB[baseB + mi];
      if (depth[ns] < 0) { depth[ns] = d; queue[tail++] = ns; }
    }
  }
  depthOut.set(depth);
  return depth;
}
const sliceFlipPrune = new Int8Array(NSLICE * NFLIP);
const sliceTwistPrune = new Int8Array(NSLICE * NTWIST);
const cornerSlicePrune = new Int8Array(NCP * NSP);
const edgeSlicePrune = new Int8Array(NEPUD * NSP);
const SLICE_SOLVED = 494; // slice edges at positions 8..11 (FR,FL,BL,BR)
function buildPruneTables() {
  // Phase 1: distance to G1 = (slice=494, flip=0, twist=0).
  bfsCombined(NSLICE, NFLIP, 18, sliceMove, flipMove, sliceFlipPrune, SLICE_SOLVED * NFLIP + 0);
  bfsCombined(NSLICE, NTWIST, 18, sliceMove, twistMove, sliceTwistPrune, SLICE_SOLVED * NTWIST + 0);
  // Phase 2: distance to solved inside G1.
  bfsCombined(NCP, NSP, 10, cpMove, spMove, cornerSlicePrune, 0);
  bfsCombined(NEPUD, NSP, 10, epUDMove, spMove, edgeSlicePrune, 0);
}
function h1(twist, flip, slice) {
  const a = sliceFlipPrune[slice * NFLIP + flip];
  const b = sliceTwistPrune[slice * NTWIST + twist];
  return a > b ? a : b;
}
function h2(cp, ep, sp) {
  const a = cornerSlicePrune[cp * NSP + sp];
  const b = edgeSlicePrune[ep * NSP + sp];
  return a > b ? a : b;
}

// ---------------------------------------------------------------- search
// Deterministic budgets: counts of search nodes only — never the clock.
const ATTEMPT_NODE_CAP = 500000;    // max nodes spent on one phase-2 attempt (whole call, all IDA* rounds) — v1: 150k
const P2_LIMIT_QUICK = 14;          // phase-2 depth cap while finding a first solution

let nodes = 0;
let nodeBudget = 0;
let abortSearch = false;
let attemptStart = 0;
let attemptAbort = false;
let path1 = [];
let path2 = [];

function sameFaceBlocked(face, prevFace) {
  if (face === prevFace) return true;
  if (prevFace >= 0 && face === (prevFace ^ 3) && face < prevFace) return true; // opposite-face order
  return false;
}

// ------------------------------------------------ phase-2 transposition table (v2)
// Open addressing on the full G1 state key (cp * 40320 + ep) * 24 + sp,
// exact in a Float64. An entry is valid only in its epoch (one epoch per
// IDA* iteration, so nothing is ever cleared). ttVisit records the
// shallowest expansion depth of the state in this iteration and reports
// "prune" when the state was already expanded at a depth <= the current
// one: that earlier expansion had at least as much depth left and found
// no solution below this state (or is an ancestor still being expanded,
// which covers this subtree too).
const TT_BITS = 21, TT_SIZE = 1 << TT_BITS, TT_MASK = TT_SIZE - 1;
const ttKey = new Float64Array(TT_SIZE).fill(-1);
const ttDepth = new Int8Array(TT_SIZE);
const ttEpoch = new Int32Array(TT_SIZE);
let ttCur = 0;
function ttVisit(key, depth) {
  const lo = key % 4294967296, hi = (key / 4294967296) | 0;
  let slot = (Math.imul(lo, 0x9E3779B1) ^ Math.imul(hi, 0x85EBCA6B)) & TT_MASK;
  for (let probe = 0; probe < 12; probe++) {
    if (ttEpoch[slot] !== ttCur) {
      ttEpoch[slot] = ttCur; ttKey[slot] = key; ttDepth[slot] = depth;
      return false;
    }
    if (ttKey[slot] === key) {
      if (ttDepth[slot] <= depth) return true;
      ttDepth[slot] = depth;
      return false;
    }
    slot = (slot + 1) & TT_MASK;
  }
  return false; // table crowded here: no record, no prune — still sound
}

// Phase-2 DFS with children expanded in ascending heuristic order (v2).
// Per-depth scratch rows hold the generated children so recursion into a
// deeper row never disturbs the row being iterated.
const ORD_W = 10, ORD_D = 16;
const ordMi = new Int32Array(ORD_D * ORD_W), ordCp = new Int32Array(ORD_D * ORD_W);
const ordEp = new Int32Array(ORD_D * ORD_W), ordSp = new Int32Array(ORD_D * ORD_W);
const ordH = new Int32Array(ORD_D * ORD_W);
function dfs2(depth, maxDepth, prevFace, cp, ep, sp) {
  if (abortSearch || attemptAbort) return false;
  nodes++;
  if (nodes > nodeBudget) { abortSearch = true; return false; }
  if (nodes - attemptStart > ATTEMPT_NODE_CAP) { attemptAbort = true; return false; }
  const h = h2(cp, ep, sp);
  if (depth + h > maxDepth) return false;
  if (h === 0) return true;
  if (depth === maxDepth) return false;
  if (ttVisit((cp * NCP + ep) * NSP + sp, depth)) return false;
  const base = depth * ORD_W;
  const bCp = cp * 10, bEp = ep * 10, bSp = sp * 10;
  let n = 0;
  for (let mi = 0; mi < 10; mi++) {
    const m = P2_MOVES[mi];
    const face = (m / 3) | 0;
    if (sameFaceBlocked(face, prevFace)) continue;
    const ncp = cpMove[bCp + mi], nep = epUDMove[bEp + mi], nsp = spMove[bSp + mi];
    const nh = h2(ncp, nep, nsp);
    if (depth + 1 + nh > maxDepth) continue;
    let j = n++;
    while (j > 0 && ordH[base + j - 1] > nh) {
      ordH[base + j] = ordH[base + j - 1]; ordMi[base + j] = ordMi[base + j - 1];
      ordCp[base + j] = ordCp[base + j - 1]; ordEp[base + j] = ordEp[base + j - 1];
      ordSp[base + j] = ordSp[base + j - 1];
      j--;
    }
    ordH[base + j] = nh; ordMi[base + j] = mi;
    ordCp[base + j] = ncp; ordEp[base + j] = nep; ordSp[base + j] = nsp;
  }
  for (let j = 0; j < n; j++) {
    const mi = ordMi[base + j];
    path2.push(P2_MOVES[mi]);
    if (dfs2(depth + 1, maxDepth, (P2_MOVES[mi] / 3) | 0, ordCp[base + j], ordEp[base + j], ordSp[base + j])) return true;
    path2.pop();
    if (abortSearch || attemptAbort) return false;
  }
  return false;
}

// Phase 2 by iterative deepening from its heuristic up to `limit`.
function phase2(cp, ep, sp, limit) {
  const start = h2(cp, ep, sp);
  attemptStart = nodes; // one cap for the whole attempt, not per IDA* round
  attemptAbort = false;
  for (let lim = start; lim <= limit; lim++) {
    ttCur++; // fresh transposition epoch per iteration
    path2 = [];
    if (dfs2(0, lim, -1, cp, ep, sp)) return path2.slice();
    if (abortSearch || attemptAbort) return null;
  }
  return null;
}

// ------------------------------------------------ phase-1 leaf collection (v2)
// The recursion tracks only the corner/edge permutations (cpA/epA through
// PERM_CP/PERM_EP) plus the twist/flip/slice coordinates — no full cubie
// state is maintained. Children are tried in ascending child-h1 order so
// that, when a cap stops the collection early, the leaves already found
// are the most promising ones.
let startCube = null;
let cpA = null, epA = null;
let tw = 0, fl = 0, sl = 0;
const _tcp = new Array(8), _tep = new Array(12);
function doPerm(m) {
  const pc = PERM_CP[m], pe = PERM_EP[m];
  for (let i = 0; i < 8; i++) _tcp[i] = cpA[pc[i]];
  for (let i = 0; i < 12; i++) _tep[i] = epA[pe[i]];
  for (let i = 0; i < 8; i++) cpA[i] = _tcp[i];
  for (let i = 0; i < 12; i++) epA[i] = _tep[i];
  tw = twistMove[tw * 18 + m];
  fl = flipMove[fl * 18 + m];
  sl = sliceMove[sl * 18 + m];
}
function undoPerm(m) {
  const face = (m / 3) | 0, p = m % 3;
  doPerm(face * 3 + (p === 0 ? 2 : p === 2 ? 0 : 1));
}
function resetSearchState() {
  cpA = startCube.cp.slice();
  epA = startCube.ep.slice();
  tw = twistOf(startCube); fl = flipOf(startCube); sl = sliceRank(startCube.ep);
  path1 = [];
}

// Collect G1 leaves at exactly phase-1 depth `d1`: states reachable in d1
// moves whose twist/flip/slice are solved. Leaves are deduplicated by
// their phase-2 coordinates (same coordinates => same phase-2 options).
// Stops early when the node budget for this collection is spent.
let collectLeavesList = [];
let collectSeen = null;
let collectCapHit = false;
const COLLECT_NODE_CAP = 800000;
const COLLECT_LEAF_CAP = 8000;
let collectStartNodes = 0;
const C_W = 18, C_D = 13;
const cMi = new Int32Array(C_D * C_W), cH = new Int32Array(C_D * C_W);
const _spA = new Array(4);
function collectDfs(depth, maxDepth, prevFace) {
  if (abortSearch || collectCapHit) return;
  nodes++;
  if (nodes > nodeBudget) { abortSearch = true; return; }
  if (nodes - collectStartNodes > COLLECT_NODE_CAP) { collectCapHit = true; return; }
  const h = h1(tw, fl, sl);
  if (depth + h > maxDepth) return;
  if (depth === maxDepth) {
    if (h === 0) {
      const cp = permRank(cpA, 8), ep = permRank(epA, 8);
      for (let i = 0; i < 4; i++) _spA[i] = epA[8 + i] - 8;
      const sp = permRank(_spA, 4);
      const key = (cp * 40320 + ep) * 24 + sp;
      if (!collectSeen.has(key) && collectLeavesList.length < COLLECT_LEAF_CAP) {
        collectSeen.add(key);
        collectLeavesList.push({ p1: path1.slice(), cp, ep, sp, h2: h2(cp, ep, sp) });
      }
    }
    return;
  }
  const base = depth * C_W;
  let n = 0;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (sameFaceBlocked(face, prevFace)) continue;
    const ch = h1(twistMove[tw * 18 + m], flipMove[fl * 18 + m], sliceMove[sl * 18 + m]);
    if (depth + 1 + ch > maxDepth) continue;
    let j = n++;
    while (j > 0 && cH[base + j - 1] > ch) {
      cH[base + j] = cH[base + j - 1]; cMi[base + j] = cMi[base + j - 1];
      j--;
    }
    cH[base + j] = ch; cMi[base + j] = m;
  }
  for (let j = 0; j < n; j++) {
    const m = cMi[base + j];
    doPerm(m);
    path1.push(m);
    collectDfs(depth + 1, maxDepth, (m / 3) | 0);
    path1.pop();
    undoPerm(m);
    if (abortSearch || collectCapHit) return;
  }
}

// Pass A only: for each phase-1 depth, collect G1 leaves, try phase 2 on
// the most promising (smallest phase-2 heuristic) first, keep the best total.
function solveVariantA(cube0, budget) {
  nodes = 0;
  nodeBudget = budget;
  abortSearch = false;
  startCube = cube0;
  resetSearchState();
  if (isSolved(cube0)) return [];
  const h1init = h1(tw, fl, sl);
  collectSeen = new Set();
  let best = null;
  for (let d1 = h1init; d1 <= 12; d1++) {
    if (best && d1 >= best.length) break; // deeper phase 1 cannot beat best
    resetSearchState();
    collectLeavesList = [];
    collectCapHit = false;
    collectStartNodes = nodes;
    collectDfs(0, d1, -1);
    if (abortSearch) break;
    collectLeavesList.sort((a, b) => (a.h2 - b.h2) || (a.p1.length - b.p1.length));
    for (const leaf of collectLeavesList) {
      if (abortSearch) break;
      const lim = best ? (best.length - 1 - leaf.p1.length) : P2_LIMIT_QUICK;
      if (lim < leaf.h2) continue;
      const sol2 = phase2(leaf.cp, leaf.ep, leaf.sp, lim);
      if (sol2) {
        const total = leaf.p1.concat(sol2);
        if (!best || total.length < best.length) best = total;
      }
      if (abortSearch) break;
    }
    if (abortSearch) break;
  }
  return best;
}

function solveCube(cube0) {
  const invX = invertFacePerm(SIGMA_X);
  const invZ = invertFacePerm(SIGMA_Z);
  const variants = [{ cube: cube0, budget: 3500000, map: null }];
  const cx = relabelCube(cube0, SIGMA_X, RINV_X);
  if (cx) variants.push({ cube: cx, budget: 3500000, map: (m) => remapMovesFace(m, invX) });
  const cz = relabelCube(cube0, SIGMA_Z, RINV_Z);
  if (cz) variants.push({ cube: cz, budget: 2000000, map: (m) => remapMovesFace(m, invZ) });
  variants.push({ cube: invertCube(cube0), budget: 1200000, map: invertMoves });
  let best = null;
  for (const v of variants) {
    if (best && best.length <= 17) break;
    const b = solveVariantA(v.cube, v.budget);
    if (!b) continue;
    const mapped = v.map ? v.map(b) : b;
    const chk = { cp: cube0.cp.slice(), co: cube0.co.slice(), ep: cube0.ep.slice(), eo: cube0.eo.slice() };
    applyMoves(chk, mapped);
    if (!isSolved(chk)) continue; // never trust an unverified mapping
    if (!best || mapped.length < best.length) best = mapped;
  }
  return best;
}

// ---------------------------------------------------------------- main
const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

buildMoveTables();
buildPruneTables();
buildPermTables();

const ids = readdirSync(INPUT_DIR).sort();
for (const id of ids) {
  const text = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
  const cube = cubeFromFacelets(text);
  let moves = null;
  if (cube) moves = solveCube(cube);
  // Safety: replay and only write a verified solution.
  let ok = false;
  if (moves) {
    const check = cubeFromFacelets(text);
    applyMoves(check, moves);
    ok = isSolved(check);
  }
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), ok ? moves.map((m) => MOVE_NAME[m]).join(' ') + '\n' : '\n');
}
