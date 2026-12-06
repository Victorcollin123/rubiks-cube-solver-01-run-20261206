// Rubik's Cube solver — a fresh, self-contained Kociemba two-phase solver.
//
// One program answers a whole set: it reads /input/<id>/cube.txt (a 54-letter
// Kociemba facelet string, faces U R F D L B) and writes /output/<id>/solution.txt
// (moves separated by spaces, half-turn metric). Node 22, no dependencies, no
// network, no clock reads: every search is budgeted in nodes, never in wall time,
// so two runs on the same set write the same bytes.
//
// Method: Herbert Kociemba's two-phase algorithm, implemented here from the
// cube's geometry. Phase 1 drives the cube into the subgroup H = <U, D, R2, F2,
// L2, B2> (corners and edges oriented, middle-slice edges in the slice) with an
// IDA* search over two combined pruning tables; phase 2 solves inside H with a
// second IDA* over two more pruning tables. The solver tries six whole-cube
// orientations (each face on top in turn), keeps the shortest solution, then
// polishes it by re-searching with a shorter bound.
// Every candidate solution is replayed on the original cube before it is kept.
//
// Local run on the practice set:
//   mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube model
// Faces in Kociemba order. Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB;
// edges UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR. A cubie state is
// cp/co (8 corners) and ep/eo (12 edges): cp[i] is the cubie sitting at
// position i, co[i] its twist (0..2), eo[i] its flip (0..1).
const FACES = 'URFDLB';
const FACE_IDX = (f) => FACES.indexOf(f);
const FL = (face, n) => 9 * FACE_IDX(face) + n - 1; // facelet index, 1-based n

// Each corner's three facelets, in the order its colours are named (the first
// facelet is the U/D one, which fixes the twist). Each edge's two facelets.
const CORNER_FACELET = [
  [FL('U', 9), FL('R', 1), FL('F', 3)], [FL('U', 7), FL('F', 1), FL('L', 3)],
  [FL('U', 1), FL('L', 1), FL('B', 3)], [FL('U', 3), FL('B', 1), FL('R', 3)],
  [FL('D', 3), FL('F', 9), FL('R', 7)], [FL('D', 1), FL('L', 9), FL('F', 7)],
  [FL('D', 7), FL('B', 9), FL('L', 7)], [FL('D', 9), FL('R', 9), FL('B', 7)],
];
const EDGE_FACELET = [
  [FL('U', 6), FL('R', 2)], [FL('U', 8), FL('F', 2)], [FL('U', 4), FL('L', 2)], [FL('U', 2), FL('B', 2)],
  [FL('D', 6), FL('R', 8)], [FL('D', 2), FL('F', 8)], [FL('D', 4), FL('L', 8)], [FL('D', 8), FL('B', 8)],
  [FL('F', 6), FL('R', 4)], [FL('F', 4), FL('L', 6)], [FL('B', 6), FL('L', 4)], [FL('B', 4), FL('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The six clockwise quarter turns, as cubie permutations and orientation
// deltas. Applying a turn m to a cube c gives, at each position `to`,
// cp[to] = c.cp[m.cp[to]] and co[to] = (c.co[m.cp[to]] + m.co[to]) % 3 (and
// the same shape for edges, mod 2). These six tables are the cube's geometry:
// which cubies each face turn cycles and how it twists or flips them.
const QUARTER = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Compose two turns a then b (apply a, then b) into one turn table.
function composeTurn(a, b) {
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let to = 0; to < 8; to++) { const f = b.cp[to]; cp[to] = a.cp[f]; co[to] = (a.co[f] + b.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const f = b.ep[to]; ep[to] = a.ep[f]; eo[to] = (a.eo[f] + b.eo[to]) % 2; }
  return { cp, co, ep, eo };
}

// The 18 moves: move m = face * 3 + power, power 0 quarter, 1 half, 2 counter.
const MOVES = [];
for (let f = 0; f < 6; f++) {
  MOVES.push(QUARTER[f]);
  MOVES.push(composeTurn(QUARTER[f], QUARTER[f]));
  MOVES.push(composeTurn(MOVES[f * 3 + 1], QUARTER[f]));
}
const MOVE_NAME = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const FACE_OF = (m) => (m / 3) | 0;

// Phase 2's moves: U, U2, U', D, D2, D' and R2, F2, L2, B2.
const MOVES2 = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// A cube state: four flat arrays. Kept as plain arrays for speed of copying.
function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c) { return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() }; }
function applyMove(c, m) {
  const t = MOVES[m];
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let to = 0; to < 8; to++) { const f = t.cp[to]; cp[to] = c.cp[f]; co[to] = (c.co[f] + t.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const f = t.ep[to]; ep[to] = c.ep[f]; eo[to] = (c.eo[f] + t.eo[to]) % 2; }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}
function applyMoves(c, moves) { for (const m of moves) applyMove(c, m); return c; }
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}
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
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j; c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]]; const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j; c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}
function parseMoves(text) {
  const out = [];
  for (const tok of text.split(/\s+/)) {
    if (tok === '') continue;
    const m = /^([URFDLB])([2']?)$/.exec(tok);
    if (m === null) return null;
    out.push(FACE_IDX(m[1]) * 3 + (m[2] === '' ? 0 : m[2] === '2' ? 1 : 2));
  }
  return out;
}

// ------------------------------------------------------------- coordinates
// Phase-1 coordinates: twist (corner twists, 3^7 = 2187), flip (edge flips,
// 2^11 = 2048) and slice (positions of the four middle-slice edges FR, FL,
// BL, BR among the 12 edge positions, C(12,4) = 495). Phase-2 coordinates:
// corner permutation (8! = 40320), edge permutation of the eight U/D edges
// (8! = 40320) and slice permutation (the order of the four slice edges in
// their four home positions, 4! = 24).
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const C12_4 = 495;
const COMB = (() => {
  const c = [];
  for (let n = 0; n <= 12; n++) { c[n] = []; for (let k = 0; k <= 8; k++) c[n][k] = k === 0 ? 1 : n === 0 ? 0 : c[n - 1][k - 1] + c[n - 1][k]; }
  return c;
})();
function twistIndex(co) { let x = 0; for (let i = 6; i >= 0; i--) x = x * 3 + co[i]; return x; }
function flipIndex(eo) { let x = 0; for (let i = 10; i >= 0; i--) x = x * 2 + eo[i]; return x; }
// Positions holding a slice edge (edges 8..11), as a combination index.
// Ranked so the solved state (slice edges in positions 8..11) is 0: the raw
// combinatorial rank of {8,9,10,11} is 494, so the index is 494 minus it.
function sliceIndex(ep) {
  let x = 0; let k = 4;
  for (let p = 11; p >= 0; p--) {
    if (ep[p] >= 8) { x += COMB[p][k]; k--; if (k === 0) break; }
  }
  return 494 - x;
}
function permIndex(p, n) {
  let x = 0;
  for (let i = 0; i < n; i++) { let s = 0; for (let j = i + 1; j < n; j++) if (p[j] < p[i]) s++; x += s * FACT[n - 1 - i]; }
  return x;
}
function cornerPermIndex(cp) { return permIndex(cp, 8); }
function edgePermIndex(ep) { return permIndex(ep.slice(0, 8), 8); }
function slicePermIndex(ep) { return permIndex(ep.slice(8, 12).map((e) => e - 8), 4); }

// Move tables for each coordinate, built by applying each move to a cube that
// realises the coordinate and reading the coordinate back. A coordinate's
// transition depends only on the coordinate itself, so one representative per
// value is enough.
function buildCoordMoveTables() {
  const twistMove = new Int32Array(2187 * 18);
  const flipMove = new Int32Array(2048 * 18);
  const sliceMove = new Int32Array(495 * 18);
  const cpMove = new Int32Array(40320 * 10);
  const epMove = new Int32Array(40320 * 10);
  const spMove = new Int32Array(24 * 10);
  // Phase-2 moves: U, U2, U', D, D2, D' (0,1,2,9,10,11) and R2, L2, F2, B2 (4,7,13,16).
  const P2MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];
  // Twist: representative co from the index (co[7] fixed by the twist sum).
  for (let t = 0; t < 2187; t++) {
    let v = t; const co = new Array(8).fill(0); let s = 0;
    for (let i = 0; i < 7; i++) { co[i] = v % 3; v = (v / 3) | 0; s += co[i]; }
    co[7] = (3 - (s % 3)) % 3;
    const c = solvedCube(); c.co = co;
    for (let m = 0; m < 18; m++) { const d = cloneCube(c); applyMove(d, m); twistMove[t * 18 + m] = twistIndex(d.co); }
  }
  // Flip: representative eo from the index (eo[11] fixed by the flip sum).
  for (let f = 0; f < 2048; f++) {
    let v = f; const eo = new Array(12).fill(0); let s = 0;
    for (let i = 0; i < 11; i++) { eo[i] = v % 2; v = (v / 2) | 0; s += eo[i]; }
    eo[11] = s % 2;
    const c = solvedCube(); c.eo = eo;
    for (let m = 0; m < 18; m++) { const d = cloneCube(c); applyMove(d, m); flipMove[f * 18 + m] = flipIndex(d.eo); }
  }
  // Slice: representative ep placing slice edges at the indexed positions.
  // The stored index is 494 minus the combinatorial rank; unrank that.
  for (let s = 0; s < 495; s++) {
    const ep = new Array(12).fill(-1);
    let rem = 494 - s; let k = 4; const pos = [];
    for (let p = 11; p >= 0 && k > 0; p--) {
      if (rem >= COMB[p][k]) { rem -= COMB[p][k]; pos.push(p); k--; }
    }
    // The loop above picks positions in decreasing order; place slice edges there.
    const sliceEdges = [8, 9, 10, 11]; let si = 0;
    const otherEdges = [0, 1, 2, 3, 4, 5, 6, 7]; let oi = 0;
    for (let p = 0; p < 12; p++) ep[p] = pos.includes(p) ? sliceEdges[si++] : otherEdges[oi++];
    const c = solvedCube(); c.ep = ep;
    for (let m = 0; m < 18; m++) { const d = cloneCube(c); applyMove(d, m); sliceMove[s * 18 + m] = sliceIndex(d.ep); }
  }
  // Corner / edge / slice permutation tables over the ten phase-2 moves.
  for (let p = 0; p < 40320; p++) {
    const cp = permFromIndex(p, 8); const ep8 = permFromIndex(p, 8);
    const c1 = solvedCube(); c1.cp = cp;
    const c2 = solvedCube(); for (let i = 0; i < 8; i++) c2.ep[i] = ep8[i];
    for (let j = 0; j < 10; j++) {
      const m = P2MOVES[j];
      const d1 = cloneCube(c1); applyMove(d1, m); cpMove[p * 10 + j] = cornerPermIndex(d1.cp);
      const d2 = cloneCube(c2); applyMove(d2, m); epMove[p * 10 + j] = edgePermIndex(d2.ep);
    }
  }
  for (let p = 0; p < 24; p++) {
    const sp = permFromIndex(p, 4).map((e) => e + 8);
    const c = solvedCube(); for (let i = 0; i < 4; i++) c.ep[8 + i] = sp[i];
    for (let j = 0; j < 10; j++) {
      const d = cloneCube(c); applyMove(d, P2MOVES[j]); spMove[p * 10 + j] = slicePermIndex(d.ep);
    }
  }
  return { twistMove, flipMove, sliceMove, cpMove, epMove, spMove, P2MOVES };
}
function permFromIndex(x, n) {
  const avail = []; for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const k = (x / f) | 0; x -= k * f; p[i] = avail.splice(k, 1)[0]; }
  return p;
}

// Combined twist+slice pruning table (index twist * 495 + slice), BFS over
// the 18 moves. Together with flipSlice it is the strong phase-1 heuristic:
// the true distance of the (twist, slice) pair, which lower-bounds the
// moves still needed. (Twist alone reaches only 6; paired with the slice it
// reaches much further, so the search prunes far earlier.)
function bfsTwistSlice(twistMove, sliceMove) {
  const size = 2187 * 495;
  const dist = new Int8Array(size).fill(-1);
  dist[0] = 0;
  const queue = new Int32Array(size);
  let head = 0; let tail = 1; queue[0] = 0;
  while (head < tail) {
    const cur = queue[head++]; const d = dist[cur];
    const t = (cur / 495) | 0; const s = cur % 495;
    for (let m = 0; m < 18; m++) {
      const nxt = twistMove[t * 18 + m] * 495 + sliceMove[s * 18 + m];
      if (dist[nxt] < 0) { dist[nxt] = d + 1; queue[tail++] = nxt; }
    }
  }
  return dist;
}
// Combined flip+slice pruning table (index flip * 495 + slice), BFS over the
// 18 moves. This is the strong phase-1 heuristic: the true distance of the
// (flip, slice) pair, which lower-bounds the moves still needed.
function bfsFlipSlice(flipMove, sliceMove) {
  const size = 2048 * 495;
  const dist = new Int8Array(size).fill(-1);
  dist[0] = 0;
  const queue = new Int32Array(size);
  let head = 0; let tail = 1; queue[0] = 0;
  while (head < tail) {
    const cur = queue[head++]; const d = dist[cur];
    const f = (cur / 495) | 0; const s = cur % 495;
    for (let m = 0; m < 18; m++) {
      const nxt = flipMove[f * 18 + m] * 495 + sliceMove[s * 18 + m];
      if (dist[nxt] < 0) { dist[nxt] = d + 1; queue[tail++] = nxt; }
    }
  }
  return dist;
}
// Combined phase-2 tables: (corner perm, slice perm) and (edge perm, slice
// perm), BFS over the ten phase-2 moves.
function bfsPhase2Pair(permMove, spMove, P2MOVES) {
  const size = 40320 * 24;
  const dist = new Int8Array(size).fill(-1);
  dist[0] = 0;
  const queue = new Int32Array(size);
  let head = 0; let tail = 1; queue[0] = 0;
  while (head < tail) {
    const cur = queue[head++]; const d = dist[cur];
    const p = (cur / 24) | 0; const s = cur % 24;
    for (let j = 0; j < 10; j++) {
      const nxt = permMove[p * 10 + j] * 24 + spMove[s * 10 + j];
      if (dist[nxt] < 0) { dist[nxt] = d + 1; queue[tail++] = nxt; }
    }
  }
  return dist;
}


// ------------------------------------------------------------------ search
// A search budget is a plain node counter shared by every search for one
// cube: fixed numbers of nodes, never wall time, so the run is deterministic.
function makeBudget(nodes) { return { left: nodes }; }

// Move-order pruning for IDA*: after a move of face f, the next move may not
// be the same face (it would undo or extend it), and of a pair of opposite
// faces (U/D, R/L, F/B) only the canonically first may follow the second,
// because opposite-face moves commute and the other order reaches the same
// cube. Both rules only cut duplicate paths to the same state.
const OPPOSITE = [3, 4, 5, 0, 1, 2];
function moveAllowed(prevFace, face) {
  if (prevFace < 0) return true;
  if (face === prevFace) return false;
  if (OPPOSITE[prevFace] === face && face < prevFace) return false;
  return true;
}

// Phase-1 heuristic: the max of the two combined pruning tables — the true
// distance of the (flip, slice) pair and of the (twist, slice) pair. Either
// alone lower-bounds the moves still needed to reach the subgroup.
function dist1(tw, fl, sl, T) {
  return Math.max(T.flipSlicePrun[fl * 495 + sl], T.twistSlicePrun[tw * 495 + sl]);
}

// Integrated two-phase search: DFS phase 1 to exactly depth d1; at every
// phase-1 goal node reached, run phase 2 (capped at bestRef.len - 1 - d1,
// read live so a solution found mid-search tightens the bound at once, and
// at perCallNodes nodes) and report each complete solution through
// onSolution. A goal node whose last move is itself a phase-2 move is
// skipped: the same full solution is also reached from the shorter phase-1
// path without that move, so trying phase 2 there only duplicates work.
// Returns the number of phase-1 goal nodes tried.
function integratedSearch(tw0, fl0, sl0, d1, maxGoals, perCallNodes, budget, T, cube, bestRef, onSolution) {
  const path = new Array(d1);
  let goals = 0; let stopped = false;
  dfs1(tw0, fl0, sl0, 0, -1);
  return goals;
  function dfs1(tw, fl, sl, depth, prevFace) {
    if (stopped || budget.left <= 0) return;
    budget.left--;
    if (depth + dist1(tw, fl, sl, T) > d1) return;
    if (dist1(tw, fl, sl, T) === 0) {
      if (depth !== d1) return;
      goals++;
      if (d1 === 0 || !IN_MOVES2[path[d1 - 1]]) {
        const mid = cloneCube(cube); applyMoves(mid, path);
        const call = Math.min(perCallNodes, budget.left);
        const b2 = makeBudget(call);
        const p2 = searchPhase2(cornerPermIndex(mid.cp), edgePermIndex(mid.ep), slicePermIndex(mid.ep), Math.max(0, bestRef.len - 1 - d1), b2, T);
        budget.left -= (call - b2.left);
        if (p2 !== null) { if (onSolution(path.concat(p2))) stopped = true; }
      }
      if (goals >= maxGoals) stopped = true;
      return;
    }
    if (depth === d1) return;
    for (let m = 0; m < 18; m++) {
      const f = FACE_OF(m);
      if (!moveAllowed(prevFace, f)) continue;
      path[depth] = m;
      dfs1(T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m], T.sliceMove[sl * 18 + m], depth + 1, f);
      if (stopped || budget.left <= 0 || goals >= maxGoals) return;
    }
  }
}

// Phase-2 IDA*: from a phase-1-goal cube's (corner perm, edge perm, slice
// perm) coordinates, find a move list of length at most `maxDepth` over the
// ten phase-2 moves that solves it. The heuristic is the max of the two
// combined projection distances. Returns the move list or null.
function searchPhase2(cp, ep, sp, maxDepth, budget, T) {
  const path = new Array(maxDepth);
  let found = null;
  let foundDepth = 0;
  const h0 = Math.max(T.cpSlicePrun[cp * 24 + sp], T.epSlicePrun[ep * 24 + sp]);
  for (let bound = h0; bound <= maxDepth && found === null; bound++) {
    if (dfs2(cp, ep, sp, 0, bound, -1, path, budget, T)) found = path.slice(0, foundDepth);
  }
  return found;
  function dfs2(cpI, epI, spI, depth, bound, prevFace, path, budget, T) {
    if (budget.left-- <= 0) return false;
    const h = Math.max(T.cpSlicePrun[cpI * 24 + spI], T.epSlicePrun[epI * 24 + spI]);
    if (depth + h > bound) return false;
    if (h === 0) { foundDepth = depth; return true; }
    if (depth === bound) return false;
    for (let j = 0; j < 10; j++) {
      const m = T.P2MOVES[j]; const f = FACE_OF(m);
      if (!moveAllowed(prevFace, f)) continue;
      path[depth] = m;
      if (dfs2(T.cpMove[cpI * 10 + j], T.epMove[epI * 10 + j], T.spMove[spI * 10 + j], depth + 1, bound, f, path, budget, T)) return true;
      if (budget.left <= 0) return false;
    }
    return false;
  }
}

// Solve one cube in one orientation: first solutions, then polish rounds
// that accept only strictly shorter totals. `budget` is the node allowance
// for this cube in this orientation. Returns the best move list found, or
// null. Phase 1 enumerates several shortest paths (the first is rarely the
// one with the shortest phase-2 completion); phase 2 takes the shortest
// completion of each, capped so it can only beat the current best.
function solveOriented(cube, budget, T) {
  const tw0 = twistIndex(cube.co); const fl0 = flipIndex(cube.eo); const sl0 = sliceIndex(cube.ep);
  const h1 = dist1(tw0, fl0, sl0, T);
  const bestRef = { len: 25 }; // accept at most 24 moves on the first pass
  let best = null;
  const consider = (total) => {
    if (total.length < bestRef.len) { best = total; bestRef.len = total.length; }
    return false;
  };
  // Increasing phase-1 depth, enumerating every phase-1 state at each depth
  // (no goal cap: the node budget is the only limit) and completing each in
  // phase 2 within the moves left. The depth runs up to the best total, not
  // just 12: a long phase-1 prefix with a tiny phase-2 completion can still
  // be the shortest total, and those states are only reached at larger
  // depths. As solutions improve, bestRef.len tightens the bound for every
  // later phase-2 call, so the search keeps hunting for strictly shorter
  // totals until the budget is spent.
  for (let d1 = h1; d1 < bestRef.len && budget.left > 0; d1++) {
    integratedSearch(tw0, fl0, sl0, d1, Infinity, 200000, budget, T, cube, bestRef, consider);
  }
  if (best === null) {
    // Nothing within 24 moves: fall back to accepting up to 30.
    bestRef.len = 31;
    for (let d1 = h1; d1 < bestRef.len && budget.left > 0; d1++) {
      integratedSearch(tw0, fl0, sl0, d1, Infinity, 200000, budget, T, cube, bestRef, consider);
      if (best !== null) break;
    }
  }
  return best;
}

// ------------------------------------------------------------ orientations
// A whole-cube rotation, built from 3D coordinates: every facelet has a
// position (x, y, z) on the cube surface and an outward normal; a rotation is
// a signed permutation matrix, applied to both. Rotating the cube permutes
// its facelets and renames its colours. Three orientations are tried: the
// cube as given, rolled so F is on top, and yawed so R is in front — each
// puts a different pair of faces on the UD axis, which is what phase 1 sees.
const FACELET_XYZ = (() => {
  // Facelet (face, row, col) with row/col 0..2 read as the face is seen from
  // outside, U up: position on the face plane, normal out of the face. (For
  // U, F is at the bottom of the picture; for D, F is at the top.)
  const out = [];
  const faceDef = [
    { n: [0, 1, 0], u: [1, 0, 0], v: [0, 0, 1] },   // U: right = +x, down = +z
    { n: [1, 0, 0], u: [0, 0, -1], v: [0, -1, 0] }, // R: right = -z, down = -y
    { n: [0, 0, 1], u: [1, 0, 0], v: [0, -1, 0] },  // F: right = +x, down = -y
    { n: [0, -1, 0], u: [1, 0, 0], v: [0, 0, -1] }, // D: right = +x, down = -z
    { n: [-1, 0, 0], u: [0, 0, 1], v: [0, -1, 0] }, // L: right = +z, down = -y
    { n: [0, 0, -1], u: [-1, 0, 0], v: [0, -1, 0] },// B: right = -x, down = -y
  ];
  for (let f = 0; f < 6; f++) {
    const d = faceDef[f];
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
      const p = [0, 0, 0];
      for (let k = 0; k < 3; k++) p[k] = d.n[k] + (c - 1) * d.u[k] + (r - 1) * d.v[k];
      out.push({ p, n: d.n });
    }
  }
  return out;
})();
const FACE_NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
function rotationPerm(matrix) {
  // A rotation M sends the sticker at old facelet j to the new facelet i
  // with M * p_j = p_i. So perm[i] is the old facelet with p_j = M^T * p_i
  // (M is a signed permutation matrix, so M^-1 = M^T). faceMap[f] is the
  // original face g with M * n_g = n_f: turning face f of the rotated cube
  // is turning face g of the original, same direction. rename[g] is the face
  // g's stickers are called in the rotated frame (g moved to that face's
  // place), so the rotated facelet string stays a valid cube: its centres
  // still name their own faces.
  const perm = new Array(54); const faceMap = new Array(6);
  const key = (p, n) => p.join(',') + '|' + n.join(',');
  const lookup = new Map();
  for (let i = 0; i < 54; i++) lookup.set(key(FACELET_XYZ[i].p, FACELET_XYZ[i].n), i);
  const applyT = (v) => {
    const o = [0, 0, 0];
    for (let r = 0; r < 3; r++) for (let k = 0; k < 3; k++) o[r] += matrix[k][r] * v[k];
    return o;
  };
  for (let i = 0; i < 54; i++) perm[i] = lookup.get(key(applyT(FACELET_XYZ[i].p), applyT(FACELET_XYZ[i].n)));
  for (let f = 0; f < 6; f++) {
    const ng = applyT(FACE_NORMALS[f]);
    faceMap[f] = FACE_NORMALS.findIndex((v) => v[0] === ng[0] && v[1] === ng[1] && v[2] === ng[2]);
  }
  const rename = new Array(6);
  for (let f = 0; f < 6; f++) rename[faceMap[f]] = f;
  return { perm, faceMap, rename };
}
// Rotate a facelet string: the sticker now on facelet i is the one the
// rotation brought there, recoloured by where its face went.
function rotateFacelets(s, rot) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = FACES[rot.rename[FACE_IDX(s[rot.perm[i]])]];
  return out.join('');
}
// The six rotations, as matrices in (x right, y up, z out of F) coords: one
// with each face on top — identity (U), roll +90 about x (F), roll -90
// about x (B), roll 180 about x (D), yaw +90 about y (R), yaw -90 about y
// (L). Each puts a different face on top, so phase 1 sees a different axis.
const ROTATIONS = [
  { matrix: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], name: 'identity' },
  { matrix: [[1, 0, 0], [0, 0, -1], [0, 1, 0]], name: 'roll-U-to-F' },
  { matrix: [[1, 0, 0], [0, 0, 1], [0, -1, 0]], name: 'roll-U-to-B' },
  { matrix: [[1, 0, 0], [0, -1, 0], [0, 0, -1]], name: 'roll-U-to-D' },
  { matrix: [[0, 0, 1], [0, 1, 0], [-1, 0, 0]], name: 'yaw-F-to-R' },
  { matrix: [[0, 0, -1], [0, 1, 0], [1, 0, 0]], name: 'yaw-F-to-L' },
].map((r) => ({ ...r, ...rotationPerm(r.matrix) }));
// A move on face f in the rotated frame is the same turn of faceMap[f] in
// the original frame, with the same power: a rigid rotation preserves
// clockwise as seen from outside.
function unrotateMoves(moves, rot) {
  return moves.map((m) => rot.faceMap[FACE_OF(m)] * 3 + (m % 3));
}

// Solve one cube: try each orientation with its own node budget, map the
// moves back, replay on the original cube, keep the shortest verified one.
function solveCube(cube, T) {
  const facelets = toFacelets(cube);
  let best = null;
  // Fixed node split across the six orientations (30M nodes a cube at most):
  // the identity frame gets the most, the alternates get a look-in. The
  // split keeps a full run near 20 s here, well inside the 60 s wall even
  // on a slower grader CPU, since the search is budgeted in nodes only.
  const PER_ORIENTATION = [6000000, 4800000, 4800000, 4800000, 4800000, 4800000];
  for (let oi = 0; oi < ROTATIONS.length; oi++) {
    const rot = ROTATIONS[oi];
    const rotated = fromFacelets(rotateFacelets(facelets, rot));
    if (rotated === null) continue;
    const budget = makeBudget(PER_ORIENTATION[oi]);
    const found = solveOriented(rotated, budget, T);
    if (found === null) continue;
    const back = unrotateMoves(found, rot);
    const check = cloneCube(cube); applyMoves(check, back);
    if (!isSolved(check)) continue;
    if (best === null || back.length < best.length) best = back;
  }
  return best;
}

// ------------------------------------------------------------------ driver
function main() {
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  // Build the coordinate move tables, then the pruning tables by BFS. This
  // is fixed work, done once: the search itself is then pure table lookup.
  const C = buildCoordMoveTables();
  const T = {
    ...C,
    flipSlicePrun: bfsFlipSlice(C.flipMove, C.sliceMove),
    twistSlicePrun: bfsTwistSlice(C.twistMove, C.sliceMove),
    cpSlicePrun: bfsPhase2Pair(C.cpMove, C.spMove, C.P2MOVES),
    epSlicePrun: bfsPhase2Pair(C.epMove, C.spMove, C.P2MOVES),
  };
  const ids = readdirSync(I).sort();
  for (const id of ids) {
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const cube = fromFacelets(facelets);
    let moves = [];
    if (cube !== null && !isSolved(cube)) moves = solveCube(cube, T) ?? [];
    // A null (no solution found within budget) still writes an answer: the
    // empty string is a valid format, worth no points, rather than no file.
    const text = moves.map(MOVE_NAME).join(' ');
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), text === '' ? '\n' : text + '\n');
  }
}
main();
