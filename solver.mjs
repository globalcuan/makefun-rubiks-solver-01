// Two-phase Rubik's Cube solver with length optimisation, written from scratch.
// Views over whole-cube rotations and a (twist, flip) pruning table sharpen
// the length search beyond the plain two-phase method.
//
// Design notes:
//  - The cube's geometry is derived from 3D coordinates at start-up: every
//    facelet gets a cubie position and an outward normal, a face turn is a
//    rotation of one layer, and the cubie move tables are extracted from the
//    resulting facelet permutations. Nothing is copied from any existing
//    solver; the only shared conventions are the public ones of the task
//    (facelet order U,R,F,D,L,B and the move names).
//  - On top of the cubie model sits Herbert Kociemba's two-phase method:
//    phase 1 drives twist/flip/slice coordinates to the G1 subgroup, phase 2
//    finishes inside G1. Pruning tables are bred by breadth-first search at
//    start-up; the repository ships no tables.
//  - The search is budgeted by node counters, never by the clock, so two
//    runs of the program on the same input produce byte-identical output.
//  - After a first solution is found, the solver keeps lowering a target
//    length and re-searches, and returns the shortest verified solution it
//    found within its work budget. The whole search runs under several
//    views of the cube: the cube and its inverse, each also conjugated by
//    whole-cube rotations that hand phase 1 a different axis, since the
//    two-phase split depends on which pair of faces plays the U/D role.
//  - A third phase-1 pruning table, bred over the (twist, flip) coordinate
//    pair, joins the two classic (twist, slice) and (flip, slice) tables;
//    the search prunes on the maximum of all three lower bounds.

// ---------------------------------------------------------------------------
// Facelet geometry
// ---------------------------------------------------------------------------

const FACE_NAMES = 'URFDLB';

// A facelet is identified by the cubie position (x, y, z) it sits on and its
// outward normal. Facelet index = face * 9 + row * 3 + col, rows and columns
// as seen looking at that face (U: row 0 at the back; D: row 0 at the front;
// B: column 0 at the right-hand side).
function faceletFrame(i) {
  const f = (i / 9) | 0;
  const r = ((i % 9) / 3) | 0;
  const c = i % 3;
  if (f === 0) return [c - 1, 1, r - 1, 0, 1, 0];
  if (f === 3) return [c - 1, -1, 1 - r, 0, -1, 0];
  if (f === 2) return [c - 1, 1 - r, 1, 0, 0, 1];
  if (f === 5) return [1 - c, 1 - r, -1, 0, 0, -1];
  if (f === 1) return [1, 1 - r, 1 - c, 1, 0, 0];
  return [-1, 1 - r, c - 1, -1, 0, 0];
}

// Clockwise quarter turn of one layer, seen from outside that face: the
// position (and normal) of every sticker in the layer rotates with it.
function turnVec(face, x, y, z) {
  if (face === 0) return [-z, y, x];
  if (face === 3) return [z, y, -x];
  if (face === 1) return [x, z, -y];
  if (face === 4) return [x, -z, y];
  if (face === 2) return [y, -x, z];
  return [-y, x, z];
}

function inLayer(face, x, y, z) {
  if (face === 0) return y === 1;
  if (face === 3) return y === -1;
  if (face === 1) return x === 1;
  if (face === 4) return x === -1;
  if (face === 2) return z === 1;
  return z === -1;
}

// faceletDest[face][i] = index the sticker at facelet i moves to under one
// clockwise quarter turn of that face.
const faceletDest = (() => {
  const byKey = new Map();
  const frames = [];
  for (let i = 0; i < 54; i++) {
    const fr = faceletFrame(i);
    frames.push(fr);
    const key = (fr[0] + 1) * 9 + (fr[1] + 1) * 3 + (fr[2] + 1) + 27 * ((fr[3] + 1) * 9 + (fr[4] + 1) * 3 + (fr[5] + 1));
    byKey.set(key, i);
  }
  const dest = [];
  for (let face = 0; face < 6; face++) {
    const perm = new Array(54);
    for (let i = 0; i < 54; i++) {
      const [x, y, z, nx, ny, nz] = frames[i];
      if (!inLayer(face, x, y, z)) { perm[i] = i; continue; }
      const p = turnVec(face, x, y, z);
      const n = turnVec(face, nx, ny, nz);
      const key = (p[0] + 1) * 9 + (p[1] + 1) * 3 + (p[2] + 1) + 27 * ((n[0] + 1) * 9 + (n[1] + 1) * 3 + (n[2] + 1));
      perm[i] = byKey.get(key);
    }
    dest.push(perm);
  }
  return dest;
})();

export function applyFaceletMove(facelets, move) {
  const face = (move / 3) | 0;
  const amount = move % 3; // 0: quarter, 1: half, 2: three quarters
  let cur = facelets;
  for (let t = 0; t <= amount; t++) {
    const perm = faceletDest[face];
    const next = new Array(54);
    for (let i = 0; i < 54; i++) next[perm[i]] = cur[i];
    cur = next.join('');
  }
  return cur;
}

export const SOLVED_FACELETS = (() => {
  let s = '';
  for (let f = 0; f < 6; f++) s += FACE_NAMES[f].repeat(9);
  return s;
})();

// ---------------------------------------------------------------------------
// Cubie model
// ---------------------------------------------------------------------------

// Corner positions in order: URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB. Each
// entry lists the position's facelets, the U- or D-face facelet first and the
// other two in the same rotational order for every corner.
const CORNER_FACELETS = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const CORNER_HOME = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
// Edge positions in order: UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
// Each entry lists the edge's primary facelet first (the U/D facelet for
// U/D-layer edges, the F/B facelet for slice edges).
const EDGE_FACELETS = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const EDGE_HOME = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

const CORNER_ID = new Map(CORNER_HOME.map((t, i) => [t, i]));
const EDGE_ID = new Map(EDGE_HOME.map((t, i) => [[...t].sort().join(''), i]));
const EDGE_PRIMARY = EDGE_HOME.map((t) => t[0]);

export function parseFacelets(s) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELETS[i];
    const cols = [s[fl[0]], s[fl[1]], s[fl[2]]];
    let ori = 0;
    while (cols[ori] !== 'U' && cols[ori] !== 'D') ori++;
    cp[i] = CORNER_ID.get(cols[ori] + cols[(ori + 1) % 3] + cols[(ori + 2) % 3]);
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELETS[i];
    const c0 = s[fl[0]];
    const id = EDGE_ID.get(c0 < s[fl[1]] ? c0 + s[fl[1]] : s[fl[1]] + c0);
    ep[i] = id;
    eo[i] = c0 === EDGE_PRIMARY[id] ? 0 : 1;
  }
  return { cp, co, ep, eo };
}

export function toFacelets(cube) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = FACE_NAMES[f]; // centres never move
  for (let i = 0; i < 8; i++) {
    const home = CORNER_HOME[cube.cp[i]];
    const fl = CORNER_FACELETS[i];
    const o = cube.co[i];
    for (let k = 0; k < 3; k++) out[fl[k]] = home[(k - o + 3) % 3];
  }
  for (let i = 0; i < 12; i++) {
    const home = EDGE_HOME[cube.ep[i]];
    const fl = EDGE_FACELETS[i];
    out[fl[0]] = cube.eo[i] === 0 ? home[0] : home[1];
    out[fl[1]] = cube.eo[i] === 0 ? home[1] : home[0];
  }
  return out.join('');
}

const IDENTITY_CUBE = {
  cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
};

export function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

// out = x followed by move m, in the cubie representation.
export function applyCubie(x, m, out) {
  for (let i = 0; i < 8; i++) {
    const p = m.cp[i];
    out.cp[i] = x.cp[p];
    out.co[i] = (x.co[p] + m.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const p = m.ep[i];
    out.ep[i] = x.ep[p];
    out.eo[i] = x.eo[p] ^ m.eo[i];
  }
  return out;
}

// The 18 move cubes, extracted from the facelet permutations: apply the move
// to the solved facelet string, then read the cubies back off it.
export const MOVE_CUBES = (() => {
  const moves = [];
  for (let m = 0; m < 18; m++) {
    moves.push(parseFacelets(applyFaceletMove(SOLVED_FACELETS, m)));
  }
  return moves;
})();

export function invertCube(x) {
  const cpInv = new Array(8), epInv = new Array(12);
  for (let i = 0; i < 8; i++) cpInv[x.cp[i]] = i;
  for (let i = 0; i < 12; i++) epInv[x.ep[i]] = i;
  const y = { cp: cpInv, co: new Array(8), ep: epInv, eo: new Array(12) };
  for (let i = 0; i < 8; i++) y.co[i] = (3 - x.co[y.cp[i]]) % 3;
  for (let i = 0; i < 12; i++) y.eo[i] = x.eo[y.ep[i]];
  return y;
}

export function isSolvedCube(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ---------------------------------------------------------------------------
// Whole-cube rotations (extra phase-1 axes)
// ---------------------------------------------------------------------------
//
// The two-phase search is tied to one axis: the U/D pair whose orientation
// phase 1 fixes. Rotating the whole cube moves another pair of faces into
// that role, and the decomposition changes completely, so the same solver
// run under a rotated view often finds a shorter total. A rotation acts on
// states by conjugation; a solution of the rotated state maps back by
// renaming each move with the same conjugation.

function frameKey(fr) {
  return (fr[0] + 1) * 9 + (fr[1] + 1) * 3 + (fr[2] + 1) + 27 * ((fr[3] + 1) * 9 + (fr[4] + 1) * 3 + (fr[5] + 1));
}

function rotationPerm(rot) {
  const byKey = new Map();
  const frames = [];
  for (let i = 0; i < 54; i++) {
    const fr = faceletFrame(i);
    frames.push(fr);
    byKey.set(frameKey(fr), i);
  }
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const [x, y, z, nx, ny, nz] = frames[i];
    const p = rot(x, y, z);
    const n = rot(nx, ny, nz);
    perm[i] = byKey.get(frameKey([p[0], p[1], p[2], n[0], n[1], n[2]]));
  }
  return perm;
}

function permuteFacelets(s, perm) {
  const next = new Array(54);
  for (let i = 0; i < 54; i++) next[perm[i]] = s[i];
  return next.join('');
}

function cubeKey(c) {
  return c.cp.join(',') + ';' + c.co.join(',') + ';' + c.ep.join(',') + ';' + c.eo.join(',');
}

const MOVE_INDEX = new Map(MOVE_CUBES.map((c, i) => [cubeKey(c), i]));

function buildRotation(rot) {
  const R = parseFacelets(permuteFacelets(SOLVED_FACELETS, rotationPerm(rot)));
  const Rinv = invertCube(R);
  const s1 = cloneCube(IDENTITY_CUBE), s2 = cloneCube(IDENTITY_CUBE);
  const byR = new Array(18), byRinv = new Array(18);
  for (let m = 0; m < 18; m++) {
    byR[m] = MOVE_INDEX.get(cubeKey(applyCubie(applyCubie(R, MOVE_CUBES[m], s1), Rinv, s2)));
    byRinv[m] = MOVE_INDEX.get(cubeKey(applyCubie(applyCubie(Rinv, MOVE_CUBES[m], s1), R, s2)));
  }
  return { R, Rinv, byR, byRinv };
}

export const ROT_Z = buildRotation((x, y, z) => [-y, x, z]);
export const ROT_X = buildRotation((x, y, z) => [x, -z, y]);

export function conjugateCube(c, rot) {
  const s1 = cloneCube(IDENTITY_CUBE), s2 = cloneCube(IDENTITY_CUBE);
  return cloneCube(applyCubie(applyCubie(rot.Rinv, c, s1), rot.R, s2));
}

// ---------------------------------------------------------------------------
// Coordinates
// ---------------------------------------------------------------------------

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([]);
  for (let k = 0; k <= 12; k++) {
    CNK[n].push(k === 0 ? 1 : k > n ? 0 : CNK[n - 1][k - 1] + CNK[n - 1][k]);
  }
}

export function twistCoord(co) {
  let v = 0;
  for (let i = 0; i < 7; i++) v = v * 3 + co[i];
  return v;
}
function twistDigits(v) {
  const co = new Array(8);
  let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = v % 3; sum += co[i]; v = (v / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}

export function flipCoord(eo) {
  let v = 0;
  for (let i = 0; i < 11; i++) v = v * 2 + eo[i];
  return v;
}
function flipDigits(v) {
  const eo = new Array(12);
  let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = v % 2; sum += eo[i]; v = (v / 2) | 0; }
  eo[11] = sum % 2;
  return eo;
}

// Rank of the set of positions the four slice edges (ids 8..11) occupy.
export function sliceCoord(ep) {
  let v = 0, k = 0;
  for (let i = 0; i < 12; i++) {
    if (ep[i] >= 8) { k++; v += CNK[i][k]; }
  }
  return v;
}
function slicePositions(v) {
  const pos = [];
  let k = 4;
  for (let i = 11; i >= 0 && k > 0; i--) {
    if (v >= CNK[i][k]) { v -= CNK[i][k]; pos.push(i); k--; }
  }
  return pos.reverse();
}

export function permRank(a, n) {
  let v = 0;
  for (let i = 0; i < n - 1; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++;
    v = v * (n - i) + c;
  }
  return v;
}
export function permUnrank(v, items) {
  const pool = items.slice();
  const out = new Array(items.length);
  for (let i = 0; i < items.length; i++) {
    const f = FACT[items.length - 1 - i];
    const d = (v / f) | 0;
    v -= d * f;
    out[i] = pool.splice(d, 1)[0];
  }
  return out;
}

// ---------------------------------------------------------------------------
// Move tables over coordinates, and pruning tables
// ---------------------------------------------------------------------------

const G1_MOVES = [0, 1, 2, 9, 10, 11, 7, 4, 13, 16]; // U U2 U' D D2 D' F2 R2 L2 B2
const SLICE_HOME = sliceCoord(IDENTITY_CUBE.ep);

let T = null; // tables, built once by initTables()

function representative(kind, coord) {
  const c = cloneCube(IDENTITY_CUBE);
  if (kind === 'twist') c.co = twistDigits(coord);
  else if (kind === 'flip') c.eo = flipDigits(coord);
  else if (kind === 'slice') {
    const pos = slicePositions(coord);
    const inSlice = new Set(pos);
    let s = 8;
    for (const p of pos) c.ep[p] = s++;
    let f = 0;
    for (let i = 0; i < 12; i++) if (!inSlice.has(i)) c.ep[i] = f++;
  } else if (kind === 'cp') c.cp = permUnrank(coord, [0, 1, 2, 3, 4, 5, 6, 7]);
  else if (kind === 'ep') {
    const head = permUnrank(coord, [0, 1, 2, 3, 4, 5, 6, 7]);
    for (let i = 0; i < 8; i++) c.ep[i] = head[i];
  } else if (kind === 'sp') {
    const tail = permUnrank(coord, [8, 9, 10, 11]);
    for (let i = 0; i < 4; i++) c.ep[8 + i] = tail[i];
  }
  return c;
}

function coordMoveTable(kind, size, moves, extract) {
  const table = new Uint16Array(size * 18);
  const scratch = cloneCube(IDENTITY_CUBE);
  for (let coord = 0; coord < size; coord++) {
    const rep = representative(kind, coord);
    for (const m of moves) {
      applyCubie(rep, MOVE_CUBES[m], scratch);
      table[coord * 18 + m] = extract(scratch);
    }
  }
  return table;
}

// Breadth-first distances from the start cell; step(a, b, m) yields the next
// pair. Cells are indexed a * bSize + b.
function bfsPairs(aSize, bSize, startA, startB, moves, stepA, stepB) {
  const dist = new Uint8Array(aSize * bSize).fill(255);
  const queue = new Int32Array(aSize * bSize);
  let head = 0, tail = 0;
  const start = startA * bSize + startB;
  dist[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = (cur / bSize) | 0;
    const b = cur % bSize;
    const d = dist[cur] + 1;
    for (const m of moves) {
      const na = stepA(a, m);
      const nb = stepB(b, m);
      const idx = na * bSize + nb;
      if (dist[idx] === 255) { dist[idx] = d; queue[tail++] = idx; }
    }
  }
  return dist;
}

// Specialised BFS for the (twist, flip) pruning table: 2187 x 2048 cells is
// the largest table bred at start-up, so it gets a tight loop instead of the
// generic pair-walker's closures.
function bfsTwistFlip(twistMove, flipMove) {
  const dist = new Uint8Array(2187 * 2048).fill(255);
  const queue = new Int32Array(2187 * 2048);
  let head = 0, tail = 0;
  dist[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const cur = queue[head++];
    const a = (cur / 2048) | 0;
    const b = cur - a * 2048;
    const d = dist[cur] + 1;
    const aRow = a * 18, bRow = b * 18;
    for (let m = 0; m < 18; m++) {
      const idx = twistMove[aRow + m] * 2048 + flipMove[bRow + m];
      if (dist[idx] === 255) { dist[idx] = d; queue[tail++] = idx; }
    }
  }
  return dist;
}

export function initTables() {
  if (T) return T;
  const allMoves = Array.from({ length: 18 }, (_, i) => i);
  const twistMove = coordMoveTable('twist', 2187, allMoves, (c) => twistCoord(c.co));
  const flipMove = coordMoveTable('flip', 2048, allMoves, (c) => flipCoord(c.eo));
  const sliceMove = coordMoveTable('slice', 495, allMoves, (c) => sliceCoord(c.ep));
  const cpMove = coordMoveTable('cp', 40320, G1_MOVES, (c) => permRank(c.cp, 8));
  const epMove = coordMoveTable('ep', 40320, G1_MOVES, (c) => permRank(c.ep.slice(0, 8), 8));
  const spMove = coordMoveTable('sp', 24, G1_MOVES, (c) => permRank(c.ep.slice(8).map((v) => v - 8), 4));

  const prune1Twist = bfsPairs(2187, 495, 0, SLICE_HOME, allMoves,
    (a, m) => twistMove[a * 18 + m], (b, m) => sliceMove[b * 18 + m]);
  const prune1Flip = bfsPairs(2048, 495, 0, SLICE_HOME, allMoves,
    (a, m) => flipMove[a * 18 + m], (b, m) => sliceMove[b * 18 + m]);
  const prune1TF = bfsTwistFlip(twistMove, flipMove);
  const prune2Cp = bfsPairs(40320, 24, 0, 0, G1_MOVES,
    (a, m) => cpMove[a * 18 + m], (b, m) => spMove[b * 18 + m]);
  const prune2Ep = bfsPairs(40320, 24, 0, 0, G1_MOVES,
    (a, m) => epMove[a * 18 + m], (b, m) => spMove[b * 18 + m]);

  T = { twistMove, flipMove, sliceMove, cpMove, epMove, spMove, prune1Twist, prune1Flip, prune1TF, prune2Cp, prune2Ep };
  return T;
}

// ---------------------------------------------------------------------------
// Search
// ---------------------------------------------------------------------------

const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of U R F D L B
const faceOf = (m) => (m / 3) | 0;

// Phase-2 coordinates of a cubie cube that sits inside G1.
function phase2Coords(cube) {
  return [
    permRank(cube.cp, 8),
    permRank(cube.ep.slice(0, 8), 8),
    permRank(cube.ep.slice(8).map((v) => v - 8), 4),
  ];
}

function phase2Heuristic(cpC, epC, spC) {
  const a = T.prune2Cp[cpC * 24 + spC];
  const b = T.prune2Ep[epC * 24 + spC];
  return a > b ? a : b;
}

// Depth-bounded phase-2 search; returns true and fills `path` on success.
function phase2Dfs(cpC, epC, spC, depth, lastFace, path, ctx) {
  if (ctx.nodes <= 0) return false;
  ctx.nodes--;
  if (depth === 0) return cpC === 0 && epC === 0 && spC === 0;
  if (phase2Heuristic(cpC, epC, spC) > depth) return false;
  for (const m of G1_MOVES) {
    const f = faceOf(m);
    if (f === lastFace) continue;
    if (lastFace >= 0 && OPP[f] === lastFace && f < lastFace) continue;
    path.push(m);
    if (phase2Dfs(T.cpMove[cpC * 18 + m], T.epMove[epC * 18 + m], T.spMove[spC * 18 + m], depth - 1, f, path, ctx)) return true;
    path.pop();
    if (ctx.nodes <= 0) return false;
  }
  return false;
}

// One phase-2 attempt with its own node cap, so a single hard attempt can
// never eat the caller's whole budget. Returns { moves, used } or null.
function phase2Solve(cube, limit, forbiddenFirstFace, cap) {
  const [cpC, epC, spC] = phase2Coords(cube);
  const h = phase2Heuristic(cpC, epC, spC);
  const ctx = { nodes: cap };
  for (let d = h; d <= limit; d++) {
    const path = [];
    // lastFace = forbiddenFirstFace makes the first move avoid that face.
    if (phase2Dfs(cpC, epC, spC, d, forbiddenFirstFace, path, ctx)) {
      return { moves: path, used: cap - ctx.nodes };
    }
    if (ctx.nodes <= 0) return null;
  }
  return null;
}

// Enumerate phase-1 sequences of exactly depth d1 that reach G1; for each,
// onEndpoint(moves, endCube) may return true to stop the enumeration.
function phase1Enumerate(cube, d1, ctx, onEndpoint) {
  const t0 = twistCoord(cube.co), f0 = flipCoord(cube.eo), s0 = sliceCoord(cube.ep);
  const path = [];
  let endpoints = 0;

  function dfs(tw, fl, sl, depth, lastFace) {
    if (ctx.nodes <= 0 || ctx.stop) return;
    ctx.nodes--;
    if (depth === 0) {
      if (tw === 0 && fl === 0 && sl === SLICE_HOME) {
        endpoints++;
        if (endpoints > ctx.endpointCap) { ctx.stop = true; return; }
        // Replay the path on the cubie cube to get the phase-2 start state.
        if (onEndpoint(path.slice(), applyMoves(cube, path))) ctx.stop = true;
      }
      return;
    }
    const h1 = T.prune1Twist[tw * 495 + sl];
    const h2 = T.prune1Flip[fl * 495 + sl];
    const h3 = T.prune1TF[tw * 2048 + fl];
    if ((h1 > h2 ? (h1 > h3 ? h1 : h3) : (h2 > h3 ? h2 : h3)) > depth) return;
    for (let m = 0; m < 18; m++) {
      const f = faceOf(m);
      if (f === lastFace) continue;
      if (lastFace >= 0 && OPP[f] === lastFace && f < lastFace) continue;
      path.push(m);
      dfs(T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m], T.sliceMove[sl * 18 + m], depth - 1, f);
      path.pop();
      if (ctx.stop || ctx.nodes <= 0) return;
    }
  }

  dfs(t0, f0, s0, d1, -1);
  return endpoints;
}

// Solve one view of the cube within a node budget; returns the shortest
// verified move list found, or null.
function solveView(cube, budget) {
  const ctx = { nodes: budget, endpointCap: 50000, stop: false };
  const t0 = twistCoord(cube.co), f0 = flipCoord(cube.eo), s0 = sliceCoord(cube.ep);
  const h1 = Math.max(T.prune1Twist[t0 * 495 + s0], T.prune1Flip[f0 * 495 + s0], T.prune1TF[t0 * 2048 + f0]);
  let best = null;

  // Phase A: a first complete solution.
  for (let d1 = h1; d1 <= 16 && !best && ctx.nodes > 0; d1++) {
    ctx.stop = false;
    phase1Enumerate(cube, d1, ctx, (p1, end) => {
      const cap = Math.min(1000000, ctx.nodes);
      const r = phase2Solve(end, 26 - d1, p1.length ? faceOf(p1[p1.length - 1]) : -1, cap);
      if (r) ctx.nodes -= r.used;
      if (r) { best = p1.concat(r.moves); return true; }
      return false;
    });
  }
  if (!best) return null;

  // Phase B: press the total length down while work remains.
  let target = best.length - 1;
  while (ctx.nodes > 0 && target >= h1) {
    let improved = false;
    const d1Lo = Math.max(h1, target - 20);
    const d1Hi = Math.min(target, h1 + 12);
    for (let d1 = d1Lo; d1 <= d1Hi && !improved && ctx.nodes > 0; d1++) {
      ctx.stop = false;
      phase1Enumerate(cube, d1, ctx, (p1, end) => {
        const rem = target - d1;
        const [cpC, epC, spC] = phase2Coords(end);
        if (phase2Heuristic(cpC, epC, spC) > rem) return false;
        const cap = Math.min(2000000, ctx.nodes);
        const r = phase2Solve(end, rem, p1.length ? faceOf(p1[p1.length - 1]) : -1, cap);
        if (r) ctx.nodes -= r.used;
        if (r) { best = p1.concat(r.moves); improved = true; return true; }
        return false;
      });
    }
    if (improved) target = best.length - 1;
    else target--;
  }
  return best;
}

// Merge neighbouring turns of one face (U followed by U2 becomes U', etc.).
export function mergeMoves(moves) {
  const out = [];
  for (const m of moves) {
    const f = faceOf(m);
    const q = (m % 3) + 1; // quarter turns: 1, 2, 3
    if (out.length && faceOf(out[out.length - 1]) === f) {
      const prev = out.pop();
      const sum = ((prev % 3) + 1 + q) % 4;
      if (sum !== 0) out.push(f * 3 + (sum - 1));
    } else out.push(m);
  }
  return out;
}

function invertMoves(moves) {
  const out = [];
  for (let i = moves.length - 1; i >= 0; i--) {
    const m = moves[i];
    const q = (m % 3) + 1;
    const iq = (4 - q) % 4;
    out.push(faceOf(m) * 3 + (iq - 1));
  }
  return out;
}

// A fresh cube: `cube` with `moves` applied to it.
export function applyMoves(cube, moves) {
  let cur = cloneCube(cube);
  let nxt = cloneCube(IDENTITY_CUBE);
  for (const m of moves) {
    applyCubie(cur, MOVE_CUBES[m], nxt);
    const swap = cur; cur = nxt; nxt = swap;
  }
  return cur;
}

function verifySolution(cube, moves) {
  return isSolvedCube(applyMoves(cube, moves));
}

const VIEW_BUDGET = 3000000;

// Solve a facelet string; returns an array of move indices (HTM), verified.
export function solveFacelets(facelets, budgetPerView = VIEW_BUDGET) {
  initTables();
  const cube = parseFacelets(facelets);
  if (isSolvedCube(cube)) return [];
  let best = null;
  const consider = (moves) => {
    if (!moves) return;
    const merged = mergeMoves(moves);
    if (verifySolution(cube, merged) && (!best || merged.length < best.length)) best = merged;
  };
  // Views: the cube and its inverse, under each whole-cube rotation that
  // hands phase 1 a different axis (identity, ROT_Z, ROT_X).
  for (const rot of [null, ROT_Z, ROT_X]) {
    const view = rot ? conjugateCube(cube, rot) : cube;
    for (const inv of [false, true]) {
      const sol = solveView(inv ? invertCube(view) : view, budgetPerView);
      if (!sol) continue;
      let mapped = inv ? invertMoves(sol) : sol;
      if (rot) mapped = mapped.map((m) => rot.byR[m]);
      consider(mapped);
    }
    if (best && best.length <= 15) break;
  }
  return best;
}

export const MOVE_NAMES = Array.from({ length: 18 }, (_, m) => FACE_NAMES[faceOf(m)] + ['', '2', "'"][m % 3]);
export function movesToString(moves) {
  return moves.map((m) => MOVE_NAMES[m]).join(' ');
}


