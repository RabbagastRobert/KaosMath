import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";

/** A 3D convex shape providing a support point query in any direction. */
export interface Supportable3D {
  getSupport(direction: ReadonlyVec3, out: Vec3): Vec3;
  isEmpty?(): boolean;
}

/** A 3D support callback returning the furthest point of a convex shape along `direction` into `out`. */
export type SupportFn3D = (direction: ReadonlyVec3, out: Vec3) => Vec3;

/** Either a `Supportable3D` shape instance or a `SupportFn3D` callback. */
export type GjkSupport3D = Supportable3D | SupportFn3D;

/** Read-only view of a 3D GJK closest-points / distance result. */
export interface ReadonlyGjkDistanceResult3D {
  readonly intersecting: boolean;
  readonly distance: number;
  readonly pointA: ReadonlyVec3;
  readonly pointB: ReadonlyVec3;
  readonly normal: ReadonlyVec3;
}

/**
 * Reusable zero-allocation result struct for `gjkDistance3D()`.
 *
 * - When `intersecting` is `true`, `distance` is `0` and `pointA`/`pointB`/`normal` are zeroed.
 * - When `intersecting` is `false`, `pointA` and `pointB` are the closest points on A and B,
 *   `distance` is `|pointB - pointA|`, and `normal` is the unit vector pointing from `pointA` toward `pointB`.
 */
export class GjkDistanceResult3D implements ReadonlyGjkDistanceResult3D {
  intersecting = false;
  distance = 0;
  readonly pointA = new Vec3();
  readonly pointB = new Vec3();
  readonly normal = new Vec3();

  /** Resets all fields to their default zero state. */
  reset(): this {
    this.intersecting = false;
    this.distance = 0;
    this.pointA.set(0, 0, 0);
    this.pointB.set(0, 0, 0);
    this.normal.set(0, 0, 0);
    return this;
  }

  /** Copies all fields from `other`. */
  copy(other: ReadonlyGjkDistanceResult3D): this {
    this.intersecting = other.intersecting;
    this.distance = other.distance;
    this.pointA.copy(other.pointA);
    this.pointB.copy(other.pointB);
    this.normal.copy(other.normal);
    return this;
  }

  /** Returns a new `GjkDistanceResult3D` with identical values. */
  clone(): GjkDistanceResult3D {
    return new GjkDistanceResult3D().copy(this);
  }
}

const GJK_MAX_ITER = 64;
const GJK_EPS = 1e-10;

// Module-level zero-allocation scratch buffers
const scratchDir = /* @__PURE__ */ new Vec3();
const scratchNegDir = /* @__PURE__ */ new Vec3();
const scratchSupA = /* @__PURE__ */ new Vec3();
const scratchSupB = /* @__PURE__ */ new Vec3();
const simplexW: [Vec3, Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];
const simplexA: [Vec3, Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];
const simplexB: [Vec3, Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];
const simplexLam = /* @__PURE__ */ new Float64Array(4);
const closestV = /* @__PURE__ */ new Vec3();

// Scratch for tetrahedron face evaluation (no allocations)
const triV = /* @__PURE__ */ new Vec3();
const triIdx = /* @__PURE__ */ new Int32Array(3);
const triLam = /* @__PURE__ */ new Float64Array(3);
const bestV = /* @__PURE__ */ new Vec3();
const bestIdx = /* @__PURE__ */ new Int32Array(3);
const bestLam = /* @__PURE__ */ new Float64Array(3);
const tmpW: [Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];
const tmpA: [Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];
const tmpB: [Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];

const TET_FACES: readonly [number, number, number, number][] = [
  [0, 1, 2, 3],
  [0, 2, 3, 1],
  [0, 3, 1, 2],
  [1, 3, 2, 0],
];

function isSupportEmpty3D(shape: GjkSupport3D): boolean {
  return typeof shape !== "function" && shape.isEmpty !== undefined && shape.isEmpty();
}

function evalSupport3D(shape: GjkSupport3D, dir: ReadonlyVec3, out: Vec3): Vec3 {
  if (typeof shape === "function") {
    return shape(dir, out);
  }
  return shape.getSupport(dir, out);
}

/**
 * Closest point on triangle `(simplexW[ia], simplexW[ib], simplexW[ic])` to the origin (Ericson §5.1.5).
 * Writes closest point into `triV`, kept original indices into `triIdx[0..k-1]`,
 * barycentric weights into `triLam[0..k-1]`, and returns `k` in `1..3`.
 */
function closestOnTriangle3D(ia: number, ib: number, ic: number): number {
  const a = simplexW[ia];
  const b = simplexW[ib];
  const c = simplexW[ic];

  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const abz = b.z - a.z;
  const acx = c.x - a.x;
  const acy = c.y - a.y;
  const acz = c.z - a.z;

  // Vertex A region
  const d1 = -(abx * a.x + aby * a.y + abz * a.z);
  const d2 = -(acx * a.x + acy * a.y + acz * a.z);
  if (d1 <= 0 && d2 <= 0) {
    triIdx[0] = ia;
    triLam[0] = 1;
    triV.copy(a);
    return 1;
  }

  // Vertex B region
  const d3 = -(abx * b.x + aby * b.y + abz * b.z);
  const d4 = -(acx * b.x + acy * b.y + acz * b.z);
  if (d3 >= 0 && d4 <= d3) {
    triIdx[0] = ib;
    triLam[0] = 1;
    triV.copy(b);
    return 1;
  }

  // Edge AB region
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const denom = d1 - d3;
    if (denom > 1e-30) {
      const t = d1 / denom;
      triIdx[0] = ia;
      triIdx[1] = ib;
      triLam[0] = 1 - t;
      triLam[1] = t;
      triV.set(a.x + abx * t, a.y + aby * t, a.z + abz * t);
      return 2;
    }
  }

  // Vertex C region
  const d5 = -(abx * c.x + aby * c.y + abz * c.z);
  const d6 = -(acx * c.x + acy * c.y + acz * c.z);
  if (d6 >= 0 && d5 <= d6) {
    triIdx[0] = ic;
    triLam[0] = 1;
    triV.copy(c);
    return 1;
  }

  // Edge AC region
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const denom = d2 - d6;
    if (denom > 1e-30) {
      const t = d2 / denom;
      triIdx[0] = ia;
      triIdx[1] = ic;
      triLam[0] = 1 - t;
      triLam[1] = t;
      triV.set(a.x + acx * t, a.y + acy * t, a.z + acz * t);
      return 2;
    }
  }

  // Edge BC region
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const denom = d4 - d3 + (d5 - d6);
    if (denom > 1e-30) {
      const t = (d4 - d3) / denom;
      triIdx[0] = ib;
      triIdx[1] = ic;
      triLam[0] = 1 - t;
      triLam[1] = t;
      triV.set(b.x + (c.x - b.x) * t, b.y + (c.y - b.y) * t, b.z + (c.z - b.z) * t);
      return 2;
    }
  }

  // Inside face ABC
  const sum = va + vb + vc;
  if (sum <= 1e-30) {
    // Degenerate collinear triangle: pick closest vertex
    const da = a.x * a.x + a.y * a.y + a.z * a.z;
    const db = b.x * b.x + b.y * b.y + b.z * b.z;
    const dc = c.x * c.x + c.y * c.y + c.z * c.z;
    if (da <= db && da <= dc) {
      triIdx[0] = ia;
      triLam[0] = 1;
      triV.copy(a);
    } else if (db <= dc) {
      triIdx[0] = ib;
      triLam[0] = 1;
      triV.copy(b);
    } else {
      triIdx[0] = ic;
      triLam[0] = 1;
      triV.copy(c);
    }
    return 1;
  }

  const invSum = 1 / sum;
  const v = vb * invSum;
  const w = vc * invSum;
  const u = 1 - v - w;
  triIdx[0] = ia;
  triIdx[1] = ib;
  triIdx[2] = ic;
  triLam[0] = u;
  triLam[1] = v;
  triLam[2] = w;
  triV.set(a.x * u + b.x * v + c.x * w, a.y * u + b.y * v + c.y * w, a.z * u + b.z * v + c.z * w);
  return 3;
}

/**
 * Compacts `simplexW`, `simplexA`, `simplexB`, and `simplexLam` to the subset of indices `idx[0..k-1]`.
 */
function compactSimplex3D(idx: Int32Array, lam: Float64Array, k: number): void {
  for (let i = 0; i < k; i++) {
    const src = idx[i];
    tmpW[i].copy(simplexW[src]);
    tmpA[i].copy(simplexA[src]);
    tmpB[i].copy(simplexB[src]);
    simplexLam[i] = lam[i];
  }
  for (let i = 0; i < k; i++) {
    simplexW[i].copy(tmpW[i]);
    simplexA[i].copy(tmpA[i]);
    simplexB[i].copy(tmpB[i]);
  }
}

/**
 * Reduces a 3D simplex (`count` in 1..4) to the minimal Voronoi feature closest to the origin,
 * writes the closest point into `closestV` and barycentric weights into `simplexLam`, and returns
 * the new vertex count (`0` if the origin is strictly inside/on a 3D tetrahedron).
 */
function reduceSimplex3D(count: number): number {
  if (count === 1) {
    simplexLam[0] = 1;
    closestV.copy(simplexW[0]);
    return 1;
  }

  if (count === 2) {
    const a = simplexW[0];
    const b = simplexW[1];
    const abx = b.x - a.x;
    const aby = b.y - a.y;
    const abz = b.z - a.z;
    const abLenSq = abx * abx + aby * aby + abz * abz;
    if (abLenSq <= 1e-30) {
      simplexLam[0] = 1;
      closestV.copy(a);
      return 1;
    }
    const t = -(a.x * abx + a.y * aby + a.z * abz) / abLenSq;
    if (t <= 0) {
      simplexLam[0] = 1;
      closestV.copy(a);
      return 1;
    }
    if (t >= 1) {
      simplexW[0].copy(b);
      simplexA[0].copy(simplexA[1]);
      simplexB[0].copy(simplexB[1]);
      simplexLam[0] = 1;
      closestV.copy(simplexW[0]);
      return 1;
    }
    simplexLam[0] = 1 - t;
    simplexLam[1] = t;
    closestV.set(a.x + abx * t, a.y + aby * t, a.z + abz * t);
    return 2;
  }

  if (count === 3) {
    const k = closestOnTriangle3D(0, 1, 2);
    compactSimplex3D(triIdx, triLam, k);
    closestV.copy(triV);
    return k;
  }

  // Tetrahedron [0, 1, 2, 3] (Ericson §5.1.6)
  let bestDistSq = Infinity;
  let bestK = 0;
  let outsideAny = false;
  let degenerate = false;

  for (let f = 0; f < 4; f++) {
    const face = TET_FACES[f];
    const p = simplexW[face[0]];
    const q = simplexW[face[1]];
    const r = simplexW[face[2]];
    const s = simplexW[face[3]];

    const pqx = q.x - p.x;
    const pqy = q.y - p.y;
    const pqz = q.z - p.z;
    const prx = r.x - p.x;
    const pry = r.y - p.y;
    const prz = r.z - p.z;
    const nx = pqy * prz - pqz * pry;
    const ny = pqz * prx - pqx * prz;
    const nz = pqx * pry - pqy * prx;

    const signP = -(nx * p.x + ny * p.y + nz * p.z);
    const signS = nx * (s.x - p.x) + ny * (s.y - p.y) + nz * (s.z - p.z);
    const nLenSq = nx * nx + ny * ny + nz * nz;
    if (nLenSq <= 1e-30 || Math.abs(signS) <= 1e-14 * Math.sqrt(nLenSq)) {
      degenerate = true;
    }

    if (signP * signS <= 0) {
      outsideAny = true;
      const k = closestOnTriangle3D(face[0], face[1], face[2]);
      const dSq = triV.x * triV.x + triV.y * triV.y + triV.z * triV.z;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestK = k;
        bestV.copy(triV);
        for (let i = 0; i < k; i++) {
          bestIdx[i] = triIdx[i];
          bestLam[i] = triLam[i];
        }
      }
    }
  }

  if (!outsideAny && !degenerate) {
    // Origin is strictly inside the non-degenerate tetrahedron
    return 0;
  }

  if (bestK === 0) {
    // Degenerate coplanar tetrahedron: test all 4 faces to find closest feature
    for (let f = 0; f < 4; f++) {
      const face = TET_FACES[f];
      const k = closestOnTriangle3D(face[0], face[1], face[2]);
      const dSq = triV.x * triV.x + triV.y * triV.y + triV.z * triV.z;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestK = k;
        bestV.copy(triV);
        for (let i = 0; i < k; i++) {
          bestIdx[i] = triIdx[i];
          bestLam[i] = triLam[i];
        }
      }
    }
  }

  compactSimplex3D(bestIdx, bestLam, bestK);
  closestV.copy(bestV);
  return bestK;
}

/** Zero-allocation point-cloud support function for internal convex-hull / frustum GJK queries. */
export function pointCloudSupport3D(
  pts: readonly ReadonlyVec3[],
  dir: ReadonlyVec3,
  out: Vec3,
): Vec3 {
  let best = pts[0];
  let bestDot = best.x * dir.x + best.y * dir.y + best.z * dir.z;
  for (let i = 1; i < pts.length; i++) {
    const v = pts[i];
    const d = v.x * dir.x + v.y * dir.y + v.z * dir.z;
    if (d > bestDot) {
      bestDot = d;
      best = v;
    }
  }
  return out.set(best.x, best.y, best.z);
}

/**
 * Internal zero-allocation 3D GJK overlap test accepting shape data and static support functions
 * separately, avoiding per-call closure allocations on `Readonly*` shape structs.
 */
export function gjkIntersects3DRaw<A, B>(
  a: A,
  supportA: (shape: A, dir: ReadonlyVec3, out: Vec3) => Vec3,
  b: B,
  supportB: (shape: B, dir: ReadonlyVec3, out: Vec3) => Vec3,
  initialDirection?: ReadonlyVec3,
): boolean {
  if (initialDirection) {
    const len = Math.hypot(initialDirection.x, initialDirection.y, initialDirection.z);
    if (len > 0 && Number.isFinite(len)) {
      const inv = 1 / len;
      scratchDir.set(initialDirection.x * inv, initialDirection.y * inv, initialDirection.z * inv);
    } else {
      scratchDir.set(1, 0, 0);
    }
  } else {
    scratchDir.set(1, 0, 0);
  }

  scratchNegDir.set(-scratchDir.x, -scratchDir.y, -scratchDir.z);
  supportA(a, scratchDir, scratchSupA);
  supportB(b, scratchNegDir, scratchSupB);
  const f0x = scratchSupA.x - scratchSupB.x;
  const f0y = scratchSupA.y - scratchSupB.y;
  const f0z = scratchSupA.z - scratchSupB.z;
  if (!Number.isFinite(f0x) || !Number.isFinite(f0y) || !Number.isFinite(f0z)) {
    return false;
  }

  let maxNorm = Math.max(
    Math.hypot(f0x, f0y, f0z),
    Math.hypot(scratchSupA.x, scratchSupA.y, scratchSupA.z),
    Math.hypot(scratchSupB.x, scratchSupB.y, scratchSupB.z),
    1e-15,
  );
  const f0LenSq = f0x * f0x + f0y * f0y + f0z * f0z;
  if (f0LenSq <= GJK_EPS * GJK_EPS * maxNorm * maxNorm) {
    return true;
  }

  simplexW[0].set(f0x, f0y, f0z);
  simplexA[0].copy(scratchSupA);
  simplexB[0].copy(scratchSupB);
  let count = 1;
  const invF0 = 1 / Math.sqrt(f0LenSq);
  scratchDir.set(-f0x * invF0, -f0y * invF0, -f0z * invF0);

  for (let iter = 0; iter < GJK_MAX_ITER; iter++) {
    scratchNegDir.set(-scratchDir.x, -scratchDir.y, -scratchDir.z);
    supportA(a, scratchDir, scratchSupA);
    supportB(b, scratchNegDir, scratchSupB);
    const wx = scratchSupA.x - scratchSupB.x;
    const wy = scratchSupA.y - scratchSupB.y;
    const wz = scratchSupA.z - scratchSupB.z;
    if (!Number.isFinite(wx) || !Number.isFinite(wy) || !Number.isFinite(wz)) {
      return false;
    }

    const wNorm = Math.max(
      Math.hypot(wx, wy, wz),
      Math.hypot(scratchSupA.x, scratchSupA.y, scratchSupA.z),
      Math.hypot(scratchSupB.x, scratchSupB.y, scratchSupB.z),
    );
    if (wNorm > maxNorm) maxNorm = wNorm;

    const proj = wx * scratchDir.x + wy * scratchDir.y + wz * scratchDir.z;
    const tol = GJK_EPS * maxNorm;
    if (proj < -tol) {
      return false;
    }

    let maxExistingProj = -Infinity;
    for (let i = 0; i < count; i++) {
      const p =
        simplexW[i].x * scratchDir.x + simplexW[i].y * scratchDir.y + simplexW[i].z * scratchDir.z;
      if (p > maxExistingProj) maxExistingProj = p;
    }
    if (proj - maxExistingProj <= 1e-14 * maxNorm) {
      const nextCount = reduceSimplex3D(count);
      if (nextCount === 0) return true;
      return (
        closestV.x * closestV.x + closestV.y * closestV.y + closestV.z * closestV.z <= tol * tol
      );
    }

    simplexW[count].set(wx, wy, wz);
    simplexA[count].copy(scratchSupA);
    simplexB[count].copy(scratchSupB);
    count = reduceSimplex3D(count + 1);
    if (count === 0) {
      return true;
    }

    const vLenSq = closestV.x * closestV.x + closestV.y * closestV.y + closestV.z * closestV.z;
    if (vLenSq <= tol * tol) {
      return true;
    }

    const invV = 1 / Math.sqrt(vLenSq);
    scratchDir.set(-closestV.x * invV, -closestV.y * invV, -closestV.z * invV);
  }

  const finalCount = reduceSimplex3D(count);
  if (finalCount === 0) return true;
  const tol = GJK_EPS * maxNorm;
  return closestV.x * closestV.x + closestV.y * closestV.y + closestV.z * closestV.z <= tol * tol;
}

/**
 * Tests whether two 3D convex shapes overlap using zero-allocation Gilbert–Johnson–Keerthi (GJK).
 *
 * Accepts any `Supportable3D` shape (e.g. `Sphere`, `AABB3D`, `OBB3D`, `Capsule3D`,
 * `OrientedCapsule3D`, `Cylinder`, `Cone`, `Frustum`, `Triangle3D`, `Segment3D`, `ConvexMesh`)
 * or a custom `SupportFn3D`.
 * Returns `false` if either shape is empty.
 */
export function gjkIntersects3D(
  a: GjkSupport3D,
  b: GjkSupport3D,
  initialDirection?: ReadonlyVec3,
): boolean {
  if (isSupportEmpty3D(a) || isSupportEmpty3D(b)) {
    return false;
  }
  return gjkIntersects3DRaw(a, evalSupport3D, b, evalSupport3D, initialDirection);
}

/**
 * Computes the exact Euclidean distance and witness closest points between two 3D convex shapes
 * using zero-allocation GJK.
 *
 * - If the shapes overlap (or touch within tolerance), `out.intersecting = true`, `out.distance = 0`,
 *   and `pointA`/`pointB`/`normal` are zeroed.
 * - If separated, `out.intersecting = false`, `out.pointA` and `out.pointB` hold the closest points
 *   on A and B, `out.distance` is `|pointB - pointA|`, and `out.normal` points from A toward B.
 * - If either shape is empty, `out.distance = NaN` and `out.intersecting = false`.
 */
export function gjkDistance3D(
  a: GjkSupport3D,
  b: GjkSupport3D,
  out = new GjkDistanceResult3D(),
  initialDirection?: ReadonlyVec3,
): GjkDistanceResult3D {
  out.reset();

  if (isSupportEmpty3D(a) || isSupportEmpty3D(b)) {
    out.distance = Number.NaN;
    return out;
  }

  if (initialDirection) {
    const len = Math.hypot(initialDirection.x, initialDirection.y, initialDirection.z);
    if (len > 0 && Number.isFinite(len)) {
      const inv = 1 / len;
      scratchDir.set(initialDirection.x * inv, initialDirection.y * inv, initialDirection.z * inv);
    } else {
      scratchDir.set(1, 0, 0);
    }
  } else {
    scratchDir.set(1, 0, 0);
  }

  scratchNegDir.set(-scratchDir.x, -scratchDir.y, -scratchDir.z);
  evalSupport3D(a, scratchDir, scratchSupA);
  evalSupport3D(b, scratchNegDir, scratchSupB);
  const f0x = scratchSupA.x - scratchSupB.x;
  const f0y = scratchSupA.y - scratchSupB.y;
  const f0z = scratchSupA.z - scratchSupB.z;
  if (!Number.isFinite(f0x) || !Number.isFinite(f0y) || !Number.isFinite(f0z)) {
    out.distance = Number.NaN;
    return out;
  }

  let maxNorm = Math.max(
    Math.hypot(f0x, f0y, f0z),
    Math.hypot(scratchSupA.x, scratchSupA.y, scratchSupA.z),
    Math.hypot(scratchSupB.x, scratchSupB.y, scratchSupB.z),
    1e-15,
  );

  simplexW[0].set(f0x, f0y, f0z);
  simplexA[0].copy(scratchSupA);
  simplexB[0].copy(scratchSupB);
  simplexLam[0] = 1;
  closestV.set(f0x, f0y, f0z);
  let count = 1;

  for (let iter = 0; iter < GJK_MAX_ITER; iter++) {
    const vLenSq = closestV.x * closestV.x + closestV.y * closestV.y + closestV.z * closestV.z;
    const tol = GJK_EPS * maxNorm;
    if (vLenSq <= tol * tol) {
      out.intersecting = true;
      out.distance = 0;
      return out;
    }

    const invV = 1 / Math.sqrt(vLenSq);
    scratchDir.set(-closestV.x * invV, -closestV.y * invV, -closestV.z * invV);
    scratchNegDir.set(-scratchDir.x, -scratchDir.y, -scratchDir.z);
    evalSupport3D(a, scratchDir, scratchSupA);
    evalSupport3D(b, scratchNegDir, scratchSupB);
    const wx = scratchSupA.x - scratchSupB.x;
    const wy = scratchSupA.y - scratchSupB.y;
    const wz = scratchSupA.z - scratchSupB.z;
    if (!Number.isFinite(wx) || !Number.isFinite(wy) || !Number.isFinite(wz)) {
      out.distance = Number.NaN;
      return out;
    }

    const wNorm = Math.max(
      Math.hypot(wx, wy, wz),
      Math.hypot(scratchSupA.x, scratchSupA.y, scratchSupA.z),
      Math.hypot(scratchSupB.x, scratchSupB.y, scratchSupB.z),
    );
    if (wNorm > maxNorm) maxNorm = wNorm;

    // Frank-Wolfe duality gap: v · (v - w) = |v|^2 - v · w >= 0
    const gap = vLenSq - (closestV.x * wx + closestV.y * wy + closestV.z * wz);
    const gapTol = 1e-14 * Math.max(vLenSq, maxNorm * maxNorm);
    if (gap <= gapTol) {
      break;
    }

    // Duplicate vertex guard
    let duplicate = false;
    const dupTolSq = 1e-26 * maxNorm * maxNorm;
    for (let i = 0; i < count; i++) {
      const dx = wx - simplexW[i].x;
      const dy = wy - simplexW[i].y;
      const dz = wz - simplexW[i].z;
      if (dx * dx + dy * dy + dz * dz <= dupTolSq) {
        duplicate = true;
        break;
      }
    }
    if (duplicate) {
      break;
    }

    simplexW[count].set(wx, wy, wz);
    simplexA[count].copy(scratchSupA);
    simplexB[count].copy(scratchSupB);
    count = reduceSimplex3D(count + 1);
    if (count === 0) {
      out.intersecting = true;
      out.distance = 0;
      return out;
    }
  }

  let ax = 0;
  let ay = 0;
  let az = 0;
  let bx = 0;
  let by = 0;
  let bz = 0;
  for (let i = 0; i < count; i++) {
    const l = simplexLam[i];
    ax += simplexA[i].x * l;
    ay += simplexA[i].y * l;
    az += simplexA[i].z * l;
    bx += simplexB[i].x * l;
    by += simplexB[i].y * l;
    bz += simplexB[i].z * l;
  }

  const dx = bx - ax;
  const dy = by - ay;
  const dz = bz - az;
  const dist = Math.hypot(dx, dy, dz);
  if (dist <= GJK_EPS * maxNorm) {
    out.intersecting = true;
    out.distance = 0;
    return out;
  }

  out.intersecting = false;
  out.distance = dist;
  out.pointA.set(ax, ay, az);
  out.pointB.set(bx, by, bz);
  out.normal.set(dx / dist, dy / dist, dz / dist);
  return out;
}
