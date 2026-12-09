import type { ReadonlyVec2 } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";

/** A 2D convex shape providing a support point query in any direction. */
export interface Supportable2D {
  getSupport(direction: ReadonlyVec2, out: Vec2): Vec2;
  isEmpty?(): boolean;
}

/** A 2D support callback returning the furthest point of a convex shape along `direction` into `out`. */
export type SupportFn2D = (direction: ReadonlyVec2, out: Vec2) => Vec2;

/** Either a `Supportable2D` shape instance or a `SupportFn2D` callback. */
export type GjkSupport2D = Supportable2D | SupportFn2D;

/** Read-only view of a 2D GJK closest-points / distance result. */
export interface ReadonlyGjkDistanceResult2D {
  readonly intersecting: boolean;
  readonly distance: number;
  readonly pointA: ReadonlyVec2;
  readonly pointB: ReadonlyVec2;
  readonly normal: ReadonlyVec2;
}

/**
 * Reusable zero-allocation result struct for `gjkDistance2D()`.
 *
 * - When `intersecting` is `true`, `distance` is `0` and `pointA`/`pointB`/`normal` are zeroed.
 * - When `intersecting` is `false`, `pointA` and `pointB` are the closest points on A and B,
 *   `distance` is `|pointB - pointA|`, and `normal` is the unit vector pointing from `pointA` toward `pointB`.
 */
export class GjkDistanceResult2D implements ReadonlyGjkDistanceResult2D {
  intersecting = false;
  distance = 0;
  readonly pointA = new Vec2();
  readonly pointB = new Vec2();
  readonly normal = new Vec2();

  /** Resets all fields to their default zero state. */
  reset(): this {
    this.intersecting = false;
    this.distance = 0;
    this.pointA.set(0, 0);
    this.pointB.set(0, 0);
    this.normal.set(0, 0);
    return this;
  }

  /** Copies all fields from `other`. */
  copy(other: ReadonlyGjkDistanceResult2D): this {
    this.intersecting = other.intersecting;
    this.distance = other.distance;
    this.pointA.copy(other.pointA);
    this.pointB.copy(other.pointB);
    this.normal.copy(other.normal);
    return this;
  }

  /** Returns a new `GjkDistanceResult2D` with identical values. */
  clone(): GjkDistanceResult2D {
    return new GjkDistanceResult2D().copy(this);
  }
}

const GJK_MAX_ITER = 64;
const GJK_EPS = 1e-10;

// Module-level zero-allocation scratch buffers
const scratchDir = /* @__PURE__ */ new Vec2();
const scratchNegDir = /* @__PURE__ */ new Vec2();
const scratchSupA = /* @__PURE__ */ new Vec2();
const scratchSupB = /* @__PURE__ */ new Vec2();
const simplexW: [Vec2, Vec2, Vec2] = [
  /* @__PURE__ */ new Vec2(),
  /* @__PURE__ */ new Vec2(),
  /* @__PURE__ */ new Vec2(),
];
const simplexA: [Vec2, Vec2, Vec2] = [
  /* @__PURE__ */ new Vec2(),
  /* @__PURE__ */ new Vec2(),
  /* @__PURE__ */ new Vec2(),
];
const simplexB: [Vec2, Vec2, Vec2] = [
  /* @__PURE__ */ new Vec2(),
  /* @__PURE__ */ new Vec2(),
  /* @__PURE__ */ new Vec2(),
];
const simplexLam = /* @__PURE__ */ new Float64Array(3);
const closestV = /* @__PURE__ */ new Vec2();

function isSupportEmpty2D(shape: GjkSupport2D): boolean {
  return typeof shape !== "function" && shape.isEmpty !== undefined && shape.isEmpty();
}

function evalSupport2D(shape: GjkSupport2D, dir: ReadonlyVec2, out: Vec2): Vec2 {
  if (typeof shape === "function") {
    return shape(dir, out);
  }
  return shape.getSupport(dir, out);
}

/**
 * Reduces a 2D simplex (`count` in 1..3) to the minimal Voronoi feature closest to the origin,
 * writes the closest point into `closestV` and barycentric weights into `simplexLam`, and returns
 * the new vertex count (`0` if the origin is strictly inside/on a 2D triangle).
 */
function reduceSimplex2D(count: number): number {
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
    const abLenSq = abx * abx + aby * aby;
    if (abLenSq <= 1e-30) {
      simplexLam[0] = 1;
      closestV.copy(a);
      return 1;
    }
    const t = -(a.x * abx + a.y * aby) / abLenSq;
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
    closestV.set(a.x + abx * t, a.y + aby * t);
    return 2;
  }

  // Triangle [A, B, C] (Ericson, Real-Time Collision Detection §5.1.5)
  const a = simplexW[0];
  const b = simplexW[1];
  const c = simplexW[2];

  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const acx = c.x - a.x;
  const acy = c.y - a.y;

  // Vertex A region
  const d1 = -(abx * a.x + aby * a.y);
  const d2 = -(acx * a.x + acy * a.y);
  if (d1 <= 0 && d2 <= 0) {
    simplexLam[0] = 1;
    closestV.copy(a);
    return 1;
  }

  // Vertex B region
  const d3 = -(abx * b.x + aby * b.y);
  const d4 = -(acx * b.x + acy * b.y);
  if (d3 >= 0 && d4 <= d3) {
    simplexW[0].copy(b);
    simplexA[0].copy(simplexA[1]);
    simplexB[0].copy(simplexB[1]);
    simplexLam[0] = 1;
    closestV.copy(simplexW[0]);
    return 1;
  }

  // Edge AB region
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const denom = d1 - d3;
    if (denom > 1e-30) {
      const t = d1 / denom;
      simplexLam[0] = 1 - t;
      simplexLam[1] = t;
      closestV.set(a.x + abx * t, a.y + aby * t);
      return 2;
    }
  }

  // Vertex C region
  const d5 = -(abx * c.x + aby * c.y);
  const d6 = -(acx * c.x + acy * c.y);
  if (d6 >= 0 && d5 <= d6) {
    simplexW[0].copy(c);
    simplexA[0].copy(simplexA[2]);
    simplexB[0].copy(simplexB[2]);
    simplexLam[0] = 1;
    closestV.copy(simplexW[0]);
    return 1;
  }

  // Edge AC region
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const denom = d2 - d6;
    if (denom > 1e-30) {
      const t = d2 / denom;
      simplexW[1].copy(c);
      simplexA[1].copy(simplexA[2]);
      simplexB[1].copy(simplexB[2]);
      simplexLam[0] = 1 - t;
      simplexLam[1] = t;
      closestV.set(a.x + acx * t, a.y + acy * t);
      return 2;
    }
  }

  // Edge BC region
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const denom = d4 - d3 + (d5 - d6);
    if (denom > 1e-30) {
      const t = (d4 - d3) / denom;
      simplexW[0].copy(b);
      simplexA[0].copy(simplexA[1]);
      simplexB[0].copy(simplexB[1]);
      simplexW[1].copy(c);
      simplexA[1].copy(simplexA[2]);
      simplexB[1].copy(simplexB[2]);
      simplexLam[0] = 1 - t;
      simplexLam[1] = t;
      closestV.set(b.x + (c.x - b.x) * t, b.y + (c.y - b.y) * t);
      return 2;
    }
  }

  // Inside triangle ABC (or degenerate collinear triangle spanning origin)
  return 0;
}

/**
 * Tests whether two 2D convex shapes overlap using zero-allocation Gilbert–Johnson–Keerthi (GJK).
 *
 * Accepts any `Supportable2D` shape (e.g. `Circle`, `AABB2D`, `OBB2D`, `Capsule2D`,
 * `OrientedCapsule2D`, `Ellipse`, `Triangle2D`, `Polygon`, `Segment2D`) or a custom `SupportFn2D`.
 * Returns `false` if either shape is empty.
 */
export function gjkIntersects2D(
  a: GjkSupport2D,
  b: GjkSupport2D,
  initialDirection?: ReadonlyVec2,
): boolean {
  if (isSupportEmpty2D(a) || isSupportEmpty2D(b)) {
    return false;
  }

  if (initialDirection) {
    const len = Math.hypot(initialDirection.x, initialDirection.y);
    if (len > 0 && Number.isFinite(len)) {
      scratchDir.set(initialDirection.x / len, initialDirection.y / len);
    } else {
      scratchDir.set(1, 0);
    }
  } else {
    scratchDir.set(1, 0);
  }

  scratchNegDir.set(-scratchDir.x, -scratchDir.y);
  evalSupport2D(a, scratchDir, scratchSupA);
  evalSupport2D(b, scratchNegDir, scratchSupB);
  const f0x = scratchSupA.x - scratchSupB.x;
  const f0y = scratchSupA.y - scratchSupB.y;
  if (!Number.isFinite(f0x) || !Number.isFinite(f0y)) {
    return false;
  }

  let maxNorm = Math.max(
    Math.hypot(f0x, f0y),
    Math.hypot(scratchSupA.x, scratchSupA.y),
    Math.hypot(scratchSupB.x, scratchSupB.y),
    1e-15,
  );
  const f0LenSq = f0x * f0x + f0y * f0y;
  if (f0LenSq <= GJK_EPS * GJK_EPS * maxNorm * maxNorm) {
    return true;
  }

  simplexW[0].set(f0x, f0y);
  simplexA[0].copy(scratchSupA);
  simplexB[0].copy(scratchSupB);
  let count = 1;
  const invF0 = 1 / Math.sqrt(f0LenSq);
  scratchDir.set(-f0x * invF0, -f0y * invF0);

  for (let iter = 0; iter < GJK_MAX_ITER; iter++) {
    scratchNegDir.set(-scratchDir.x, -scratchDir.y);
    evalSupport2D(a, scratchDir, scratchSupA);
    evalSupport2D(b, scratchNegDir, scratchSupB);
    const wx = scratchSupA.x - scratchSupB.x;
    const wy = scratchSupA.y - scratchSupB.y;
    if (!Number.isFinite(wx) || !Number.isFinite(wy)) {
      return false;
    }

    const wNorm = Math.max(
      Math.hypot(wx, wy),
      Math.hypot(scratchSupA.x, scratchSupA.y),
      Math.hypot(scratchSupB.x, scratchSupB.y),
    );
    if (wNorm > maxNorm) maxNorm = wNorm;

    const proj = wx * scratchDir.x + wy * scratchDir.y;
    const tol = GJK_EPS * maxNorm;
    if (proj < -tol) {
      return false;
    }

    let maxExistingProj = -Infinity;
    for (let i = 0; i < count; i++) {
      const p = simplexW[i].x * scratchDir.x + simplexW[i].y * scratchDir.y;
      if (p > maxExistingProj) maxExistingProj = p;
    }
    if (proj - maxExistingProj <= 1e-14 * maxNorm) {
      const nextCount = reduceSimplex2D(count);
      if (nextCount === 0) return true;
      return closestV.x * closestV.x + closestV.y * closestV.y <= tol * tol;
    }

    simplexW[count].set(wx, wy);
    simplexA[count].copy(scratchSupA);
    simplexB[count].copy(scratchSupB);
    count = reduceSimplex2D(count + 1);
    if (count === 0) {
      return true;
    }

    const vLenSq = closestV.x * closestV.x + closestV.y * closestV.y;
    if (vLenSq <= tol * tol) {
      return true;
    }

    const invV = 1 / Math.sqrt(vLenSq);
    scratchDir.set(-closestV.x * invV, -closestV.y * invV);
  }

  const finalCount = reduceSimplex2D(count);
  if (finalCount === 0) return true;
  const tol = GJK_EPS * maxNorm;
  return closestV.x * closestV.x + closestV.y * closestV.y <= tol * tol;
}

/**
 * Computes the exact Euclidean distance and witness closest points between two 2D convex shapes
 * using zero-allocation GJK.
 *
 * - If the shapes overlap (or touch within tolerance), `out.intersecting = true`, `out.distance = 0`,
 *   and `pointA`/`pointB`/`normal` are zeroed.
 * - If separated, `out.intersecting = false`, `out.pointA` and `out.pointB` hold the closest points
 *   on A and B, `out.distance` is `|pointB - pointA|`, and `out.normal` points from A toward B.
 * - If either shape is empty, `out.distance = NaN` and `out.intersecting = false`.
 */
export function gjkDistance2D(
  a: GjkSupport2D,
  b: GjkSupport2D,
  out = new GjkDistanceResult2D(),
  initialDirection?: ReadonlyVec2,
): GjkDistanceResult2D {
  out.reset();

  if (isSupportEmpty2D(a) || isSupportEmpty2D(b)) {
    out.distance = Number.NaN;
    return out;
  }

  if (initialDirection) {
    const len = Math.hypot(initialDirection.x, initialDirection.y);
    if (len > 0 && Number.isFinite(len)) {
      scratchDir.set(initialDirection.x / len, initialDirection.y / len);
    } else {
      scratchDir.set(1, 0);
    }
  } else {
    scratchDir.set(1, 0);
  }

  scratchNegDir.set(-scratchDir.x, -scratchDir.y);
  evalSupport2D(a, scratchDir, scratchSupA);
  evalSupport2D(b, scratchNegDir, scratchSupB);
  const f0x = scratchSupA.x - scratchSupB.x;
  const f0y = scratchSupA.y - scratchSupB.y;
  if (!Number.isFinite(f0x) || !Number.isFinite(f0y)) {
    out.distance = Number.NaN;
    return out;
  }

  let maxNorm = Math.max(
    Math.hypot(f0x, f0y),
    Math.hypot(scratchSupA.x, scratchSupA.y),
    Math.hypot(scratchSupB.x, scratchSupB.y),
    1e-15,
  );

  simplexW[0].set(f0x, f0y);
  simplexA[0].copy(scratchSupA);
  simplexB[0].copy(scratchSupB);
  simplexLam[0] = 1;
  closestV.set(f0x, f0y);
  let count = 1;

  for (let iter = 0; iter < GJK_MAX_ITER; iter++) {
    const vLenSq = closestV.x * closestV.x + closestV.y * closestV.y;
    const tol = GJK_EPS * maxNorm;
    if (vLenSq <= tol * tol) {
      out.intersecting = true;
      out.distance = 0;
      return out;
    }

    const vLen = Math.sqrt(vLenSq);
    scratchDir.set(-closestV.x / vLen, -closestV.y / vLen);
    scratchNegDir.set(-scratchDir.x, -scratchDir.y);
    evalSupport2D(a, scratchDir, scratchSupA);
    evalSupport2D(b, scratchNegDir, scratchSupB);
    const wx = scratchSupA.x - scratchSupB.x;
    const wy = scratchSupA.y - scratchSupB.y;
    if (!Number.isFinite(wx) || !Number.isFinite(wy)) {
      out.distance = Number.NaN;
      return out;
    }

    const wNorm = Math.max(
      Math.hypot(wx, wy),
      Math.hypot(scratchSupA.x, scratchSupA.y),
      Math.hypot(scratchSupB.x, scratchSupB.y),
    );
    if (wNorm > maxNorm) maxNorm = wNorm;

    // Frank-Wolfe duality gap: v · (v - w) = |v|^2 - v · w >= 0
    const gap = vLenSq - (closestV.x * wx + closestV.y * wy);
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
      if (dx * dx + dy * dy <= dupTolSq) {
        duplicate = true;
        break;
      }
    }
    if (duplicate) {
      break;
    }

    simplexW[count].set(wx, wy);
    simplexA[count].copy(scratchSupA);
    simplexB[count].copy(scratchSupB);
    count = reduceSimplex2D(count + 1);
    if (count === 0) {
      out.intersecting = true;
      out.distance = 0;
      return out;
    }
  }

  let ax = 0;
  let ay = 0;
  let bx = 0;
  let by = 0;
  for (let i = 0; i < count; i++) {
    const l = simplexLam[i];
    ax += simplexA[i].x * l;
    ay += simplexA[i].y * l;
    bx += simplexB[i].x * l;
    by += simplexB[i].y * l;
  }

  const dx = bx - ax;
  const dy = by - ay;
  const dist = Math.hypot(dx, dy);
  if (dist <= GJK_EPS * maxNorm) {
    out.intersecting = true;
    out.distance = 0;
    return out;
  }

  out.intersecting = false;
  out.distance = dist;
  out.pointA.set(ax, ay);
  out.pointB.set(bx, by);
  out.normal.set(dx / dist, dy / dist);
  return out;
}
