import type { ReadonlyMat4 } from "../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../transform/Transform3D.js";
import type { MutableArrayLike } from "../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../linear/Vec3.js";
import { Vec3 } from "../linear/Vec3.js";
import { AABB3D } from "../geometry/3d/AABB3D.js";
import { EPSILON } from "../core/scalar.js";

/** A mutable 3D cubic Bézier curve-like object with control points `p0`, `p1`, `p2`, and `p3`. */
export interface Bezier3DLike {
  p0: Vec3Like;
  p1: Vec3Like;
  p2: Vec3Like;
  p3: Vec3Like;
}

/** A read-only 3D cubic Bézier curve-like object with control points `p0`, `p1`, `p2`, and `p3`. */
export interface ReadonlyBezier3D {
  readonly p0: ReadonlyVec3;
  readonly p1: ReadonlyVec3;
  readonly p2: ReadonlyVec3;
  readonly p3: ReadonlyVec3;
}

const ONE_THIRD = 1 / 3;
const TWO_THIRDS = 2 / 3;
const GEOM_EPS = 1e-12;
const GOLDEN_RATIO = (Math.sqrt(5) - 1) * 0.5;

// 5-point Gauss-Legendre quadrature nodes and weights on [-1, 1]
const GL5_T = [0, -0.5384693101056831, 0.5384693101056831, -0.906179845938664, 0.906179845938664];
const GL5_W = [
  0.5688888888888889, 0.47862867049936647, 0.47862867049936647, 0.23692688505618908,
  0.23692688505618908,
];

function evalAxis(p0: number, p1: number, p2: number, p3: number, t: number): number {
  const u = 1 - t;
  const uu = u * u;
  const tt = t * t;
  return uu * u * p0 + 3 * uu * t * p1 + 3 * u * tt * p2 + tt * t * p3;
}

function evalDerivAxis(p0: number, p1: number, p2: number, p3: number, t: number): number {
  const u = 1 - t;
  return 3 * u * u * (p1 - p0) + 6 * u * t * (p2 - p1) + 3 * t * t * (p3 - p2);
}

function evalSecondDerivAxis(p0: number, p1: number, p2: number, p3: number, t: number): number {
  return 6 * (1 - t) * (p2 - 2 * p1 + p0) + 6 * t * (p3 - 2 * p2 + p1);
}

function speedAt(b: ReadonlyBezier3D, t: number): number {
  const dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
  const dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
  const dz = evalDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);
  return Math.hypot(dx, dy, dz);
}

function arcLengthSegment(b: ReadonlyBezier3D, t0: number, t1: number): number {
  const mid = (t0 + t1) * 0.5;
  const half = (t1 - t0) * 0.5;
  let sum = 0;
  for (let i = 0; i < 5; i++) {
    sum += GL5_W[i] * speedAt(b, mid + half * GL5_T[i]);
  }
  return half * sum;
}

function expandAxisBounds(
  p0: number,
  p1: number,
  p2: number,
  p3: number,
  out: AABB3D,
  axis: 0 | 1 | 2,
): void {
  let lo = p0 < p3 ? p0 : p3;
  let hi = p0 > p3 ? p0 : p3;
  // B'(t) / 3 = a t^2 + b t + c
  const a = -p0 + 3 * p1 - 3 * p2 + p3;
  const b = 2 * (p0 - 2 * p1 + p2);
  const c = p1 - p0;

  if (Math.abs(a) < GEOM_EPS) {
    if (Math.abs(b) > GEOM_EPS) {
      const t = -c / b;
      if (t > 0 && t < 1) {
        const v = evalAxis(p0, p1, p2, p3, t);
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
  } else {
    const disc = b * b - 4 * a * c;
    if (disc >= 0) {
      const sqrtDisc = Math.sqrt(disc);
      const inv2a = 0.5 / a;
      const t1 = (-b - sqrtDisc) * inv2a;
      if (t1 > 0 && t1 < 1) {
        const v = evalAxis(p0, p1, p2, p3, t1);
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
      const t2 = (-b + sqrtDisc) * inv2a;
      if (t2 > 0 && t2 < 1) {
        const v = evalAxis(p0, p1, p2, p3, t2);
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
  }
  if (axis === 0) {
    out.min.x = lo;
    out.max.x = hi;
  } else if (axis === 1) {
    out.min.y = lo;
    out.max.y = hi;
  } else {
    out.min.z = lo;
    out.max.z = hi;
  }
}

function distSqAt(b: ReadonlyBezier3D, px: number, py: number, pz: number, t: number): number {
  const dx = evalAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t) - px;
  const dy = evalAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t) - py;
  const dz = evalAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t) - pz;
  return dx * dx + dy * dy + dz * dz;
}

function refineClosestParameter(
  b: ReadonlyBezier3D,
  px: number,
  py: number,
  pz: number,
  tInit: number,
  loBound: number,
  hiBound: number,
): number {
  let t = tInit;
  let bestDistSq = distSqAt(b, px, py, pz, t);

  // Newton-Raphson iterations on g(t) = (B(t) - P) . B'(t) = 0
  for (let i = 0; i < 8; i++) {
    const bx = evalAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t) - px;
    const by = evalAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t) - py;
    const bz = evalAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t) - pz;
    const dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const dz = evalDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);
    const ddx = evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const ddy = evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const ddz = evalSecondDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);

    const g = bx * dx + by * dy + bz * dz;
    const gPrime = dx * dx + dy * dy + dz * dz + bx * ddx + by * ddy + bz * ddz;
    if (Math.abs(g) < GEOM_EPS || Math.abs(gPrime) < GEOM_EPS) {
      break;
    }

    const nextT = Math.max(loBound, Math.min(hiBound, t - g / gPrime));
    const nextDistSq = distSqAt(b, px, py, pz, nextT);
    if (nextDistSq < bestDistSq) {
      const delta = Math.abs(nextT - t);
      t = nextT;
      bestDistSq = nextDistSq;
      if (delta < 1e-12) {
        return t;
      }
    } else {
      break;
    }
  }

  // Fallback golden-section refinement on [loBound, hiBound] for robustness near cusps/inflections
  let lo = loBound;
  let hi = hiBound;
  let c = hi - GOLDEN_RATIO * (hi - lo);
  let d = lo + GOLDEN_RATIO * (hi - lo);
  let fc = distSqAt(b, px, py, pz, c);
  let fd = distSqAt(b, px, py, pz, d);
  for (let i = 0; i < 24; i++) {
    if (fc < fd) {
      hi = d;
      d = c;
      fd = fc;
      c = hi - GOLDEN_RATIO * (hi - lo);
      fc = distSqAt(b, px, py, pz, c);
    } else {
      lo = c;
      c = d;
      fc = fd;
      d = lo + GOLDEN_RATIO * (hi - lo);
      fd = distSqAt(b, px, py, pz, d);
    }
    if (hi - lo < 1e-12) {
      break;
    }
  }
  const mid = (lo + hi) * 0.5;
  if (distSqAt(b, px, py, pz, mid) < bestDistSq) {
    t = mid;
  }
  return t;
}

function transformPointByTransform3D(v: Vec3, t: ReadonlyTransform3D): void {
  const qx = t.rotation.x;
  const qy = t.rotation.y;
  const qz = t.rotation.z;
  const qw = t.rotation.w;

  const vx = v.x * t.scale.x;
  const vy = v.y * t.scale.y;
  const vz = v.z * t.scale.z;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  v.x = vx + qw * tx + (qy * tz - qz * ty) + t.position.x;
  v.y = vy + qw * ty + (qz * tx - qx * tz) + t.position.y;
  v.z = vz + qw * tz + (qx * ty - qy * tx) + t.position.z;
}

function transformPointByMat4(v: Vec3, m: ReadonlyMat4): void {
  const x = v.x;
  const y = v.y;
  const z = v.z;
  v.x = m.m00 * x + m.m01 * y + m.m02 * z + m.m03;
  v.y = m.m10 * x + m.m11 * y + m.m12 * z + m.m13;
  v.z = m.m20 * x + m.m21 * y + m.m22 * z + m.m23;
}

/**
 * 3D cubic Bézier curve defined by four control points `p0`, `p1`, `p2`, and `p3`
 * (right-handed, Y-up).
 *
 * Linear and quadratic Bézier curves can be represented exactly via `setFromLine` / `fromLine`
 * and `setFromQuadratic` / `fromQuadratic`.
 */
export class Bezier3D implements Bezier3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 12;

  /** Frozen degenerate curve with all control points at the origin. */
  static readonly ZERO: ReadonlyBezier3D = /* @__PURE__ */ (() => {
    const b = new Bezier3D();
    Object.freeze(b.p0);
    Object.freeze(b.p1);
    Object.freeze(b.p2);
    Object.freeze(b.p3);
    return Object.freeze(b);
  })();

  /** Frozen unit linear curve along `+X` from `(0, 0, 0)` to `(1, 0, 0)`. */
  static readonly UNIT: ReadonlyBezier3D = /* @__PURE__ */ (() => {
    const b = new Bezier3D(
      { x: 0, y: 0, z: 0 },
      { x: ONE_THIRD, y: 0, z: 0 },
      { x: TWO_THIRDS, y: 0, z: 0 },
      { x: 1, y: 0, z: 0 },
    );
    Object.freeze(b.p0);
    Object.freeze(b.p1);
    Object.freeze(b.p2);
    Object.freeze(b.p3);
    return Object.freeze(b);
  })();

  //////// Properties

  readonly p0: Vec3;
  readonly p1: Vec3;
  readonly p2: Vec3;
  readonly p3: Vec3;

  //////// Constructor

  /**
   * Creates a new 3D cubic Bézier curve.
   * Defaults all four control points to `(0, 0, 0)`.
   */
  constructor(p0?: ReadonlyVec3, p1?: ReadonlyVec3, p2?: ReadonlyVec3, p3?: ReadonlyVec3) {
    this.p0 = p0 ? new Vec3(p0.x, p0.y, p0.z) : new Vec3(0, 0, 0);
    this.p1 = p1 ? new Vec3(p1.x, p1.y, p1.z) : new Vec3(0, 0, 0);
    this.p2 = p2 ? new Vec3(p2.x, p2.y, p2.z) : new Vec3(0, 0, 0);
    this.p3 = p3 ? new Vec3(p3.x, p3.y, p3.z) : new Vec3(0, 0, 0);
  }

  //////// Public methods

  /** Sets all four control points. */
  set(p0: ReadonlyVec3, p1: ReadonlyVec3, p2: ReadonlyVec3, p3: ReadonlyVec3): this {
    this.p0.set(p0.x, p0.y, p0.z);
    this.p1.set(p1.x, p1.y, p1.z);
    this.p2.set(p2.x, p2.y, p2.z);
    this.p3.set(p3.x, p3.y, p3.z);
    return this;
  }

  /** Sets control point `p0` components. */
  setP0(x: number, y: number, z: number): this {
    this.p0.set(x, y, z);
    return this;
  }

  /** Copies control point `p0` from `v`. */
  setP0Vec(v: ReadonlyVec3): this {
    this.p0.copy(v);
    return this;
  }

  /** Sets control point `p1` components. */
  setP1(x: number, y: number, z: number): this {
    this.p1.set(x, y, z);
    return this;
  }

  /** Copies control point `p1` from `v`. */
  setP1Vec(v: ReadonlyVec3): this {
    this.p1.copy(v);
    return this;
  }

  /** Sets control point `p2` components. */
  setP2(x: number, y: number, z: number): this {
    this.p2.set(x, y, z);
    return this;
  }

  /** Copies control point `p2` from `v`. */
  setP2Vec(v: ReadonlyVec3): this {
    this.p2.copy(v);
    return this;
  }

  /** Sets control point `p3` components. */
  setP3(x: number, y: number, z: number): this {
    this.p3.set(x, y, z);
    return this;
  }

  /** Copies control point `p3` from `v`. */
  setP3Vec(v: ReadonlyVec3): this {
    this.p3.copy(v);
    return this;
  }

  /** Sets this curve to the exact cubic representation of the line segment from `start` to `end`. */
  setFromLine(start: ReadonlyVec3, end: ReadonlyVec3): this {
    const sx = start.x;
    const sy = start.y;
    const sz = start.z;
    const ex = end.x;
    const ey = end.y;
    const ez = end.z;
    const dx = ex - sx;
    const dy = ey - sy;
    const dz = ez - sz;
    this.p0.set(sx, sy, sz);
    this.p1.set(sx + dx * ONE_THIRD, sy + dy * ONE_THIRD, sz + dz * ONE_THIRD);
    this.p2.set(sx + dx * TWO_THIRDS, sy + dy * TWO_THIRDS, sz + dz * TWO_THIRDS);
    this.p3.set(ex, ey, ez);
    return this;
  }

  /** Sets this curve to the exact degree-elevated cubic representation of quadratic Bézier `(q0, q1, q2)`. */
  setFromQuadratic(q0: ReadonlyVec3, q1: ReadonlyVec3, q2: ReadonlyVec3): this {
    const q0x = q0.x;
    const q0y = q0.y;
    const q0z = q0.z;
    const q1x = q1.x;
    const q1y = q1.y;
    const q1z = q1.z;
    const q2x = q2.x;
    const q2y = q2.y;
    const q2z = q2.z;
    this.p0.set(q0x, q0y, q0z);
    this.p1.set(
      q0x + (q1x - q0x) * TWO_THIRDS,
      q0y + (q1y - q0y) * TWO_THIRDS,
      q0z + (q1z - q0z) * TWO_THIRDS,
    );
    this.p2.set(
      q2x + (q1x - q2x) * TWO_THIRDS,
      q2y + (q1y - q2y) * TWO_THIRDS,
      q2z + (q1z - q2z) * TWO_THIRDS,
    );
    this.p3.set(q2x, q2y, q2z);
    return this;
  }

  /** Resets all four control points to `(0, 0, 0)`. */
  zero(): this {
    this.p0.set(0, 0, 0);
    this.p1.set(0, 0, 0);
    this.p2.set(0, 0, 0);
    this.p3.set(0, 0, 0);
    return this;
  }

  /** Copies all four control points from `b`. */
  copy(b: ReadonlyBezier3D): this {
    this.p0.set(b.p0.x, b.p0.y, b.p0.z);
    this.p1.set(b.p1.x, b.p1.y, b.p1.z);
    this.p2.set(b.p2.x, b.p2.y, b.p2.z);
    this.p3.set(b.p3.x, b.p3.y, b.p3.z);
    return this;
  }

  /** Returns a new `Bezier3D` with the same control points. */
  clone(): Bezier3D {
    return new Bezier3D(this.p0, this.p1, this.p2, this.p3);
  }

  /** Reads `[p0x, p0y, p0z, p1x, p1y, p1z, p2x, p2y, p2z, p3x, p3y, p3z]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.p0.set(array[offset], array[offset + 1], array[offset + 2]);
    this.p1.set(array[offset + 3], array[offset + 4], array[offset + 5]);
    this.p2.set(array[offset + 6], array[offset + 7], array[offset + 8]);
    this.p3.set(array[offset + 9], array[offset + 10], array[offset + 11]);
    return this;
  }

  /** Writes `[p0x, p0y, p0z, p1x, p1y, p1z, p2x, p2y, p2z, p3x, p3y, p3z]` into an interleaved array/TypedArray starting at `offset`, or returns a new 12-element tuple. */
  toArray(): [
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
  ];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.p0.x,
        this.p0.y,
        this.p0.z,
        this.p1.x,
        this.p1.y,
        this.p1.z,
        this.p2.x,
        this.p2.y,
        this.p2.z,
        this.p3.x,
        this.p3.y,
        this.p3.z,
      ];
    }
    out[offset] = this.p0.x;
    out[offset + 1] = this.p0.y;
    out[offset + 2] = this.p0.z;
    out[offset + 3] = this.p1.x;
    out[offset + 4] = this.p1.y;
    out[offset + 5] = this.p1.z;
    out[offset + 6] = this.p2.x;
    out[offset + 7] = this.p2.y;
    out[offset + 8] = this.p2.z;
    out[offset + 9] = this.p3.x;
    out[offset + 10] = this.p3.y;
    out[offset + 11] = this.p3.z;
    return out;
  }

  /** Reads control points from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    p0Xs: ArrayLike<number>,
    p0Ys: ArrayLike<number>,
    p0Zs: ArrayLike<number>,
    p1Xs: ArrayLike<number>,
    p1Ys: ArrayLike<number>,
    p1Zs: ArrayLike<number>,
    p2Xs: ArrayLike<number>,
    p2Ys: ArrayLike<number>,
    p2Zs: ArrayLike<number>,
    p3Xs: ArrayLike<number>,
    p3Ys: ArrayLike<number>,
    p3Zs: ArrayLike<number>,
    index: number,
  ): this {
    this.p0.set(p0Xs[index], p0Ys[index], p0Zs[index]);
    this.p1.set(p1Xs[index], p1Ys[index], p1Zs[index]);
    this.p2.set(p2Xs[index], p2Ys[index], p2Zs[index]);
    this.p3.set(p3Xs[index], p3Ys[index], p3Zs[index]);
    return this;
  }

  /** Writes control points into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    p0Xs: MutableArrayLike<number>,
    p0Ys: MutableArrayLike<number>,
    p0Zs: MutableArrayLike<number>,
    p1Xs: MutableArrayLike<number>,
    p1Ys: MutableArrayLike<number>,
    p1Zs: MutableArrayLike<number>,
    p2Xs: MutableArrayLike<number>,
    p2Ys: MutableArrayLike<number>,
    p2Zs: MutableArrayLike<number>,
    p3Xs: MutableArrayLike<number>,
    p3Ys: MutableArrayLike<number>,
    p3Zs: MutableArrayLike<number>,
    index: number,
  ): this {
    p0Xs[index] = this.p0.x;
    p0Ys[index] = this.p0.y;
    p0Zs[index] = this.p0.z;
    p1Xs[index] = this.p1.x;
    p1Ys[index] = this.p1.y;
    p1Zs[index] = this.p1.z;
    p2Xs[index] = this.p2.x;
    p2Ys[index] = this.p2.y;
    p2Zs[index] = this.p2.z;
    p3Xs[index] = this.p3.x;
    p3Ys[index] = this.p3.y;
    p3Zs[index] = this.p3.z;
    return this;
  }

  //////// Evaluation & derivatives

  /** Evaluates the curve position `B(t)` into `out`. */
  at(t: number, out = new Vec3()): Vec3 {
    return Bezier3D.at(this, t, out);
  }

  /** Evaluates the first derivative (velocity vector) `B'(t)` into `out`. */
  derivative(t: number, out = new Vec3()): Vec3 {
    return Bezier3D.derivative(this, t, out);
  }

  /** Evaluates the second derivative (acceleration vector) `B''(t)` into `out`. */
  secondDerivative(t: number, out = new Vec3()): Vec3 {
    return Bezier3D.secondDerivative(this, t, out);
  }

  /** Writes the unit tangent vector at parameter `t` into `out` (`(0, 0, 0)` if degenerate). */
  getTangent(t: number, out = new Vec3()): Vec3 {
    return Bezier3D.getTangent(this, t, out);
  }

  /**
   * Writes the Frenet-Serret principal unit normal at parameter `t` into `out`
   * (`(0, 0, 0)` if straight or degenerate).
   */
  getNormal(t: number, out = new Vec3()): Vec3 {
    return Bezier3D.getNormal(this, t, out);
  }

  /**
   * Writes the Frenet-Serret unit binormal `normalize(B'(t) x B''(t))` at parameter `t` into `out`
   * (`(0, 0, 0)` if straight or degenerate).
   */
  getBinormal(t: number, out = new Vec3()): Vec3 {
    return Bezier3D.getBinormal(this, t, out);
  }

  /** Returns the unsigned curvature `|B'(t) x B''(t)| / |B'(t)|^3` at parameter `t` (`0` if degenerate). */
  curvature(t: number): number {
    return Bezier3D.curvature(this, t);
  }

  //////// Metrics, bounds, subdivision & sampling

  /**
   * Computes the arc length of this curve using 5-point Gauss-Legendre quadrature
   * over `steps` subintervals (default `16`).
   */
  length(steps = 16): number {
    return Bezier3D.length(this, steps);
  }

  /**
   * Maps an arc-length distance `s` (clamped to `[0, length]`) to its curve parameter `t` in `[0, 1]`.
   */
  arcLengthToParameter(s: number, steps = 16): number {
    return Bezier3D.arcLengthToParameter(this, s, steps);
  }

  /** Evaluates the point at arc-length distance `s` along this curve into `out`. */
  atArcLength(s: number, steps = 16, out = new Vec3()): Vec3 {
    return Bezier3D.atArcLength(this, s, steps, out);
  }

  /** Writes the exact tight axis-aligned bounding box of this curve into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return Bezier3D.getBounds(this, out);
  }

  /** Writes the axis-aligned bounding box of the four control points into `out`. */
  getControlBounds(out = new AABB3D()): AABB3D {
    return Bezier3D.getControlBounds(this, out);
  }

  /**
   * Splits this curve at parameter `t` using de Casteljau's algorithm,
   * writing the left `[0, t]` and right `[t, 1]` sub-curves into `leftOut` and `rightOut`.
   */
  split(t: number, leftOut = new Bezier3D(), rightOut = new Bezier3D()): [Bezier3D, Bezier3D] {
    return Bezier3D.split(this, t, leftOut, rightOut);
  }

  /** Extracts the exact sub-curve over parameter interval `[t0, t1]` into `out`. */
  subCurve(t0: number, t1: number, out = new Bezier3D()): Bezier3D {
    return Bezier3D.subCurve(this, t0, t1, out);
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  sample(segments: number): Vec3[] {
    return Bezier3D.sample(this, segments);
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along this curve. */
  sampleByArcLength(segments: number): Vec3[] {
    return Bezier3D.sampleByArcLength(this, segments);
  }

  //////// Transformations (in-place)

  /** Reverses the curve direction in place (`p0 <-> p3`, `p1 <-> p2`). */
  flip(): this {
    const p0x = this.p0.x;
    const p0y = this.p0.y;
    const p0z = this.p0.z;
    const p1x = this.p1.x;
    const p1y = this.p1.y;
    const p1z = this.p1.z;
    this.p0.set(this.p3.x, this.p3.y, this.p3.z);
    this.p1.set(this.p2.x, this.p2.y, this.p2.z);
    this.p2.set(p1x, p1y, p1z);
    this.p3.set(p0x, p0y, p0z);
    return this;
  }

  /** Translates all four control points by `offset`. */
  translate(offset: ReadonlyVec3): this {
    this.p0.x += offset.x;
    this.p0.y += offset.y;
    this.p0.z += offset.z;
    this.p1.x += offset.x;
    this.p1.y += offset.y;
    this.p1.z += offset.z;
    this.p2.x += offset.x;
    this.p2.y += offset.y;
    this.p2.z += offset.z;
    this.p3.x += offset.x;
    this.p3.y += offset.y;
    this.p3.z += offset.z;
    return this;
  }

  /** Scales all four control points around their centroid by `factor`. */
  scale(factor: number): this {
    const cx = (this.p0.x + this.p1.x + this.p2.x + this.p3.x) * 0.25;
    const cy = (this.p0.y + this.p1.y + this.p2.y + this.p3.y) * 0.25;
    const cz = (this.p0.z + this.p1.z + this.p2.z + this.p3.z) * 0.25;
    this.p0.set(
      cx + (this.p0.x - cx) * factor,
      cy + (this.p0.y - cy) * factor,
      cz + (this.p0.z - cz) * factor,
    );
    this.p1.set(
      cx + (this.p1.x - cx) * factor,
      cy + (this.p1.y - cy) * factor,
      cz + (this.p1.z - cz) * factor,
    );
    this.p2.set(
      cx + (this.p2.x - cx) * factor,
      cy + (this.p2.y - cy) * factor,
      cz + (this.p2.z - cz) * factor,
    );
    this.p3.set(
      cx + (this.p3.x - cx) * factor,
      cy + (this.p3.y - cy) * factor,
      cz + (this.p3.z - cz) * factor,
    );
    return this;
  }

  /** Transforms all four control points by a 3D TRS transform `t`. */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    transformPointByTransform3D(this.p0, t);
    transformPointByTransform3D(this.p1, t);
    transformPointByTransform3D(this.p2, t);
    transformPointByTransform3D(this.p3, t);
    return this;
  }

  /** Transforms all four control points by a 3D affine 4x4 column-major matrix `m`. */
  transformByMat4(m: ReadonlyMat4): this {
    transformPointByMat4(this.p0, m);
    transformPointByMat4(this.p1, m);
    transformPointByMat4(this.p2, m);
    transformPointByMat4(this.p3, m);
    return this;
  }

  /** Linearly interpolates all four control points toward `b` by factor `t`. */
  lerp(b: ReadonlyBezier3D, t: number): this {
    this.p0.x += (b.p0.x - this.p0.x) * t;
    this.p0.y += (b.p0.y - this.p0.y) * t;
    this.p0.z += (b.p0.z - this.p0.z) * t;
    this.p1.x += (b.p1.x - this.p1.x) * t;
    this.p1.y += (b.p1.y - this.p1.y) * t;
    this.p1.z += (b.p1.z - this.p1.z) * t;
    this.p2.x += (b.p2.x - this.p2.x) * t;
    this.p2.y += (b.p2.y - this.p2.y) * t;
    this.p2.z += (b.p2.z - this.p2.z) * t;
    this.p3.x += (b.p3.x - this.p3.x) * t;
    this.p3.y += (b.p3.y - this.p3.y) * t;
    this.p3.z += (b.p3.z - this.p3.z) * t;
    return this;
  }

  //////// Spatial queries

  /** Returns the parameter `t` in `[0, 1]` of the closest point on this curve to `p`. */
  closestPointToPointParameter(p: ReadonlyVec3, samples = 32): number {
    return Bezier3D.closestPointToPointParameter(this, p, samples);
  }

  /** Writes the closest point on this curve to `p` into `out`. */
  closestPointToPoint(p: ReadonlyVec3, samples = 32, out = new Vec3()): Vec3 {
    return Bezier3D.closestPointToPoint(this, p, samples, out);
  }

  /** Returns the squared Euclidean distance from this curve to `p`. */
  distanceToPointSq(p: ReadonlyVec3, samples = 32): number {
    return Bezier3D.distanceToPointSq(this, p, samples);
  }

  /** Returns the Euclidean distance from this curve to `p`. */
  distanceToPoint(p: ReadonlyVec3, samples = 32): number {
    return Bezier3D.distanceToPoint(this, p, samples);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if all four control points strictly equal those of `b`. */
  equals(b: ReadonlyBezier3D): boolean {
    return Bezier3D.equals(this, b);
  }

  /** Returns `true` if all four control points are within `epsilon` of `b`. */
  approxEquals(b: ReadonlyBezier3D, epsilon = Bezier3D.EPSILON): boolean {
    return Bezier3D.approxEquals(this, b, epsilon);
  }

  /** Returns `true` if all control point components are finite numbers. */
  isFinite(): boolean {
    return this.p0.isFinite() && this.p1.isFinite() && this.p2.isFinite() && this.p3.isFinite();
  }

  toString(): string {
    return `Bezier3D(p0=(${this.p0.x}, ${this.p0.y}, ${this.p0.z}), p1=(${this.p1.x}, ${this.p1.y}, ${this.p1.z}), p2=(${this.p2.x}, ${this.p2.y}, ${this.p2.z}), p3=(${this.p3.x}, ${this.p3.y}, ${this.p3.z}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `b` into `out`. */
  static from(b: ReadonlyBezier3D, out = new Bezier3D()): Bezier3D {
    return out.copy(b);
  }

  /** Creates the exact cubic representation of the line segment from `start` to `end` into `out`. */
  static fromLine(start: ReadonlyVec3, end: ReadonlyVec3, out = new Bezier3D()): Bezier3D {
    return out.setFromLine(start, end);
  }

  /** Creates the exact degree-elevated cubic representation of quadratic Bézier `(q0, q1, q2)` into `out`. */
  static fromQuadratic(
    q0: ReadonlyVec3,
    q1: ReadonlyVec3,
    q2: ReadonlyVec3,
    out = new Bezier3D(),
  ): Bezier3D {
    return out.setFromQuadratic(q0, q1, q2);
  }

  /** Reads `[p0x, p0y, p0z, ..., p3z]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Bezier3D()): Bezier3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[p0x, p0y, p0z, p1x, p1y, p1z, p2x, p2y, p2z, p3x, p3y, p3z]` of `b` into an interleaved array/TypedArray starting at `offset`, or returns a new 12-element tuple. */
  static toArray(
    b: ReadonlyBezier3D,
  ): [
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
  ];
  static toArray<T extends MutableArrayLike<number>>(
    b: ReadonlyBezier3D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    b: ReadonlyBezier3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        b.p0.x,
        b.p0.y,
        b.p0.z,
        b.p1.x,
        b.p1.y,
        b.p1.z,
        b.p2.x,
        b.p2.y,
        b.p2.z,
        b.p3.x,
        b.p3.y,
        b.p3.z,
      ];
    }
    out[offset] = b.p0.x;
    out[offset + 1] = b.p0.y;
    out[offset + 2] = b.p0.z;
    out[offset + 3] = b.p1.x;
    out[offset + 4] = b.p1.y;
    out[offset + 5] = b.p1.z;
    out[offset + 6] = b.p2.x;
    out[offset + 7] = b.p2.y;
    out[offset + 8] = b.p2.z;
    out[offset + 9] = b.p3.x;
    out[offset + 10] = b.p3.y;
    out[offset + 11] = b.p3.z;
    return out;
  }

  /** Reads control points from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    p0Xs: ArrayLike<number>,
    p0Ys: ArrayLike<number>,
    p0Zs: ArrayLike<number>,
    p1Xs: ArrayLike<number>,
    p1Ys: ArrayLike<number>,
    p1Zs: ArrayLike<number>,
    p2Xs: ArrayLike<number>,
    p2Ys: ArrayLike<number>,
    p2Zs: ArrayLike<number>,
    p3Xs: ArrayLike<number>,
    p3Ys: ArrayLike<number>,
    p3Zs: ArrayLike<number>,
    index: number,
    out = new Bezier3D(),
  ): Bezier3D {
    return out.fromSoA(
      p0Xs,
      p0Ys,
      p0Zs,
      p1Xs,
      p1Ys,
      p1Zs,
      p2Xs,
      p2Ys,
      p2Zs,
      p3Xs,
      p3Ys,
      p3Zs,
      index,
    );
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Reverses `b` into `out`. */
  static flip(b: ReadonlyBezier3D, out = new Bezier3D()): Bezier3D {
    return out.copy(b).flip();
  }

  /** Translates `b` by `offset` into `out`. */
  static translate(b: ReadonlyBezier3D, offset: ReadonlyVec3, out = new Bezier3D()): Bezier3D {
    return out.copy(b).translate(offset);
  }

  /** Scales `b` around its control-point centroid by `factor` into `out`. */
  static scale(b: ReadonlyBezier3D, factor: number, out = new Bezier3D()): Bezier3D {
    return out.copy(b).scale(factor);
  }

  /** Transforms `b` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    b: ReadonlyBezier3D,
    t: ReadonlyTransform3D,
    out = new Bezier3D(),
  ): Bezier3D {
    return out.copy(b).transformByTransform3D(t);
  }

  /** Transforms `b` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(b: ReadonlyBezier3D, m: ReadonlyMat4, out = new Bezier3D()): Bezier3D {
    return out.copy(b).transformByMat4(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyBezier3D, b: ReadonlyBezier3D, t: number, out = new Bezier3D()): Bezier3D {
    const a0x = a.p0.x;
    const a0y = a.p0.y;
    const a0z = a.p0.z;
    const a1x = a.p1.x;
    const a1y = a.p1.y;
    const a1z = a.p1.z;
    const a2x = a.p2.x;
    const a2y = a.p2.y;
    const a2z = a.p2.z;
    const a3x = a.p3.x;
    const a3y = a.p3.y;
    const a3z = a.p3.z;
    out.p0.set(a0x + (b.p0.x - a0x) * t, a0y + (b.p0.y - a0y) * t, a0z + (b.p0.z - a0z) * t);
    out.p1.set(a1x + (b.p1.x - a1x) * t, a1y + (b.p1.y - a1y) * t, a1z + (b.p1.z - a1z) * t);
    out.p2.set(a2x + (b.p2.x - a2x) * t, a2y + (b.p2.y - a2y) * t, a2z + (b.p2.z - a2z) * t);
    out.p3.set(a3x + (b.p3.x - a3x) * t, a3y + (b.p3.y - a3y) * t, a3z + (b.p3.z - a3z) * t);
    return out;
  }

  /** Evaluates `b` at parameter `t` into `out`. */
  static at(b: ReadonlyBezier3D, t: number, out = new Vec3()): Vec3 {
    return out.set(
      evalAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t),
      evalAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t),
      evalAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t),
    );
  }

  /** Evaluates the first derivative `B'(t)` of `b` into `out`. */
  static derivative(b: ReadonlyBezier3D, t: number, out = new Vec3()): Vec3 {
    return out.set(
      evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t),
      evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t),
      evalDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t),
    );
  }

  /** Evaluates the second derivative `B''(t)` of `b` into `out`. */
  static secondDerivative(b: ReadonlyBezier3D, t: number, out = new Vec3()): Vec3 {
    return out.set(
      evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t),
      evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t),
      evalSecondDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t),
    );
  }

  /** Writes the unit tangent vector of `b` at `t` into `out` (`(0, 0, 0)` if degenerate). */
  static getTangent(b: ReadonlyBezier3D, t: number, out = new Vec3()): Vec3 {
    let dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    let dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    let dz = evalDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);
    let len = Math.hypot(dx, dy, dz);
    if (len > GEOM_EPS) {
      return out.set(dx / len, dy / len, dz / len);
    }
    // Fallback to second derivative at zero-velocity endpoints (e.g., p0 == p1 or p2 == p3)
    dx = evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    dy = evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    dz = evalSecondDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);
    if (t >= 0.5) {
      dx = -dx;
      dy = -dy;
      dz = -dz;
    }
    len = Math.hypot(dx, dy, dz);
    if (len > GEOM_EPS) {
      return out.set(dx / len, dy / len, dz / len);
    }
    // Final fallback to chord p3 - p0
    dx = b.p3.x - b.p0.x;
    dy = b.p3.y - b.p0.y;
    dz = b.p3.z - b.p0.z;
    len = Math.hypot(dx, dy, dz);
    if (len > GEOM_EPS) {
      return out.set(dx / len, dy / len, dz / len);
    }
    return out.set(0, 0, 0);
  }

  /**
   * Writes the Frenet-Serret unit binormal `normalize(B'(t) x B''(t))` of `b` at `t` into `out`
   * (`(0, 0, 0)` if straight or degenerate).
   */
  static getBinormal(b: ReadonlyBezier3D, t: number, out = new Vec3()): Vec3 {
    const dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const dz = evalDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);
    const ddx = evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const ddy = evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const ddz = evalSecondDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);

    const bx = dy * ddz - dz * ddy;
    const by = dz * ddx - dx * ddz;
    const bz = dx * ddy - dy * ddx;
    const len = Math.hypot(bx, by, bz);
    if (len <= GEOM_EPS) {
      return out.set(0, 0, 0);
    }
    return out.set(bx / len, by / len, bz / len);
  }

  /**
   * Writes the Frenet-Serret principal unit normal `normalize(B x T)` of `b` at `t` into `out`
   * (`(0, 0, 0)` if straight or degenerate).
   */
  static getNormal(b: ReadonlyBezier3D, t: number, out = new Vec3()): Vec3 {
    const dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const dz = evalDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);
    const ddx = evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const ddy = evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const ddz = evalSecondDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);

    // Binormal B = B' x B''
    const bx = dy * ddz - dz * ddy;
    const by = dz * ddx - dx * ddz;
    const bz = dx * ddy - dy * ddx;

    // Principal normal N = B x B'
    const nx = by * dz - bz * dy;
    const ny = bz * dx - bx * dz;
    const nz = bx * dy - by * dx;
    const len = Math.hypot(nx, ny, nz);
    if (len <= GEOM_EPS) {
      return out.set(0, 0, 0);
    }
    return out.set(nx / len, ny / len, nz / len);
  }

  /** Evaluates the point at arc-length distance `s` along `b` into `out`. */
  static atArcLength(b: ReadonlyBezier3D, s: number, steps = 16, out = new Vec3()): Vec3 {
    const t = Bezier3D.arcLengthToParameter(b, s, steps);
    return Bezier3D.at(b, t, out);
  }

  /** Writes the exact tight axis-aligned bounding box of `b` into `out`. */
  static getBounds(b: ReadonlyBezier3D, out = new AABB3D()): AABB3D {
    expandAxisBounds(b.p0.x, b.p1.x, b.p2.x, b.p3.x, out, 0);
    expandAxisBounds(b.p0.y, b.p1.y, b.p2.y, b.p3.y, out, 1);
    expandAxisBounds(b.p0.z, b.p1.z, b.p2.z, b.p3.z, out, 2);
    return out;
  }

  /** Writes the axis-aligned bounding box of the four control points of `b` into `out`. */
  static getControlBounds(b: ReadonlyBezier3D, out = new AABB3D()): AABB3D {
    const minX = Math.min(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
    const minY = Math.min(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
    const minZ = Math.min(b.p0.z, b.p1.z, b.p2.z, b.p3.z);
    const maxX = Math.max(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
    const maxY = Math.max(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
    const maxZ = Math.max(b.p0.z, b.p1.z, b.p2.z, b.p3.z);
    out.min.set(minX, minY, minZ);
    out.max.set(maxX, maxY, maxZ);
    return out;
  }

  /** Splits `b` at parameter `t` into `leftOut` (`[0, t]`) and `rightOut` (`[t, 1]`). */
  static split(
    b: ReadonlyBezier3D,
    t: number,
    leftOut = new Bezier3D(),
    rightOut = new Bezier3D(),
  ): [Bezier3D, Bezier3D] {
    const p0x = b.p0.x;
    const p0y = b.p0.y;
    const p0z = b.p0.z;
    const p1x = b.p1.x;
    const p1y = b.p1.y;
    const p1z = b.p1.z;
    const p2x = b.p2.x;
    const p2y = b.p2.y;
    const p2z = b.p2.z;
    const p3x = b.p3.x;
    const p3y = b.p3.y;
    const p3z = b.p3.z;

    const q0x = p0x + (p1x - p0x) * t;
    const q0y = p0y + (p1y - p0y) * t;
    const q0z = p0z + (p1z - p0z) * t;
    const q1x = p1x + (p2x - p1x) * t;
    const q1y = p1y + (p2y - p1y) * t;
    const q1z = p1z + (p2z - p1z) * t;
    const q2x = p2x + (p3x - p2x) * t;
    const q2y = p2y + (p3y - p2y) * t;
    const q2z = p2z + (p3z - p2z) * t;

    const r0x = q0x + (q1x - q0x) * t;
    const r0y = q0y + (q1y - q0y) * t;
    const r0z = q0z + (q1z - q0z) * t;
    const r1x = q1x + (q2x - q1x) * t;
    const r1y = q1y + (q2y - q1y) * t;
    const r1z = q1z + (q2z - q1z) * t;

    const sx = r0x + (r1x - r0x) * t;
    const sy = r0y + (r1y - r0y) * t;
    const sz = r0z + (r1z - r0z) * t;

    leftOut.p0.set(p0x, p0y, p0z);
    leftOut.p1.set(q0x, q0y, q0z);
    leftOut.p2.set(r0x, r0y, r0z);
    leftOut.p3.set(sx, sy, sz);

    rightOut.p0.set(sx, sy, sz);
    rightOut.p1.set(r1x, r1y, r1z);
    rightOut.p2.set(q2x, q2y, q2z);
    rightOut.p3.set(p3x, p3y, p3z);

    return [leftOut, rightOut];
  }

  /** Extracts the exact sub-curve of `b` over parameter interval `[t0, t1]` into `out`. */
  static subCurve(b: ReadonlyBezier3D, t0: number, t1: number, out = new Bezier3D()): Bezier3D {
    if (t0 === 0 && t1 === 1) {
      return out.copy(b);
    }
    if (t0 === 1 && t1 === 0) {
      return out.copy(b).flip();
    }
    if (t0 === t1) {
      const x = evalAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t0);
      const y = evalAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t0);
      const z = evalAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t0);
      out.p0.set(x, y, z);
      out.p1.set(x, y, z);
      out.p2.set(x, y, z);
      out.p3.set(x, y, z);
      return out;
    }
    const tmp = new Bezier3D();
    if (Math.abs(1 - t0) >= Math.abs(t1)) {
      Bezier3D.split(b, t0, tmp, out);
      const u = (t1 - t0) / (1 - t0);
      Bezier3D.split(out, u, out, tmp);
    } else {
      Bezier3D.split(b, t1, out, tmp);
      const u = t0 / t1;
      Bezier3D.split(out, u, tmp, out);
    }
    return out;
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  static sample(b: ReadonlyBezier3D, segments: number): Vec3[] {
    if (segments <= 0) {
      return [new Vec3(b.p0.x, b.p0.y, b.p0.z)];
    }
    const points: Vec3[] = [];
    for (let i = 0; i <= segments; i++) {
      points.push(Bezier3D.at(b, i / segments));
    }
    return points;
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along `b`. */
  static sampleByArcLength(b: ReadonlyBezier3D, segments: number): Vec3[] {
    if (segments <= 0) {
      return [new Vec3(b.p0.x, b.p0.y, b.p0.z)];
    }
    const total = Bezier3D.length(b);
    const points: Vec3[] = [];
    for (let i = 0; i <= segments; i++) {
      if (i === 0) {
        points.push(new Vec3(b.p0.x, b.p0.y, b.p0.z));
      } else if (i === segments) {
        points.push(new Vec3(b.p3.x, b.p3.y, b.p3.z));
      } else {
        const s = (total * i) / segments;
        points.push(Bezier3D.atArcLength(b, s));
      }
    }
    return points;
  }

  /** Writes the closest point on `b` to `p` into `out`. */
  static closestPointToPoint(
    b: ReadonlyBezier3D,
    p: ReadonlyVec3,
    samples = 32,
    out = new Vec3(),
  ): Vec3 {
    const t = Bezier3D.closestPointToPointParameter(b, p, samples);
    return Bezier3D.at(b, t, out);
  }

  //////// Static scalar & query operations

  /** Returns the unsigned curvature `|B'(t) x B''(t)| / |B'(t)|^3` of `b` at `t` (`0` if degenerate). */
  static curvature(b: ReadonlyBezier3D, t: number): number {
    const dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const dz = evalDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);
    const speedSq = dx * dx + dy * dy + dz * dz;
    if (speedSq <= GEOM_EPS) {
      return 0;
    }
    const ddx = evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const ddy = evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const ddz = evalSecondDerivAxis(b.p0.z, b.p1.z, b.p2.z, b.p3.z, t);
    const cx = dy * ddz - dz * ddy;
    const cy = dz * ddx - dx * ddz;
    const cz = dx * ddy - dy * ddx;
    return Math.hypot(cx, cy, cz) / (speedSq * Math.sqrt(speedSq));
  }

  /** Computes the arc length of `b` using 5-point Gauss-Legendre quadrature over `steps` subintervals. */
  static length(b: ReadonlyBezier3D, steps = 16): number {
    const n = Math.max(1, Math.floor(steps));
    const dt = 1 / n;
    let total = 0;
    for (let i = 0; i < n; i++) {
      total += arcLengthSegment(b, i * dt, (i + 1) * dt);
    }
    return total;
  }

  /** Maps an arc-length distance `s` (clamped to `[0, length]`) to its parameter `t` in `[0, 1]`. */
  static arcLengthToParameter(b: ReadonlyBezier3D, s: number, steps = 16): number {
    if (s <= 0) {
      return 0;
    }
    const n = Math.max(1, Math.floor(steps));
    const dt = 1 / n;
    let cumPrev = 0;
    let tLo = 0;
    let tHi = 1;
    let sLo = 0;
    let sHi = 0;
    let found = false;

    for (let i = 0; i < n; i++) {
      const a = i * dt;
      const c = (i + 1) * dt;
      const segLen = arcLengthSegment(b, a, c);
      const cumNext = cumPrev + segLen;
      if (s <= cumNext) {
        tLo = a;
        tHi = c;
        sLo = cumPrev;
        sHi = cumNext;
        found = true;
        break;
      }
      cumPrev = cumNext;
    }

    if (!found) {
      return cumPrev > 0 ? 1 : 0;
    }

    const target = s - sLo;
    const segTotal = sHi - sLo;
    if (segTotal <= GEOM_EPS) {
      return tLo;
    }

    let lo = tLo;
    let hi = tHi;
    let t = tLo + (tHi - tLo) * (target / segTotal);

    for (let i = 0; i < 16; i++) {
      const current = arcLengthSegment(b, tLo, t);
      const err = current - target;
      if (Math.abs(err) < 1e-10) {
        return t;
      }
      if (err < 0) {
        lo = t;
      } else {
        hi = t;
      }
      const spd = speedAt(b, t);
      if (spd > GEOM_EPS) {
        const nextT = t - err / spd;
        if (nextT > lo && nextT < hi) {
          t = nextT;
          continue;
        }
      }
      t = (lo + hi) * 0.5;
    }
    return t;
  }

  /** Returns the parameter `t` in `[0, 1]` of the closest point on `b` to `p`. */
  static closestPointToPointParameter(b: ReadonlyBezier3D, p: ReadonlyVec3, samples = 32): number {
    const n = Math.max(4, Math.floor(samples));
    const dt = 1 / n;
    const px = p.x;
    const py = p.y;
    const pz = p.z;

    let bestT = 0;
    let bestDistSq = distSqAt(b, px, py, pz, 0);

    // 3-point sliding window detects every local minimum (including endpoints) in a single pass with zero allocations
    let prevD2 = Infinity;
    let currD2 = bestDistSq;
    let nextD2 = distSqAt(b, px, py, pz, dt);

    for (let i = 0; i <= n; i++) {
      const tInit = i * dt;
      if (currD2 < bestDistSq) {
        bestDistSq = currD2;
        bestT = tInit;
      }
      if (currD2 <= prevD2 && currD2 <= nextD2) {
        const lo = i === 0 ? 0 : tInit - dt;
        const hi = i === n ? 1 : tInit + dt;
        const candidate = refineClosestParameter(b, px, py, pz, tInit, lo, hi);
        const d2 = distSqAt(b, px, py, pz, candidate);
        if (d2 < bestDistSq) {
          bestDistSq = d2;
          bestT = candidate;
        }
      }
      prevD2 = currD2;
      currD2 = nextD2;
      nextD2 = i + 2 <= n ? distSqAt(b, px, py, pz, (i + 2) * dt) : Infinity;
    }

    // Explicitly check endpoints t=0 and t=1
    const d0 = distSqAt(b, px, py, pz, 0);
    if (d0 < bestDistSq) {
      bestDistSq = d0;
      bestT = 0;
    }
    const d1 = distSqAt(b, px, py, pz, 1);
    if (d1 < bestDistSq) {
      bestT = 1;
    }

    return bestT;
  }

  /** Returns the squared Euclidean distance from `b` to `p`. */
  static distanceToPointSq(b: ReadonlyBezier3D, p: ReadonlyVec3, samples = 32): number {
    const t = Bezier3D.closestPointToPointParameter(b, p, samples);
    return distSqAt(b, p.x, p.y, p.z, t);
  }

  /** Returns the Euclidean distance from `b` to `p`. */
  static distanceToPoint(b: ReadonlyBezier3D, p: ReadonlyVec3, samples = 32): number {
    return Math.sqrt(Bezier3D.distanceToPointSq(b, p, samples));
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyBezier3D, b: ReadonlyBezier3D): boolean {
    return (
      a.p0.x === b.p0.x &&
      a.p0.y === b.p0.y &&
      a.p0.z === b.p0.z &&
      a.p1.x === b.p1.x &&
      a.p1.y === b.p1.y &&
      a.p1.z === b.p1.z &&
      a.p2.x === b.p2.x &&
      a.p2.y === b.p2.y &&
      a.p2.z === b.p2.z &&
      a.p3.x === b.p3.x &&
      a.p3.y === b.p3.y &&
      a.p3.z === b.p3.z
    );
  }

  /** Returns `true` if all four control points of `a` and `b` are within `epsilon`. */
  static approxEquals(
    a: ReadonlyBezier3D,
    b: ReadonlyBezier3D,
    epsilon = Bezier3D.EPSILON,
  ): boolean {
    return (
      Math.abs(a.p0.x - b.p0.x) <= epsilon &&
      Math.abs(a.p0.y - b.p0.y) <= epsilon &&
      Math.abs(a.p0.z - b.p0.z) <= epsilon &&
      Math.abs(a.p1.x - b.p1.x) <= epsilon &&
      Math.abs(a.p1.y - b.p1.y) <= epsilon &&
      Math.abs(a.p1.z - b.p1.z) <= epsilon &&
      Math.abs(a.p2.x - b.p2.x) <= epsilon &&
      Math.abs(a.p2.y - b.p2.y) <= epsilon &&
      Math.abs(a.p2.z - b.p2.z) <= epsilon &&
      Math.abs(a.p3.x - b.p3.x) <= epsilon &&
      Math.abs(a.p3.y - b.p3.y) <= epsilon &&
      Math.abs(a.p3.z - b.p3.z) <= epsilon
    );
  }
}
