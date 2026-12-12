import type { ReadonlyMat3 } from "../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../transform/Transform2D.js";
import type { MutableArrayLike } from "../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../linear/Vec2.js";
import { Vec2 } from "../linear/Vec2.js";
import { AABB2D } from "../geometry/2d/AABB2D.js";
import { EPSILON } from "../core/scalar.js";

/** A mutable 2D cubic Bézier curve-like object with control points `p0`, `p1`, `p2`, and `p3`. */
export interface Bezier2DLike {
  p0: Vec2Like;
  p1: Vec2Like;
  p2: Vec2Like;
  p3: Vec2Like;
}

/** A read-only 2D cubic Bézier curve-like object with control points `p0`, `p1`, `p2`, and `p3`. */
export interface ReadonlyBezier2D {
  readonly p0: ReadonlyVec2;
  readonly p1: ReadonlyVec2;
  readonly p2: ReadonlyVec2;
  readonly p3: ReadonlyVec2;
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

function speedAt(b: ReadonlyBezier2D, t: number): number {
  const dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
  const dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
  return Math.hypot(dx, dy);
}

function arcLengthSegment(b: ReadonlyBezier2D, t0: number, t1: number): number {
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
  out: AABB2D,
  isY: boolean,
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
  if (isY) {
    out.min.y = lo;
    out.max.y = hi;
  } else {
    out.min.x = lo;
    out.max.x = hi;
  }
}

function distSqAt(b: ReadonlyBezier2D, px: number, py: number, t: number): number {
  const dx = evalAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t) - px;
  const dy = evalAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t) - py;
  return dx * dx + dy * dy;
}

function refineClosestParameter(
  b: ReadonlyBezier2D,
  px: number,
  py: number,
  tInit: number,
  loBound: number,
  hiBound: number,
): number {
  let t = tInit;
  let bestDistSq = distSqAt(b, px, py, t);

  // Newton-Raphson iterations on g(t) = (B(t) - P) . B'(t) = 0
  for (let i = 0; i < 8; i++) {
    const bx = evalAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t) - px;
    const by = evalAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t) - py;
    const dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const ddx = evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const ddy = evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);

    const g = bx * dx + by * dy;
    const gPrime = dx * dx + dy * dy + bx * ddx + by * ddy;
    if (Math.abs(g) < GEOM_EPS || Math.abs(gPrime) < GEOM_EPS) {
      break;
    }

    const nextT = Math.max(loBound, Math.min(hiBound, t - g / gPrime));
    const nextDistSq = distSqAt(b, px, py, nextT);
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
  let fc = distSqAt(b, px, py, c);
  let fd = distSqAt(b, px, py, d);
  for (let i = 0; i < 24; i++) {
    if (fc < fd) {
      hi = d;
      d = c;
      fd = fc;
      c = hi - GOLDEN_RATIO * (hi - lo);
      fc = distSqAt(b, px, py, c);
    } else {
      lo = c;
      c = d;
      fc = fd;
      d = lo + GOLDEN_RATIO * (hi - lo);
      fd = distSqAt(b, px, py, d);
    }
    if (hi - lo < 1e-12) {
      break;
    }
  }
  const mid = (lo + hi) * 0.5;
  if (distSqAt(b, px, py, mid) < bestDistSq) {
    t = mid;
  }
  return t;
}

/**
 * 2D cubic Bézier curve defined by four control points `p0`, `p1`, `p2`, and `p3`.
 *
 * Linear and quadratic Bézier curves can be represented exactly via `setFromLine` / `fromLine`
 * and `setFromQuadratic` / `fromQuadratic`.
 */
export class Bezier2D implements Bezier2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 8;

  /** Frozen degenerate curve with all control points at the origin. */
  static readonly ZERO: ReadonlyBezier2D = /* @__PURE__ */ (() => {
    const b = new Bezier2D();
    Object.freeze(b.p0);
    Object.freeze(b.p1);
    Object.freeze(b.p2);
    Object.freeze(b.p3);
    return Object.freeze(b);
  })();

  /** Frozen unit linear curve along `+X` from `(0, 0)` to `(1, 0)`. */
  static readonly UNIT: ReadonlyBezier2D = /* @__PURE__ */ (() => {
    const b = new Bezier2D(
      { x: 0, y: 0 },
      { x: ONE_THIRD, y: 0 },
      { x: TWO_THIRDS, y: 0 },
      { x: 1, y: 0 },
    );
    Object.freeze(b.p0);
    Object.freeze(b.p1);
    Object.freeze(b.p2);
    Object.freeze(b.p3);
    return Object.freeze(b);
  })();

  //////// Properties

  readonly p0: Vec2;
  readonly p1: Vec2;
  readonly p2: Vec2;
  readonly p3: Vec2;

  //////// Constructor

  /**
   * Creates a new 2D cubic Bézier curve.
   * Defaults all four control points to `(0, 0)`.
   */
  constructor(p0?: ReadonlyVec2, p1?: ReadonlyVec2, p2?: ReadonlyVec2, p3?: ReadonlyVec2) {
    this.p0 = p0 ? new Vec2(p0.x, p0.y) : new Vec2(0, 0);
    this.p1 = p1 ? new Vec2(p1.x, p1.y) : new Vec2(0, 0);
    this.p2 = p2 ? new Vec2(p2.x, p2.y) : new Vec2(0, 0);
    this.p3 = p3 ? new Vec2(p3.x, p3.y) : new Vec2(0, 0);
  }

  //////// Public methods

  /** Sets all four control points. */
  set(p0: ReadonlyVec2, p1: ReadonlyVec2, p2: ReadonlyVec2, p3: ReadonlyVec2): this {
    this.p0.set(p0.x, p0.y);
    this.p1.set(p1.x, p1.y);
    this.p2.set(p2.x, p2.y);
    this.p3.set(p3.x, p3.y);
    return this;
  }

  /** Sets control point `p0` components. */
  setP0(x: number, y: number): this {
    this.p0.set(x, y);
    return this;
  }

  /** Copies control point `p0` from `v`. */
  setP0Vec(v: ReadonlyVec2): this {
    this.p0.copy(v);
    return this;
  }

  /** Sets control point `p1` components. */
  setP1(x: number, y: number): this {
    this.p1.set(x, y);
    return this;
  }

  /** Copies control point `p1` from `v`. */
  setP1Vec(v: ReadonlyVec2): this {
    this.p1.copy(v);
    return this;
  }

  /** Sets control point `p2` components. */
  setP2(x: number, y: number): this {
    this.p2.set(x, y);
    return this;
  }

  /** Copies control point `p2` from `v`. */
  setP2Vec(v: ReadonlyVec2): this {
    this.p2.copy(v);
    return this;
  }

  /** Sets control point `p3` components. */
  setP3(x: number, y: number): this {
    this.p3.set(x, y);
    return this;
  }

  /** Copies control point `p3` from `v`. */
  setP3Vec(v: ReadonlyVec2): this {
    this.p3.copy(v);
    return this;
  }

  /** Sets this curve to the exact cubic representation of the line segment from `start` to `end`. */
  setFromLine(start: ReadonlyVec2, end: ReadonlyVec2): this {
    const sx = start.x;
    const sy = start.y;
    const dx = end.x - sx;
    const dy = end.y - sy;
    this.p0.set(sx, sy);
    this.p1.set(sx + dx * ONE_THIRD, sy + dy * ONE_THIRD);
    this.p2.set(sx + dx * TWO_THIRDS, sy + dy * TWO_THIRDS);
    this.p3.set(end.x, end.y);
    return this;
  }

  /** Sets this curve to the exact degree-elevated cubic representation of quadratic Bézier `(q0, q1, q2)`. */
  setFromQuadratic(q0: ReadonlyVec2, q1: ReadonlyVec2, q2: ReadonlyVec2): this {
    const q0x = q0.x;
    const q0y = q0.y;
    const q1x = q1.x;
    const q1y = q1.y;
    const q2x = q2.x;
    const q2y = q2.y;
    this.p0.set(q0x, q0y);
    this.p1.set(q0x + (q1x - q0x) * TWO_THIRDS, q0y + (q1y - q0y) * TWO_THIRDS);
    this.p2.set(q2x + (q1x - q2x) * TWO_THIRDS, q2y + (q1y - q2y) * TWO_THIRDS);
    this.p3.set(q2x, q2y);
    return this;
  }

  /** Resets all four control points to `(0, 0)`. */
  zero(): this {
    this.p0.set(0, 0);
    this.p1.set(0, 0);
    this.p2.set(0, 0);
    this.p3.set(0, 0);
    return this;
  }

  /** Copies all four control points from `b`. */
  copy(b: ReadonlyBezier2D): this {
    this.p0.set(b.p0.x, b.p0.y);
    this.p1.set(b.p1.x, b.p1.y);
    this.p2.set(b.p2.x, b.p2.y);
    this.p3.set(b.p3.x, b.p3.y);
    return this;
  }

  /** Returns a new `Bezier2D` with the same control points. */
  clone(): Bezier2D {
    return new Bezier2D(this.p0, this.p1, this.p2, this.p3);
  }

  /** Reads `[p0x, p0y, p1x, p1y, p2x, p2y, p3x, p3y]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.p0.set(array[offset], array[offset + 1]);
    this.p1.set(array[offset + 2], array[offset + 3]);
    this.p2.set(array[offset + 4], array[offset + 5]);
    this.p3.set(array[offset + 6], array[offset + 7]);
    return this;
  }

  /** Writes `[p0x, p0y, p1x, p1y, p2x, p2y, p3x, p3y]` into an interleaved array/TypedArray starting at `offset`, or returns a new 8-element tuple. */
  toArray(): [number, number, number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.p0.x,
        this.p0.y,
        this.p1.x,
        this.p1.y,
        this.p2.x,
        this.p2.y,
        this.p3.x,
        this.p3.y,
      ];
    }
    out[offset] = this.p0.x;
    out[offset + 1] = this.p0.y;
    out[offset + 2] = this.p1.x;
    out[offset + 3] = this.p1.y;
    out[offset + 4] = this.p2.x;
    out[offset + 5] = this.p2.y;
    out[offset + 6] = this.p3.x;
    out[offset + 7] = this.p3.y;
    return out;
  }

  /** Reads control points from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    p0Xs: ArrayLike<number>,
    p0Ys: ArrayLike<number>,
    p1Xs: ArrayLike<number>,
    p1Ys: ArrayLike<number>,
    p2Xs: ArrayLike<number>,
    p2Ys: ArrayLike<number>,
    p3Xs: ArrayLike<number>,
    p3Ys: ArrayLike<number>,
    index: number,
  ): this {
    this.p0.set(p0Xs[index], p0Ys[index]);
    this.p1.set(p1Xs[index], p1Ys[index]);
    this.p2.set(p2Xs[index], p2Ys[index]);
    this.p3.set(p3Xs[index], p3Ys[index]);
    return this;
  }

  /** Writes control points into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    p0Xs: MutableArrayLike<number>,
    p0Ys: MutableArrayLike<number>,
    p1Xs: MutableArrayLike<number>,
    p1Ys: MutableArrayLike<number>,
    p2Xs: MutableArrayLike<number>,
    p2Ys: MutableArrayLike<number>,
    p3Xs: MutableArrayLike<number>,
    p3Ys: MutableArrayLike<number>,
    index: number,
  ): this {
    p0Xs[index] = this.p0.x;
    p0Ys[index] = this.p0.y;
    p1Xs[index] = this.p1.x;
    p1Ys[index] = this.p1.y;
    p2Xs[index] = this.p2.x;
    p2Ys[index] = this.p2.y;
    p3Xs[index] = this.p3.x;
    p3Ys[index] = this.p3.y;
    return this;
  }

  //////// Evaluation & derivatives

  /** Evaluates the curve position `B(t)` into `out`. */
  at(t: number, out = new Vec2()): Vec2 {
    return Bezier2D.at(this, t, out);
  }

  /** Evaluates the first derivative (velocity vector) `B'(t)` into `out`. */
  derivative(t: number, out = new Vec2()): Vec2 {
    return Bezier2D.derivative(this, t, out);
  }

  /** Evaluates the second derivative (acceleration vector) `B''(t)` into `out`. */
  secondDerivative(t: number, out = new Vec2()): Vec2 {
    return Bezier2D.secondDerivative(this, t, out);
  }

  /** Writes the unit tangent vector at parameter `t` into `out` (`(0, 0)` if degenerate). */
  getTangent(t: number, out = new Vec2()): Vec2 {
    return Bezier2D.getTangent(this, t, out);
  }

  /** Writes the unit left-hand normal `(-ty, tx)` at parameter `t` into `out` (`(0, 0)` if degenerate). */
  getNormal(t: number, out = new Vec2()): Vec2 {
    return Bezier2D.getNormal(this, t, out);
  }

  /** Returns the signed curvature `(x' y'' - y' x'') / (x'^2 + y'^2)^(3/2)` at parameter `t` (`0` if degenerate). */
  curvature(t: number): number {
    return Bezier2D.curvature(this, t);
  }

  //////// Metrics, bounds, subdivision & sampling

  /**
   * Computes the arc length of this curve using 5-point Gauss-Legendre quadrature
   * over `steps` subintervals (default `16`).
   */
  length(steps = 16): number {
    return Bezier2D.length(this, steps);
  }

  /**
   * Maps an arc-length distance `s` (clamped to `[0, length]`) to its curve parameter `t` in `[0, 1]`.
   */
  arcLengthToParameter(s: number, steps = 16): number {
    return Bezier2D.arcLengthToParameter(this, s, steps);
  }

  /** Evaluates the point at arc-length distance `s` along this curve into `out`. */
  atArcLength(s: number, steps = 16, out = new Vec2()): Vec2 {
    return Bezier2D.atArcLength(this, s, steps, out);
  }

  /** Writes the exact tight axis-aligned bounding box of this curve into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return Bezier2D.getBounds(this, out);
  }

  /** Writes the axis-aligned bounding box of the four control points into `out`. */
  getControlBounds(out = new AABB2D()): AABB2D {
    return Bezier2D.getControlBounds(this, out);
  }

  /**
   * Splits this curve at parameter `t` using de Casteljau's algorithm,
   * writing the left `[0, t]` and right `[t, 1]` sub-curves into `leftOut` and `rightOut`.
   */
  split(t: number, leftOut = new Bezier2D(), rightOut = new Bezier2D()): [Bezier2D, Bezier2D] {
    return Bezier2D.split(this, t, leftOut, rightOut);
  }

  /** Extracts the exact sub-curve over parameter interval `[t0, t1]` into `out`. */
  subCurve(t0: number, t1: number, out = new Bezier2D()): Bezier2D {
    return Bezier2D.subCurve(this, t0, t1, out);
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  sample(segments: number): Vec2[] {
    return Bezier2D.sample(this, segments);
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along this curve. */
  sampleByArcLength(segments: number): Vec2[] {
    return Bezier2D.sampleByArcLength(this, segments);
  }

  //////// Transformations (in-place)

  /** Reverses the curve direction in place (`p0 <-> p3`, `p1 <-> p2`). */
  flip(): this {
    const p0x = this.p0.x;
    const p0y = this.p0.y;
    const p1x = this.p1.x;
    const p1y = this.p1.y;
    this.p0.set(this.p3.x, this.p3.y);
    this.p1.set(this.p2.x, this.p2.y);
    this.p2.set(p1x, p1y);
    this.p3.set(p0x, p0y);
    return this;
  }

  /** Translates all four control points by `offset`. */
  translate(offset: ReadonlyVec2): this {
    this.p0.x += offset.x;
    this.p0.y += offset.y;
    this.p1.x += offset.x;
    this.p1.y += offset.y;
    this.p2.x += offset.x;
    this.p2.y += offset.y;
    this.p3.x += offset.x;
    this.p3.y += offset.y;
    return this;
  }

  /** Scales all four control points around their centroid by `factor`. */
  scale(factor: number): this {
    const cx = (this.p0.x + this.p1.x + this.p2.x + this.p3.x) * 0.25;
    const cy = (this.p0.y + this.p1.y + this.p2.y + this.p3.y) * 0.25;
    this.p0.set(cx + (this.p0.x - cx) * factor, cy + (this.p0.y - cy) * factor);
    this.p1.set(cx + (this.p1.x - cx) * factor, cy + (this.p1.y - cy) * factor);
    this.p2.set(cx + (this.p2.x - cx) * factor, cy + (this.p2.y - cy) * factor);
    this.p3.set(cx + (this.p3.x - cx) * factor, cy + (this.p3.y - cy) * factor);
    return this;
  }

  /** Transforms all four control points by a 2D TRS transform `t`. */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const sx = t.scale.x;
    const sy = t.scale.y;
    const tx = t.position.x;
    const ty = t.position.y;

    let x = this.p0.x * sx;
    let y = this.p0.y * sy;
    this.p0.set(x * c - y * s + tx, x * s + y * c + ty);

    x = this.p1.x * sx;
    y = this.p1.y * sy;
    this.p1.set(x * c - y * s + tx, x * s + y * c + ty);

    x = this.p2.x * sx;
    y = this.p2.y * sy;
    this.p2.set(x * c - y * s + tx, x * s + y * c + ty);

    x = this.p3.x * sx;
    y = this.p3.y * sy;
    this.p3.set(x * c - y * s + tx, x * s + y * c + ty);
    return this;
  }

  /** Transforms all four control points by a 2D affine 3x3 column-major matrix `m`. */
  transformByMat3(m: ReadonlyMat3): this {
    let x = this.p0.x;
    let y = this.p0.y;
    this.p0.set(m.m00 * x + m.m01 * y + m.m02, m.m10 * x + m.m11 * y + m.m12);

    x = this.p1.x;
    y = this.p1.y;
    this.p1.set(m.m00 * x + m.m01 * y + m.m02, m.m10 * x + m.m11 * y + m.m12);

    x = this.p2.x;
    y = this.p2.y;
    this.p2.set(m.m00 * x + m.m01 * y + m.m02, m.m10 * x + m.m11 * y + m.m12);

    x = this.p3.x;
    y = this.p3.y;
    this.p3.set(m.m00 * x + m.m01 * y + m.m02, m.m10 * x + m.m11 * y + m.m12);
    return this;
  }

  /** Linearly interpolates all four control points toward `b` by factor `t`. */
  lerp(b: ReadonlyBezier2D, t: number): this {
    this.p0.x += (b.p0.x - this.p0.x) * t;
    this.p0.y += (b.p0.y - this.p0.y) * t;
    this.p1.x += (b.p1.x - this.p1.x) * t;
    this.p1.y += (b.p1.y - this.p1.y) * t;
    this.p2.x += (b.p2.x - this.p2.x) * t;
    this.p2.y += (b.p2.y - this.p2.y) * t;
    this.p3.x += (b.p3.x - this.p3.x) * t;
    this.p3.y += (b.p3.y - this.p3.y) * t;
    return this;
  }

  //////// Spatial queries

  /** Returns the parameter `t` in `[0, 1]` of the closest point on this curve to `p`. */
  closestPointToPointParameter(p: ReadonlyVec2, samples = 32): number {
    return Bezier2D.closestPointToPointParameter(this, p, samples);
  }

  /** Writes the closest point on this curve to `p` into `out`. */
  closestPointToPoint(p: ReadonlyVec2, samples = 32, out = new Vec2()): Vec2 {
    return Bezier2D.closestPointToPoint(this, p, samples, out);
  }

  /** Returns the squared Euclidean distance from this curve to `p`. */
  distanceToPointSq(p: ReadonlyVec2, samples = 32): number {
    return Bezier2D.distanceToPointSq(this, p, samples);
  }

  /** Returns the Euclidean distance from this curve to `p`. */
  distanceToPoint(p: ReadonlyVec2, samples = 32): number {
    return Bezier2D.distanceToPoint(this, p, samples);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if all four control points strictly equal those of `b`. */
  equals(b: ReadonlyBezier2D): boolean {
    return Bezier2D.equals(this, b);
  }

  /** Returns `true` if all four control points are within `epsilon` of `b`. */
  approxEquals(b: ReadonlyBezier2D, epsilon = Bezier2D.EPSILON): boolean {
    return Bezier2D.approxEquals(this, b, epsilon);
  }

  /** Returns `true` if all control point components are finite numbers. */
  isFinite(): boolean {
    return this.p0.isFinite() && this.p1.isFinite() && this.p2.isFinite() && this.p3.isFinite();
  }

  toString(): string {
    return `Bezier2D(p0=(${this.p0.x}, ${this.p0.y}), p1=(${this.p1.x}, ${this.p1.y}), p2=(${this.p2.x}, ${this.p2.y}), p3=(${this.p3.x}, ${this.p3.y}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `b` into `out`. */
  static from(b: ReadonlyBezier2D, out = new Bezier2D()): Bezier2D {
    return out.copy(b);
  }

  /** Creates the exact cubic representation of the line segment from `start` to `end` into `out`. */
  static fromLine(start: ReadonlyVec2, end: ReadonlyVec2, out = new Bezier2D()): Bezier2D {
    return out.setFromLine(start, end);
  }

  /** Creates the exact degree-elevated cubic representation of quadratic Bézier `(q0, q1, q2)` into `out`. */
  static fromQuadratic(
    q0: ReadonlyVec2,
    q1: ReadonlyVec2,
    q2: ReadonlyVec2,
    out = new Bezier2D(),
  ): Bezier2D {
    return out.setFromQuadratic(q0, q1, q2);
  }

  /** Reads `[p0x, p0y, p1x, p1y, p2x, p2y, p3x, p3y]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Bezier2D()): Bezier2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[p0x, p0y, p1x, p1y, p2x, p2y, p3x, p3y]` of `b` into an interleaved array/TypedArray starting at `offset`, or returns a new 8-element tuple. */
  static toArray(
    b: ReadonlyBezier2D,
  ): [number, number, number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    b: ReadonlyBezier2D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    b: ReadonlyBezier2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [b.p0.x, b.p0.y, b.p1.x, b.p1.y, b.p2.x, b.p2.y, b.p3.x, b.p3.y];
    }
    out[offset] = b.p0.x;
    out[offset + 1] = b.p0.y;
    out[offset + 2] = b.p1.x;
    out[offset + 3] = b.p1.y;
    out[offset + 4] = b.p2.x;
    out[offset + 5] = b.p2.y;
    out[offset + 6] = b.p3.x;
    out[offset + 7] = b.p3.y;
    return out;
  }

  /** Reads control points from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    p0Xs: ArrayLike<number>,
    p0Ys: ArrayLike<number>,
    p1Xs: ArrayLike<number>,
    p1Ys: ArrayLike<number>,
    p2Xs: ArrayLike<number>,
    p2Ys: ArrayLike<number>,
    p3Xs: ArrayLike<number>,
    p3Ys: ArrayLike<number>,
    index: number,
    out = new Bezier2D(),
  ): Bezier2D {
    return out.fromSoA(p0Xs, p0Ys, p1Xs, p1Ys, p2Xs, p2Ys, p3Xs, p3Ys, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Reverses `b` into `out`. */
  static flip(b: ReadonlyBezier2D, out = new Bezier2D()): Bezier2D {
    return out.copy(b).flip();
  }

  /** Translates `b` by `offset` into `out`. */
  static translate(b: ReadonlyBezier2D, offset: ReadonlyVec2, out = new Bezier2D()): Bezier2D {
    return out.copy(b).translate(offset);
  }

  /** Scales `b` around its control-point centroid by `factor` into `out`. */
  static scale(b: ReadonlyBezier2D, factor: number, out = new Bezier2D()): Bezier2D {
    return out.copy(b).scale(factor);
  }

  /** Transforms `b` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    b: ReadonlyBezier2D,
    t: ReadonlyTransform2D,
    out = new Bezier2D(),
  ): Bezier2D {
    return out.copy(b).transformByTransform2D(t);
  }

  /** Transforms `b` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(b: ReadonlyBezier2D, m: ReadonlyMat3, out = new Bezier2D()): Bezier2D {
    return out.copy(b).transformByMat3(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyBezier2D, b: ReadonlyBezier2D, t: number, out = new Bezier2D()): Bezier2D {
    const a0x = a.p0.x;
    const a0y = a.p0.y;
    const a1x = a.p1.x;
    const a1y = a.p1.y;
    const a2x = a.p2.x;
    const a2y = a.p2.y;
    const a3x = a.p3.x;
    const a3y = a.p3.y;
    out.p0.set(a0x + (b.p0.x - a0x) * t, a0y + (b.p0.y - a0y) * t);
    out.p1.set(a1x + (b.p1.x - a1x) * t, a1y + (b.p1.y - a1y) * t);
    out.p2.set(a2x + (b.p2.x - a2x) * t, a2y + (b.p2.y - a2y) * t);
    out.p3.set(a3x + (b.p3.x - a3x) * t, a3y + (b.p3.y - a3y) * t);
    return out;
  }

  /** Evaluates `b` at parameter `t` into `out`. */
  static at(b: ReadonlyBezier2D, t: number, out = new Vec2()): Vec2 {
    return out.set(
      evalAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t),
      evalAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t),
    );
  }

  /** Evaluates the first derivative `B'(t)` of `b` into `out`. */
  static derivative(b: ReadonlyBezier2D, t: number, out = new Vec2()): Vec2 {
    return out.set(
      evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t),
      evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t),
    );
  }

  /** Evaluates the second derivative `B''(t)` of `b` into `out`. */
  static secondDerivative(b: ReadonlyBezier2D, t: number, out = new Vec2()): Vec2 {
    return out.set(
      evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t),
      evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t),
    );
  }

  /** Writes the unit tangent vector of `b` at `t` into `out` (`(0, 0)` if degenerate). */
  static getTangent(b: ReadonlyBezier2D, t: number, out = new Vec2()): Vec2 {
    let dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    let dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    let len = Math.hypot(dx, dy);
    if (len > GEOM_EPS) {
      return out.set(dx / len, dy / len);
    }
    // Fallback to second derivative at zero-velocity endpoints (e.g., p0 == p1 or p2 == p3)
    dx = evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    dy = evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    if (t >= 0.5) {
      dx = -dx;
      dy = -dy;
    }
    len = Math.hypot(dx, dy);
    if (len > GEOM_EPS) {
      return out.set(dx / len, dy / len);
    }
    // Final fallback to chord p3 - p0
    dx = b.p3.x - b.p0.x;
    dy = b.p3.y - b.p0.y;
    len = Math.hypot(dx, dy);
    if (len > GEOM_EPS) {
      return out.set(dx / len, dy / len);
    }
    return out.set(0, 0);
  }

  /** Writes the unit left-hand normal `(-ty, tx)` of `b` at `t` into `out` (`(0, 0)` if degenerate). */
  static getNormal(b: ReadonlyBezier2D, t: number, out = new Vec2()): Vec2 {
    Bezier2D.getTangent(b, t, out);
    const tx = out.x;
    const ty = out.y;
    if (tx === 0 && ty === 0) {
      return out;
    }
    return out.set(-ty, tx);
  }

  /** Evaluates the point at arc-length distance `s` along `b` into `out`. */
  static atArcLength(b: ReadonlyBezier2D, s: number, steps = 16, out = new Vec2()): Vec2 {
    const t = Bezier2D.arcLengthToParameter(b, s, steps);
    return Bezier2D.at(b, t, out);
  }

  /** Writes the exact tight axis-aligned bounding box of `b` into `out`. */
  static getBounds(b: ReadonlyBezier2D, out = new AABB2D()): AABB2D {
    expandAxisBounds(b.p0.x, b.p1.x, b.p2.x, b.p3.x, out, false);
    expandAxisBounds(b.p0.y, b.p1.y, b.p2.y, b.p3.y, out, true);
    return out;
  }

  /** Writes the axis-aligned bounding box of the four control points of `b` into `out`. */
  static getControlBounds(b: ReadonlyBezier2D, out = new AABB2D()): AABB2D {
    const minX = Math.min(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
    const minY = Math.min(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
    const maxX = Math.max(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
    const maxY = Math.max(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
    out.min.set(minX, minY);
    out.max.set(maxX, maxY);
    return out;
  }

  /** Splits `b` at parameter `t` into `leftOut` (`[0, t]`) and `rightOut` (`[t, 1]`). */
  static split(
    b: ReadonlyBezier2D,
    t: number,
    leftOut = new Bezier2D(),
    rightOut = new Bezier2D(),
  ): [Bezier2D, Bezier2D] {
    const p0x = b.p0.x;
    const p0y = b.p0.y;
    const p1x = b.p1.x;
    const p1y = b.p1.y;
    const p2x = b.p2.x;
    const p2y = b.p2.y;
    const p3x = b.p3.x;
    const p3y = b.p3.y;

    const q0x = p0x + (p1x - p0x) * t;
    const q0y = p0y + (p1y - p0y) * t;
    const q1x = p1x + (p2x - p1x) * t;
    const q1y = p1y + (p2y - p1y) * t;
    const q2x = p2x + (p3x - p2x) * t;
    const q2y = p2y + (p3y - p2y) * t;

    const r0x = q0x + (q1x - q0x) * t;
    const r0y = q0y + (q1y - q0y) * t;
    const r1x = q1x + (q2x - q1x) * t;
    const r1y = q1y + (q2y - q1y) * t;

    const sx = r0x + (r1x - r0x) * t;
    const sy = r0y + (r1y - r0y) * t;

    leftOut.p0.set(p0x, p0y);
    leftOut.p1.set(q0x, q0y);
    leftOut.p2.set(r0x, r0y);
    leftOut.p3.set(sx, sy);

    rightOut.p0.set(sx, sy);
    rightOut.p1.set(r1x, r1y);
    rightOut.p2.set(q2x, q2y);
    rightOut.p3.set(p3x, p3y);

    return [leftOut, rightOut];
  }

  /** Extracts the exact sub-curve of `b` over parameter interval `[t0, t1]` into `out`. */
  static subCurve(b: ReadonlyBezier2D, t0: number, t1: number, out = new Bezier2D()): Bezier2D {
    if (t0 === 0 && t1 === 1) {
      return out.copy(b);
    }
    if (t0 === 1 && t1 === 0) {
      return out.copy(b).flip();
    }
    if (t0 === t1) {
      const x = evalAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t0);
      const y = evalAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t0);
      out.p0.set(x, y);
      out.p1.set(x, y);
      out.p2.set(x, y);
      out.p3.set(x, y);
      return out;
    }
    const tmp = new Bezier2D();
    if (Math.abs(1 - t0) >= Math.abs(t1)) {
      Bezier2D.split(b, t0, tmp, out);
      const u = (t1 - t0) / (1 - t0);
      Bezier2D.split(out, u, out, tmp);
    } else {
      Bezier2D.split(b, t1, out, tmp);
      const u = t0 / t1;
      Bezier2D.split(out, u, tmp, out);
    }
    return out;
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  static sample(b: ReadonlyBezier2D, segments: number): Vec2[] {
    if (segments <= 0) {
      return [new Vec2(b.p0.x, b.p0.y)];
    }
    const points: Vec2[] = [];
    for (let i = 0; i <= segments; i++) {
      points.push(Bezier2D.at(b, i / segments));
    }
    return points;
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along `b`. */
  static sampleByArcLength(b: ReadonlyBezier2D, segments: number): Vec2[] {
    if (segments <= 0) {
      return [new Vec2(b.p0.x, b.p0.y)];
    }
    const total = Bezier2D.length(b);
    const points: Vec2[] = [];
    for (let i = 0; i <= segments; i++) {
      if (i === 0) {
        points.push(new Vec2(b.p0.x, b.p0.y));
      } else if (i === segments) {
        points.push(new Vec2(b.p3.x, b.p3.y));
      } else {
        const s = (total * i) / segments;
        points.push(Bezier2D.atArcLength(b, s));
      }
    }
    return points;
  }

  /** Writes the closest point on `b` to `p` into `out`. */
  static closestPointToPoint(
    b: ReadonlyBezier2D,
    p: ReadonlyVec2,
    samples = 32,
    out = new Vec2(),
  ): Vec2 {
    const t = Bezier2D.closestPointToPointParameter(b, p, samples);
    return Bezier2D.at(b, t, out);
  }

  //////// Static scalar & query operations

  /** Returns the signed curvature of `b` at parameter `t` (`0` if degenerate). */
  static curvature(b: ReadonlyBezier2D, t: number): number {
    const dx = evalDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const dy = evalDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    const speedSq = dx * dx + dy * dy;
    if (speedSq <= GEOM_EPS) {
      return 0;
    }
    const ddx = evalSecondDerivAxis(b.p0.x, b.p1.x, b.p2.x, b.p3.x, t);
    const ddy = evalSecondDerivAxis(b.p0.y, b.p1.y, b.p2.y, b.p3.y, t);
    return (dx * ddy - dy * ddx) / (speedSq * Math.sqrt(speedSq));
  }

  /** Computes the arc length of `b` using 5-point Gauss-Legendre quadrature over `steps` subintervals. */
  static length(b: ReadonlyBezier2D, steps = 16): number {
    const n = Math.max(1, Math.floor(steps));
    const dt = 1 / n;
    let total = 0;
    for (let i = 0; i < n; i++) {
      total += arcLengthSegment(b, i * dt, (i + 1) * dt);
    }
    return total;
  }

  /** Maps an arc-length distance `s` (clamped to `[0, length]`) to its parameter `t` in `[0, 1]`. */
  static arcLengthToParameter(b: ReadonlyBezier2D, s: number, steps = 16): number {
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
  static closestPointToPointParameter(b: ReadonlyBezier2D, p: ReadonlyVec2, samples = 32): number {
    const n = Math.max(4, Math.floor(samples));
    const dt = 1 / n;
    const px = p.x;
    const py = p.y;

    let bestT = 0;
    let bestDistSq = distSqAt(b, px, py, 0);

    // 3-point sliding window detects every local minimum (including endpoints) in a single pass with zero allocations
    let prevD2 = Infinity;
    let currD2 = bestDistSq;
    let nextD2 = distSqAt(b, px, py, dt);

    for (let i = 0; i <= n; i++) {
      const tInit = i * dt;
      if (currD2 < bestDistSq) {
        bestDistSq = currD2;
        bestT = tInit;
      }
      if (currD2 <= prevD2 && currD2 <= nextD2) {
        const lo = i === 0 ? 0 : tInit - dt;
        const hi = i === n ? 1 : tInit + dt;
        const candidate = refineClosestParameter(b, px, py, tInit, lo, hi);
        const d2 = distSqAt(b, px, py, candidate);
        if (d2 < bestDistSq) {
          bestDistSq = d2;
          bestT = candidate;
        }
      }
      prevD2 = currD2;
      currD2 = nextD2;
      nextD2 = i + 2 <= n ? distSqAt(b, px, py, (i + 2) * dt) : Infinity;
    }

    // Explicitly check endpoints t=0 and t=1
    const d0 = distSqAt(b, px, py, 0);
    if (d0 < bestDistSq) {
      bestDistSq = d0;
      bestT = 0;
    }
    const d1 = distSqAt(b, px, py, 1);
    if (d1 < bestDistSq) {
      bestT = 1;
    }

    return bestT;
  }

  /** Returns the squared Euclidean distance from `b` to `p`. */
  static distanceToPointSq(b: ReadonlyBezier2D, p: ReadonlyVec2, samples = 32): number {
    const t = Bezier2D.closestPointToPointParameter(b, p, samples);
    return distSqAt(b, p.x, p.y, t);
  }

  /** Returns the Euclidean distance from `b` to `p`. */
  static distanceToPoint(b: ReadonlyBezier2D, p: ReadonlyVec2, samples = 32): number {
    return Math.sqrt(Bezier2D.distanceToPointSq(b, p, samples));
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyBezier2D, b: ReadonlyBezier2D): boolean {
    return (
      a.p0.x === b.p0.x &&
      a.p0.y === b.p0.y &&
      a.p1.x === b.p1.x &&
      a.p1.y === b.p1.y &&
      a.p2.x === b.p2.x &&
      a.p2.y === b.p2.y &&
      a.p3.x === b.p3.x &&
      a.p3.y === b.p3.y
    );
  }

  /** Returns `true` if all four control points of `a` and `b` are within `epsilon`. */
  static approxEquals(
    a: ReadonlyBezier2D,
    b: ReadonlyBezier2D,
    epsilon = Bezier2D.EPSILON,
  ): boolean {
    return (
      Math.abs(a.p0.x - b.p0.x) <= epsilon &&
      Math.abs(a.p0.y - b.p0.y) <= epsilon &&
      Math.abs(a.p1.x - b.p1.x) <= epsilon &&
      Math.abs(a.p1.y - b.p1.y) <= epsilon &&
      Math.abs(a.p2.x - b.p2.x) <= epsilon &&
      Math.abs(a.p2.y - b.p2.y) <= epsilon &&
      Math.abs(a.p3.x - b.p3.x) <= epsilon &&
      Math.abs(a.p3.y - b.p3.y) <= epsilon
    );
  }
}
