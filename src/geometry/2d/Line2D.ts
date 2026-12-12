import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import type { ReadonlySegment2D } from "./Segment2D.js";
import { Segment2D } from "./Segment2D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D infinite line-like object with `origin` and `direction`. */
export interface Line2DLike {
  origin: Vec2Like;
  direction: Vec2Like;
}

/** A read-only 2D infinite line-like object with `origin` and `direction`. */
export interface ReadonlyLine2D {
  readonly origin: ReadonlyVec2;
  readonly direction: ReadonlyVec2;
}

/**
 * 2D infinite line defined by an `origin` point and a `direction` vector (`origin + direction * t`, `t ∈ (-∞, +∞)`).
 *
 * Most distance and intersection queries work for any non-zero `direction`, though a unit-length
 * `direction` (see `normalize()`) makes parameter `t` equal to signed arc length along the line.
 */
export class Line2D implements Line2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 4;

  /** Frozen infinite line through the origin along `+X` (`origin = (0, 0)`, `direction = (1, 0)`). */
  static readonly UNIT_X: ReadonlyLine2D = /* @__PURE__ */ (() => {
    const l = new Line2D({ x: 0, y: 0 }, { x: 1, y: 0 });
    Object.freeze(l.origin);
    Object.freeze(l.direction);
    return Object.freeze(l);
  })();

  /** Frozen infinite line through the origin along `+Y` (`origin = (0, 0)`, `direction = (0, 1)`). */
  static readonly UNIT_Y: ReadonlyLine2D = /* @__PURE__ */ (() => {
    const l = new Line2D({ x: 0, y: 0 }, { x: 0, y: 1 });
    Object.freeze(l.origin);
    Object.freeze(l.direction);
    return Object.freeze(l);
  })();

  //////// Properties

  readonly origin: Vec2;
  readonly direction: Vec2;

  //////// Constructor

  /**
   * Creates a new 2D infinite line.
   * Defaults to `origin = (0, 0)` and `direction = (1, 0)`.
   */
  constructor(origin?: ReadonlyVec2, direction?: ReadonlyVec2) {
    this.origin = origin ? new Vec2(origin.x, origin.y) : new Vec2(0, 0);
    this.direction = direction ? new Vec2(direction.x, direction.y) : new Vec2(1, 0);
  }

  //////// Public methods

  /** Sets `origin` and `direction`. */
  set(origin: ReadonlyVec2, direction: ReadonlyVec2): this {
    this.origin.set(origin.x, origin.y);
    this.direction.set(direction.x, direction.y);
    return this;
  }

  /** Sets `origin` components. */
  setOrigin(x: number, y: number): this {
    this.origin.set(x, y);
    return this;
  }

  /** Copies `origin` from `v`. */
  setOriginVec(v: ReadonlyVec2): this {
    this.origin.copy(v);
    return this;
  }

  /** Sets `direction` components. */
  setDirection(x: number, y: number): this {
    this.direction.set(x, y);
    return this;
  }

  /** Copies `direction` from `v`. */
  setDirectionVec(v: ReadonlyVec2): this {
    this.direction.copy(v);
    return this;
  }

  /** Sets `origin` to `a` and computes a unit `direction` pointing from `a` toward `b`. */
  fromPoints(a: ReadonlyVec2, b: ReadonlyVec2): this {
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    this.origin.set(a.x, a.y);
    const len = Math.hypot(dx, dy);
    if (len > 0) {
      this.direction.set(dx / len, dy / len);
    } else {
      this.direction.set(0, 0);
    }
    return this;
  }

  /** Sets this infinite line from a finite `Segment2D` (`origin = segment.start`, unit `direction` along the segment). */
  fromSegment(segment: ReadonlySegment2D): this {
    this.origin.set(segment.start.x, segment.start.y);
    Segment2D.getDirection(segment, this.direction);
    return this;
  }

  /** Extracts a finite `Segment2D` from `at(t0)` to `at(t1)` into `out`. */
  toSegment(t0 = 0, t1 = 1, out = new Segment2D()): Segment2D {
    out.start.set(this.origin.x + this.direction.x * t0, this.origin.y + this.direction.y * t0);
    out.end.set(this.origin.x + this.direction.x * t1, this.origin.y + this.direction.y * t1);
    return out;
  }

  /** Copies `origin` and `direction` from `l`. */
  copy(l: ReadonlyLine2D): this {
    this.origin.set(l.origin.x, l.origin.y);
    this.direction.set(l.direction.x, l.direction.y);
    return this;
  }

  /** Returns a new `Line2D` with the same `origin` and `direction`. */
  clone(): Line2D {
    return new Line2D(this.origin, this.direction);
  }

  /** Reads `[ox, oy, dx, dy]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.origin.set(array[offset], array[offset + 1]);
    this.direction.set(array[offset + 2], array[offset + 3]);
    return this;
  }

  /** Writes `[ox, oy, dx, dy]` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  toArray(): [number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.origin.x, this.origin.y, this.direction.x, this.direction.y];
    }
    out[offset] = this.origin.x;
    out[offset + 1] = this.origin.y;
    out[offset + 2] = this.direction.x;
    out[offset + 3] = this.direction.y;
    return out;
  }

  /** Reads `(origin.x, origin.y, direction.x, direction.y)` from separate SoA buffers at `index`. */
  fromSoA(
    originXs: ArrayLike<number>,
    originYs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    index: number,
  ): this {
    this.origin.set(originXs[index], originYs[index]);
    this.direction.set(dirXs[index], dirYs[index]);
    return this;
  }

  /** Writes `(origin.x, origin.y, direction.x, direction.y)` into separate SoA buffers at `index`. */
  toSoA(
    originXs: MutableArrayLike<number>,
    originYs: MutableArrayLike<number>,
    dirXs: MutableArrayLike<number>,
    dirYs: MutableArrayLike<number>,
    index: number,
  ): this {
    originXs[index] = this.origin.x;
    originYs[index] = this.origin.y;
    dirXs[index] = this.direction.x;
    dirYs[index] = this.direction.y;
    return this;
  }

  //////// Derived geometry

  /** Writes the unit left-hand normal `(-dy, dx) / length` into `out` (`(0, 0)` if zero-length). */
  getNormal(out = new Vec2()): Vec2 {
    const len = Math.hypot(this.direction.x, this.direction.y);
    if (len === 0) {
      return out.set(0, 0);
    }
    return out.set(-this.direction.y / len, this.direction.x / len);
  }

  //////// Transformations (in-place)

  /** Normalizes `direction` to unit length (no-op if zero-length). */
  normalize(): this {
    const len = Math.hypot(this.direction.x, this.direction.y);
    if (len > 0) {
      this.direction.x /= len;
      this.direction.y /= len;
    }
    return this;
  }

  /** Negates `direction`. */
  flip(): this {
    this.direction.x = 0 - this.direction.x;
    this.direction.y = 0 - this.direction.y;
    return this;
  }

  /** Advances `origin` along `direction` by `t`. */
  recast(t: number): this {
    this.origin.x += this.direction.x * t;
    this.origin.y += this.direction.y * t;
    return this;
  }

  /** Translates `origin` by `offset`. */
  translate(offset: ReadonlyVec2): this {
    this.origin.x += offset.x;
    this.origin.y += offset.y;
    return this;
  }

  /**
   * Transforms this line by a 2D TRS transform `t`.
   * Transforms `origin` as a point and `direction` as a direction vector (re-normalized).
   */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);

    const ox = this.origin.x * t.scale.x;
    const oy = this.origin.y * t.scale.y;
    this.origin.x = ox * c - oy * s + t.position.x;
    this.origin.y = ox * s + oy * c + t.position.y;

    const dx = this.direction.x * t.scale.x;
    const dy = this.direction.y * t.scale.y;
    this.direction.x = dx * c - dy * s;
    this.direction.y = dx * s + dy * c;
    return this.normalize();
  }

  /**
   * Transforms this line by a 2D affine 3x3 column-major matrix `m`.
   * Transforms `origin` as a point and `direction` by the linear 2x2 part (re-normalized).
   */
  transformByMat3(m: ReadonlyMat3): this {
    const ox = this.origin.x;
    const oy = this.origin.y;
    this.origin.x = m.m00 * ox + m.m01 * oy + m.m02;
    this.origin.y = m.m10 * ox + m.m11 * oy + m.m12;

    const dx = this.direction.x;
    const dy = this.direction.y;
    this.direction.x = m.m00 * dx + m.m01 * dy;
    this.direction.y = m.m10 * dx + m.m11 * dy;
    return this.normalize();
  }

  //////// Spatial queries

  /** Evaluates the point `origin + direction * t` into `out`. */
  at(t: number, out = new Vec2()): Vec2 {
    return out.set(this.origin.x + this.direction.x * t, this.origin.y + this.direction.y * t);
  }

  /**
   * Returns the parameter `t` of the closest point on this infinite line to `p`.
   * Returns `0` if `direction` is zero-length.
   */
  closestPointToPointParameter(p: ReadonlyVec2): number {
    return Line2D.closestPointToPointParameter(this, p);
  }

  /**
   * Writes the closest point on this infinite line to `p` into `out`.
   * Works for any non-zero `direction` (need not be unit-length).
   */
  closestPointToPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Line2D.closestPointToPoint(this, p, out);
  }

  /** Returns the squared Euclidean distance from this infinite line to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return Line2D.distanceToPointSq(this, p);
  }

  /** Returns the Euclidean distance from this infinite line to `p`. */
  distanceToPoint(p: ReadonlyVec2): number {
    return Math.sqrt(Line2D.distanceToPointSq(this, p));
  }

  /**
   * Returns the signed perpendicular distance from this infinite line to `p`,
   * positive on the left-hand normal side `(-dy, dx)` and negative on the right.
   * Returns the Euclidean distance to `origin` if `direction` is zero-length.
   */
  signedDistanceToPoint(p: ReadonlyVec2): number {
    return Line2D.signedDistanceToPoint(this, p);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this line strictly equals `l`. */
  equals(l: ReadonlyLine2D): boolean {
    return (
      this.origin.x === l.origin.x &&
      this.origin.y === l.origin.y &&
      this.direction.x === l.direction.x &&
      this.direction.y === l.direction.y
    );
  }

  /** Returns `true` if `origin` and `direction` are within `epsilon` of `l`. */
  approxEquals(l: ReadonlyLine2D, epsilon = Line2D.EPSILON): boolean {
    return (
      Math.abs(this.origin.x - l.origin.x) <= epsilon &&
      Math.abs(this.origin.y - l.origin.y) <= epsilon &&
      Math.abs(this.direction.x - l.direction.x) <= epsilon &&
      Math.abs(this.direction.y - l.direction.y) <= epsilon
    );
  }

  /** Returns `true` if all `origin` and `direction` components are finite numbers. */
  isFinite(): boolean {
    return this.origin.isFinite() && this.direction.isFinite();
  }

  toString(): string {
    return `Line2D(origin=(${this.origin.x}, ${this.origin.y}), direction=(${this.direction.x}, ${this.direction.y}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `l` into `out`. */
  static from(l: ReadonlyLine2D, out = new Line2D()): Line2D {
    return out.copy(l);
  }

  /** Creates a line passing through `a` and `b` (`origin = a`, unit `direction` toward `b`) into `out`. */
  static fromPoints(a: ReadonlyVec2, b: ReadonlyVec2, out = new Line2D()): Line2D {
    return out.fromPoints(a, b);
  }

  /** Creates an infinite line from a finite `Segment2D` into `out`. */
  static fromSegment(segment: ReadonlySegment2D, out = new Line2D()): Line2D {
    return out.fromSegment(segment);
  }

  /** Extracts a finite `Segment2D` from `l` between parameters `t0` and `t1` into `out`. */
  static toSegment(l: ReadonlyLine2D, t0 = 0, t1 = 1, out = new Segment2D()): Segment2D {
    out.start.set(l.origin.x + l.direction.x * t0, l.origin.y + l.direction.y * t0);
    out.end.set(l.origin.x + l.direction.x * t1, l.origin.y + l.direction.y * t1);
    return out;
  }

  /** Reads `[ox, oy, dx, dy]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Line2D()): Line2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[ox, oy, dx, dy]` of `l` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  static toArray(l: ReadonlyLine2D): [number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(l: ReadonlyLine2D, out: T, offset?: number): T;
  static toArray(
    l: ReadonlyLine2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [l.origin.x, l.origin.y, l.direction.x, l.direction.y];
    }
    out[offset] = l.origin.x;
    out[offset + 1] = l.origin.y;
    out[offset + 2] = l.direction.x;
    out[offset + 3] = l.direction.y;
    return out;
  }

  /** Reads `(origin.x, origin.y, direction.x, direction.y)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    originXs: ArrayLike<number>,
    originYs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    index: number,
    out = new Line2D(),
  ): Line2D {
    return out.fromSoA(originXs, originYs, dirXs, dirYs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Normalizes `l`'s direction into `out`. */
  static normalize(l: ReadonlyLine2D, out = new Line2D()): Line2D {
    return out.copy(l).normalize();
  }

  /** Negates `l`'s direction into `out`. */
  static flip(l: ReadonlyLine2D, out = new Line2D()): Line2D {
    return out.copy(l).flip();
  }

  /** Advances `l`'s origin along its direction by `t` into `out`. */
  static recast(l: ReadonlyLine2D, t: number, out = new Line2D()): Line2D {
    return out.copy(l).recast(t);
  }

  /** Translates `l` by `offset` into `out`. */
  static translate(l: ReadonlyLine2D, offset: ReadonlyVec2, out = new Line2D()): Line2D {
    return out.copy(l).translate(offset);
  }

  /** Transforms `l` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    l: ReadonlyLine2D,
    t: ReadonlyTransform2D,
    out = new Line2D(),
  ): Line2D {
    return out.copy(l).transformByTransform2D(t);
  }

  /** Transforms `l` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(l: ReadonlyLine2D, m: ReadonlyMat3, out = new Line2D()): Line2D {
    return out.copy(l).transformByMat3(m);
  }

  /** Writes the unit left-hand normal of `l` into `out` (`(0, 0)` if zero-length). */
  static getNormal(l: ReadonlyLine2D, out = new Vec2()): Vec2 {
    const len = Math.hypot(l.direction.x, l.direction.y);
    if (len === 0) {
      return out.set(0, 0);
    }
    return out.set(-l.direction.y / len, l.direction.x / len);
  }

  /** Evaluates `l.origin + l.direction * t` into `out`. */
  static at(l: ReadonlyLine2D, t: number, out = new Vec2()): Vec2 {
    return out.set(l.origin.x + l.direction.x * t, l.origin.y + l.direction.y * t);
  }

  /** Writes the closest point on infinite line `l` to `p` into `out`. */
  static closestPointToPoint(l: ReadonlyLine2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    const t = Line2D.closestPointToPointParameter(l, p);
    return out.set(l.origin.x + l.direction.x * t, l.origin.y + l.direction.y * t);
  }

  //////// Static scalar & query operations

  /** Returns the parameter `t` of the closest point on infinite line `l` to `p`. */
  static closestPointToPointParameter(l: ReadonlyLine2D, p: ReadonlyVec2): number {
    const dx = l.direction.x;
    const dy = l.direction.y;
    const lenSq = dx * dx + dy * dy;
    if (lenSq === 0) {
      return 0;
    }
    return ((p.x - l.origin.x) * dx + (p.y - l.origin.y) * dy) / lenSq;
  }

  /** Returns the squared Euclidean distance from infinite line `l` to `p`. */
  static distanceToPointSq(l: ReadonlyLine2D, p: ReadonlyVec2): number {
    const t = Line2D.closestPointToPointParameter(l, p);
    const cx = l.origin.x + l.direction.x * t;
    const cy = l.origin.y + l.direction.y * t;
    const dx = p.x - cx;
    const dy = p.y - cy;
    return dx * dx + dy * dy;
  }

  /** Returns the Euclidean distance from infinite line `l` to `p`. */
  static distanceToPoint(l: ReadonlyLine2D, p: ReadonlyVec2): number {
    return Math.sqrt(Line2D.distanceToPointSq(l, p));
  }

  /**
   * Returns the signed perpendicular distance from infinite line `l` to `p`,
   * positive on the left-hand normal side `(-dy, dx)` and negative on the right.
   */
  static signedDistanceToPoint(l: ReadonlyLine2D, p: ReadonlyVec2): number {
    const dx = l.direction.x;
    const dy = l.direction.y;
    const len = Math.hypot(dx, dy);
    const px = p.x - l.origin.x;
    const py = p.y - l.origin.y;
    if (len === 0) {
      return Math.hypot(px, py);
    }
    return (dx * py - dy * px) / len;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyLine2D, b: ReadonlyLine2D): boolean {
    return (
      a.origin.x === b.origin.x &&
      a.origin.y === b.origin.y &&
      a.direction.x === b.direction.x &&
      a.direction.y === b.direction.y
    );
  }

  /** Returns `true` if `origin` and `direction` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyLine2D, b: ReadonlyLine2D, epsilon = Line2D.EPSILON): boolean {
    return (
      Math.abs(a.origin.x - b.origin.x) <= epsilon &&
      Math.abs(a.origin.y - b.origin.y) <= epsilon &&
      Math.abs(a.direction.x - b.direction.x) <= epsilon &&
      Math.abs(a.direction.y - b.direction.y) <= epsilon
    );
  }
}
