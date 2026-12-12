import { maxSingularValue2x2 } from "../../core/_internal.js";
import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import { AABB2D } from "./AABB2D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D circle-like object with `center` and `radius`. */
export interface CircleLike {
  center: Vec2Like;
  radius: number;
}

/** A read-only 2D circle-like object with `center` and `radius`. */
export interface ReadonlyCircle {
  readonly center: ReadonlyVec2;
  readonly radius: number;
}

const TWO_PI = Math.PI * 2;

/**
 * 2D circle defined by a `center` point and `radius`.
 *
 * A negative `radius` represents an empty bounding circle (see `makeEmpty()` / `isEmpty()`),
 * allowing incremental accumulation with `expandByPoint()` and `union()`.
 */
export class Circle implements CircleLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 3;

  /** Frozen zero-radius circle at the origin (`center = (0, 0)`, `radius = 0`). */
  static readonly ZERO: ReadonlyCircle = /* @__PURE__ */ (() => {
    const c = new Circle(undefined, 0);
    Object.freeze(c.center);
    return Object.freeze(c);
  })();

  /** Frozen unit circle at the origin (`center = (0, 0)`, `radius = 1`). */
  static readonly UNIT: ReadonlyCircle = /* @__PURE__ */ (() => {
    const c = new Circle(undefined, 1);
    Object.freeze(c.center);
    return Object.freeze(c);
  })();

  //////// Properties

  readonly center: Vec2;
  radius: number;

  //////// Constructor

  /**
   * Creates a new 2D circle.
   * Defaults to `center = (0, 0)` and `radius = 0`.
   */
  constructor(center?: ReadonlyVec2, radius = 0) {
    this.center = center ? new Vec2(center.x, center.y) : new Vec2(0, 0);
    this.radius = radius;
  }

  //////// Public methods

  /** Sets `center` and `radius`. */
  set(center: ReadonlyVec2, radius: number): this {
    this.center.set(center.x, center.y);
    this.radius = radius;
    return this;
  }

  /** Sets the center components. */
  setCenter(x: number, y: number): this {
    this.center.set(x, y);
    return this;
  }

  /** Copies center from `v`. */
  setCenterVec(v: ReadonlyVec2): this {
    this.center.copy(v);
    return this;
  }

  /** Sets the radius. */
  setRadius(radius: number): this {
    this.radius = radius;
    return this;
  }

  /** Resets this circle to `center = (0, 0)` and `radius = 0`. */
  zero(): this {
    this.center.set(0, 0);
    this.radius = 0;
    return this;
  }

  /** Resets this circle to the empty state (`center = (0, 0)`, `radius = -1`). */
  makeEmpty(): this {
    this.center.set(0, 0);
    this.radius = -1;
    return this;
  }

  /** Copies `center` and `radius` from `c`. */
  copy(c: ReadonlyCircle): this {
    this.center.set(c.center.x, c.center.y);
    this.radius = c.radius;
    return this;
  }

  /** Returns a new `Circle` with the same `center` and `radius`. */
  clone(): Circle {
    return new Circle(this.center, this.radius);
  }

  /** Reads `[cx, cy, radius]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.center.set(array[offset], array[offset + 1]);
    this.radius = array[offset + 2];
    return this;
  }

  /** Writes `[cx, cy, radius]` into an interleaved array/TypedArray starting at `offset`, or returns a new `[cx, cy, radius]` tuple. */
  toArray(): [number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.center.x, this.center.y, this.radius];
    }
    out[offset] = this.center.x;
    out[offset + 1] = this.center.y;
    out[offset + 2] = this.radius;
    return out;
  }

  /** Reads `(center.x, center.y, radius)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
  ): this {
    this.center.set(xs[index], ys[index]);
    this.radius = radii[index];
    return this;
  }

  /** Writes `(center.x, center.y, radius)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    xs: MutableArrayLike<number>,
    ys: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    index: number,
  ): this {
    xs[index] = this.center.x;
    ys[index] = this.center.y;
    radii[index] = this.radius;
    return this;
  }

  //////// Metrics

  /** Returns the diameter of this circle (`0` if empty). */
  diameter(): number {
    return this.radius < 0 ? 0 : this.radius * 2;
  }

  /** Returns the circumference of this circle (`0` if empty). */
  circumference(): number {
    return this.radius < 0 ? 0 : TWO_PI * this.radius;
  }

  /** Returns the area of this circle (`0` if empty). */
  area(): number {
    return this.radius < 0 ? 0 : Math.PI * this.radius * this.radius;
  }

  //////// Transformations & bounding operations (in-place)

  /** Translates `center` by `offset`. No-op if this circle is empty. */
  translate(offset: ReadonlyVec2): this {
    if (this.radius < 0) {
      return this;
    }
    this.center.x += offset.x;
    this.center.y += offset.y;
    return this;
  }

  /** Scales `radius` around `center` by `Math.abs(factor)`. No-op if this circle is empty. */
  scale(factor: number): this {
    if (this.radius < 0) {
      return this;
    }
    this.radius *= Math.abs(factor);
    return this;
  }

  /**
   * Expands (or shrinks) `radius` by `delta`, clamping to `0` when shrinking.
   * No-op if this circle is empty.
   */
  expandByScalar(delta: number): this {
    if (this.radius < 0) {
      return this;
    }
    this.radius = Math.max(0, this.radius + delta);
    return this;
  }

  /**
   * Expands this circle minimally to include `point`.
   * If this circle is empty, initializes it at `point` with `radius = 0`.
   */
  expandByPoint(point: ReadonlyVec2): this {
    if (this.radius < 0) {
      this.center.set(point.x, point.y);
      this.radius = 0;
      return this;
    }
    const dx = point.x - this.center.x;
    const dy = point.y - this.center.y;
    const distSq = dx * dx + dy * dy;
    if (distSq > this.radius * this.radius) {
      const dist = Math.sqrt(distSq);
      const halfDelta = (dist - this.radius) * 0.5;
      this.radius += halfDelta;
      const factor = halfDelta / dist;
      this.center.x += dx * factor;
      this.center.y += dy * factor;
    }
    return this;
  }

  /**
   * Expands this circle to the minimal circle enclosing both this circle and `c`.
   * Handles empty circles cleanly.
   */
  union(c: ReadonlyCircle): this {
    if (c.radius < 0) {
      return this;
    }
    if (this.radius < 0) {
      return this.copy(c);
    }

    const dx = c.center.x - this.center.x;
    const dy = c.center.y - this.center.y;
    const distSq = dx * dx + dy * dy;

    if (distSq === 0) {
      if (c.radius > this.radius) {
        this.radius = c.radius;
      }
      return this;
    }

    const dist = Math.sqrt(distSq);
    if (dist + c.radius <= this.radius) {
      return this;
    }
    if (dist + this.radius <= c.radius) {
      return this.copy(c);
    }

    const newRadius = (dist + this.radius + c.radius) * 0.5;
    const factor = (newRadius - this.radius) / dist;
    this.center.x += dx * factor;
    this.center.y += dy * factor;
    this.radius = newRadius;
    return this;
  }

  /** Sets this circle from two endpoints of a diameter. */
  fromDiameter(a: ReadonlyVec2, b: ReadonlyVec2): this {
    this.center.set((a.x + b.x) * 0.5, (a.y + b.y) * 0.5);
    this.radius = Math.hypot(b.x - a.x, b.y - a.y) * 0.5;
    return this;
  }

  /**
   * Fits a bounding circle around `points` using the AABB midpoint as center.
   * Sets this circle to empty if `points` is empty.
   */
  fromPoints(points: ArrayLike<ReadonlyVec2>): this {
    const len = points.length;
    if (len === 0) {
      return this.makeEmpty();
    }
    if (len === 1) {
      this.center.set(points[0].x, points[0].y);
      this.radius = 0;
      return this;
    }

    let minX = points[0].x;
    let maxX = minX;
    let minY = points[0].y;
    let maxY = minY;

    for (let i = 1; i < len; i++) {
      const p = points[i];
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    }

    const cx = (minX + maxX) * 0.5;
    const cy = (minY + maxY) * 0.5;
    let maxDistSq = 0;

    for (let i = 0; i < len; i++) {
      const dx = points[i].x - cx;
      const dy = points[i].y - cy;
      const distSq = dx * dx + dy * dy;
      if (distSq > maxDistSq) {
        maxDistSq = distSq;
      }
    }

    this.center.set(cx, cy);
    this.radius = Math.sqrt(maxDistSq);
    return this;
  }

  /**
   * Transforms this circle by a 2D TRS transform `t`.
   * Transforms `center` as a point and scales `radius` by `max(|scale.x|, |scale.y|)`
   * to remain a valid bounding circle under non-uniform scale. No-op if empty.
   */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    if (this.radius < 0) {
      return this;
    }
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const sx = this.center.x * t.scale.x;
    const sy = this.center.y * t.scale.y;
    this.center.x = sx * c - sy * s + t.position.x;
    this.center.y = sx * s + sy * c + t.position.y;
    this.radius *= Math.max(Math.abs(t.scale.x), Math.abs(t.scale.y));
    return this;
  }

  /**
   * Transforms this circle by a 2D affine 3x3 column-major matrix `m`.
   * Transforms `center` as a 2D point and scales `radius` by the largest singular value
   * `sigma_max` of the upper-left 2x2 linear part (guaranteed enclosing even under shear).
   * No-op if empty.
   */
  transformByMat3(m: ReadonlyMat3): this {
    if (this.radius < 0) {
      return this;
    }
    const x = this.center.x;
    const y = this.center.y;
    this.center.x = m.m00 * x + m.m01 * y + m.m02;
    this.center.y = m.m10 * x + m.m11 * y + m.m12;
    this.radius *= maxSingularValue2x2(m.m00, m.m01, m.m10, m.m11);
    return this;
  }

  /** Linearly interpolates `center` and `radius` toward `c` by factor `t`. */
  lerp(c: ReadonlyCircle, t: number): this {
    this.center.x += (c.center.x - this.center.x) * t;
    this.center.y += (c.center.y - this.center.y) * t;
    this.radius += (c.radius - this.radius) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the signed Euclidean distance from this circle's boundary to `p`:
   * negative inside, `0` on the boundary, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec2): number {
    if (this.radius < 0) {
      return Infinity;
    }
    return Math.hypot(p.x - this.center.x, p.y - this.center.y) - this.radius;
  }

  /**
   * Returns the Euclidean distance from this circle's disk to `p` (`0` if inside or on the boundary,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec2): number {
    if (this.radius < 0) {
      return Infinity;
    }
    return Math.max(0, Math.hypot(p.x - this.center.x, p.y - this.center.y) - this.radius);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return Circle.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this circle's disk into `out`.
   * If `p` is inside or on the boundary, copies `p`; otherwise projects `p` onto the perimeter.
   * If this circle is empty, writes `center` into `out`.
   */
  clampPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (this.radius < 0) {
      return out.set(this.center.x, this.center.y);
    }
    const dx = p.x - this.center.x;
    const dy = p.y - this.center.y;
    const distSq = dx * dx + dy * dy;
    if (distSq <= this.radius * this.radius) {
      return out.set(p.x, p.y);
    }
    const factor = this.radius / Math.sqrt(distSq);
    return out.set(this.center.x + dx * factor, this.center.y + dy * factor);
  }

  /**
   * Returns the point on this circle's perimeter at `radians` (counter-clockwise from `+X`) into `out`.
   * If empty, returns `center`.
   */
  pointAtAngle(radians: number, out = new Vec2()): Vec2 {
    const r = this.radius < 0 ? 0 : this.radius;
    return out.set(this.center.x + Math.cos(radians) * r, this.center.y + Math.sin(radians) * r);
  }

  /** Writes the farthest point on this circle in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Circle.getSupport(this, direction, out);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of this circle into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return Circle.getBounds(this, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this circle is empty (`radius < 0`). */
  isEmpty(): boolean {
    return this.radius < 0;
  }

  /** Returns `true` if this circle strictly equals `c`. */
  equals(c: ReadonlyCircle): boolean {
    return this.center.x === c.center.x && this.center.y === c.center.y && this.radius === c.radius;
  }

  /** Returns `true` if `center` and `radius` are within `epsilon` of `c`. */
  approxEquals(c: ReadonlyCircle, epsilon = Circle.EPSILON): boolean {
    return (
      Math.abs(this.center.x - c.center.x) <= epsilon &&
      Math.abs(this.center.y - c.center.y) <= epsilon &&
      Math.abs(this.radius - c.radius) <= epsilon
    );
  }

  /** Returns `true` if `center` components and `radius` are finite numbers. */
  isFinite(): boolean {
    return this.center.isFinite() && Number.isFinite(this.radius);
  }

  toString(): string {
    return `Circle(center=(${this.center.x}, ${this.center.y}), radius=${this.radius})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `c` into `out`. */
  static from(c: ReadonlyCircle, out = new Circle()): Circle {
    return out.copy(c);
  }

  /** Creates a circle from center `(x, y)` and `radius` into `out`. */
  static fromCenterRadius(x: number, y: number, radius: number, out = new Circle()): Circle {
    out.center.set(x, y);
    out.radius = radius;
    return out;
  }

  /** Creates a circle from two endpoints of a diameter into `out`. */
  static fromDiameter(a: ReadonlyVec2, b: ReadonlyVec2, out = new Circle()): Circle {
    return out.fromDiameter(a, b);
  }

  /** Fits a bounding circle around `points` into `out`. */
  static fromPoints(points: ArrayLike<ReadonlyVec2>, out = new Circle()): Circle {
    return out.fromPoints(points);
  }

  /** Reads `[cx, cy, radius]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Circle()): Circle {
    return out.fromArray(array, offset);
  }

  /** Writes `[cx, cy, radius]` of `c` into an interleaved array/TypedArray starting at `offset`, or returns a new `[cx, cy, radius]` tuple. */
  static toArray(c: ReadonlyCircle): [number, number, number];
  static toArray<T extends MutableArrayLike<number>>(c: ReadonlyCircle, out: T, offset?: number): T;
  static toArray(
    c: ReadonlyCircle,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [c.center.x, c.center.y, c.radius];
    }
    out[offset] = c.center.x;
    out[offset + 1] = c.center.y;
    out[offset + 2] = c.radius;
    return out;
  }

  /** Reads `(center.x, center.y, radius)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
    out = new Circle(),
  ): Circle {
    return out.fromSoA(xs, ys, radii, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `c` by `offset` into `out`. */
  static translate(c: ReadonlyCircle, offset: ReadonlyVec2, out = new Circle()): Circle {
    return out.copy(c).translate(offset);
  }

  /** Scales `c`'s radius by `Math.abs(factor)` into `out`. */
  static scale(c: ReadonlyCircle, factor: number, out = new Circle()): Circle {
    return out.copy(c).scale(factor);
  }

  /** Expands `c`'s radius by `delta` (clamped to `0` when non-empty) into `out`. */
  static expandByScalar(c: ReadonlyCircle, delta: number, out = new Circle()): Circle {
    return out.copy(c).expandByScalar(delta);
  }

  /** Expands `c` minimally to include `point` into `out`. */
  static expandByPoint(c: ReadonlyCircle, point: ReadonlyVec2, out = new Circle()): Circle {
    return out.copy(c).expandByPoint(point);
  }

  /** Writes the minimal circle enclosing both `a` and `b` into `out`. */
  static union(a: ReadonlyCircle, b: ReadonlyCircle, out = new Circle()): Circle {
    if (out === b) {
      return out.union(a);
    }
    return out.copy(a).union(b);
  }

  /** Transforms `c` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    c: ReadonlyCircle,
    t: ReadonlyTransform2D,
    out = new Circle(),
  ): Circle {
    return out.copy(c).transformByTransform2D(t);
  }

  /** Transforms `c` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(c: ReadonlyCircle, m: ReadonlyMat3, out = new Circle()): Circle {
    return out.copy(c).transformByMat3(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyCircle, b: ReadonlyCircle, t: number, out = new Circle()): Circle {
    const ax = a.center.x;
    const ay = a.center.y;
    const ar = a.radius;
    out.center.x = ax + (b.center.x - ax) * t;
    out.center.y = ay + (b.center.y - ay) * t;
    out.radius = ar + (b.radius - ar) * t;
    return out;
  }

  /** Clamps `p` to `c`'s disk into `out`. */
  static clampPoint(c: ReadonlyCircle, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (c.radius < 0) {
      return out.set(c.center.x, c.center.y);
    }
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const distSq = dx * dx + dy * dy;
    if (distSq <= c.radius * c.radius) {
      return out.set(p.x, p.y);
    }
    const factor = c.radius / Math.sqrt(distSq);
    return out.set(c.center.x + dx * factor, c.center.y + dy * factor);
  }

  /** Returns the point on `c`'s perimeter at `radians` (CCW from `+X`) into `out`. */
  static pointAtAngle(c: ReadonlyCircle, radians: number, out = new Vec2()): Vec2 {
    const r = c.radius < 0 ? 0 : c.radius;
    return out.set(c.center.x + Math.cos(radians) * r, c.center.y + Math.sin(radians) * r);
  }

  /** Writes the farthest point on `c` in `direction` (convex support point) into `out`. */
  static getSupport(c: ReadonlyCircle, direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (c.radius < 0) {
      return out.set(0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const len = Math.hypot(dx, dy);
    if (len > 0) {
      const scale = c.radius / len;
      return out.set(c.center.x + dx * scale, c.center.y + dy * scale);
    }
    return out.set(c.center.x, c.center.y);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of `c` into `out`. */
  static getBounds(c: ReadonlyCircle, out = new AABB2D()): AABB2D {
    if (c.radius < 0) {
      return out.makeEmpty();
    }
    out.min.set(c.center.x - c.radius, c.center.y - c.radius);
    out.max.set(c.center.x + c.radius, c.center.y + c.radius);
    return out;
  }

  //////// Static scalar & query operations

  /** Returns the diameter of `c` (`0` if empty). */
  static diameter(c: ReadonlyCircle): number {
    return c.radius < 0 ? 0 : c.radius * 2;
  }

  /** Returns the circumference of `c` (`0` if empty). */
  static circumference(c: ReadonlyCircle): number {
    return c.radius < 0 ? 0 : TWO_PI * c.radius;
  }

  /** Returns the area of `c` (`0` if empty). */
  static area(c: ReadonlyCircle): number {
    return c.radius < 0 ? 0 : Math.PI * c.radius * c.radius;
  }

  /** Returns `true` if `c` is empty (`radius < 0`). */
  static isEmpty(c: ReadonlyCircle): boolean {
    return c.radius < 0;
  }

  /** Returns the signed Euclidean distance from `c`'s boundary to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(c: ReadonlyCircle, p: ReadonlyVec2): number {
    if (c.radius < 0) {
      return Infinity;
    }
    return Math.hypot(p.x - c.center.x, p.y - c.center.y) - c.radius;
  }

  /** Returns the Euclidean distance from `c`'s disk to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(c: ReadonlyCircle, p: ReadonlyVec2): number {
    if (c.radius < 0) {
      return Infinity;
    }
    return Math.max(0, Math.hypot(p.x - c.center.x, p.y - c.center.y) - c.radius);
  }

  /** Returns the squared Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(c: ReadonlyCircle, p: ReadonlyVec2): number {
    if (c.radius < 0) {
      return Infinity;
    }
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const distSq = dx * dx + dy * dy;
    if (distSq <= c.radius * c.radius) {
      return 0;
    }
    const d = Math.sqrt(distSq) - c.radius;
    return d * d;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyCircle, b: ReadonlyCircle): boolean {
    return a.center.x === b.center.x && a.center.y === b.center.y && a.radius === b.radius;
  }

  /** Returns `true` if `center` and `radius` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyCircle, b: ReadonlyCircle, epsilon = Circle.EPSILON): boolean {
    return (
      Math.abs(a.center.x - b.center.x) <= epsilon &&
      Math.abs(a.center.y - b.center.y) <= epsilon &&
      Math.abs(a.radius - b.radius) <= epsilon
    );
  }
}
