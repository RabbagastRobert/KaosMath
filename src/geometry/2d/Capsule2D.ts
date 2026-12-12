import { maxSingularValue2x2 } from "../../core/_internal.js";
import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import { AABB2D } from "./AABB2D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D capsule-like object defined by segment endpoints `start`, `end`, and `radius`. */
export interface Capsule2DLike {
  start: Vec2Like;
  end: Vec2Like;
  radius: number;
}

/** A read-only 2D capsule-like object defined by segment endpoints `start`, `end`, and `radius`. */
export interface ReadonlyCapsule2D {
  readonly start: ReadonlyVec2;
  readonly end: ReadonlyVec2;
  readonly radius: number;
}

const TWO_PI = Math.PI * 2;

function closestOnSegment2D(
  sx: number,
  sy: number,
  ex: number,
  ey: number,
  px: number,
  py: number,
  out: Vec2,
): Vec2 {
  const dx = ex - sx;
  const dy = ey - sy;
  const lenSq = dx * dx + dy * dy;
  if (lenSq === 0) {
    return out.set(sx, sy);
  }
  const t = Math.max(0, Math.min(1, ((px - sx) * dx + (py - sy) * dy) / lenSq));
  return out.set(sx + dx * t, sy + dy * t);
}

/**
 * 2D capsule (stadium / swept circle) defined by a line segment (`start`, `end`) and `radius`.
 *
 * A negative `radius` represents an empty capsule (see `makeEmpty()` / `isEmpty()`).
 */
export class Capsule2D implements Capsule2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 5;

  /** Frozen zero-size capsule at the origin (`start = (0, 0)`, `end = (0, 0)`, `radius = 0`). */
  static readonly ZERO: ReadonlyCapsule2D = /* @__PURE__ */ (() => {
    const c = new Capsule2D();
    Object.freeze(c.start);
    Object.freeze(c.end);
    return Object.freeze(c);
  })();

  /** Frozen unit vertical capsule centered at the origin (`start = (0, -0.5)`, `end = (0, 0.5)`, `radius = 1`). */
  static readonly UNIT: ReadonlyCapsule2D = /* @__PURE__ */ (() => {
    const c = new Capsule2D({ x: 0, y: -0.5 }, { x: 0, y: 0.5 }, 1);
    Object.freeze(c.start);
    Object.freeze(c.end);
    return Object.freeze(c);
  })();

  //////// Properties

  readonly start: Vec2;
  readonly end: Vec2;
  radius: number;

  //////// Constructor

  /**
   * Creates a new 2D capsule.
   * Defaults to `start = (0, 0)`, `end = (0, 0)`, and `radius = 0`.
   */
  constructor(start?: ReadonlyVec2, end?: ReadonlyVec2, radius = 0) {
    this.start = start ? new Vec2(start.x, start.y) : new Vec2(0, 0);
    this.end = end ? new Vec2(end.x, end.y) : new Vec2(0, 0);
    this.radius = radius;
  }

  //////// Public methods

  /** Sets `start`, `end`, and `radius`. */
  set(start: ReadonlyVec2, end: ReadonlyVec2, radius: number): this {
    this.start.set(start.x, start.y);
    this.end.set(end.x, end.y);
    this.radius = radius;
    return this;
  }

  /** Sets the `start` endpoint components. */
  setStart(x: number, y: number): this {
    this.start.set(x, y);
    return this;
  }

  /** Copies `start` from `v`. */
  setStartVec(v: ReadonlyVec2): this {
    this.start.copy(v);
    return this;
  }

  /** Sets the `end` endpoint components. */
  setEnd(x: number, y: number): this {
    this.end.set(x, y);
    return this;
  }

  /** Copies `end` from `v`. */
  setEndVec(v: ReadonlyVec2): this {
    this.end.copy(v);
    return this;
  }

  /** Sets the radius. */
  setRadius(radius: number): this {
    this.radius = radius;
    return this;
  }

  /** Resets this capsule to `start = (0, 0)`, `end = (0, 0)`, and `radius = 0`. */
  zero(): this {
    this.start.set(0, 0);
    this.end.set(0, 0);
    this.radius = 0;
    return this;
  }

  /** Resets this capsule to the empty state (`start = (0, 0)`, `end = (0, 0)`, `radius = -1`). */
  makeEmpty(): this {
    this.start.set(0, 0);
    this.end.set(0, 0);
    this.radius = -1;
    return this;
  }

  /** Copies `start`, `end`, and `radius` from `c`. */
  copy(c: ReadonlyCapsule2D): this {
    this.start.set(c.start.x, c.start.y);
    this.end.set(c.end.x, c.end.y);
    this.radius = c.radius;
    return this;
  }

  /** Returns a new `Capsule2D` with the same `start`, `end`, and `radius`. */
  clone(): Capsule2D {
    return new Capsule2D(this.start, this.end, this.radius);
  }

  /** Reads `[sx, sy, ex, ey, radius]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.start.set(array[offset], array[offset + 1]);
    this.end.set(array[offset + 2], array[offset + 3]);
    this.radius = array[offset + 4];
    return this;
  }

  /** Writes `[sx, sy, ex, ey, radius]` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  toArray(): [number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.start.x, this.start.y, this.end.x, this.end.y, this.radius];
    }
    out[offset] = this.start.x;
    out[offset + 1] = this.start.y;
    out[offset + 2] = this.end.x;
    out[offset + 3] = this.end.y;
    out[offset + 4] = this.radius;
    return out;
  }

  /** Reads `(start.x, start.y, end.x, end.y, radius)` from separate SoA buffers at `index`. */
  fromSoA(
    startXs: ArrayLike<number>,
    startYs: ArrayLike<number>,
    endXs: ArrayLike<number>,
    endYs: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
  ): this {
    this.start.set(startXs[index], startYs[index]);
    this.end.set(endXs[index], endYs[index]);
    this.radius = radii[index];
    return this;
  }

  /** Writes `(start.x, start.y, end.x, end.y, radius)` into separate SoA buffers at `index`. */
  toSoA(
    startXs: MutableArrayLike<number>,
    startYs: MutableArrayLike<number>,
    endXs: MutableArrayLike<number>,
    endYs: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    index: number,
  ): this {
    startXs[index] = this.start.x;
    startYs[index] = this.start.y;
    endXs[index] = this.end.x;
    endYs[index] = this.end.y;
    radii[index] = this.radius;
    return this;
  }

  //////// Construction helpers

  /**
   * Sets this capsule as a vertical (Y-aligned) capsule centered at `center` with total tip-to-tip
   * `height` and `radius`. If `height <= 2 * radius`, the inner segment collapses to `center`.
   */
  fromCenterHeight(center: ReadonlyVec2, height: number, radius: number): this {
    const halfSeg = Math.max(0, height * 0.5 - radius);
    this.start.set(center.x, center.y - halfSeg);
    this.end.set(center.x, center.y + halfSeg);
    this.radius = radius;
    return this;
  }

  /**
   * Sets this capsule centered at `center` along `axis` with inner `segmentLength` and `radius`.
   * If `axis` has zero length, both endpoints collapse to `center`.
   */
  fromCenterAxis(
    center: ReadonlyVec2,
    axis: ReadonlyVec2,
    segmentLength: number,
    radius: number,
  ): this {
    const len = Math.hypot(axis.x, axis.y);
    if (len === 0) {
      this.start.set(center.x, center.y);
      this.end.set(center.x, center.y);
    } else {
      const half = (segmentLength * 0.5) / len;
      const hx = axis.x * half;
      const hy = axis.y * half;
      this.start.set(center.x - hx, center.y - hy);
      this.end.set(center.x + hx, center.y + hy);
    }
    this.radius = radius;
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the squared length of the inner segment (`0` if empty). */
  segmentLengthSq(): number {
    if (this.radius < 0) {
      return 0;
    }
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    return dx * dx + dy * dy;
  }

  /** Returns the length of the inner segment (`0` if empty). */
  segmentLength(): number {
    return Math.sqrt(this.segmentLengthSq());
  }

  /** Returns the total tip-to-tip length (`segmentLength + 2 * radius`, or `0` if empty). */
  totalLength(): number {
    return this.radius < 0 ? 0 : this.segmentLength() + this.radius * 2;
  }

  /** Returns the diameter (`2 * radius`, or `0` if empty). */
  diameter(): number {
    return this.radius < 0 ? 0 : this.radius * 2;
  }

  /** Returns the perimeter (`2 * segmentLength + 2 * π * radius`, or `0` if empty). */
  perimeter(): number {
    return this.radius < 0 ? 0 : 2 * this.segmentLength() + TWO_PI * this.radius;
  }

  /** Returns the area (`2 * radius * segmentLength + π * radius^2`, or `0` if empty). */
  area(): number {
    if (this.radius < 0) {
      return 0;
    }
    return 2 * this.radius * this.segmentLength() + Math.PI * this.radius * this.radius;
  }

  /** Writes the midpoint of `start` and `end` into `out`. */
  getCenter(out = new Vec2()): Vec2 {
    return out.set((this.start.x + this.end.x) * 0.5, (this.start.y + this.end.y) * 0.5);
  }

  /** Writes the unit direction from `start` to `end` into `out` (`(0, 0)` if degenerate or empty). */
  getDirection(out = new Vec2()): Vec2 {
    if (this.radius < 0) {
      return out.set(0, 0);
    }
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const len = Math.hypot(dx, dy);
    if (len === 0) {
      return out.set(0, 0);
    }
    const inv = 1 / len;
    return out.set(dx * inv, dy * inv);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of this capsule into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return Capsule2D.getBounds(this, out);
  }

  //////// Transformations (in-place)

  /** Translates `start` and `end` by `offset`. No-op if empty. */
  translate(offset: ReadonlyVec2): this {
    if (this.radius < 0) {
      return this;
    }
    this.start.x += offset.x;
    this.start.y += offset.y;
    this.end.x += offset.x;
    this.end.y += offset.y;
    return this;
  }

  /** Scales this capsule uniformly around its center by `Math.abs(factor)`. No-op if empty. */
  scale(factor: number): this {
    if (this.radius < 0) {
      return this;
    }
    const f = Math.abs(factor);
    const cx = (this.start.x + this.end.x) * 0.5;
    const cy = (this.start.y + this.end.y) * 0.5;
    this.start.x = cx + (this.start.x - cx) * f;
    this.start.y = cy + (this.start.y - cy) * f;
    this.end.x = cx + (this.end.x - cx) * f;
    this.end.y = cy + (this.end.y - cy) * f;
    this.radius *= f;
    return this;
  }

  /**
   * Expands (or shrinks) `radius` by `delta`, clamping to `0` when shrinking.
   * No-op if empty.
   */
  expandByScalar(delta: number): this {
    if (this.radius < 0) {
      return this;
    }
    this.radius = Math.max(0, this.radius + delta);
    return this;
  }

  /**
   * Transforms this capsule by a 2D TRS transform `t`.
   * Transforms `start` and `end` as points and scales `radius` by `max(|scale.x|, |scale.y|)`.
   * No-op if empty.
   */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    if (this.radius < 0) {
      return this;
    }
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);

    const sx0 = this.start.x * t.scale.x;
    const sy0 = this.start.y * t.scale.y;
    this.start.x = sx0 * c - sy0 * s + t.position.x;
    this.start.y = sx0 * s + sy0 * c + t.position.y;

    const ex0 = this.end.x * t.scale.x;
    const ey0 = this.end.y * t.scale.y;
    this.end.x = ex0 * c - ey0 * s + t.position.x;
    this.end.y = ex0 * s + ey0 * c + t.position.y;

    this.radius *= Math.max(Math.abs(t.scale.x), Math.abs(t.scale.y));
    return this;
  }

  /**
   * Transforms this capsule by a 2D affine 3x3 column-major matrix `m`.
   * Transforms `start` and `end` as 2D points and scales `radius` by the largest singular value
   * `sigma_max` of the upper-left 2x2 linear part (guaranteed enclosing even under shear).
   * No-op if empty.
   */
  transformByMat3(m: ReadonlyMat3): this {
    if (this.radius < 0) {
      return this;
    }
    const sx = this.start.x;
    const sy = this.start.y;
    this.start.x = m.m00 * sx + m.m01 * sy + m.m02;
    this.start.y = m.m10 * sx + m.m11 * sy + m.m12;

    const ex = this.end.x;
    const ey = this.end.y;
    this.end.x = m.m00 * ex + m.m01 * ey + m.m02;
    this.end.y = m.m10 * ex + m.m11 * ey + m.m12;

    this.radius *= maxSingularValue2x2(m.m00, m.m01, m.m10, m.m11);
    return this;
  }

  /** Linearly interpolates `start`, `end`, and `radius` toward `c` by factor `t`. */
  lerp(c: ReadonlyCapsule2D, t: number): this {
    this.start.x += (c.start.x - this.start.x) * t;
    this.start.y += (c.start.y - this.start.y) * t;
    this.end.x += (c.end.x - this.end.x) * t;
    this.end.y += (c.end.y - this.end.y) * t;
    this.radius += (c.radius - this.radius) * t;
    return this;
  }

  //////// Spatial queries

  /** Writes the closest point on the inner segment `[start, end]` to `p` into `out`. */
  closestPointOnSegment(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return closestOnSegment2D(this.start.x, this.start.y, this.end.x, this.end.y, p.x, p.y, out);
  }

  /**
   * Returns the signed Euclidean distance from this capsule's boundary to `p`:
   * negative inside, `0` on the boundary, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec2): number {
    return Capsule2D.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this capsule to `p` (`0` if inside or on the boundary,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec2): number {
    return Capsule2D.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return Capsule2D.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this capsule into `out`.
   * If `p` is inside or on the boundary, copies `p`; otherwise projects `p` onto the boundary.
   * If empty, writes the segment midpoint into `out`.
   */
  clampPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Capsule2D.clampPoint(this, p, out);
  }

  /** Writes the farthest point on this capsule in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Capsule2D.getSupport(this, direction, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this capsule is empty (`radius < 0`). */
  isEmpty(): boolean {
    return this.radius < 0;
  }

  /** Returns `true` if this capsule strictly equals `c`. */
  equals(c: ReadonlyCapsule2D): boolean {
    return (
      this.start.x === c.start.x &&
      this.start.y === c.start.y &&
      this.end.x === c.end.x &&
      this.end.y === c.end.y &&
      this.radius === c.radius
    );
  }

  /** Returns `true` if `start`, `end`, and `radius` are within `epsilon` of `c`. */
  approxEquals(c: ReadonlyCapsule2D, epsilon = Capsule2D.EPSILON): boolean {
    return (
      Math.abs(this.start.x - c.start.x) <= epsilon &&
      Math.abs(this.start.y - c.start.y) <= epsilon &&
      Math.abs(this.end.x - c.end.x) <= epsilon &&
      Math.abs(this.end.y - c.end.y) <= epsilon &&
      Math.abs(this.radius - c.radius) <= epsilon
    );
  }

  /** Returns `true` if `start`, `end`, and `radius` are finite numbers. */
  isFinite(): boolean {
    return this.start.isFinite() && this.end.isFinite() && Number.isFinite(this.radius);
  }

  toString(): string {
    return `Capsule2D(start=(${this.start.x}, ${this.start.y}), end=(${this.end.x}, ${this.end.y}), radius=${this.radius})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `c` into `out`. */
  static from(c: ReadonlyCapsule2D, out = new Capsule2D()): Capsule2D {
    return out.copy(c);
  }

  /** Creates a vertical capsule from `center`, total `height`, and `radius` into `out`. */
  static fromCenterHeight(
    center: ReadonlyVec2,
    height: number,
    radius: number,
    out = new Capsule2D(),
  ): Capsule2D {
    return out.fromCenterHeight(center, height, radius);
  }

  /** Creates a capsule from `center`, `axis`, inner `segmentLength`, and `radius` into `out`. */
  static fromCenterAxis(
    center: ReadonlyVec2,
    axis: ReadonlyVec2,
    segmentLength: number,
    radius: number,
    out = new Capsule2D(),
  ): Capsule2D {
    return out.fromCenterAxis(center, axis, segmentLength, radius);
  }

  /** Reads `[sx, sy, ex, ey, radius]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Capsule2D()): Capsule2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[sx, sy, ex, ey, radius]` of `c` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  static toArray(c: ReadonlyCapsule2D): [number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    c: ReadonlyCapsule2D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    c: ReadonlyCapsule2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [c.start.x, c.start.y, c.end.x, c.end.y, c.radius];
    }
    out[offset] = c.start.x;
    out[offset + 1] = c.start.y;
    out[offset + 2] = c.end.x;
    out[offset + 3] = c.end.y;
    out[offset + 4] = c.radius;
    return out;
  }

  /** Reads `(start.x, start.y, end.x, end.y, radius)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    startXs: ArrayLike<number>,
    startYs: ArrayLike<number>,
    endXs: ArrayLike<number>,
    endYs: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
    out = new Capsule2D(),
  ): Capsule2D {
    return out.fromSoA(startXs, startYs, endXs, endYs, radii, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `c` by `offset` into `out`. */
  static translate(c: ReadonlyCapsule2D, offset: ReadonlyVec2, out = new Capsule2D()): Capsule2D {
    return out.copy(c).translate(offset);
  }

  /** Scales `c` uniformly around its center by `Math.abs(factor)` into `out`. */
  static scale(c: ReadonlyCapsule2D, factor: number, out = new Capsule2D()): Capsule2D {
    return out.copy(c).scale(factor);
  }

  /** Expands `c`'s radius by `delta` (clamped to `0` when non-empty) into `out`. */
  static expandByScalar(c: ReadonlyCapsule2D, delta: number, out = new Capsule2D()): Capsule2D {
    return out.copy(c).expandByScalar(delta);
  }

  /** Transforms `c` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    c: ReadonlyCapsule2D,
    t: ReadonlyTransform2D,
    out = new Capsule2D(),
  ): Capsule2D {
    return out.copy(c).transformByTransform2D(t);
  }

  /** Transforms `c` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(c: ReadonlyCapsule2D, m: ReadonlyMat3, out = new Capsule2D()): Capsule2D {
    return out.copy(c).transformByMat3(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(
    a: ReadonlyCapsule2D,
    b: ReadonlyCapsule2D,
    t: number,
    out = new Capsule2D(),
  ): Capsule2D {
    const asx = a.start.x;
    const asy = a.start.y;
    const aex = a.end.x;
    const aey = a.end.y;
    const ar = a.radius;
    out.start.x = asx + (b.start.x - asx) * t;
    out.start.y = asy + (b.start.y - asy) * t;
    out.end.x = aex + (b.end.x - aex) * t;
    out.end.y = aey + (b.end.y - aey) * t;
    out.radius = ar + (b.radius - ar) * t;
    return out;
  }

  /** Writes the midpoint of `c` into `out`. */
  static getCenter(c: ReadonlyCapsule2D, out = new Vec2()): Vec2 {
    return out.set((c.start.x + c.end.x) * 0.5, (c.start.y + c.end.y) * 0.5);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of `c` into `out`. */
  static getBounds(c: ReadonlyCapsule2D, out = new AABB2D()): AABB2D {
    if (c.radius < 0) {
      return out.makeEmpty();
    }
    const minX = Math.min(c.start.x, c.end.x) - c.radius;
    const minY = Math.min(c.start.y, c.end.y) - c.radius;
    const maxX = Math.max(c.start.x, c.end.x) + c.radius;
    const maxY = Math.max(c.start.y, c.end.y) + c.radius;
    out.min.set(minX, minY);
    out.max.set(maxX, maxY);
    return out;
  }

  /** Writes the closest point on `c`'s inner segment to `p` into `out`. */
  static closestPointOnSegment(c: ReadonlyCapsule2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return closestOnSegment2D(c.start.x, c.start.y, c.end.x, c.end.y, p.x, p.y, out);
  }

  /** Clamps `p` to `c` into `out`. */
  static clampPoint(c: ReadonlyCapsule2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (c.radius < 0) {
      return out.set((c.start.x + c.end.x) * 0.5, (c.start.y + c.end.y) * 0.5);
    }
    const dx = c.end.x - c.start.x;
    const dy = c.end.y - c.start.y;
    const lenSq = dx * dx + dy * dy;
    let cx = c.start.x;
    let cy = c.start.y;
    if (lenSq > 0) {
      const t = Math.max(0, Math.min(1, ((p.x - c.start.x) * dx + (p.y - c.start.y) * dy) / lenSq));
      cx += dx * t;
      cy += dy * t;
    }
    const ox = p.x - cx;
    const oy = p.y - cy;
    const distSq = ox * ox + oy * oy;
    if (distSq <= c.radius * c.radius) {
      return out.set(p.x, p.y);
    }
    const factor = c.radius / Math.sqrt(distSq);
    return out.set(cx + ox * factor, cy + oy * factor);
  }

  /** Writes the farthest point on `c` in `direction` (convex support point) into `out`. */
  static getSupport(c: ReadonlyCapsule2D, direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (c.radius < 0) {
      return out.set(0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const dStart = c.start.x * dx + c.start.y * dy;
    const dEnd = c.end.x * dx + c.end.y * dy;
    const bx = dEnd > dStart ? c.end.x : c.start.x;
    const by = dEnd > dStart ? c.end.y : c.start.y;
    const len = Math.hypot(dx, dy);
    if (len > 0) {
      const scale = c.radius / len;
      return out.set(bx + dx * scale, by + dy * scale);
    }
    return out.set(bx, by);
  }

  //////// Static scalar & query operations

  /** Returns the squared inner segment length of `c` (`0` if empty). */
  static segmentLengthSq(c: ReadonlyCapsule2D): number {
    if (c.radius < 0) {
      return 0;
    }
    const dx = c.end.x - c.start.x;
    const dy = c.end.y - c.start.y;
    return dx * dx + dy * dy;
  }

  /** Returns the inner segment length of `c` (`0` if empty). */
  static segmentLength(c: ReadonlyCapsule2D): number {
    return Math.sqrt(Capsule2D.segmentLengthSq(c));
  }

  /** Returns the total tip-to-tip length of `c` (`0` if empty). */
  static totalLength(c: ReadonlyCapsule2D): number {
    return c.radius < 0 ? 0 : Capsule2D.segmentLength(c) + c.radius * 2;
  }

  /** Returns the perimeter of `c` (`0` if empty). */
  static perimeter(c: ReadonlyCapsule2D): number {
    return c.radius < 0 ? 0 : 2 * Capsule2D.segmentLength(c) + TWO_PI * c.radius;
  }

  /** Returns the area of `c` (`0` if empty). */
  static area(c: ReadonlyCapsule2D): number {
    return c.radius < 0
      ? 0
      : 2 * c.radius * Capsule2D.segmentLength(c) + Math.PI * c.radius * c.radius;
  }

  /** Returns `true` if `c` is empty (`radius < 0`). */
  static isEmpty(c: ReadonlyCapsule2D): boolean {
    return c.radius < 0;
  }

  /** Returns the signed Euclidean distance from `c`'s boundary to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(c: ReadonlyCapsule2D, p: ReadonlyVec2): number {
    if (c.radius < 0) {
      return Infinity;
    }
    const dx = c.end.x - c.start.x;
    const dy = c.end.y - c.start.y;
    const lenSq = dx * dx + dy * dy;
    let cx = c.start.x;
    let cy = c.start.y;
    if (lenSq > 0) {
      const t = Math.max(0, Math.min(1, ((p.x - c.start.x) * dx + (p.y - c.start.y) * dy) / lenSq));
      cx += dx * t;
      cy += dy * t;
    }
    return Math.hypot(p.x - cx, p.y - cy) - c.radius;
  }

  /** Returns the Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(c: ReadonlyCapsule2D, p: ReadonlyVec2): number {
    if (c.radius < 0) {
      return Infinity;
    }
    return Math.max(0, Capsule2D.signedDistanceToPoint(c, p));
  }

  /** Returns the squared Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(c: ReadonlyCapsule2D, p: ReadonlyVec2): number {
    if (c.radius < 0) {
      return Infinity;
    }
    const dx = c.end.x - c.start.x;
    const dy = c.end.y - c.start.y;
    const lenSq = dx * dx + dy * dy;
    let cx = c.start.x;
    let cy = c.start.y;
    if (lenSq > 0) {
      const t = Math.max(0, Math.min(1, ((p.x - c.start.x) * dx + (p.y - c.start.y) * dy) / lenSq));
      cx += dx * t;
      cy += dy * t;
    }
    const ox = p.x - cx;
    const oy = p.y - cy;
    const distSq = ox * ox + oy * oy;
    if (distSq <= c.radius * c.radius) {
      return 0;
    }
    const d = Math.sqrt(distSq) - c.radius;
    return d * d;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyCapsule2D, b: ReadonlyCapsule2D): boolean {
    return (
      a.start.x === b.start.x &&
      a.start.y === b.start.y &&
      a.end.x === b.end.x &&
      a.end.y === b.end.y &&
      a.radius === b.radius
    );
  }

  /** Returns `true` if `start`, `end`, and `radius` of `a` and `b` are within `epsilon`. */
  static approxEquals(
    a: ReadonlyCapsule2D,
    b: ReadonlyCapsule2D,
    epsilon = Capsule2D.EPSILON,
  ): boolean {
    return (
      Math.abs(a.start.x - b.start.x) <= epsilon &&
      Math.abs(a.start.y - b.start.y) <= epsilon &&
      Math.abs(a.end.x - b.end.x) <= epsilon &&
      Math.abs(a.end.y - b.end.y) <= epsilon &&
      Math.abs(a.radius - b.radius) <= epsilon
    );
  }
}
