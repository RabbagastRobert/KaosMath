import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import type { ReadonlyCircle } from "./Circle.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D axis-aligned box-like object with `min` and `max` bounds. */
export interface AABB2DLike {
  min: Vec2Like;
  max: Vec2Like;
}

/** A read-only 2D axis-aligned box-like object with `min` and `max` bounds. */
export interface ReadonlyAABB2D {
  readonly min: ReadonlyVec2;
  readonly max: ReadonlyVec2;
}

/**
 * 2D axis-aligned box (AABB) defined by `min` and `max` bounds (Y-up).
 *
 * A box with `max.x < min.x || max.y < min.y` represents an empty bounding box
 * (see `makeEmpty()` / `isEmpty()`), allowing incremental accumulation with `expandByPoint()`
 * and `union()`.
 */
export class AABB2D implements AABB2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 4;

  /** Frozen zero-area box at the origin (`min = (0, 0)`, `max = (0, 0)`). */
  static readonly ZERO: ReadonlyAABB2D = /* @__PURE__ */ (() => {
    const r = new AABB2D();
    Object.freeze(r.min);
    Object.freeze(r.max);
    return Object.freeze(r);
  })();

  /** Frozen unit box (`min = (0, 0)`, `max = (1, 1)`). */
  static readonly UNIT: ReadonlyAABB2D = /* @__PURE__ */ (() => {
    const r = new AABB2D({ x: 0, y: 0 }, { x: 1, y: 1 });
    Object.freeze(r.min);
    Object.freeze(r.max);
    return Object.freeze(r);
  })();

  //////// Properties

  readonly min: Vec2;
  readonly max: Vec2;

  //////// Constructor

  /**
   * Creates a new 2D axis-aligned box.
   * Defaults to `min = (0, 0)` and `max = (0, 0)`.
   */
  constructor(min?: ReadonlyVec2, max?: ReadonlyVec2) {
    this.min = min ? new Vec2(min.x, min.y) : new Vec2(0, 0);
    this.max = max ? new Vec2(max.x, max.y) : new Vec2(0, 0);
  }

  //////// Public methods

  /** Sets `min` and `max` bounds. */
  set(min: ReadonlyVec2, max: ReadonlyVec2): this {
    this.min.set(min.x, min.y);
    this.max.set(max.x, max.y);
    return this;
  }

  /** Sets the `min` bound components. */
  setMin(x: number, y: number): this {
    this.min.set(x, y);
    return this;
  }

  /** Copies `min` bound from `v`. */
  setMinVec(v: ReadonlyVec2): this {
    this.min.copy(v);
    return this;
  }

  /** Sets the `max` bound components. */
  setMax(x: number, y: number): this {
    this.max.set(x, y);
    return this;
  }

  /** Copies `max` bound from `v`. */
  setMaxVec(v: ReadonlyVec2): this {
    this.max.copy(v);
    return this;
  }

  /** Resets this box to `min = (0, 0)` and `max = (0, 0)`. */
  zero(): this {
    this.min.set(0, 0);
    this.max.set(0, 0);
    return this;
  }

  /** Resets this box to the empty state (`min = (+Infinity, +Infinity)`, `max = (-Infinity, -Infinity)`). */
  makeEmpty(): this {
    this.min.set(Infinity, Infinity);
    this.max.set(-Infinity, -Infinity);
    return this;
  }

  /** Copies `min` and `max` from `r`. */
  copy(r: ReadonlyAABB2D): this {
    this.min.set(r.min.x, r.min.y);
    this.max.set(r.max.x, r.max.y);
    return this;
  }

  /** Returns a new `AABB2D` with the same `min` and `max`. */
  clone(): AABB2D {
    return new AABB2D(this.min, this.max);
  }

  /** Reads `[minX, minY, maxX, maxY]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.min.set(array[offset], array[offset + 1]);
    this.max.set(array[offset + 2], array[offset + 3]);
    return this;
  }

  /** Writes `[minX, minY, maxX, maxY]` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  toArray(): [number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.min.x, this.min.y, this.max.x, this.max.y];
    }
    out[offset] = this.min.x;
    out[offset + 1] = this.min.y;
    out[offset + 2] = this.max.x;
    out[offset + 3] = this.max.y;
    return out;
  }

  /** Reads `(min.x, min.y, max.x, max.y)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    minXs: ArrayLike<number>,
    minYs: ArrayLike<number>,
    maxXs: ArrayLike<number>,
    maxYs: ArrayLike<number>,
    index: number,
  ): this {
    this.min.set(minXs[index], minYs[index]);
    this.max.set(maxXs[index], maxYs[index]);
    return this;
  }

  /** Writes `(min.x, min.y, max.x, max.y)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    minXs: MutableArrayLike<number>,
    minYs: MutableArrayLike<number>,
    maxXs: MutableArrayLike<number>,
    maxYs: MutableArrayLike<number>,
    index: number,
  ): this {
    minXs[index] = this.min.x;
    minYs[index] = this.min.y;
    maxXs[index] = this.max.x;
    maxYs[index] = this.max.y;
    return this;
  }

  //////// Construction & fitting helpers

  /** Sets this box from its `min` corner `position` and `size` `(width, height)`. */
  fromPositionSize(position: ReadonlyVec2, size: ReadonlyVec2): this {
    const px = position.x;
    const py = position.y;
    this.min.set(px, py);
    this.max.set(px + size.x, py + size.y);
    return this;
  }

  /** Sets this box from its `center` and full `size` `(width, height)`. */
  fromCenterSize(center: ReadonlyVec2, size: ReadonlyVec2): this {
    const cx = center.x;
    const cy = center.y;
    const hx = size.x * 0.5;
    const hy = size.y * 0.5;
    this.min.set(cx - hx, cy - hy);
    this.max.set(cx + hx, cy + hy);
    return this;
  }

  /** Sets this box from its `center` and `halfExtents` `(halfWidth, halfHeight)`. */
  fromCenterHalfExtents(center: ReadonlyVec2, halfExtents: ReadonlyVec2): this {
    const cx = center.x;
    const cy = center.y;
    const hx = halfExtents.x;
    const hy = halfExtents.y;
    this.min.set(cx - hx, cy - hy);
    this.max.set(cx + hx, cy + hy);
    return this;
  }

  /**
   * Fits a tight bounding box around `points`.
   * Sets this box to empty if `points` is empty.
   */
  fromPoints(points: ArrayLike<ReadonlyVec2>): this {
    const len = points.length;
    if (len === 0) {
      return this.makeEmpty();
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

    this.min.set(minX, minY);
    this.max.set(maxX, maxY);
    return this;
  }

  /**
   * Sets this box to the tight bounding box of circle `c`.
   * Sets this box to empty if `c` is empty.
   */
  fromCircle(c: ReadonlyCircle): this {
    if (c.radius < 0) {
      return this.makeEmpty();
    }
    this.min.set(c.center.x - c.radius, c.center.y - c.radius);
    this.max.set(c.center.x + c.radius, c.center.y + c.radius);
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the width (`max.x - min.x`), or `0` if empty. */
  width(): number {
    return this.isEmpty() ? 0 : this.max.x - this.min.x;
  }

  /** Returns the height (`max.y - min.y`), or `0` if empty. */
  height(): number {
    return this.isEmpty() ? 0 : this.max.y - this.min.y;
  }

  /** Returns the area of this box (`0` if empty). */
  area(): number {
    return this.isEmpty() ? 0 : (this.max.x - this.min.x) * (this.max.y - this.min.y);
  }

  /** Returns the perimeter of this box (`0` if empty). */
  perimeter(): number {
    return this.isEmpty() ? 0 : 2 * (this.max.x - this.min.x + (this.max.y - this.min.y));
  }

  /** Writes the center of this box into `out` (`(0, 0)` if empty). */
  getCenter(out = new Vec2()): Vec2 {
    if (this.isEmpty()) {
      return out.set(0, 0);
    }
    return out.set((this.min.x + this.max.x) * 0.5, (this.min.y + this.max.y) * 0.5);
  }

  /** Writes the size `(width, height)` of this box into `out` (`(0, 0)` if empty). */
  getSize(out = new Vec2()): Vec2 {
    if (this.isEmpty()) {
      return out.set(0, 0);
    }
    return out.set(this.max.x - this.min.x, this.max.y - this.min.y);
  }

  /** Writes the half-extents `(width / 2, height / 2)` of this box into `out` (`(0, 0)` if empty). */
  getHalfExtents(out = new Vec2()): Vec2 {
    if (this.isEmpty()) {
      return out.set(0, 0);
    }
    return out.set((this.max.x - this.min.x) * 0.5, (this.max.y - this.min.y) * 0.5);
  }

  //////// Transformations & bounding operations (in-place)

  /** Translates this box by `offset`. No-op if empty. */
  translate(offset: ReadonlyVec2): this {
    if (this.isEmpty()) {
      return this;
    }
    this.min.x += offset.x;
    this.min.y += offset.y;
    this.max.x += offset.x;
    this.max.y += offset.y;
    return this;
  }

  /** Scales this box uniformly around its center by `Math.abs(factor)`. No-op if empty. */
  scale(factor: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const f = Math.abs(factor);
    const cx = (this.min.x + this.max.x) * 0.5;
    const cy = (this.min.y + this.max.y) * 0.5;
    const hx = (this.max.x - this.min.x) * 0.5 * f;
    const hy = (this.max.y - this.min.y) * 0.5 * f;
    this.min.set(cx - hx, cy - hy);
    this.max.set(cx + hx, cy + hy);
    return this;
  }

  /** Scales this box around its center by `(|v.x|, |v.y|)`. No-op if empty. */
  scaleBy(v: ReadonlyVec2): this {
    if (this.isEmpty()) {
      return this;
    }
    const cx = (this.min.x + this.max.x) * 0.5;
    const cy = (this.min.y + this.max.y) * 0.5;
    const hx = (this.max.x - this.min.x) * 0.5 * Math.abs(v.x);
    const hy = (this.max.y - this.min.y) * 0.5 * Math.abs(v.y);
    this.min.set(cx - hx, cy - hy);
    this.max.set(cx + hx, cy + hy);
    return this;
  }

  /**
   * Expands (or shrinks) each side by `delta`, clamping collapsed axes to their midpoint.
   * No-op if empty.
   */
  expandByScalar(delta: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const minX = this.min.x - delta;
    const maxX = this.max.x + delta;
    if (minX > maxX) {
      const cx = (this.min.x + this.max.x) * 0.5;
      this.min.x = cx;
      this.max.x = cx;
    } else {
      this.min.x = minX;
      this.max.x = maxX;
    }

    const minY = this.min.y - delta;
    const maxY = this.max.y + delta;
    if (minY > maxY) {
      const cy = (this.min.y + this.max.y) * 0.5;
      this.min.y = cy;
      this.max.y = cy;
    } else {
      this.min.y = minY;
      this.max.y = maxY;
    }
    return this;
  }

  /**
   * Expands (or shrinks) X sides by `v.x` and Y sides by `v.y`, clamping collapsed axes to their midpoint.
   * No-op if empty.
   */
  expandByVec(v: ReadonlyVec2): this {
    if (this.isEmpty()) {
      return this;
    }
    const minX = this.min.x - v.x;
    const maxX = this.max.x + v.x;
    if (minX > maxX) {
      const cx = (this.min.x + this.max.x) * 0.5;
      this.min.x = cx;
      this.max.x = cx;
    } else {
      this.min.x = minX;
      this.max.x = maxX;
    }

    const minY = this.min.y - v.y;
    const maxY = this.max.y + v.y;
    if (minY > maxY) {
      const cy = (this.min.y + this.max.y) * 0.5;
      this.min.y = cy;
      this.max.y = cy;
    } else {
      this.min.y = minY;
      this.max.y = maxY;
    }
    return this;
  }

  /**
   * Expands this box minimally to include `point`.
   * If this box is empty, initializes it at `point` with zero area.
   */
  expandByPoint(point: ReadonlyVec2): this {
    if (this.isEmpty()) {
      this.min.set(point.x, point.y);
      this.max.set(point.x, point.y);
      return this;
    }
    if (point.x < this.min.x) this.min.x = point.x;
    if (point.y < this.min.y) this.min.y = point.y;
    if (point.x > this.max.x) this.max.x = point.x;
    if (point.y > this.max.y) this.max.y = point.y;
    return this;
  }

  /**
   * Expands this box to the minimal AABB enclosing both this box and `r`.
   * Handles empty boxes cleanly.
   */
  union(r: ReadonlyAABB2D): this {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return this;
    }
    if (this.isEmpty()) {
      return this.copy(r);
    }
    if (r.min.x < this.min.x) this.min.x = r.min.x;
    if (r.min.y < this.min.y) this.min.y = r.min.y;
    if (r.max.x > this.max.x) this.max.x = r.max.x;
    if (r.max.y > this.max.y) this.max.y = r.max.y;
    return this;
  }

  /**
   * Sets this box to the intersection of this box and `r`.
   * Sets this box to empty if either is empty or they do not overlap.
   */
  intersect(r: ReadonlyAABB2D): this {
    if (this.isEmpty() || r.max.x < r.min.x || r.max.y < r.min.y) {
      return this.makeEmpty();
    }
    const minX = this.min.x > r.min.x ? this.min.x : r.min.x;
    const minY = this.min.y > r.min.y ? this.min.y : r.min.y;
    const maxX = this.max.x < r.max.x ? this.max.x : r.max.x;
    const maxY = this.max.y < r.max.y ? this.max.y : r.max.y;
    if (maxX < minX || maxY < minY) {
      return this.makeEmpty();
    }
    this.min.set(minX, minY);
    this.max.set(maxX, maxY);
    return this;
  }

  /**
   * Transforms this box by a 2D TRS transform `t` and refits the axis-aligned bounding box.
   * No-op if empty.
   */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    if (this.isEmpty()) {
      return this;
    }
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const m00 = c * t.scale.x;
    const m10 = s * t.scale.x;
    const m01 = -s * t.scale.y;
    const m11 = c * t.scale.y;

    const minX = this.min.x;
    const minY = this.min.y;
    const maxX = this.max.x;
    const maxY = this.max.y;

    const xa = m00 * minX;
    const xb = m00 * maxX;
    const ya = m01 * minY;
    const yb = m01 * maxY;

    const xc = m10 * minX;
    const xd = m10 * maxX;
    const yc = m11 * minY;
    const yd = m11 * maxY;

    this.min.x = Math.min(xa, xb) + Math.min(ya, yb) + t.position.x;
    this.max.x = Math.max(xa, xb) + Math.max(ya, yb) + t.position.x;
    this.min.y = Math.min(xc, xd) + Math.min(yc, yd) + t.position.y;
    this.max.y = Math.max(xc, xd) + Math.max(yc, yd) + t.position.y;
    return this;
  }

  /**
   * Transforms this box by a 2D affine 3x3 column-major matrix `m` and refits the axis-aligned bounding box.
   * No-op if empty.
   */
  transformByMat3(m: ReadonlyMat3): this {
    if (this.isEmpty()) {
      return this;
    }
    const minX = this.min.x;
    const minY = this.min.y;
    const maxX = this.max.x;
    const maxY = this.max.y;

    const xa = m.m00 * minX;
    const xb = m.m00 * maxX;
    const ya = m.m01 * minY;
    const yb = m.m01 * maxY;

    const xc = m.m10 * minX;
    const xd = m.m10 * maxX;
    const yc = m.m11 * minY;
    const yd = m.m11 * maxY;

    this.min.x = Math.min(xa, xb) + Math.min(ya, yb) + m.m02;
    this.max.x = Math.max(xa, xb) + Math.max(ya, yb) + m.m02;
    this.min.y = Math.min(xc, xd) + Math.min(yc, yd) + m.m12;
    this.max.y = Math.max(xc, xd) + Math.max(yc, yd) + m.m12;
    return this;
  }

  /** Linearly interpolates `min` and `max` toward `r` by factor `t`. */
  lerp(r: ReadonlyAABB2D, t: number): this {
    if (t === 0) {
      return this;
    }
    if (t === 1) {
      return this.copy(r);
    }
    if (this.isEmpty() || AABB2D.isEmpty(r)) {
      return this.makeEmpty();
    }
    this.min.x += (r.min.x - this.min.x) * t;
    this.min.y += (r.min.y - this.min.y) * t;
    this.max.x += (r.max.x - this.max.x) * t;
    this.max.y += (r.max.y - this.max.y) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the signed Euclidean distance from this box's boundary to `p`:
   * negative inside, `0` on the boundary, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec2): number {
    if (this.isEmpty()) {
      return Infinity;
    }
    const dx = Math.max(this.min.x - p.x, 0, p.x - this.max.x);
    const dy = Math.max(this.min.y - p.y, 0, p.y - this.max.y);
    if (dx > 0 || dy > 0) {
      return Math.hypot(dx, dy);
    }
    const d = Math.min(p.x - this.min.x, this.max.x - p.x, p.y - this.min.y, this.max.y - p.y);
    return d === 0 ? 0 : -d;
  }

  /**
   * Returns the Euclidean distance from this box to `p` (`0` if inside or on the boundary,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec2): number {
    if (this.isEmpty()) {
      return Infinity;
    }
    const dx = Math.max(this.min.x - p.x, 0, p.x - this.max.x);
    const dy = Math.max(this.min.y - p.y, 0, p.y - this.max.y);
    return Math.hypot(dx, dy);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return AABB2D.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this box into `out`.
   * If this box is empty, writes `(0, 0)` into `out`.
   */
  clampPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (this.isEmpty()) {
      return out.set(0, 0);
    }
    return out.set(
      Math.max(this.min.x, Math.min(this.max.x, p.x)),
      Math.max(this.min.y, Math.min(this.max.y, p.y)),
    );
  }

  /**
   * Returns `p` as normalized coordinates relative to `[min, max]` into `out`
   * (`(0, 0)` at `min`, `(1, 1)` at `max`). Axes with zero span map to `0`.
   * If this box is empty, writes `(0, 0)` into `out`.
   */
  getParameter(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (this.isEmpty()) {
      return out.set(0, 0);
    }
    const w = this.max.x - this.min.x;
    const h = this.max.y - this.min.y;
    return out.set(w !== 0 ? (p.x - this.min.x) / w : 0, h !== 0 ? (p.y - this.min.y) / h : 0);
  }

  /** Writes the farthest point on this box in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    return AABB2D.getSupport(this, direction, out);
  }

  /** Writes this box's axis-aligned bounds into `out` (copies `this` into `out`). */
  getBounds(out = new AABB2D()): AABB2D {
    return out.copy(this);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this box is empty (`max.x < min.x || max.y < min.y`). */
  isEmpty(): boolean {
    return this.max.x < this.min.x || this.max.y < this.min.y;
  }

  /** Returns `true` if this box strictly equals `r`. */
  equals(r: ReadonlyAABB2D): boolean {
    return (
      this.min.x === r.min.x &&
      this.min.y === r.min.y &&
      this.max.x === r.max.x &&
      this.max.y === r.max.y
    );
  }

  /** Returns `true` if `min` and `max` are within `epsilon` of `r`. */
  approxEquals(r: ReadonlyAABB2D, epsilon = AABB2D.EPSILON): boolean {
    return (
      Math.abs(this.min.x - r.min.x) <= epsilon &&
      Math.abs(this.min.y - r.min.y) <= epsilon &&
      Math.abs(this.max.x - r.max.x) <= epsilon &&
      Math.abs(this.max.y - r.max.y) <= epsilon
    );
  }

  /** Returns `true` if all `min` and `max` components are finite numbers. */
  isFinite(): boolean {
    return this.min.isFinite() && this.max.isFinite();
  }

  toString(): string {
    return `AABB2D(min=(${this.min.x}, ${this.min.y}), max=(${this.max.x}, ${this.max.y}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `r` into `out`. */
  static from(r: ReadonlyAABB2D, out = new AABB2D()): AABB2D {
    return out.copy(r);
  }

  /** Creates a box from `min` corner `position` and `size` into `out`. */
  static fromPositionSize(position: ReadonlyVec2, size: ReadonlyVec2, out = new AABB2D()): AABB2D {
    return out.fromPositionSize(position, size);
  }

  /** Creates a box from `center` and full `size` into `out`. */
  static fromCenterSize(center: ReadonlyVec2, size: ReadonlyVec2, out = new AABB2D()): AABB2D {
    return out.fromCenterSize(center, size);
  }

  /** Creates a box from `center` and `halfExtents` into `out`. */
  static fromCenterHalfExtents(
    center: ReadonlyVec2,
    halfExtents: ReadonlyVec2,
    out = new AABB2D(),
  ): AABB2D {
    return out.fromCenterHalfExtents(center, halfExtents);
  }

  /** Fits a tight bounding box around `points` into `out`. */
  static fromPoints(points: ArrayLike<ReadonlyVec2>, out = new AABB2D()): AABB2D {
    return out.fromPoints(points);
  }

  /** Creates the tight bounding box of circle `c` into `out`. */
  static fromCircle(c: ReadonlyCircle, out = new AABB2D()): AABB2D {
    return out.fromCircle(c);
  }

  /** Reads `[minX, minY, maxX, maxY]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new AABB2D()): AABB2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[minX, minY, maxX, maxY]` of `b` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  static toArray(b: ReadonlyAABB2D): [number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(b: ReadonlyAABB2D, out: T, offset?: number): T;
  static toArray(
    b: ReadonlyAABB2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [b.min.x, b.min.y, b.max.x, b.max.y];
    }
    out[offset] = b.min.x;
    out[offset + 1] = b.min.y;
    out[offset + 2] = b.max.x;
    out[offset + 3] = b.max.y;
    return out;
  }

  /** Reads `(min.x, min.y, max.x, max.y)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    minXs: ArrayLike<number>,
    minYs: ArrayLike<number>,
    maxXs: ArrayLike<number>,
    maxYs: ArrayLike<number>,
    index: number,
    out = new AABB2D(),
  ): AABB2D {
    return out.fromSoA(minXs, minYs, maxXs, maxYs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `r` by `offset` into `out`. */
  static translate(r: ReadonlyAABB2D, offset: ReadonlyVec2, out = new AABB2D()): AABB2D {
    return out.copy(r).translate(offset);
  }

  /** Scales `r` uniformly around its center by `Math.abs(factor)` into `out`. */
  static scale(r: ReadonlyAABB2D, factor: number, out = new AABB2D()): AABB2D {
    return out.copy(r).scale(factor);
  }

  /** Scales `r` around its center by `(|v.x|, |v.y|)` into `out`. */
  static scaleBy(r: ReadonlyAABB2D, v: ReadonlyVec2, out = new AABB2D()): AABB2D {
    return out.copy(r).scaleBy(v);
  }

  /** Expands `r` on each side by `delta` into `out`. */
  static expandByScalar(r: ReadonlyAABB2D, delta: number, out = new AABB2D()): AABB2D {
    return out.copy(r).expandByScalar(delta);
  }

  /** Expands `r` by `(v.x, v.y)` on each side into `out`. */
  static expandByVec(r: ReadonlyAABB2D, v: ReadonlyVec2, out = new AABB2D()): AABB2D {
    return out.copy(r).expandByVec(v);
  }

  /** Expands `r` minimally to include `point` into `out`. */
  static expandByPoint(r: ReadonlyAABB2D, point: ReadonlyVec2, out = new AABB2D()): AABB2D {
    return out.copy(r).expandByPoint(point);
  }

  /** Writes the minimal AABB enclosing both `a` and `b` into `out`. */
  static union(a: ReadonlyAABB2D, b: ReadonlyAABB2D, out = new AABB2D()): AABB2D {
    if (out === b) {
      return out.union(a);
    }
    return out.copy(a).union(b);
  }

  /** Writes the intersection of `a` and `b` into `out` (empty if disjoint). */
  static intersect(a: ReadonlyAABB2D, b: ReadonlyAABB2D, out = new AABB2D()): AABB2D {
    if (out === b) {
      return out.intersect(a);
    }
    return out.copy(a).intersect(b);
  }

  /** Transforms `r` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    r: ReadonlyAABB2D,
    t: ReadonlyTransform2D,
    out = new AABB2D(),
  ): AABB2D {
    return out.copy(r).transformByTransform2D(t);
  }

  /** Transforms `r` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(r: ReadonlyAABB2D, m: ReadonlyMat3, out = new AABB2D()): AABB2D {
    return out.copy(r).transformByMat3(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyAABB2D, b: ReadonlyAABB2D, t: number, out = new AABB2D()): AABB2D {
    if (t === 0) {
      return out.copy(a);
    }
    if (t === 1) {
      return out.copy(b);
    }
    if (AABB2D.isEmpty(a) || AABB2D.isEmpty(b)) {
      return out.makeEmpty();
    }
    const aMinX = a.min.x;
    const aMinY = a.min.y;
    const aMaxX = a.max.x;
    const aMaxY = a.max.y;
    out.min.x = aMinX + (b.min.x - aMinX) * t;
    out.min.y = aMinY + (b.min.y - aMinY) * t;
    out.max.x = aMaxX + (b.max.x - aMaxX) * t;
    out.max.y = aMaxY + (b.max.y - aMaxY) * t;
    return out;
  }

  /** Writes the center of `r` into `out` (`(0, 0)` if empty). */
  static getCenter(r: ReadonlyAABB2D, out = new Vec2()): Vec2 {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return out.set(0, 0);
    }
    return out.set((r.min.x + r.max.x) * 0.5, (r.min.y + r.max.y) * 0.5);
  }

  /** Writes the size `(width, height)` of `r` into `out` (`(0, 0)` if empty). */
  static getSize(r: ReadonlyAABB2D, out = new Vec2()): Vec2 {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return out.set(0, 0);
    }
    return out.set(r.max.x - r.min.x, r.max.y - r.min.y);
  }

  /** Writes the half-extents of `r` into `out` (`(0, 0)` if empty). */
  static getHalfExtents(r: ReadonlyAABB2D, out = new Vec2()): Vec2 {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return out.set(0, 0);
    }
    return out.set((r.max.x - r.min.x) * 0.5, (r.max.y - r.min.y) * 0.5);
  }

  /** Clamps `p` to `r` into `out` (`(0, 0)` if empty). */
  static clampPoint(r: ReadonlyAABB2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return out.set(0, 0);
    }
    return out.set(
      Math.max(r.min.x, Math.min(r.max.x, p.x)),
      Math.max(r.min.y, Math.min(r.max.y, p.y)),
    );
  }

  /** Returns `p` as normalized coordinates relative to `r` into `out`. */
  static getParameter(r: ReadonlyAABB2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return out.set(0, 0);
    }
    const w = r.max.x - r.min.x;
    const h = r.max.y - r.min.y;
    return out.set(w !== 0 ? (p.x - r.min.x) / w : 0, h !== 0 ? (p.y - r.min.y) / h : 0);
  }

  /** Writes the farthest point on `r` in `direction` (convex support point) into `out`. */
  static getSupport(r: ReadonlyAABB2D, direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return out.set(0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    return out.set(dx >= 0 ? r.max.x : r.min.x, dy >= 0 ? r.max.y : r.min.y);
  }

  /** Writes `r`'s axis-aligned bounds into `out` (copies `r` into `out`). */
  static getBounds(r: ReadonlyAABB2D, out = new AABB2D()): AABB2D {
    return out.copy(r);
  }

  //////// Static scalar & query operations

  /** Returns the width of `r` (`0` if empty). */
  static width(r: ReadonlyAABB2D): number {
    return r.max.x < r.min.x || r.max.y < r.min.y ? 0 : r.max.x - r.min.x;
  }

  /** Returns the height of `r` (`0` if empty). */
  static height(r: ReadonlyAABB2D): number {
    return r.max.x < r.min.x || r.max.y < r.min.y ? 0 : r.max.y - r.min.y;
  }

  /** Returns the area of `r` (`0` if empty). */
  static area(r: ReadonlyAABB2D): number {
    return r.max.x < r.min.x || r.max.y < r.min.y ? 0 : (r.max.x - r.min.x) * (r.max.y - r.min.y);
  }

  /** Returns the perimeter of `r` (`0` if empty). */
  static perimeter(r: ReadonlyAABB2D): number {
    return r.max.x < r.min.x || r.max.y < r.min.y
      ? 0
      : 2 * (r.max.x - r.min.x + (r.max.y - r.min.y));
  }

  /** Returns `true` if `r` is empty (`max.x < min.x || max.y < min.y`). */
  static isEmpty(r: ReadonlyAABB2D): boolean {
    return r.max.x < r.min.x || r.max.y < r.min.y;
  }

  /** Returns the signed Euclidean distance from `r`'s boundary to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(r: ReadonlyAABB2D, p: ReadonlyVec2): number {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return Infinity;
    }
    const dx = Math.max(r.min.x - p.x, 0, p.x - r.max.x);
    const dy = Math.max(r.min.y - p.y, 0, p.y - r.max.y);
    if (dx > 0 || dy > 0) {
      return Math.hypot(dx, dy);
    }
    const d = Math.min(p.x - r.min.x, r.max.x - p.x, p.y - r.min.y, r.max.y - p.y);
    return d === 0 ? 0 : -d;
  }

  /** Returns the Euclidean distance from `r` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(r: ReadonlyAABB2D, p: ReadonlyVec2): number {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return Infinity;
    }
    const dx = Math.max(r.min.x - p.x, 0, p.x - r.max.x);
    const dy = Math.max(r.min.y - p.y, 0, p.y - r.max.y);
    return Math.hypot(dx, dy);
  }

  /** Returns the squared Euclidean distance from `r` to `p`. */
  static distanceToPointSq(r: ReadonlyAABB2D, p: ReadonlyVec2): number {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return Infinity;
    }
    const dx = p.x < r.min.x ? r.min.x - p.x : p.x > r.max.x ? p.x - r.max.x : 0;
    const dy = p.y < r.min.y ? r.min.y - p.y : p.y > r.max.y ? p.y - r.max.y : 0;
    return dx * dx + dy * dy;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyAABB2D, b: ReadonlyAABB2D): boolean {
    return a.min.x === b.min.x && a.min.y === b.min.y && a.max.x === b.max.x && a.max.y === b.max.y;
  }

  /** Returns `true` if `min` and `max` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyAABB2D, b: ReadonlyAABB2D, epsilon = AABB2D.EPSILON): boolean {
    return (
      Math.abs(a.min.x - b.min.x) <= epsilon &&
      Math.abs(a.min.y - b.min.y) <= epsilon &&
      Math.abs(a.max.x - b.max.x) <= epsilon &&
      Math.abs(a.max.y - b.max.y) <= epsilon
    );
  }
}
