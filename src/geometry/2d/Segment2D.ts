import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import { AABB2D } from "./AABB2D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D line segment-like object with `start` and `end` endpoints. */
export interface Segment2DLike {
  start: Vec2Like;
  end: Vec2Like;
}

/** A read-only 2D line segment-like object with `start` and `end` endpoints. */
export interface ReadonlySegment2D {
  readonly start: ReadonlyVec2;
  readonly end: ReadonlyVec2;
}

/**
 * 2D finite line segment defined by `start` and `end` endpoints.
 */
export class Segment2D implements Segment2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 4;

  /** Frozen zero-length line segment at the origin (`start = (0, 0)`, `end = (0, 0)`). */
  static readonly ZERO: ReadonlySegment2D = /* @__PURE__ */ (() => {
    const s = new Segment2D();
    Object.freeze(s.start);
    Object.freeze(s.end);
    return Object.freeze(s);
  })();

  /** Frozen unit line segment along `+X` (`start = (0, 0)`, `end = (1, 0)`). */
  static readonly UNIT: ReadonlySegment2D = /* @__PURE__ */ (() => {
    const s = new Segment2D({ x: 0, y: 0 }, { x: 1, y: 0 });
    Object.freeze(s.start);
    Object.freeze(s.end);
    return Object.freeze(s);
  })();

  //////// Properties

  readonly start: Vec2;
  readonly end: Vec2;

  //////// Constructor

  /**
   * Creates a new 2D line segment.
   * Defaults to `start = (0, 0)` and `end = (0, 0)`.
   */
  constructor(start?: ReadonlyVec2, end?: ReadonlyVec2) {
    this.start = start ? new Vec2(start.x, start.y) : new Vec2(0, 0);
    this.end = end ? new Vec2(end.x, end.y) : new Vec2(0, 0);
  }

  //////// Public methods

  /** Sets `start` and `end` endpoints. */
  set(start: ReadonlyVec2, end: ReadonlyVec2): this {
    this.start.set(start.x, start.y);
    this.end.set(end.x, end.y);
    return this;
  }

  /** Sets the `start` endpoint components. */
  setStart(x: number, y: number): this {
    this.start.set(x, y);
    return this;
  }

  /** Copies `start` endpoint from `v`. */
  setStartVec(v: ReadonlyVec2): this {
    this.start.copy(v);
    return this;
  }

  /** Sets the `end` endpoint components. */
  setEnd(x: number, y: number): this {
    this.end.set(x, y);
    return this;
  }

  /** Copies `end` endpoint from `v`. */
  setEndVec(v: ReadonlyVec2): this {
    this.end.copy(v);
    return this;
  }

  /** Resets this line segment to `start = (0, 0)` and `end = (0, 0)`. */
  zero(): this {
    this.start.set(0, 0);
    this.end.set(0, 0);
    return this;
  }

  /** Copies `start` and `end` from `s`. */
  copy(s: ReadonlySegment2D): this {
    this.start.set(s.start.x, s.start.y);
    this.end.set(s.end.x, s.end.y);
    return this;
  }

  /** Returns a new `Segment2D` with the same `start` and `end`. */
  clone(): Segment2D {
    return new Segment2D(this.start, this.end);
  }

  /** Reads `[startX, startY, endX, endY]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.start.set(array[offset], array[offset + 1]);
    this.end.set(array[offset + 2], array[offset + 3]);
    return this;
  }

  /** Writes `[startX, startY, endX, endY]` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  toArray(): [number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.start.x, this.start.y, this.end.x, this.end.y];
    }
    out[offset] = this.start.x;
    out[offset + 1] = this.start.y;
    out[offset + 2] = this.end.x;
    out[offset + 3] = this.end.y;
    return out;
  }

  /** Reads `(start.x, start.y, end.x, end.y)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    startXs: ArrayLike<number>,
    startYs: ArrayLike<number>,
    endXs: ArrayLike<number>,
    endYs: ArrayLike<number>,
    index: number,
  ): this {
    this.start.set(startXs[index], startYs[index]);
    this.end.set(endXs[index], endYs[index]);
    return this;
  }

  /** Writes `(start.x, start.y, end.x, end.y)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    startXs: MutableArrayLike<number>,
    startYs: MutableArrayLike<number>,
    endXs: MutableArrayLike<number>,
    endYs: MutableArrayLike<number>,
    index: number,
  ): this {
    startXs[index] = this.start.x;
    startYs[index] = this.start.y;
    endXs[index] = this.end.x;
    endYs[index] = this.end.y;
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the Euclidean length of this line segment. */
  length(): number {
    return Math.hypot(this.end.x - this.start.x, this.end.y - this.start.y);
  }

  /** Returns the squared Euclidean length of this line segment. */
  lengthSq(): number {
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    return dx * dx + dy * dy;
  }

  /** Writes the vector `end - start` into `out`. */
  delta(out = new Vec2()): Vec2 {
    return out.set(this.end.x - this.start.x, this.end.y - this.start.y);
  }

  /** Writes the midpoint `(start + end) / 2` into `out`. */
  getCenter(out = new Vec2()): Vec2 {
    return out.set((this.start.x + this.end.x) * 0.5, (this.start.y + this.end.y) * 0.5);
  }

  /** Writes the unit direction vector from `start` to `end` into `out` (`(0, 0)` if zero-length). */
  getDirection(out = new Vec2()): Vec2 {
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const len = Math.hypot(dx, dy);
    if (len === 0) {
      return out.set(0, 0);
    }
    return out.set(dx / len, dy / len);
  }

  /**
   * Writes the unit left-hand normal `(-dy, dx) / length` into `out` (`(0, 0)` if zero-length).
   */
  getNormal(out = new Vec2()): Vec2 {
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const len = Math.hypot(dx, dy);
    if (len === 0) {
      return out.set(0, 0);
    }
    return out.set(-dy / len, dx / len);
  }

  /** Evaluates the point `start + (end - start) * t` into `out`. */
  at(t: number, out = new Vec2()): Vec2 {
    return out.set(
      this.start.x + (this.end.x - this.start.x) * t,
      this.start.y + (this.end.y - this.start.y) * t,
    );
  }

  //////// Transformations (in-place)

  /** Swaps `start` and `end`. */
  flip(): this {
    const sx = this.start.x;
    const sy = this.start.y;
    this.start.set(this.end.x, this.end.y);
    this.end.set(sx, sy);
    return this;
  }

  /** Translates both endpoints by `offset`. */
  translate(offset: ReadonlyVec2): this {
    this.start.x += offset.x;
    this.start.y += offset.y;
    this.end.x += offset.x;
    this.end.y += offset.y;
    return this;
  }

  /** Scales this line segment around its midpoint by `factor`. */
  scale(factor: number): this {
    const cx = (this.start.x + this.end.x) * 0.5;
    const cy = (this.start.y + this.end.y) * 0.5;
    const hx = (this.end.x - this.start.x) * 0.5 * factor;
    const hy = (this.end.y - this.start.y) * 0.5 * factor;
    this.start.set(cx - hx, cy - hy);
    this.end.set(cx + hx, cy + hy);
    return this;
  }

  /** Transforms both endpoints by a 2D TRS transform `t`. */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);

    const s0x = this.start.x * t.scale.x;
    const s0y = this.start.y * t.scale.y;
    this.start.x = s0x * c - s0y * s + t.position.x;
    this.start.y = s0x * s + s0y * c + t.position.y;

    const e0x = this.end.x * t.scale.x;
    const e0y = this.end.y * t.scale.y;
    this.end.x = e0x * c - e0y * s + t.position.x;
    this.end.y = e0x * s + e0y * c + t.position.y;
    return this;
  }

  /** Transforms both endpoints by a 2D affine 3x3 column-major matrix `m`. */
  transformByMat3(m: ReadonlyMat3): this {
    const sx = this.start.x;
    const sy = this.start.y;
    this.start.x = m.m00 * sx + m.m01 * sy + m.m02;
    this.start.y = m.m10 * sx + m.m11 * sy + m.m12;

    const ex = this.end.x;
    const ey = this.end.y;
    this.end.x = m.m00 * ex + m.m01 * ey + m.m02;
    this.end.y = m.m10 * ex + m.m11 * ey + m.m12;
    return this;
  }

  /** Linearly interpolates `start` and `end` toward `s` by factor `t`. */
  lerp(s: ReadonlySegment2D, t: number): this {
    this.start.x += (s.start.x - this.start.x) * t;
    this.start.y += (s.start.y - this.start.y) * t;
    this.end.x += (s.end.x - this.end.x) * t;
    this.end.y += (s.end.y - this.end.y) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the parameter `t` of the closest point on this segment to `p`.
   * When `clampToSegment` is `true` (default), `t` is clamped to `[0, 1]`.
   * Returns `0` if the line segment has zero length.
   */
  closestPointToPointParameter(p: ReadonlyVec2, clampToSegment = true): number {
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const lenSq = dx * dx + dy * dy;
    if (lenSq === 0) {
      return 0;
    }
    const t = ((p.x - this.start.x) * dx + (p.y - this.start.y) * dy) / lenSq;
    if (clampToSegment) {
      return Math.max(0, Math.min(1, t));
    }
    return t;
  }

  /**
   * Writes the closest point on this segment to `p` into `out`.
   * When `clampToSegment` is `true` (default), clamps to the finite segment `[start, end]`.
   */
  closestPointToPoint(p: ReadonlyVec2, clampToSegment = true, out = new Vec2()): Vec2 {
    const t = this.closestPointToPointParameter(p, clampToSegment);
    return this.at(t, out);
  }

  /** Returns the squared Euclidean distance from this finite line segment to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    const t = this.closestPointToPointParameter(p, true);
    const cx = this.start.x + (this.end.x - this.start.x) * t;
    const cy = this.start.y + (this.end.y - this.start.y) * t;
    const dx = p.x - cx;
    const dy = p.y - cy;
    return dx * dx + dy * dy;
  }

  /** Returns the Euclidean distance from this finite line segment to `p`. */
  distanceToPoint(p: ReadonlyVec2): number {
    return Math.sqrt(this.distanceToPointSq(p));
  }

  /** Writes the farthest endpoint of this segment in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Segment2D.getSupport(this, direction, out);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of this segment into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return Segment2D.getBounds(this, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this line segment strictly equals `s`. */
  equals(s: ReadonlySegment2D): boolean {
    return (
      this.start.x === s.start.x &&
      this.start.y === s.start.y &&
      this.end.x === s.end.x &&
      this.end.y === s.end.y
    );
  }

  /** Returns `true` if `start` and `end` are within `epsilon` of `s`. */
  approxEquals(s: ReadonlySegment2D, epsilon = Segment2D.EPSILON): boolean {
    return (
      Math.abs(this.start.x - s.start.x) <= epsilon &&
      Math.abs(this.start.y - s.start.y) <= epsilon &&
      Math.abs(this.end.x - s.end.x) <= epsilon &&
      Math.abs(this.end.y - s.end.y) <= epsilon
    );
  }

  /** Returns `true` if all `start` and `end` components are finite numbers. */
  isFinite(): boolean {
    return this.start.isFinite() && this.end.isFinite();
  }

  toString(): string {
    return `Segment2D(start=(${this.start.x}, ${this.start.y}), end=(${this.end.x}, ${this.end.y}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `s` into `out`. */
  static from(s: ReadonlySegment2D, out = new Segment2D()): Segment2D {
    return out.copy(s);
  }

  /** Reads `[startX, startY, endX, endY]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Segment2D()): Segment2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[startX, startY, endX, endY]` of `s` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  static toArray(s: ReadonlySegment2D): [number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    s: ReadonlySegment2D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    s: ReadonlySegment2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [s.start.x, s.start.y, s.end.x, s.end.y];
    }
    out[offset] = s.start.x;
    out[offset + 1] = s.start.y;
    out[offset + 2] = s.end.x;
    out[offset + 3] = s.end.y;
    return out;
  }

  /** Reads `(start.x, start.y, end.x, end.y)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    startXs: ArrayLike<number>,
    startYs: ArrayLike<number>,
    endXs: ArrayLike<number>,
    endYs: ArrayLike<number>,
    index: number,
    out = new Segment2D(),
  ): Segment2D {
    return out.fromSoA(startXs, startYs, endXs, endYs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Swaps `start` and `end` of `s` into `out`. */
  static flip(s: ReadonlySegment2D, out = new Segment2D()): Segment2D {
    return out.copy(s).flip();
  }

  /** Translates `s` by `offset` into `out`. */
  static translate(s: ReadonlySegment2D, offset: ReadonlyVec2, out = new Segment2D()): Segment2D {
    return out.copy(s).translate(offset);
  }

  /** Scales `s` around its midpoint by `factor` into `out`. */
  static scale(s: ReadonlySegment2D, factor: number, out = new Segment2D()): Segment2D {
    return out.copy(s).scale(factor);
  }

  /** Transforms `s` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    s: ReadonlySegment2D,
    t: ReadonlyTransform2D,
    out = new Segment2D(),
  ): Segment2D {
    return out.copy(s).transformByTransform2D(t);
  }

  /** Transforms `s` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(s: ReadonlySegment2D, m: ReadonlyMat3, out = new Segment2D()): Segment2D {
    return out.copy(s).transformByMat3(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(
    a: ReadonlySegment2D,
    b: ReadonlySegment2D,
    t: number,
    out = new Segment2D(),
  ): Segment2D {
    const aStartX = a.start.x;
    const aStartY = a.start.y;
    const aEndX = a.end.x;
    const aEndY = a.end.y;
    out.start.x = aStartX + (b.start.x - aStartX) * t;
    out.start.y = aStartY + (b.start.y - aStartY) * t;
    out.end.x = aEndX + (b.end.x - aEndX) * t;
    out.end.y = aEndY + (b.end.y - aEndY) * t;
    return out;
  }

  /** Writes `s.end - s.start` into `out`. */
  static delta(s: ReadonlySegment2D, out = new Vec2()): Vec2 {
    return out.set(s.end.x - s.start.x, s.end.y - s.start.y);
  }

  /** Writes the midpoint of `s` into `out`. */
  static getCenter(s: ReadonlySegment2D, out = new Vec2()): Vec2 {
    return out.set((s.start.x + s.end.x) * 0.5, (s.start.y + s.end.y) * 0.5);
  }

  /** Writes the unit direction vector of `s` into `out` (`(0, 0)` if zero-length). */
  static getDirection(s: ReadonlySegment2D, out = new Vec2()): Vec2 {
    const dx = s.end.x - s.start.x;
    const dy = s.end.y - s.start.y;
    const len = Math.hypot(dx, dy);
    if (len === 0) {
      return out.set(0, 0);
    }
    return out.set(dx / len, dy / len);
  }

  /** Writes the unit left-hand normal of `s` into `out` (`(0, 0)` if zero-length). */
  static getNormal(s: ReadonlySegment2D, out = new Vec2()): Vec2 {
    const dx = s.end.x - s.start.x;
    const dy = s.end.y - s.start.y;
    const len = Math.hypot(dx, dy);
    if (len === 0) {
      return out.set(0, 0);
    }
    return out.set(-dy / len, dx / len);
  }

  /** Evaluates `s.start + (s.end - s.start) * t` into `out`. */
  static at(s: ReadonlySegment2D, t: number, out = new Vec2()): Vec2 {
    return out.set(s.start.x + (s.end.x - s.start.x) * t, s.start.y + (s.end.y - s.start.y) * t);
  }

  /** Writes the closest point on `s` to `p` into `out`. */
  static closestPointToPoint(
    s: ReadonlySegment2D,
    p: ReadonlyVec2,
    clampToSegment = true,
    out = new Vec2(),
  ): Vec2 {
    const t = Segment2D.closestPointToPointParameter(s, p, clampToSegment);
    return Segment2D.at(s, t, out);
  }

  /** Writes the farthest endpoint of `seg` in `direction` (convex support point) into `out`. */
  static getSupport(seg: ReadonlySegment2D, direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    const dx = direction.x;
    const dy = direction.y;
    const dStart = seg.start.x * dx + seg.start.y * dy;
    const dEnd = seg.end.x * dx + seg.end.y * dy;
    if (dEnd > dStart) {
      return out.set(seg.end.x, seg.end.y);
    }
    return out.set(seg.start.x, seg.start.y);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of `s` into `out`. */
  static getBounds(s: ReadonlySegment2D, out = new AABB2D()): AABB2D {
    out.min.set(Math.min(s.start.x, s.end.x), Math.min(s.start.y, s.end.y));
    out.max.set(Math.max(s.start.x, s.end.x), Math.max(s.start.y, s.end.y));
    return out;
  }

  //////// Static scalar & query operations

  /** Returns the Euclidean length of `s`. */
  static length(s: ReadonlySegment2D): number {
    return Math.hypot(s.end.x - s.start.x, s.end.y - s.start.y);
  }

  /** Returns the squared Euclidean length of `s`. */
  static lengthSq(s: ReadonlySegment2D): number {
    const dx = s.end.x - s.start.x;
    const dy = s.end.y - s.start.y;
    return dx * dx + dy * dy;
  }

  /** Returns the parameter `t` of the closest point on `s` to `p`. */
  static closestPointToPointParameter(
    s: ReadonlySegment2D,
    p: ReadonlyVec2,
    clampToSegment = true,
  ): number {
    const dx = s.end.x - s.start.x;
    const dy = s.end.y - s.start.y;
    const lenSq = dx * dx + dy * dy;
    if (lenSq === 0) {
      return 0;
    }
    const t = ((p.x - s.start.x) * dx + (p.y - s.start.y) * dy) / lenSq;
    if (clampToSegment) {
      return Math.max(0, Math.min(1, t));
    }
    return t;
  }

  /** Returns the squared Euclidean distance from finite segment `s` to `p`. */
  static distanceToPointSq(s: ReadonlySegment2D, p: ReadonlyVec2): number {
    const t = Segment2D.closestPointToPointParameter(s, p, true);
    const cx = s.start.x + (s.end.x - s.start.x) * t;
    const cy = s.start.y + (s.end.y - s.start.y) * t;
    const dx = p.x - cx;
    const dy = p.y - cy;
    return dx * dx + dy * dy;
  }

  /** Returns the Euclidean distance from finite segment `s` to `p`. */
  static distanceToPoint(s: ReadonlySegment2D, p: ReadonlyVec2): number {
    return Math.sqrt(Segment2D.distanceToPointSq(s, p));
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlySegment2D, b: ReadonlySegment2D): boolean {
    return (
      a.start.x === b.start.x &&
      a.start.y === b.start.y &&
      a.end.x === b.end.x &&
      a.end.y === b.end.y
    );
  }

  /** Returns `true` if `start` and `end` of `a` and `b` are within `epsilon`. */
  static approxEquals(
    a: ReadonlySegment2D,
    b: ReadonlySegment2D,
    epsilon = Segment2D.EPSILON,
  ): boolean {
    return (
      Math.abs(a.start.x - b.start.x) <= epsilon &&
      Math.abs(a.start.y - b.start.y) <= epsilon &&
      Math.abs(a.end.x - b.end.x) <= epsilon &&
      Math.abs(a.end.y - b.end.y) <= epsilon
    );
  }
}
