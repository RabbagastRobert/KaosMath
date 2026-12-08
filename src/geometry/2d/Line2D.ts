import type { ReadonlyMat3 } from "../../matrix/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../utils.js";
import type { ReadonlyVec2, Vec2Like } from "../../vector/Vec2.js";
import { Vec2 } from "../../vector/Vec2.js";

/** A mutable 2D line segment-like object with `start` and `end` endpoints. */
export interface Line2DLike {
  start: Vec2Like;
  end: Vec2Like;
}

/** A read-only 2D line segment-like object with `start` and `end` endpoints. */
export interface ReadonlyLine2D {
  readonly start: ReadonlyVec2;
  readonly end: ReadonlyVec2;
}

/**
 * 2D finite line segment defined by `start` and `end` endpoints.
 */
export class Line2D implements Line2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = 1e-6;

  /** Frozen zero-length line segment at the origin (`start = (0, 0)`, `end = (0, 0)`). */
  static readonly ZERO: ReadonlyLine2D = (() => {
    const l = new Line2D();
    Object.freeze(l.start);
    Object.freeze(l.end);
    return Object.freeze(l);
  })();

  /** Frozen unit line segment along `+X` (`start = (0, 0)`, `end = (1, 0)`). */
  static readonly UNIT: ReadonlyLine2D = (() => {
    const l = new Line2D({ x: 0, y: 0 }, { x: 1, y: 0 });
    Object.freeze(l.start);
    Object.freeze(l.end);
    return Object.freeze(l);
  })();

  //////// Properties

  start: Vec2;
  end: Vec2;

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

  /** Copies `start` and `end` from `l`. */
  copy(l: ReadonlyLine2D): this {
    this.start.set(l.start.x, l.start.y);
    this.end.set(l.end.x, l.end.y);
    return this;
  }

  /** Returns a new `Line2D` with the same `start` and `end`. */
  clone(): Line2D {
    return new Line2D(this.start, this.end);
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

  /** Linearly interpolates `start` and `end` toward `l` by factor `t`. */
  lerp(l: ReadonlyLine2D, t: number): this {
    this.start.x += (l.start.x - this.start.x) * t;
    this.start.y += (l.start.y - this.start.y) * t;
    this.end.x += (l.end.x - this.end.x) * t;
    this.end.y += (l.end.y - this.end.y) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the parameter `t` of the closest point on this line to `p`.
   * When `clampToLine` is `true` (default), `t` is clamped to `[0, 1]`.
   * Returns `0` if the line segment has zero length.
   */
  closestPointToPointParameter(p: ReadonlyVec2, clampToLine = true): number {
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const lenSq = dx * dx + dy * dy;
    if (lenSq === 0) {
      return 0;
    }
    const t = ((p.x - this.start.x) * dx + (p.y - this.start.y) * dy) / lenSq;
    if (clampToLine) {
      return Math.max(0, Math.min(1, t));
    }
    return t;
  }

  /**
   * Writes the closest point on this line to `p` into `out`.
   * When `clampToLine` is `true` (default), clamps to the finite segment `[start, end]`.
   */
  closestPointToPoint(p: ReadonlyVec2, clampToLine = true, out = new Vec2()): Vec2 {
    const t = this.closestPointToPointParameter(p, clampToLine);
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

  //////// Comparisons & diagnostics

  /** Returns `true` if this line segment strictly equals `l`. */
  equals(l: ReadonlyLine2D): boolean {
    return (
      this.start.x === l.start.x &&
      this.start.y === l.start.y &&
      this.end.x === l.end.x &&
      this.end.y === l.end.y
    );
  }

  /** Returns `true` if `start` and `end` are within `epsilon` of `l`. */
  approxEquals(l: ReadonlyLine2D, epsilon = Line2D.EPSILON): boolean {
    return (
      Math.abs(this.start.x - l.start.x) <= epsilon &&
      Math.abs(this.start.y - l.start.y) <= epsilon &&
      Math.abs(this.end.x - l.end.x) <= epsilon &&
      Math.abs(this.end.y - l.end.y) <= epsilon
    );
  }

  /** Returns `true` if all `start` and `end` components are finite numbers. */
  isFinite(): boolean {
    return this.start.isFinite() && this.end.isFinite();
  }

  toString(): string {
    return `Line2D(start=(${this.start.x}, ${this.start.y}), end=(${this.end.x}, ${this.end.y}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `l` into `out`. */
  static from(l: ReadonlyLine2D, out = new Line2D()): Line2D {
    return out.copy(l);
  }

  /** Reads `[startX, startY, endX, endY]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Line2D()): Line2D {
    return out.fromArray(array, offset);
  }

  /** Reads `(start.x, start.y, end.x, end.y)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    startXs: ArrayLike<number>,
    startYs: ArrayLike<number>,
    endXs: ArrayLike<number>,
    endYs: ArrayLike<number>,
    index: number,
    out = new Line2D(),
  ): Line2D {
    return out.fromSoA(startXs, startYs, endXs, endYs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Swaps `start` and `end` of `l` into `out`. */
  static flip(l: ReadonlyLine2D, out = new Line2D()): Line2D {
    return out.copy(l).flip();
  }

  /** Translates `l` by `offset` into `out`. */
  static translate(l: ReadonlyLine2D, offset: ReadonlyVec2, out = new Line2D()): Line2D {
    return out.copy(l).translate(offset);
  }

  /** Scales `l` around its midpoint by `factor` into `out`. */
  static scale(l: ReadonlyLine2D, factor: number, out = new Line2D()): Line2D {
    return out.copy(l).scale(factor);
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

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyLine2D, b: ReadonlyLine2D, t: number, out = new Line2D()): Line2D {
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

  /** Writes `l.end - l.start` into `out`. */
  static delta(l: ReadonlyLine2D, out = new Vec2()): Vec2 {
    return out.set(l.end.x - l.start.x, l.end.y - l.start.y);
  }

  /** Writes the midpoint of `l` into `out`. */
  static getCenter(l: ReadonlyLine2D, out = new Vec2()): Vec2 {
    return out.set((l.start.x + l.end.x) * 0.5, (l.start.y + l.end.y) * 0.5);
  }

  /** Writes the unit direction vector of `l` into `out` (`(0, 0)` if zero-length). */
  static getDirection(l: ReadonlyLine2D, out = new Vec2()): Vec2 {
    const dx = l.end.x - l.start.x;
    const dy = l.end.y - l.start.y;
    const len = Math.hypot(dx, dy);
    if (len === 0) {
      return out.set(0, 0);
    }
    return out.set(dx / len, dy / len);
  }

  /** Writes the unit left-hand normal of `l` into `out` (`(0, 0)` if zero-length). */
  static getNormal(l: ReadonlyLine2D, out = new Vec2()): Vec2 {
    const dx = l.end.x - l.start.x;
    const dy = l.end.y - l.start.y;
    const len = Math.hypot(dx, dy);
    if (len === 0) {
      return out.set(0, 0);
    }
    return out.set(-dy / len, dx / len);
  }

  /** Evaluates `l.start + (l.end - l.start) * t` into `out`. */
  static at(l: ReadonlyLine2D, t: number, out = new Vec2()): Vec2 {
    return out.set(l.start.x + (l.end.x - l.start.x) * t, l.start.y + (l.end.y - l.start.y) * t);
  }

  /** Writes the closest point on `l` to `p` into `out`. */
  static closestPointToPoint(
    l: ReadonlyLine2D,
    p: ReadonlyVec2,
    clampToLine = true,
    out = new Vec2(),
  ): Vec2 {
    const t = Line2D.closestPointToPointParameter(l, p, clampToLine);
    return Line2D.at(l, t, out);
  }

  //////// Static scalar & query operations

  /** Returns the Euclidean length of `l`. */
  static length(l: ReadonlyLine2D): number {
    return Math.hypot(l.end.x - l.start.x, l.end.y - l.start.y);
  }

  /** Returns the squared Euclidean length of `l`. */
  static lengthSq(l: ReadonlyLine2D): number {
    const dx = l.end.x - l.start.x;
    const dy = l.end.y - l.start.y;
    return dx * dx + dy * dy;
  }

  /** Returns the parameter `t` of the closest point on `l` to `p`. */
  static closestPointToPointParameter(
    l: ReadonlyLine2D,
    p: ReadonlyVec2,
    clampToLine = true,
  ): number {
    const dx = l.end.x - l.start.x;
    const dy = l.end.y - l.start.y;
    const lenSq = dx * dx + dy * dy;
    if (lenSq === 0) {
      return 0;
    }
    const t = ((p.x - l.start.x) * dx + (p.y - l.start.y) * dy) / lenSq;
    if (clampToLine) {
      return Math.max(0, Math.min(1, t));
    }
    return t;
  }

  /** Returns the squared Euclidean distance from finite segment `l` to `p`. */
  static distanceToPointSq(l: ReadonlyLine2D, p: ReadonlyVec2): number {
    const t = Line2D.closestPointToPointParameter(l, p, true);
    const cx = l.start.x + (l.end.x - l.start.x) * t;
    const cy = l.start.y + (l.end.y - l.start.y) * t;
    const dx = p.x - cx;
    const dy = p.y - cy;
    return dx * dx + dy * dy;
  }

  /** Returns the Euclidean distance from finite segment `l` to `p`. */
  static distanceToPoint(l: ReadonlyLine2D, p: ReadonlyVec2): number {
    return Math.sqrt(Line2D.distanceToPointSq(l, p));
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyLine2D, b: ReadonlyLine2D): boolean {
    return (
      a.start.x === b.start.x &&
      a.start.y === b.start.y &&
      a.end.x === b.end.x &&
      a.end.y === b.end.y
    );
  }

  /** Returns `true` if `start` and `end` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyLine2D, b: ReadonlyLine2D, epsilon = Line2D.EPSILON): boolean {
    return (
      Math.abs(a.start.x - b.start.x) <= epsilon &&
      Math.abs(a.start.y - b.start.y) <= epsilon &&
      Math.abs(a.end.x - b.end.x) <= epsilon &&
      Math.abs(a.end.y - b.end.y) <= epsilon
    );
  }
}
