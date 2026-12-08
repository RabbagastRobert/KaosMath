import type { ReadonlyMat4 } from "../../matrix/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../utils.js";
import type { ReadonlyVec3, Vec3Like } from "../../vector/Vec3.js";
import { Vec3 } from "../../vector/Vec3.js";

/** A mutable 3D line segment-like object with `start` and `end` endpoints. */
export interface Line3DLike {
  start: Vec3Like;
  end: Vec3Like;
}

/** A read-only 3D line segment-like object with `start` and `end` endpoints. */
export interface ReadonlyLine3D {
  readonly start: ReadonlyVec3;
  readonly end: ReadonlyVec3;
}

/**
 * 3D finite line segment defined by `start` and `end` endpoints (right-handed, Y-up).
 */
export class Line3D implements Line3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = 1e-6;

  /** Frozen zero-length line segment at the origin (`start = (0, 0, 0)`, `end = (0, 0, 0)`). */
  static readonly ZERO: ReadonlyLine3D = (() => {
    const l = new Line3D();
    Object.freeze(l.start);
    Object.freeze(l.end);
    return Object.freeze(l);
  })();

  /** Frozen unit line segment along `+X` (`start = (0, 0, 0)`, `end = (1, 0, 0)`). */
  static readonly UNIT: ReadonlyLine3D = (() => {
    const l = new Line3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
    Object.freeze(l.start);
    Object.freeze(l.end);
    return Object.freeze(l);
  })();

  //////// Properties

  start: Vec3;
  end: Vec3;

  //////// Constructor

  /**
   * Creates a new 3D line segment.
   * Defaults to `start = (0, 0, 0)` and `end = (0, 0, 0)`.
   */
  constructor(start?: ReadonlyVec3, end?: ReadonlyVec3) {
    this.start = start ? new Vec3(start.x, start.y, start.z) : new Vec3(0, 0, 0);
    this.end = end ? new Vec3(end.x, end.y, end.z) : new Vec3(0, 0, 0);
  }

  //////// Public methods

  /** Sets `start` and `end` endpoints. */
  set(start: ReadonlyVec3, end: ReadonlyVec3): this {
    this.start.set(start.x, start.y, start.z);
    this.end.set(end.x, end.y, end.z);
    return this;
  }

  /** Sets the `start` endpoint components. */
  setStart(x: number, y: number, z: number): this {
    this.start.set(x, y, z);
    return this;
  }

  /** Copies `start` endpoint from `v`. */
  setStartVec(v: ReadonlyVec3): this {
    this.start.copy(v);
    return this;
  }

  /** Sets the `end` endpoint components. */
  setEnd(x: number, y: number, z: number): this {
    this.end.set(x, y, z);
    return this;
  }

  /** Copies `end` endpoint from `v`. */
  setEndVec(v: ReadonlyVec3): this {
    this.end.copy(v);
    return this;
  }

  /** Resets this line segment to `start = (0, 0, 0)` and `end = (0, 0, 0)`. */
  zero(): this {
    this.start.set(0, 0, 0);
    this.end.set(0, 0, 0);
    return this;
  }

  /** Copies `start` and `end` from `l`. */
  copy(l: ReadonlyLine3D): this {
    this.start.set(l.start.x, l.start.y, l.start.z);
    this.end.set(l.end.x, l.end.y, l.end.z);
    return this;
  }

  /** Returns a new `Line3D` with the same `start` and `end`. */
  clone(): Line3D {
    return new Line3D(this.start, this.end);
  }

  /** Reads `[startX, startY, startZ, endX, endY, endZ]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.start.set(array[offset], array[offset + 1], array[offset + 2]);
    this.end.set(array[offset + 3], array[offset + 4], array[offset + 5]);
    return this;
  }

  /** Writes `[startX, startY, startZ, endX, endY, endZ]` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  toArray(): [number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.start.x, this.start.y, this.start.z, this.end.x, this.end.y, this.end.z];
    }
    out[offset] = this.start.x;
    out[offset + 1] = this.start.y;
    out[offset + 2] = this.start.z;
    out[offset + 3] = this.end.x;
    out[offset + 4] = this.end.y;
    out[offset + 5] = this.end.z;
    return out;
  }

  /** Reads `(start.x, start.y, start.z, end.x, end.y, end.z)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    startXs: ArrayLike<number>,
    startYs: ArrayLike<number>,
    startZs: ArrayLike<number>,
    endXs: ArrayLike<number>,
    endYs: ArrayLike<number>,
    endZs: ArrayLike<number>,
    index: number,
  ): this {
    this.start.set(startXs[index], startYs[index], startZs[index]);
    this.end.set(endXs[index], endYs[index], endZs[index]);
    return this;
  }

  /** Writes `(start.x, start.y, start.z, end.x, end.y, end.z)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    startXs: MutableArrayLike<number>,
    startYs: MutableArrayLike<number>,
    startZs: MutableArrayLike<number>,
    endXs: MutableArrayLike<number>,
    endYs: MutableArrayLike<number>,
    endZs: MutableArrayLike<number>,
    index: number,
  ): this {
    startXs[index] = this.start.x;
    startYs[index] = this.start.y;
    startZs[index] = this.start.z;
    endXs[index] = this.end.x;
    endYs[index] = this.end.y;
    endZs[index] = this.end.z;
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the Euclidean length of this line segment. */
  length(): number {
    return Math.hypot(
      this.end.x - this.start.x,
      this.end.y - this.start.y,
      this.end.z - this.start.z,
    );
  }

  /** Returns the squared Euclidean length of this line segment. */
  lengthSq(): number {
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const dz = this.end.z - this.start.z;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Writes the vector `end - start` into `out`. */
  delta(out = new Vec3()): Vec3 {
    return out.set(this.end.x - this.start.x, this.end.y - this.start.y, this.end.z - this.start.z);
  }

  /** Writes the midpoint `(start + end) / 2` into `out`. */
  getCenter(out = new Vec3()): Vec3 {
    return out.set(
      (this.start.x + this.end.x) * 0.5,
      (this.start.y + this.end.y) * 0.5,
      (this.start.z + this.end.z) * 0.5,
    );
  }

  /** Writes the unit direction vector from `start` to `end` into `out` (`(0, 0, 0)` if zero-length). */
  getDirection(out = new Vec3()): Vec3 {
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const dz = this.end.z - this.start.z;
    const len = Math.hypot(dx, dy, dz);
    if (len === 0) {
      return out.set(0, 0, 0);
    }
    return out.set(dx / len, dy / len, dz / len);
  }

  /** Evaluates the point `start + (end - start) * t` into `out`. */
  at(t: number, out = new Vec3()): Vec3 {
    return out.set(
      this.start.x + (this.end.x - this.start.x) * t,
      this.start.y + (this.end.y - this.start.y) * t,
      this.start.z + (this.end.z - this.start.z) * t,
    );
  }

  //////// Transformations (in-place)

  /** Swaps `start` and `end`. */
  flip(): this {
    const sx = this.start.x;
    const sy = this.start.y;
    const sz = this.start.z;
    this.start.set(this.end.x, this.end.y, this.end.z);
    this.end.set(sx, sy, sz);
    return this;
  }

  /** Translates both endpoints by `offset`. */
  translate(offset: ReadonlyVec3): this {
    this.start.x += offset.x;
    this.start.y += offset.y;
    this.start.z += offset.z;
    this.end.x += offset.x;
    this.end.y += offset.y;
    this.end.z += offset.z;
    return this;
  }

  /** Scales this line segment around its midpoint by `factor`. */
  scale(factor: number): this {
    const cx = (this.start.x + this.end.x) * 0.5;
    const cy = (this.start.y + this.end.y) * 0.5;
    const cz = (this.start.z + this.end.z) * 0.5;
    const hx = (this.end.x - this.start.x) * 0.5 * factor;
    const hy = (this.end.y - this.start.y) * 0.5 * factor;
    const hz = (this.end.z - this.start.z) * 0.5 * factor;
    this.start.set(cx - hx, cy - hy, cz - hz);
    this.end.set(cx + hx, cy + hy, cz + hz);
    return this;
  }

  /** Transforms both endpoints by a 3D TRS transform `t`. */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;

    const svx = this.start.x * t.scale.x;
    const svy = this.start.y * t.scale.y;
    const svz = this.start.z * t.scale.z;
    const stx = 2 * (qy * svz - qz * svy);
    const sty = 2 * (qz * svx - qx * svz);
    const stz = 2 * (qx * svy - qy * svx);
    this.start.x = svx + qw * stx + (qy * stz - qz * sty) + t.position.x;
    this.start.y = svy + qw * sty + (qz * stx - qx * stz) + t.position.y;
    this.start.z = svz + qw * stz + (qx * sty - qy * stx) + t.position.z;

    const evx = this.end.x * t.scale.x;
    const evy = this.end.y * t.scale.y;
    const evz = this.end.z * t.scale.z;
    const etx = 2 * (qy * evz - qz * evy);
    const ety = 2 * (qz * evx - qx * evz);
    const etz = 2 * (qx * evy - qy * evx);
    this.end.x = evx + qw * etx + (qy * etz - qz * ety) + t.position.x;
    this.end.y = evy + qw * ety + (qz * etx - qx * etz) + t.position.y;
    this.end.z = evz + qw * etz + (qx * ety - qy * etx) + t.position.z;
    return this;
  }

  /** Transforms both endpoints by a 3D affine 4x4 column-major matrix `m`. */
  transformByMat4(m: ReadonlyMat4): this {
    const sx = this.start.x;
    const sy = this.start.y;
    const sz = this.start.z;
    this.start.x = m.m00 * sx + m.m01 * sy + m.m02 * sz + m.m03;
    this.start.y = m.m10 * sx + m.m11 * sy + m.m12 * sz + m.m13;
    this.start.z = m.m20 * sx + m.m21 * sy + m.m22 * sz + m.m23;

    const ex = this.end.x;
    const ey = this.end.y;
    const ez = this.end.z;
    this.end.x = m.m00 * ex + m.m01 * ey + m.m02 * ez + m.m03;
    this.end.y = m.m10 * ex + m.m11 * ey + m.m12 * ez + m.m13;
    this.end.z = m.m20 * ex + m.m21 * ey + m.m22 * ez + m.m23;
    return this;
  }

  /** Linearly interpolates `start` and `end` toward `l` by factor `t`. */
  lerp(l: ReadonlyLine3D, t: number): this {
    this.start.x += (l.start.x - this.start.x) * t;
    this.start.y += (l.start.y - this.start.y) * t;
    this.start.z += (l.start.z - this.start.z) * t;
    this.end.x += (l.end.x - this.end.x) * t;
    this.end.y += (l.end.y - this.end.y) * t;
    this.end.z += (l.end.z - this.end.z) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the parameter `t` of the closest point on this line to `p`.
   * When `clampToLine` is `true` (default), `t` is clamped to `[0, 1]`.
   * Returns `0` if the line segment has zero length.
   */
  closestPointToPointParameter(p: ReadonlyVec3, clampToLine = true): number {
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const dz = this.end.z - this.start.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    if (lenSq === 0) {
      return 0;
    }
    const t =
      ((p.x - this.start.x) * dx + (p.y - this.start.y) * dy + (p.z - this.start.z) * dz) / lenSq;
    if (clampToLine) {
      return Math.max(0, Math.min(1, t));
    }
    return t;
  }

  /**
   * Writes the closest point on this line to `p` into `out`.
   * When `clampToLine` is `true` (default), clamps to the finite segment `[start, end]`.
   */
  closestPointToPoint(p: ReadonlyVec3, clampToLine = true, out = new Vec3()): Vec3 {
    const t = this.closestPointToPointParameter(p, clampToLine);
    return this.at(t, out);
  }

  /** Returns the squared Euclidean distance from this finite line segment to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    const t = this.closestPointToPointParameter(p, true);
    const cx = this.start.x + (this.end.x - this.start.x) * t;
    const cy = this.start.y + (this.end.y - this.start.y) * t;
    const cz = this.start.z + (this.end.z - this.start.z) * t;
    const dx = p.x - cx;
    const dy = p.y - cy;
    const dz = p.z - cz;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns the Euclidean distance from this finite line segment to `p`. */
  distanceToPoint(p: ReadonlyVec3): number {
    return Math.sqrt(this.distanceToPointSq(p));
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this line segment strictly equals `l`. */
  equals(l: ReadonlyLine3D): boolean {
    return (
      this.start.x === l.start.x &&
      this.start.y === l.start.y &&
      this.start.z === l.start.z &&
      this.end.x === l.end.x &&
      this.end.y === l.end.y &&
      this.end.z === l.end.z
    );
  }

  /** Returns `true` if `start` and `end` are within `epsilon` of `l`. */
  approxEquals(l: ReadonlyLine3D, epsilon = Line3D.EPSILON): boolean {
    return (
      Math.abs(this.start.x - l.start.x) <= epsilon &&
      Math.abs(this.start.y - l.start.y) <= epsilon &&
      Math.abs(this.start.z - l.start.z) <= epsilon &&
      Math.abs(this.end.x - l.end.x) <= epsilon &&
      Math.abs(this.end.y - l.end.y) <= epsilon &&
      Math.abs(this.end.z - l.end.z) <= epsilon
    );
  }

  /** Returns `true` if all `start` and `end` components are finite numbers. */
  isFinite(): boolean {
    return this.start.isFinite() && this.end.isFinite();
  }

  toString(): string {
    return `Line3D(start=(${this.start.x}, ${this.start.y}, ${this.start.z}), end=(${this.end.x}, ${this.end.y}, ${this.end.z}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `l` into `out`. */
  static from(l: ReadonlyLine3D, out = new Line3D()): Line3D {
    return out.copy(l);
  }

  /** Reads `[startX, startY, startZ, endX, endY, endZ]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Line3D()): Line3D {
    return out.fromArray(array, offset);
  }

  /** Reads `(start.x, start.y, start.z, end.x, end.y, end.z)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    startXs: ArrayLike<number>,
    startYs: ArrayLike<number>,
    startZs: ArrayLike<number>,
    endXs: ArrayLike<number>,
    endYs: ArrayLike<number>,
    endZs: ArrayLike<number>,
    index: number,
    out = new Line3D(),
  ): Line3D {
    return out.fromSoA(startXs, startYs, startZs, endXs, endYs, endZs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Swaps `start` and `end` of `l` into `out`. */
  static flip(l: ReadonlyLine3D, out = new Line3D()): Line3D {
    return out.copy(l).flip();
  }

  /** Translates `l` by `offset` into `out`. */
  static translate(l: ReadonlyLine3D, offset: ReadonlyVec3, out = new Line3D()): Line3D {
    return out.copy(l).translate(offset);
  }

  /** Scales `l` around its midpoint by `factor` into `out`. */
  static scale(l: ReadonlyLine3D, factor: number, out = new Line3D()): Line3D {
    return out.copy(l).scale(factor);
  }

  /** Transforms `l` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    l: ReadonlyLine3D,
    t: ReadonlyTransform3D,
    out = new Line3D(),
  ): Line3D {
    return out.copy(l).transformByTransform3D(t);
  }

  /** Transforms `l` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(l: ReadonlyLine3D, m: ReadonlyMat4, out = new Line3D()): Line3D {
    return out.copy(l).transformByMat4(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyLine3D, b: ReadonlyLine3D, t: number, out = new Line3D()): Line3D {
    const aStartX = a.start.x;
    const aStartY = a.start.y;
    const aStartZ = a.start.z;
    const aEndX = a.end.x;
    const aEndY = a.end.y;
    const aEndZ = a.end.z;
    out.start.x = aStartX + (b.start.x - aStartX) * t;
    out.start.y = aStartY + (b.start.y - aStartY) * t;
    out.start.z = aStartZ + (b.start.z - aStartZ) * t;
    out.end.x = aEndX + (b.end.x - aEndX) * t;
    out.end.y = aEndY + (b.end.y - aEndY) * t;
    out.end.z = aEndZ + (b.end.z - aEndZ) * t;
    return out;
  }

  /** Writes `l.end - l.start` into `out`. */
  static delta(l: ReadonlyLine3D, out = new Vec3()): Vec3 {
    return out.set(l.end.x - l.start.x, l.end.y - l.start.y, l.end.z - l.start.z);
  }

  /** Writes the midpoint of `l` into `out`. */
  static getCenter(l: ReadonlyLine3D, out = new Vec3()): Vec3 {
    return out.set(
      (l.start.x + l.end.x) * 0.5,
      (l.start.y + l.end.y) * 0.5,
      (l.start.z + l.end.z) * 0.5,
    );
  }

  /** Writes the unit direction vector of `l` into `out` (`(0, 0, 0)` if zero-length). */
  static getDirection(l: ReadonlyLine3D, out = new Vec3()): Vec3 {
    const dx = l.end.x - l.start.x;
    const dy = l.end.y - l.start.y;
    const dz = l.end.z - l.start.z;
    const len = Math.hypot(dx, dy, dz);
    if (len === 0) {
      return out.set(0, 0, 0);
    }
    return out.set(dx / len, dy / len, dz / len);
  }

  /** Evaluates `l.start + (l.end - l.start) * t` into `out`. */
  static at(l: ReadonlyLine3D, t: number, out = new Vec3()): Vec3 {
    return out.set(
      l.start.x + (l.end.x - l.start.x) * t,
      l.start.y + (l.end.y - l.start.y) * t,
      l.start.z + (l.end.z - l.start.z) * t,
    );
  }

  /** Writes the closest point on `l` to `p` into `out`. */
  static closestPointToPoint(
    l: ReadonlyLine3D,
    p: ReadonlyVec3,
    clampToLine = true,
    out = new Vec3(),
  ): Vec3 {
    const t = Line3D.closestPointToPointParameter(l, p, clampToLine);
    return Line3D.at(l, t, out);
  }

  //////// Static scalar & query operations

  /** Returns the Euclidean length of `l`. */
  static length(l: ReadonlyLine3D): number {
    return Math.hypot(l.end.x - l.start.x, l.end.y - l.start.y, l.end.z - l.start.z);
  }

  /** Returns the squared Euclidean length of `l`. */
  static lengthSq(l: ReadonlyLine3D): number {
    const dx = l.end.x - l.start.x;
    const dy = l.end.y - l.start.y;
    const dz = l.end.z - l.start.z;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns the parameter `t` of the closest point on `l` to `p`. */
  static closestPointToPointParameter(
    l: ReadonlyLine3D,
    p: ReadonlyVec3,
    clampToLine = true,
  ): number {
    const dx = l.end.x - l.start.x;
    const dy = l.end.y - l.start.y;
    const dz = l.end.z - l.start.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    if (lenSq === 0) {
      return 0;
    }
    const t = ((p.x - l.start.x) * dx + (p.y - l.start.y) * dy + (p.z - l.start.z) * dz) / lenSq;
    if (clampToLine) {
      return Math.max(0, Math.min(1, t));
    }
    return t;
  }

  /** Returns the squared Euclidean distance from finite segment `l` to `p`. */
  static distanceToPointSq(l: ReadonlyLine3D, p: ReadonlyVec3): number {
    const t = Line3D.closestPointToPointParameter(l, p, true);
    const cx = l.start.x + (l.end.x - l.start.x) * t;
    const cy = l.start.y + (l.end.y - l.start.y) * t;
    const cz = l.start.z + (l.end.z - l.start.z) * t;
    const dx = p.x - cx;
    const dy = p.y - cy;
    const dz = p.z - cz;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns the Euclidean distance from finite segment `l` to `p`. */
  static distanceToPoint(l: ReadonlyLine3D, p: ReadonlyVec3): number {
    return Math.sqrt(Line3D.distanceToPointSq(l, p));
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyLine3D, b: ReadonlyLine3D): boolean {
    return (
      a.start.x === b.start.x &&
      a.start.y === b.start.y &&
      a.start.z === b.start.z &&
      a.end.x === b.end.x &&
      a.end.y === b.end.y &&
      a.end.z === b.end.z
    );
  }

  /** Returns `true` if `start` and `end` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyLine3D, b: ReadonlyLine3D, epsilon = Line3D.EPSILON): boolean {
    return (
      Math.abs(a.start.x - b.start.x) <= epsilon &&
      Math.abs(a.start.y - b.start.y) <= epsilon &&
      Math.abs(a.start.z - b.start.z) <= epsilon &&
      Math.abs(a.end.x - b.end.x) <= epsilon &&
      Math.abs(a.end.y - b.end.y) <= epsilon &&
      Math.abs(a.end.z - b.end.z) <= epsilon
    );
  }
}
