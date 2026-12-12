import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { AABB3D } from "./AABB3D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D line segment-like object with `start` and `end` endpoints. */
export interface Segment3DLike {
  start: Vec3Like;
  end: Vec3Like;
}

/** A read-only 3D line segment-like object with `start` and `end` endpoints. */
export interface ReadonlySegment3D {
  readonly start: ReadonlyVec3;
  readonly end: ReadonlyVec3;
}

/**
 * 3D finite line segment defined by `start` and `end` endpoints (right-handed, Y-up).
 */
export class Segment3D implements Segment3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 6;

  /** Frozen zero-length line segment at the origin (`start = (0, 0, 0)`, `end = (0, 0, 0)`). */
  static readonly ZERO: ReadonlySegment3D = /* @__PURE__ */ (() => {
    const s = new Segment3D();
    Object.freeze(s.start);
    Object.freeze(s.end);
    return Object.freeze(s);
  })();

  /** Frozen unit line segment along `+X` (`start = (0, 0, 0)`, `end = (1, 0, 0)`). */
  static readonly UNIT: ReadonlySegment3D = /* @__PURE__ */ (() => {
    const s = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
    Object.freeze(s.start);
    Object.freeze(s.end);
    return Object.freeze(s);
  })();

  //////// Properties

  readonly start: Vec3;
  readonly end: Vec3;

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

  /** Copies `start` and `end` from `s`. */
  copy(s: ReadonlySegment3D): this {
    this.start.set(s.start.x, s.start.y, s.start.z);
    this.end.set(s.end.x, s.end.y, s.end.z);
    return this;
  }

  /** Returns a new `Segment3D` with the same `start` and `end`. */
  clone(): Segment3D {
    return new Segment3D(this.start, this.end);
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

  /** Linearly interpolates `start` and `end` toward `s` by factor `t`. */
  lerp(s: ReadonlySegment3D, t: number): this {
    this.start.x += (s.start.x - this.start.x) * t;
    this.start.y += (s.start.y - this.start.y) * t;
    this.start.z += (s.start.z - this.start.z) * t;
    this.end.x += (s.end.x - this.end.x) * t;
    this.end.y += (s.end.y - this.end.y) * t;
    this.end.z += (s.end.z - this.end.z) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the parameter `t` of the closest point on this segment to `p`.
   * When `clampToSegment` is `true` (default), `t` is clamped to `[0, 1]`.
   * Returns `0` if the line segment has zero length.
   */
  closestPointToPointParameter(p: ReadonlyVec3, clampToSegment = true): number {
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const dz = this.end.z - this.start.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    if (lenSq === 0) {
      return 0;
    }
    const t =
      ((p.x - this.start.x) * dx + (p.y - this.start.y) * dy + (p.z - this.start.z) * dz) / lenSq;
    if (clampToSegment) {
      return Math.max(0, Math.min(1, t));
    }
    return t;
  }

  /**
   * Writes the closest point on this segment to `p` into `out`.
   * When `clampToSegment` is `true` (default), clamps to the finite segment `[start, end]`.
   */
  closestPointToPoint(p: ReadonlyVec3, clampToSegment = true, out = new Vec3()): Vec3 {
    const t = this.closestPointToPointParameter(p, clampToSegment);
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

  /** Writes the farthest endpoint of this segment in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Segment3D.getSupport(this, direction, out);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of this segment into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return Segment3D.getBounds(this, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this line segment strictly equals `s`. */
  equals(s: ReadonlySegment3D): boolean {
    return (
      this.start.x === s.start.x &&
      this.start.y === s.start.y &&
      this.start.z === s.start.z &&
      this.end.x === s.end.x &&
      this.end.y === s.end.y &&
      this.end.z === s.end.z
    );
  }

  /** Returns `true` if `start` and `end` are within `epsilon` of `s`. */
  approxEquals(s: ReadonlySegment3D, epsilon = Segment3D.EPSILON): boolean {
    return (
      Math.abs(this.start.x - s.start.x) <= epsilon &&
      Math.abs(this.start.y - s.start.y) <= epsilon &&
      Math.abs(this.start.z - s.start.z) <= epsilon &&
      Math.abs(this.end.x - s.end.x) <= epsilon &&
      Math.abs(this.end.y - s.end.y) <= epsilon &&
      Math.abs(this.end.z - s.end.z) <= epsilon
    );
  }

  /** Returns `true` if all `start` and `end` components are finite numbers. */
  isFinite(): boolean {
    return this.start.isFinite() && this.end.isFinite();
  }

  toString(): string {
    return `Segment3D(start=(${this.start.x}, ${this.start.y}, ${this.start.z}), end=(${this.end.x}, ${this.end.y}, ${this.end.z}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `s` into `out`. */
  static from(s: ReadonlySegment3D, out = new Segment3D()): Segment3D {
    return out.copy(s);
  }

  /** Reads `[startX, startY, startZ, endX, endY, endZ]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Segment3D()): Segment3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[startX, startY, startZ, endX, endY, endZ]` of `s` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  static toArray(s: ReadonlySegment3D): [number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    s: ReadonlySegment3D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    s: ReadonlySegment3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [s.start.x, s.start.y, s.start.z, s.end.x, s.end.y, s.end.z];
    }
    out[offset] = s.start.x;
    out[offset + 1] = s.start.y;
    out[offset + 2] = s.start.z;
    out[offset + 3] = s.end.x;
    out[offset + 4] = s.end.y;
    out[offset + 5] = s.end.z;
    return out;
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
    out = new Segment3D(),
  ): Segment3D {
    return out.fromSoA(startXs, startYs, startZs, endXs, endYs, endZs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Swaps `start` and `end` of `s` into `out`. */
  static flip(s: ReadonlySegment3D, out = new Segment3D()): Segment3D {
    return out.copy(s).flip();
  }

  /** Translates `s` by `offset` into `out`. */
  static translate(s: ReadonlySegment3D, offset: ReadonlyVec3, out = new Segment3D()): Segment3D {
    return out.copy(s).translate(offset);
  }

  /** Scales `s` around its midpoint by `factor` into `out`. */
  static scale(s: ReadonlySegment3D, factor: number, out = new Segment3D()): Segment3D {
    return out.copy(s).scale(factor);
  }

  /** Transforms `s` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    s: ReadonlySegment3D,
    t: ReadonlyTransform3D,
    out = new Segment3D(),
  ): Segment3D {
    return out.copy(s).transformByTransform3D(t);
  }

  /** Transforms `s` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(s: ReadonlySegment3D, m: ReadonlyMat4, out = new Segment3D()): Segment3D {
    return out.copy(s).transformByMat4(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(
    a: ReadonlySegment3D,
    b: ReadonlySegment3D,
    t: number,
    out = new Segment3D(),
  ): Segment3D {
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

  /** Writes `s.end - s.start` into `out`. */
  static delta(s: ReadonlySegment3D, out = new Vec3()): Vec3 {
    return out.set(s.end.x - s.start.x, s.end.y - s.start.y, s.end.z - s.start.z);
  }

  /** Writes the midpoint of `s` into `out`. */
  static getCenter(s: ReadonlySegment3D, out = new Vec3()): Vec3 {
    return out.set(
      (s.start.x + s.end.x) * 0.5,
      (s.start.y + s.end.y) * 0.5,
      (s.start.z + s.end.z) * 0.5,
    );
  }

  /** Writes the unit direction vector of `s` into `out` (`(0, 0, 0)` if zero-length). */
  static getDirection(s: ReadonlySegment3D, out = new Vec3()): Vec3 {
    const dx = s.end.x - s.start.x;
    const dy = s.end.y - s.start.y;
    const dz = s.end.z - s.start.z;
    const len = Math.hypot(dx, dy, dz);
    if (len === 0) {
      return out.set(0, 0, 0);
    }
    return out.set(dx / len, dy / len, dz / len);
  }

  /** Evaluates `s.start + (s.end - s.start) * t` into `out`. */
  static at(s: ReadonlySegment3D, t: number, out = new Vec3()): Vec3 {
    return out.set(
      s.start.x + (s.end.x - s.start.x) * t,
      s.start.y + (s.end.y - s.start.y) * t,
      s.start.z + (s.end.z - s.start.z) * t,
    );
  }

  /** Writes the closest point on `s` to `p` into `out`. */
  static closestPointToPoint(
    s: ReadonlySegment3D,
    p: ReadonlyVec3,
    clampToSegment = true,
    out = new Vec3(),
  ): Vec3 {
    const t = Segment3D.closestPointToPointParameter(s, p, clampToSegment);
    return Segment3D.at(s, t, out);
  }

  /** Writes the farthest endpoint of `seg` in `direction` (convex support point) into `out`. */
  static getSupport(seg: ReadonlySegment3D, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    const dStart = seg.start.x * dx + seg.start.y * dy + seg.start.z * dz;
    const dEnd = seg.end.x * dx + seg.end.y * dy + seg.end.z * dz;
    if (dEnd > dStart) {
      return out.set(seg.end.x, seg.end.y, seg.end.z);
    }
    return out.set(seg.start.x, seg.start.y, seg.start.z);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of `s` into `out`. */
  static getBounds(s: ReadonlySegment3D, out = new AABB3D()): AABB3D {
    out.min.set(
      Math.min(s.start.x, s.end.x),
      Math.min(s.start.y, s.end.y),
      Math.min(s.start.z, s.end.z),
    );
    out.max.set(
      Math.max(s.start.x, s.end.x),
      Math.max(s.start.y, s.end.y),
      Math.max(s.start.z, s.end.z),
    );
    return out;
  }

  //////// Static scalar & query operations

  /** Returns the Euclidean length of `s`. */
  static length(s: ReadonlySegment3D): number {
    return Math.hypot(s.end.x - s.start.x, s.end.y - s.start.y, s.end.z - s.start.z);
  }

  /** Returns the squared Euclidean length of `s`. */
  static lengthSq(s: ReadonlySegment3D): number {
    const dx = s.end.x - s.start.x;
    const dy = s.end.y - s.start.y;
    const dz = s.end.z - s.start.z;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns the parameter `t` of the closest point on `s` to `p`. */
  static closestPointToPointParameter(
    s: ReadonlySegment3D,
    p: ReadonlyVec3,
    clampToSegment = true,
  ): number {
    const dx = s.end.x - s.start.x;
    const dy = s.end.y - s.start.y;
    const dz = s.end.z - s.start.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    if (lenSq === 0) {
      return 0;
    }
    const t = ((p.x - s.start.x) * dx + (p.y - s.start.y) * dy + (p.z - s.start.z) * dz) / lenSq;
    if (clampToSegment) {
      return Math.max(0, Math.min(1, t));
    }
    return t;
  }

  /** Returns the squared Euclidean distance from finite segment `s` to `p`. */
  static distanceToPointSq(s: ReadonlySegment3D, p: ReadonlyVec3): number {
    const t = Segment3D.closestPointToPointParameter(s, p, true);
    const cx = s.start.x + (s.end.x - s.start.x) * t;
    const cy = s.start.y + (s.end.y - s.start.y) * t;
    const cz = s.start.z + (s.end.z - s.start.z) * t;
    const dx = p.x - cx;
    const dy = p.y - cy;
    const dz = p.z - cz;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns the Euclidean distance from finite segment `s` to `p`. */
  static distanceToPoint(s: ReadonlySegment3D, p: ReadonlyVec3): number {
    return Math.sqrt(Segment3D.distanceToPointSq(s, p));
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlySegment3D, b: ReadonlySegment3D): boolean {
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
  static approxEquals(
    a: ReadonlySegment3D,
    b: ReadonlySegment3D,
    epsilon = Segment3D.EPSILON,
  ): boolean {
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
