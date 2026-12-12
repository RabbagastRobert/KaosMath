import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import type { ReadonlySegment3D } from "./Segment3D.js";
import { Segment3D } from "./Segment3D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D infinite line-like object with `origin` and `direction`. */
export interface Line3DLike {
  origin: Vec3Like;
  direction: Vec3Like;
}

/** A read-only 3D infinite line-like object with `origin` and `direction`. */
export interface ReadonlyLine3D {
  readonly origin: ReadonlyVec3;
  readonly direction: ReadonlyVec3;
}

/**
 * 3D infinite line defined by an `origin` point and a `direction` vector (`origin + direction * t`, `t ∈ (-∞, +∞)`).
 *
 * Right-handed, Y-up. Most distance and intersection queries work for any non-zero `direction`,
 * though a unit-length `direction` (see `normalize()`) makes parameter `t` equal to signed arc length.
 */
export class Line3D implements Line3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 6;

  /** Frozen infinite line through the origin along `+X` (`origin = (0, 0, 0)`, `direction = (1, 0, 0)`). */
  static readonly UNIT_X: ReadonlyLine3D = /* @__PURE__ */ (() => {
    const l = new Line3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
    Object.freeze(l.origin);
    Object.freeze(l.direction);
    return Object.freeze(l);
  })();

  /** Frozen infinite line through the origin along `+Y` (`origin = (0, 0, 0)`, `direction = (0, 1, 0)`). */
  static readonly UNIT_Y: ReadonlyLine3D = /* @__PURE__ */ (() => {
    const l = new Line3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
    Object.freeze(l.origin);
    Object.freeze(l.direction);
    return Object.freeze(l);
  })();

  /** Frozen infinite line through the origin along `+Z` (`origin = (0, 0, 0)`, `direction = (0, 0, 1)`). */
  static readonly UNIT_Z: ReadonlyLine3D = /* @__PURE__ */ (() => {
    const l = new Line3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    Object.freeze(l.origin);
    Object.freeze(l.direction);
    return Object.freeze(l);
  })();

  //////// Properties

  readonly origin: Vec3;
  readonly direction: Vec3;

  //////// Constructor

  /**
   * Creates a new 3D infinite line.
   * Defaults to `origin = (0, 0, 0)` and `direction = (1, 0, 0)`.
   */
  constructor(origin?: ReadonlyVec3, direction?: ReadonlyVec3) {
    this.origin = origin ? new Vec3(origin.x, origin.y, origin.z) : new Vec3(0, 0, 0);
    this.direction = direction
      ? new Vec3(direction.x, direction.y, direction.z)
      : new Vec3(1, 0, 0);
  }

  //////// Public methods

  /** Sets `origin` and `direction`. */
  set(origin: ReadonlyVec3, direction: ReadonlyVec3): this {
    this.origin.set(origin.x, origin.y, origin.z);
    this.direction.set(direction.x, direction.y, direction.z);
    return this;
  }

  /** Sets `origin` components. */
  setOrigin(x: number, y: number, z: number): this {
    this.origin.set(x, y, z);
    return this;
  }

  /** Copies `origin` from `v`. */
  setOriginVec(v: ReadonlyVec3): this {
    this.origin.copy(v);
    return this;
  }

  /** Sets `direction` components. */
  setDirection(x: number, y: number, z: number): this {
    this.direction.set(x, y, z);
    return this;
  }

  /** Copies `direction` from `v`. */
  setDirectionVec(v: ReadonlyVec3): this {
    this.direction.copy(v);
    return this;
  }

  /** Sets `origin` to `a` and computes a unit `direction` pointing from `a` toward `b`. */
  fromPoints(a: ReadonlyVec3, b: ReadonlyVec3): this {
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const dz = b.z - a.z;
    this.origin.set(a.x, a.y, a.z);
    const len = Math.hypot(dx, dy, dz);
    if (len > 0) {
      const invLen = 1 / len;
      this.direction.set(dx * invLen, dy * invLen, dz * invLen);
    } else {
      this.direction.set(0, 0, 0);
    }
    return this;
  }

  /** Sets this infinite line from a finite `Segment3D` (`origin = segment.start`, unit `direction` along the segment). */
  fromSegment(segment: ReadonlySegment3D): this {
    this.origin.set(segment.start.x, segment.start.y, segment.start.z);
    Segment3D.getDirection(segment, this.direction);
    return this;
  }

  /** Extracts a finite `Segment3D` from `at(t0)` to `at(t1)` into `out`. */
  toSegment(t0 = 0, t1 = 1, out = new Segment3D()): Segment3D {
    out.start.set(
      this.origin.x + this.direction.x * t0,
      this.origin.y + this.direction.y * t0,
      this.origin.z + this.direction.z * t0,
    );
    out.end.set(
      this.origin.x + this.direction.x * t1,
      this.origin.y + this.direction.y * t1,
      this.origin.z + this.direction.z * t1,
    );
    return out;
  }

  /** Copies `origin` and `direction` from `l`. */
  copy(l: ReadonlyLine3D): this {
    this.origin.set(l.origin.x, l.origin.y, l.origin.z);
    this.direction.set(l.direction.x, l.direction.y, l.direction.z);
    return this;
  }

  /** Returns a new `Line3D` with the same `origin` and `direction`. */
  clone(): Line3D {
    return new Line3D(this.origin, this.direction);
  }

  /** Reads `[ox, oy, oz, dx, dy, dz]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.origin.set(array[offset], array[offset + 1], array[offset + 2]);
    this.direction.set(array[offset + 3], array[offset + 4], array[offset + 5]);
    return this;
  }

  /** Writes `[ox, oy, oz, dx, dy, dz]` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  toArray(): [number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.origin.x,
        this.origin.y,
        this.origin.z,
        this.direction.x,
        this.direction.y,
        this.direction.z,
      ];
    }
    out[offset] = this.origin.x;
    out[offset + 1] = this.origin.y;
    out[offset + 2] = this.origin.z;
    out[offset + 3] = this.direction.x;
    out[offset + 4] = this.direction.y;
    out[offset + 5] = this.direction.z;
    return out;
  }

  /** Reads `(origin.x, origin.y, origin.z, direction.x, direction.y, direction.z)` from separate SoA buffers at `index`. */
  fromSoA(
    originXs: ArrayLike<number>,
    originYs: ArrayLike<number>,
    originZs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    dirZs: ArrayLike<number>,
    index: number,
  ): this {
    this.origin.set(originXs[index], originYs[index], originZs[index]);
    this.direction.set(dirXs[index], dirYs[index], dirZs[index]);
    return this;
  }

  /** Writes `(origin.x, origin.y, origin.z, direction.x, direction.y, direction.z)` into separate SoA buffers at `index`. */
  toSoA(
    originXs: MutableArrayLike<number>,
    originYs: MutableArrayLike<number>,
    originZs: MutableArrayLike<number>,
    dirXs: MutableArrayLike<number>,
    dirYs: MutableArrayLike<number>,
    dirZs: MutableArrayLike<number>,
    index: number,
  ): this {
    originXs[index] = this.origin.x;
    originYs[index] = this.origin.y;
    originZs[index] = this.origin.z;
    dirXs[index] = this.direction.x;
    dirYs[index] = this.direction.y;
    dirZs[index] = this.direction.z;
    return this;
  }

  //////// Transformations (in-place)

  /** Normalizes `direction` to unit length (no-op if zero-length). */
  normalize(): this {
    const len = Math.hypot(this.direction.x, this.direction.y, this.direction.z);
    if (len > 0) {
      const invLen = 1 / len;
      this.direction.x *= invLen;
      this.direction.y *= invLen;
      this.direction.z *= invLen;
    }
    return this;
  }

  /** Negates `direction`. */
  flip(): this {
    this.direction.x = 0 - this.direction.x;
    this.direction.y = 0 - this.direction.y;
    this.direction.z = 0 - this.direction.z;
    return this;
  }

  /** Advances `origin` along `direction` by `t`. */
  recast(t: number): this {
    this.origin.x += this.direction.x * t;
    this.origin.y += this.direction.y * t;
    this.origin.z += this.direction.z * t;
    return this;
  }

  /** Translates `origin` by `offset`. */
  translate(offset: ReadonlyVec3): this {
    this.origin.x += offset.x;
    this.origin.y += offset.y;
    this.origin.z += offset.z;
    return this;
  }

  /**
   * Transforms this line by a 3D TRS transform `t`.
   * Transforms `origin` as a point and `direction` as a direction vector (re-normalized).
   */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;

    const ovx = this.origin.x * t.scale.x;
    const ovy = this.origin.y * t.scale.y;
    const ovz = this.origin.z * t.scale.z;
    const otx = 2 * (qy * ovz - qz * ovy);
    const oty = 2 * (qz * ovx - qx * ovz);
    const otz = 2 * (qx * ovy - qy * ovx);
    this.origin.x = ovx + qw * otx + (qy * otz - qz * oty) + t.position.x;
    this.origin.y = ovy + qw * oty + (qz * otx - qx * otz) + t.position.y;
    this.origin.z = ovz + qw * otz + (qx * oty - qy * otx) + t.position.z;

    const dvx = this.direction.x * t.scale.x;
    const dvy = this.direction.y * t.scale.y;
    const dvz = this.direction.z * t.scale.z;
    const dtx = 2 * (qy * dvz - qz * dvy);
    const dty = 2 * (qz * dvx - qx * dvz);
    const dtz = 2 * (qx * dvy - qy * dvx);
    this.direction.x = dvx + qw * dtx + (qy * dtz - qz * dty);
    this.direction.y = dvy + qw * dty + (qz * dtx - qx * dtz);
    this.direction.z = dvz + qw * dtz + (qx * dty - qy * dtx);
    return this.normalize();
  }

  /**
   * Transforms this line by a 3D affine 4x4 column-major matrix `m`.
   * Transforms `origin` as a point and `direction` by the upper-left 3x3 submatrix (re-normalized).
   */
  transformByMat4(m: ReadonlyMat4): this {
    const ox = this.origin.x;
    const oy = this.origin.y;
    const oz = this.origin.z;
    this.origin.x = m.m00 * ox + m.m01 * oy + m.m02 * oz + m.m03;
    this.origin.y = m.m10 * ox + m.m11 * oy + m.m12 * oz + m.m13;
    this.origin.z = m.m20 * ox + m.m21 * oy + m.m22 * oz + m.m23;

    const dx = this.direction.x;
    const dy = this.direction.y;
    const dz = this.direction.z;
    this.direction.x = m.m00 * dx + m.m01 * dy + m.m02 * dz;
    this.direction.y = m.m10 * dx + m.m11 * dy + m.m12 * dz;
    this.direction.z = m.m20 * dx + m.m21 * dy + m.m22 * dz;
    return this.normalize();
  }

  //////// Spatial queries

  /** Evaluates the point `origin + direction * t` into `out`. */
  at(t: number, out = new Vec3()): Vec3 {
    return out.set(
      this.origin.x + this.direction.x * t,
      this.origin.y + this.direction.y * t,
      this.origin.z + this.direction.z * t,
    );
  }

  /**
   * Returns the parameter `t` of the closest point on this infinite line to `p`.
   * Returns `0` if `direction` is zero-length.
   */
  closestPointToPointParameter(p: ReadonlyVec3): number {
    return Line3D.closestPointToPointParameter(this, p);
  }

  /**
   * Writes the closest point on this infinite line to `p` into `out`.
   * Works for any non-zero `direction` (need not be unit-length).
   */
  closestPointToPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Line3D.closestPointToPoint(this, p, out);
  }

  /** Returns the squared Euclidean distance from this infinite line to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Line3D.distanceToPointSq(this, p);
  }

  /** Returns the Euclidean distance from this infinite line to `p`. */
  distanceToPoint(p: ReadonlyVec3): number {
    return Math.sqrt(Line3D.distanceToPointSq(this, p));
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this line strictly equals `l`. */
  equals(l: ReadonlyLine3D): boolean {
    return (
      this.origin.x === l.origin.x &&
      this.origin.y === l.origin.y &&
      this.origin.z === l.origin.z &&
      this.direction.x === l.direction.x &&
      this.direction.y === l.direction.y &&
      this.direction.z === l.direction.z
    );
  }

  /** Returns `true` if `origin` and `direction` are within `epsilon` of `l`. */
  approxEquals(l: ReadonlyLine3D, epsilon = Line3D.EPSILON): boolean {
    return (
      Math.abs(this.origin.x - l.origin.x) <= epsilon &&
      Math.abs(this.origin.y - l.origin.y) <= epsilon &&
      Math.abs(this.origin.z - l.origin.z) <= epsilon &&
      Math.abs(this.direction.x - l.direction.x) <= epsilon &&
      Math.abs(this.direction.y - l.direction.y) <= epsilon &&
      Math.abs(this.direction.z - l.direction.z) <= epsilon
    );
  }

  /** Returns `true` if all `origin` and `direction` components are finite numbers. */
  isFinite(): boolean {
    return this.origin.isFinite() && this.direction.isFinite();
  }

  toString(): string {
    return `Line3D(origin=(${this.origin.x}, ${this.origin.y}, ${this.origin.z}), direction=(${this.direction.x}, ${this.direction.y}, ${this.direction.z}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `l` into `out`. */
  static from(l: ReadonlyLine3D, out = new Line3D()): Line3D {
    return out.copy(l);
  }

  /** Creates a line passing through `a` and `b` (`origin = a`, unit `direction` toward `b`) into `out`. */
  static fromPoints(a: ReadonlyVec3, b: ReadonlyVec3, out = new Line3D()): Line3D {
    return out.fromPoints(a, b);
  }

  /** Creates an infinite line from a finite `Segment3D` into `out`. */
  static fromSegment(segment: ReadonlySegment3D, out = new Line3D()): Line3D {
    return out.fromSegment(segment);
  }

  /** Extracts a finite `Segment3D` from `l` between parameters `t0` and `t1` into `out`. */
  static toSegment(l: ReadonlyLine3D, t0 = 0, t1 = 1, out = new Segment3D()): Segment3D {
    out.start.set(
      l.origin.x + l.direction.x * t0,
      l.origin.y + l.direction.y * t0,
      l.origin.z + l.direction.z * t0,
    );
    out.end.set(
      l.origin.x + l.direction.x * t1,
      l.origin.y + l.direction.y * t1,
      l.origin.z + l.direction.z * t1,
    );
    return out;
  }

  /** Reads `[ox, oy, oz, dx, dy, dz]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Line3D()): Line3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[ox, oy, oz, dx, dy, dz]` of `l` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  static toArray(l: ReadonlyLine3D): [number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(l: ReadonlyLine3D, out: T, offset?: number): T;
  static toArray(
    l: ReadonlyLine3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [l.origin.x, l.origin.y, l.origin.z, l.direction.x, l.direction.y, l.direction.z];
    }
    out[offset] = l.origin.x;
    out[offset + 1] = l.origin.y;
    out[offset + 2] = l.origin.z;
    out[offset + 3] = l.direction.x;
    out[offset + 4] = l.direction.y;
    out[offset + 5] = l.direction.z;
    return out;
  }

  /** Reads `(origin, direction)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    originXs: ArrayLike<number>,
    originYs: ArrayLike<number>,
    originZs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    dirZs: ArrayLike<number>,
    index: number,
    out = new Line3D(),
  ): Line3D {
    return out.fromSoA(originXs, originYs, originZs, dirXs, dirYs, dirZs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Normalizes `l`'s direction into `out`. */
  static normalize(l: ReadonlyLine3D, out = new Line3D()): Line3D {
    return out.copy(l).normalize();
  }

  /** Negates `l`'s direction into `out`. */
  static flip(l: ReadonlyLine3D, out = new Line3D()): Line3D {
    return out.copy(l).flip();
  }

  /** Advances `l`'s origin along its direction by `t` into `out`. */
  static recast(l: ReadonlyLine3D, t: number, out = new Line3D()): Line3D {
    return out.copy(l).recast(t);
  }

  /** Translates `l` by `offset` into `out`. */
  static translate(l: ReadonlyLine3D, offset: ReadonlyVec3, out = new Line3D()): Line3D {
    return out.copy(l).translate(offset);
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

  /** Evaluates `l.origin + l.direction * t` into `out`. */
  static at(l: ReadonlyLine3D, t: number, out = new Vec3()): Vec3 {
    return out.set(
      l.origin.x + l.direction.x * t,
      l.origin.y + l.direction.y * t,
      l.origin.z + l.direction.z * t,
    );
  }

  /** Writes the closest point on infinite line `l` to `p` into `out`. */
  static closestPointToPoint(l: ReadonlyLine3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const t = Line3D.closestPointToPointParameter(l, p);
    return out.set(
      l.origin.x + l.direction.x * t,
      l.origin.y + l.direction.y * t,
      l.origin.z + l.direction.z * t,
    );
  }

  //////// Static scalar & query operations

  /** Returns the parameter `t` of the closest point on infinite line `l` to `p`. */
  static closestPointToPointParameter(l: ReadonlyLine3D, p: ReadonlyVec3): number {
    const dx = l.direction.x;
    const dy = l.direction.y;
    const dz = l.direction.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    if (lenSq === 0) {
      return 0;
    }
    return ((p.x - l.origin.x) * dx + (p.y - l.origin.y) * dy + (p.z - l.origin.z) * dz) / lenSq;
  }

  /** Returns the squared Euclidean distance from infinite line `l` to `p`. */
  static distanceToPointSq(l: ReadonlyLine3D, p: ReadonlyVec3): number {
    const t = Line3D.closestPointToPointParameter(l, p);
    const cx = l.origin.x + l.direction.x * t;
    const cy = l.origin.y + l.direction.y * t;
    const cz = l.origin.z + l.direction.z * t;
    const dx = p.x - cx;
    const dy = p.y - cy;
    const dz = p.z - cz;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns the Euclidean distance from infinite line `l` to `p`. */
  static distanceToPoint(l: ReadonlyLine3D, p: ReadonlyVec3): number {
    return Math.sqrt(Line3D.distanceToPointSq(l, p));
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyLine3D, b: ReadonlyLine3D): boolean {
    return (
      a.origin.x === b.origin.x &&
      a.origin.y === b.origin.y &&
      a.origin.z === b.origin.z &&
      a.direction.x === b.direction.x &&
      a.direction.y === b.direction.y &&
      a.direction.z === b.direction.z
    );
  }

  /** Returns `true` if `origin` and `direction` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyLine3D, b: ReadonlyLine3D, epsilon = Line3D.EPSILON): boolean {
    return (
      Math.abs(a.origin.x - b.origin.x) <= epsilon &&
      Math.abs(a.origin.y - b.origin.y) <= epsilon &&
      Math.abs(a.origin.z - b.origin.z) <= epsilon &&
      Math.abs(a.direction.x - b.direction.x) <= epsilon &&
      Math.abs(a.direction.y - b.direction.y) <= epsilon &&
      Math.abs(a.direction.z - b.direction.z) <= epsilon
    );
  }
}
