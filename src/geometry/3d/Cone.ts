import { maxSingularValue3x3 } from "../../core/_internal.js";
import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { AABB3D } from "./AABB3D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D oriented cone-like object with `apex`, `direction`, `height`, and `radius`. */
export interface ConeLike {
  apex: Vec3Like;
  direction: Vec3Like;
  height: number;
  radius: number;
}

/** A read-only 3D oriented cone-like object with `apex`, `direction`, `height`, and `radius`. */
export interface ReadonlyCone {
  readonly apex: ReadonlyVec3;
  readonly direction: ReadonlyVec3;
  readonly height: number;
  readonly radius: number;
}

const ONE_THIRD_PI = Math.PI / 3;

/**
 * 3D oriented circular cone defined by `apex`, unit `direction` (from apex toward base center),
 * `height`, and base `radius` (right-handed, Y-up).
 *
 * A negative `height` or `radius` represents an empty cone (see `makeEmpty()` / `isEmpty()`).
 */
export class Cone implements ConeLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 8;

  /** Frozen zero-size cone at the origin (`apex = (0, 0, 0)`, `direction = (0, -1, 0)`, `height = 0`, `radius = 0`). */
  static readonly ZERO: ReadonlyCone = /* @__PURE__ */ (() => {
    const c = new Cone();
    Object.freeze(c.apex);
    Object.freeze(c.direction);
    return Object.freeze(c);
  })();

  /** Frozen unit upright cone (`apex = (0, 1, 0)`, `direction = (0, -1, 0)`, `height = 1`, `radius = 1`). */
  static readonly UNIT: ReadonlyCone = /* @__PURE__ */ (() => {
    const c = new Cone({ x: 0, y: 1, z: 0 }, { x: 0, y: -1, z: 0 }, 1, 1);
    Object.freeze(c.apex);
    Object.freeze(c.direction);
    return Object.freeze(c);
  })();

  //////// Properties

  readonly apex: Vec3;
  readonly direction: Vec3;
  height: number;
  radius: number;

  //////// Constructor

  /**
   * Creates a new 3D oriented cone.
   * Defaults to `apex = (0, 0, 0)`, `direction = (0, -1, 0)`, `height = 0`, and `radius = 0`.
   */
  constructor(apex?: ReadonlyVec3, direction?: ReadonlyVec3, height = 0, radius = 0) {
    this.apex = apex ? new Vec3(apex.x, apex.y, apex.z) : new Vec3(0, 0, 0);
    this.direction = direction
      ? new Vec3(direction.x, direction.y, direction.z)
      : new Vec3(0, -1, 0);
    this.height = height;
    this.radius = radius;
  }

  //////// Public methods

  /** Sets `apex`, `direction`, `height`, and `radius`. */
  set(apex: ReadonlyVec3, direction: ReadonlyVec3, height: number, radius: number): this {
    this.apex.set(apex.x, apex.y, apex.z);
    this.direction.set(direction.x, direction.y, direction.z);
    this.height = height;
    this.radius = radius;
    return this;
  }

  /** Sets the `apex` components. */
  setApex(x: number, y: number, z: number): this {
    this.apex.set(x, y, z);
    return this;
  }

  /** Copies `apex` from `v`. */
  setApexVec(v: ReadonlyVec3): this {
    this.apex.copy(v);
    return this;
  }

  /** Sets the `direction` components. */
  setDirection(x: number, y: number, z: number): this {
    this.direction.set(x, y, z);
    return this;
  }

  /** Copies `direction` from `v`. */
  setDirectionVec(v: ReadonlyVec3): this {
    this.direction.copy(v);
    return this;
  }

  /** Normalizes `direction` to unit length (defaults to `(0, -1, 0)` if zero-length). */
  normalizeDirection(): this {
    const len = Math.hypot(this.direction.x, this.direction.y, this.direction.z);
    if (len === 0) {
      this.direction.set(0, -1, 0);
    } else {
      const inv = 1 / len;
      this.direction.set(this.direction.x * inv, this.direction.y * inv, this.direction.z * inv);
    }
    return this;
  }

  /** Sets the height. */
  setHeight(height: number): this {
    this.height = height;
    return this;
  }

  /** Sets the base radius. */
  setRadius(radius: number): this {
    this.radius = radius;
    return this;
  }

  /** Resets this cone to `apex = (0, 0, 0)`, `direction = (0, -1, 0)`, `height = 0`, `radius = 0`. */
  zero(): this {
    this.apex.set(0, 0, 0);
    this.direction.set(0, -1, 0);
    this.height = 0;
    this.radius = 0;
    return this;
  }

  /** Resets this cone to the empty state (`height = -1`, `radius = -1`). */
  makeEmpty(): this {
    this.apex.set(0, 0, 0);
    this.direction.set(0, -1, 0);
    this.height = -1;
    this.radius = -1;
    return this;
  }

  /** Copies `apex`, `direction`, `height`, and `radius` from `c`. */
  copy(c: ReadonlyCone): this {
    this.apex.set(c.apex.x, c.apex.y, c.apex.z);
    this.direction.set(c.direction.x, c.direction.y, c.direction.z);
    this.height = c.height;
    this.radius = c.radius;
    return this;
  }

  /** Returns a new `Cone` with the same properties. */
  clone(): Cone {
    return new Cone(this.apex, this.direction, this.height, this.radius);
  }

  /** Reads `[ax, ay, az, dx, dy, dz, height, radius]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.apex.set(array[offset], array[offset + 1], array[offset + 2]);
    this.direction.set(array[offset + 3], array[offset + 4], array[offset + 5]);
    this.height = array[offset + 6];
    this.radius = array[offset + 7];
    return this;
  }

  /** Writes `[ax, ay, az, dx, dy, dz, height, radius]` into an interleaved array/TypedArray starting at `offset`, or returns an 8-element tuple. */
  toArray(): [number, number, number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.apex.x,
        this.apex.y,
        this.apex.z,
        this.direction.x,
        this.direction.y,
        this.direction.z,
        this.height,
        this.radius,
      ];
    }
    out[offset] = this.apex.x;
    out[offset + 1] = this.apex.y;
    out[offset + 2] = this.apex.z;
    out[offset + 3] = this.direction.x;
    out[offset + 4] = this.direction.y;
    out[offset + 5] = this.direction.z;
    out[offset + 6] = this.height;
    out[offset + 7] = this.radius;
    return out;
  }

  /** Reads cone components from structure-of-arrays (SoA) buffers at `index`. */
  fromSoA(
    apexXs: ArrayLike<number>,
    apexYs: ArrayLike<number>,
    apexZs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    dirZs: ArrayLike<number>,
    heights: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
  ): this {
    this.apex.set(apexXs[index], apexYs[index], apexZs[index]);
    this.direction.set(dirXs[index], dirYs[index], dirZs[index]);
    this.height = heights[index];
    this.radius = radii[index];
    return this;
  }

  /** Writes cone components into structure-of-arrays (SoA) buffers at `index`. */
  toSoA(
    apexXs: MutableArrayLike<number>,
    apexYs: MutableArrayLike<number>,
    apexZs: MutableArrayLike<number>,
    dirXs: MutableArrayLike<number>,
    dirYs: MutableArrayLike<number>,
    dirZs: MutableArrayLike<number>,
    heights: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    index: number,
  ): this {
    apexXs[index] = this.apex.x;
    apexYs[index] = this.apex.y;
    apexZs[index] = this.apex.z;
    dirXs[index] = this.direction.x;
    dirYs[index] = this.direction.y;
    dirZs[index] = this.direction.z;
    heights[index] = this.height;
    radii[index] = this.radius;
    return this;
  }

  //////// Construction helpers

  /**
   * Sets this cone from `apex`, `direction` (normalized internally), `height`, and cone `halfAngle`
   * (radians in `[0, π/2)`), computing `radius = height * tan(halfAngle)`.
   */
  fromHalfAngle(
    apex: ReadonlyVec3,
    direction: ReadonlyVec3,
    height: number,
    halfAngle: number,
  ): this {
    const len = Math.hypot(direction.x, direction.y, direction.z);
    const inv = len > 0 ? 1 / len : 0;
    const dx = len > 0 ? direction.x * inv : 0;
    const dy = len > 0 ? direction.y * inv : -1;
    const dz = len > 0 ? direction.z * inv : 0;
    this.apex.set(apex.x, apex.y, apex.z);
    this.direction.set(dx, dy, dz);
    this.height = height;
    this.radius = height < 0 ? -1 : height * Math.tan(halfAngle);
    return this;
  }

  /**
   * Sets this cone from `apex`, `baseCenter`, and base `radius`, computing `direction` and `height`.
   */
  fromApexBaseCenter(apex: ReadonlyVec3, baseCenter: ReadonlyVec3, radius: number): this {
    const dx = baseCenter.x - apex.x;
    const dy = baseCenter.y - apex.y;
    const dz = baseCenter.z - apex.z;
    const len = Math.hypot(dx, dy, dz);
    this.apex.set(apex.x, apex.y, apex.z);
    if (len === 0) {
      this.direction.set(0, -1, 0);
      this.height = 0;
    } else {
      const inv = 1 / len;
      this.direction.set(dx * inv, dy * inv, dz * inv);
      this.height = len;
    }
    this.radius = radius;
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the cone half-angle `atan2(radius, height)` in radians (`0` if empty). */
  halfAngle(): number {
    return this.isEmpty() ? 0 : Math.atan2(this.radius, this.height);
  }

  /** Returns the slant height `hypot(radius, height)` (`0` if empty). */
  slantHeight(): number {
    return this.isEmpty() ? 0 : Math.hypot(this.radius, this.height);
  }

  /** Returns the area of the circular base `π * radius^2` (`0` if empty). */
  baseArea(): number {
    return this.isEmpty() ? 0 : Math.PI * this.radius * this.radius;
  }

  /** Returns the lateral (curved) surface area `π * radius * slantHeight` (`0` if empty). */
  lateralArea(): number {
    return this.isEmpty() ? 0 : Math.PI * this.radius * Math.hypot(this.radius, this.height);
  }

  /** Returns the total surface area `π * radius * (radius + slantHeight)` (`0` if empty). */
  surfaceArea(): number {
    return this.isEmpty()
      ? 0
      : Math.PI * this.radius * (this.radius + Math.hypot(this.radius, this.height));
  }

  /** Returns the volume `(1/3) * π * radius^2 * height` (`0` if empty). */
  volume(): number {
    return this.isEmpty() ? 0 : ONE_THIRD_PI * this.radius * this.radius * this.height;
  }

  /** Writes the base center `apex + direction * height` into `out` (`apex` if empty). */
  getBaseCenter(out = new Vec3()): Vec3 {
    return Cone.getBaseCenter(this, out);
  }

  /** Writes the solid cone centroid `apex + direction * (0.75 * height)` into `out` (`apex` if empty). */
  getCentroid(out = new Vec3()): Vec3 {
    return Cone.getCentroid(this, out);
  }

  /** Writes the exact tight axis-aligned bounding `AABB3D` of this cone into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return Cone.getBounds(this, out);
  }

  //////// Transformations (in-place)

  /** Translates `apex` by `offset`. No-op if empty. */
  translate(offset: ReadonlyVec3): this {
    if (this.isEmpty()) {
      return this;
    }
    this.apex.x += offset.x;
    this.apex.y += offset.y;
    this.apex.z += offset.z;
    return this;
  }

  /** Scales `height` and `radius` uniformly around `apex` by `Math.abs(factor)`. No-op if empty. */
  scale(factor: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const f = Math.abs(factor);
    this.height *= f;
    this.radius *= f;
    return this;
  }

  /**
   * Transforms this cone by a 3D TRS transform `t`.
   * Transforms `apex`, rotates/scales `direction` and `height`, and scales `radius` by the max
   * perpendicular scale factor. No-op if empty.
   */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    if (this.isEmpty()) {
      return this;
    }
    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;

    const x2 = qx + qx;
    const y2 = qy + qy;
    const z2 = qz + qz;
    const xx = qx * x2;
    const xy = qx * y2;
    const xz = qx * z2;
    const yy = qy * y2;
    const yz = qy * z2;
    const zz = qz * z2;
    const wx = qw * x2;
    const wy = qw * y2;
    const wz = qw * z2;

    const sx = t.scale.x;
    const sy = t.scale.y;
    const sz = t.scale.z;

    const m00 = (1 - (yy + zz)) * sx;
    const m10 = (xy + wz) * sx;
    const m20 = (xz - wy) * sx;
    const m01 = (xy - wz) * sy;
    const m11 = (1 - (xx + zz)) * sy;
    const m21 = (yz + wx) * sy;
    const m02 = (xz + wy) * sz;
    const m12 = (yz - wx) * sz;
    const m22 = (1 - (xx + yy)) * sz;

    const ax = this.apex.x;
    const ay = this.apex.y;
    const az = this.apex.z;
    this.apex.x = m00 * ax + m01 * ay + m02 * az + t.position.x;
    this.apex.y = m10 * ax + m11 * ay + m12 * az + t.position.y;
    this.apex.z = m20 * ax + m21 * ay + m22 * az + t.position.z;

    const dLen = Math.hypot(this.direction.x, this.direction.y, this.direction.z);
    const dInv = dLen > 0 ? 1 / dLen : 0;
    const udx = dLen > 0 ? this.direction.x * dInv : 0;
    const udy = dLen > 0 ? this.direction.y * dInv : -1;
    const udz = dLen > 0 ? this.direction.z * dInv : 0;
    const tdx = m00 * udx + m01 * udy + m02 * udz;
    const tdy = m10 * udx + m11 * udy + m12 * udz;
    const tdz = m20 * udx + m21 * udy + m22 * udz;
    const dirLen = Math.hypot(tdx, tdy, tdz);
    if (dirLen > 0) {
      const inv = 1 / dirLen;
      this.direction.set(tdx * inv, tdy * inv, tdz * inv);
    }
    this.height *= dirLen;
    this.radius *= Math.max(Math.abs(sx), Math.abs(sy), Math.abs(sz));
    return this;
  }

  /**
   * Transforms this cone by a 3D affine 4x4 column-major matrix `m`.
   * Transforms `apex` and axis, and scales `radius` by `sigma_max` of the upper-left 3x3 linear part
   * (guaranteed enclosing even under shear). No-op if empty.
   */
  transformByMat4(m: ReadonlyMat4): this {
    if (this.isEmpty()) {
      return this;
    }
    const ax = this.apex.x;
    const ay = this.apex.y;
    const az = this.apex.z;
    this.apex.x = m.m00 * ax + m.m01 * ay + m.m02 * az + m.m03;
    this.apex.y = m.m10 * ax + m.m11 * ay + m.m12 * az + m.m13;
    this.apex.z = m.m20 * ax + m.m21 * ay + m.m22 * az + m.m23;

    const dLen = Math.hypot(this.direction.x, this.direction.y, this.direction.z);
    const dInv = dLen > 0 ? 1 / dLen : 0;
    const udx = dLen > 0 ? this.direction.x * dInv : 0;
    const udy = dLen > 0 ? this.direction.y * dInv : -1;
    const udz = dLen > 0 ? this.direction.z * dInv : 0;
    const tdx = m.m00 * udx + m.m01 * udy + m.m02 * udz;
    const tdy = m.m10 * udx + m.m11 * udy + m.m12 * udz;
    const tdz = m.m20 * udx + m.m21 * udy + m.m22 * udz;
    const dirLen = Math.hypot(tdx, tdy, tdz);
    if (dirLen > 0) {
      const inv = 1 / dirLen;
      this.direction.set(tdx * inv, tdy * inv, tdz * inv);
    }
    this.height *= dirLen;

    this.radius *= maxSingularValue3x3(
      m.m00,
      m.m10,
      m.m20,
      m.m01,
      m.m11,
      m.m21,
      m.m02,
      m.m12,
      m.m22,
    );
    return this;
  }

  /** Linearly interpolates `apex`, `direction` (normalized), `height`, and `radius` toward `c` by `t`. */
  lerp(c: ReadonlyCone, t: number): this {
    this.apex.x += (c.apex.x - this.apex.x) * t;
    this.apex.y += (c.apex.y - this.apex.y) * t;
    this.apex.z += (c.apex.z - this.apex.z) * t;
    this.direction.x += (c.direction.x - this.direction.x) * t;
    this.direction.y += (c.direction.y - this.direction.y) * t;
    this.direction.z += (c.direction.z - this.direction.z) * t;
    this.normalizeDirection();
    this.height += (c.height - this.height) * t;
    this.radius += (c.radius - this.radius) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the signed Euclidean distance from this cone's surface to `p`:
   * negative inside, `0` on the surface, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return Cone.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this cone's volume to `p` (`0` if inside or on the surface,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec3): number {
    return Cone.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Cone.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this cone's volume into `out`.
   * If `p` is inside or on the surface, copies `p`; otherwise projects `p` onto the surface.
   * If empty, writes `apex` into `out`.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Cone.clampPoint(this, p, out);
  }

  /** Writes the farthest point on this cone in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Cone.getSupport(this, direction, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this cone is empty (`height < 0 || radius < 0`). */
  isEmpty(): boolean {
    return this.height < 0 || this.radius < 0;
  }

  /** Returns `true` if this cone strictly equals `c`. */
  equals(c: ReadonlyCone): boolean {
    return (
      this.apex.x === c.apex.x &&
      this.apex.y === c.apex.y &&
      this.apex.z === c.apex.z &&
      this.direction.x === c.direction.x &&
      this.direction.y === c.direction.y &&
      this.direction.z === c.direction.z &&
      this.height === c.height &&
      this.radius === c.radius
    );
  }

  /** Returns `true` if all properties are within `epsilon` of `c`. */
  approxEquals(c: ReadonlyCone, epsilon = Cone.EPSILON): boolean {
    return (
      Math.abs(this.apex.x - c.apex.x) <= epsilon &&
      Math.abs(this.apex.y - c.apex.y) <= epsilon &&
      Math.abs(this.apex.z - c.apex.z) <= epsilon &&
      Math.abs(this.direction.x - c.direction.x) <= epsilon &&
      Math.abs(this.direction.y - c.direction.y) <= epsilon &&
      Math.abs(this.direction.z - c.direction.z) <= epsilon &&
      Math.abs(this.height - c.height) <= epsilon &&
      Math.abs(this.radius - c.radius) <= epsilon
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return (
      this.apex.isFinite() &&
      this.direction.isFinite() &&
      Number.isFinite(this.height) &&
      Number.isFinite(this.radius)
    );
  }

  toString(): string {
    return `Cone(apex=(${this.apex.x}, ${this.apex.y}, ${this.apex.z}), direction=(${this.direction.x}, ${this.direction.y}, ${this.direction.z}), height=${this.height}, radius=${this.radius})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `c` into `out`. */
  static from(c: ReadonlyCone, out = new Cone()): Cone {
    return out.copy(c);
  }

  /** Creates a cone from `apex`, `direction`, `height`, and `halfAngle` into `out`. */
  static fromHalfAngle(
    apex: ReadonlyVec3,
    direction: ReadonlyVec3,
    height: number,
    halfAngle: number,
    out = new Cone(),
  ): Cone {
    return out.fromHalfAngle(apex, direction, height, halfAngle);
  }

  /** Creates a cone from `apex`, `baseCenter`, and `radius` into `out`. */
  static fromApexBaseCenter(
    apex: ReadonlyVec3,
    baseCenter: ReadonlyVec3,
    radius: number,
    out = new Cone(),
  ): Cone {
    return out.fromApexBaseCenter(apex, baseCenter, radius);
  }

  /** Reads `[ax, ay, az, dx, dy, dz, height, radius]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Cone()): Cone {
    return out.fromArray(array, offset);
  }

  /** Writes `[ax, ay, az, dx, dy, dz, height, radius]` of `c` into an interleaved array/TypedArray starting at `offset`, or returns an 8-element tuple. */
  static toArray(c: ReadonlyCone): [number, number, number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(c: ReadonlyCone, out: T, offset?: number): T;
  static toArray(
    c: ReadonlyCone,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        c.apex.x,
        c.apex.y,
        c.apex.z,
        c.direction.x,
        c.direction.y,
        c.direction.z,
        c.height,
        c.radius,
      ];
    }
    out[offset] = c.apex.x;
    out[offset + 1] = c.apex.y;
    out[offset + 2] = c.apex.z;
    out[offset + 3] = c.direction.x;
    out[offset + 4] = c.direction.y;
    out[offset + 5] = c.direction.z;
    out[offset + 6] = c.height;
    out[offset + 7] = c.radius;
    return out;
  }

  /** Reads cone components from structure-of-arrays (SoA) buffers at `index` into `out`. */
  static fromSoA(
    apexXs: ArrayLike<number>,
    apexYs: ArrayLike<number>,
    apexZs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    dirZs: ArrayLike<number>,
    heights: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
    out = new Cone(),
  ): Cone {
    return out.fromSoA(apexXs, apexYs, apexZs, dirXs, dirYs, dirZs, heights, radii, index);
  }

  /** Writes `c` into structure-of-arrays (SoA) buffers at `index`. */
  static toSoA(
    c: ReadonlyCone,
    apexXs: MutableArrayLike<number>,
    apexYs: MutableArrayLike<number>,
    apexZs: MutableArrayLike<number>,
    dirXs: MutableArrayLike<number>,
    dirYs: MutableArrayLike<number>,
    dirZs: MutableArrayLike<number>,
    heights: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    index: number,
  ): void {
    apexXs[index] = c.apex.x;
    apexYs[index] = c.apex.y;
    apexZs[index] = c.apex.z;
    dirXs[index] = c.direction.x;
    dirYs[index] = c.direction.y;
    dirZs[index] = c.direction.z;
    heights[index] = c.height;
    radii[index] = c.radius;
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `c` by `offset` into `out`. */
  static translate(c: ReadonlyCone, offset: ReadonlyVec3, out = new Cone()): Cone {
    return out.copy(c).translate(offset);
  }

  /** Scales `c` uniformly around its apex by `Math.abs(factor)` into `out`. */
  static scale(c: ReadonlyCone, factor: number, out = new Cone()): Cone {
    return out.copy(c).scale(factor);
  }

  /** Transforms `c` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(c: ReadonlyCone, t: ReadonlyTransform3D, out = new Cone()): Cone {
    return out.copy(c).transformByTransform3D(t);
  }

  /** Transforms `c` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(c: ReadonlyCone, m: ReadonlyMat4, out = new Cone()): Cone {
    return out.copy(c).transformByMat4(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyCone, b: ReadonlyCone, t: number, out = new Cone()): Cone {
    const aAx = a.apex.x;
    const aAy = a.apex.y;
    const aAz = a.apex.z;
    const bAx = b.apex.x;
    const bAy = b.apex.y;
    const bAz = b.apex.z;
    const aDx = a.direction.x;
    const aDy = a.direction.y;
    const aDz = a.direction.z;
    const bDx = b.direction.x;
    const bDy = b.direction.y;
    const bDz = b.direction.z;
    const aH = a.height;
    const bH = b.height;
    const aR = a.radius;
    const bR = b.radius;

    out.apex.set(aAx + (bAx - aAx) * t, aAy + (bAy - aAy) * t, aAz + (bAz - aAz) * t);
    out.direction.set(aDx + (bDx - aDx) * t, aDy + (bDy - aDy) * t, aDz + (bDz - aDz) * t);
    out.normalizeDirection();
    out.height = aH + (bH - aH) * t;
    out.radius = aR + (bR - aR) * t;
    return out;
  }

  /** Writes the base center of `c` into `out`. */
  static getBaseCenter(c: ReadonlyCone, out = new Vec3()): Vec3 {
    if (c.height < 0 || c.radius < 0) {
      return out.set(c.apex.x, c.apex.y, c.apex.z);
    }
    const dLen = Math.hypot(c.direction.x, c.direction.y, c.direction.z);
    const dInv = dLen > 0 ? 1 / dLen : 0;
    const dx = dLen > 0 ? c.direction.x * dInv : 0;
    const dy = dLen > 0 ? c.direction.y * dInv : -1;
    const dz = dLen > 0 ? c.direction.z * dInv : 0;
    return out.set(c.apex.x + dx * c.height, c.apex.y + dy * c.height, c.apex.z + dz * c.height);
  }

  /** Writes the solid cone centroid `apex + direction * (0.75 * height)` into `out`. */
  static getCentroid(c: ReadonlyCone, out = new Vec3()): Vec3 {
    if (c.height < 0 || c.radius < 0) {
      return out.set(c.apex.x, c.apex.y, c.apex.z);
    }
    const dLen = Math.hypot(c.direction.x, c.direction.y, c.direction.z);
    const dInv = dLen > 0 ? 1 / dLen : 0;
    const dx = dLen > 0 ? c.direction.x * dInv : 0;
    const dy = dLen > 0 ? c.direction.y * dInv : -1;
    const dz = dLen > 0 ? c.direction.z * dInv : 0;
    const d = c.height * 0.75;
    return out.set(c.apex.x + dx * d, c.apex.y + dy * d, c.apex.z + dz * d);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of `c` into `out`. */
  static getBounds(c: ReadonlyCone, out = new AABB3D()): AABB3D {
    if (c.height < 0 || c.radius < 0) {
      return out.makeEmpty();
    }
    const dLen = Math.hypot(c.direction.x, c.direction.y, c.direction.z);
    const dInv = dLen > 0 ? 1 / dLen : 0;
    const dx = dLen > 0 ? c.direction.x * dInv : 0;
    const dy = dLen > 0 ? c.direction.y * dInv : -1;
    const dz = dLen > 0 ? c.direction.z * dInv : 0;
    const bx = c.apex.x + dx * c.height;
    const by = c.apex.y + dy * c.height;
    const bz = c.apex.z + dz * c.height;

    const ex = c.radius * Math.sqrt(Math.max(0, 1 - dx * dx));
    const ey = c.radius * Math.sqrt(Math.max(0, 1 - dy * dy));
    const ez = c.radius * Math.sqrt(Math.max(0, 1 - dz * dz));

    out.min.set(
      Math.min(c.apex.x, bx - ex),
      Math.min(c.apex.y, by - ey),
      Math.min(c.apex.z, bz - ez),
    );
    out.max.set(
      Math.max(c.apex.x, bx + ex),
      Math.max(c.apex.y, by + ey),
      Math.max(c.apex.z, bz + ez),
    );
    return out;
  }

  /** Clamps `p` to `c`'s volume into `out`. */
  static clampPoint(c: ReadonlyCone, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.height < 0 || c.radius < 0) {
      return out.set(c.apex.x, c.apex.y, c.apex.z);
    }
    const dLen = Math.hypot(c.direction.x, c.direction.y, c.direction.z);
    const dInv = dLen > 0 ? 1 / dLen : 0;
    const dx = dLen > 0 ? c.direction.x * dInv : 0;
    const dy = dLen > 0 ? c.direction.y * dInv : -1;
    const dz = dLen > 0 ? c.direction.z * dInv : 0;
    const vx = p.x - c.apex.x;
    const vy = p.y - c.apex.y;
    const vz = p.z - c.apex.z;

    const h = vx * dx + vy * dy + vz * dz;
    const rx = vx - h * dx;
    const ry = vy - h * dy;
    const rz = vz - h * dz;
    const r = Math.hypot(rx, ry, rz);

    const H = c.height;
    const R = c.radius;

    const inside = H > 0 ? h >= 0 && h <= H && r * H <= R * h : h === 0 && r <= R;
    if (inside) {
      return out.set(p.x, p.y, p.z);
    }

    const slantSq = R * R + H * H;
    const tSlant = slantSq > 0 ? Math.max(0, Math.min(1, (r * R + h * H) / slantSq)) : 0;
    const aR = r - R * tSlant;
    const aH = h - H * tSlant;
    const d1 = aR * aR + aH * aH;

    const tBase = R > 0 ? Math.max(0, Math.min(1, r / R)) : 0;
    const bR = r - R * tBase;
    const bH = h - H;
    const d2 = bR * bR + bH * bH;

    let targetR: number;
    let targetH: number;
    if (d1 <= d2) {
      targetR = R * tSlant;
      targetH = H * tSlant;
    } else {
      targetR = R * tBase;
      targetH = H;
    }

    const radScale = r > 0 ? targetR / r : 0;
    return out.set(
      c.apex.x + dx * targetH + rx * radScale,
      c.apex.y + dy * targetH + ry * radScale,
      c.apex.z + dz * targetH + rz * radScale,
    );
  }

  /** Writes the farthest point on `c` in `direction` (convex support point) into `out`. */
  static getSupport(c: ReadonlyCone, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.height < 0 || c.radius < 0) {
      return out.set(0, 0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    const dLen = Math.hypot(c.direction.x, c.direction.y, c.direction.z);
    const dInv = dLen > 0 ? 1 / dLen : 0;
    const ax = dLen > 0 ? c.direction.x * dInv : 0;
    const ay = dLen > 0 ? c.direction.y * dInv : -1;
    const az = dLen > 0 ? c.direction.z * dInv : 0;
    const apexDot = c.apex.x * dx + c.apex.y * dy + c.apex.z * dz;

    const dDotA = dx * ax + dy * ay + dz * az;
    const rx = dx - ax * dDotA;
    const ry = dy - ay * dDotA;
    const rz = dz - az * dDotA;
    const rLen = Math.hypot(rx, ry, rz);

    let bx = c.apex.x + ax * c.height;
    let by = c.apex.y + ay * c.height;
    let bz = c.apex.z + az * c.height;
    if (rLen > 0) {
      const scale = c.radius / rLen;
      bx += rx * scale;
      by += ry * scale;
      bz += rz * scale;
    }
    const baseDot = bx * dx + by * dy + bz * dz;
    if (apexDot >= baseDot) {
      return out.set(c.apex.x, c.apex.y, c.apex.z);
    }
    return out.set(bx, by, bz);
  }

  //////// Static scalar & query operations

  /** Returns the half-angle of `c` in radians (`0` if empty). */
  static halfAngle(c: ReadonlyCone): number {
    return c.height < 0 || c.radius < 0 ? 0 : Math.atan2(c.radius, c.height);
  }

  /** Returns the slant height of `c` (`0` if empty). */
  static slantHeight(c: ReadonlyCone): number {
    return c.height < 0 || c.radius < 0 ? 0 : Math.hypot(c.radius, c.height);
  }

  /** Returns the total surface area of `c` (`0` if empty). */
  static surfaceArea(c: ReadonlyCone): number {
    return c.height < 0 || c.radius < 0
      ? 0
      : Math.PI * c.radius * (c.radius + Math.hypot(c.radius, c.height));
  }

  /** Returns the volume of `c` (`0` if empty). */
  static volume(c: ReadonlyCone): number {
    return c.height < 0 || c.radius < 0 ? 0 : ONE_THIRD_PI * c.radius * c.radius * c.height;
  }

  /** Returns `true` if `c` is empty (`height < 0 || radius < 0`). */
  static isEmpty(c: ReadonlyCone): boolean {
    return c.height < 0 || c.radius < 0;
  }

  /** Returns the signed Euclidean distance from `c`'s surface to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(c: ReadonlyCone, p: ReadonlyVec3): number {
    if (c.height < 0 || c.radius < 0) {
      return Infinity;
    }
    const dLen = Math.hypot(c.direction.x, c.direction.y, c.direction.z);
    const dInv = dLen > 0 ? 1 / dLen : 0;
    const dx = dLen > 0 ? c.direction.x * dInv : 0;
    const dy = dLen > 0 ? c.direction.y * dInv : -1;
    const dz = dLen > 0 ? c.direction.z * dInv : 0;
    const vx = p.x - c.apex.x;
    const vy = p.y - c.apex.y;
    const vz = p.z - c.apex.z;

    const h = vx * dx + vy * dy + vz * dz;
    const rx = vx - h * dx;
    const ry = vy - h * dy;
    const rz = vz - h * dz;
    const r = Math.hypot(rx, ry, rz);

    const H = c.height;
    const R = c.radius;

    const slantSq = R * R + H * H;
    const tSlant = slantSq > 0 ? Math.max(0, Math.min(1, (r * R + h * H) / slantSq)) : 0;
    const aR = r - R * tSlant;
    const aH = h - H * tSlant;
    const d1 = aR * aR + aH * aH;

    const tBase = R > 0 ? Math.max(0, Math.min(1, r / R)) : 0;
    const bR = r - R * tBase;
    const bH = h - H;
    const d2 = bR * bR + bH * bH;

    const dist = Math.sqrt(Math.min(d1, d2));
    const inside = H > 0 ? h >= 0 && h <= H && r * H <= R * h : h === 0 && r <= R;
    return inside ? (dist === 0 ? 0 : -dist) : dist;
  }

  /** Returns the Euclidean distance from `c`'s volume to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(c: ReadonlyCone, p: ReadonlyVec3): number {
    if (c.height < 0 || c.radius < 0) {
      return Infinity;
    }
    return Math.max(0, Cone.signedDistanceToPoint(c, p));
  }

  /** Returns the squared Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(c: ReadonlyCone, p: ReadonlyVec3): number {
    if (c.height < 0 || c.radius < 0) {
      return Infinity;
    }
    const dLen = Math.hypot(c.direction.x, c.direction.y, c.direction.z);
    const dInv = dLen > 0 ? 1 / dLen : 0;
    const dx = dLen > 0 ? c.direction.x * dInv : 0;
    const dy = dLen > 0 ? c.direction.y * dInv : -1;
    const dz = dLen > 0 ? c.direction.z * dInv : 0;
    const vx = p.x - c.apex.x;
    const vy = p.y - c.apex.y;
    const vz = p.z - c.apex.z;

    const h = vx * dx + vy * dy + vz * dz;
    const rx = vx - h * dx;
    const ry = vy - h * dy;
    const rz = vz - h * dz;
    const rSq = rx * rx + ry * ry + rz * rz;

    const H = c.height;
    const R = c.radius;
    if (H > 0 ? h >= 0 && h <= H && rSq * H * H <= R * R * h * h : h === 0 && rSq <= R * R) {
      return 0;
    }

    const r = Math.sqrt(rSq);
    const slantSq = R * R + H * H;
    const tSlant = slantSq > 0 ? Math.max(0, Math.min(1, (r * R + h * H) / slantSq)) : 0;
    const aR = r - R * tSlant;
    const aH = h - H * tSlant;
    const d1 = aR * aR + aH * aH;

    const tBase = R > 0 ? Math.max(0, Math.min(1, r / R)) : 0;
    const bR = r - R * tBase;
    const bH = h - H;
    const d2 = bR * bR + bH * bH;

    return Math.min(d1, d2);
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyCone, b: ReadonlyCone): boolean {
    return (
      a.apex.x === b.apex.x &&
      a.apex.y === b.apex.y &&
      a.apex.z === b.apex.z &&
      a.direction.x === b.direction.x &&
      a.direction.y === b.direction.y &&
      a.direction.z === b.direction.z &&
      a.height === b.height &&
      a.radius === b.radius
    );
  }

  /** Returns `true` if all properties of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyCone, b: ReadonlyCone, epsilon = Cone.EPSILON): boolean {
    return (
      Math.abs(a.apex.x - b.apex.x) <= epsilon &&
      Math.abs(a.apex.y - b.apex.y) <= epsilon &&
      Math.abs(a.apex.z - b.apex.z) <= epsilon &&
      Math.abs(a.direction.x - b.direction.x) <= epsilon &&
      Math.abs(a.direction.y - b.direction.y) <= epsilon &&
      Math.abs(a.direction.z - b.direction.z) <= epsilon &&
      Math.abs(a.height - b.height) <= epsilon &&
      Math.abs(a.radius - b.radius) <= epsilon
    );
  }
}
