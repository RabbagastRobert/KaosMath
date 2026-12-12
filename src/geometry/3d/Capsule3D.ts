import { maxSingularValue3x3 } from "../../core/_internal.js";
import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { AABB3D } from "./AABB3D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D capsule-like object defined by segment endpoints `start`, `end`, and `radius`. */
export interface Capsule3DLike {
  start: Vec3Like;
  end: Vec3Like;
  radius: number;
}

/** A read-only 3D capsule-like object defined by segment endpoints `start`, `end`, and `radius`. */
export interface ReadonlyCapsule3D {
  readonly start: ReadonlyVec3;
  readonly end: ReadonlyVec3;
  readonly radius: number;
}

const TWO_PI = Math.PI * 2;
const FOUR_THIRDS_PI = (4 / 3) * Math.PI;

function closestOnSegment3D(
  sx: number,
  sy: number,
  sz: number,
  ex: number,
  ey: number,
  ez: number,
  px: number,
  py: number,
  pz: number,
  out: Vec3,
): Vec3 {
  const dx = ex - sx;
  const dy = ey - sy;
  const dz = ez - sz;
  const lenSq = dx * dx + dy * dy + dz * dz;
  if (lenSq === 0) {
    return out.set(sx, sy, sz);
  }
  const t = Math.max(0, Math.min(1, ((px - sx) * dx + (py - sy) * dy + (pz - sz) * dz) / lenSq));
  return out.set(sx + dx * t, sy + dy * t, sz + dz * t);
}

/**
 * 3D capsule (swept sphere) defined by a line segment (`start`, `end`) and `radius` (right-handed, Y-up).
 *
 * A negative `radius` represents an empty capsule (see `makeEmpty()` / `isEmpty()`).
 */
export class Capsule3D implements Capsule3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 7;

  /** Frozen zero-size capsule at the origin (`start = (0, 0, 0)`, `end = (0, 0, 0)`, `radius = 0`). */
  static readonly ZERO: ReadonlyCapsule3D = /* @__PURE__ */ (() => {
    const c = new Capsule3D();
    Object.freeze(c.start);
    Object.freeze(c.end);
    return Object.freeze(c);
  })();

  /** Frozen unit Y-up capsule centered at the origin (`start = (0, -0.5, 0)`, `end = (0, 0.5, 0)`, `radius = 1`). */
  static readonly UNIT: ReadonlyCapsule3D = /* @__PURE__ */ (() => {
    const c = new Capsule3D({ x: 0, y: -0.5, z: 0 }, { x: 0, y: 0.5, z: 0 }, 1);
    Object.freeze(c.start);
    Object.freeze(c.end);
    return Object.freeze(c);
  })();

  //////// Properties

  readonly start: Vec3;
  readonly end: Vec3;
  radius: number;

  //////// Constructor

  /**
   * Creates a new 3D capsule.
   * Defaults to `start = (0, 0, 0)`, `end = (0, 0, 0)`, and `radius = 0`.
   */
  constructor(start?: ReadonlyVec3, end?: ReadonlyVec3, radius = 0) {
    this.start = start ? new Vec3(start.x, start.y, start.z) : new Vec3(0, 0, 0);
    this.end = end ? new Vec3(end.x, end.y, end.z) : new Vec3(0, 0, 0);
    this.radius = radius;
  }

  //////// Public methods

  /** Sets `start`, `end`, and `radius`. */
  set(start: ReadonlyVec3, end: ReadonlyVec3, radius: number): this {
    this.start.set(start.x, start.y, start.z);
    this.end.set(end.x, end.y, end.z);
    this.radius = radius;
    return this;
  }

  /** Sets the `start` endpoint components. */
  setStart(x: number, y: number, z: number): this {
    this.start.set(x, y, z);
    return this;
  }

  /** Copies `start` from `v`. */
  setStartVec(v: ReadonlyVec3): this {
    this.start.copy(v);
    return this;
  }

  /** Sets the `end` endpoint components. */
  setEnd(x: number, y: number, z: number): this {
    this.end.set(x, y, z);
    return this;
  }

  /** Copies `end` from `v`. */
  setEndVec(v: ReadonlyVec3): this {
    this.end.copy(v);
    return this;
  }

  /** Sets the radius. */
  setRadius(radius: number): this {
    this.radius = radius;
    return this;
  }

  /** Resets this capsule to `start = (0, 0, 0)`, `end = (0, 0, 0)`, and `radius = 0`. */
  zero(): this {
    this.start.set(0, 0, 0);
    this.end.set(0, 0, 0);
    this.radius = 0;
    return this;
  }

  /** Resets this capsule to the empty state (`start = (0, 0, 0)`, `end = (0, 0, 0)`, `radius = -1`). */
  makeEmpty(): this {
    this.start.set(0, 0, 0);
    this.end.set(0, 0, 0);
    this.radius = -1;
    return this;
  }

  /** Copies `start`, `end`, and `radius` from `c`. */
  copy(c: ReadonlyCapsule3D): this {
    this.start.set(c.start.x, c.start.y, c.start.z);
    this.end.set(c.end.x, c.end.y, c.end.z);
    this.radius = c.radius;
    return this;
  }

  /** Returns a new `Capsule3D` with the same `start`, `end`, and `radius`. */
  clone(): Capsule3D {
    return new Capsule3D(this.start, this.end, this.radius);
  }

  /** Reads `[sx, sy, sz, ex, ey, ez, radius]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.start.set(array[offset], array[offset + 1], array[offset + 2]);
    this.end.set(array[offset + 3], array[offset + 4], array[offset + 5]);
    this.radius = array[offset + 6];
    return this;
  }

  /** Writes `[sx, sy, sz, ex, ey, ez, radius]` into an interleaved array/TypedArray starting at `offset`, or returns a new 7-element tuple. */
  toArray(): [number, number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.start.x,
        this.start.y,
        this.start.z,
        this.end.x,
        this.end.y,
        this.end.z,
        this.radius,
      ];
    }
    out[offset] = this.start.x;
    out[offset + 1] = this.start.y;
    out[offset + 2] = this.start.z;
    out[offset + 3] = this.end.x;
    out[offset + 4] = this.end.y;
    out[offset + 5] = this.end.z;
    out[offset + 6] = this.radius;
    return out;
  }

  /** Reads `(start.x, start.y, start.z, end.x, end.y, end.z, radius)` from separate SoA buffers at `index`. */
  fromSoA(
    startXs: ArrayLike<number>,
    startYs: ArrayLike<number>,
    startZs: ArrayLike<number>,
    endXs: ArrayLike<number>,
    endYs: ArrayLike<number>,
    endZs: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
  ): this {
    this.start.set(startXs[index], startYs[index], startZs[index]);
    this.end.set(endXs[index], endYs[index], endZs[index]);
    this.radius = radii[index];
    return this;
  }

  /** Writes `(start.x, start.y, start.z, end.x, end.y, end.z, radius)` into separate SoA buffers at `index`. */
  toSoA(
    startXs: MutableArrayLike<number>,
    startYs: MutableArrayLike<number>,
    startZs: MutableArrayLike<number>,
    endXs: MutableArrayLike<number>,
    endYs: MutableArrayLike<number>,
    endZs: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    index: number,
  ): this {
    startXs[index] = this.start.x;
    startYs[index] = this.start.y;
    startZs[index] = this.start.z;
    endXs[index] = this.end.x;
    endYs[index] = this.end.y;
    endZs[index] = this.end.z;
    radii[index] = this.radius;
    return this;
  }

  //////// Construction helpers

  /**
   * Sets this capsule as a vertical (Y-up) capsule centered at `center` with total tip-to-tip
   * `height` and `radius`. If `height <= 2 * radius`, the inner segment collapses to `center`.
   */
  fromCenterHeight(center: ReadonlyVec3, height: number, radius: number): this {
    const cx = center.x;
    const cy = center.y;
    const cz = center.z;
    const halfSeg = Math.max(0, height * 0.5 - radius);
    this.start.set(cx, cy - halfSeg, cz);
    this.end.set(cx, cy + halfSeg, cz);
    this.radius = radius;
    return this;
  }

  /**
   * Sets this capsule centered at `center` along `axis` with inner `segmentLength` and `radius`.
   * If `axis` has zero length, both endpoints collapse to `center`.
   */
  fromCenterAxis(
    center: ReadonlyVec3,
    axis: ReadonlyVec3,
    segmentLength: number,
    radius: number,
  ): this {
    const cx = center.x;
    const cy = center.y;
    const cz = center.z;
    const ax = axis.x;
    const ay = axis.y;
    const az = axis.z;
    const len = Math.hypot(ax, ay, az);
    if (len === 0) {
      this.start.set(cx, cy, cz);
      this.end.set(cx, cy, cz);
    } else {
      const half = (segmentLength * 0.5) / len;
      const hx = ax * half;
      const hy = ay * half;
      const hz = az * half;
      this.start.set(cx - hx, cy - hy, cz - hz);
      this.end.set(cx + hx, cy + hy, cz + hz);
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
    const dz = this.end.z - this.start.z;
    return dx * dx + dy * dy + dz * dz;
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

  /** Returns the total surface area (`2 * π * r * (segmentLength + 2 * r)`, or `0` if empty). */
  surfaceArea(): number {
    if (this.radius < 0) {
      return 0;
    }
    return TWO_PI * this.radius * (this.segmentLength() + 2 * this.radius);
  }

  /** Returns the volume (`π * r^2 * segmentLength + (4/3) * π * r^3`, or `0` if empty). */
  volume(): number {
    if (this.radius < 0) {
      return 0;
    }
    const r = this.radius;
    return Math.PI * r * r * this.segmentLength() + FOUR_THIRDS_PI * r * r * r;
  }

  /** Writes the midpoint of `start` and `end` into `out`. */
  getCenter(out = new Vec3()): Vec3 {
    return out.set(
      (this.start.x + this.end.x) * 0.5,
      (this.start.y + this.end.y) * 0.5,
      (this.start.z + this.end.z) * 0.5,
    );
  }

  /** Writes the unit direction from `start` to `end` into `out` (`(0, 0, 0)` if degenerate or empty). */
  getDirection(out = new Vec3()): Vec3 {
    if (this.radius < 0) {
      return out.set(0, 0, 0);
    }
    const dx = this.end.x - this.start.x;
    const dy = this.end.y - this.start.y;
    const dz = this.end.z - this.start.z;
    const len = Math.hypot(dx, dy, dz);
    if (len === 0) {
      return out.set(0, 0, 0);
    }
    const inv = 1 / len;
    return out.set(dx * inv, dy * inv, dz * inv);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of this capsule into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return Capsule3D.getBounds(this, out);
  }

  //////// Transformations (in-place)

  /** Translates `start` and `end` by `offset`. No-op if empty. */
  translate(offset: ReadonlyVec3): this {
    if (this.radius < 0) {
      return this;
    }
    this.start.x += offset.x;
    this.start.y += offset.y;
    this.start.z += offset.z;
    this.end.x += offset.x;
    this.end.y += offset.y;
    this.end.z += offset.z;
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
    const cz = (this.start.z + this.end.z) * 0.5;
    this.start.x = cx + (this.start.x - cx) * f;
    this.start.y = cy + (this.start.y - cy) * f;
    this.start.z = cz + (this.start.z - cz) * f;
    this.end.x = cx + (this.end.x - cx) * f;
    this.end.y = cy + (this.end.y - cy) * f;
    this.end.z = cz + (this.end.z - cz) * f;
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
   * Transforms this capsule by a 3D TRS transform `t`.
   * Transforms `start` and `end` as points and scales `radius` by `max(|sx|, |sy|, |sz|)`.
   * No-op if empty.
   */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    if (this.radius < 0) {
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

    const stx = this.start.x;
    const sty = this.start.y;
    const stz = this.start.z;
    this.start.x = m00 * stx + m01 * sty + m02 * stz + t.position.x;
    this.start.y = m10 * stx + m11 * sty + m12 * stz + t.position.y;
    this.start.z = m20 * stx + m21 * sty + m22 * stz + t.position.z;

    const enx = this.end.x;
    const eny = this.end.y;
    const enz = this.end.z;
    this.end.x = m00 * enx + m01 * eny + m02 * enz + t.position.x;
    this.end.y = m10 * enx + m11 * eny + m12 * enz + t.position.y;
    this.end.z = m20 * enx + m21 * eny + m22 * enz + t.position.z;

    this.radius *= Math.max(Math.abs(sx), Math.abs(sy), Math.abs(sz));
    return this;
  }

  /**
   * Transforms this capsule by a 3D affine 4x4 column-major matrix `m`.
   * Transforms `start` and `end` as 3D points and scales `radius` by `max(||col0||, ||col1||, ||col2||)`.
   * No-op if empty.
   */
  transformByMat4(m: ReadonlyMat4): this {
    if (this.radius < 0) {
      return this;
    }
    const stx = this.start.x;
    const sty = this.start.y;
    const stz = this.start.z;
    this.start.x = m.m00 * stx + m.m01 * sty + m.m02 * stz + m.m03;
    this.start.y = m.m10 * stx + m.m11 * sty + m.m12 * stz + m.m13;
    this.start.z = m.m20 * stx + m.m21 * sty + m.m22 * stz + m.m23;

    const enx = this.end.x;
    const eny = this.end.y;
    const enz = this.end.z;
    this.end.x = m.m00 * enx + m.m01 * eny + m.m02 * enz + m.m03;
    this.end.y = m.m10 * enx + m.m11 * eny + m.m12 * enz + m.m13;
    this.end.z = m.m20 * enx + m.m21 * eny + m.m22 * enz + m.m23;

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

  /** Linearly interpolates `start`, `end`, and `radius` toward `c` by factor `t`. */
  lerp(c: ReadonlyCapsule3D, t: number): this {
    this.start.x += (c.start.x - this.start.x) * t;
    this.start.y += (c.start.y - this.start.y) * t;
    this.start.z += (c.start.z - this.start.z) * t;
    this.end.x += (c.end.x - this.end.x) * t;
    this.end.y += (c.end.y - this.end.y) * t;
    this.end.z += (c.end.z - this.end.z) * t;
    this.radius += (c.radius - this.radius) * t;
    return this;
  }

  //////// Spatial queries

  /** Writes the closest point on the inner segment `[start, end]` to `p` into `out`. */
  closestPointOnSegment(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return closestOnSegment3D(
      this.start.x,
      this.start.y,
      this.start.z,
      this.end.x,
      this.end.y,
      this.end.z,
      p.x,
      p.y,
      p.z,
      out,
    );
  }

  /**
   * Returns the signed Euclidean distance from this capsule's surface to `p`:
   * negative inside, `0` on the surface, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return Capsule3D.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this capsule's volume to `p` (`0` if inside or on the surface,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec3): number {
    return Capsule3D.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Capsule3D.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this capsule's volume into `out`.
   * If `p` is inside or on the surface, copies `p`; otherwise projects `p` onto the surface.
   * If empty, writes the segment midpoint into `out`.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Capsule3D.clampPoint(this, p, out);
  }

  /** Writes the farthest point on this capsule in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Capsule3D.getSupport(this, direction, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this capsule is empty (`radius < 0`). */
  isEmpty(): boolean {
    return this.radius < 0;
  }

  /** Returns `true` if this capsule strictly equals `c`. */
  equals(c: ReadonlyCapsule3D): boolean {
    return (
      this.start.x === c.start.x &&
      this.start.y === c.start.y &&
      this.start.z === c.start.z &&
      this.end.x === c.end.x &&
      this.end.y === c.end.y &&
      this.end.z === c.end.z &&
      this.radius === c.radius
    );
  }

  /** Returns `true` if `start`, `end`, and `radius` are within `epsilon` of `c`. */
  approxEquals(c: ReadonlyCapsule3D, epsilon = Capsule3D.EPSILON): boolean {
    return (
      Math.abs(this.start.x - c.start.x) <= epsilon &&
      Math.abs(this.start.y - c.start.y) <= epsilon &&
      Math.abs(this.start.z - c.start.z) <= epsilon &&
      Math.abs(this.end.x - c.end.x) <= epsilon &&
      Math.abs(this.end.y - c.end.y) <= epsilon &&
      Math.abs(this.end.z - c.end.z) <= epsilon &&
      Math.abs(this.radius - c.radius) <= epsilon
    );
  }

  /** Returns `true` if `start`, `end`, and `radius` are finite numbers. */
  isFinite(): boolean {
    return this.start.isFinite() && this.end.isFinite() && Number.isFinite(this.radius);
  }

  toString(): string {
    return `Capsule3D(start=(${this.start.x}, ${this.start.y}, ${this.start.z}), end=(${this.end.x}, ${this.end.y}, ${this.end.z}), radius=${this.radius})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `c` into `out`. */
  static from(c: ReadonlyCapsule3D, out = new Capsule3D()): Capsule3D {
    return out.copy(c);
  }

  /** Creates a vertical Y-up capsule from `center`, total `height`, and `radius` into `out`. */
  static fromCenterHeight(
    center: ReadonlyVec3,
    height: number,
    radius: number,
    out = new Capsule3D(),
  ): Capsule3D {
    return out.fromCenterHeight(center, height, radius);
  }

  /** Creates a capsule from `center`, `axis`, inner `segmentLength`, and `radius` into `out`. */
  static fromCenterAxis(
    center: ReadonlyVec3,
    axis: ReadonlyVec3,
    segmentLength: number,
    radius: number,
    out = new Capsule3D(),
  ): Capsule3D {
    return out.fromCenterAxis(center, axis, segmentLength, radius);
  }

  /** Reads `[sx, sy, sz, ex, ey, ez, radius]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Capsule3D()): Capsule3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[sx, sy, sz, ex, ey, ez, radius]` of `c` into an interleaved array/TypedArray starting at `offset`, or returns a new 7-element tuple. */
  static toArray(c: ReadonlyCapsule3D): [number, number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    c: ReadonlyCapsule3D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    c: ReadonlyCapsule3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [c.start.x, c.start.y, c.start.z, c.end.x, c.end.y, c.end.z, c.radius];
    }
    out[offset] = c.start.x;
    out[offset + 1] = c.start.y;
    out[offset + 2] = c.start.z;
    out[offset + 3] = c.end.x;
    out[offset + 4] = c.end.y;
    out[offset + 5] = c.end.z;
    out[offset + 6] = c.radius;
    return out;
  }

  /** Reads `(start.x, start.y, start.z, end.x, end.y, end.z, radius)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    startXs: ArrayLike<number>,
    startYs: ArrayLike<number>,
    startZs: ArrayLike<number>,
    endXs: ArrayLike<number>,
    endYs: ArrayLike<number>,
    endZs: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
    out = new Capsule3D(),
  ): Capsule3D {
    return out.fromSoA(startXs, startYs, startZs, endXs, endYs, endZs, radii, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `c` by `offset` into `out`. */
  static translate(c: ReadonlyCapsule3D, offset: ReadonlyVec3, out = new Capsule3D()): Capsule3D {
    return out.copy(c).translate(offset);
  }

  /** Scales `c` uniformly around its center by `Math.abs(factor)` into `out`. */
  static scale(c: ReadonlyCapsule3D, factor: number, out = new Capsule3D()): Capsule3D {
    return out.copy(c).scale(factor);
  }

  /** Expands `c`'s radius by `delta` (clamped to `0` when non-empty) into `out`. */
  static expandByScalar(c: ReadonlyCapsule3D, delta: number, out = new Capsule3D()): Capsule3D {
    return out.copy(c).expandByScalar(delta);
  }

  /** Transforms `c` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    c: ReadonlyCapsule3D,
    t: ReadonlyTransform3D,
    out = new Capsule3D(),
  ): Capsule3D {
    return out.copy(c).transformByTransform3D(t);
  }

  /** Transforms `c` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(c: ReadonlyCapsule3D, m: ReadonlyMat4, out = new Capsule3D()): Capsule3D {
    return out.copy(c).transformByMat4(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(
    a: ReadonlyCapsule3D,
    b: ReadonlyCapsule3D,
    t: number,
    out = new Capsule3D(),
  ): Capsule3D {
    const asx = a.start.x;
    const asy = a.start.y;
    const asz = a.start.z;
    const aex = a.end.x;
    const aey = a.end.y;
    const aez = a.end.z;
    const ar = a.radius;
    out.start.x = asx + (b.start.x - asx) * t;
    out.start.y = asy + (b.start.y - asy) * t;
    out.start.z = asz + (b.start.z - asz) * t;
    out.end.x = aex + (b.end.x - aex) * t;
    out.end.y = aey + (b.end.y - aey) * t;
    out.end.z = aez + (b.end.z - aez) * t;
    out.radius = ar + (b.radius - ar) * t;
    return out;
  }

  /** Writes the midpoint of `c` into `out`. */
  static getCenter(c: ReadonlyCapsule3D, out = new Vec3()): Vec3 {
    return out.set(
      (c.start.x + c.end.x) * 0.5,
      (c.start.y + c.end.y) * 0.5,
      (c.start.z + c.end.z) * 0.5,
    );
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of `c` into `out`. */
  static getBounds(c: ReadonlyCapsule3D, out = new AABB3D()): AABB3D {
    if (c.radius < 0) {
      return out.makeEmpty();
    }
    const r = c.radius;
    out.min.set(
      Math.min(c.start.x, c.end.x) - r,
      Math.min(c.start.y, c.end.y) - r,
      Math.min(c.start.z, c.end.z) - r,
    );
    out.max.set(
      Math.max(c.start.x, c.end.x) + r,
      Math.max(c.start.y, c.end.y) + r,
      Math.max(c.start.z, c.end.z) + r,
    );
    return out;
  }

  /** Writes the closest point on `c`'s inner segment to `p` into `out`. */
  static closestPointOnSegment(c: ReadonlyCapsule3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return closestOnSegment3D(
      c.start.x,
      c.start.y,
      c.start.z,
      c.end.x,
      c.end.y,
      c.end.z,
      p.x,
      p.y,
      p.z,
      out,
    );
  }

  /** Clamps `p` to `c`'s volume into `out`. */
  static clampPoint(c: ReadonlyCapsule3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.radius < 0) {
      return out.set(
        (c.start.x + c.end.x) * 0.5,
        (c.start.y + c.end.y) * 0.5,
        (c.start.z + c.end.z) * 0.5,
      );
    }
    const dx = c.end.x - c.start.x;
    const dy = c.end.y - c.start.y;
    const dz = c.end.z - c.start.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    let cx = c.start.x;
    let cy = c.start.y;
    let cz = c.start.z;
    if (lenSq > 0) {
      const t = Math.max(
        0,
        Math.min(
          1,
          ((p.x - c.start.x) * dx + (p.y - c.start.y) * dy + (p.z - c.start.z) * dz) / lenSq,
        ),
      );
      cx += dx * t;
      cy += dy * t;
      cz += dz * t;
    }
    const ox = p.x - cx;
    const oy = p.y - cy;
    const oz = p.z - cz;
    const distSq = ox * ox + oy * oy + oz * oz;
    if (distSq <= c.radius * c.radius) {
      return out.set(p.x, p.y, p.z);
    }
    const factor = c.radius / Math.sqrt(distSq);
    return out.set(cx + ox * factor, cy + oy * factor, cz + oz * factor);
  }

  /** Writes the farthest point on `c` in `direction` (convex support point) into `out`. */
  static getSupport(c: ReadonlyCapsule3D, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.radius < 0) {
      return out.set(0, 0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    const dStart = c.start.x * dx + c.start.y * dy + c.start.z * dz;
    const dEnd = c.end.x * dx + c.end.y * dy + c.end.z * dz;
    const bx = dEnd > dStart ? c.end.x : c.start.x;
    const by = dEnd > dStart ? c.end.y : c.start.y;
    const bz = dEnd > dStart ? c.end.z : c.start.z;
    const len = Math.hypot(dx, dy, dz);
    if (len > 0) {
      const scale = c.radius / len;
      return out.set(bx + dx * scale, by + dy * scale, bz + dz * scale);
    }
    return out.set(bx, by, bz);
  }

  //////// Static scalar & query operations

  /** Returns the squared inner segment length of `c` (`0` if empty). */
  static segmentLengthSq(c: ReadonlyCapsule3D): number {
    if (c.radius < 0) {
      return 0;
    }
    const dx = c.end.x - c.start.x;
    const dy = c.end.y - c.start.y;
    const dz = c.end.z - c.start.z;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns the inner segment length of `c` (`0` if empty). */
  static segmentLength(c: ReadonlyCapsule3D): number {
    return Math.sqrt(Capsule3D.segmentLengthSq(c));
  }

  /** Returns the total tip-to-tip length of `c` (`0` if empty). */
  static totalLength(c: ReadonlyCapsule3D): number {
    return c.radius < 0 ? 0 : Capsule3D.segmentLength(c) + c.radius * 2;
  }

  /** Returns the total surface area of `c` (`0` if empty). */
  static surfaceArea(c: ReadonlyCapsule3D): number {
    return c.radius < 0 ? 0 : TWO_PI * c.radius * (Capsule3D.segmentLength(c) + 2 * c.radius);
  }

  /** Returns the volume of `c` (`0` if empty). */
  static volume(c: ReadonlyCapsule3D): number {
    if (c.radius < 0) {
      return 0;
    }
    const r = c.radius;
    return Math.PI * r * r * Capsule3D.segmentLength(c) + FOUR_THIRDS_PI * r * r * r;
  }

  /** Returns `true` if `c` is empty (`radius < 0`). */
  static isEmpty(c: ReadonlyCapsule3D): boolean {
    return c.radius < 0;
  }

  /** Returns the signed Euclidean distance from `c`'s surface to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(c: ReadonlyCapsule3D, p: ReadonlyVec3): number {
    if (c.radius < 0) {
      return Infinity;
    }
    const dx = c.end.x - c.start.x;
    const dy = c.end.y - c.start.y;
    const dz = c.end.z - c.start.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    let cx = c.start.x;
    let cy = c.start.y;
    let cz = c.start.z;
    if (lenSq > 0) {
      const t = Math.max(
        0,
        Math.min(
          1,
          ((p.x - c.start.x) * dx + (p.y - c.start.y) * dy + (p.z - c.start.z) * dz) / lenSq,
        ),
      );
      cx += dx * t;
      cy += dy * t;
      cz += dz * t;
    }
    return Math.hypot(p.x - cx, p.y - cy, p.z - cz) - c.radius;
  }

  /** Returns the Euclidean distance from `c`'s volume to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(c: ReadonlyCapsule3D, p: ReadonlyVec3): number {
    if (c.radius < 0) {
      return Infinity;
    }
    return Math.max(0, Capsule3D.signedDistanceToPoint(c, p));
  }

  /** Returns the squared Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(c: ReadonlyCapsule3D, p: ReadonlyVec3): number {
    if (c.radius < 0) {
      return Infinity;
    }
    const dx = c.end.x - c.start.x;
    const dy = c.end.y - c.start.y;
    const dz = c.end.z - c.start.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    let cx = c.start.x;
    let cy = c.start.y;
    let cz = c.start.z;
    if (lenSq > 0) {
      const t = Math.max(
        0,
        Math.min(
          1,
          ((p.x - c.start.x) * dx + (p.y - c.start.y) * dy + (p.z - c.start.z) * dz) / lenSq,
        ),
      );
      cx += dx * t;
      cy += dy * t;
      cz += dz * t;
    }
    const ox = p.x - cx;
    const oy = p.y - cy;
    const oz = p.z - cz;
    const distSq = ox * ox + oy * oy + oz * oz;
    if (distSq <= c.radius * c.radius) {
      return 0;
    }
    const d = Math.sqrt(distSq) - c.radius;
    return d * d;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyCapsule3D, b: ReadonlyCapsule3D): boolean {
    return (
      a.start.x === b.start.x &&
      a.start.y === b.start.y &&
      a.start.z === b.start.z &&
      a.end.x === b.end.x &&
      a.end.y === b.end.y &&
      a.end.z === b.end.z &&
      a.radius === b.radius
    );
  }

  /** Returns `true` if `start`, `end`, and `radius` of `a` and `b` are within `epsilon`. */
  static approxEquals(
    a: ReadonlyCapsule3D,
    b: ReadonlyCapsule3D,
    epsilon = Capsule3D.EPSILON,
  ): boolean {
    return (
      Math.abs(a.start.x - b.start.x) <= epsilon &&
      Math.abs(a.start.y - b.start.y) <= epsilon &&
      Math.abs(a.start.z - b.start.z) <= epsilon &&
      Math.abs(a.end.x - b.end.x) <= epsilon &&
      Math.abs(a.end.y - b.end.y) <= epsilon &&
      Math.abs(a.end.z - b.end.z) <= epsilon &&
      Math.abs(a.radius - b.radius) <= epsilon
    );
  }
}
