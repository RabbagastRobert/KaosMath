import { maxSingularValue3x3 } from "../../core/_internal.js";
import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { AABB3D } from "./AABB3D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D sphere-like object with `center` and `radius`. */
export interface SphereLike {
  center: Vec3Like;
  radius: number;
}

/** A read-only 3D sphere-like object with `center` and `radius`. */
export interface ReadonlySphere {
  readonly center: ReadonlyVec3;
  readonly radius: number;
}

const FOUR_PI = Math.PI * 4;
const FOUR_THIRDS_PI = (4 / 3) * Math.PI;

/**
 * 3D sphere defined by a `center` point and `radius` (right-handed, Y-up).
 *
 * A negative `radius` represents an empty bounding sphere (see `makeEmpty()` / `isEmpty()`),
 * allowing incremental accumulation with `expandByPoint()` and `union()`.
 */
export class Sphere implements SphereLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 4;

  /** Frozen zero-radius sphere at the origin (`center = (0, 0, 0)`, `radius = 0`). */
  static readonly ZERO: ReadonlySphere = /* @__PURE__ */ (() => {
    const s = new Sphere(undefined, 0);
    Object.freeze(s.center);
    return Object.freeze(s);
  })();

  /** Frozen unit sphere at the origin (`center = (0, 0, 0)`, `radius = 1`). */
  static readonly UNIT: ReadonlySphere = /* @__PURE__ */ (() => {
    const s = new Sphere(undefined, 1);
    Object.freeze(s.center);
    return Object.freeze(s);
  })();

  //////// Properties

  readonly center: Vec3;
  radius: number;

  //////// Constructor

  /**
   * Creates a new 3D sphere.
   * Defaults to `center = (0, 0, 0)` and `radius = 0`.
   */
  constructor(center?: ReadonlyVec3, radius = 0) {
    this.center = center ? new Vec3(center.x, center.y, center.z) : new Vec3(0, 0, 0);
    this.radius = radius;
  }

  //////// Public methods

  /** Sets `center` and `radius`. */
  set(center: ReadonlyVec3, radius: number): this {
    this.center.set(center.x, center.y, center.z);
    this.radius = radius;
    return this;
  }

  /** Sets the center components. */
  setCenter(x: number, y: number, z: number): this {
    this.center.set(x, y, z);
    return this;
  }

  /** Copies center from `v`. */
  setCenterVec(v: ReadonlyVec3): this {
    this.center.copy(v);
    return this;
  }

  /** Sets the radius. */
  setRadius(radius: number): this {
    this.radius = radius;
    return this;
  }

  /** Resets this sphere to `center = (0, 0, 0)` and `radius = 0`. */
  zero(): this {
    this.center.set(0, 0, 0);
    this.radius = 0;
    return this;
  }

  /** Resets this sphere to the empty state (`center = (0, 0, 0)`, `radius = -1`). */
  makeEmpty(): this {
    this.center.set(0, 0, 0);
    this.radius = -1;
    return this;
  }

  /** Copies `center` and `radius` from `s`. */
  copy(s: ReadonlySphere): this {
    this.center.set(s.center.x, s.center.y, s.center.z);
    this.radius = s.radius;
    return this;
  }

  /** Returns a new `Sphere` with the same `center` and `radius`. */
  clone(): Sphere {
    return new Sphere(this.center, this.radius);
  }

  /** Reads `[cx, cy, cz, radius]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.center.set(array[offset], array[offset + 1], array[offset + 2]);
    this.radius = array[offset + 3];
    return this;
  }

  /** Writes `[cx, cy, cz, radius]` into an interleaved array/TypedArray starting at `offset`, or returns a new `[cx, cy, cz, radius]` tuple. */
  toArray(): [number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.center.x, this.center.y, this.center.z, this.radius];
    }
    out[offset] = this.center.x;
    out[offset + 1] = this.center.y;
    out[offset + 2] = this.center.z;
    out[offset + 3] = this.radius;
    return out;
  }

  /** Reads `(center.x, center.y, center.z, radius)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    zs: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
  ): this {
    this.center.set(xs[index], ys[index], zs[index]);
    this.radius = radii[index];
    return this;
  }

  /** Writes `(center.x, center.y, center.z, radius)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    xs: MutableArrayLike<number>,
    ys: MutableArrayLike<number>,
    zs: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    index: number,
  ): this {
    xs[index] = this.center.x;
    ys[index] = this.center.y;
    zs[index] = this.center.z;
    radii[index] = this.radius;
    return this;
  }

  //////// Metrics

  /** Returns the diameter of this sphere (`0` if empty). */
  diameter(): number {
    return this.radius < 0 ? 0 : this.radius * 2;
  }

  /** Returns the surface area of this sphere (`0` if empty). */
  surfaceArea(): number {
    return this.radius < 0 ? 0 : FOUR_PI * this.radius * this.radius;
  }

  /** Returns the volume of this sphere (`0` if empty). */
  volume(): number {
    return this.radius < 0 ? 0 : FOUR_THIRDS_PI * this.radius * this.radius * this.radius;
  }

  //////// Transformations & bounding operations (in-place)

  /** Translates `center` by `offset`. No-op if this sphere is empty. */
  translate(offset: ReadonlyVec3): this {
    if (this.radius < 0) {
      return this;
    }
    this.center.x += offset.x;
    this.center.y += offset.y;
    this.center.z += offset.z;
    return this;
  }

  /** Scales `radius` around `center` by `Math.abs(factor)`. No-op if this sphere is empty. */
  scale(factor: number): this {
    if (this.radius < 0) {
      return this;
    }
    this.radius *= Math.abs(factor);
    return this;
  }

  /**
   * Expands (or shrinks) `radius` by `delta`, clamping to `0` when shrinking.
   * No-op if this sphere is empty.
   */
  expandByScalar(delta: number): this {
    if (this.radius < 0) {
      return this;
    }
    this.radius = Math.max(0, this.radius + delta);
    return this;
  }

  /**
   * Expands this sphere minimally to include `point`.
   * If this sphere is empty, initializes it at `point` with `radius = 0`.
   */
  expandByPoint(point: ReadonlyVec3): this {
    if (this.radius < 0) {
      this.center.set(point.x, point.y, point.z);
      this.radius = 0;
      return this;
    }
    const dx = point.x - this.center.x;
    const dy = point.y - this.center.y;
    const dz = point.z - this.center.z;
    const distSq = dx * dx + dy * dy + dz * dz;
    if (distSq > this.radius * this.radius) {
      const dist = Math.sqrt(distSq);
      const halfDelta = (dist - this.radius) * 0.5;
      this.radius += halfDelta;
      const factor = halfDelta / dist;
      this.center.x += dx * factor;
      this.center.y += dy * factor;
      this.center.z += dz * factor;
    }
    return this;
  }

  /**
   * Expands this sphere to the minimal sphere enclosing both this sphere and `s`.
   * Handles empty spheres cleanly.
   */
  union(s: ReadonlySphere): this {
    if (s.radius < 0) {
      return this;
    }
    if (this.radius < 0) {
      return this.copy(s);
    }

    const dx = s.center.x - this.center.x;
    const dy = s.center.y - this.center.y;
    const dz = s.center.z - this.center.z;
    const distSq = dx * dx + dy * dy + dz * dz;

    if (distSq === 0) {
      if (s.radius > this.radius) {
        this.radius = s.radius;
      }
      return this;
    }

    const dist = Math.sqrt(distSq);
    if (dist + s.radius <= this.radius) {
      return this;
    }
    if (dist + this.radius <= s.radius) {
      return this.copy(s);
    }

    const newRadius = (dist + this.radius + s.radius) * 0.5;
    const factor = (newRadius - this.radius) / dist;
    this.center.x += dx * factor;
    this.center.y += dy * factor;
    this.center.z += dz * factor;
    this.radius = newRadius;
    return this;
  }

  /** Sets this sphere from two endpoints of a diameter. */
  fromDiameter(a: ReadonlyVec3, b: ReadonlyVec3): this {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const bx = b.x;
    const by = b.y;
    const bz = b.z;
    this.center.set((ax + bx) * 0.5, (ay + by) * 0.5, (az + bz) * 0.5);
    this.radius = Math.hypot(bx - ax, by - ay, bz - az) * 0.5;
    return this;
  }

  /**
   * Fits a bounding sphere around `points` using the AABB midpoint as center.
   * Sets this sphere to empty if `points` is empty.
   */
  fromPoints(points: ArrayLike<ReadonlyVec3>): this {
    const len = points.length;
    if (len === 0) {
      return this.makeEmpty();
    }
    if (len === 1) {
      this.center.set(points[0].x, points[0].y, points[0].z);
      this.radius = 0;
      return this;
    }

    let minX = points[0].x;
    let maxX = minX;
    let minY = points[0].y;
    let maxY = minY;
    let minZ = points[0].z;
    let maxZ = minZ;

    for (let i = 1; i < len; i++) {
      const p = points[i];
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
      if (p.z < minZ) minZ = p.z;
      if (p.z > maxZ) maxZ = p.z;
    }

    const cx = (minX + maxX) * 0.5;
    const cy = (minY + maxY) * 0.5;
    const cz = (minZ + maxZ) * 0.5;
    let maxDistSq = 0;

    for (let i = 0; i < len; i++) {
      const dx = points[i].x - cx;
      const dy = points[i].y - cy;
      const dz = points[i].z - cz;
      const distSq = dx * dx + dy * dy + dz * dz;
      if (distSq > maxDistSq) {
        maxDistSq = distSq;
      }
    }

    this.center.set(cx, cy, cz);
    this.radius = Math.sqrt(maxDistSq);
    return this;
  }

  /**
   * Transforms this sphere by a 3D TRS transform `t`.
   * Transforms `center` as a point and scales `radius` by `max(|scale.x|, |scale.y|, |scale.z|)`
   * to remain a valid bounding sphere under non-uniform scale. No-op if empty.
   */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    if (this.radius < 0) {
      return this;
    }
    const vx = this.center.x * t.scale.x;
    const vy = this.center.y * t.scale.y;
    const vz = this.center.z * t.scale.z;

    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    this.center.x = vx + qw * tx + (qy * tz - qz * ty) + t.position.x;
    this.center.y = vy + qw * ty + (qz * tx - qx * tz) + t.position.y;
    this.center.z = vz + qw * tz + (qx * ty - qy * tx) + t.position.z;
    this.radius *= Math.max(Math.abs(t.scale.x), Math.abs(t.scale.y), Math.abs(t.scale.z));
    return this;
  }

  /**
   * Transforms this sphere by a 3D affine 4x4 column-major matrix `m`.
   * Transforms `center` as a 3D point and scales `radius` by the largest singular value
   * `sigma_max` of the upper-left 3x3 linear part (guaranteed enclosing even under shear).
   * No-op if empty.
   */
  transformByMat4(m: ReadonlyMat4): this {
    if (this.radius < 0) {
      return this;
    }
    const x = this.center.x;
    const y = this.center.y;
    const z = this.center.z;
    this.center.x = m.m00 * x + m.m01 * y + m.m02 * z + m.m03;
    this.center.y = m.m10 * x + m.m11 * y + m.m12 * z + m.m13;
    this.center.z = m.m20 * x + m.m21 * y + m.m22 * z + m.m23;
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

  /** Linearly interpolates `center` and `radius` toward `s` by factor `t`. */
  lerp(s: ReadonlySphere, t: number): this {
    this.center.x += (s.center.x - this.center.x) * t;
    this.center.y += (s.center.y - this.center.y) * t;
    this.center.z += (s.center.z - this.center.z) * t;
    this.radius += (s.radius - this.radius) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the signed Euclidean distance from this sphere's surface to `p`:
   * negative inside, `0` on the surface, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    if (this.radius < 0) {
      return Infinity;
    }
    return Math.hypot(p.x - this.center.x, p.y - this.center.y, p.z - this.center.z) - this.radius;
  }

  /**
   * Returns the Euclidean distance from this sphere's volume to `p` (`0` if inside or on the surface,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec3): number {
    if (this.radius < 0) {
      return Infinity;
    }
    return Math.max(
      0,
      Math.hypot(p.x - this.center.x, p.y - this.center.y, p.z - this.center.z) - this.radius,
    );
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Sphere.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this sphere's volume into `out`.
   * If `p` is inside or on the surface, copies `p`; otherwise projects `p` onto the surface.
   * If this sphere is empty, writes `center` into `out`.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (this.radius < 0) {
      return out.set(this.center.x, this.center.y, this.center.z);
    }
    const dx = p.x - this.center.x;
    const dy = p.y - this.center.y;
    const dz = p.z - this.center.z;
    const distSq = dx * dx + dy * dy + dz * dz;
    if (distSq <= this.radius * this.radius) {
      return out.set(p.x, p.y, p.z);
    }
    const factor = this.radius / Math.sqrt(distSq);
    return out.set(
      this.center.x + dx * factor,
      this.center.y + dy * factor,
      this.center.z + dz * factor,
    );
  }

  /**
   * Returns the point on this sphere's surface at spherical angles `(theta, phi)` into `out`
   * (right-handed, Y-up): `phi` is the polar angle from `+Y` (`[0, π]`) and `theta` is the
   * azimuth angle around `+Y` from `+Z` toward `+X`.
   * If empty, returns `center`.
   */
  pointAtSpherical(theta: number, phi: number, out = new Vec3()): Vec3 {
    const r = this.radius < 0 ? 0 : this.radius;
    const sinPhiR = Math.sin(phi) * r;
    return out.set(
      this.center.x + sinPhiR * Math.sin(theta),
      this.center.y + Math.cos(phi) * r,
      this.center.z + sinPhiR * Math.cos(theta),
    );
  }

  /** Writes the farthest point on this sphere in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Sphere.getSupport(this, direction, out);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of this sphere into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return Sphere.getBounds(this, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this sphere is empty (`radius < 0`). */
  isEmpty(): boolean {
    return this.radius < 0;
  }

  /** Returns `true` if this sphere strictly equals `s`. */
  equals(s: ReadonlySphere): boolean {
    return (
      this.center.x === s.center.x &&
      this.center.y === s.center.y &&
      this.center.z === s.center.z &&
      this.radius === s.radius
    );
  }

  /** Returns `true` if `center` and `radius` are within `epsilon` of `s`. */
  approxEquals(s: ReadonlySphere, epsilon = Sphere.EPSILON): boolean {
    return (
      Math.abs(this.center.x - s.center.x) <= epsilon &&
      Math.abs(this.center.y - s.center.y) <= epsilon &&
      Math.abs(this.center.z - s.center.z) <= epsilon &&
      Math.abs(this.radius - s.radius) <= epsilon
    );
  }

  /** Returns `true` if `center` components and `radius` are finite numbers. */
  isFinite(): boolean {
    return this.center.isFinite() && Number.isFinite(this.radius);
  }

  toString(): string {
    return `Sphere(center=(${this.center.x}, ${this.center.y}, ${this.center.z}), radius=${this.radius})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `s` into `out`. */
  static from(s: ReadonlySphere, out = new Sphere()): Sphere {
    return out.copy(s);
  }

  /** Creates a sphere from center `(x, y, z)` and `radius` into `out`. */
  static fromCenterRadius(
    x: number,
    y: number,
    z: number,
    radius: number,
    out = new Sphere(),
  ): Sphere {
    out.center.set(x, y, z);
    out.radius = radius;
    return out;
  }

  /** Creates a sphere from two endpoints of a diameter into `out`. */
  static fromDiameter(a: ReadonlyVec3, b: ReadonlyVec3, out = new Sphere()): Sphere {
    return out.fromDiameter(a, b);
  }

  /** Fits a bounding sphere around `points` into `out`. */
  static fromPoints(points: ArrayLike<ReadonlyVec3>, out = new Sphere()): Sphere {
    return out.fromPoints(points);
  }

  /** Reads `[cx, cy, cz, radius]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Sphere()): Sphere {
    return out.fromArray(array, offset);
  }

  /** Writes `[cx, cy, cz, radius]` of `s` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  static toArray(s: ReadonlySphere): [number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(s: ReadonlySphere, out: T, offset?: number): T;
  static toArray(
    s: ReadonlySphere,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [s.center.x, s.center.y, s.center.z, s.radius];
    }
    out[offset] = s.center.x;
    out[offset + 1] = s.center.y;
    out[offset + 2] = s.center.z;
    out[offset + 3] = s.radius;
    return out;
  }

  /** Reads `(center.x, center.y, center.z, radius)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    zs: ArrayLike<number>,
    radii: ArrayLike<number>,
    index: number,
    out = new Sphere(),
  ): Sphere {
    return out.fromSoA(xs, ys, zs, radii, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `s` by `offset` into `out`. */
  static translate(s: ReadonlySphere, offset: ReadonlyVec3, out = new Sphere()): Sphere {
    return out.copy(s).translate(offset);
  }

  /** Scales `s`'s radius by `Math.abs(factor)` into `out`. */
  static scale(s: ReadonlySphere, factor: number, out = new Sphere()): Sphere {
    return out.copy(s).scale(factor);
  }

  /** Expands `s`'s radius by `delta` (clamped to `0` when non-empty) into `out`. */
  static expandByScalar(s: ReadonlySphere, delta: number, out = new Sphere()): Sphere {
    return out.copy(s).expandByScalar(delta);
  }

  /** Expands `s` minimally to include `point` into `out`. */
  static expandByPoint(s: ReadonlySphere, point: ReadonlyVec3, out = new Sphere()): Sphere {
    return out.copy(s).expandByPoint(point);
  }

  /** Writes the minimal sphere enclosing both `a` and `b` into `out`. */
  static union(a: ReadonlySphere, b: ReadonlySphere, out = new Sphere()): Sphere {
    if (out === b) {
      return out.union(a);
    }
    return out.copy(a).union(b);
  }

  /** Transforms `s` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    s: ReadonlySphere,
    t: ReadonlyTransform3D,
    out = new Sphere(),
  ): Sphere {
    return out.copy(s).transformByTransform3D(t);
  }

  /** Transforms `s` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(s: ReadonlySphere, m: ReadonlyMat4, out = new Sphere()): Sphere {
    return out.copy(s).transformByMat4(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlySphere, b: ReadonlySphere, t: number, out = new Sphere()): Sphere {
    const ax = a.center.x;
    const ay = a.center.y;
    const az = a.center.z;
    const ar = a.radius;
    out.center.x = ax + (b.center.x - ax) * t;
    out.center.y = ay + (b.center.y - ay) * t;
    out.center.z = az + (b.center.z - az) * t;
    out.radius = ar + (b.radius - ar) * t;
    return out;
  }

  /** Clamps `p` to `s`'s volume into `out`. */
  static clampPoint(s: ReadonlySphere, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (s.radius < 0) {
      return out.set(s.center.x, s.center.y, s.center.z);
    }
    const dx = p.x - s.center.x;
    const dy = p.y - s.center.y;
    const dz = p.z - s.center.z;
    const distSq = dx * dx + dy * dy + dz * dz;
    if (distSq <= s.radius * s.radius) {
      return out.set(p.x, p.y, p.z);
    }
    const factor = s.radius / Math.sqrt(distSq);
    return out.set(s.center.x + dx * factor, s.center.y + dy * factor, s.center.z + dz * factor);
  }

  /** Returns the point on `s`'s surface at spherical angles `(theta, phi)` into `out`. */
  static pointAtSpherical(s: ReadonlySphere, theta: number, phi: number, out = new Vec3()): Vec3 {
    const r = s.radius < 0 ? 0 : s.radius;
    const sinPhiR = Math.sin(phi) * r;
    return out.set(
      s.center.x + sinPhiR * Math.sin(theta),
      s.center.y + Math.cos(phi) * r,
      s.center.z + sinPhiR * Math.cos(theta),
    );
  }

  /** Writes the farthest point on `s` in `direction` (convex support point) into `out`. */
  static getSupport(s: ReadonlySphere, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (s.radius < 0) {
      return out.set(0, 0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    const len = Math.hypot(dx, dy, dz);
    if (len > 0) {
      const scale = s.radius / len;
      return out.set(s.center.x + dx * scale, s.center.y + dy * scale, s.center.z + dz * scale);
    }
    return out.set(s.center.x, s.center.y, s.center.z);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of `s` into `out`. */
  static getBounds(s: ReadonlySphere, out = new AABB3D()): AABB3D {
    if (s.radius < 0) {
      return out.makeEmpty();
    }
    out.min.set(s.center.x - s.radius, s.center.y - s.radius, s.center.z - s.radius);
    out.max.set(s.center.x + s.radius, s.center.y + s.radius, s.center.z + s.radius);
    return out;
  }

  //////// Static scalar & query operations

  /** Returns the diameter of `s` (`0` if empty). */
  static diameter(s: ReadonlySphere): number {
    return s.radius < 0 ? 0 : s.radius * 2;
  }

  /** Returns the surface area of `s` (`0` if empty). */
  static surfaceArea(s: ReadonlySphere): number {
    return s.radius < 0 ? 0 : FOUR_PI * s.radius * s.radius;
  }

  /** Returns the volume of `s` (`0` if empty). */
  static volume(s: ReadonlySphere): number {
    return s.radius < 0 ? 0 : FOUR_THIRDS_PI * s.radius * s.radius * s.radius;
  }

  /** Returns `true` if `s` is empty (`radius < 0`). */
  static isEmpty(s: ReadonlySphere): boolean {
    return s.radius < 0;
  }

  /** Returns the signed Euclidean distance from `s`'s surface to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(s: ReadonlySphere, p: ReadonlyVec3): number {
    if (s.radius < 0) {
      return Infinity;
    }
    return Math.hypot(p.x - s.center.x, p.y - s.center.y, p.z - s.center.z) - s.radius;
  }

  /** Returns the Euclidean distance from `s`'s volume to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(s: ReadonlySphere, p: ReadonlyVec3): number {
    if (s.radius < 0) {
      return Infinity;
    }
    return Math.max(0, Math.hypot(p.x - s.center.x, p.y - s.center.y, p.z - s.center.z) - s.radius);
  }

  /** Returns the squared Euclidean distance from `s` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(s: ReadonlySphere, p: ReadonlyVec3): number {
    if (s.radius < 0) {
      return Infinity;
    }
    const dx = p.x - s.center.x;
    const dy = p.y - s.center.y;
    const dz = p.z - s.center.z;
    const distSq = dx * dx + dy * dy + dz * dz;
    if (distSq <= s.radius * s.radius) {
      return 0;
    }
    const d = Math.sqrt(distSq) - s.radius;
    return d * d;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlySphere, b: ReadonlySphere): boolean {
    return (
      a.center.x === b.center.x &&
      a.center.y === b.center.y &&
      a.center.z === b.center.z &&
      a.radius === b.radius
    );
  }

  /** Returns `true` if `center` and `radius` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlySphere, b: ReadonlySphere, epsilon = Sphere.EPSILON): boolean {
    return (
      Math.abs(a.center.x - b.center.x) <= epsilon &&
      Math.abs(a.center.y - b.center.y) <= epsilon &&
      Math.abs(a.center.z - b.center.z) <= epsilon &&
      Math.abs(a.radius - b.radius) <= epsilon
    );
  }
}
