import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { AABB3D } from "./AABB3D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D axis-aligned (Y-up) cylinder-like object with `center`, `radius`, and `height`. */
export interface CylinderLike {
  center: Vec3Like;
  radius: number;
  height: number;
}

/** A read-only 3D axis-aligned (Y-up) cylinder-like object with `center`, `radius`, and `height`. */
export interface ReadonlyCylinder {
  readonly center: ReadonlyVec3;
  readonly radius: number;
  readonly height: number;
}

const TWO_PI = Math.PI * 2;

/**
 * 3D axis-aligned Y-up cylinder defined by `center`, `radius`, and total `height` (right-handed, Y-up).
 *
 * The cylinder spans `[center.y - height / 2, center.y + height / 2]` along the Y axis
 * with circular cross-section of `radius` in the XZ plane.
 *
 * A negative `radius` or `height` represents an empty bounding cylinder (see `makeEmpty()` / `isEmpty()`),
 * allowing incremental accumulation with `expandByPoint()` and `union()`.
 */
export class Cylinder implements CylinderLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 5;

  /** Frozen zero-size cylinder at the origin (`center = (0, 0, 0)`, `radius = 0`, `height = 0`). */
  static readonly ZERO: ReadonlyCylinder = /* @__PURE__ */ (() => {
    const c = new Cylinder(undefined, 0, 0);
    Object.freeze(c.center);
    return Object.freeze(c);
  })();

  /** Frozen unit cylinder at the origin (`center = (0, 0, 0)`, `radius = 1`, `height = 1`). */
  static readonly UNIT: ReadonlyCylinder = /* @__PURE__ */ (() => {
    const c = new Cylinder(undefined, 1, 1);
    Object.freeze(c.center);
    return Object.freeze(c);
  })();

  //////// Properties

  readonly center: Vec3;
  radius: number;
  height: number;

  //////// Constructor

  /**
   * Creates a new 3D axis-aligned Y-up cylinder.
   * Defaults to `center = (0, 0, 0)`, `radius = 0`, and `height = 0`.
   */
  constructor(center?: ReadonlyVec3, radius = 0, height = 0) {
    this.center = center ? new Vec3(center.x, center.y, center.z) : new Vec3(0, 0, 0);
    this.radius = radius;
    this.height = height;
  }

  //////// Public methods

  /** Sets `center`, `radius`, and `height`. */
  set(center: ReadonlyVec3, radius: number, height: number): this {
    this.center.set(center.x, center.y, center.z);
    this.radius = radius;
    this.height = height;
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

  /** Sets the height. */
  setHeight(height: number): this {
    this.height = height;
    return this;
  }

  /** Resets this cylinder to `center = (0, 0, 0)`, `radius = 0`, and `height = 0`. */
  zero(): this {
    this.center.set(0, 0, 0);
    this.radius = 0;
    this.height = 0;
    return this;
  }

  /** Resets this cylinder to the empty state (`center = (0, 0, 0)`, `radius = -1`, `height = -1`). */
  makeEmpty(): this {
    this.center.set(0, 0, 0);
    this.radius = -1;
    this.height = -1;
    return this;
  }

  /** Copies `center`, `radius`, and `height` from `c`. */
  copy(c: ReadonlyCylinder): this {
    this.center.set(c.center.x, c.center.y, c.center.z);
    this.radius = c.radius;
    this.height = c.height;
    return this;
  }

  /** Returns a new `Cylinder` with the same `center`, `radius`, and `height`. */
  clone(): Cylinder {
    return new Cylinder(this.center, this.radius, this.height);
  }

  /** Reads `[cx, cy, cz, radius, height]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.center.set(array[offset], array[offset + 1], array[offset + 2]);
    this.radius = array[offset + 3];
    this.height = array[offset + 4];
    return this;
  }

  /** Writes `[cx, cy, cz, radius, height]` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  toArray(): [number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.center.x, this.center.y, this.center.z, this.radius, this.height];
    }
    out[offset] = this.center.x;
    out[offset + 1] = this.center.y;
    out[offset + 2] = this.center.z;
    out[offset + 3] = this.radius;
    out[offset + 4] = this.height;
    return out;
  }

  /** Reads `(center.x, center.y, center.z, radius, height)` from separate SoA buffers at `index`. */
  fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    zs: ArrayLike<number>,
    radii: ArrayLike<number>,
    heights: ArrayLike<number>,
    index: number,
  ): this {
    this.center.set(xs[index], ys[index], zs[index]);
    this.radius = radii[index];
    this.height = heights[index];
    return this;
  }

  /** Writes `(center.x, center.y, center.z, radius, height)` into separate SoA buffers at `index`. */
  toSoA(
    xs: MutableArrayLike<number>,
    ys: MutableArrayLike<number>,
    zs: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    heights: MutableArrayLike<number>,
    index: number,
  ): this {
    xs[index] = this.center.x;
    ys[index] = this.center.y;
    zs[index] = this.center.z;
    radii[index] = this.radius;
    heights[index] = this.height;
    return this;
  }

  //////// Construction & fitting helpers

  /**
   * Fits an axis-aligned Y-up bounding cylinder around `points` using the AABB midpoint as center.
   * Sets this cylinder to empty if `points` is empty.
   */
  fromPoints(points: ArrayLike<ReadonlyVec3>): this {
    const len = points.length;
    if (len === 0) {
      return this.makeEmpty();
    }
    if (len === 1) {
      this.center.set(points[0].x, points[0].y, points[0].z);
      this.radius = 0;
      this.height = 0;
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
      const dz = points[i].z - cz;
      const distSq = dx * dx + dz * dz;
      if (distSq > maxDistSq) {
        maxDistSq = distSq;
      }
    }

    this.center.set(cx, cy, cz);
    this.radius = Math.sqrt(maxDistSq);
    this.height = maxY - minY;
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the diameter (`2 * radius`), or `0` if empty. */
  diameter(): number {
    return this.isEmpty() ? 0 : this.radius * 2;
  }

  /** Returns `height / 2`, or `0` if empty. */
  halfHeight(): number {
    return this.isEmpty() ? 0 : this.height * 0.5;
  }

  /** Returns the minimum Y coordinate (`center.y - height / 2`), or `Infinity` if empty. */
  minY(): number {
    return this.isEmpty() ? Infinity : this.center.y - this.height * 0.5;
  }

  /** Returns the maximum Y coordinate (`center.y + height / 2`), or `-Infinity` if empty. */
  maxY(): number {
    return this.isEmpty() ? -Infinity : this.center.y + this.height * 0.5;
  }

  /** Writes the center of the top cap `(center.x, center.y + height / 2, center.z)` into `out` (`center` if empty). */
  getTopCenter(out = new Vec3()): Vec3 {
    const hh = this.isEmpty() ? 0 : this.height * 0.5;
    return out.set(this.center.x, this.center.y + hh, this.center.z);
  }

  /** Writes the center of the bottom cap `(center.x, center.y - height / 2, center.z)` into `out` (`center` if empty). */
  getBottomCenter(out = new Vec3()): Vec3 {
    const hh = this.isEmpty() ? 0 : this.height * 0.5;
    return out.set(this.center.x, this.center.y - hh, this.center.z);
  }

  /** Returns the lateral (curved side) surface area (`2 * π * r * h`), or `0` if empty. */
  lateralArea(): number {
    return this.isEmpty() ? 0 : TWO_PI * this.radius * this.height;
  }

  /** Returns the total surface area (`2 * π * r * (r + h)`), or `0` if empty. */
  surfaceArea(): number {
    return this.isEmpty() ? 0 : TWO_PI * this.radius * (this.radius + this.height);
  }

  /** Returns the volume (`π * r^2 * h`), or `0` if empty. */
  volume(): number {
    return this.isEmpty() ? 0 : Math.PI * this.radius * this.radius * this.height;
  }

  //////// Transformations & bounding operations (in-place)

  /** Translates `center` by `offset`. No-op if empty. */
  translate(offset: ReadonlyVec3): this {
    if (this.isEmpty()) {
      return this;
    }
    this.center.x += offset.x;
    this.center.y += offset.y;
    this.center.z += offset.z;
    return this;
  }

  /** Scales `radius` and `height` uniformly around `center` by `Math.abs(factor)`. No-op if empty. */
  scale(factor: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const f = Math.abs(factor);
    this.radius *= f;
    this.height *= f;
    return this;
  }

  /** Scales `radius` by `max(|v.x|, |v.z|)` and `height` by `|v.y|` around `center`. No-op if empty. */
  scaleBy(v: ReadonlyVec3): this {
    if (this.isEmpty()) {
      return this;
    }
    this.radius *= Math.max(Math.abs(v.x), Math.abs(v.z));
    this.height *= Math.abs(v.y);
    return this;
  }

  /**
   * Expands (or shrinks) `radius` by `delta` and each Y cap by `delta` (total `height` by `2 * delta`),
   * clamping to `0` when shrinking. No-op if empty.
   */
  expandByScalar(delta: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.radius = Math.max(0, this.radius + delta);
    this.height = Math.max(0, this.height + delta * 2);
    return this;
  }

  /**
   * Expands this cylinder minimally to include `point`.
   * If empty, initializes it at `point` with `radius = 0` and `height = 0`.
   */
  expandByPoint(point: ReadonlyVec3): this {
    if (this.isEmpty()) {
      this.center.set(point.x, point.y, point.z);
      this.radius = 0;
      this.height = 0;
      return this;
    }

    // Expand Y span
    const minY = Math.min(this.center.y - this.height * 0.5, point.y);
    const maxY = Math.max(this.center.y + this.height * 0.5, point.y);
    this.center.y = (minY + maxY) * 0.5;
    this.height = maxY - minY;

    // Expand XZ disk minimally (same as Circle.expandByPoint)
    const dx = point.x - this.center.x;
    const dz = point.z - this.center.z;
    const distSq = dx * dx + dz * dz;
    if (distSq > this.radius * this.radius) {
      const dist = Math.sqrt(distSq);
      const halfDelta = (dist - this.radius) * 0.5;
      this.radius += halfDelta;
      const factor = halfDelta / dist;
      this.center.x += dx * factor;
      this.center.z += dz * factor;
    }
    return this;
  }

  /**
   * Expands this cylinder to the minimal Y-up cylinder enclosing both this cylinder and `c`.
   * Handles empty cylinders cleanly.
   */
  union(c: ReadonlyCylinder): this {
    if (c.radius < 0 || c.height < 0) {
      return this;
    }
    if (this.isEmpty()) {
      return this.copy(c);
    }

    // Union Y span
    const minY = Math.min(this.center.y - this.height * 0.5, c.center.y - c.height * 0.5);
    const maxY = Math.max(this.center.y + this.height * 0.5, c.center.y + c.height * 0.5);
    this.center.y = (minY + maxY) * 0.5;
    this.height = maxY - minY;

    // Union XZ disk
    const dx = c.center.x - this.center.x;
    const dz = c.center.z - this.center.z;
    const distSq = dx * dx + dz * dz;

    if (distSq === 0) {
      if (c.radius > this.radius) {
        this.radius = c.radius;
      }
      return this;
    }

    const dist = Math.sqrt(distSq);
    if (dist + c.radius <= this.radius) {
      return this;
    }
    if (dist + this.radius <= c.radius) {
      this.center.x = c.center.x;
      this.center.z = c.center.z;
      this.radius = c.radius;
      return this;
    }

    const newRadius = (dist + this.radius + c.radius) * 0.5;
    const factor = (newRadius - this.radius) / dist;
    this.center.x += dx * factor;
    this.center.z += dz * factor;
    this.radius = newRadius;
    return this;
  }

  /**
   * Transforms this cylinder by a 3D TRS transform `t` and refits a bounding Y-up cylinder.
   * No-op if empty.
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

    const cx = this.center.x;
    const cy = this.center.y;
    const cz = this.center.z;
    this.center.x = m00 * cx + m01 * cy + m02 * cz + t.position.x;
    this.center.y = m10 * cx + m11 * cy + m12 * cz + t.position.y;
    this.center.z = m20 * cx + m21 * cy + m22 * cz + t.position.z;

    const r = this.radius;
    const h = this.height;

    const newHeight = h * Math.abs(m11) + 2 * r * Math.hypot(m10, m12);
    const p = m00 * m00 + m20 * m20;
    const q = m02 * m02 + m22 * m22;
    const k = m00 * m02 + m20 * m22;
    const maxSingularXZ = Math.sqrt(0.5 * (p + q + Math.hypot(p - q, 2 * k)));
    const newRadius = r * maxSingularXZ + h * 0.5 * Math.hypot(m01, m21);

    this.radius = newRadius;
    this.height = newHeight;
    return this;
  }

  /**
   * Transforms this cylinder by a 3D affine 4x4 column-major matrix `m` and refits a bounding Y-up cylinder.
   * No-op if empty.
   */
  transformByMat4(m: ReadonlyMat4): this {
    if (this.isEmpty()) {
      return this;
    }
    const cx = this.center.x;
    const cy = this.center.y;
    const cz = this.center.z;
    this.center.x = m.m00 * cx + m.m01 * cy + m.m02 * cz + m.m03;
    this.center.y = m.m10 * cx + m.m11 * cy + m.m12 * cz + m.m13;
    this.center.z = m.m20 * cx + m.m21 * cy + m.m22 * cz + m.m23;

    const r = this.radius;
    const h = this.height;

    const newHeight = h * Math.abs(m.m11) + 2 * r * Math.hypot(m.m10, m.m12);
    const p = m.m00 * m.m00 + m.m20 * m.m20;
    const q = m.m02 * m.m02 + m.m22 * m.m22;
    const k = m.m00 * m.m02 + m.m20 * m.m22;
    const maxSingularXZ = Math.sqrt(0.5 * (p + q + Math.hypot(p - q, 2 * k)));
    const newRadius = r * maxSingularXZ + h * 0.5 * Math.hypot(m.m01, m.m21);

    this.radius = newRadius;
    this.height = newHeight;
    return this;
  }

  /** Linearly interpolates `center`, `radius`, and `height` toward `c` by factor `t`. */
  lerp(c: ReadonlyCylinder, t: number): this {
    this.center.x += (c.center.x - this.center.x) * t;
    this.center.y += (c.center.y - this.center.y) * t;
    this.center.z += (c.center.z - this.center.z) * t;
    this.radius += (c.radius - this.radius) * t;
    this.height += (c.height - this.height) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the signed Euclidean distance from this cylinder's surface to `p`:
   * negative inside, `0` on the surface, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return Cylinder.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this cylinder's volume to `p` (`0` if inside or on the surface,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec3): number {
    return Cylinder.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Cylinder.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this cylinder's volume into `out`.
   * If `p` is inside or on the surface, copies `p`; otherwise projects `p` onto the surface.
   * If this cylinder is empty, writes `center` into `out`.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Cylinder.clampPoint(this, p, out);
  }

  /** Writes the farthest point on this cylinder in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Cylinder.getSupport(this, direction, out);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of this cylinder into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return Cylinder.getBounds(this, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this cylinder is empty (`radius < 0 || height < 0`). */
  isEmpty(): boolean {
    return this.radius < 0 || this.height < 0;
  }

  /** Returns `true` if this cylinder strictly equals `c`. */
  equals(c: ReadonlyCylinder): boolean {
    return (
      this.center.x === c.center.x &&
      this.center.y === c.center.y &&
      this.center.z === c.center.z &&
      this.radius === c.radius &&
      this.height === c.height
    );
  }

  /** Returns `true` if `center`, `radius`, and `height` are within `epsilon` of `c`. */
  approxEquals(c: ReadonlyCylinder, epsilon = Cylinder.EPSILON): boolean {
    return (
      Math.abs(this.center.x - c.center.x) <= epsilon &&
      Math.abs(this.center.y - c.center.y) <= epsilon &&
      Math.abs(this.center.z - c.center.z) <= epsilon &&
      Math.abs(this.radius - c.radius) <= epsilon &&
      Math.abs(this.height - c.height) <= epsilon
    );
  }

  /** Returns `true` if `center`, `radius`, and `height` are finite numbers. */
  isFinite(): boolean {
    return this.center.isFinite() && Number.isFinite(this.radius) && Number.isFinite(this.height);
  }

  toString(): string {
    return `Cylinder(center=(${this.center.x}, ${this.center.y}, ${this.center.z}), radius=${this.radius}, height=${this.height})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `c` into `out`. */
  static from(c: ReadonlyCylinder, out = new Cylinder()): Cylinder {
    return out.copy(c);
  }

  /** Fits an axis-aligned Y-up bounding cylinder around `points` into `out`. */
  static fromPoints(points: ArrayLike<ReadonlyVec3>, out = new Cylinder()): Cylinder {
    return out.fromPoints(points);
  }

  /** Reads `[cx, cy, cz, radius, height]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Cylinder()): Cylinder {
    return out.fromArray(array, offset);
  }

  /** Writes `[cx, cy, cz, radius, height]` of `c` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  static toArray(c: ReadonlyCylinder): [number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    c: ReadonlyCylinder,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    c: ReadonlyCylinder,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [c.center.x, c.center.y, c.center.z, c.radius, c.height];
    }
    out[offset] = c.center.x;
    out[offset + 1] = c.center.y;
    out[offset + 2] = c.center.z;
    out[offset + 3] = c.radius;
    out[offset + 4] = c.height;
    return out;
  }

  /** Reads `(center.x, center.y, center.z, radius, height)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    zs: ArrayLike<number>,
    radii: ArrayLike<number>,
    heights: ArrayLike<number>,
    index: number,
    out = new Cylinder(),
  ): Cylinder {
    return out.fromSoA(xs, ys, zs, radii, heights, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `c` by `offset` into `out`. */
  static translate(c: ReadonlyCylinder, offset: ReadonlyVec3, out = new Cylinder()): Cylinder {
    return out.copy(c).translate(offset);
  }

  /** Scales `c` uniformly around its center by `Math.abs(factor)` into `out`. */
  static scale(c: ReadonlyCylinder, factor: number, out = new Cylinder()): Cylinder {
    return out.copy(c).scale(factor);
  }

  /** Scales `c`'s radius by `max(|v.x|, |v.z|)` and height by `|v.y|` into `out`. */
  static scaleBy(c: ReadonlyCylinder, v: ReadonlyVec3, out = new Cylinder()): Cylinder {
    return out.copy(c).scaleBy(v);
  }

  /** Expands `c`'s radius by `delta` and height by `2 * delta` into `out`. */
  static expandByScalar(c: ReadonlyCylinder, delta: number, out = new Cylinder()): Cylinder {
    return out.copy(c).expandByScalar(delta);
  }

  /** Expands `c` minimally to include `point` into `out`. */
  static expandByPoint(c: ReadonlyCylinder, point: ReadonlyVec3, out = new Cylinder()): Cylinder {
    return out.copy(c).expandByPoint(point);
  }

  /** Writes the minimal Y-up cylinder enclosing both `a` and `b` into `out`. */
  static union(a: ReadonlyCylinder, b: ReadonlyCylinder, out = new Cylinder()): Cylinder {
    if (out === b) {
      return out.union(a);
    }
    return out.copy(a).union(b);
  }

  /** Transforms `c` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    c: ReadonlyCylinder,
    t: ReadonlyTransform3D,
    out = new Cylinder(),
  ): Cylinder {
    return out.copy(c).transformByTransform3D(t);
  }

  /** Transforms `c` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(c: ReadonlyCylinder, m: ReadonlyMat4, out = new Cylinder()): Cylinder {
    return out.copy(c).transformByMat4(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyCylinder, b: ReadonlyCylinder, t: number, out = new Cylinder()): Cylinder {
    const ax = a.center.x;
    const ay = a.center.y;
    const az = a.center.z;
    const ar = a.radius;
    const ah = a.height;
    out.center.x = ax + (b.center.x - ax) * t;
    out.center.y = ay + (b.center.y - ay) * t;
    out.center.z = az + (b.center.z - az) * t;
    out.radius = ar + (b.radius - ar) * t;
    out.height = ah + (b.height - ah) * t;
    return out;
  }

  /** Writes the center of the top cap of `c` into `out`. */
  static getTopCenter(c: ReadonlyCylinder, out = new Vec3()): Vec3 {
    const hh = c.radius < 0 || c.height < 0 ? 0 : c.height * 0.5;
    return out.set(c.center.x, c.center.y + hh, c.center.z);
  }

  /** Writes the center of the bottom cap of `c` into `out`. */
  static getBottomCenter(c: ReadonlyCylinder, out = new Vec3()): Vec3 {
    const hh = c.radius < 0 || c.height < 0 ? 0 : c.height * 0.5;
    return out.set(c.center.x, c.center.y - hh, c.center.z);
  }

  /** Clamps `p` to `c`'s volume into `out`. */
  static clampPoint(c: ReadonlyCylinder, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.radius < 0 || c.height < 0) {
      return out.set(c.center.x, c.center.y, c.center.z);
    }
    const hh = c.height * 0.5;
    const y = Math.max(c.center.y - hh, Math.min(c.center.y + hh, p.y));
    const dx = p.x - c.center.x;
    const dz = p.z - c.center.z;
    const distSq = dx * dx + dz * dz;
    if (distSq <= c.radius * c.radius) {
      return out.set(p.x, y, p.z);
    }
    const factor = c.radius / Math.sqrt(distSq);
    return out.set(c.center.x + dx * factor, y, c.center.z + dz * factor);
  }

  /** Writes the farthest point on `cyl` in `direction` (convex support point) into `out`. */
  static getSupport(cyl: ReadonlyCylinder, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (cyl.radius < 0 || cyl.height < 0) {
      return out.set(0, 0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    const y = cyl.center.y + (dy >= 0 ? cyl.height * 0.5 : -cyl.height * 0.5);
    const rLen = Math.hypot(dx, dz);
    if (rLen > 0) {
      const scale = cyl.radius / rLen;
      return out.set(cyl.center.x + dx * scale, y, cyl.center.z + dz * scale);
    }
    return out.set(cyl.center.x, y, cyl.center.z);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of `c` into `out`. */
  static getBounds(c: ReadonlyCylinder, out = new AABB3D()): AABB3D {
    if (c.radius < 0 || c.height < 0) {
      return out.makeEmpty();
    }
    const hh = c.height * 0.5;
    out.min.set(c.center.x - c.radius, c.center.y - hh, c.center.z - c.radius);
    out.max.set(c.center.x + c.radius, c.center.y + hh, c.center.z + c.radius);
    return out;
  }

  //////// Static scalar & query operations

  /** Returns the diameter of `c` (`0` if empty). */
  static diameter(c: ReadonlyCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : c.radius * 2;
  }

  /** Returns `height / 2` of `c` (`0` if empty). */
  static halfHeight(c: ReadonlyCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : c.height * 0.5;
  }

  /** Returns the lateral surface area of `c` (`0` if empty). */
  static lateralArea(c: ReadonlyCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : TWO_PI * c.radius * c.height;
  }

  /** Returns the total surface area of `c` (`0` if empty). */
  static surfaceArea(c: ReadonlyCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : TWO_PI * c.radius * (c.radius + c.height);
  }

  /** Returns the volume of `c` (`0` if empty). */
  static volume(c: ReadonlyCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : Math.PI * c.radius * c.radius * c.height;
  }

  /** Returns `true` if `c` is empty (`radius < 0 || height < 0`). */
  static isEmpty(c: ReadonlyCylinder): boolean {
    return c.radius < 0 || c.height < 0;
  }

  /** Returns the signed Euclidean distance from `c`'s surface to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(c: ReadonlyCylinder, p: ReadonlyVec3): number {
    if (c.radius < 0 || c.height < 0) {
      return Infinity;
    }
    const dr = Math.hypot(p.x - c.center.x, p.z - c.center.z) - c.radius;
    const dy = Math.abs(p.y - c.center.y) - c.height * 0.5;
    const outR = dr > 0 ? dr : 0;
    const outY = dy > 0 ? dy : 0;
    const outside = Math.hypot(outR, outY);
    const inside = Math.min(Math.max(dr, dy), 0);
    return outside + inside;
  }

  /** Returns the Euclidean distance from `c`'s volume to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(c: ReadonlyCylinder, p: ReadonlyVec3): number {
    if (c.radius < 0 || c.height < 0) {
      return Infinity;
    }
    const dr = Math.max(0, Math.hypot(p.x - c.center.x, p.z - c.center.z) - c.radius);
    const dy = Math.max(0, Math.abs(p.y - c.center.y) - c.height * 0.5);
    return Math.hypot(dr, dy);
  }

  /** Returns the squared Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(c: ReadonlyCylinder, p: ReadonlyVec3): number {
    if (c.radius < 0 || c.height < 0) {
      return Infinity;
    }
    const rx = p.x - c.center.x;
    const rz = p.z - c.center.z;
    const rSq = rx * rx + rz * rz;
    const dy = Math.max(0, Math.abs(p.y - c.center.y) - c.height * 0.5);
    if (rSq <= c.radius * c.radius) {
      return dy * dy;
    }
    const dr = Math.sqrt(rSq) - c.radius;
    return dr * dr + dy * dy;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyCylinder, b: ReadonlyCylinder): boolean {
    return (
      a.center.x === b.center.x &&
      a.center.y === b.center.y &&
      a.center.z === b.center.z &&
      a.radius === b.radius &&
      a.height === b.height
    );
  }

  /** Returns `true` if `center`, `radius`, and `height` of `a` and `b` are within `epsilon`. */
  static approxEquals(
    a: ReadonlyCylinder,
    b: ReadonlyCylinder,
    epsilon = Cylinder.EPSILON,
  ): boolean {
    return (
      Math.abs(a.center.x - b.center.x) <= epsilon &&
      Math.abs(a.center.y - b.center.y) <= epsilon &&
      Math.abs(a.center.z - b.center.z) <= epsilon &&
      Math.abs(a.radius - b.radius) <= epsilon &&
      Math.abs(a.height - b.height) <= epsilon
    );
  }
}
