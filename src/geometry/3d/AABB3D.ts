import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import type { ReadonlySphere } from "./Sphere.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D axis-aligned box-like object with `min` and `max` bounds. */
export interface AABB3DLike {
  min: Vec3Like;
  max: Vec3Like;
}

/** A read-only 3D axis-aligned box-like object with `min` and `max` bounds. */
export interface ReadonlyAABB3D {
  readonly min: ReadonlyVec3;
  readonly max: ReadonlyVec3;
}

/**
 * 3D axis-aligned box (AABB) defined by `min` and `max` bounds (right-handed, Y-up).
 *
 * A box with `max.x < min.x || max.y < min.y || max.z < min.z` represents an empty bounding box
 * (see `makeEmpty()` / `isEmpty()`), allowing incremental accumulation with `expandByPoint()`
 * and `union()`.
 */
export class AABB3D implements AABB3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 6;

  /** Frozen zero-volume box at the origin (`min = (0, 0, 0)`, `max = (0, 0, 0)`). */
  static readonly ZERO: ReadonlyAABB3D = /* @__PURE__ */ (() => {
    const c = new AABB3D();
    Object.freeze(c.min);
    Object.freeze(c.max);
    return Object.freeze(c);
  })();

  /** Frozen unit box (`min = (0, 0, 0)`, `max = (1, 1, 1)`). */
  static readonly UNIT: ReadonlyAABB3D = /* @__PURE__ */ (() => {
    const c = new AABB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 });
    Object.freeze(c.min);
    Object.freeze(c.max);
    return Object.freeze(c);
  })();

  //////// Properties

  readonly min: Vec3;
  readonly max: Vec3;

  //////// Constructor

  /**
   * Creates a new 3D axis-aligned box.
   * Defaults to `min = (0, 0, 0)` and `max = (0, 0, 0)`.
   */
  constructor(min?: ReadonlyVec3, max?: ReadonlyVec3) {
    this.min = min ? new Vec3(min.x, min.y, min.z) : new Vec3(0, 0, 0);
    this.max = max ? new Vec3(max.x, max.y, max.z) : new Vec3(0, 0, 0);
  }

  //////// Public methods

  /** Sets `min` and `max` bounds. */
  set(min: ReadonlyVec3, max: ReadonlyVec3): this {
    this.min.set(min.x, min.y, min.z);
    this.max.set(max.x, max.y, max.z);
    return this;
  }

  /** Sets the `min` bound components. */
  setMin(x: number, y: number, z: number): this {
    this.min.set(x, y, z);
    return this;
  }

  /** Copies `min` bound from `v`. */
  setMinVec(v: ReadonlyVec3): this {
    this.min.copy(v);
    return this;
  }

  /** Sets the `max` bound components. */
  setMax(x: number, y: number, z: number): this {
    this.max.set(x, y, z);
    return this;
  }

  /** Copies `max` bound from `v`. */
  setMaxVec(v: ReadonlyVec3): this {
    this.max.copy(v);
    return this;
  }

  /** Resets this box to `min = (0, 0, 0)` and `max = (0, 0, 0)`. */
  zero(): this {
    this.min.set(0, 0, 0);
    this.max.set(0, 0, 0);
    return this;
  }

  /** Resets this box to the empty state (`min = (+Infinity, +Infinity, +Infinity)`, `max = (-Infinity, -Infinity, -Infinity)`). */
  makeEmpty(): this {
    this.min.set(Infinity, Infinity, Infinity);
    this.max.set(-Infinity, -Infinity, -Infinity);
    return this;
  }

  /** Copies `min` and `max` from `c`. */
  copy(c: ReadonlyAABB3D): this {
    this.min.set(c.min.x, c.min.y, c.min.z);
    this.max.set(c.max.x, c.max.y, c.max.z);
    return this;
  }

  /** Returns a new `AABB3D` with the same `min` and `max`. */
  clone(): AABB3D {
    return new AABB3D(this.min, this.max);
  }

  /** Reads `[minX, minY, minZ, maxX, maxY, maxZ]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.min.set(array[offset], array[offset + 1], array[offset + 2]);
    this.max.set(array[offset + 3], array[offset + 4], array[offset + 5]);
    return this;
  }

  /** Writes `[minX, minY, minZ, maxX, maxY, maxZ]` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  toArray(): [number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.min.x, this.min.y, this.min.z, this.max.x, this.max.y, this.max.z];
    }
    out[offset] = this.min.x;
    out[offset + 1] = this.min.y;
    out[offset + 2] = this.min.z;
    out[offset + 3] = this.max.x;
    out[offset + 4] = this.max.y;
    out[offset + 5] = this.max.z;
    return out;
  }

  /** Reads `(min.x, min.y, min.z, max.x, max.y, max.z)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    minXs: ArrayLike<number>,
    minYs: ArrayLike<number>,
    minZs: ArrayLike<number>,
    maxXs: ArrayLike<number>,
    maxYs: ArrayLike<number>,
    maxZs: ArrayLike<number>,
    index: number,
  ): this {
    this.min.set(minXs[index], minYs[index], minZs[index]);
    this.max.set(maxXs[index], maxYs[index], maxZs[index]);
    return this;
  }

  /** Writes `(min.x, min.y, min.z, max.x, max.y, max.z)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    minXs: MutableArrayLike<number>,
    minYs: MutableArrayLike<number>,
    minZs: MutableArrayLike<number>,
    maxXs: MutableArrayLike<number>,
    maxYs: MutableArrayLike<number>,
    maxZs: MutableArrayLike<number>,
    index: number,
  ): this {
    minXs[index] = this.min.x;
    minYs[index] = this.min.y;
    minZs[index] = this.min.z;
    maxXs[index] = this.max.x;
    maxYs[index] = this.max.y;
    maxZs[index] = this.max.z;
    return this;
  }

  //////// Construction & fitting helpers

  /** Sets this box from its `min` corner `position` and `size` `(width, height, depth)`. */
  fromPositionSize(position: ReadonlyVec3, size: ReadonlyVec3): this {
    const px = position.x;
    const py = position.y;
    const pz = position.z;
    const sx = size.x;
    const sy = size.y;
    const sz = size.z;
    this.min.set(px, py, pz);
    this.max.set(px + sx, py + sy, pz + sz);
    return this;
  }

  /** Sets this box from its `center` and full `size` `(width, height, depth)`. */
  fromCenterSize(center: ReadonlyVec3, size: ReadonlyVec3): this {
    const cx = center.x;
    const cy = center.y;
    const cz = center.z;
    const hx = size.x * 0.5;
    const hy = size.y * 0.5;
    const hz = size.z * 0.5;
    this.min.set(cx - hx, cy - hy, cz - hz);
    this.max.set(cx + hx, cy + hy, cz + hz);
    return this;
  }

  /** Sets this box from its `center` and `halfExtents` `(halfWidth, halfHeight, halfDepth)`. */
  fromCenterHalfExtents(center: ReadonlyVec3, halfExtents: ReadonlyVec3): this {
    const cx = center.x;
    const cy = center.y;
    const cz = center.z;
    const hx = halfExtents.x;
    const hy = halfExtents.y;
    const hz = halfExtents.z;
    this.min.set(cx - hx, cy - hy, cz - hz);
    this.max.set(cx + hx, cy + hy, cz + hz);
    return this;
  }

  /**
   * Fits a tight bounding box around `points`.
   * Sets this box to empty if `points` is empty.
   */
  fromPoints(points: ArrayLike<ReadonlyVec3>): this {
    const len = points.length;
    if (len === 0) {
      return this.makeEmpty();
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

    this.min.set(minX, minY, minZ);
    this.max.set(maxX, maxY, maxZ);
    return this;
  }

  /**
   * Sets this box to the tight bounding box of sphere `s`.
   * Sets this box to empty if `s` is empty.
   */
  fromSphere(s: ReadonlySphere): this {
    if (s.radius < 0) {
      return this.makeEmpty();
    }
    this.min.set(s.center.x - s.radius, s.center.y - s.radius, s.center.z - s.radius);
    this.max.set(s.center.x + s.radius, s.center.y + s.radius, s.center.z + s.radius);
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

  /** Returns the depth (`max.z - min.z`), or `0` if empty. */
  depth(): number {
    return this.isEmpty() ? 0 : this.max.z - this.min.z;
  }

  /** Returns the surface area of this box (`0` if empty). */
  surfaceArea(): number {
    if (this.isEmpty()) {
      return 0;
    }
    const w = this.max.x - this.min.x;
    const h = this.max.y - this.min.y;
    const d = this.max.z - this.min.z;
    return 2 * (w * h + h * d + d * w);
  }

  /** Returns the volume of this box (`0` if empty). */
  volume(): number {
    return this.isEmpty()
      ? 0
      : (this.max.x - this.min.x) * (this.max.y - this.min.y) * (this.max.z - this.min.z);
  }

  /** Writes the center of this box into `out` (`(0, 0, 0)` if empty). */
  getCenter(out = new Vec3()): Vec3 {
    if (this.isEmpty()) {
      return out.set(0, 0, 0);
    }
    return out.set(
      (this.min.x + this.max.x) * 0.5,
      (this.min.y + this.max.y) * 0.5,
      (this.min.z + this.max.z) * 0.5,
    );
  }

  /** Writes the size `(width, height, depth)` of this box into `out` (`(0, 0, 0)` if empty). */
  getSize(out = new Vec3()): Vec3 {
    if (this.isEmpty()) {
      return out.set(0, 0, 0);
    }
    return out.set(this.max.x - this.min.x, this.max.y - this.min.y, this.max.z - this.min.z);
  }

  /** Writes the half-extents `(width / 2, height / 2, depth / 2)` of this box into `out` (`(0, 0, 0)` if empty). */
  getHalfExtents(out = new Vec3()): Vec3 {
    if (this.isEmpty()) {
      return out.set(0, 0, 0);
    }
    return out.set(
      (this.max.x - this.min.x) * 0.5,
      (this.max.y - this.min.y) * 0.5,
      (this.max.z - this.min.z) * 0.5,
    );
  }

  //////// Transformations & bounding operations (in-place)

  /** Translates this box by `offset`. No-op if empty. */
  translate(offset: ReadonlyVec3): this {
    if (this.isEmpty()) {
      return this;
    }
    this.min.x += offset.x;
    this.min.y += offset.y;
    this.min.z += offset.z;
    this.max.x += offset.x;
    this.max.y += offset.y;
    this.max.z += offset.z;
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
    const cz = (this.min.z + this.max.z) * 0.5;
    const hx = (this.max.x - this.min.x) * 0.5 * f;
    const hy = (this.max.y - this.min.y) * 0.5 * f;
    const hz = (this.max.z - this.min.z) * 0.5 * f;
    this.min.set(cx - hx, cy - hy, cz - hz);
    this.max.set(cx + hx, cy + hy, cz + hz);
    return this;
  }

  /** Scales this box around its center by `(|v.x|, |v.y|, |v.z|)`. No-op if empty. */
  scaleBy(v: ReadonlyVec3): this {
    if (this.isEmpty()) {
      return this;
    }
    const cx = (this.min.x + this.max.x) * 0.5;
    const cy = (this.min.y + this.max.y) * 0.5;
    const cz = (this.min.z + this.max.z) * 0.5;
    const hx = (this.max.x - this.min.x) * 0.5 * Math.abs(v.x);
    const hy = (this.max.y - this.min.y) * 0.5 * Math.abs(v.y);
    const hz = (this.max.z - this.min.z) * 0.5 * Math.abs(v.z);
    this.min.set(cx - hx, cy - hy, cz - hz);
    this.max.set(cx + hx, cy + hy, cz + hz);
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

    const minZ = this.min.z - delta;
    const maxZ = this.max.z + delta;
    if (minZ > maxZ) {
      const cz = (this.min.z + this.max.z) * 0.5;
      this.min.z = cz;
      this.max.z = cz;
    } else {
      this.min.z = minZ;
      this.max.z = maxZ;
    }
    return this;
  }

  /**
   * Expands (or shrinks) X sides by `v.x`, Y sides by `v.y`, and Z sides by `v.z`,
   * clamping collapsed axes to their midpoint. No-op if empty.
   */
  expandByVec(v: ReadonlyVec3): this {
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

    const minZ = this.min.z - v.z;
    const maxZ = this.max.z + v.z;
    if (minZ > maxZ) {
      const cz = (this.min.z + this.max.z) * 0.5;
      this.min.z = cz;
      this.max.z = cz;
    } else {
      this.min.z = minZ;
      this.max.z = maxZ;
    }
    return this;
  }

  /**
   * Expands this box minimally to include `point`.
   * If this box is empty, initializes it at `point` with zero volume.
   */
  expandByPoint(point: ReadonlyVec3): this {
    if (this.isEmpty()) {
      this.min.set(point.x, point.y, point.z);
      this.max.set(point.x, point.y, point.z);
      return this;
    }
    if (point.x < this.min.x) this.min.x = point.x;
    if (point.y < this.min.y) this.min.y = point.y;
    if (point.z < this.min.z) this.min.z = point.z;
    if (point.x > this.max.x) this.max.x = point.x;
    if (point.y > this.max.y) this.max.y = point.y;
    if (point.z > this.max.z) this.max.z = point.z;
    return this;
  }

  /**
   * Expands this box to the minimal AABB enclosing both this box and `c`.
   * Handles empty boxes cleanly.
   */
  union(c: ReadonlyAABB3D): this {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return this;
    }
    if (this.isEmpty()) {
      return this.copy(c);
    }
    if (c.min.x < this.min.x) this.min.x = c.min.x;
    if (c.min.y < this.min.y) this.min.y = c.min.y;
    if (c.min.z < this.min.z) this.min.z = c.min.z;
    if (c.max.x > this.max.x) this.max.x = c.max.x;
    if (c.max.y > this.max.y) this.max.y = c.max.y;
    if (c.max.z > this.max.z) this.max.z = c.max.z;
    return this;
  }

  /**
   * Sets this box to the intersection of this box and `c`.
   * Sets this box to empty if either is empty or they do not overlap.
   */
  intersect(c: ReadonlyAABB3D): this {
    if (this.isEmpty() || c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return this.makeEmpty();
    }
    const minX = this.min.x > c.min.x ? this.min.x : c.min.x;
    const minY = this.min.y > c.min.y ? this.min.y : c.min.y;
    const minZ = this.min.z > c.min.z ? this.min.z : c.min.z;
    const maxX = this.max.x < c.max.x ? this.max.x : c.max.x;
    const maxY = this.max.y < c.max.y ? this.max.y : c.max.y;
    const maxZ = this.max.z < c.max.z ? this.max.z : c.max.z;
    if (maxX < minX || maxY < minY || maxZ < minZ) {
      return this.makeEmpty();
    }
    this.min.set(minX, minY, minZ);
    this.max.set(maxX, maxY, maxZ);
    return this;
  }

  /**
   * Transforms this box by a 3D TRS transform `t` and refits the axis-aligned bounding box.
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

    const minX = this.min.x;
    const minY = this.min.y;
    const minZ = this.min.z;
    const maxX = this.max.x;
    const maxY = this.max.y;
    const maxZ = this.max.z;

    const x0a = m00 * minX;
    const x0b = m00 * maxX;
    const y0a = m01 * minY;
    const y0b = m01 * maxY;
    const z0a = m02 * minZ;
    const z0b = m02 * maxZ;

    const x1a = m10 * minX;
    const x1b = m10 * maxX;
    const y1a = m11 * minY;
    const y1b = m11 * maxY;
    const z1a = m12 * minZ;
    const z1b = m12 * maxZ;

    const x2a = m20 * minX;
    const x2b = m20 * maxX;
    const y2a = m21 * minY;
    const y2b = m21 * maxY;
    const z2a = m22 * minZ;
    const z2b = m22 * maxZ;

    this.min.x = Math.min(x0a, x0b) + Math.min(y0a, y0b) + Math.min(z0a, z0b) + t.position.x;
    this.max.x = Math.max(x0a, x0b) + Math.max(y0a, y0b) + Math.max(z0a, z0b) + t.position.x;
    this.min.y = Math.min(x1a, x1b) + Math.min(y1a, y1b) + Math.min(z1a, z1b) + t.position.y;
    this.max.y = Math.max(x1a, x1b) + Math.max(y1a, y1b) + Math.max(z1a, z1b) + t.position.y;
    this.min.z = Math.min(x2a, x2b) + Math.min(y2a, y2b) + Math.min(z2a, z2b) + t.position.z;
    this.max.z = Math.max(x2a, x2b) + Math.max(y2a, y2b) + Math.max(z2a, z2b) + t.position.z;
    return this;
  }

  /**
   * Transforms this box by a 3D affine 4x4 column-major matrix `m` and refits the axis-aligned bounding box.
   * No-op if empty.
   */
  transformByMat4(m: ReadonlyMat4): this {
    if (this.isEmpty()) {
      return this;
    }
    const minX = this.min.x;
    const minY = this.min.y;
    const minZ = this.min.z;
    const maxX = this.max.x;
    const maxY = this.max.y;
    const maxZ = this.max.z;

    const x0a = m.m00 * minX;
    const x0b = m.m00 * maxX;
    const y0a = m.m01 * minY;
    const y0b = m.m01 * maxY;
    const z0a = m.m02 * minZ;
    const z0b = m.m02 * maxZ;

    const x1a = m.m10 * minX;
    const x1b = m.m10 * maxX;
    const y1a = m.m11 * minY;
    const y1b = m.m11 * maxY;
    const z1a = m.m12 * minZ;
    const z1b = m.m12 * maxZ;

    const x2a = m.m20 * minX;
    const x2b = m.m20 * maxX;
    const y2a = m.m21 * minY;
    const y2b = m.m21 * maxY;
    const z2a = m.m22 * minZ;
    const z2b = m.m22 * maxZ;

    this.min.x = Math.min(x0a, x0b) + Math.min(y0a, y0b) + Math.min(z0a, z0b) + m.m03;
    this.max.x = Math.max(x0a, x0b) + Math.max(y0a, y0b) + Math.max(z0a, z0b) + m.m03;
    this.min.y = Math.min(x1a, x1b) + Math.min(y1a, y1b) + Math.min(z1a, z1b) + m.m13;
    this.max.y = Math.max(x1a, x1b) + Math.max(y1a, y1b) + Math.max(z1a, z1b) + m.m13;
    this.min.z = Math.min(x2a, x2b) + Math.min(y2a, y2b) + Math.min(z2a, z2b) + m.m23;
    this.max.z = Math.max(x2a, x2b) + Math.max(y2a, y2b) + Math.max(z2a, z2b) + m.m23;
    return this;
  }

  /** Linearly interpolates `min` and `max` toward `c` by factor `t`. */
  lerp(c: ReadonlyAABB3D, t: number): this {
    if (t === 0) {
      return this;
    }
    if (t === 1) {
      return this.copy(c);
    }
    if (this.isEmpty() || AABB3D.isEmpty(c)) {
      return this.makeEmpty();
    }
    this.min.x += (c.min.x - this.min.x) * t;
    this.min.y += (c.min.y - this.min.y) * t;
    this.min.z += (c.min.z - this.min.z) * t;
    this.max.x += (c.max.x - this.max.x) * t;
    this.max.y += (c.max.y - this.max.y) * t;
    this.max.z += (c.max.z - this.max.z) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the signed Euclidean distance from this box's surface to `p`:
   * negative inside, `0` on the surface, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    if (this.isEmpty()) {
      return Infinity;
    }
    const dx = Math.max(this.min.x - p.x, 0, p.x - this.max.x);
    const dy = Math.max(this.min.y - p.y, 0, p.y - this.max.y);
    const dz = Math.max(this.min.z - p.z, 0, p.z - this.max.z);
    if (dx > 0 || dy > 0 || dz > 0) {
      return Math.hypot(dx, dy, dz);
    }
    const d = Math.min(
      p.x - this.min.x,
      this.max.x - p.x,
      p.y - this.min.y,
      this.max.y - p.y,
      p.z - this.min.z,
      this.max.z - p.z,
    );
    return d === 0 ? 0 : -d;
  }

  /**
   * Returns the Euclidean distance from this box to `p` (`0` if inside or on the surface,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec3): number {
    if (this.isEmpty()) {
      return Infinity;
    }
    const dx = Math.max(this.min.x - p.x, 0, p.x - this.max.x);
    const dy = Math.max(this.min.y - p.y, 0, p.y - this.max.y);
    const dz = Math.max(this.min.z - p.z, 0, p.z - this.max.z);
    return Math.hypot(dx, dy, dz);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return AABB3D.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this box into `out`.
   * If this box is empty, writes `(0, 0, 0)` into `out`.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (this.isEmpty()) {
      return out.set(0, 0, 0);
    }
    return out.set(
      Math.max(this.min.x, Math.min(this.max.x, p.x)),
      Math.max(this.min.y, Math.min(this.max.y, p.y)),
      Math.max(this.min.z, Math.min(this.max.z, p.z)),
    );
  }

  /**
   * Returns `p` as normalized coordinates relative to `[min, max]` into `out`
   * (`(0, 0, 0)` at `min`, `(1, 1, 1)` at `max`). Axes with zero span map to `0`.
   * If this box is empty, writes `(0, 0, 0)` into `out`.
   */
  getParameter(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (this.isEmpty()) {
      return out.set(0, 0, 0);
    }
    const w = this.max.x - this.min.x;
    const h = this.max.y - this.min.y;
    const d = this.max.z - this.min.z;
    return out.set(
      w !== 0 ? (p.x - this.min.x) / w : 0,
      h !== 0 ? (p.y - this.min.y) / h : 0,
      d !== 0 ? (p.z - this.min.z) / d : 0,
    );
  }

  /** Writes the farthest point on this box in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return AABB3D.getSupport(this, direction, out);
  }

  /** Writes this box's axis-aligned bounds into `out` (copies `this` into `out`). */
  getBounds(out = new AABB3D()): AABB3D {
    return out.copy(this);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this box is empty (`max.x < min.x || max.y < min.y || max.z < min.z`). */
  isEmpty(): boolean {
    return this.max.x < this.min.x || this.max.y < this.min.y || this.max.z < this.min.z;
  }

  /** Returns `true` if this box strictly equals `c`. */
  equals(c: ReadonlyAABB3D): boolean {
    return (
      this.min.x === c.min.x &&
      this.min.y === c.min.y &&
      this.min.z === c.min.z &&
      this.max.x === c.max.x &&
      this.max.y === c.max.y &&
      this.max.z === c.max.z
    );
  }

  /** Returns `true` if `min` and `max` are within `epsilon` of `c`. */
  approxEquals(c: ReadonlyAABB3D, epsilon = AABB3D.EPSILON): boolean {
    return (
      Math.abs(this.min.x - c.min.x) <= epsilon &&
      Math.abs(this.min.y - c.min.y) <= epsilon &&
      Math.abs(this.min.z - c.min.z) <= epsilon &&
      Math.abs(this.max.x - c.max.x) <= epsilon &&
      Math.abs(this.max.y - c.max.y) <= epsilon &&
      Math.abs(this.max.z - c.max.z) <= epsilon
    );
  }

  /** Returns `true` if all `min` and `max` components are finite numbers. */
  isFinite(): boolean {
    return this.min.isFinite() && this.max.isFinite();
  }

  toString(): string {
    return `AABB3D(min=(${this.min.x}, ${this.min.y}, ${this.min.z}), max=(${this.max.x}, ${this.max.y}, ${this.max.z}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `c` into `out`. */
  static from(c: ReadonlyAABB3D, out = new AABB3D()): AABB3D {
    return out.copy(c);
  }

  /** Creates a box from `min` corner `position` and `size` into `out`. */
  static fromPositionSize(position: ReadonlyVec3, size: ReadonlyVec3, out = new AABB3D()): AABB3D {
    return out.fromPositionSize(position, size);
  }

  /** Creates a box from `center` and full `size` into `out`. */
  static fromCenterSize(center: ReadonlyVec3, size: ReadonlyVec3, out = new AABB3D()): AABB3D {
    return out.fromCenterSize(center, size);
  }

  /** Creates a box from `center` and `halfExtents` into `out`. */
  static fromCenterHalfExtents(
    center: ReadonlyVec3,
    halfExtents: ReadonlyVec3,
    out = new AABB3D(),
  ): AABB3D {
    return out.fromCenterHalfExtents(center, halfExtents);
  }

  /** Fits a tight bounding box around `points` into `out`. */
  static fromPoints(points: ArrayLike<ReadonlyVec3>, out = new AABB3D()): AABB3D {
    return out.fromPoints(points);
  }

  /** Creates the tight bounding box of sphere `s` into `out`. */
  static fromSphere(s: ReadonlySphere, out = new AABB3D()): AABB3D {
    return out.fromSphere(s);
  }

  /** Reads `[minX, minY, minZ, maxX, maxY, maxZ]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new AABB3D()): AABB3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[minX, minY, minZ, maxX, maxY, maxZ]` of `b` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  static toArray(b: ReadonlyAABB3D): [number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(b: ReadonlyAABB3D, out: T, offset?: number): T;
  static toArray(
    b: ReadonlyAABB3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z];
    }
    out[offset] = b.min.x;
    out[offset + 1] = b.min.y;
    out[offset + 2] = b.min.z;
    out[offset + 3] = b.max.x;
    out[offset + 4] = b.max.y;
    out[offset + 5] = b.max.z;
    return out;
  }

  /** Reads `(min.x, min.y, min.z, max.x, max.y, max.z)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    minXs: ArrayLike<number>,
    minYs: ArrayLike<number>,
    minZs: ArrayLike<number>,
    maxXs: ArrayLike<number>,
    maxYs: ArrayLike<number>,
    maxZs: ArrayLike<number>,
    index: number,
    out = new AABB3D(),
  ): AABB3D {
    return out.fromSoA(minXs, minYs, minZs, maxXs, maxYs, maxZs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `c` by `offset` into `out`. */
  static translate(c: ReadonlyAABB3D, offset: ReadonlyVec3, out = new AABB3D()): AABB3D {
    return out.copy(c).translate(offset);
  }

  /** Scales `c` uniformly around its center by `Math.abs(factor)` into `out`. */
  static scale(c: ReadonlyAABB3D, factor: number, out = new AABB3D()): AABB3D {
    return out.copy(c).scale(factor);
  }

  /** Scales `c` around its center by `(|v.x|, |v.y|, |v.z|)` into `out`. */
  static scaleBy(c: ReadonlyAABB3D, v: ReadonlyVec3, out = new AABB3D()): AABB3D {
    return out.copy(c).scaleBy(v);
  }

  /** Expands `c` on each side by `delta` into `out`. */
  static expandByScalar(c: ReadonlyAABB3D, delta: number, out = new AABB3D()): AABB3D {
    return out.copy(c).expandByScalar(delta);
  }

  /** Expands `c` by `(v.x, v.y, v.z)` on each side into `out`. */
  static expandByVec(c: ReadonlyAABB3D, v: ReadonlyVec3, out = new AABB3D()): AABB3D {
    return out.copy(c).expandByVec(v);
  }

  /** Expands `c` minimally to include `point` into `out`. */
  static expandByPoint(c: ReadonlyAABB3D, point: ReadonlyVec3, out = new AABB3D()): AABB3D {
    return out.copy(c).expandByPoint(point);
  }

  /** Writes the minimal AABB enclosing both `a` and `b` into `out`. */
  static union(a: ReadonlyAABB3D, b: ReadonlyAABB3D, out = new AABB3D()): AABB3D {
    if (out === b) {
      return out.union(a);
    }
    return out.copy(a).union(b);
  }

  /** Writes the intersection of `a` and `b` into `out` (empty if disjoint). */
  static intersect(a: ReadonlyAABB3D, b: ReadonlyAABB3D, out = new AABB3D()): AABB3D {
    if (out === b) {
      return out.intersect(a);
    }
    return out.copy(a).intersect(b);
  }

  /** Transforms `c` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    c: ReadonlyAABB3D,
    t: ReadonlyTransform3D,
    out = new AABB3D(),
  ): AABB3D {
    return out.copy(c).transformByTransform3D(t);
  }

  /** Transforms `c` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(c: ReadonlyAABB3D, m: ReadonlyMat4, out = new AABB3D()): AABB3D {
    return out.copy(c).transformByMat4(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyAABB3D, b: ReadonlyAABB3D, t: number, out = new AABB3D()): AABB3D {
    if (t === 0) {
      return out.copy(a);
    }
    if (t === 1) {
      return out.copy(b);
    }
    if (AABB3D.isEmpty(a) || AABB3D.isEmpty(b)) {
      return out.makeEmpty();
    }
    const aMinX = a.min.x;
    const aMinY = a.min.y;
    const aMinZ = a.min.z;
    const aMaxX = a.max.x;
    const aMaxY = a.max.y;
    const aMaxZ = a.max.z;
    out.min.x = aMinX + (b.min.x - aMinX) * t;
    out.min.y = aMinY + (b.min.y - aMinY) * t;
    out.min.z = aMinZ + (b.min.z - aMinZ) * t;
    out.max.x = aMaxX + (b.max.x - aMaxX) * t;
    out.max.y = aMaxY + (b.max.y - aMaxY) * t;
    out.max.z = aMaxZ + (b.max.z - aMaxZ) * t;
    return out;
  }

  /** Writes the center of `c` into `out` (`(0, 0, 0)` if empty). */
  static getCenter(c: ReadonlyAABB3D, out = new Vec3()): Vec3 {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return out.set(0, 0, 0);
    }
    return out.set((c.min.x + c.max.x) * 0.5, (c.min.y + c.max.y) * 0.5, (c.min.z + c.max.z) * 0.5);
  }

  /** Writes the size `(width, height, depth)` of `c` into `out` (`(0, 0, 0)` if empty). */
  static getSize(c: ReadonlyAABB3D, out = new Vec3()): Vec3 {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return out.set(0, 0, 0);
    }
    return out.set(c.max.x - c.min.x, c.max.y - c.min.y, c.max.z - c.min.z);
  }

  /** Writes the half-extents of `c` into `out` (`(0, 0, 0)` if empty). */
  static getHalfExtents(c: ReadonlyAABB3D, out = new Vec3()): Vec3 {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return out.set(0, 0, 0);
    }
    return out.set((c.max.x - c.min.x) * 0.5, (c.max.y - c.min.y) * 0.5, (c.max.z - c.min.z) * 0.5);
  }

  /** Clamps `p` to `c` into `out` (`(0, 0, 0)` if empty). */
  static clampPoint(c: ReadonlyAABB3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return out.set(0, 0, 0);
    }
    return out.set(
      Math.max(c.min.x, Math.min(c.max.x, p.x)),
      Math.max(c.min.y, Math.min(c.max.y, p.y)),
      Math.max(c.min.z, Math.min(c.max.z, p.z)),
    );
  }

  /** Returns `p` as normalized coordinates relative to `c` into `out`. */
  static getParameter(c: ReadonlyAABB3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return out.set(0, 0, 0);
    }
    const w = c.max.x - c.min.x;
    const h = c.max.y - c.min.y;
    const d = c.max.z - c.min.z;
    return out.set(
      w !== 0 ? (p.x - c.min.x) / w : 0,
      h !== 0 ? (p.y - c.min.y) / h : 0,
      d !== 0 ? (p.z - c.min.z) / d : 0,
    );
  }

  /** Writes the farthest point on `c` in `direction` (convex support point) into `out`. */
  static getSupport(c: ReadonlyAABB3D, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return out.set(0, 0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    return out.set(
      dx >= 0 ? c.max.x : c.min.x,
      dy >= 0 ? c.max.y : c.min.y,
      dz >= 0 ? c.max.z : c.min.z,
    );
  }

  /** Writes `c`'s axis-aligned bounds into `out` (copies `c` into `out`). */
  static getBounds(c: ReadonlyAABB3D, out = new AABB3D()): AABB3D {
    return out.copy(c);
  }

  //////// Static scalar & query operations

  /** Returns the width of `c` (`0` if empty). */
  static width(c: ReadonlyAABB3D): number {
    return c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z ? 0 : c.max.x - c.min.x;
  }

  /** Returns the height of `c` (`0` if empty). */
  static height(c: ReadonlyAABB3D): number {
    return c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z ? 0 : c.max.y - c.min.y;
  }

  /** Returns the depth of `c` (`0` if empty). */
  static depth(c: ReadonlyAABB3D): number {
    return c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z ? 0 : c.max.z - c.min.z;
  }

  /** Returns the surface area of `c` (`0` if empty). */
  static surfaceArea(c: ReadonlyAABB3D): number {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return 0;
    }
    const w = c.max.x - c.min.x;
    const h = c.max.y - c.min.y;
    const d = c.max.z - c.min.z;
    return 2 * (w * h + h * d + d * w);
  }

  /** Returns the volume of `c` (`0` if empty). */
  static volume(c: ReadonlyAABB3D): number {
    return c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z
      ? 0
      : (c.max.x - c.min.x) * (c.max.y - c.min.y) * (c.max.z - c.min.z);
  }

  /** Returns `true` if `c` is empty (`max.x < min.x || max.y < min.y || max.z < min.z`). */
  static isEmpty(c: ReadonlyAABB3D): boolean {
    return c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z;
  }

  /** Returns the signed Euclidean distance from `c`'s surface to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(c: ReadonlyAABB3D, p: ReadonlyVec3): number {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return Infinity;
    }
    const dx = Math.max(c.min.x - p.x, 0, p.x - c.max.x);
    const dy = Math.max(c.min.y - p.y, 0, p.y - c.max.y);
    const dz = Math.max(c.min.z - p.z, 0, p.z - c.max.z);
    if (dx > 0 || dy > 0 || dz > 0) {
      return Math.hypot(dx, dy, dz);
    }
    const d = Math.min(
      p.x - c.min.x,
      c.max.x - p.x,
      p.y - c.min.y,
      c.max.y - p.y,
      p.z - c.min.z,
      c.max.z - p.z,
    );
    return d === 0 ? 0 : -d;
  }

  /** Returns the Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(c: ReadonlyAABB3D, p: ReadonlyVec3): number {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return Infinity;
    }
    const dx = Math.max(c.min.x - p.x, 0, p.x - c.max.x);
    const dy = Math.max(c.min.y - p.y, 0, p.y - c.max.y);
    const dz = Math.max(c.min.z - p.z, 0, p.z - c.max.z);
    return Math.hypot(dx, dy, dz);
  }

  /** Returns the squared Euclidean distance from `c` to `p`. */
  static distanceToPointSq(c: ReadonlyAABB3D, p: ReadonlyVec3): number {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return Infinity;
    }
    const dx = p.x < c.min.x ? c.min.x - p.x : p.x > c.max.x ? p.x - c.max.x : 0;
    const dy = p.y < c.min.y ? c.min.y - p.y : p.y > c.max.y ? p.y - c.max.y : 0;
    const dz = p.z < c.min.z ? c.min.z - p.z : p.z > c.max.z ? p.z - c.max.z : 0;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyAABB3D, b: ReadonlyAABB3D): boolean {
    return (
      a.min.x === b.min.x &&
      a.min.y === b.min.y &&
      a.min.z === b.min.z &&
      a.max.x === b.max.x &&
      a.max.y === b.max.y &&
      a.max.z === b.max.z
    );
  }

  /** Returns `true` if `min` and `max` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyAABB3D, b: ReadonlyAABB3D, epsilon = AABB3D.EPSILON): boolean {
    return (
      Math.abs(a.min.x - b.min.x) <= epsilon &&
      Math.abs(a.min.y - b.min.y) <= epsilon &&
      Math.abs(a.min.z - b.min.z) <= epsilon &&
      Math.abs(a.max.x - b.max.x) <= epsilon &&
      Math.abs(a.max.y - b.max.y) <= epsilon &&
      Math.abs(a.max.z - b.max.z) <= epsilon
    );
  }
}
