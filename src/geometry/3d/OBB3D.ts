import { setQuatFromBasis } from "../../core/_internal.js";
import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import { Mat3 } from "../../linear/Mat3.js";
import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { EulerOrder, QuatLike, ReadonlyQuat } from "../../linear/Quat.js";
import { Quat } from "../../linear/Quat.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import type { ReadonlyAABB3D } from "./AABB3D.js";
import { AABB3D } from "./AABB3D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D oriented bounding box-like object with `center`, `halfExtents`, and `rotation`. */
export interface OBB3DLike {
  center: Vec3Like;
  halfExtents: Vec3Like;
  rotation: QuatLike;
}

/** A read-only 3D oriented bounding box-like object with `center`, `halfExtents`, and `rotation`. */
export interface ReadonlyOBB3D {
  readonly center: ReadonlyVec3;
  readonly halfExtents: ReadonlyVec3;
  readonly rotation: ReadonlyQuat;
}

const SAT_EPSILON = 1e-9;

/**
 * 3D oriented bounding box (OBB) defined by `center`, `halfExtents`, and unit quaternion `rotation`
 * (right-handed, Y-up).
 *
 * A box with `halfExtents.x < 0 || halfExtents.y < 0 || halfExtents.z < 0` represents an empty
 * bounding box (see `makeEmpty()` / `isEmpty()`), allowing incremental accumulation with `expandByPoint()`.
 */
export class OBB3D implements OBB3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 10;

  /** Frozen zero-volume box at the origin (`center = (0, 0, 0)`, `halfExtents = (0, 0, 0)`, `rotation = (0, 0, 0, 1)`). */
  static readonly ZERO: ReadonlyOBB3D = /* @__PURE__ */ (() => {
    const b = new OBB3D();
    Object.freeze(b.center);
    Object.freeze(b.halfExtents);
    Object.freeze(b.rotation);
    return Object.freeze(b);
  })();

  /** Frozen 1x1x1 unit box centered at the origin (`center = (0, 0, 0)`, `halfExtents = (0.5, 0.5, 0.5)`, `rotation = (0, 0, 0, 1)`). */
  static readonly UNIT: ReadonlyOBB3D = /* @__PURE__ */ (() => {
    const b = new OBB3D({ x: 0, y: 0, z: 0 }, { x: 0.5, y: 0.5, z: 0.5 }, Quat.IDENTITY);
    Object.freeze(b.center);
    Object.freeze(b.halfExtents);
    Object.freeze(b.rotation);
    return Object.freeze(b);
  })();

  //////// Properties

  readonly center: Vec3;
  readonly halfExtents: Vec3;
  readonly rotation: Quat;

  //////// Constructor

  /**
   * Creates a new 3D oriented bounding box.
   * Defaults to `center = (0, 0, 0)`, `halfExtents = (0, 0, 0)`, and `rotation = (0, 0, 0, 1)`.
   */
  constructor(center?: ReadonlyVec3, halfExtents?: ReadonlyVec3, rotation?: ReadonlyQuat) {
    this.center = center ? new Vec3(center.x, center.y, center.z) : new Vec3(0, 0, 0);
    this.halfExtents = halfExtents
      ? new Vec3(halfExtents.x, halfExtents.y, halfExtents.z)
      : new Vec3(0, 0, 0);
    this.rotation = rotation
      ? new Quat(rotation.x, rotation.y, rotation.z, rotation.w)
      : new Quat(0, 0, 0, 1);
  }

  //////// Public methods

  /** Sets `center`, `halfExtents`, and `rotation` (defaults to identity). */
  set(center: ReadonlyVec3, halfExtents: ReadonlyVec3, rotation?: ReadonlyQuat): this {
    this.center.set(center.x, center.y, center.z);
    this.halfExtents.set(halfExtents.x, halfExtents.y, halfExtents.z);
    if (rotation) {
      this.rotation.set(rotation.x, rotation.y, rotation.z, rotation.w);
    } else {
      this.rotation.identity();
    }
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

  /** Sets the half-extents components. */
  setHalfExtents(x: number, y: number, z: number): this {
    this.halfExtents.set(x, y, z);
    return this;
  }

  /** Copies half-extents from `v`. */
  setHalfExtentsVec(v: ReadonlyVec3): this {
    this.halfExtents.copy(v);
    return this;
  }

  /** Sets full size `(width, height, depth)`, storing half-extents `(width / 2, height / 2, depth / 2)`. */
  setSize(width: number, height: number, depth: number): this {
    this.halfExtents.set(width * 0.5, height * 0.5, depth * 0.5);
    return this;
  }

  /** Sets the rotation quaternion components `(x, y, z, w)`. */
  setRotation(x: number, y: number, z: number, w: number): this {
    this.rotation.set(x, y, z, w);
    return this;
  }

  /** Copies rotation from `q`. */
  setRotationQuat(q: ReadonlyQuat): this {
    this.rotation.copy(q);
    return this;
  }

  /** Sets rotation from intrinsic Tait-Bryan Euler angles `(x, y, z)` in radians. */
  setRotationEuler(x: number, y: number, z: number, order: EulerOrder = "XYZ"): this {
    this.rotation.fromEuler(x, y, z, order);
    return this;
  }

  /** Sets rotation from a right-handed rotation of `radians` around `axis`. */
  setRotationAxisAngle(axis: ReadonlyVec3, radians: number): this {
    this.rotation.fromAxisAngle(axis, radians);
    return this;
  }

  /** Sets rotation from a 3x3 rotation matrix `m`. */
  setRotationMat3(m: ReadonlyMat3): this {
    this.rotation.fromMat3(m);
    return this;
  }

  /** Resets this box to `center = (0, 0, 0)`, `halfExtents = (0, 0, 0)`, and identity `rotation`. */
  zero(): this {
    this.center.set(0, 0, 0);
    this.halfExtents.set(0, 0, 0);
    this.rotation.identity();
    return this;
  }

  /** Resets this box to the empty state (`center = (0, 0, 0)`, `halfExtents = (-1, -1, -1)`, identity `rotation`). */
  makeEmpty(): this {
    this.center.set(0, 0, 0);
    this.halfExtents.set(-1, -1, -1);
    this.rotation.identity();
    return this;
  }

  /** Copies `center`, `halfExtents`, and `rotation` from `b`. */
  copy(b: ReadonlyOBB3D): this {
    this.center.set(b.center.x, b.center.y, b.center.z);
    this.halfExtents.set(b.halfExtents.x, b.halfExtents.y, b.halfExtents.z);
    this.rotation.set(b.rotation.x, b.rotation.y, b.rotation.z, b.rotation.w);
    return this;
  }

  /** Returns a new `OBB3D` with the same properties. */
  clone(): OBB3D {
    return new OBB3D(this.center, this.halfExtents, this.rotation);
  }

  /** Reads `[cx, cy, cz, hx, hy, hz, qx, qy, qz, qw]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.center.set(array[offset], array[offset + 1], array[offset + 2]);
    this.halfExtents.set(array[offset + 3], array[offset + 4], array[offset + 5]);
    this.rotation.set(array[offset + 6], array[offset + 7], array[offset + 8], array[offset + 9]);
    return this;
  }

  /** Writes `[cx, cy, cz, hx, hy, hz, qx, qy, qz, qw]` into an interleaved array/TypedArray starting at `offset`, or returns a new 10-element tuple. */
  toArray(): [number, number, number, number, number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.center.x,
        this.center.y,
        this.center.z,
        this.halfExtents.x,
        this.halfExtents.y,
        this.halfExtents.z,
        this.rotation.x,
        this.rotation.y,
        this.rotation.z,
        this.rotation.w,
      ];
    }
    out[offset] = this.center.x;
    out[offset + 1] = this.center.y;
    out[offset + 2] = this.center.z;
    out[offset + 3] = this.halfExtents.x;
    out[offset + 4] = this.halfExtents.y;
    out[offset + 5] = this.halfExtents.z;
    out[offset + 6] = this.rotation.x;
    out[offset + 7] = this.rotation.y;
    out[offset + 8] = this.rotation.z;
    out[offset + 9] = this.rotation.w;
    return out;
  }

  /** Reads `(center, halfExtents, rotation)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    cxs: ArrayLike<number>,
    cys: ArrayLike<number>,
    czs: ArrayLike<number>,
    hxs: ArrayLike<number>,
    hys: ArrayLike<number>,
    hzs: ArrayLike<number>,
    qxs: ArrayLike<number>,
    qys: ArrayLike<number>,
    qzs: ArrayLike<number>,
    qws: ArrayLike<number>,
    index: number,
  ): this {
    this.center.set(cxs[index], cys[index], czs[index]);
    this.halfExtents.set(hxs[index], hys[index], hzs[index]);
    this.rotation.set(qxs[index], qys[index], qzs[index], qws[index]);
    return this;
  }

  /** Writes `(center, halfExtents, rotation)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    cxs: MutableArrayLike<number>,
    cys: MutableArrayLike<number>,
    czs: MutableArrayLike<number>,
    hxs: MutableArrayLike<number>,
    hys: MutableArrayLike<number>,
    hzs: MutableArrayLike<number>,
    qxs: MutableArrayLike<number>,
    qys: MutableArrayLike<number>,
    qzs: MutableArrayLike<number>,
    qws: MutableArrayLike<number>,
    index: number,
  ): this {
    cxs[index] = this.center.x;
    cys[index] = this.center.y;
    czs[index] = this.center.z;
    hxs[index] = this.halfExtents.x;
    hys[index] = this.halfExtents.y;
    hzs[index] = this.halfExtents.z;
    qxs[index] = this.rotation.x;
    qys[index] = this.rotation.y;
    qzs[index] = this.rotation.z;
    qws[index] = this.rotation.w;
    return this;
  }

  //////// Construction & fitting helpers

  /** Sets this box from its `center`, full `size` `(width, height, depth)`, and optional `rotation`. */
  fromCenterSize(center: ReadonlyVec3, size: ReadonlyVec3, rotation?: ReadonlyQuat): this {
    this.center.set(center.x, center.y, center.z);
    this.halfExtents.set(size.x * 0.5, size.y * 0.5, size.z * 0.5);
    if (rotation) {
      this.rotation.set(rotation.x, rotation.y, rotation.z, rotation.w);
    } else {
      this.rotation.identity();
    }
    return this;
  }

  /**
   * Sets this OBB from an axis-aligned `AABB3D` `b` with optional `rotation` around its center.
   * Sets this box to empty if `b` is empty.
   */
  fromAABB(b: ReadonlyAABB3D, rotation?: ReadonlyQuat): this {
    if (b.max.x < b.min.x || b.max.y < b.min.y || b.max.z < b.min.z) {
      return this.makeEmpty();
    }
    this.center.set(
      (b.min.x + b.max.x) * 0.5,
      (b.min.y + b.max.y) * 0.5,
      (b.min.z + b.max.z) * 0.5,
    );
    this.halfExtents.set(
      (b.max.x - b.min.x) * 0.5,
      (b.max.y - b.min.y) * 0.5,
      (b.max.z - b.min.z) * 0.5,
    );
    if (rotation) {
      this.rotation.set(rotation.x, rotation.y, rotation.z, rotation.w);
    } else {
      this.rotation.identity();
    }
    return this;
  }

  /**
   * Fits a tight oriented bounding box with orientation `rotation` (defaults to identity) around `points`.
   * Sets this box to empty if `points` is empty.
   */
  fromPoints(points: ArrayLike<ReadonlyVec3>, rotation?: ReadonlyQuat): this {
    const len = points.length;
    if (len === 0) {
      return this.makeEmpty();
    }
    if (rotation) {
      this.rotation.set(rotation.x, rotation.y, rotation.z, rotation.w);
    } else {
      this.rotation.identity();
    }

    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;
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

    const ux = 1 - (yy + zz);
    const uy = xy + wz;
    const uz = xz - wy;
    const vx = xy - wz;
    const vy = 1 - (xx + zz);
    const vz = yz + wx;
    const wxA = xz + wy;
    const wyA = yz - wx;
    const wzA = 1 - (xx + yy);

    const p0 = points[0];
    let minX = p0.x * ux + p0.y * uy + p0.z * uz;
    let maxX = minX;
    let minY = p0.x * vx + p0.y * vy + p0.z * vz;
    let maxY = minY;
    let minZ = p0.x * wxA + p0.y * wyA + p0.z * wzA;
    let maxZ = minZ;

    for (let i = 1; i < len; i++) {
      const p = points[i];
      const lx = p.x * ux + p.y * uy + p.z * uz;
      const ly = p.x * vx + p.y * vy + p.z * vz;
      const lz = p.x * wxA + p.y * wyA + p.z * wzA;
      if (lx < minX) minX = lx;
      if (lx > maxX) maxX = lx;
      if (ly < minY) minY = ly;
      if (ly > maxY) maxY = ly;
      if (lz < minZ) minZ = lz;
      if (lz > maxZ) maxZ = lz;
    }

    const lcx = (minX + maxX) * 0.5;
    const lcy = (minY + maxY) * 0.5;
    const lcz = (minZ + maxZ) * 0.5;
    this.center.set(
      lcx * ux + lcy * vx + lcz * wxA,
      lcx * uy + lcy * vy + lcz * wyA,
      lcx * uz + lcy * vz + lcz * wzA,
    );
    this.halfExtents.set((maxX - minX) * 0.5, (maxY - minY) * 0.5, (maxZ - minZ) * 0.5);
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the width (`2 * halfExtents.x`), or `0` if empty. */
  width(): number {
    return this.isEmpty() ? 0 : this.halfExtents.x * 2;
  }

  /** Returns the height (`2 * halfExtents.y`), or `0` if empty. */
  height(): number {
    return this.isEmpty() ? 0 : this.halfExtents.y * 2;
  }

  /** Returns the depth (`2 * halfExtents.z`), or `0` if empty. */
  depth(): number {
    return this.isEmpty() ? 0 : this.halfExtents.z * 2;
  }

  /** Returns the surface area of this box (`0` if empty). */
  surfaceArea(): number {
    if (this.isEmpty()) {
      return 0;
    }
    const hx = this.halfExtents.x;
    const hy = this.halfExtents.y;
    const hz = this.halfExtents.z;
    return 8 * (hx * hy + hy * hz + hz * hx);
  }

  /** Returns the volume of this box (`0` if empty). */
  volume(): number {
    return this.isEmpty() ? 0 : 8 * this.halfExtents.x * this.halfExtents.y * this.halfExtents.z;
  }

  /** Writes the full size `(width, height, depth)` into `out` (`(0, 0, 0)` if empty). */
  getSize(out = new Vec3()): Vec3 {
    if (this.isEmpty()) {
      return out.set(0, 0, 0);
    }
    return out.set(this.halfExtents.x * 2, this.halfExtents.y * 2, this.halfExtents.z * 2);
  }

  /** Writes the unit local `+X` axis into `out`. */
  getAxisX(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y));
  }

  /** Writes the unit local `+Y` axis into `out`. */
  getAxisY(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x));
  }

  /** Writes the unit local `+Z` axis into `out`. */
  getAxisZ(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y));
  }

  /** Writes the orthonormal local axes `(axisX, axisY, axisZ)` into `outX`, `outY`, and `outZ`. */
  getAxes(outX = new Vec3(), outY = new Vec3(), outZ = new Vec3()): [Vec3, Vec3, Vec3] {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    const x2 = x + x;
    const y2 = y + y;
    const z2 = z + z;
    const xx = x * x2;
    const xy = x * y2;
    const xz = x * z2;
    const yy = y * y2;
    const yz = y * z2;
    const zz = z * z2;
    const wx = w * x2;
    const wy = w * y2;
    const wz = w * z2;

    outX.set(1 - (yy + zz), xy + wz, xz - wy);
    outY.set(xy - wz, 1 - (xx + zz), yz + wx);
    outZ.set(xz + wy, yz - wx, 1 - (xx + yy));
    return [outX, outY, outZ];
  }

  /** Writes the 3x3 rotation matrix corresponding to `rotation` into `out`. */
  getRotationMatrix(out = new Mat3()): Mat3 {
    return this.rotation.toMat3(out);
  }

  /**
   * Writes the 8 corners of this OBB in world space into `out`:
   * `[(-,-,-), (+,-,-), (+,+,-), (-,+,-), (-,-,+), (+,-,+), (+,+,+), (-,+,+)]`.
   * If empty, all 8 corners are set to `center`.
   */
  getCorners(
    out: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
    ],
  ): [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] {
    return OBB3D.getCorners(this, out);
  }

  /** Writes the exact tight axis-aligned bounding `AABB3D` of this OBB into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return OBB3D.getBounds(this, out);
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

  /** Post-multiplies `rotation` by `q` (`rotation = rotation * q`, local-space rotation). No-op if empty. */
  rotate(q: ReadonlyQuat): this {
    if (this.isEmpty()) {
      return this;
    }
    this.rotation.mul(q).normalize();
    return this;
  }

  /** Pre-multiplies `rotation` by `q` (`rotation = q * rotation`, world-space rotation). No-op if empty. */
  rotateWorld(q: ReadonlyQuat): this {
    if (this.isEmpty()) {
      return this;
    }
    this.rotation.premul(q).normalize();
    return this;
  }

  /** Post-multiplies `rotation` by a right-handed rotation around the local X axis of `radians`. No-op if empty. */
  rotateX(radians: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.rotation.rotateX(radians).normalize();
    return this;
  }

  /** Post-multiplies `rotation` by a right-handed rotation around the local Y axis of `radians`. No-op if empty. */
  rotateY(radians: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.rotation.rotateY(radians).normalize();
    return this;
  }

  /** Post-multiplies `rotation` by a right-handed rotation around the local Z axis of `radians`. No-op if empty. */
  rotateZ(radians: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.rotation.rotateZ(radians).normalize();
    return this;
  }

  /** Post-multiplies `rotation` by a right-handed rotation of `radians` around `axis`. No-op if empty. */
  rotateAxisAngle(axis: ReadonlyVec3, radians: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const len = Math.hypot(axis.x, axis.y, axis.z);
    if (len === 0) {
      return this;
    }
    const half = radians * 0.5;
    const s = Math.sin(half) / len;
    const bx = axis.x * s;
    const by = axis.y * s;
    const bz = axis.z * s;
    const bw = Math.cos(half);

    const ax = this.rotation.x;
    const ay = this.rotation.y;
    const az = this.rotation.z;
    const aw = this.rotation.w;

    this.rotation.x = aw * bx + ax * bw + ay * bz - az * by;
    this.rotation.y = aw * by - ax * bz + ay * bw + az * bx;
    this.rotation.z = aw * bz + ax * by - ay * bx + az * bw;
    this.rotation.w = aw * bw - ax * bx - ay * by - az * bz;
    this.rotation.normalize();
    return this;
  }

  /** Scales `halfExtents` uniformly by `Math.abs(factor)`. No-op if empty. */
  scale(factor: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const f = Math.abs(factor);
    this.halfExtents.x *= f;
    this.halfExtents.y *= f;
    this.halfExtents.z *= f;
    return this;
  }

  /** Scales `halfExtents` by `(|v.x|, |v.y|, |v.z|)` in local axes. No-op if empty. */
  scaleBy(v: ReadonlyVec3): this {
    if (this.isEmpty()) {
      return this;
    }
    this.halfExtents.x *= Math.abs(v.x);
    this.halfExtents.y *= Math.abs(v.y);
    this.halfExtents.z *= Math.abs(v.z);
    return this;
  }

  /**
   * Expands (or shrinks) each half-extent by `delta`, clamping to `0` when shrinking.
   * No-op if empty.
   */
  expandByScalar(delta: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.halfExtents.x = Math.max(0, this.halfExtents.x + delta);
    this.halfExtents.y = Math.max(0, this.halfExtents.y + delta);
    this.halfExtents.z = Math.max(0, this.halfExtents.z + delta);
    return this;
  }

  /**
   * Expands (or shrinks) `halfExtents` by `(v.x, v.y, v.z)`, clamping collapsed axes to `0`.
   * No-op if empty.
   */
  expandByVec(v: ReadonlyVec3): this {
    if (this.isEmpty()) {
      return this;
    }
    this.halfExtents.x = Math.max(0, this.halfExtents.x + v.x);
    this.halfExtents.y = Math.max(0, this.halfExtents.y + v.y);
    this.halfExtents.z = Math.max(0, this.halfExtents.z + v.z);
    return this;
  }

  /**
   * Expands this OBB minimally (preserving its current `rotation`) to include `point`.
   * If empty, initializes at `point` with zero half-extents.
   */
  expandByPoint(point: ReadonlyVec3): this {
    if (this.isEmpty()) {
      this.center.set(point.x, point.y, point.z);
      this.halfExtents.set(0, 0, 0);
      return this;
    }
    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;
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

    const ux = 1 - (yy + zz);
    const uy = xy + wz;
    const uz = xz - wy;
    const vx = xy - wz;
    const vy = 1 - (xx + zz);
    const vz = yz + wx;
    const wxA = xz + wy;
    const wyA = yz - wx;
    const wzA = 1 - (xx + yy);

    const dx = point.x - this.center.x;
    const dy = point.y - this.center.y;
    const dz = point.z - this.center.z;
    const lx = dx * ux + dy * uy + dz * uz;
    const ly = dx * vx + dy * vy + dz * vz;
    const lz = dx * wxA + dy * wyA + dz * wzA;

    let minX = -this.halfExtents.x;
    let maxX = this.halfExtents.x;
    let minY = -this.halfExtents.y;
    let maxY = this.halfExtents.y;
    let minZ = -this.halfExtents.z;
    let maxZ = this.halfExtents.z;

    if (lx < minX) minX = lx;
    if (lx > maxX) maxX = lx;
    if (ly < minY) minY = ly;
    if (ly > maxY) maxY = ly;
    if (lz < minZ) minZ = lz;
    if (lz > maxZ) maxZ = lz;

    const shiftX = (minX + maxX) * 0.5;
    const shiftY = (minY + maxY) * 0.5;
    const shiftZ = (minZ + maxZ) * 0.5;

    this.center.x += shiftX * ux + shiftY * vx + shiftZ * wxA;
    this.center.y += shiftX * uy + shiftY * vy + shiftZ * wyA;
    this.center.z += shiftX * uz + shiftY * vz + shiftZ * wzA;
    this.halfExtents.set((maxX - minX) * 0.5, (maxY - minY) * 0.5, (maxZ - minZ) * 0.5);
    return this;
  }

  /**
   * Transforms this OBB by a 3D TRS transform `t`.
   * Exact for rigid transforms, uniform scaling, and unrotated boxes with non-uniform scaling;
   * for sheared results (rotated box with non-uniform scale), fits a tight enclosing OBB.
   * No-op if empty.
   */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    if (this.isEmpty()) {
      return this;
    }

    const tqx = t.rotation.x;
    const tqy = t.rotation.y;
    const tqz = t.rotation.z;
    const tqw = t.rotation.w;

    const tx2 = tqx + tqx;
    const ty2 = tqy + tqy;
    const tz2 = tqz + tqz;
    const txx = tqx * tx2;
    const txy = tqx * ty2;
    const txz = tqx * tz2;
    const tyy = tqy * ty2;
    const tyz = tqy * tz2;
    const tzz = tqz * tz2;
    const twx = tqw * tx2;
    const twy = tqw * ty2;
    const twz = tqw * tz2;

    const sx = t.scale.x;
    const sy = t.scale.y;
    const sz = t.scale.z;

    const m00 = (1 - (tyy + tzz)) * sx;
    const m10 = (txy + twz) * sx;
    const m20 = (txz - twy) * sx;
    const m01 = (txy - twz) * sy;
    const m11 = (1 - (txx + tzz)) * sy;
    const m21 = (tyz + twx) * sy;
    const m02 = (txz + twy) * sz;
    const m12 = (tyz - twx) * sz;
    const m22 = (1 - (txx + tyy)) * sz;

    const cx = this.center.x;
    const cy = this.center.y;
    const cz = this.center.z;
    this.center.set(
      m00 * cx + m01 * cy + m02 * cz + t.position.x,
      m10 * cx + m11 * cy + m12 * cz + t.position.y,
      m20 * cx + m21 * cy + m22 * cz + t.position.z,
    );

    const asx = Math.abs(sx);
    const asy = Math.abs(sy);
    const asz = Math.abs(sz);

    if (asx === asy && asy === asz) {
      this.halfExtents.x *= asx;
      this.halfExtents.y *= asx;
      this.halfExtents.z *= asx;
      if (sx === sy && sy === sz) {
        // Uniform positive scale or uniform central inversion (-s, -s, -s): OBB is centrally symmetric
        this.rotation.premul(t.rotation).normalize();
        return this;
      }

      // Uniform-magnitude reflection / 180-deg flip (e.g. (-1, 1, 1) or (-1, -1, 1)):
      // M / asx = R_t * diag(±1, ±1, ±1) is orthogonal, producing an exact reflected OBB.
      const qx = this.rotation.x;
      const qy = this.rotation.y;
      const qz = this.rotation.z;
      const qw = this.rotation.w;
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

      const ux = 1 - (yy + zz);
      const uy = xy + wz;
      const uz = xz - wy;
      const vx = xy - wz;
      const vy = 1 - (xx + zz);
      const vz = yz + wx;
      const wxA = xz + wy;
      const wyA = yz - wx;
      const wzA = 1 - (xx + yy);

      const invS = 1 / asx;
      const flipX = sx * sy * sz < 0 ? -invS : invS;
      const q0x = (m00 * ux + m01 * uy + m02 * uz) * flipX;
      const q0y = (m10 * ux + m11 * uy + m12 * uz) * flipX;
      const q0z = (m20 * ux + m21 * uy + m22 * uz) * flipX;

      const q1x = (m00 * vx + m01 * vy + m02 * vz) * invS;
      const q1y = (m10 * vx + m11 * vy + m12 * vz) * invS;
      const q1z = (m20 * vx + m21 * vy + m22 * vz) * invS;

      const q2x = (m00 * wxA + m01 * wyA + m02 * wzA) * invS;
      const q2y = (m10 * wxA + m11 * wyA + m12 * wzA) * invS;
      const q2z = (m20 * wxA + m21 * wyA + m22 * wzA) * invS;

      setQuatFromBasis(this.rotation, q0x, q0y, q0z, q1x, q1y, q1z, q2x, q2y, q2z);
      return this;
    }

    // Current local axes
    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;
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

    const ux = 1 - (yy + zz);
    const uy = xy + wz;
    const uz = xz - wy;
    const vx = xy - wz;
    const vy = 1 - (xx + zz);
    const vz = yz + wx;
    const wxA = xz + wy;
    const wyA = yz - wx;
    const wzA = 1 - (xx + yy);

    const hx = this.halfExtents.x;
    const hy = this.halfExtents.y;
    const hz = this.halfExtents.z;

    // Transformed half-extent vectors: e0 = M * (u * hx), e1 = M * (v * hy), e2 = M * (w * hz)
    const e0x = (m00 * ux + m01 * uy + m02 * uz) * hx;
    const e0y = (m10 * ux + m11 * uy + m12 * uz) * hx;
    const e0z = (m20 * ux + m21 * uy + m22 * uz) * hx;

    const e1x = (m00 * vx + m01 * vy + m02 * vz) * hy;
    const e1y = (m10 * vx + m11 * vy + m12 * vz) * hy;
    const e1z = (m20 * vx + m21 * vy + m22 * vz) * hy;

    const e2x = (m00 * wxA + m01 * wyA + m02 * wzA) * hz;
    const e2y = (m10 * wxA + m11 * wyA + m12 * wzA) * hz;
    const e2z = (m20 * wxA + m21 * wyA + m22 * wzA) * hz;

    // New orientation: t.rotation * this.rotation
    this.rotation.premul(t.rotation).normalize();

    const nqx = this.rotation.x;
    const nqy = this.rotation.y;
    const nqz = this.rotation.z;
    const nqw = this.rotation.w;
    const nx2 = nqx + nqx;
    const ny2 = nqy + nqy;
    const nz2 = nqz + nqz;
    const nxx = nqx * nx2;
    const nxy = nqx * ny2;
    const nxz = nqx * nz2;
    const nyy = nqy * ny2;
    const nyz = nqy * nz2;
    const nzz = nqz * nz2;
    const nwx = nqw * nx2;
    const nwy = nqw * ny2;
    const nwz = nqw * nz2;

    const a0x = 1 - (nyy + nzz);
    const a0y = nxy + nwz;
    const a0z = nxz - nwy;
    const a1x = nxy - nwz;
    const a1y = 1 - (nxx + nzz);
    const a1z = nyz + nwx;
    const a2x = nxz + nwy;
    const a2y = nyz - nwx;
    const a2z = 1 - (nxx + nyy);

    this.halfExtents.set(
      Math.abs(a0x * e0x + a0y * e0y + a0z * e0z) +
        Math.abs(a0x * e1x + a0y * e1y + a0z * e1z) +
        Math.abs(a0x * e2x + a0y * e2y + a0z * e2z),
      Math.abs(a1x * e0x + a1y * e0y + a1z * e0z) +
        Math.abs(a1x * e1x + a1y * e1y + a1z * e1z) +
        Math.abs(a1x * e2x + a1y * e2y + a1z * e2z),
      Math.abs(a2x * e0x + a2y * e0y + a2z * e0z) +
        Math.abs(a2x * e1x + a2y * e1y + a2z * e1z) +
        Math.abs(a2x * e2x + a2y * e2y + a2z * e2z),
    );
    return this;
  }

  /**
   * Transforms this OBB by a 3D affine 4x4 column-major matrix `m`.
   * Fits a tight enclosing OBB with orientation `rot(m) * this.rotation`.
   * No-op if empty.
   */
  transformByMat4(m: ReadonlyMat4): this {
    if (this.isEmpty()) {
      return this;
    }
    const cx = this.center.x;
    const cy = this.center.y;
    const cz = this.center.z;
    this.center.set(
      m.m00 * cx + m.m01 * cy + m.m02 * cz + m.m03,
      m.m10 * cx + m.m11 * cy + m.m12 * cz + m.m13,
      m.m20 * cx + m.m21 * cy + m.m22 * cz + m.m23,
    );

    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;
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

    const ux = 1 - (yy + zz);
    const uy = xy + wz;
    const uz = xz - wy;
    const vx = xy - wz;
    const vy = 1 - (xx + zz);
    const vz = yz + wx;
    const wxA = xz + wy;
    const wyA = yz - wx;
    const wzA = 1 - (xx + yy);

    const hx = this.halfExtents.x;
    const hy = this.halfExtents.y;
    const hz = this.halfExtents.z;

    const e0x = (m.m00 * ux + m.m01 * uy + m.m02 * uz) * hx;
    const e0y = (m.m10 * ux + m.m11 * uy + m.m12 * uz) * hx;
    const e0z = (m.m20 * ux + m.m21 * uy + m.m22 * uz) * hx;

    const e1x = (m.m00 * vx + m.m01 * vy + m.m02 * vz) * hy;
    const e1y = (m.m10 * vx + m.m11 * vy + m.m12 * vz) * hy;
    const e1z = (m.m20 * vx + m.m21 * vy + m.m22 * vz) * hy;

    const e2x = (m.m00 * wxA + m.m01 * wyA + m.m02 * wzA) * hz;
    const e2y = (m.m10 * wxA + m.m11 * wyA + m.m12 * wzA) * hz;
    const e2z = (m.m20 * wxA + m.m21 * wyA + m.m22 * wzA) * hz;

    this.rotation.fromMat4(m);
    const mqx = this.rotation.x;
    const mqy = this.rotation.y;
    const mqz = this.rotation.z;
    const mqw = this.rotation.w;
    this.rotation
      .set(
        mqw * qx + mqx * qw + mqy * qz - mqz * qy,
        mqw * qy - mqx * qz + mqy * qw + mqz * qx,
        mqw * qz + mqx * qy - mqy * qx + mqz * qw,
        mqw * qw - mqx * qx - mqy * qy - mqz * qz,
      )
      .normalize();

    const nqx = this.rotation.x;
    const nqy = this.rotation.y;
    const nqz = this.rotation.z;
    const nqw = this.rotation.w;
    const nx2 = nqx + nqx;
    const ny2 = nqy + nqy;
    const nz2 = nqz + nqz;
    const nxx = nqx * nx2;
    const nxy = nqx * ny2;
    const nxz = nqx * nz2;
    const nyy = nqy * ny2;
    const nyz = nqy * nz2;
    const nzz = nqz * nz2;
    const nwx = nqw * nx2;
    const nwy = nqw * ny2;
    const nwz = nqw * nz2;

    const a0x = 1 - (nyy + nzz);
    const a0y = nxy + nwz;
    const a0z = nxz - nwy;
    const a1x = nxy - nwz;
    const a1y = 1 - (nxx + nzz);
    const a1z = nyz + nwx;
    const a2x = nxz + nwy;
    const a2y = nyz - nwx;
    const a2z = 1 - (nxx + nyy);

    this.halfExtents.set(
      Math.abs(a0x * e0x + a0y * e0y + a0z * e0z) +
        Math.abs(a0x * e1x + a0y * e1y + a0z * e1z) +
        Math.abs(a0x * e2x + a0y * e2y + a0z * e2z),
      Math.abs(a1x * e0x + a1y * e0y + a1z * e0z) +
        Math.abs(a1x * e1x + a1y * e1y + a1z * e1z) +
        Math.abs(a1x * e2x + a1y * e2y + a1z * e2z),
      Math.abs(a2x * e0x + a2y * e0y + a2z * e0z) +
        Math.abs(a2x * e1x + a2y * e1y + a2z * e1z) +
        Math.abs(a2x * e2x + a2y * e2y + a2z * e2z),
    );
    return this;
  }

  /**
   * Interpolates `center` and `halfExtents` linearly and `rotation` spherically (slerp)
   * toward `b` by factor `t`.
   */
  lerp(b: ReadonlyOBB3D, t: number): this {
    this.center.x += (b.center.x - this.center.x) * t;
    this.center.y += (b.center.y - this.center.y) * t;
    this.center.z += (b.center.z - this.center.z) * t;
    this.halfExtents.x += (b.halfExtents.x - this.halfExtents.x) * t;
    this.halfExtents.y += (b.halfExtents.y - this.halfExtents.y) * t;
    this.halfExtents.z += (b.halfExtents.z - this.halfExtents.z) * t;
    this.rotation.slerp(b.rotation, t);
    return this;
  }

  //////// Spatial queries

  /** Transforms a world-space point `p` into this OBB's local space (centered at origin) into `out`. */
  worldToLocal(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OBB3D.worldToLocal(this, p, out);
  }

  /** Transforms a local-space point `p` into world space into `out`. */
  localToWorld(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OBB3D.localToWorld(this, p, out);
  }

  /** Returns `true` if `p` is inside or on the surface of this OBB (`false` if empty). */
  containsPoint(p: ReadonlyVec3): boolean {
    return OBB3D.containsPoint(this, p);
  }

  /**
   * Returns the signed Euclidean distance from this OBB's surface to `p`:
   * negative inside, `0` on the surface, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return OBB3D.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this OBB to `p` (`0` if inside or on the surface,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec3): number {
    return OBB3D.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return OBB3D.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this OBB into `out`.
   * If this OBB is empty, writes `(0, 0, 0)` into `out`.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OBB3D.clampPoint(this, p, out);
  }

  /**
   * Returns `p` as normalized local coordinates in `[0, 1]` relative to `[-halfExtents, +halfExtents]`
   * into `out` (`(0, 0, 0)` at local min corner, `(1, 1, 1)` at local max corner).
   * Axes with zero span map to `0`. If empty, writes `(0, 0, 0)` into `out`.
   */
  getParameter(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OBB3D.getParameter(this, p, out);
  }

  /** Returns `true` if this OBB intersects `b` using the 15-axis Separating Axis Theorem (`false` if either is empty). */
  intersects(b: ReadonlyOBB3D): boolean {
    return OBB3D.intersects(this, b);
  }

  /** Writes the farthest point on this OBB in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OBB3D.getSupport(this, direction, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this box is empty (`halfExtents.x < 0 || halfExtents.y < 0 || halfExtents.z < 0`). */
  isEmpty(): boolean {
    return this.halfExtents.x < 0 || this.halfExtents.y < 0 || this.halfExtents.z < 0;
  }

  /** Returns `true` if this box strictly equals `b`. */
  equals(b: ReadonlyOBB3D): boolean {
    return (
      this.center.x === b.center.x &&
      this.center.y === b.center.y &&
      this.center.z === b.center.z &&
      this.halfExtents.x === b.halfExtents.x &&
      this.halfExtents.y === b.halfExtents.y &&
      this.halfExtents.z === b.halfExtents.z &&
      this.rotation.x === b.rotation.x &&
      this.rotation.y === b.rotation.y &&
      this.rotation.z === b.rotation.z &&
      this.rotation.w === b.rotation.w
    );
  }

  /**
   * Returns `true` if `center`, `halfExtents`, and `rotation` (accounting for quaternion `q === -q`
   * double-cover) are within `epsilon` of `b`.
   */
  approxEquals(b: ReadonlyOBB3D, epsilon = OBB3D.EPSILON): boolean {
    return (
      Math.abs(this.center.x - b.center.x) <= epsilon &&
      Math.abs(this.center.y - b.center.y) <= epsilon &&
      Math.abs(this.center.z - b.center.z) <= epsilon &&
      Math.abs(this.halfExtents.x - b.halfExtents.x) <= epsilon &&
      Math.abs(this.halfExtents.y - b.halfExtents.y) <= epsilon &&
      Math.abs(this.halfExtents.z - b.halfExtents.z) <= epsilon &&
      Quat.rotationEquals(this.rotation, b.rotation, epsilon)
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return this.center.isFinite() && this.halfExtents.isFinite() && this.rotation.isFinite();
  }

  toString(): string {
    return `OBB3D(center=(${this.center.x}, ${this.center.y}, ${this.center.z}), halfExtents=(${this.halfExtents.x}, ${this.halfExtents.y}, ${this.halfExtents.z}), rotation=(${this.rotation.x}, ${this.rotation.y}, ${this.rotation.z}, ${this.rotation.w}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `b` into `out`. */
  static from(b: ReadonlyOBB3D, out = new OBB3D()): OBB3D {
    return out.copy(b);
  }

  /** Creates an OBB from `center`, full `size`, and optional `rotation` into `out`. */
  static fromCenterSize(
    center: ReadonlyVec3,
    size: ReadonlyVec3,
    rotation?: ReadonlyQuat,
    out = new OBB3D(),
  ): OBB3D {
    return out.fromCenterSize(center, size, rotation);
  }

  /** Creates an OBB from axis-aligned `AABB3D` `b` and optional `rotation` into `out`. */
  static fromAABB(b: ReadonlyAABB3D, rotation?: ReadonlyQuat, out = new OBB3D()): OBB3D {
    return out.fromAABB(b, rotation);
  }

  /** Fits a tight OBB with orientation `rotation` around `points` into `out`. */
  static fromPoints(
    points: ArrayLike<ReadonlyVec3>,
    rotation?: ReadonlyQuat,
    out = new OBB3D(),
  ): OBB3D {
    return out.fromPoints(points, rotation);
  }

  /** Reads `[cx, cy, cz, hx, hy, hz, qx, qy, qz, qw]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new OBB3D()): OBB3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[cx, cy, cz, hx, hy, hz, qx, qy, qz, qw]` of `b` into an interleaved array/TypedArray starting at `offset`, or returns a new 10-element tuple. */
  static toArray(
    b: ReadonlyOBB3D,
  ): [number, number, number, number, number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(b: ReadonlyOBB3D, out: T, offset?: number): T;
  static toArray(
    b: ReadonlyOBB3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        b.center.x,
        b.center.y,
        b.center.z,
        b.halfExtents.x,
        b.halfExtents.y,
        b.halfExtents.z,
        b.rotation.x,
        b.rotation.y,
        b.rotation.z,
        b.rotation.w,
      ];
    }
    out[offset] = b.center.x;
    out[offset + 1] = b.center.y;
    out[offset + 2] = b.center.z;
    out[offset + 3] = b.halfExtents.x;
    out[offset + 4] = b.halfExtents.y;
    out[offset + 5] = b.halfExtents.z;
    out[offset + 6] = b.rotation.x;
    out[offset + 7] = b.rotation.y;
    out[offset + 8] = b.rotation.z;
    out[offset + 9] = b.rotation.w;
    return out;
  }

  /** Reads `(center, halfExtents, rotation)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    cxs: ArrayLike<number>,
    cys: ArrayLike<number>,
    czs: ArrayLike<number>,
    hxs: ArrayLike<number>,
    hys: ArrayLike<number>,
    hzs: ArrayLike<number>,
    qxs: ArrayLike<number>,
    qys: ArrayLike<number>,
    qzs: ArrayLike<number>,
    qws: ArrayLike<number>,
    index: number,
    out = new OBB3D(),
  ): OBB3D {
    return out.fromSoA(cxs, cys, czs, hxs, hys, hzs, qxs, qys, qzs, qws, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `b` by `offset` into `out`. */
  static translate(b: ReadonlyOBB3D, offset: ReadonlyVec3, out = new OBB3D()): OBB3D {
    return out.copy(b).translate(offset);
  }

  /** Post-multiplies `b.rotation` by `q` into `out`. */
  static rotate(b: ReadonlyOBB3D, q: ReadonlyQuat, out = new OBB3D()): OBB3D {
    return out.copy(b).rotate(q);
  }

  /** Pre-multiplies `b.rotation` by `q` into `out`. */
  static rotateWorld(b: ReadonlyOBB3D, q: ReadonlyQuat, out = new OBB3D()): OBB3D {
    return out.copy(b).rotateWorld(q);
  }

  /** Scales `b` uniformly by `Math.abs(factor)` into `out`. */
  static scale(b: ReadonlyOBB3D, factor: number, out = new OBB3D()): OBB3D {
    return out.copy(b).scale(factor);
  }

  /** Scales `b`'s local half-extents by `(|v.x|, |v.y|, |v.z|)` into `out`. */
  static scaleBy(b: ReadonlyOBB3D, v: ReadonlyVec3, out = new OBB3D()): OBB3D {
    return out.copy(b).scaleBy(v);
  }

  /** Expands `b`'s half-extents by `delta` into `out`. */
  static expandByScalar(b: ReadonlyOBB3D, delta: number, out = new OBB3D()): OBB3D {
    return out.copy(b).expandByScalar(delta);
  }

  /** Expands `b`'s half-extents by `(v.x, v.y, v.z)` into `out`. */
  static expandByVec(b: ReadonlyOBB3D, v: ReadonlyVec3, out = new OBB3D()): OBB3D {
    return out.copy(b).expandByVec(v);
  }

  /** Expands `b` minimally (preserving orientation) to include `point` into `out`. */
  static expandByPoint(b: ReadonlyOBB3D, point: ReadonlyVec3, out = new OBB3D()): OBB3D {
    return out.copy(b).expandByPoint(point);
  }

  /** Transforms `b` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    b: ReadonlyOBB3D,
    t: ReadonlyTransform3D,
    out = new OBB3D(),
  ): OBB3D {
    return out.copy(b).transformByTransform3D(t);
  }

  /** Transforms `b` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(b: ReadonlyOBB3D, m: ReadonlyMat4, out = new OBB3D()): OBB3D {
    return out.copy(b).transformByMat4(m);
  }

  /** Interpolates between `a` and `b` by factor `t` (lerp for center/halfExtents, slerp for rotation) into `out`. */
  static lerp(a: ReadonlyOBB3D, b: ReadonlyOBB3D, t: number, out = new OBB3D()): OBB3D {
    const acx = a.center.x;
    const acy = a.center.y;
    const acz = a.center.z;
    const ahx = a.halfExtents.x;
    const ahy = a.halfExtents.y;
    const ahz = a.halfExtents.z;
    out.center.x = acx + (b.center.x - acx) * t;
    out.center.y = acy + (b.center.y - acy) * t;
    out.center.z = acz + (b.center.z - acz) * t;
    out.halfExtents.x = ahx + (b.halfExtents.x - ahx) * t;
    out.halfExtents.y = ahy + (b.halfExtents.y - ahy) * t;
    out.halfExtents.z = ahz + (b.halfExtents.z - ahz) * t;
    Quat.slerp(a.rotation, b.rotation, t, out.rotation);
    return out;
  }

  /** Writes the full size `(width, height, depth)` of `b` into `out` (`(0, 0, 0)` if empty). */
  static getSize(b: ReadonlyOBB3D, out = new Vec3()): Vec3 {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return out.set(0, 0, 0);
    }
    return out.set(b.halfExtents.x * 2, b.halfExtents.y * 2, b.halfExtents.z * 2);
  }

  /**
   * Writes the 8 corners of `b` in world space into `out`:
   * `[(-,-,-), (+,-,-), (+,+,-), (-,+,-), (-,-,+), (+,-,+), (+,+,+), (-,+,+)]`.
   */
  static getCorners(
    b: ReadonlyOBB3D,
    out: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
    ],
  ): [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      for (let i = 0; i < 8; i++) {
        out[i].set(b.center.x, b.center.y, b.center.z);
      }
      return out;
    }

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    const hx = b.halfExtents.x;
    const hy = b.halfExtents.y;
    const hz = b.halfExtents.z;

    const ux = (1 - (yy + zz)) * hx;
    const uy = (xy + wz) * hx;
    const uz = (xz - wy) * hx;

    const vx = (xy - wz) * hy;
    const vy = (1 - (xx + zz)) * hy;
    const vz = (yz + wx) * hy;

    const wxA = (xz + wy) * hz;
    const wyA = (yz - wx) * hz;
    const wzA = (1 - (xx + yy)) * hz;

    const cx = b.center.x;
    const cy = b.center.y;
    const cz = b.center.z;

    out[0].set(cx - ux - vx - wxA, cy - uy - vy - wyA, cz - uz - vz - wzA);
    out[1].set(cx + ux - vx - wxA, cy + uy - vy - wyA, cz + uz - vz - wzA);
    out[2].set(cx + ux + vx - wxA, cy + uy + vy - wyA, cz + uz + vz - wzA);
    out[3].set(cx - ux + vx - wxA, cy - uy + vy - wyA, cz - uz + vz - wzA);
    out[4].set(cx - ux - vx + wxA, cy - uy - vy + wyA, cz - uz - vz + wzA);
    out[5].set(cx + ux - vx + wxA, cy + uy - vy + wyA, cz + uz - vz + wzA);
    out[6].set(cx + ux + vx + wxA, cy + uy + vy + wyA, cz + uz + vz + wzA);
    out[7].set(cx - ux + vx + wxA, cy - uy + vy + wyA, cz - uz + vz + wzA);
    return out;
  }

  /** Writes the exact tight axis-aligned bounding `AABB3D` of `b` into `out`. */
  static getBounds(b: ReadonlyOBB3D, out = new AABB3D()): AABB3D {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return out.makeEmpty();
    }
    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    const hx = b.halfExtents.x;
    const hy = b.halfExtents.y;
    const hz = b.halfExtents.z;

    const ax = Math.abs(1 - (yy + zz)) * hx + Math.abs(xy - wz) * hy + Math.abs(xz + wy) * hz;
    const ay = Math.abs(xy + wz) * hx + Math.abs(1 - (xx + zz)) * hy + Math.abs(yz - wx) * hz;
    const az = Math.abs(xz - wy) * hx + Math.abs(yz + wx) * hy + Math.abs(1 - (xx + yy)) * hz;

    out.min.set(b.center.x - ax, b.center.y - ay, b.center.z - az);
    out.max.set(b.center.x + ax, b.center.y + ay, b.center.z + az);
    return out;
  }

  /** Transforms a world-space point `p` into `b`'s local space into `out`. */
  static worldToLocal(b: ReadonlyOBB3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const dz = p.z - b.center.z;

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    return out.set(
      dx * (1 - (yy + zz)) + dy * (xy + wz) + dz * (xz - wy),
      dx * (xy - wz) + dy * (1 - (xx + zz)) + dz * (yz + wx),
      dx * (xz + wy) + dy * (yz - wx) + dz * (1 - (xx + yy)),
    );
  }

  /** Transforms a local-space point `p` in `b` into world space into `out`. */
  static localToWorld(b: ReadonlyOBB3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const lx = p.x;
    const ly = p.y;
    const lz = p.z;

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;

    const tx = 2 * (qy * lz - qz * ly);
    const ty = 2 * (qz * lx - qx * lz);
    const tz = 2 * (qx * ly - qy * lx);

    return out.set(
      lx + qw * tx + (qy * tz - qz * ty) + b.center.x,
      ly + qw * ty + (qz * tx - qx * tz) + b.center.y,
      lz + qw * tz + (qx * ty - qy * tx) + b.center.z,
    );
  }

  /** Clamps `p` to `b` into `out` (`(0, 0, 0)` if empty). */
  static clampPoint(b: ReadonlyOBB3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return out.set(0, 0, 0);
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const dz = p.z - b.center.z;

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    const ux = 1 - (yy + zz);
    const uy = xy + wz;
    const uz = xz - wy;
    const vx = xy - wz;
    const vy = 1 - (xx + zz);
    const vz = yz + wx;
    const wxA = xz + wy;
    const wyA = yz - wx;
    const wzA = 1 - (xx + yy);

    const lx = Math.max(-b.halfExtents.x, Math.min(b.halfExtents.x, dx * ux + dy * uy + dz * uz));
    const ly = Math.max(-b.halfExtents.y, Math.min(b.halfExtents.y, dx * vx + dy * vy + dz * vz));
    const lz = Math.max(
      -b.halfExtents.z,
      Math.min(b.halfExtents.z, dx * wxA + dy * wyA + dz * wzA),
    );

    return out.set(
      b.center.x + lx * ux + ly * vx + lz * wxA,
      b.center.y + lx * uy + ly * vy + lz * wyA,
      b.center.z + lx * uz + ly * vz + lz * wzA,
    );
  }

  /** Returns `p` as normalized local coordinates in `[0, 1]` relative to `b` into `out`. */
  static getParameter(b: ReadonlyOBB3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return out.set(0, 0, 0);
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const dz = p.z - b.center.z;

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    const lx = dx * (1 - (yy + zz)) + dy * (xy + wz) + dz * (xz - wy);
    const ly = dx * (xy - wz) + dy * (1 - (xx + zz)) + dz * (yz + wx);
    const lz = dx * (xz + wy) + dy * (yz - wx) + dz * (1 - (xx + yy));

    const hx = b.halfExtents.x;
    const hy = b.halfExtents.y;
    const hz = b.halfExtents.z;

    return out.set(
      hx !== 0 ? (lx + hx) / (2 * hx) : 0,
      hy !== 0 ? (ly + hy) / (2 * hy) : 0,
      hz !== 0 ? (lz + hz) / (2 * hz) : 0,
    );
  }

  /** Writes the farthest point on `b` in `direction` (convex support point) into `out`. */
  static getSupport(b: ReadonlyOBB3D, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return out.set(0, 0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    const u0x = 1 - (yy + zz);
    const u0y = xy + wz;
    const u0z = xz - wy;
    const u1x = xy - wz;
    const u1y = 1 - (xx + zz);
    const u1z = yz + wx;
    const u2x = xz + wy;
    const u2y = yz - wx;
    const u2z = 1 - (xx + yy);

    const s0 = dx * u0x + dy * u0y + dz * u0z >= 0 ? b.halfExtents.x : -b.halfExtents.x;
    const s1 = dx * u1x + dy * u1y + dz * u1z >= 0 ? b.halfExtents.y : -b.halfExtents.y;
    const s2 = dx * u2x + dy * u2y + dz * u2z >= 0 ? b.halfExtents.z : -b.halfExtents.z;

    return out.set(
      b.center.x + u0x * s0 + u1x * s1 + u2x * s2,
      b.center.y + u0y * s0 + u1y * s1 + u2y * s2,
      b.center.z + u0z * s0 + u1z * s1 + u2z * s2,
    );
  }

  //////// Static scalar & query operations

  /** Returns the width of `b` (`0` if empty). */
  static width(b: ReadonlyOBB3D): number {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0
      ? 0
      : b.halfExtents.x * 2;
  }

  /** Returns the height of `b` (`0` if empty). */
  static height(b: ReadonlyOBB3D): number {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0
      ? 0
      : b.halfExtents.y * 2;
  }

  /** Returns the depth of `b` (`0` if empty). */
  static depth(b: ReadonlyOBB3D): number {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0
      ? 0
      : b.halfExtents.z * 2;
  }

  /** Returns the surface area of `b` (`0` if empty). */
  static surfaceArea(b: ReadonlyOBB3D): number {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return 0;
    }
    const hx = b.halfExtents.x;
    const hy = b.halfExtents.y;
    const hz = b.halfExtents.z;
    return 8 * (hx * hy + hy * hz + hz * hx);
  }

  /** Returns the volume of `b` (`0` if empty). */
  static volume(b: ReadonlyOBB3D): number {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0
      ? 0
      : 8 * b.halfExtents.x * b.halfExtents.y * b.halfExtents.z;
  }

  /** Returns `true` if `b` is empty (`halfExtents.x < 0 || halfExtents.y < 0 || halfExtents.z < 0`). */
  static isEmpty(b: ReadonlyOBB3D): boolean {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0;
  }

  /** Returns `true` if `p` is inside or on the surface of `b` (`false` if empty). */
  static containsPoint(b: ReadonlyOBB3D, p: ReadonlyVec3): boolean {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return false;
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const dz = p.z - b.center.z;

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    const lx = dx * (1 - (yy + zz)) + dy * (xy + wz) + dz * (xz - wy);
    const ly = dx * (xy - wz) + dy * (1 - (xx + zz)) + dz * (yz + wx);
    const lz = dx * (xz + wy) + dy * (yz - wx) + dz * (1 - (xx + yy));

    return (
      Math.abs(lx) <= b.halfExtents.x &&
      Math.abs(ly) <= b.halfExtents.y &&
      Math.abs(lz) <= b.halfExtents.z
    );
  }

  /** Returns the signed Euclidean distance from `b`'s surface to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(b: ReadonlyOBB3D, p: ReadonlyVec3): number {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return Infinity;
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const dz = p.z - b.center.z;

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    const lx = Math.abs(dx * (1 - (yy + zz)) + dy * (xy + wz) + dz * (xz - wy));
    const ly = Math.abs(dx * (xy - wz) + dy * (1 - (xx + zz)) + dz * (yz + wx));
    const lz = Math.abs(dx * (xz + wy) + dy * (yz - wx) + dz * (1 - (xx + yy)));

    const qpx = lx - b.halfExtents.x;
    const qpy = ly - b.halfExtents.y;
    const qpz = lz - b.halfExtents.z;

    if (qpx > 0 || qpy > 0 || qpz > 0) {
      return Math.hypot(Math.max(qpx, 0), Math.max(qpy, 0), Math.max(qpz, 0));
    }
    const d = Math.max(qpx, qpy, qpz);
    return d === 0 ? 0 : d;
  }

  /** Returns the Euclidean distance from `b` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(b: ReadonlyOBB3D, p: ReadonlyVec3): number {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return Infinity;
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const dz = p.z - b.center.z;

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    const qpx = Math.max(
      0,
      Math.abs(dx * (1 - (yy + zz)) + dy * (xy + wz) + dz * (xz - wy)) - b.halfExtents.x,
    );
    const qpy = Math.max(
      0,
      Math.abs(dx * (xy - wz) + dy * (1 - (xx + zz)) + dz * (yz + wx)) - b.halfExtents.y,
    );
    const qpz = Math.max(
      0,
      Math.abs(dx * (xz + wy) + dy * (yz - wx) + dz * (1 - (xx + yy))) - b.halfExtents.z,
    );
    return Math.hypot(qpx, qpy, qpz);
  }

  /** Returns the squared Euclidean distance from `b` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(b: ReadonlyOBB3D, p: ReadonlyVec3): number {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0 || b.halfExtents.z < 0) {
      return Infinity;
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const dz = p.z - b.center.z;

    const qx = b.rotation.x;
    const qy = b.rotation.y;
    const qz = b.rotation.z;
    const qw = b.rotation.w;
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

    const qpx = Math.max(
      0,
      Math.abs(dx * (1 - (yy + zz)) + dy * (xy + wz) + dz * (xz - wy)) - b.halfExtents.x,
    );
    const qpy = Math.max(
      0,
      Math.abs(dx * (xy - wz) + dy * (1 - (xx + zz)) + dz * (yz + wx)) - b.halfExtents.y,
    );
    const qpz = Math.max(
      0,
      Math.abs(dx * (xz + wy) + dy * (yz - wx) + dz * (1 - (xx + yy))) - b.halfExtents.z,
    );
    return qpx * qpx + qpy * qpy + qpz * qpz;
  }

  /**
   * Returns `true` if `a` and `b` intersect using the 15-axis Separating Axis Theorem
   * (Ericson, Real-Time Collision Detection §4.4.1). Returns `false` if either is empty.
   */
  static intersects(a: ReadonlyOBB3D, b: ReadonlyOBB3D): boolean {
    if (!(
      a.halfExtents.x >= 0 &&
      a.halfExtents.y >= 0 &&
      a.halfExtents.z >= 0 &&
      b.halfExtents.x >= 0 &&
      b.halfExtents.y >= 0 &&
      b.halfExtents.z >= 0 &&
      Number.isFinite(a.center.x) &&
      Number.isFinite(a.center.y) &&
      Number.isFinite(a.center.z) &&
      Number.isFinite(a.rotation.x) &&
      Number.isFinite(a.rotation.y) &&
      Number.isFinite(a.rotation.z) &&
      Number.isFinite(a.rotation.w) &&
      Number.isFinite(b.center.x) &&
      Number.isFinite(b.center.y) &&
      Number.isFinite(b.center.z) &&
      Number.isFinite(b.rotation.x) &&
      Number.isFinite(b.rotation.y) &&
      Number.isFinite(b.rotation.z) &&
      Number.isFinite(b.rotation.w)
    )) {
      return false;
    }

    // Axes of A
    const aqx = a.rotation.x;
    const aqy = a.rotation.y;
    const aqz = a.rotation.z;
    const aqw = a.rotation.w;
    const ax2 = aqx + aqx;
    const ay2 = aqy + aqy;
    const az2 = aqz + aqz;
    const axx = aqx * ax2;
    const axy = aqx * ay2;
    const axz = aqx * az2;
    const ayy = aqy * ay2;
    const ayz = aqy * az2;
    const azz = aqz * az2;
    const awx = aqw * ax2;
    const awy = aqw * ay2;
    const awz = aqw * az2;

    const a0x = 1 - (ayy + azz);
    const a0y = axy + awz;
    const a0z = axz - awy;
    const a1x = axy - awz;
    const a1y = 1 - (axx + azz);
    const a1z = ayz + awx;
    const a2x = axz + awy;
    const a2y = ayz - awx;
    const a2z = 1 - (axx + ayy);

    // Axes of B
    const bqx = b.rotation.x;
    const bqy = b.rotation.y;
    const bqz = b.rotation.z;
    const bqw = b.rotation.w;
    const bx2 = bqx + bqx;
    const by2 = bqy + bqy;
    const bz2 = bqz + bqz;
    const bxx = bqx * bx2;
    const bxy = bqx * by2;
    const bxz = bqx * bz2;
    const byy = bqy * by2;
    const byz = bqy * bz2;
    const bzz = bqz * bz2;
    const bwx = bqw * bx2;
    const bwy = bqw * by2;
    const bwz = bqw * bz2;

    const b0x = 1 - (byy + bzz);
    const b0y = bxy + bwz;
    const b0z = bxz - bwy;
    const b1x = bxy - bwz;
    const b1y = 1 - (bxx + bzz);
    const b1z = byz + bwx;
    const b2x = bxz + bwy;
    const b2y = byz - bwx;
    const b2z = 1 - (bxx + byy);

    // Rotation matrix expressing B in A's coordinate frame: r_ij = dot(a_i, b_j)
    const r00 = a0x * b0x + a0y * b0y + a0z * b0z;
    const r01 = a0x * b1x + a0y * b1y + a0z * b1z;
    const r02 = a0x * b2x + a0y * b2y + a0z * b2z;
    const r10 = a1x * b0x + a1y * b0y + a1z * b0z;
    const r11 = a1x * b1x + a1y * b1y + a1z * b1z;
    const r12 = a1x * b2x + a1y * b2y + a1z * b2z;
    const r20 = a2x * b0x + a2y * b0y + a2z * b0z;
    const r21 = a2x * b1x + a2y * b1y + a2z * b1z;
    const r22 = a2x * b2x + a2y * b2y + a2z * b2z;

    const absR00 = Math.abs(r00) + SAT_EPSILON;
    const absR01 = Math.abs(r01) + SAT_EPSILON;
    const absR02 = Math.abs(r02) + SAT_EPSILON;
    const absR10 = Math.abs(r10) + SAT_EPSILON;
    const absR11 = Math.abs(r11) + SAT_EPSILON;
    const absR12 = Math.abs(r12) + SAT_EPSILON;
    const absR20 = Math.abs(r20) + SAT_EPSILON;
    const absR21 = Math.abs(r21) + SAT_EPSILON;
    const absR22 = Math.abs(r22) + SAT_EPSILON;

    // Translation vector t = b.center - a.center expressed in A's frame
    const dx = b.center.x - a.center.x;
    const dy = b.center.y - a.center.y;
    const dz = b.center.z - a.center.z;
    const t0 = dx * a0x + dy * a0y + dz * a0z;
    const t1 = dx * a1x + dy * a1y + dz * a1z;
    const t2 = dx * a2x + dy * a2y + dz * a2z;

    const ae0 = a.halfExtents.x;
    const ae1 = a.halfExtents.y;
    const ae2 = a.halfExtents.z;
    const be0 = b.halfExtents.x;
    const be1 = b.halfExtents.y;
    const be2 = b.halfExtents.z;

    // Test axes L = A0, L = A1, L = A2
    if (Math.abs(t0) > ae0 + be0 * absR00 + be1 * absR01 + be2 * absR02) return false;
    if (Math.abs(t1) > ae1 + be0 * absR10 + be1 * absR11 + be2 * absR12) return false;
    if (Math.abs(t2) > ae2 + be0 * absR20 + be1 * absR21 + be2 * absR22) return false;

    // Test axes L = B0, L = B1, L = B2
    if (Math.abs(t0 * r00 + t1 * r10 + t2 * r20) > ae0 * absR00 + ae1 * absR10 + ae2 * absR20 + be0)
      return false;
    if (Math.abs(t0 * r01 + t1 * r11 + t2 * r21) > ae0 * absR01 + ae1 * absR11 + ae2 * absR21 + be1)
      return false;
    if (Math.abs(t0 * r02 + t1 * r12 + t2 * r22) > ae0 * absR02 + ae1 * absR12 + ae2 * absR22 + be2)
      return false;

    // Test axis L = A0 x B0
    if (Math.abs(t2 * r10 - t1 * r20) > ae1 * absR20 + ae2 * absR10 + be1 * absR02 + be2 * absR01) {
      return false;
    }
    // Test axis L = A0 x B1
    if (Math.abs(t2 * r11 - t1 * r21) > ae1 * absR21 + ae2 * absR11 + be0 * absR02 + be2 * absR00) {
      return false;
    }
    // Test axis L = A0 x B2
    if (Math.abs(t2 * r12 - t1 * r22) > ae1 * absR22 + ae2 * absR12 + be0 * absR01 + be1 * absR00) {
      return false;
    }

    // Test axis L = A1 x B0
    if (Math.abs(t0 * r20 - t2 * r00) > ae0 * absR20 + ae2 * absR00 + be1 * absR12 + be2 * absR11) {
      return false;
    }
    // Test axis L = A1 x B1
    if (Math.abs(t0 * r21 - t2 * r01) > ae0 * absR21 + ae2 * absR01 + be0 * absR12 + be2 * absR10) {
      return false;
    }
    // Test axis L = A1 x B2
    if (Math.abs(t0 * r22 - t2 * r02) > ae0 * absR22 + ae2 * absR02 + be0 * absR11 + be1 * absR10) {
      return false;
    }

    // Test axis L = A2 x B0
    if (Math.abs(t1 * r00 - t0 * r10) > ae0 * absR10 + ae1 * absR00 + be1 * absR22 + be2 * absR21) {
      return false;
    }
    // Test axis L = A2 x B1
    if (Math.abs(t1 * r01 - t0 * r11) > ae0 * absR11 + ae1 * absR01 + be0 * absR22 + be2 * absR20) {
      return false;
    }
    // Test axis L = A2 x B2
    if (Math.abs(t1 * r02 - t0 * r12) > ae0 * absR12 + ae1 * absR02 + be0 * absR21 + be1 * absR20) {
      return false;
    }

    return true;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyOBB3D, b: ReadonlyOBB3D): boolean {
    return (
      a.center.x === b.center.x &&
      a.center.y === b.center.y &&
      a.center.z === b.center.z &&
      a.halfExtents.x === b.halfExtents.x &&
      a.halfExtents.y === b.halfExtents.y &&
      a.halfExtents.z === b.halfExtents.z &&
      a.rotation.x === b.rotation.x &&
      a.rotation.y === b.rotation.y &&
      a.rotation.z === b.rotation.z &&
      a.rotation.w === b.rotation.w
    );
  }

  /**
   * Returns `true` if `center`, `halfExtents`, and `rotation` (accounting for quaternion `q === -q`
   * double-cover) of `a` and `b` are within `epsilon`.
   */
  static approxEquals(a: ReadonlyOBB3D, b: ReadonlyOBB3D, epsilon = OBB3D.EPSILON): boolean {
    return (
      Math.abs(a.center.x - b.center.x) <= epsilon &&
      Math.abs(a.center.y - b.center.y) <= epsilon &&
      Math.abs(a.center.z - b.center.z) <= epsilon &&
      Math.abs(a.halfExtents.x - b.halfExtents.x) <= epsilon &&
      Math.abs(a.halfExtents.y - b.halfExtents.y) <= epsilon &&
      Math.abs(a.halfExtents.z - b.halfExtents.z) <= epsilon &&
      Quat.rotationEquals(a.rotation, b.rotation, epsilon)
    );
  }
}
