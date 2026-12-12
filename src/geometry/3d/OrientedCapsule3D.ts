import { maxSingularValue3x3, setQuatFromBasis } from "../../core/_internal.js";
import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import { Mat3 } from "../../linear/Mat3.js";
import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { EulerOrder, QuatLike, ReadonlyQuat } from "../../linear/Quat.js";
import { Quat } from "../../linear/Quat.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { AABB3D } from "./AABB3D.js";
import type { ReadonlyCapsule3D } from "./Capsule3D.js";
import { Capsule3D } from "./Capsule3D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D oriented capsule-like object with `center`, `halfHeight`, `radius`, and `rotation`. */
export interface OrientedCapsule3DLike {
  center: Vec3Like;
  halfHeight: number;
  radius: number;
  rotation: QuatLike;
}

/** A read-only 3D oriented capsule-like object with `center`, `halfHeight`, `radius`, and `rotation`. */
export interface ReadonlyOrientedCapsule3D {
  readonly center: ReadonlyVec3;
  readonly halfHeight: number;
  readonly radius: number;
  readonly rotation: ReadonlyQuat;
}

const TWO_PI = Math.PI * 2;
const FOUR_THIRDS_PI = (4 / 3) * Math.PI;
const SEG_EPSILON = 1e-12;

/**
 * Computes the squared minimum distance between two 3D line segments `[a0, a1]` and `[b0, b1]`.
 * Based on Ericson, Real-Time Collision Detection §5.1.9.
 */
function segmentSegmentDistanceSq3D(
  a0x: number,
  a0y: number,
  a0z: number,
  a1x: number,
  a1y: number,
  a1z: number,
  b0x: number,
  b0y: number,
  b0z: number,
  b1x: number,
  b1y: number,
  b1z: number,
): number {
  const d1x = a1x - a0x;
  const d1y = a1y - a0y;
  const d1z = a1z - a0z;
  const d2x = b1x - b0x;
  const d2y = b1y - b0y;
  const d2z = b1z - b0z;
  const rx = a0x - b0x;
  const ry = a0y - b0y;
  const rz = a0z - b0z;

  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const f = d2x * rx + d2y * ry + d2z * rz;

  let s: number;
  let t: number;

  if (a <= SEG_EPSILON && e <= SEG_EPSILON) {
    return rx * rx + ry * ry + rz * rz;
  }
  if (a <= SEG_EPSILON) {
    s = 0;
    t = Math.max(0, Math.min(1, f / e));
  } else {
    const c = d1x * rx + d1y * ry + d1z * rz;
    if (e <= SEG_EPSILON) {
      t = 0;
      s = Math.max(0, Math.min(1, -c / a));
    } else {
      const b = d1x * d2x + d1y * d2y + d1z * d2z;
      const denom = a * e - b * b;

      if (denom !== 0) {
        s = Math.max(0, Math.min(1, (b * f - c * e) / denom));
      } else {
        s = 0;
      }

      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = Math.max(0, Math.min(1, -c / a));
      } else if (t > 1) {
        t = 1;
        s = Math.max(0, Math.min(1, (b - c) / a));
      }
    }
  }

  const dx = a0x + d1x * s - (b0x + d2x * t);
  const dy = a0y + d1y * s - (b0y + d2y * t);
  const dz = a0z + d1z * s - (b0z + d2z * t);
  return dx * dx + dy * dy + dz * dz;
}

/**
 * 3D oriented capsule (swept sphere) defined by `center`, `halfHeight` (half of the inner segment
 * length along the local Y axis), `radius`, and unit quaternion `rotation` (right-handed, Y-up).
 *
 * At identity rotation, the inner segment spans `[center.y - halfHeight, center.y + halfHeight]`
 * along the Y axis, and the total tip-to-tip length is `2 * halfHeight + 2 * radius`.
 *
 * A negative `radius` or `halfHeight` represents an empty capsule (see `makeEmpty()` / `isEmpty()`).
 */
export class OrientedCapsule3D implements OrientedCapsule3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 9;

  /** Frozen zero-size capsule at the origin (`center = (0, 0, 0)`, `halfHeight = 0`, `radius = 0`, `rotation = (0, 0, 0, 1)`). */
  static readonly ZERO: ReadonlyOrientedCapsule3D = /* @__PURE__ */ (() => {
    const c = new OrientedCapsule3D();
    Object.freeze(c.center);
    Object.freeze(c.rotation);
    return Object.freeze(c);
  })();

  /** Frozen unit Y-up capsule at the origin (`center = (0, 0, 0)`, `halfHeight = 0.5`, `radius = 1`, `rotation = (0, 0, 0, 1)`). */
  static readonly UNIT: ReadonlyOrientedCapsule3D = /* @__PURE__ */ (() => {
    const c = new OrientedCapsule3D({ x: 0, y: 0, z: 0 }, 0.5, 1, Quat.IDENTITY);
    Object.freeze(c.center);
    Object.freeze(c.rotation);
    return Object.freeze(c);
  })();

  //////// Properties

  readonly center: Vec3;
  halfHeight: number;
  radius: number;
  readonly rotation: Quat;

  //////// Constructor

  /**
   * Creates a new 3D oriented capsule.
   * Defaults to `center = (0, 0, 0)`, `halfHeight = 0`, `radius = 0`, and identity `rotation`.
   */
  constructor(center?: ReadonlyVec3, halfHeight = 0, radius = 0, rotation?: ReadonlyQuat) {
    this.center = center ? new Vec3(center.x, center.y, center.z) : new Vec3(0, 0, 0);
    this.halfHeight = halfHeight;
    this.radius = radius;
    this.rotation = rotation
      ? new Quat(rotation.x, rotation.y, rotation.z, rotation.w)
      : new Quat(0, 0, 0, 1);
  }

  //////// Public methods

  /** Sets `center`, `halfHeight`, `radius`, and `rotation` (defaults to identity). */
  set(center: ReadonlyVec3, halfHeight: number, radius: number, rotation?: ReadonlyQuat): this {
    this.center.set(center.x, center.y, center.z);
    this.halfHeight = halfHeight;
    this.radius = radius;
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

  /** Sets half of the inner segment length. */
  setHalfHeight(halfHeight: number): this {
    this.halfHeight = halfHeight;
    return this;
  }

  /** Sets the full inner segment length (`halfHeight = length / 2`). */
  setSegmentLength(length: number): this {
    this.halfHeight = length * 0.5;
    return this;
  }

  /** Sets the radius. */
  setRadius(radius: number): this {
    this.radius = radius;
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

  /** Resets this capsule to `center = (0, 0, 0)`, `halfHeight = 0`, `radius = 0`, and identity `rotation`. */
  zero(): this {
    this.center.set(0, 0, 0);
    this.halfHeight = 0;
    this.radius = 0;
    this.rotation.identity();
    return this;
  }

  /** Resets this capsule to the empty state (`center = (0, 0, 0)`, `halfHeight = -1`, `radius = -1`, identity `rotation`). */
  makeEmpty(): this {
    this.center.set(0, 0, 0);
    this.halfHeight = -1;
    this.radius = -1;
    this.rotation.identity();
    return this;
  }

  /** Copies `center`, `halfHeight`, `radius`, and `rotation` from `c`. */
  copy(c: ReadonlyOrientedCapsule3D): this {
    this.center.set(c.center.x, c.center.y, c.center.z);
    this.halfHeight = c.halfHeight;
    this.radius = c.radius;
    this.rotation.set(c.rotation.x, c.rotation.y, c.rotation.z, c.rotation.w);
    return this;
  }

  /** Returns a new `OrientedCapsule3D` with the same properties. */
  clone(): OrientedCapsule3D {
    return new OrientedCapsule3D(this.center, this.halfHeight, this.radius, this.rotation);
  }

  /** Reads `[cx, cy, cz, halfHeight, radius, qx, qy, qz, qw]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.center.set(array[offset], array[offset + 1], array[offset + 2]);
    this.halfHeight = array[offset + 3];
    this.radius = array[offset + 4];
    this.rotation.set(array[offset + 5], array[offset + 6], array[offset + 7], array[offset + 8]);
    return this;
  }

  /** Writes `[cx, cy, cz, halfHeight, radius, qx, qy, qz, qw]` into an interleaved array/TypedArray starting at `offset`, or returns a new 9-element tuple. */
  toArray(): [number, number, number, number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.center.x,
        this.center.y,
        this.center.z,
        this.halfHeight,
        this.radius,
        this.rotation.x,
        this.rotation.y,
        this.rotation.z,
        this.rotation.w,
      ];
    }
    out[offset] = this.center.x;
    out[offset + 1] = this.center.y;
    out[offset + 2] = this.center.z;
    out[offset + 3] = this.halfHeight;
    out[offset + 4] = this.radius;
    out[offset + 5] = this.rotation.x;
    out[offset + 6] = this.rotation.y;
    out[offset + 7] = this.rotation.z;
    out[offset + 8] = this.rotation.w;
    return out;
  }

  /** Reads `(center, halfHeight, radius, rotation)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    cxs: ArrayLike<number>,
    cys: ArrayLike<number>,
    czs: ArrayLike<number>,
    halfHeights: ArrayLike<number>,
    radii: ArrayLike<number>,
    qxs: ArrayLike<number>,
    qys: ArrayLike<number>,
    qzs: ArrayLike<number>,
    qws: ArrayLike<number>,
    index: number,
  ): this {
    this.center.set(cxs[index], cys[index], czs[index]);
    this.halfHeight = halfHeights[index];
    this.radius = radii[index];
    this.rotation.set(qxs[index], qys[index], qzs[index], qws[index]);
    return this;
  }

  /** Writes `(center, halfHeight, radius, rotation)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    cxs: MutableArrayLike<number>,
    cys: MutableArrayLike<number>,
    czs: MutableArrayLike<number>,
    halfHeights: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    qxs: MutableArrayLike<number>,
    qys: MutableArrayLike<number>,
    qzs: MutableArrayLike<number>,
    qws: MutableArrayLike<number>,
    index: number,
  ): this {
    cxs[index] = this.center.x;
    cys[index] = this.center.y;
    czs[index] = this.center.z;
    halfHeights[index] = this.halfHeight;
    radii[index] = this.radius;
    qxs[index] = this.rotation.x;
    qys[index] = this.rotation.y;
    qzs[index] = this.rotation.z;
    qws[index] = this.rotation.w;
    return this;
  }

  //////// Construction & conversion helpers

  /**
   * Sets this capsule from `center`, total tip-to-tip `height`, `radius`, and optional `rotation`.
   * If `height <= 2 * radius`, `halfHeight` collapses to `0`.
   */
  fromCenterHeight(
    center: ReadonlyVec3,
    height: number,
    radius: number,
    rotation?: ReadonlyQuat,
  ): this {
    this.center.set(center.x, center.y, center.z);
    this.halfHeight = Math.max(0, height * 0.5 - radius);
    this.radius = radius;
    if (rotation) {
      this.rotation.set(rotation.x, rotation.y, rotation.z, rotation.w);
    } else {
      this.rotation.identity();
    }
    return this;
  }

  /**
   * Sets this capsule from segment endpoints `start`, `end`, and `radius`.
   * Local `+Y` is aligned with `end - start` (identity rotation if `start` equals `end`).
   */
  fromEndpoints(start: ReadonlyVec3, end: ReadonlyVec3, radius: number): this {
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const dz = end.z - start.z;
    const len = Math.hypot(dx, dy, dz);
    this.center.set((start.x + end.x) * 0.5, (start.y + end.y) * 0.5, (start.z + end.z) * 0.5);
    this.halfHeight = len * 0.5;
    this.radius = radius;
    if (len > 0) {
      const inv = 1 / len;
      this.rotation.fromUnitVectors(Vec3.UP, { x: dx * inv, y: dy * inv, z: dz * inv });
    } else {
      this.rotation.identity();
    }
    return this;
  }

  /**
   * Sets this oriented capsule from a segment-based `Capsule3D` `c`.
   * Sets this capsule to empty if `c` is empty.
   */
  fromCapsule(c: ReadonlyCapsule3D): this {
    if (c.radius < 0) {
      return this.makeEmpty();
    }
    return this.fromEndpoints(c.start, c.end, c.radius);
  }

  /** Converts this oriented capsule to a segment-based `Capsule3D` in `out`. */
  toCapsule(out = new Capsule3D()): Capsule3D {
    return OrientedCapsule3D.toCapsule(this, out);
  }

  //////// Metrics & derived geometry

  /** Returns the length of the inner segment (`2 * halfHeight`, or `0` if empty). */
  segmentLength(): number {
    return this.isEmpty() ? 0 : this.halfHeight * 2;
  }

  /** Returns the total tip-to-tip length (`2 * halfHeight + 2 * radius`, or `0` if empty). */
  totalLength(): number {
    return this.isEmpty() ? 0 : (this.halfHeight + this.radius) * 2;
  }

  /** Returns the diameter (`2 * radius`, or `0` if empty). */
  diameter(): number {
    return this.isEmpty() ? 0 : this.radius * 2;
  }

  /** Returns the total surface area (`2 * π * r * (2 * halfHeight + 2 * r)`, or `0` if empty). */
  surfaceArea(): number {
    if (this.isEmpty()) {
      return 0;
    }
    return TWO_PI * this.radius * (this.halfHeight * 2 + this.radius * 2);
  }

  /** Returns the volume (`π * r^2 * (2 * halfHeight) + (4/3) * π * r^3`, or `0` if empty). */
  volume(): number {
    if (this.isEmpty()) {
      return 0;
    }
    const r = this.radius;
    return Math.PI * r * r * (this.halfHeight * 2) + FOUR_THIRDS_PI * r * r * r;
  }

  /** Writes the unit local `+X` axis into `out`. */
  getAxisX(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y));
  }

  /** Writes the unit local `+Y` spine axis into `out`. */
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

  /** Writes the bottom endpoint `center - axisY * halfHeight` into `out` (`center` if empty). */
  getStart(out = new Vec3()): Vec3 {
    return OrientedCapsule3D.getStart(this, out);
  }

  /** Writes the top endpoint `center + axisY * halfHeight` into `out` (`center` if empty). */
  getEnd(out = new Vec3()): Vec3 {
    return OrientedCapsule3D.getEnd(this, out);
  }

  /** Writes `[start, end]` segment endpoints into `outStart` and `outEnd` (`center` if empty). */
  getEndpoints(outStart = new Vec3(), outEnd = new Vec3()): [Vec3, Vec3] {
    return OrientedCapsule3D.getEndpoints(this, outStart, outEnd);
  }

  /** Writes the exact tight axis-aligned bounding `AABB3D` of this capsule into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return OrientedCapsule3D.getBounds(this, out);
  }

  //////// Transformations (in-place)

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

  /** Scales `halfHeight` and `radius` uniformly by `Math.abs(factor)`. No-op if empty. */
  scale(factor: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const f = Math.abs(factor);
    this.halfHeight *= f;
    this.radius *= f;
    return this;
  }

  /**
   * Expands (or shrinks) `radius` by `delta`, clamping to `0` when shrinking.
   * No-op if empty.
   */
  expandByScalar(delta: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.radius = Math.max(0, this.radius + delta);
    return this;
  }

  /**
   * Transforms this capsule by a 3D TRS transform `t`.
   * Transforms the center and spine axis by `t` and scales `radius` by `max(|sx|, |sy|, |sz|)`.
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

    if (sx === sy && sy === sz && sx >= 0) {
      this.halfHeight *= sx;
      this.radius *= sx;
      this.rotation.premul(t.rotation).normalize();
      return this;
    }

    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;
    const ux = 2 * (qx * qy - qw * qz);
    const uy = 1 - 2 * (qx * qx + qz * qz);
    const uz = 2 * (qy * qz + qw * qx);

    const dirX = m00 * ux + m01 * uy + m02 * uz;
    const dirY = m10 * ux + m11 * uy + m12 * uz;
    const dirZ = m20 * ux + m21 * uy + m22 * uz;
    const dirLen = Math.hypot(dirX, dirY, dirZ);

    this.halfHeight *= dirLen;
    if (dirLen > 0) {
      const inv = 1 / dirLen;
      this.rotation.fromUnitVectors(Vec3.UP, { x: dirX * inv, y: dirY * inv, z: dirZ * inv });
    } else {
      this.rotation.premul(t.rotation).normalize();
    }
    this.radius *= Math.max(asx, asy, asz);
    return this;
  }

  /**
   * Transforms this capsule by a 3D affine 4x4 column-major matrix `m`.
   * Transforms the center, aligns the spine axis with `m * localY` while preserving local roll/twist,
   * and scales `radius` by `sigma_max` of the upper-left 3x3 linear part (guaranteed enclosing under shear).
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

    // Local X, Y, Z axes
    const lxX = 1 - (yy + zz);
    const lxY = xy + wz;
    const lxZ = xz - wy;

    const lyX = xy - wz;
    const lyY = 1 - (xx + zz);
    const lyZ = yz + wx;

    const lzX = xz + wy;
    const lzY = yz - wx;
    const lzZ = 1 - (xx + yy);

    // Transform spine axis (local Y)
    const dirX = m.m00 * lyX + m.m01 * lyY + m.m02 * lyZ;
    const dirY = m.m10 * lyX + m.m11 * lyY + m.m12 * lyZ;
    const dirZ = m.m20 * lyX + m.m21 * lyY + m.m22 * lyZ;
    const dirLen = Math.hypot(dirX, dirY, dirZ);

    this.halfHeight *= dirLen;
    if (dirLen > 0) {
      const invY = 1 / dirLen;
      const nyX = dirX * invY;
      const nyY = dirY * invY;
      const nyZ = dirZ * invY;

      // Preserve local roll/twist by Gram-Schmidt orthonormalizing transformed local X against new Y
      const txX = m.m00 * lxX + m.m01 * lxY + m.m02 * lxZ;
      const txY = m.m10 * lxX + m.m11 * lxY + m.m12 * lxZ;
      const txZ = m.m20 * lxX + m.m21 * lxY + m.m22 * lxZ;
      const dotXY = txX * nyX + txY * nyY + txZ * nyZ;
      const pxX = txX - dotXY * nyX;
      const pxY = txY - dotXY * nyY;
      const pxZ = txZ - dotXY * nyZ;
      const pxLen = Math.hypot(pxX, pxY, pxZ);

      if (pxLen > SEG_EPSILON) {
        const invX = 1 / pxLen;
        const nxX = pxX * invX;
        const nxY = pxY * invX;
        const nxZ = pxZ * invX;
        const nzX = nxY * nyZ - nxZ * nyY;
        const nzY = nxZ * nyX - nxX * nyZ;
        const nzZ = nxX * nyY - nxY * nyX;
        setQuatFromBasis(this.rotation, nxX, nxY, nxZ, nyX, nyY, nyZ, nzX, nzY, nzZ);
      } else {
        // Fallback to transformed local Z if local X collapsed onto spine
        const tzX = m.m00 * lzX + m.m01 * lzY + m.m02 * lzZ;
        const tzY = m.m10 * lzX + m.m11 * lzY + m.m12 * lzZ;
        const tzZ = m.m20 * lzX + m.m21 * lzY + m.m22 * lzZ;
        const dotZY = tzX * nyX + tzY * nyY + tzZ * nyZ;
        const pzX = tzX - dotZY * nyX;
        const pzY = tzY - dotZY * nyY;
        const pzZ = tzZ - dotZY * nyZ;
        const pzLen = Math.hypot(pzX, pzY, pzZ);
        if (pzLen > SEG_EPSILON) {
          const invZ = 1 / pzLen;
          const nzX = pzX * invZ;
          const nzY = pzY * invZ;
          const nzZ = pzZ * invZ;
          const nxX = nyY * nzZ - nyZ * nzY;
          const nxY = nyZ * nzX - nyX * nzZ;
          const nxZ = nyX * nzY - nyY * nzX;
          setQuatFromBasis(this.rotation, nxX, nxY, nxZ, nyX, nyY, nyZ, nzX, nzY, nzZ);
        } else {
          this.rotation.fromUnitVectors(Vec3.UP, { x: nyX, y: nyY, z: nyZ });
        }
      }
    } else {
      this.rotation.identity();
    }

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

  /**
   * Interpolates `center`, `halfHeight`, and `radius` linearly and `rotation` spherically (slerp)
   * toward `c` by factor `t`.
   */
  lerp(c: ReadonlyOrientedCapsule3D, t: number): this {
    this.center.x += (c.center.x - this.center.x) * t;
    this.center.y += (c.center.y - this.center.y) * t;
    this.center.z += (c.center.z - this.center.z) * t;
    this.halfHeight += (c.halfHeight - this.halfHeight) * t;
    this.radius += (c.radius - this.radius) * t;
    this.rotation.slerp(c.rotation, t);
    return this;
  }

  //////// Spatial queries

  /** Transforms a world-space point `p` into this capsule's local space (centered at origin) into `out`. */
  worldToLocal(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OrientedCapsule3D.worldToLocal(this, p, out);
  }

  /** Transforms a local-space point `p` into world space into `out`. */
  localToWorld(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OrientedCapsule3D.localToWorld(this, p, out);
  }

  /** Writes the closest point on the inner segment to `p` into `out` (`center` if empty). */
  closestPointOnSegment(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OrientedCapsule3D.closestPointOnSegment(this, p, out);
  }

  /** Returns `true` if `p` is inside or on the surface of this capsule (`false` if empty). */
  containsPoint(p: ReadonlyVec3): boolean {
    return OrientedCapsule3D.containsPoint(this, p);
  }

  /**
   * Returns the signed Euclidean distance from this capsule's surface to `p`:
   * negative inside, `0` on the surface, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return OrientedCapsule3D.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this capsule's volume to `p` (`0` if inside or on the surface,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec3): number {
    return OrientedCapsule3D.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return OrientedCapsule3D.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this capsule's volume into `out`.
   * If `p` is inside or on the surface, copies `p`; otherwise projects `p` onto the surface.
   * If empty, writes `center` into `out`.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OrientedCapsule3D.clampPoint(this, p, out);
  }

  /** Returns `true` if this capsule intersects `c` (`false` if either is empty). */
  intersects(c: ReadonlyOrientedCapsule3D): boolean {
    return OrientedCapsule3D.intersects(this, c);
  }

  /** Writes the farthest point on this oriented capsule in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OrientedCapsule3D.getSupport(this, direction, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this capsule is empty (`radius < 0 || halfHeight < 0`). */
  isEmpty(): boolean {
    return this.radius < 0 || this.halfHeight < 0;
  }

  /** Returns `true` if this capsule strictly equals `c`. */
  equals(c: ReadonlyOrientedCapsule3D): boolean {
    return (
      this.center.x === c.center.x &&
      this.center.y === c.center.y &&
      this.center.z === c.center.z &&
      this.halfHeight === c.halfHeight &&
      this.radius === c.radius &&
      this.rotation.x === c.rotation.x &&
      this.rotation.y === c.rotation.y &&
      this.rotation.z === c.rotation.z &&
      this.rotation.w === c.rotation.w
    );
  }

  /**
   * Returns `true` if `center`, `halfHeight`, `radius`, and `rotation` (accounting for quaternion
   * `q === -q` double-cover) are within `epsilon` of `c`.
   */
  approxEquals(c: ReadonlyOrientedCapsule3D, epsilon = OrientedCapsule3D.EPSILON): boolean {
    return (
      Math.abs(this.center.x - c.center.x) <= epsilon &&
      Math.abs(this.center.y - c.center.y) <= epsilon &&
      Math.abs(this.center.z - c.center.z) <= epsilon &&
      Math.abs(this.halfHeight - c.halfHeight) <= epsilon &&
      Math.abs(this.radius - c.radius) <= epsilon &&
      Quat.rotationEquals(this.rotation, c.rotation, epsilon)
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return (
      this.center.isFinite() &&
      Number.isFinite(this.halfHeight) &&
      Number.isFinite(this.radius) &&
      this.rotation.isFinite()
    );
  }

  toString(): string {
    return `OrientedCapsule3D(center=(${this.center.x}, ${this.center.y}, ${this.center.z}), halfHeight=${this.halfHeight}, radius=${this.radius}, rotation=(${this.rotation.x}, ${this.rotation.y}, ${this.rotation.z}, ${this.rotation.w}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `c` into `out`. */
  static from(c: ReadonlyOrientedCapsule3D, out = new OrientedCapsule3D()): OrientedCapsule3D {
    return out.copy(c);
  }

  /** Creates a capsule from `center`, total tip-to-tip `height`, `radius`, and optional `rotation` into `out`. */
  static fromCenterHeight(
    center: ReadonlyVec3,
    height: number,
    radius: number,
    rotation?: ReadonlyQuat,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.fromCenterHeight(center, height, radius, rotation);
  }

  /** Creates a capsule from segment endpoints `start`, `end`, and `radius` into `out`. */
  static fromEndpoints(
    start: ReadonlyVec3,
    end: ReadonlyVec3,
    radius: number,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.fromEndpoints(start, end, radius);
  }

  /** Creates an oriented capsule from a segment-based `Capsule3D` `c` into `out`. */
  static fromCapsule(c: ReadonlyCapsule3D, out = new OrientedCapsule3D()): OrientedCapsule3D {
    return out.fromCapsule(c);
  }

  /** Reads `[cx, cy, cz, halfHeight, radius, qx, qy, qz, qw]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(
    array: ArrayLike<number>,
    offset = 0,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[cx, cy, cz, halfHeight, radius, qx, qy, qz, qw]` of `c` into an interleaved array/TypedArray starting at `offset`, or returns a new 9-element tuple. */
  static toArray(
    c: ReadonlyOrientedCapsule3D,
  ): [number, number, number, number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    c: ReadonlyOrientedCapsule3D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    c: ReadonlyOrientedCapsule3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        c.center.x,
        c.center.y,
        c.center.z,
        c.halfHeight,
        c.radius,
        c.rotation.x,
        c.rotation.y,
        c.rotation.z,
        c.rotation.w,
      ];
    }
    out[offset] = c.center.x;
    out[offset + 1] = c.center.y;
    out[offset + 2] = c.center.z;
    out[offset + 3] = c.halfHeight;
    out[offset + 4] = c.radius;
    out[offset + 5] = c.rotation.x;
    out[offset + 6] = c.rotation.y;
    out[offset + 7] = c.rotation.z;
    out[offset + 8] = c.rotation.w;
    return out;
  }

  /** Reads `(center, halfHeight, radius, rotation)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    cxs: ArrayLike<number>,
    cys: ArrayLike<number>,
    czs: ArrayLike<number>,
    halfHeights: ArrayLike<number>,
    radii: ArrayLike<number>,
    qxs: ArrayLike<number>,
    qys: ArrayLike<number>,
    qzs: ArrayLike<number>,
    qws: ArrayLike<number>,
    index: number,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.fromSoA(cxs, cys, czs, halfHeights, radii, qxs, qys, qzs, qws, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `c` by `offset` into `out`. */
  static translate(
    c: ReadonlyOrientedCapsule3D,
    offset: ReadonlyVec3,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.copy(c).translate(offset);
  }

  /** Post-multiplies `c.rotation` by `q` into `out`. */
  static rotate(
    c: ReadonlyOrientedCapsule3D,
    q: ReadonlyQuat,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.copy(c).rotate(q);
  }

  /** Pre-multiplies `c.rotation` by `q` into `out`. */
  static rotateWorld(
    c: ReadonlyOrientedCapsule3D,
    q: ReadonlyQuat,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.copy(c).rotateWorld(q);
  }

  /** Scales `c` uniformly by `Math.abs(factor)` into `out`. */
  static scale(
    c: ReadonlyOrientedCapsule3D,
    factor: number,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.copy(c).scale(factor);
  }

  /** Expands `c`'s radius by `delta` (clamped to `0` when non-empty) into `out`. */
  static expandByScalar(
    c: ReadonlyOrientedCapsule3D,
    delta: number,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.copy(c).expandByScalar(delta);
  }

  /** Transforms `c` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    c: ReadonlyOrientedCapsule3D,
    t: ReadonlyTransform3D,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.copy(c).transformByTransform3D(t);
  }

  /** Transforms `c` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(
    c: ReadonlyOrientedCapsule3D,
    m: ReadonlyMat4,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    return out.copy(c).transformByMat4(m);
  }

  /** Interpolates `center`, `halfHeight`, and `radius` linearly and `rotation` spherically (slerp) into `out`. */
  static lerp(
    a: ReadonlyOrientedCapsule3D,
    b: ReadonlyOrientedCapsule3D,
    t: number,
    out = new OrientedCapsule3D(),
  ): OrientedCapsule3D {
    const acx = a.center.x;
    const acy = a.center.y;
    const acz = a.center.z;
    const ahh = a.halfHeight;
    const ar = a.radius;
    out.center.set(
      acx + (b.center.x - acx) * t,
      acy + (b.center.y - acy) * t,
      acz + (b.center.z - acz) * t,
    );
    out.halfHeight = ahh + (b.halfHeight - ahh) * t;
    out.radius = ar + (b.radius - ar) * t;
    Quat.slerp(a.rotation, b.rotation, t, out.rotation);
    return out;
  }

  /** Converts `c` into a segment-based `Capsule3D` in `out`. */
  static toCapsule(c: ReadonlyOrientedCapsule3D, out = new Capsule3D()): Capsule3D {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.makeEmpty();
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz) * c.halfHeight;
    const uy = (1 - 2 * (qx * qx + qz * qz)) * c.halfHeight;
    const uz = 2 * (qy * qz + qw * qx) * c.halfHeight;
    out.start.set(c.center.x - ux, c.center.y - uy, c.center.z - uz);
    out.end.set(c.center.x + ux, c.center.y + uy, c.center.z + uz);
    out.radius = c.radius;
    return out;
  }

  /** Writes the bottom endpoint of `c` into `out` (`center` if empty). */
  static getStart(c: ReadonlyOrientedCapsule3D, out = new Vec3()): Vec3 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(c.center.x, c.center.y, c.center.z);
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz) * c.halfHeight;
    const uy = (1 - 2 * (qx * qx + qz * qz)) * c.halfHeight;
    const uz = 2 * (qy * qz + qw * qx) * c.halfHeight;
    return out.set(c.center.x - ux, c.center.y - uy, c.center.z - uz);
  }

  /** Writes the top endpoint of `c` into `out` (`center` if empty). */
  static getEnd(c: ReadonlyOrientedCapsule3D, out = new Vec3()): Vec3 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(c.center.x, c.center.y, c.center.z);
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz) * c.halfHeight;
    const uy = (1 - 2 * (qx * qx + qz * qz)) * c.halfHeight;
    const uz = 2 * (qy * qz + qw * qx) * c.halfHeight;
    return out.set(c.center.x + ux, c.center.y + uy, c.center.z + uz);
  }

  /** Writes `[start, end]` endpoints of `c` into `outStart` and `outEnd` (`center` if empty). */
  static getEndpoints(
    c: ReadonlyOrientedCapsule3D,
    outStart = new Vec3(),
    outEnd = new Vec3(),
  ): [Vec3, Vec3] {
    if (c.radius < 0 || c.halfHeight < 0) {
      outStart.set(c.center.x, c.center.y, c.center.z);
      outEnd.set(c.center.x, c.center.y, c.center.z);
      return [outStart, outEnd];
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz) * c.halfHeight;
    const uy = (1 - 2 * (qx * qx + qz * qz)) * c.halfHeight;
    const uz = 2 * (qy * qz + qw * qx) * c.halfHeight;
    outStart.set(c.center.x - ux, c.center.y - uy, c.center.z - uz);
    outEnd.set(c.center.x + ux, c.center.y + uy, c.center.z + uz);
    return [outStart, outEnd];
  }

  /** Writes the exact tight axis-aligned bounding `AABB3D` of `c` into `out`. */
  static getBounds(c: ReadonlyOrientedCapsule3D, out = new AABB3D()): AABB3D {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.makeEmpty();
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz);
    const uy = 1 - 2 * (qx * qx + qz * qz);
    const uz = 2 * (qy * qz + qw * qx);

    const halfX = Math.abs(ux) * c.halfHeight + c.radius;
    const halfY = Math.abs(uy) * c.halfHeight + c.radius;
    const halfZ = Math.abs(uz) * c.halfHeight + c.radius;
    out.min.set(c.center.x - halfX, c.center.y - halfY, c.center.z - halfZ);
    out.max.set(c.center.x + halfX, c.center.y + halfY, c.center.z + halfZ);
    return out;
  }

  /** Transforms a world-space point `p` into `c`'s local space into `out`. */
  static worldToLocal(c: ReadonlyOrientedCapsule3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;

    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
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

  /** Transforms a local-space point `p` in `c` into world space into `out`. */
  static localToWorld(c: ReadonlyOrientedCapsule3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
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

    const lx = p.x;
    const ly = p.y;
    const lz = p.z;
    return out.set(
      c.center.x + lx * (1 - (yy + zz)) + ly * (xy - wz) + lz * (xz + wy),
      c.center.y + lx * (xy + wz) + ly * (1 - (xx + zz)) + lz * (yz - wx),
      c.center.z + lx * (xz - wy) + ly * (yz + wx) + lz * (1 - (xx + yy)),
    );
  }

  /** Writes the closest point on `c`'s inner segment to `p` into `out` (`center` if empty). */
  static closestPointOnSegment(
    c: ReadonlyOrientedCapsule3D,
    p: ReadonlyVec3,
    out = new Vec3(),
  ): Vec3 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(c.center.x, c.center.y, c.center.z);
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz);
    const uy = 1 - 2 * (qx * qx + qz * qz);
    const uz = 2 * (qy * qz + qw * qx);

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;
    const proj = Math.max(-c.halfHeight, Math.min(c.halfHeight, dx * ux + dy * uy + dz * uz));
    return out.set(c.center.x + ux * proj, c.center.y + uy * proj, c.center.z + uz * proj);
  }

  /** Clamps `p` to `c`'s volume into `out` (`center` if empty). */
  static clampPoint(c: ReadonlyOrientedCapsule3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(c.center.x, c.center.y, c.center.z);
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz);
    const uy = 1 - 2 * (qx * qx + qz * qz);
    const uz = 2 * (qy * qz + qw * qx);

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;
    const proj = Math.max(-c.halfHeight, Math.min(c.halfHeight, dx * ux + dy * uy + dz * uz));
    const sx = c.center.x + ux * proj;
    const sy = c.center.y + uy * proj;
    const sz = c.center.z + uz * proj;

    const ox = p.x - sx;
    const oy = p.y - sy;
    const oz = p.z - sz;
    const distSq = ox * ox + oy * oy + oz * oz;
    if (distSq <= c.radius * c.radius) {
      return out.set(p.x, p.y, p.z);
    }
    const factor = c.radius / Math.sqrt(distSq);
    return out.set(sx + ox * factor, sy + oy * factor, sz + oz * factor);
  }

  /** Writes the farthest point on `c` in `direction` (convex support point) into `out`. */
  static getSupport(c: ReadonlyOrientedCapsule3D, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(0, 0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    // Spine axis (local Y)
    const ax = 2 * (qx * qy - qw * qz);
    const ay = 1 - 2 * (qx * qx + qz * qz);
    const az = 2 * (qy * qz + qw * qx);
    const sign = dx * ax + dy * ay + dz * az >= 0 ? c.halfHeight : -c.halfHeight;
    let px = c.center.x + ax * sign;
    let py = c.center.y + ay * sign;
    let pz = c.center.z + az * sign;
    const len = Math.hypot(dx, dy, dz);
    if (len > 0) {
      const scale = c.radius / len;
      px += dx * scale;
      py += dy * scale;
      pz += dz * scale;
    }
    return out.set(px, py, pz);
  }

  //////// Static scalar & query operations

  /** Returns the inner segment length of `c` (`0` if empty). */
  static segmentLength(c: ReadonlyOrientedCapsule3D): number {
    return c.radius < 0 || c.halfHeight < 0 ? 0 : c.halfHeight * 2;
  }

  /** Returns the total tip-to-tip length of `c` (`0` if empty). */
  static totalLength(c: ReadonlyOrientedCapsule3D): number {
    return c.radius < 0 || c.halfHeight < 0 ? 0 : (c.halfHeight + c.radius) * 2;
  }

  /** Returns the diameter of `c` (`0` if empty). */
  static diameter(c: ReadonlyOrientedCapsule3D): number {
    return c.radius < 0 || c.halfHeight < 0 ? 0 : c.radius * 2;
  }

  /** Returns the total surface area of `c` (`0` if empty). */
  static surfaceArea(c: ReadonlyOrientedCapsule3D): number {
    return c.radius < 0 || c.halfHeight < 0
      ? 0
      : TWO_PI * c.radius * (c.halfHeight * 2 + c.radius * 2);
  }

  /** Returns the volume of `c` (`0` if empty). */
  static volume(c: ReadonlyOrientedCapsule3D): number {
    if (c.radius < 0 || c.halfHeight < 0) {
      return 0;
    }
    const r = c.radius;
    return Math.PI * r * r * (c.halfHeight * 2) + FOUR_THIRDS_PI * r * r * r;
  }

  /** Returns `true` if `c` is empty (`radius < 0 || halfHeight < 0`). */
  static isEmpty(c: ReadonlyOrientedCapsule3D): boolean {
    return c.radius < 0 || c.halfHeight < 0;
  }

  /** Returns `true` if `p` is inside or on the surface of `c` (`false` if empty). */
  static containsPoint(c: ReadonlyOrientedCapsule3D, p: ReadonlyVec3): boolean {
    if (c.radius < 0 || c.halfHeight < 0) {
      return false;
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz);
    const uy = 1 - 2 * (qx * qx + qz * qz);
    const uz = 2 * (qy * qz + qw * qx);

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;
    const proj = Math.max(-c.halfHeight, Math.min(c.halfHeight, dx * ux + dy * uy + dz * uz));
    const ox = dx - ux * proj;
    const oy = dy - uy * proj;
    const oz = dz - uz * proj;
    return ox * ox + oy * oy + oz * oz <= c.radius * c.radius;
  }

  /** Returns the signed Euclidean distance from `c`'s surface to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(c: ReadonlyOrientedCapsule3D, p: ReadonlyVec3): number {
    if (c.radius < 0 || c.halfHeight < 0) {
      return Infinity;
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz);
    const uy = 1 - 2 * (qx * qx + qz * qz);
    const uz = 2 * (qy * qz + qw * qx);

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;
    const proj = Math.max(-c.halfHeight, Math.min(c.halfHeight, dx * ux + dy * uy + dz * uz));
    return Math.hypot(dx - ux * proj, dy - uy * proj, dz - uz * proj) - c.radius;
  }

  /** Returns the Euclidean distance from `c`'s volume to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(c: ReadonlyOrientedCapsule3D, p: ReadonlyVec3): number {
    if (c.radius < 0 || c.halfHeight < 0) {
      return Infinity;
    }
    return Math.max(0, OrientedCapsule3D.signedDistanceToPoint(c, p));
  }

  /** Returns the squared Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(c: ReadonlyOrientedCapsule3D, p: ReadonlyVec3): number {
    if (c.radius < 0 || c.halfHeight < 0) {
      return Infinity;
    }
    const qx = c.rotation.x;
    const qy = c.rotation.y;
    const qz = c.rotation.z;
    const qw = c.rotation.w;
    const ux = 2 * (qx * qy - qw * qz);
    const uy = 1 - 2 * (qx * qx + qz * qz);
    const uz = 2 * (qy * qz + qw * qx);

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;
    const proj = Math.max(-c.halfHeight, Math.min(c.halfHeight, dx * ux + dy * uy + dz * uz));
    const ox = dx - ux * proj;
    const oy = dy - uy * proj;
    const oz = dz - uz * proj;
    const distSq = ox * ox + oy * oy + oz * oz;
    if (distSq <= c.radius * c.radius) {
      return 0;
    }
    const d = Math.sqrt(distSq) - c.radius;
    return d * d;
  }

  /** Returns `true` if `a` and `b` intersect (`false` if either is empty). */
  static intersects(a: ReadonlyOrientedCapsule3D, b: ReadonlyOrientedCapsule3D): boolean {
    if (a.radius < 0 || a.halfHeight < 0 || b.radius < 0 || b.halfHeight < 0) {
      return false;
    }
    const aqx = a.rotation.x;
    const aqy = a.rotation.y;
    const aqz = a.rotation.z;
    const aqw = a.rotation.w;
    const aux = 2 * (aqx * aqy - aqw * aqz) * a.halfHeight;
    const auy = (1 - 2 * (aqx * aqx + aqz * aqz)) * a.halfHeight;
    const auz = 2 * (aqy * aqz + aqw * aqx) * a.halfHeight;

    const bqx = b.rotation.x;
    const bqy = b.rotation.y;
    const bqz = b.rotation.z;
    const bqw = b.rotation.w;
    const bux = 2 * (bqx * bqy - bqw * bqz) * b.halfHeight;
    const buy = (1 - 2 * (bqx * bqx + bqz * bqz)) * b.halfHeight;
    const buz = 2 * (bqy * bqz + bqw * bqx) * b.halfHeight;

    const distSq = segmentSegmentDistanceSq3D(
      a.center.x - aux,
      a.center.y - auy,
      a.center.z - auz,
      a.center.x + aux,
      a.center.y + auy,
      a.center.z + auz,
      b.center.x - bux,
      b.center.y - buy,
      b.center.z - buz,
      b.center.x + bux,
      b.center.y + buy,
      b.center.z + buz,
    );
    const radiusSum = a.radius + b.radius;
    return distSq <= radiusSum * radiusSum;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyOrientedCapsule3D, b: ReadonlyOrientedCapsule3D): boolean {
    return (
      a.center.x === b.center.x &&
      a.center.y === b.center.y &&
      a.center.z === b.center.z &&
      a.halfHeight === b.halfHeight &&
      a.radius === b.radius &&
      a.rotation.x === b.rotation.x &&
      a.rotation.y === b.rotation.y &&
      a.rotation.z === b.rotation.z &&
      a.rotation.w === b.rotation.w
    );
  }

  /**
   * Returns `true` if `center`, `halfHeight`, `radius`, and `rotation` (accounting for quaternion
   * `q === -q` double-cover) of `a` and `b` are within `epsilon`.
   */
  static approxEquals(
    a: ReadonlyOrientedCapsule3D,
    b: ReadonlyOrientedCapsule3D,
    epsilon = OrientedCapsule3D.EPSILON,
  ): boolean {
    return (
      Math.abs(a.center.x - b.center.x) <= epsilon &&
      Math.abs(a.center.y - b.center.y) <= epsilon &&
      Math.abs(a.center.z - b.center.z) <= epsilon &&
      Math.abs(a.halfHeight - b.halfHeight) <= epsilon &&
      Math.abs(a.radius - b.radius) <= epsilon &&
      Quat.rotationEquals(a.rotation, b.rotation, epsilon)
    );
  }
}
