import type { ReadonlyVec3 } from "./Vec3.js";
import type { ReadonlyVec4 } from "./Vec4.js";
import { Vec3 } from "./Vec3.js";
import { Vec4 } from "./Vec4.js";
import type { ReadonlyMat3 } from "./Mat3.js";
import type { ReadonlyMat4 } from "./Mat4.js";
import { Mat3 } from "./Mat3.js";
import { Mat4 } from "./Mat4.js";
import type { MutableArrayLike } from "../core/types.js";
import { EPSILON, clamp } from "../core/scalar.js";

/** A mutable quaternion-like object with `x`, `y`, `z`, and `w` components. */
export interface QuatLike {
  x: number;
  y: number;
  z: number;
  w: number;
}

/** A read-only quaternion-like object with `x`, `y`, `z`, and `w` components. */
export interface ReadonlyQuat {
  readonly x: number;
  readonly y: number;
  readonly z: number;
  readonly w: number;
}

/** Intrinsic Tait-Bryan Euler rotation orders. */
export type EulerOrder = "XYZ" | "YXZ" | "ZXY" | "ZYX" | "YZX" | "XZY";

/**
 * Unit quaternion for 3D rotations (right-handed, Y-up).
 *
 * Components are stored as `(x, y, z, w)` where `(x, y, z)` is the vector (imaginary) part
 * and `w` is the scalar (real) part.
 */
export class Quat implements QuatLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 4;

  /** Frozen identity quaternion `(0, 0, 0, 1)`. */
  static readonly IDENTITY: ReadonlyQuat = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Quat(0, 0, 0, 1),
  );

  //////// Properties

  x: number;
  y: number;
  z: number;
  w: number;

  //////// Constructor

  /** Creates a new quaternion. If no arguments are passed, an identity quaternion `(0, 0, 0, 1)` is created. */
  constructor(x = 0, y = 0, z = 0, w = 1) {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
  }

  //////// Public methods

  /** Sets all four components. */
  set(x: number, y: number, z: number, w: number): this {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
    return this;
  }

  /** Resets this quaternion to the identity quaternion `(0, 0, 0, 1)`. */
  identity(): this {
    this.x = 0;
    this.y = 0;
    this.z = 0;
    this.w = 1;
    return this;
  }

  /** Copies components from `q`. */
  copy(q: ReadonlyQuat): this {
    this.x = q.x;
    this.y = q.y;
    this.z = q.z;
    this.w = q.w;
    return this;
  }

  /** Returns a new `Quat` with the same components. */
  clone(): Quat {
    return new Quat(this.x, this.y, this.z, this.w);
  }

  /** Reads `(x, y, z, w)` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.x = array[offset];
    this.y = array[offset + 1];
    this.z = array[offset + 2];
    this.w = array[offset + 3];
    return this;
  }

  /** Writes `(x, y, z, w)` into an interleaved array/TypedArray starting at `offset`, or returns a new `[x, y, z, w]` tuple. */
  toArray(): [number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.x, this.y, this.z, this.w];
    }
    out[offset] = this.x;
    out[offset + 1] = this.y;
    out[offset + 2] = this.z;
    out[offset + 3] = this.w;
    return out;
  }

  /** Reads `(x, y, z, w)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    zs: ArrayLike<number>,
    ws: ArrayLike<number>,
    index: number,
  ): this {
    this.x = xs[index];
    this.y = ys[index];
    this.z = zs[index];
    this.w = ws[index];
    return this;
  }

  /** Writes `(x, y, z, w)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    xs: MutableArrayLike<number>,
    ys: MutableArrayLike<number>,
    zs: MutableArrayLike<number>,
    ws: MutableArrayLike<number>,
    index: number,
  ): this {
    xs[index] = this.x;
    ys[index] = this.y;
    zs[index] = this.z;
    ws[index] = this.w;
    return this;
  }

  /** Copies `(x, y, z, w)` components from a `Vec4`. */
  fromVec4(v: ReadonlyVec4): this {
    this.x = v.x;
    this.y = v.y;
    this.z = v.z;
    this.w = v.w;
    return this;
  }

  /** Writes `(x, y, z, w)` components into a `Vec4`. */
  toVec4(out = new Vec4()): Vec4 {
    return out.set(this.x, this.y, this.z, this.w);
  }

  //////// Arithmetic & quaternion algebra (in-place)

  /** Post-multiplies this quaternion by `q` (`this = this * q`, Hamilton product). */
  mul(q: ReadonlyQuat): this {
    const ax = this.x;
    const ay = this.y;
    const az = this.z;
    const aw = this.w;

    const bx = q.x;
    const by = q.y;
    const bz = q.z;
    const bw = q.w;

    this.x = aw * bx + ax * bw + ay * bz - az * by;
    this.y = aw * by - ax * bz + ay * bw + az * bx;
    this.z = aw * bz + ax * by - ay * bx + az * bw;
    this.w = aw * bw - ax * bx - ay * by - az * bz;
    return this;
  }

  /** Pre-multiplies this quaternion by `q` (`this = q * this`, Hamilton product). */
  premul(q: ReadonlyQuat): this {
    const ax = q.x;
    const ay = q.y;
    const az = q.z;
    const aw = q.w;

    const bx = this.x;
    const by = this.y;
    const bz = this.z;
    const bw = this.w;

    this.x = aw * bx + ax * bw + ay * bz - az * by;
    this.y = aw * by - ax * bz + ay * bw + az * bx;
    this.z = aw * bz + ax * by - ay * bx + az * bw;
    this.w = aw * bw - ax * bx - ay * by - az * bz;
    return this;
  }

  /** Post-multiplies this quaternion by a right-handed rotation around the X axis of `radians`. */
  rotateX(radians: number): this {
    const half = radians * 0.5;
    const s = Math.sin(half);
    const c = Math.cos(half);

    const ax = this.x;
    const ay = this.y;
    const az = this.z;
    const aw = this.w;

    this.x = ax * c + aw * s;
    this.y = ay * c + az * s;
    this.z = az * c - ay * s;
    this.w = aw * c - ax * s;
    return this;
  }

  /** Post-multiplies this quaternion by a right-handed rotation around the Y axis of `radians`. */
  rotateY(radians: number): this {
    const half = radians * 0.5;
    const s = Math.sin(half);
    const c = Math.cos(half);

    const ax = this.x;
    const ay = this.y;
    const az = this.z;
    const aw = this.w;

    this.x = ax * c - az * s;
    this.y = ay * c + aw * s;
    this.z = az * c + ax * s;
    this.w = aw * c - ay * s;
    return this;
  }

  /** Post-multiplies this quaternion by a right-handed rotation around the Z axis of `radians`. */
  rotateZ(radians: number): this {
    const half = radians * 0.5;
    const s = Math.sin(half);
    const c = Math.cos(half);

    const ax = this.x;
    const ay = this.y;
    const az = this.z;
    const aw = this.w;

    this.x = ax * c + ay * s;
    this.y = ay * c - ax * s;
    this.z = az * c + aw * s;
    this.w = aw * c - az * s;
    return this;
  }

  /** Conjugates this quaternion in-place (`(-x, -y, -z, w)`). Equal to the inverse for unit quaternions. */
  conjugate(): this {
    this.x = -this.x;
    this.y = -this.y;
    this.z = -this.z;
    return this;
  }

  /**
   * Inverts this quaternion in-place (`conjugate / lengthSq`).
   * Safe for zero quaternions: resets to `(0, 0, 0, 0)` instead of producing `NaN`/`Infinity`.
   */
  invert(): this {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
    if (lenSq === 0) {
      this.x = 0;
      this.y = 0;
      this.z = 0;
      this.w = 0;
      return this;
    }
    const invLenSq = 1 / lenSq;
    this.x = -this.x * invLenSq;
    this.y = -this.y * invLenSq;
    this.z = -this.z * invLenSq;
    this.w = this.w * invLenSq;
    return this;
  }

  /** Negates all four components (represents the same 3D rotation). */
  negate(): this {
    this.x = -this.x;
    this.y = -this.y;
    this.z = -this.z;
    this.w = -this.w;
    return this;
  }

  /** Returns the squared Euclidean norm of this quaternion. */
  lengthSq(): number {
    return this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
  }

  /** Returns the Euclidean norm of this quaternion. */
  length(): number {
    return Math.hypot(this.x, this.y, this.z, this.w);
  }

  /**
   * Normalizes this quaternion to unit length.
   * Safe for zero quaternions: resets to the identity quaternion `(0, 0, 0, 1)` instead of producing `NaN`.
   */
  normalize(): this {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
    if (lenSq === 0) {
      return this.identity();
    }
    const invLen = 1 / Math.sqrt(lenSq);
    this.x *= invLen;
    this.y *= invLen;
    this.z *= invLen;
    this.w *= invLen;
    return this;
  }

  /** Returns the 4D dot product of this quaternion and `q`. */
  dot(q: ReadonlyQuat): number {
    return this.x * q.x + this.y * q.y + this.z * q.z + this.w * q.w;
  }

  /** Returns the unsigned shortest angular distance in radians `[0, PI]` between this unit quaternion and `q`. */
  angleTo(q: ReadonlyQuat): number {
    return 2 * Math.acos(clamp(Math.abs(this.dot(q)), 0, 1));
  }

  //////// Rotations, conversions & interpolation

  /** Sets this quaternion to a right-handed rotation around the X axis by `radians`. */
  fromRotationX(radians: number): this {
    const half = radians * 0.5;
    this.x = Math.sin(half);
    this.y = 0;
    this.z = 0;
    this.w = Math.cos(half);
    return this;
  }

  /** Sets this quaternion to a right-handed rotation around the Y axis by `radians`. */
  fromRotationY(radians: number): this {
    const half = radians * 0.5;
    this.x = 0;
    this.y = Math.sin(half);
    this.z = 0;
    this.w = Math.cos(half);
    return this;
  }

  /** Sets this quaternion to a right-handed rotation around the Z axis by `radians`. */
  fromRotationZ(radians: number): this {
    const half = radians * 0.5;
    this.x = 0;
    this.y = 0;
    this.z = Math.sin(half);
    this.w = Math.cos(half);
    return this;
  }

  /**
   * Sets this quaternion to a right-handed rotation around `axis` by `radians`.
   * Safe for a zero-length axis: resets to the identity quaternion.
   */
  fromAxisAngle(axis: ReadonlyVec3, radians: number): this {
    const len = Math.hypot(axis.x, axis.y, axis.z);
    if (len === 0) {
      return this.identity();
    }
    const half = radians * 0.5;
    const s = Math.sin(half) / len;
    this.x = axis.x * s;
    this.y = axis.y * s;
    this.z = axis.z * s;
    this.w = Math.cos(half);
    return this;
  }

  /**
   * Extracts the normalized rotation axis of this quaternion into `out`
   * (canonicalized so `getAngle()` lies in `[0, PI]`).
   * Returns `(1, 0, 0)` when the rotation angle is effectively zero.
   */
  getAxis(out = new Vec3()): Vec3 {
    const sinHalfSq = this.x * this.x + this.y * this.y + this.z * this.z;
    if (sinHalfSq <= 1e-12) {
      return out.set(1, 0, 0);
    }
    const invSinHalf = (this.w < 0 ? -1 : 1) / Math.sqrt(sinHalfSq);
    return out.set(this.x * invSinHalf, this.y * invSinHalf, this.z * invSinHalf);
  }

  /** Returns the shortest rotation angle in radians `[0, PI]` of this quaternion. */
  getAngle(): number {
    const sinHalf = Math.hypot(this.x, this.y, this.z);
    return 2 * Math.atan2(sinHalf, Math.abs(this.w));
  }

  /**
   * Sets this quaternion from intrinsic Tait-Bryan Euler angles `(x, y, z)` in radians
   * using the specified `order` (default `"XYZ"`).
   */
  fromEuler(x: number, y: number, z: number, order: EulerOrder = "XYZ"): this {
    const c1 = Math.cos(x * 0.5);
    const c2 = Math.cos(y * 0.5);
    const c3 = Math.cos(z * 0.5);

    const s1 = Math.sin(x * 0.5);
    const s2 = Math.sin(y * 0.5);
    const s3 = Math.sin(z * 0.5);

    switch (order) {
      case "XYZ":
        this.x = s1 * c2 * c3 + c1 * s2 * s3;
        this.y = c1 * s2 * c3 - s1 * c2 * s3;
        this.z = c1 * c2 * s3 + s1 * s2 * c3;
        this.w = c1 * c2 * c3 - s1 * s2 * s3;
        break;
      case "YXZ":
        this.x = s1 * c2 * c3 + c1 * s2 * s3;
        this.y = c1 * s2 * c3 - s1 * c2 * s3;
        this.z = c1 * c2 * s3 - s1 * s2 * c3;
        this.w = c1 * c2 * c3 + s1 * s2 * s3;
        break;
      case "ZXY":
        this.x = s1 * c2 * c3 - c1 * s2 * s3;
        this.y = c1 * s2 * c3 + s1 * c2 * s3;
        this.z = c1 * c2 * s3 + s1 * s2 * c3;
        this.w = c1 * c2 * c3 - s1 * s2 * s3;
        break;
      case "ZYX":
        this.x = s1 * c2 * c3 - c1 * s2 * s3;
        this.y = c1 * s2 * c3 + s1 * c2 * s3;
        this.z = c1 * c2 * s3 - s1 * s2 * c3;
        this.w = c1 * c2 * c3 + s1 * s2 * s3;
        break;
      case "YZX":
        this.x = s1 * c2 * c3 + c1 * s2 * s3;
        this.y = c1 * s2 * c3 + s1 * c2 * s3;
        this.z = c1 * c2 * s3 - s1 * s2 * c3;
        this.w = c1 * c2 * c3 - s1 * s2 * s3;
        break;
      case "XZY":
        this.x = s1 * c2 * c3 - c1 * s2 * s3;
        this.y = c1 * s2 * c3 - s1 * c2 * s3;
        this.z = c1 * c2 * s3 + s1 * s2 * c3;
        this.w = c1 * c2 * c3 + s1 * s2 * s3;
        break;
    }
    return this;
  }

  /**
   * Sets this quaternion from intrinsic Tait-Bryan Euler angles stored in `v` (radians)
   * using the specified `order` (default `"XYZ"`).
   */
  fromEulerVec(v: ReadonlyVec3, order: EulerOrder = "XYZ"): this {
    return this.fromEuler(v.x, v.y, v.z, order);
  }

  /**
   * Extracts intrinsic Tait-Bryan Euler angles `(x, y, z)` in radians from this unit quaternion
   * using the specified `order` (default `"XYZ"`) into `out`.
   */
  toEuler(order: EulerOrder = "XYZ", out = new Vec3()): Vec3 {
    return Quat.toEuler(this, order, out);
  }

  /**
   * Sets this quaternion from a 3x3 pure rotation matrix `m` using Shepperd's method.
   */
  fromMat3(m: ReadonlyMat3): this {
    return this.fromRotationMatrixElements(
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
  }

  /** Converts this unit quaternion to a 3x3 rotation matrix in `out`. */
  toMat3(out = new Mat3()): Mat3 {
    const x = this.x;
    const y = this.y;
    const z = this.z;
    const w = this.w;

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

    return out.set(
      1 - (yy + zz),
      xy + wz,
      xz - wy,
      xy - wz,
      1 - (xx + zz),
      yz + wx,
      xz + wy,
      yz - wx,
      1 - (xx + yy),
    );
  }

  /**
   * Sets this quaternion from the rotation component of a 4x4 matrix `m`.
   * Basis columns are normalized to remove scale. Safe for degenerate zero-scale matrices: resets to identity.
   */
  fromMat4(m: ReadonlyMat4): this {
    const sx = Math.hypot(m.m00, m.m10, m.m20);
    const sy = Math.hypot(m.m01, m.m11, m.m21);
    const sz = Math.hypot(m.m02, m.m12, m.m22);

    if (sx === 0 || sy === 0 || sz === 0) {
      return this.identity();
    }

    const det =
      m.m00 * (m.m11 * m.m22 - m.m12 * m.m21) -
      m.m01 * (m.m10 * m.m22 - m.m12 * m.m20) +
      m.m02 * (m.m10 * m.m21 - m.m11 * m.m20);

    const invX = (det < 0 ? -1 : 1) / sx;
    const invY = 1 / sy;
    const invZ = 1 / sz;

    return this.fromRotationMatrixElements(
      m.m00 * invX,
      m.m10 * invX,
      m.m20 * invX,
      m.m01 * invY,
      m.m11 * invY,
      m.m21 * invY,
      m.m02 * invZ,
      m.m12 * invZ,
      m.m22 * invZ,
    );
  }

  /** Converts this unit quaternion to a 4x4 rotation matrix in `out`. */
  toMat4(out = new Mat4()): Mat4 {
    const x = this.x;
    const y = this.y;
    const z = this.z;
    const w = this.w;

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

    return out.set(
      1 - (yy + zz),
      xy + wz,
      xz - wy,
      0,
      xy - wz,
      1 - (xx + zz),
      yz + wx,
      0,
      xz + wy,
      yz - wx,
      1 - (xx + yy),
      0,
      0,
      0,
      0,
      1,
    );
  }

  /**
   * Sets this quaternion to the shortest-arc rotation from unit vector `from` to unit vector `to`.
   * Safe for parallel and anti-parallel unit vectors.
   */
  fromUnitVectors(from: ReadonlyVec3, to: ReadonlyVec3): this {
    const dot = from.x * to.x + from.y * to.y + from.z * to.z;
    const r = dot + 1;

    if (r < 1e-6) {
      // Anti-parallel: rotate 180 degrees around an axis orthogonal to `from`
      if (Math.abs(from.x) > Math.abs(from.z)) {
        this.x = -from.y;
        this.y = from.x;
        this.z = 0;
        this.w = 0;
      } else {
        this.x = 0;
        this.y = -from.z;
        this.z = from.y;
        this.w = 0;
      }
    } else {
      this.x = from.y * to.z - from.z * to.y;
      this.y = from.z * to.x - from.x * to.z;
      this.z = from.x * to.y - from.y * to.x;
      this.w = r;
    }

    return this.normalize();
  }

  /**
   * Sets this quaternion to a right-handed Y-up orientation whose local forward (`Vec3.FORWARD = (0, 0, -1)`)
   * points along `forward` and local up (`Vec3.UP = (0, 1, 0)`) aligns with `up`.
   * Safe for degenerate inputs (`forward` is zero or collinear with `up`): resets to identity.
   */
  lookRotation(forward: ReadonlyVec3, up: ReadonlyVec3 = Vec3.UP): this {
    const fLen = Math.hypot(forward.x, forward.y, forward.z);
    if (fLen === 0) {
      return this.identity();
    }

    // Local +Z axis points opposite to forward (right-handed Y-up)
    const invF = 1 / fLen;
    const zx = -forward.x * invF;
    const zy = -forward.y * invF;
    const zz = -forward.z * invF;

    // Local +X axis = normalize(up x z)
    let xx = up.y * zz - up.z * zy;
    let xy = up.z * zx - up.x * zz;
    let xz = up.x * zy - up.y * zx;
    const xLen = Math.hypot(xx, xy, xz);
    if (xLen === 0) {
      return this.identity();
    }
    const invX = 1 / xLen;
    xx *= invX;
    xy *= invX;
    xz *= invX;

    // Local +Y axis = z x x
    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;

    return this.fromRotationMatrixElements(xx, xy, xz, yx, yy, yz, zx, zy, zz);
  }

  /** Rotates a 3D vector `v` by this unit quaternion into `out`. */
  transformVec3(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x;
    const vy = v.y;
    const vz = v.z;

    const qx = this.x;
    const qy = this.y;
    const qz = this.z;
    const qw = this.w;

    // t = 2 * cross(q.xyz, v)
    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    // out = v + qw * t + cross(q.xyz, t)
    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  /** Rotates a 3D vector `v` by the inverse (conjugate) of this unit quaternion into `out`. */
  inverseTransformVec3(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x;
    const vy = v.y;
    const vz = v.z;

    const qx = -this.x;
    const qy = -this.y;
    const qz = -this.z;
    const qw = this.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  /**
   * Integrates world-space angular velocity `omega` (rad/s) over time step `dt` into this
   * orientation quaternion using the exact exponential map (`this = exp(0.5 * dt * omega) * this`).
   */
  integrate(omega: ReadonlyVec3, dt: number): this {
    const hx = omega.x * dt * 0.5;
    const hy = omega.y * dt * 0.5;
    const hz = omega.z * dt * 0.5;
    const halfAngle = Math.hypot(hx, hy, hz);
    if (halfAngle === 0) {
      return this;
    }

    let sinc: number;
    let dw: number;
    if (halfAngle < 1e-4) {
      const ha2 = halfAngle * halfAngle;
      sinc = 1 - ha2 / 6;
      dw = 1 - ha2 * 0.5;
    } else {
      sinc = Math.sin(halfAngle) / halfAngle;
      dw = Math.cos(halfAngle);
    }
    const dx = hx * sinc;
    const dy = hy * sinc;
    const dz = hz * sinc;

    const bx = this.x;
    const by = this.y;
    const bz = this.z;
    const bw = this.w;

    this.x = dw * bx + dx * bw + dy * bz - dz * by;
    this.y = dw * by - dx * bz + dy * bw + dz * bx;
    this.z = dw * bz + dx * by - dy * bx + dz * bw;
    this.w = dw * bw - dx * bx - dy * by - dz * bz;
    return this.normalize();
  }

  /**
   * Integrates body-frame (local-space) angular velocity `omega` (rad/s) over time step `dt`
   * into this orientation quaternion using the exact exponential map (`this = this * exp(0.5 * dt * omega)`).
   */
  integrateLocal(omega: ReadonlyVec3, dt: number): this {
    const hx = omega.x * dt * 0.5;
    const hy = omega.y * dt * 0.5;
    const hz = omega.z * dt * 0.5;
    const halfAngle = Math.hypot(hx, hy, hz);
    if (halfAngle === 0) {
      return this;
    }

    let sinc: number;
    let dw: number;
    if (halfAngle < 1e-4) {
      const ha2 = halfAngle * halfAngle;
      sinc = 1 - ha2 / 6;
      dw = 1 - ha2 * 0.5;
    } else {
      sinc = Math.sin(halfAngle) / halfAngle;
      dw = Math.cos(halfAngle);
    }
    const dx = hx * sinc;
    const dy = hy * sinc;
    const dz = hz * sinc;

    const ax = this.x;
    const ay = this.y;
    const az = this.z;
    const aw = this.w;

    this.x = aw * dx + ax * dw + ay * dz - az * dy;
    this.y = aw * dy - ax * dz + ay * dw + az * dx;
    this.z = aw * dz + ax * dy - ay * dx + az * dw;
    this.w = aw * dw - ax * dx - ay * dy - az * dz;
    return this.normalize();
  }

  /**
   * Canonicalizes this quaternion to the `w >= 0` hemisphere (negating all components if `w < 0`),
   * representing the exact same 3D rotation.
   */
  canonicalize(): this {
    if (this.w < 0) {
      this.x = -this.x;
      this.y = -this.y;
      this.z = -this.z;
      this.w = -this.w;
    }
    return this;
  }

  /**
   * Decomposes this unit quaternion into `outSwing * outTwist` around `axis`, where `outTwist`
   * rotates around `axis` and `outSwing` rotates around an axis perpendicular to `axis`.
   * Zero-allocation (useful for ragdoll / joint angular limits).
   */
  swingTwist(axis: ReadonlyVec3, outSwing: QuatLike, outTwist: QuatLike): void {
    Quat.swingTwist(this, axis, outSwing, outTwist);
  }

  /** Linearly interpolates this quaternion component-wise toward `q` by factor `t` (unnormalized). */
  lerp(q: ReadonlyQuat, t: number): this {
    this.x += (q.x - this.x) * t;
    this.y += (q.y - this.y) * t;
    this.z += (q.z - this.z) * t;
    this.w += (q.w - this.w) * t;
    return this;
  }

  /**
   * Shortest-path normalized linear interpolation (nlerp) toward `q` by factor `t`.
   * Faster approximation of `slerp` that maintains unit length.
   */
  nlerp(q: ReadonlyQuat, t: number): this {
    let bx = q.x;
    let by = q.y;
    let bz = q.z;
    let bw = q.w;

    if (this.x * bx + this.y * by + this.z * bz + this.w * bw < 0) {
      bx = -bx;
      by = -by;
      bz = -bz;
      bw = -bw;
    }

    this.x += (bx - this.x) * t;
    this.y += (by - this.y) * t;
    this.z += (bz - this.z) * t;
    this.w += (bw - this.w) * t;
    return this.normalize();
  }

  /**
   * Shortest-path spherical linear interpolation (slerp) toward `q` by factor `t`.
   * Falls back to normalized linear interpolation when the angle is very small.
   */
  slerp(q: ReadonlyQuat, t: number): this {
    const ax = this.x;
    const ay = this.y;
    const az = this.z;
    const aw = this.w;

    let bx = q.x;
    let by = q.y;
    let bz = q.z;
    let bw = q.w;

    let cosHalfTheta = ax * bx + ay * by + az * bz + aw * bw;
    if (cosHalfTheta < 0) {
      cosHalfTheta = -cosHalfTheta;
      bx = -bx;
      by = -by;
      bz = -bz;
      bw = -bw;
    }

    if (cosHalfTheta >= 1 - 1e-6) {
      this.x = ax + (bx - ax) * t;
      this.y = ay + (by - ay) * t;
      this.z = az + (bz - az) * t;
      this.w = aw + (bw - aw) * t;
      return this.normalize();
    }

    const halfTheta = Math.acos(clamp(cosHalfTheta, -1, 1));
    const sinHalfTheta = Math.sqrt(Math.max(0, 1 - cosHalfTheta * cosHalfTheta));

    if (sinHalfTheta < 1e-6) {
      this.x = ax + (bx - ax) * t;
      this.y = ay + (by - ay) * t;
      this.z = az + (bz - az) * t;
      this.w = aw + (bw - aw) * t;
      return this.normalize();
    }

    const ratioA = Math.sin((1 - t) * halfTheta) / sinHalfTheta;
    const ratioB = Math.sin(t * halfTheta) / sinHalfTheta;

    this.x = ax * ratioA + bx * ratioB;
    this.y = ay * ratioA + by * ratioB;
    this.z = az * ratioA + bz * ratioB;
    this.w = aw * ratioA + bw * ratioB;
    return this;
  }

  /** Rotates this unit quaternion toward `target` by at most `maxRadians`. */
  rotateTowards(target: ReadonlyQuat, maxRadians: number): this {
    const angle = this.angleTo(target);
    if (angle === 0) {
      return this;
    }
    const t = Math.min(1, maxRadians / angle);
    return this.slerp(target, t);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this quaternion strictly equals `q` component-wise. */
  equals(q: ReadonlyQuat): boolean {
    return this.x === q.x && this.y === q.y && this.z === q.z && this.w === q.w;
  }

  /** Returns `true` if all components are within `epsilon` of `q`. */
  approxEquals(q: ReadonlyQuat, epsilon = Quat.EPSILON): boolean {
    return (
      Math.abs(this.x - q.x) <= epsilon &&
      Math.abs(this.y - q.y) <= epsilon &&
      Math.abs(this.z - q.z) <= epsilon &&
      Math.abs(this.w - q.w) <= epsilon
    );
  }

  /**
   * Returns `true` if this quaternion and `q` represent the same 3D rotation within `epsilon`,
   * accounting for double cover (`q` and `-q` represent the same rotation).
   */
  rotationEquals(q: ReadonlyQuat, epsilon = Quat.EPSILON): boolean {
    return (
      (Math.abs(this.x - q.x) <= epsilon &&
        Math.abs(this.y - q.y) <= epsilon &&
        Math.abs(this.z - q.z) <= epsilon &&
        Math.abs(this.w - q.w) <= epsilon) ||
      (Math.abs(this.x + q.x) <= epsilon &&
        Math.abs(this.y + q.y) <= epsilon &&
        Math.abs(this.z + q.z) <= epsilon &&
        Math.abs(this.w + q.w) <= epsilon)
    );
  }

  /** Returns `true` if all components are within `epsilon` of the identity quaternion `(0, 0, 0, 1)`. */
  isIdentity(epsilon = 0): boolean {
    return (
      Math.abs(this.x) <= epsilon &&
      Math.abs(this.y) <= epsilon &&
      Math.abs(this.z) <= epsilon &&
      Math.abs(this.w - 1) <= epsilon
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return (
      Number.isFinite(this.x) &&
      Number.isFinite(this.y) &&
      Number.isFinite(this.z) &&
      Number.isFinite(this.w)
    );
  }

  toString(): string {
    return `Quat(${this.x}, ${this.y}, ${this.z}, ${this.w})`;
  }

  //////// Private helpers

  private fromRotationMatrixElements(
    m00: number,
    m10: number,
    m20: number,
    m01: number,
    m11: number,
    m21: number,
    m02: number,
    m12: number,
    m22: number,
  ): this {
    const trace = m00 + m11 + m22;

    if (trace > 0) {
      const root = Math.sqrt(trace + 1);
      const s = 0.5 / root;
      this.w = 0.25 / s;
      this.x = (m21 - m12) * s;
      this.y = (m02 - m20) * s;
      this.z = (m10 - m01) * s;
    } else if (m00 > m11 && m00 > m22) {
      const radicand = 1 + m00 - m11 - m22;
      if (radicand <= 0) {
        return this.identity();
      }
      const s = 2 * Math.sqrt(radicand);
      const invS = 1 / s;
      this.w = (m21 - m12) * invS;
      this.x = 0.25 * s;
      this.y = (m01 + m10) * invS;
      this.z = (m02 + m20) * invS;
    } else if (m11 > m22) {
      const radicand = 1 + m11 - m00 - m22;
      if (radicand <= 0) {
        return this.identity();
      }
      const s = 2 * Math.sqrt(radicand);
      const invS = 1 / s;
      this.w = (m02 - m20) * invS;
      this.x = (m01 + m10) * invS;
      this.y = 0.25 * s;
      this.z = (m12 + m21) * invS;
    } else {
      const radicand = 1 + m22 - m00 - m11;
      if (radicand <= 0) {
        return this.identity();
      }
      const s = 2 * Math.sqrt(radicand);
      const invS = 1 / s;
      this.w = (m10 - m01) * invS;
      this.x = (m02 + m20) * invS;
      this.y = (m12 + m21) * invS;
      this.z = 0.25 * s;
    }

    return this.normalize();
  }

  //////// Static constructors & buffer helpers

  /** Copies `q` into `out`. */
  static from(q: ReadonlyQuat, out = new Quat()): Quat {
    return out.set(q.x, q.y, q.z, q.w);
  }

  /** Reads `(x, y, z, w)` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Quat()): Quat {
    return out.fromArray(array, offset);
  }

  /** Writes `(x, y, z, w)` of `q` into an interleaved array/TypedArray starting at `offset`, or returns a new `[x, y, z, w]` tuple. */
  static toArray(q: ReadonlyQuat): [number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(q: ReadonlyQuat, out: T, offset?: number): T;
  static toArray(
    q: ReadonlyQuat,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [q.x, q.y, q.z, q.w];
    }
    out[offset] = q.x;
    out[offset + 1] = q.y;
    out[offset + 2] = q.z;
    out[offset + 3] = q.w;
    return out;
  }

  /** Reads `(x, y, z, w)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    zs: ArrayLike<number>,
    ws: ArrayLike<number>,
    index: number,
    out = new Quat(),
  ): Quat {
    return out.fromSoA(xs, ys, zs, ws, index);
  }

  /** Copies `(x, y, z, w)` from a `Vec4` into `out`. */
  static fromVec4(v: ReadonlyVec4, out = new Quat()): Quat {
    return out.fromVec4(v);
  }

  /** Creates a right-handed rotation quaternion around the X axis by `radians` into `out`. */
  static fromRotationX(radians: number, out = new Quat()): Quat {
    return out.fromRotationX(radians);
  }

  /** Creates a right-handed rotation quaternion around the Y axis by `radians` into `out`. */
  static fromRotationY(radians: number, out = new Quat()): Quat {
    return out.fromRotationY(radians);
  }

  /** Creates a right-handed rotation quaternion around the Z axis by `radians` into `out`. */
  static fromRotationZ(radians: number, out = new Quat()): Quat {
    return out.fromRotationZ(radians);
  }

  /** Creates a right-handed rotation quaternion around `axis` by `radians` into `out`. */
  static fromAxisAngle(axis: ReadonlyVec3, radians: number, out = new Quat()): Quat {
    return out.fromAxisAngle(axis, radians);
  }

  /** Creates a quaternion from intrinsic Tait-Bryan Euler angles `(x, y, z)` in radians into `out`. */
  static fromEuler(
    x: number,
    y: number,
    z: number,
    order: EulerOrder = "XYZ",
    out = new Quat(),
  ): Quat {
    return out.fromEuler(x, y, z, order);
  }

  /** Creates a quaternion from Euler angles stored in `v` (radians) into `out`. */
  static fromEulerVec(v: ReadonlyVec3, order: EulerOrder = "XYZ", out = new Quat()): Quat {
    return out.fromEulerVec(v, order);
  }

  /** Creates a quaternion from a 3x3 pure rotation matrix `m` into `out`. */
  static fromMat3(m: ReadonlyMat3, out = new Quat()): Quat {
    return out.fromMat3(m);
  }

  /** Creates a quaternion from the rotation component of a 4x4 matrix `m` into `out`. */
  static fromMat4(m: ReadonlyMat4, out = new Quat()): Quat {
    return out.fromMat4(m);
  }

  /** Creates a shortest-arc rotation quaternion from unit vector `from` to unit vector `to` into `out`. */
  static fromUnitVectors(from: ReadonlyVec3, to: ReadonlyVec3, out = new Quat()): Quat {
    return out.fromUnitVectors(from, to);
  }

  /** Creates a right-handed Y-up look rotation quaternion into `out`. */
  static lookRotation(forward: ReadonlyVec3, up: ReadonlyVec3 = Vec3.UP, out = new Quat()): Quat {
    return out.lookRotation(forward, up);
  }

  // Static Non-Destructive Operations (Zero-Alloc with `out`)

  static mul(a: ReadonlyQuat, b: ReadonlyQuat, out = new Quat()): Quat {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const aw = a.w;

    const bx = b.x;
    const by = b.y;
    const bz = b.z;
    const bw = b.w;

    out.x = aw * bx + ax * bw + ay * bz - az * by;
    out.y = aw * by - ax * bz + ay * bw + az * bx;
    out.z = aw * bz + ax * by - ay * bx + az * bw;
    out.w = aw * bw - ax * bx - ay * by - az * bz;
    return out;
  }

  static rotateX(a: ReadonlyQuat, radians: number, out = new Quat()): Quat {
    const half = radians * 0.5;
    const s = Math.sin(half);
    const c = Math.cos(half);

    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const aw = a.w;

    out.x = ax * c + aw * s;
    out.y = ay * c + az * s;
    out.z = az * c - ay * s;
    out.w = aw * c - ax * s;
    return out;
  }

  static rotateY(a: ReadonlyQuat, radians: number, out = new Quat()): Quat {
    const half = radians * 0.5;
    const s = Math.sin(half);
    const c = Math.cos(half);

    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const aw = a.w;

    out.x = ax * c - az * s;
    out.y = ay * c + aw * s;
    out.z = az * c + ax * s;
    out.w = aw * c - ay * s;
    return out;
  }

  static rotateZ(a: ReadonlyQuat, radians: number, out = new Quat()): Quat {
    const half = radians * 0.5;
    const s = Math.sin(half);
    const c = Math.cos(half);

    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const aw = a.w;

    out.x = ax * c + ay * s;
    out.y = ay * c - ax * s;
    out.z = az * c + aw * s;
    out.w = aw * c - az * s;
    return out;
  }

  static conjugate(a: ReadonlyQuat, out = new Quat()): Quat {
    out.x = -a.x;
    out.y = -a.y;
    out.z = -a.z;
    out.w = a.w;
    return out;
  }

  static invert(a: ReadonlyQuat, out = new Quat()): Quat {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const aw = a.w;
    const lenSq = ax * ax + ay * ay + az * az + aw * aw;
    if (lenSq === 0) {
      return out.set(0, 0, 0, 0);
    }
    const invLenSq = 1 / lenSq;
    out.x = -ax * invLenSq;
    out.y = -ay * invLenSq;
    out.z = -az * invLenSq;
    out.w = aw * invLenSq;
    return out;
  }

  static negate(a: ReadonlyQuat, out = new Quat()): Quat {
    out.x = -a.x;
    out.y = -a.y;
    out.z = -a.z;
    out.w = -a.w;
    return out;
  }

  static normalize(a: ReadonlyQuat, out = new Quat()): Quat {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const aw = a.w;
    const lenSq = ax * ax + ay * ay + az * az + aw * aw;
    if (lenSq === 0) {
      return out.identity();
    }
    const invLen = 1 / Math.sqrt(lenSq);
    out.x = ax * invLen;
    out.y = ay * invLen;
    out.z = az * invLen;
    out.w = aw * invLen;
    return out;
  }

  static lerp(a: ReadonlyQuat, b: ReadonlyQuat, t: number, out = new Quat()): Quat {
    out.x = a.x + (b.x - a.x) * t;
    out.y = a.y + (b.y - a.y) * t;
    out.z = a.z + (b.z - a.z) * t;
    out.w = a.w + (b.w - a.w) * t;
    return out;
  }

  static nlerp(a: ReadonlyQuat, b: ReadonlyQuat, t: number, out = new Quat()): Quat {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const aw = a.w;

    let bx = b.x;
    let by = b.y;
    let bz = b.z;
    let bw = b.w;

    if (ax * bx + ay * by + az * bz + aw * bw < 0) {
      bx = -bx;
      by = -by;
      bz = -bz;
      bw = -bw;
    }

    out.x = ax + (bx - ax) * t;
    out.y = ay + (by - ay) * t;
    out.z = az + (bz - az) * t;
    out.w = aw + (bw - aw) * t;
    return out.normalize();
  }

  static slerp(a: ReadonlyQuat, b: ReadonlyQuat, t: number, out = new Quat()): Quat {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const aw = a.w;

    let bx = b.x;
    let by = b.y;
    let bz = b.z;
    let bw = b.w;

    let cosHalfTheta = ax * bx + ay * by + az * bz + aw * bw;
    if (cosHalfTheta < 0) {
      cosHalfTheta = -cosHalfTheta;
      bx = -bx;
      by = -by;
      bz = -bz;
      bw = -bw;
    }

    if (cosHalfTheta >= 1 - 1e-6) {
      out.x = ax + (bx - ax) * t;
      out.y = ay + (by - ay) * t;
      out.z = az + (bz - az) * t;
      out.w = aw + (bw - aw) * t;
      return out.normalize();
    }

    const halfTheta = Math.acos(clamp(cosHalfTheta, -1, 1));
    const sinHalfTheta = Math.sqrt(Math.max(0, 1 - cosHalfTheta * cosHalfTheta));

    if (sinHalfTheta < 1e-6) {
      out.x = ax + (bx - ax) * t;
      out.y = ay + (by - ay) * t;
      out.z = az + (bz - az) * t;
      out.w = aw + (bw - aw) * t;
      return out.normalize();
    }

    const ratioA = Math.sin((1 - t) * halfTheta) / sinHalfTheta;
    const ratioB = Math.sin(t * halfTheta) / sinHalfTheta;

    out.x = ax * ratioA + bx * ratioB;
    out.y = ay * ratioA + by * ratioB;
    out.z = az * ratioA + bz * ratioB;
    out.w = aw * ratioA + bw * ratioB;
    return out;
  }

  static rotateTowards(
    current: ReadonlyQuat,
    target: ReadonlyQuat,
    maxRadians: number,
    out = new Quat(),
  ): Quat {
    const angle = Quat.angleBetween(current, target);
    if (angle === 0) {
      return out.copy(current);
    }
    const t = Math.min(1, maxRadians / angle);
    return Quat.slerp(current, target, t, out);
  }

  static transformVec3(q: ReadonlyQuat, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x;
    const vy = v.y;
    const vz = v.z;

    const qx = q.x;
    const qy = q.y;
    const qz = q.z;
    const qw = q.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  static inverseTransformVec3(q: ReadonlyQuat, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x;
    const vy = v.y;
    const vz = v.z;

    const qx = -q.x;
    const qy = -q.y;
    const qz = -q.z;
    const qw = q.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  static integrate(q: ReadonlyQuat, omega: ReadonlyVec3, dt: number, out = new Quat()): Quat {
    return out.copy(q).integrate(omega, dt);
  }

  static integrateLocal(q: ReadonlyQuat, omega: ReadonlyVec3, dt: number, out = new Quat()): Quat {
    return out.copy(q).integrateLocal(omega, dt);
  }

  static canonicalize(q: ReadonlyQuat, out = new Quat()): Quat {
    return out.copy(q).canonicalize();
  }

  /**
   * Decomposes unit quaternion `q` into `outSwing * outTwist` around `axis`.
   */
  static swingTwist(
    q: ReadonlyQuat,
    axis: ReadonlyVec3,
    outSwing: QuatLike,
    outTwist: QuatLike,
  ): void {
    const qx = q.x;
    const qy = q.y;
    const qz = q.z;
    const qw = q.w;

    const axisLen = Math.hypot(axis.x, axis.y, axis.z);
    if (axisLen === 0) {
      outSwing.x = qx;
      outSwing.y = qy;
      outSwing.z = qz;
      outSwing.w = qw;
      outTwist.x = 0;
      outTwist.y = 0;
      outTwist.z = 0;
      outTwist.w = 1;
      return;
    }

    const invAxis = 1 / axisLen;
    const ax = axis.x * invAxis;
    const ay = axis.y * invAxis;
    const az = axis.z * invAxis;

    const proj = qx * ax + qy * ay + qz * az;
    const tx = ax * proj;
    const ty = ay * proj;
    const tz = az * proj;
    const tLen = Math.hypot(tx, ty, tz, qw);

    if (tLen <= 1e-12) {
      // 180-degree swing singularity: twist is identity, swing is q
      outTwist.x = 0;
      outTwist.y = 0;
      outTwist.z = 0;
      outTwist.w = 1;
      outSwing.x = qx;
      outSwing.y = qy;
      outSwing.z = qz;
      outSwing.w = qw;
      return;
    }

    const invT = 1 / tLen;
    const ntx = tx * invT;
    const nty = ty * invT;
    const ntz = tz * invT;
    const ntw = qw * invT;

    outTwist.x = ntx;
    outTwist.y = nty;
    outTwist.z = ntz;
    outTwist.w = ntw;

    // swing = q * conjugate(twist)
    const cx = -ntx;
    const cy = -nty;
    const cz = -ntz;
    const cw = ntw;
    outSwing.x = qw * cx + qx * cw + qy * cz - qz * cy;
    outSwing.y = qw * cy - qx * cz + qy * cw + qz * cx;
    outSwing.z = qw * cz + qx * cy - qy * cx + qz * cw;
    outSwing.w = qw * cw - qx * cx - qy * cy - qz * cz;
  }

  static toMat3(q: ReadonlyQuat, out = new Mat3()): Mat3 {
    const x = q.x;
    const y = q.y;
    const z = q.z;
    const w = q.w;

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

    return out.set(
      1 - (yy + zz),
      xy + wz,
      xz - wy,
      xy - wz,
      1 - (xx + zz),
      yz + wx,
      xz + wy,
      yz - wx,
      1 - (xx + yy),
    );
  }

  static toMat4(q: ReadonlyQuat, out = new Mat4()): Mat4 {
    const x = q.x;
    const y = q.y;
    const z = q.z;
    const w = q.w;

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

    return out.set(
      1 - (yy + zz),
      xy + wz,
      xz - wy,
      0,
      xy - wz,
      1 - (xx + zz),
      yz + wx,
      0,
      xz + wy,
      yz - wx,
      1 - (xx + yy),
      0,
      0,
      0,
      0,
      1,
    );
  }

  static toEuler(q: ReadonlyQuat, order: EulerOrder = "XYZ", out = new Vec3()): Vec3 {
    const x = q.x;
    const y = q.y;
    const z = q.z;
    const w = q.w;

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

    const m00 = 1 - (yy + zz);
    const m10 = xy + wz;
    const m20 = xz - wy;
    const m01 = xy - wz;
    const m11 = 1 - (xx + zz);
    const m21 = yz + wx;
    const m02 = xz + wy;
    const m12 = yz - wx;
    const m22 = 1 - (xx + yy);

    const gimbalLock = 0.999999;

    switch (order) {
      case "XYZ":
        out.y = Math.asin(clamp(m02, -1, 1));
        if (Math.abs(m02) < gimbalLock) {
          out.x = Math.atan2(-m12, m22);
          out.z = Math.atan2(-m01, m00);
        } else {
          out.x = Math.atan2(m21, m11);
          out.z = 0;
        }
        break;
      case "YXZ":
        out.x = Math.asin(-clamp(m12, -1, 1));
        if (Math.abs(m12) < gimbalLock) {
          out.y = Math.atan2(m02, m22);
          out.z = Math.atan2(m10, m11);
        } else {
          out.y = Math.atan2(-m20, m00);
          out.z = 0;
        }
        break;
      case "ZXY":
        out.x = Math.asin(clamp(m21, -1, 1));
        if (Math.abs(m21) < gimbalLock) {
          out.y = Math.atan2(-m20, m22);
          out.z = Math.atan2(-m01, m11);
        } else {
          out.y = 0;
          out.z = Math.atan2(m10, m00);
        }
        break;
      case "ZYX":
        out.y = Math.asin(-clamp(m20, -1, 1));
        if (Math.abs(m20) < gimbalLock) {
          out.x = Math.atan2(m21, m22);
          out.z = Math.atan2(m10, m00);
        } else {
          out.x = 0;
          out.z = Math.atan2(-m01, m11);
        }
        break;
      case "YZX":
        out.z = Math.asin(clamp(m10, -1, 1));
        if (Math.abs(m10) < gimbalLock) {
          out.x = Math.atan2(-m12, m11);
          out.y = Math.atan2(-m20, m00);
        } else {
          out.x = 0;
          out.y = Math.atan2(m02, m22);
        }
        break;
      case "XZY":
        out.z = Math.asin(-clamp(m01, -1, 1));
        if (Math.abs(m01) < gimbalLock) {
          out.x = Math.atan2(m21, m11);
          out.y = Math.atan2(m02, m00);
        } else {
          out.x = Math.atan2(-m12, m22);
          out.y = 0;
        }
        break;
    }

    return out;
  }

  static toVec4(q: ReadonlyQuat, out = new Vec4()): Vec4 {
    return out.set(q.x, q.y, q.z, q.w);
  }

  //////// Static scalar operations

  static dot(a: ReadonlyQuat, b: ReadonlyQuat): number {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  }

  static lengthSq(a: ReadonlyQuat): number {
    return a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w;
  }

  static length(a: ReadonlyQuat): number {
    return Math.hypot(a.x, a.y, a.z, a.w);
  }

  static angleBetween(a: ReadonlyQuat, b: ReadonlyQuat): number {
    return 2 * Math.acos(clamp(Math.abs(Quat.dot(a, b)), 0, 1));
  }

  static equals(a: ReadonlyQuat, b: ReadonlyQuat): boolean {
    return a.x === b.x && a.y === b.y && a.z === b.z && a.w === b.w;
  }

  static approxEquals(a: ReadonlyQuat, b: ReadonlyQuat, epsilon = Quat.EPSILON): boolean {
    return (
      Math.abs(a.x - b.x) <= epsilon &&
      Math.abs(a.y - b.y) <= epsilon &&
      Math.abs(a.z - b.z) <= epsilon &&
      Math.abs(a.w - b.w) <= epsilon
    );
  }

  static rotationEquals(a: ReadonlyQuat, b: ReadonlyQuat, epsilon = Quat.EPSILON): boolean {
    return (
      (Math.abs(a.x - b.x) <= epsilon &&
        Math.abs(a.y - b.y) <= epsilon &&
        Math.abs(a.z - b.z) <= epsilon &&
        Math.abs(a.w - b.w) <= epsilon) ||
      (Math.abs(a.x + b.x) <= epsilon &&
        Math.abs(a.y + b.y) <= epsilon &&
        Math.abs(a.z + b.z) <= epsilon &&
        Math.abs(a.w + b.w) <= epsilon)
    );
  }
}
