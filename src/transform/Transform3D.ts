import { setQuatFromBasis } from "../core/_internal.js";
import type { ReadonlyMat4 } from "../linear/Mat4.js";
import { Mat4 } from "../linear/Mat4.js";
import type { MutableArrayLike } from "../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../linear/Vec3.js";
import { Vec3 } from "../linear/Vec3.js";
import type { EulerOrder, QuatLike, ReadonlyQuat } from "../linear/Quat.js";
import { Quat } from "../linear/Quat.js";
import { EPSILON } from "../core/scalar.js";

/** A mutable 3D TRS transform-like object with `position`, `rotation`, and `scale`. */
export interface Transform3DLike {
  position: Vec3Like;
  rotation: QuatLike;
  scale: Vec3Like;
}

/** A read-only 3D TRS transform-like object with `position`, `rotation`, and `scale`. */
export interface ReadonlyTransform3D {
  readonly position: ReadonlyVec3;
  readonly rotation: ReadonlyQuat;
  readonly scale: ReadonlyVec3;
}

/**
 * 3D TRS (Translation, Rotation, Scale) transform (right-handed, Y-up).
 *
 * Represents the affine transformation `M = T(position) * R(rotation) * S(scale)`.
 */
export class Transform3D implements Transform3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 10;

  /** Frozen identity transform (`position = (0, 0, 0)`, `rotation = (0, 0, 0, 1)`, `scale = (1, 1, 1)`). */
  static readonly IDENTITY: ReadonlyTransform3D = /* @__PURE__ */ (() => {
    const t = new Transform3D();
    Object.freeze(t.position);
    Object.freeze(t.rotation);
    Object.freeze(t.scale);
    return Object.freeze(t);
  })();

  //////// Properties

  readonly position: Vec3;
  readonly rotation: Quat;
  readonly scale: Vec3;

  //////// Constructor

  /**
   * Creates a new 3D transform.
   * Defaults to the identity transform (`position = (0, 0, 0)`, `rotation = (0, 0, 0, 1)`, `scale = (1, 1, 1)`).
   */
  constructor(position?: ReadonlyVec3, rotation?: ReadonlyQuat, scale?: ReadonlyVec3) {
    this.position = position ? new Vec3(position.x, position.y, position.z) : new Vec3(0, 0, 0);
    this.rotation = rotation
      ? new Quat(rotation.x, rotation.y, rotation.z, rotation.w)
      : new Quat(0, 0, 0, 1);
    this.scale = scale ? new Vec3(scale.x, scale.y, scale.z) : new Vec3(1, 1, 1);
  }

  //////// Public methods

  /** Sets `position`, `rotation`, and `scale`. */
  set(position: ReadonlyVec3, rotation: ReadonlyQuat, scale: ReadonlyVec3): this {
    this.position.set(position.x, position.y, position.z);
    this.rotation.set(rotation.x, rotation.y, rotation.z, rotation.w);
    this.scale.set(scale.x, scale.y, scale.z);
    return this;
  }

  /** Sets the position components. */
  setPosition(x: number, y: number, z: number): this {
    this.position.set(x, y, z);
    return this;
  }

  /** Copies position from `v`. */
  setPositionVec(v: ReadonlyVec3): this {
    this.position.copy(v);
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

  /** Sets the scale components. */
  setScale(x: number, y: number, z: number): this {
    this.scale.set(x, y, z);
    return this;
  }

  /** Sets uniform scale `(s, s, s)`. */
  setScaleScalar(s: number): this {
    this.scale.set(s, s, s);
    return this;
  }

  /** Copies scale from `v`. */
  setScaleVec(v: ReadonlyVec3): this {
    this.scale.copy(v);
    return this;
  }

  /** Resets this transform to the identity transform. */
  identity(): this {
    this.position.set(0, 0, 0);
    this.rotation.identity();
    this.scale.set(1, 1, 1);
    return this;
  }

  /** Copies `position`, `rotation`, and `scale` from `t`. */
  copy(t: ReadonlyTransform3D): this {
    this.position.set(t.position.x, t.position.y, t.position.z);
    this.rotation.set(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w);
    this.scale.set(t.scale.x, t.scale.y, t.scale.z);
    return this;
  }

  /** Returns a new `Transform3D` with the same values. */
  clone(): Transform3D {
    return new Transform3D(this.position, this.rotation, this.scale);
  }

  /** Reads `[px, py, pz, qx, qy, qz, qw, sx, sy, sz]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.position.set(array[offset], array[offset + 1], array[offset + 2]);
    this.rotation.set(array[offset + 3], array[offset + 4], array[offset + 5], array[offset + 6]);
    this.scale.set(array[offset + 7], array[offset + 8], array[offset + 9]);
    return this;
  }

  /** Writes `[px, py, pz, qx, qy, qz, qw, sx, sy, sz]` into an interleaved array/TypedArray starting at `offset`, or returns a new 10-element tuple. */
  toArray(): [number, number, number, number, number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.position.x,
        this.position.y,
        this.position.z,
        this.rotation.x,
        this.rotation.y,
        this.rotation.z,
        this.rotation.w,
        this.scale.x,
        this.scale.y,
        this.scale.z,
      ];
    }
    out[offset] = this.position.x;
    out[offset + 1] = this.position.y;
    out[offset + 2] = this.position.z;
    out[offset + 3] = this.rotation.x;
    out[offset + 4] = this.rotation.y;
    out[offset + 5] = this.rotation.z;
    out[offset + 6] = this.rotation.w;
    out[offset + 7] = this.scale.x;
    out[offset + 8] = this.scale.y;
    out[offset + 9] = this.scale.z;
    return out;
  }

  /** Reads `(position, rotation, scale)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    pxs: ArrayLike<number>,
    pys: ArrayLike<number>,
    pzs: ArrayLike<number>,
    qxs: ArrayLike<number>,
    qys: ArrayLike<number>,
    qzs: ArrayLike<number>,
    qws: ArrayLike<number>,
    sxs: ArrayLike<number>,
    sys: ArrayLike<number>,
    szs: ArrayLike<number>,
    index: number,
  ): this {
    this.position.set(pxs[index], pys[index], pzs[index]);
    this.rotation.set(qxs[index], qys[index], qzs[index], qws[index]);
    this.scale.set(sxs[index], sys[index], szs[index]);
    return this;
  }

  /** Writes `(position, rotation, scale)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    pxs: MutableArrayLike<number>,
    pys: MutableArrayLike<number>,
    pzs: MutableArrayLike<number>,
    qxs: MutableArrayLike<number>,
    qys: MutableArrayLike<number>,
    qzs: MutableArrayLike<number>,
    qws: MutableArrayLike<number>,
    sxs: MutableArrayLike<number>,
    sys: MutableArrayLike<number>,
    szs: MutableArrayLike<number>,
    index: number,
  ): this {
    pxs[index] = this.position.x;
    pys[index] = this.position.y;
    pzs[index] = this.position.z;
    qxs[index] = this.rotation.x;
    qys[index] = this.rotation.y;
    qzs[index] = this.rotation.z;
    qws[index] = this.rotation.w;
    sxs[index] = this.scale.x;
    sys[index] = this.scale.y;
    szs[index] = this.scale.z;
    return this;
  }

  //////// Transform operations (in-place)

  /** Translates `position` by `v` in world space (`position += v`). */
  translate(v: ReadonlyVec3): this {
    this.position.x += v.x;
    this.position.y += v.y;
    this.position.z += v.z;
    return this;
  }

  /** Translates `position` by `v` rotated by this transform's `rotation` (ignoring `scale`). */
  translateLocal(v: ReadonlyVec3): this {
    const vx = v.x;
    const vy = v.y;
    const vz = v.z;

    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    this.position.x += vx + qw * tx + (qy * tz - qz * ty);
    this.position.y += vy + qw * ty + (qz * tx - qx * tz);
    this.position.z += vz + qw * tz + (qx * ty - qy * tx);
    return this;
  }

  /** Post-multiplies `rotation` by `q` (`rotation = rotation * q`, local-space rotation). */
  rotate(q: ReadonlyQuat): this {
    this.rotation.mul(q);
    return this;
  }

  /** Pre-multiplies `rotation` by `q` (`rotation = q * rotation`, world-space rotation). */
  rotateWorld(q: ReadonlyQuat): this {
    this.rotation.premul(q);
    return this;
  }

  /** Post-multiplies `rotation` by a right-handed rotation around the local X axis of `radians`. */
  rotateX(radians: number): this {
    this.rotation.rotateX(radians);
    return this;
  }

  /** Post-multiplies `rotation` by a right-handed rotation around the local Y axis of `radians`. */
  rotateY(radians: number): this {
    this.rotation.rotateY(radians);
    return this;
  }

  /** Post-multiplies `rotation` by a right-handed rotation around the local Z axis of `radians`. */
  rotateZ(radians: number): this {
    this.rotation.rotateZ(radians);
    return this;
  }

  /** Post-multiplies `rotation` by a right-handed rotation of `radians` around `axis`. */
  rotateAxisAngle(axis: ReadonlyVec3, radians: number): this {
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
    return this;
  }

  /** Multiplies `scale` component-wise by `v`. */
  scaleBy(v: ReadonlyVec3): this {
    this.scale.x *= v.x;
    this.scale.y *= v.y;
    this.scale.z *= v.z;
    return this;
  }

  /** Multiplies `scale` uniformly by `s`. */
  scaleByScalar(s: number): this {
    this.scale.x *= s;
    this.scale.y *= s;
    this.scale.z *= s;
    return this;
  }

  /**
   * Orients this transform so its local forward (`Vec3.FORWARD = (0, 0, -1)`) points toward `target`
   * and its local up aligns with `up`.
   * Leaves `rotation` unchanged if `target` coincides with `position`.
   */
  lookAt(target: ReadonlyVec3, up: ReadonlyVec3 = Vec3.UP): this {
    const dx = target.x - this.position.x;
    const dy = target.y - this.position.y;
    const dz = target.z - this.position.z;
    const fLen = Math.hypot(dx, dy, dz);
    if (fLen === 0) {
      return this;
    }
    const invF = 1 / fLen;
    const zx = -dx * invF;
    const zy = -dy * invF;
    const zz = -dz * invF;

    let xx = up.y * zz - up.z * zy;
    let xy = up.z * zx - up.x * zz;
    let xz = up.x * zy - up.y * zx;
    const xLen = Math.hypot(xx, xy, xz);
    if (xLen === 0) {
      this.rotation.identity();
      return this;
    }
    const invX = 1 / xLen;
    xx *= invX;
    xy *= invX;
    xz *= invX;

    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;
    setQuatFromBasis(this.rotation, xx, xy, xz, yx, yy, yz, zx, zy, zz);
    return this;
  }

  /**
   * Post-multiplies this transform by `child` (`this = this * child`, parent * child).
   *
   * Note: Standard TRS composition assumes uniform parent scale when the child is rotated,
   * as TRS transforms cannot represent shear.
   */
  mul(child: ReadonlyTransform3D): this {
    const px = this.position.x;
    const py = this.position.y;
    const pz = this.position.z;
    const psx = this.scale.x;
    const psy = this.scale.y;
    const psz = this.scale.z;

    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;

    const vx = child.position.x * psx;
    const vy = child.position.y * psy;
    const vz = child.position.z * psz;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    this.position.x = px + vx + qw * tx + (qy * tz - qz * ty);
    this.position.y = py + vy + qw * ty + (qz * tx - qx * tz);
    this.position.z = pz + vz + qw * tz + (qx * ty - qy * tx);

    const bx = child.rotation.x;
    const by = child.rotation.y;
    const bz = child.rotation.z;
    const bw = child.rotation.w;

    this.rotation.x = qw * bx + qx * bw + qy * bz - qz * by;
    this.rotation.y = qw * by - qx * bz + qy * bw + qz * bx;
    this.rotation.z = qw * bz + qx * by - qy * bx + qz * bw;
    this.rotation.w = qw * bw - qx * bx - qy * by - qz * bz;

    this.scale.x = psx * child.scale.x;
    this.scale.y = psy * child.scale.y;
    this.scale.z = psz * child.scale.z;
    return this;
  }

  /**
   * Pre-multiplies this transform by `parent` (`this = parent * this`).
   *
   * Note: Standard TRS composition assumes uniform parent scale when the child is rotated,
   * as TRS transforms cannot represent shear.
   */
  premul(parent: ReadonlyTransform3D): this {
    const px = parent.position.x;
    const py = parent.position.y;
    const pz = parent.position.z;
    const psx = parent.scale.x;
    const psy = parent.scale.y;
    const psz = parent.scale.z;

    const qx = parent.rotation.x;
    const qy = parent.rotation.y;
    const qz = parent.rotation.z;
    const qw = parent.rotation.w;

    const vx = this.position.x * psx;
    const vy = this.position.y * psy;
    const vz = this.position.z * psz;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    this.position.x = px + vx + qw * tx + (qy * tz - qz * ty);
    this.position.y = py + vy + qw * ty + (qz * tx - qx * tz);
    this.position.z = pz + vz + qw * tz + (qx * ty - qy * tx);

    const bx = this.rotation.x;
    const by = this.rotation.y;
    const bz = this.rotation.z;
    const bw = this.rotation.w;

    this.rotation.x = qw * bx + qx * bw + qy * bz - qz * by;
    this.rotation.y = qw * by - qx * bz + qy * bw + qz * bx;
    this.rotation.z = qw * bz + qx * by - qy * bx + qz * bw;
    this.rotation.w = qw * bw - qx * bx - qy * by - qz * bz;

    this.scale.x = psx * this.scale.x;
    this.scale.y = psy * this.scale.y;
    this.scale.z = psz * this.scale.z;
    return this;
  }

  /**
   * Inverts this TRS transform in-place.
   *
   * Safe for zero scale components (inverted to `0`). Exact for uniform scale;
   * for non-uniform scale with rotation, use `inverseTransformPoint`/`inverseTransformVector`
   * or invert via `toMat4()`.
   */
  invert(): this {
    const invSx = this.scale.x !== 0 ? 1 / this.scale.x : 0;
    const invSy = this.scale.y !== 0 ? 1 / this.scale.y : 0;
    const invSz = this.scale.z !== 0 ? 1 / this.scale.z : 0;

    this.rotation.normalize().conjugate();

    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;

    const px = this.position.x;
    const py = this.position.y;
    const pz = this.position.z;

    const tx = 2 * (qy * pz - qz * py);
    const ty = 2 * (qz * px - qx * pz);
    const tz = 2 * (qx * py - qy * px);

    const rx = px + qw * tx + (qy * tz - qz * ty);
    const ry = py + qw * ty + (qz * tx - qx * tz);
    const rz = pz + qw * tz + (qx * ty - qy * tx);

    this.position.x = -rx * invSx;
    this.position.y = -ry * invSy;
    this.position.z = -rz * invSz;
    this.scale.x = invSx;
    this.scale.y = invSy;
    this.scale.z = invSz;
    return this;
  }

  /**
   * Interpolates this transform toward `t` by factor `alpha`.
   * Uses linear interpolation for `position` and `scale`, and shortest-path `slerp` for `rotation`.
   */
  lerp(t: ReadonlyTransform3D, alpha: number): this {
    this.position.lerp(t.position, alpha);
    this.rotation.slerp(t.rotation, alpha);
    this.scale.lerp(t.scale, alpha);
    return this;
  }

  /**
   * Interpolates this transform toward `t` by factor `alpha`.
   * Uses linear interpolation for `position` and `scale`, and faster shortest-path `nlerp` for `rotation`.
   */
  nlerp(t: ReadonlyTransform3D, alpha: number): this {
    this.position.lerp(t.position, alpha);
    this.rotation.nlerp(t.rotation, alpha);
    this.scale.lerp(t.scale, alpha);
    return this;
  }

  //////// Matrix conversions

  /**
   * Decomposes a 4x4 affine `Mat4` into `position`, `rotation`, and `scale`.
   *
   * Ignores shear. Reflections (`det < 0`) are encoded as a negative `scale.x`,
   * matching `Quat.fromMat4`.
   */
  fromMat4(m: ReadonlyMat4): this {
    this.position.set(m.m03, m.m13, m.m23);

    let sx = Math.hypot(m.m00, m.m10, m.m20);
    const sy = Math.hypot(m.m01, m.m11, m.m21);
    const sz = Math.hypot(m.m02, m.m12, m.m22);

    const det =
      m.m00 * (m.m11 * m.m22 - m.m12 * m.m21) -
      m.m01 * (m.m10 * m.m22 - m.m12 * m.m20) +
      m.m02 * (m.m10 * m.m21 - m.m11 * m.m20);

    if (det < 0) {
      sx = -sx;
    }

    this.scale.set(sx, sy, sz);

    if (
      sx === 0 ||
      sy === 0 ||
      sz === 0 ||
      !Number.isFinite(sx) ||
      !Number.isFinite(sy) ||
      !Number.isFinite(sz)
    ) {
      this.rotation.set(0, 0, 0, 1);
      return this;
    }

    const invSx = 1 / sx;
    const invSy = 1 / sy;
    const invSz = 1 / sz;
    setQuatFromBasis(
      this.rotation,
      m.m00 * invSx,
      m.m10 * invSx,
      m.m20 * invSx,
      m.m01 * invSy,
      m.m11 * invSy,
      m.m21 * invSy,
      m.m02 * invSz,
      m.m12 * invSz,
      m.m22 * invSz,
    );
    return this;
  }

  /** Converts this transform to a 4x4 column-major matrix (`T * R * S`) into `out`. */
  toMat4(out = new Mat4()): Mat4 {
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

    const sx = this.scale.x;
    const sy = this.scale.y;
    const sz = this.scale.z;

    return out.set(
      (1 - (yy + zz)) * sx,
      (xy + wz) * sx,
      (xz - wy) * sx,
      0,
      (xy - wz) * sy,
      (1 - (xx + zz)) * sy,
      (yz + wx) * sy,
      0,
      (xz + wy) * sz,
      (yz - wx) * sz,
      (1 - (xx + yy)) * sz,
      0,
      this.position.x,
      this.position.y,
      this.position.z,
      1,
    );
  }

  //////// Point, vector & direction transforms

  /** Transforms a 3D point `v` from local space to world space (`R * (S * v) + position`). */
  transformPoint(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x * this.scale.x;
    const vy = v.y * this.scale.y;
    const vz = v.z * this.scale.z;

    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    out.x = vx + qw * tx + (qy * tz - qz * ty) + this.position.x;
    out.y = vy + qw * ty + (qz * tx - qx * tz) + this.position.y;
    out.z = vz + qw * tz + (qx * ty - qy * tx) + this.position.z;
    return out;
  }

  /** Transforms a 3D vector `v` by scale and rotation, ignoring translation (`R * (S * v)`). */
  transformVector(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x * this.scale.x;
    const vy = v.y * this.scale.y;
    const vz = v.z * this.scale.z;

    const qx = this.rotation.x;
    const qy = this.rotation.y;
    const qz = this.rotation.z;
    const qw = this.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  /** Transforms a 3D direction `v` by rotation only, ignoring scale and translation (`R * v`). */
  transformDirection(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    return this.rotation.transformVec3(v, out);
  }

  /**
   * Transforms a 3D point `v` from world space to local space (`S^-1 * R^-1 * (v - position)`).
   * Exact even for non-uniform scale. Safe for zero scale components (mapped to `0`).
   */
  inverseTransformPoint(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dx = v.x - this.position.x;
    const dy = v.y - this.position.y;
    const dz = v.z - this.position.z;

    // Rotate by conjugate of unit rotation quaternion
    const qx = -this.rotation.x;
    const qy = -this.rotation.y;
    const qz = -this.rotation.z;
    const qw = this.rotation.w;

    const tx = 2 * (qy * dz - qz * dy);
    const ty = 2 * (qz * dx - qx * dz);
    const tz = 2 * (qx * dy - qy * dx);

    const rx = dx + qw * tx + (qy * tz - qz * ty);
    const ry = dy + qw * ty + (qz * tx - qx * tz);
    const rz = dz + qw * tz + (qx * ty - qy * tx);

    out.x = this.scale.x !== 0 ? rx / this.scale.x : 0;
    out.y = this.scale.y !== 0 ? ry / this.scale.y : 0;
    out.z = this.scale.z !== 0 ? rz / this.scale.z : 0;
    return out;
  }

  /**
   * Transforms a 3D vector `v` by the inverse of scale and rotation (`S^-1 * R^-1 * v`).
   * Exact even for non-uniform scale. Safe for zero scale components (mapped to `0`).
   */
  inverseTransformVector(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x;
    const vy = v.y;
    const vz = v.z;

    const qx = -this.rotation.x;
    const qy = -this.rotation.y;
    const qz = -this.rotation.z;
    const qw = this.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    const rx = vx + qw * tx + (qy * tz - qz * ty);
    const ry = vy + qw * ty + (qz * tx - qx * tz);
    const rz = vz + qw * tz + (qx * ty - qy * tx);

    out.x = this.scale.x !== 0 ? rx / this.scale.x : 0;
    out.y = this.scale.y !== 0 ? ry / this.scale.y : 0;
    out.z = this.scale.z !== 0 ? rz / this.scale.z : 0;
    return out;
  }

  /** Transforms a 3D direction `v` by the inverse rotation (`R^-1 * v`). */
  inverseTransformDirection(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x;
    const vy = v.y;
    const vz = v.z;

    const qx = -this.rotation.x;
    const qy = -this.rotation.y;
    const qz = -this.rotation.z;
    const qw = this.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  //////// Local basis vectors

  /** Returns the unit local `+X` (right) axis into `out`. */
  right(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y));
  }

  /** Returns the unit local `-X` (left) axis into `out`. */
  left(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(-(1 - 2 * (y * y + z * z)), -2 * (x * y + w * z), -2 * (x * z - w * y));
  }

  /** Returns the unit local `+Y` (up, Y-up) axis into `out`. */
  up(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x));
  }

  /** Returns the unit local `-Y` (down, Y-up) axis into `out`. */
  down(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(-2 * (x * y - w * z), -(1 - 2 * (x * x + z * z)), -2 * (y * z + w * x));
  }

  /** Returns the unit local `-Z` (forward, right-handed Y-up) axis into `out`. */
  forward(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(-2 * (x * z + w * y), -2 * (y * z - w * x), -(1 - 2 * (x * x + y * y)));
  }

  /** Returns the unit local `+Z` (back, right-handed Y-up) axis into `out`. */
  back(out = new Vec3()): Vec3 {
    const x = this.rotation.x;
    const y = this.rotation.y;
    const z = this.rotation.z;
    const w = this.rotation.w;
    return out.set(2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y));
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this transform strictly equals `t`. */
  equals(t: ReadonlyTransform3D): boolean {
    return (
      this.position.x === t.position.x &&
      this.position.y === t.position.y &&
      this.position.z === t.position.z &&
      this.rotation.x === t.rotation.x &&
      this.rotation.y === t.rotation.y &&
      this.rotation.z === t.rotation.z &&
      this.rotation.w === t.rotation.w &&
      this.scale.x === t.scale.x &&
      this.scale.y === t.scale.y &&
      this.scale.z === t.scale.z
    );
  }

  /**
   * Returns `true` if `position`, `rotation` (accounting for quaternion `q === -q` double-cover),
   * and `scale` are within `epsilon` of `t`.
   */
  approxEquals(t: ReadonlyTransform3D, epsilon = Transform3D.EPSILON): boolean {
    return (
      Math.abs(this.position.x - t.position.x) <= epsilon &&
      Math.abs(this.position.y - t.position.y) <= epsilon &&
      Math.abs(this.position.z - t.position.z) <= epsilon &&
      Quat.rotationEquals(this.rotation, t.rotation, epsilon) &&
      Math.abs(this.scale.x - t.scale.x) <= epsilon &&
      Math.abs(this.scale.y - t.scale.y) <= epsilon &&
      Math.abs(this.scale.z - t.scale.z) <= epsilon
    );
  }

  /** Returns `true` if this transform is within `epsilon` of the identity transform. */
  isIdentity(epsilon = 0): boolean {
    return (
      Math.abs(this.position.x) <= epsilon &&
      Math.abs(this.position.y) <= epsilon &&
      Math.abs(this.position.z) <= epsilon &&
      Quat.rotationEquals(this.rotation, Quat.IDENTITY, epsilon) &&
      Math.abs(this.scale.x - 1) <= epsilon &&
      Math.abs(this.scale.y - 1) <= epsilon &&
      Math.abs(this.scale.z - 1) <= epsilon
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return this.position.isFinite() && this.rotation.isFinite() && this.scale.isFinite();
  }

  toString(): string {
    return `Transform3D(position=(${this.position.x}, ${this.position.y}, ${this.position.z}), rotation=(${this.rotation.x}, ${this.rotation.y}, ${this.rotation.z}, ${this.rotation.w}), scale=(${this.scale.x}, ${this.scale.y}, ${this.scale.z}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `t` into `out`. */
  static from(t: ReadonlyTransform3D, out = new Transform3D()): Transform3D {
    return out.copy(t);
  }

  /** Creates a translation-only transform `(x, y, z)` into `out`. */
  static fromPosition(x: number, y: number, z: number, out = new Transform3D()): Transform3D {
    return out.identity().setPosition(x, y, z);
  }

  /** Creates a translation-only transform from vector `v` into `out`. */
  static fromPositionVec(v: ReadonlyVec3, out = new Transform3D()): Transform3D {
    return out.identity().setPositionVec(v);
  }

  /** Creates a rotation-only transform from quaternion `q` into `out`. */
  static fromRotation(q: ReadonlyQuat, out = new Transform3D()): Transform3D {
    return out.identity().setRotationQuat(q);
  }

  /** Creates a rotation-only transform from Euler angles `(x, y, z)` in radians into `out`. */
  static fromEuler(
    x: number,
    y: number,
    z: number,
    order: EulerOrder = "XYZ",
    out = new Transform3D(),
  ): Transform3D {
    return out.identity().setRotationEuler(x, y, z, order);
  }

  /** Creates a rotation-only transform around `axis` by `radians` into `out`. */
  static fromAxisAngle(axis: ReadonlyVec3, radians: number, out = new Transform3D()): Transform3D {
    return out.identity().setRotationAxisAngle(axis, radians);
  }

  /** Creates a scale-only transform `(x, y, z)` into `out`. */
  static fromScale(x: number, y: number, z: number, out = new Transform3D()): Transform3D {
    return out.identity().setScale(x, y, z);
  }

  /** Creates a scale-only transform from vector `v` into `out`. */
  static fromScaleVec(v: ReadonlyVec3, out = new Transform3D()): Transform3D {
    return out.identity().setScaleVec(v);
  }

  /** Decomposes a 4x4 affine `Mat4` into `out`. */
  static fromMat4(m: ReadonlyMat4, out = new Transform3D()): Transform3D {
    return out.fromMat4(m);
  }

  /** Reads `[px, py, pz, qx, qy, qz, qw, sx, sy, sz]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Transform3D()): Transform3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[px, py, pz, qx, qy, qz, qw, sx, sy, sz]` of `t` into an interleaved array/TypedArray starting at `offset`, or returns a new 10-element tuple. */
  static toArray(
    t: ReadonlyTransform3D,
  ): [number, number, number, number, number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    t: ReadonlyTransform3D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    t: ReadonlyTransform3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        t.position.x,
        t.position.y,
        t.position.z,
        t.rotation.x,
        t.rotation.y,
        t.rotation.z,
        t.rotation.w,
        t.scale.x,
        t.scale.y,
        t.scale.z,
      ];
    }
    out[offset] = t.position.x;
    out[offset + 1] = t.position.y;
    out[offset + 2] = t.position.z;
    out[offset + 3] = t.rotation.x;
    out[offset + 4] = t.rotation.y;
    out[offset + 5] = t.rotation.z;
    out[offset + 6] = t.rotation.w;
    out[offset + 7] = t.scale.x;
    out[offset + 8] = t.scale.y;
    out[offset + 9] = t.scale.z;
    return out;
  }

  /** Reads `(position, rotation, scale)` from SoA buffers at `index` into `out`. */
  static fromSoA(
    pxs: ArrayLike<number>,
    pys: ArrayLike<number>,
    pzs: ArrayLike<number>,
    qxs: ArrayLike<number>,
    qys: ArrayLike<number>,
    qzs: ArrayLike<number>,
    qws: ArrayLike<number>,
    sxs: ArrayLike<number>,
    sys: ArrayLike<number>,
    szs: ArrayLike<number>,
    index: number,
    out = new Transform3D(),
  ): Transform3D {
    return out.fromSoA(pxs, pys, pzs, qxs, qys, qzs, qws, sxs, sys, szs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Composes `out = a * b` (parent * child). */
  static mul(a: ReadonlyTransform3D, b: ReadonlyTransform3D, out = new Transform3D()): Transform3D {
    const px = a.position.x;
    const py = a.position.y;
    const pz = a.position.z;
    const psx = a.scale.x;
    const psy = a.scale.y;
    const psz = a.scale.z;

    const qx = a.rotation.x;
    const qy = a.rotation.y;
    const qz = a.rotation.z;
    const qw = a.rotation.w;

    const vx = b.position.x * psx;
    const vy = b.position.y * psy;
    const vz = b.position.z * psz;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    const bx = b.rotation.x;
    const by = b.rotation.y;
    const bz = b.rotation.z;
    const bw = b.rotation.w;

    const bsx = b.scale.x;
    const bsy = b.scale.y;
    const bsz = b.scale.z;

    out.position.x = px + vx + qw * tx + (qy * tz - qz * ty);
    out.position.y = py + vy + qw * ty + (qz * tx - qx * tz);
    out.position.z = pz + vz + qw * tz + (qx * ty - qy * tx);

    out.rotation.x = qw * bx + qx * bw + qy * bz - qz * by;
    out.rotation.y = qw * by - qx * bz + qy * bw + qz * bx;
    out.rotation.z = qw * bz + qx * by - qy * bx + qz * bw;
    out.rotation.w = qw * bw - qx * bx - qy * by - qz * bz;

    out.scale.x = psx * bsx;
    out.scale.y = psy * bsy;
    out.scale.z = psz * bsz;
    return out;
  }

  /** Writes the inverse of `t` into `out`. */
  static invert(t: ReadonlyTransform3D, out = new Transform3D()): Transform3D {
    return out.copy(t).invert();
  }

  /** Interpolates between `a` and `b` by `alpha` (slerp for rotation) into `out`. */
  static lerp(
    a: ReadonlyTransform3D,
    b: ReadonlyTransform3D,
    alpha: number,
    out = new Transform3D(),
  ): Transform3D {
    const ax = a.position.x;
    const ay = a.position.y;
    const az = a.position.z;
    const bx = b.position.x;
    const by = b.position.y;
    const bz = b.position.z;
    const aSx = a.scale.x;
    const aSy = a.scale.y;
    const aSz = a.scale.z;
    const bSx = b.scale.x;
    const bSy = b.scale.y;
    const bSz = b.scale.z;

    out.position.x = ax + (bx - ax) * alpha;
    out.position.y = ay + (by - ay) * alpha;
    out.position.z = az + (bz - az) * alpha;
    Quat.slerp(a.rotation, b.rotation, alpha, out.rotation);
    out.scale.x = aSx + (bSx - aSx) * alpha;
    out.scale.y = aSy + (bSy - aSy) * alpha;
    out.scale.z = aSz + (bSz - aSz) * alpha;
    return out;
  }

  /** Interpolates between `a` and `b` by `alpha` (nlerp for rotation) into `out`. */
  static nlerp(
    a: ReadonlyTransform3D,
    b: ReadonlyTransform3D,
    alpha: number,
    out = new Transform3D(),
  ): Transform3D {
    const ax = a.position.x;
    const ay = a.position.y;
    const az = a.position.z;
    const bx = b.position.x;
    const by = b.position.y;
    const bz = b.position.z;
    const aSx = a.scale.x;
    const aSy = a.scale.y;
    const aSz = a.scale.z;
    const bSx = b.scale.x;
    const bSy = b.scale.y;
    const bSz = b.scale.z;

    out.position.x = ax + (bx - ax) * alpha;
    out.position.y = ay + (by - ay) * alpha;
    out.position.z = az + (bz - az) * alpha;
    Quat.nlerp(a.rotation, b.rotation, alpha, out.rotation);
    out.scale.x = aSx + (bSx - aSx) * alpha;
    out.scale.y = aSy + (bSy - aSy) * alpha;
    out.scale.z = aSz + (bSz - aSz) * alpha;
    return out;
  }

  /** Transforms a 3D point `v` by `t` into `out`. */
  static transformPoint(t: ReadonlyTransform3D, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x * t.scale.x;
    const vy = v.y * t.scale.y;
    const vz = v.z * t.scale.z;

    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    out.x = vx + qw * tx + (qy * tz - qz * ty) + t.position.x;
    out.y = vy + qw * ty + (qz * tx - qx * tz) + t.position.y;
    out.z = vz + qw * tz + (qx * ty - qy * tx) + t.position.z;
    return out;
  }

  /** Transforms a 3D vector `v` by `t`'s scale and rotation into `out`. */
  static transformVector(t: ReadonlyTransform3D, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x * t.scale.x;
    const vy = v.y * t.scale.y;
    const vz = v.z * t.scale.z;

    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  /** Transforms a 3D direction `v` by `t`'s rotation into `out`. */
  static transformDirection(t: ReadonlyTransform3D, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Quat.transformVec3(t.rotation, v, out);
  }

  /** Inverse-transforms a 3D point `v` by `t` into `out`. */
  static inverseTransformPoint(t: ReadonlyTransform3D, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dx = v.x - t.position.x;
    const dy = v.y - t.position.y;
    const dz = v.z - t.position.z;

    const qx = -t.rotation.x;
    const qy = -t.rotation.y;
    const qz = -t.rotation.z;
    const qw = t.rotation.w;

    const tx = 2 * (qy * dz - qz * dy);
    const ty = 2 * (qz * dx - qx * dz);
    const tz = 2 * (qx * dy - qy * dx);

    const rx = dx + qw * tx + (qy * tz - qz * ty);
    const ry = dy + qw * ty + (qz * tx - qx * tz);
    const rz = dz + qw * tz + (qx * ty - qy * tx);

    out.x = t.scale.x !== 0 ? rx / t.scale.x : 0;
    out.y = t.scale.y !== 0 ? ry / t.scale.y : 0;
    out.z = t.scale.z !== 0 ? rz / t.scale.z : 0;
    return out;
  }

  /** Inverse-transforms a 3D vector `v` by `t` into `out`. */
  static inverseTransformVector(t: ReadonlyTransform3D, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vx = v.x;
    const vy = v.y;
    const vz = v.z;

    const qx = -t.rotation.x;
    const qy = -t.rotation.y;
    const qz = -t.rotation.z;
    const qw = t.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    const rx = vx + qw * tx + (qy * tz - qz * ty);
    const ry = vy + qw * ty + (qz * tx - qx * tz);
    const rz = vz + qw * tz + (qx * ty - qy * tx);

    out.x = t.scale.x !== 0 ? rx / t.scale.x : 0;
    out.y = t.scale.y !== 0 ? ry / t.scale.y : 0;
    out.z = t.scale.z !== 0 ? rz / t.scale.z : 0;
    return out;
  }

  /** Inverse-transforms a 3D direction `v` by `t` into `out`. */
  static inverseTransformDirection(
    t: ReadonlyTransform3D,
    v: ReadonlyVec3,
    out = new Vec3(),
  ): Vec3 {
    const vx = v.x;
    const vy = v.y;
    const vz = v.z;

    const qx = -t.rotation.x;
    const qy = -t.rotation.y;
    const qz = -t.rotation.z;
    const qw = t.rotation.w;

    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);

    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  /** Converts `t` to a 4x4 column-major matrix (`T * R * S`) into `out`. */
  static toMat4(t: ReadonlyTransform3D, out = new Mat4()): Mat4 {
    const x = t.rotation.x;
    const y = t.rotation.y;
    const z = t.rotation.z;
    const w = t.rotation.w;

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

    const sx = t.scale.x;
    const sy = t.scale.y;
    const sz = t.scale.z;

    return out.set(
      (1 - (yy + zz)) * sx,
      (xy + wz) * sx,
      (xz - wy) * sx,
      0,
      (xy - wz) * sy,
      (1 - (xx + zz)) * sy,
      (yz + wx) * sy,
      0,
      (xz + wy) * sz,
      (yz - wx) * sz,
      (1 - (xx + yy)) * sz,
      0,
      t.position.x,
      t.position.y,
      t.position.z,
      1,
    );
  }

  //////// Static scalar operations

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyTransform3D, b: ReadonlyTransform3D): boolean {
    return (
      a.position.x === b.position.x &&
      a.position.y === b.position.y &&
      a.position.z === b.position.z &&
      a.rotation.x === b.rotation.x &&
      a.rotation.y === b.rotation.y &&
      a.rotation.z === b.rotation.z &&
      a.rotation.w === b.rotation.w &&
      a.scale.x === b.scale.x &&
      a.scale.y === b.scale.y &&
      a.scale.z === b.scale.z
    );
  }

  /**
   * Returns `true` if `position`, `rotation` (accounting for quaternion `q === -q` double-cover),
   * and `scale` of `a` and `b` are within `epsilon`.
   */
  static approxEquals(
    a: ReadonlyTransform3D,
    b: ReadonlyTransform3D,
    epsilon = Transform3D.EPSILON,
  ): boolean {
    return (
      Math.abs(a.position.x - b.position.x) <= epsilon &&
      Math.abs(a.position.y - b.position.y) <= epsilon &&
      Math.abs(a.position.z - b.position.z) <= epsilon &&
      Quat.rotationEquals(a.rotation, b.rotation, epsilon) &&
      Math.abs(a.scale.x - b.scale.x) <= epsilon &&
      Math.abs(a.scale.y - b.scale.y) <= epsilon &&
      Math.abs(a.scale.z - b.scale.z) <= epsilon
    );
  }
}
