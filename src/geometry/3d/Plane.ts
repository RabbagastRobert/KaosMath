import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D plane-like object with `normal` and `constant` (`normal · p + constant = 0`). */
export interface PlaneLike {
  normal: Vec3Like;
  constant: number;
}

/** A read-only 3D plane-like object with `normal` and `constant` (`normal · p + constant = 0`). */
export interface ReadonlyPlane {
  readonly normal: ReadonlyVec3;
  readonly constant: number;
}

/**
 * 3D infinite plane defined in Hessian normal form: `normal · p + constant = 0` (right-handed, Y-up).
 *
 * Most distance and projection queries assume `normal` is unit-length (see `normalize()`).
 * With a unit normal, `signedDistance = normal · p + constant` is positive on the side
 * `normal` points toward, `0` on the plane, and negative on the opposite side.
 */
export class Plane implements PlaneLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 4;

  /** Frozen XY plane at the origin (`normal = (0, 0, 1)`, `constant = 0`). */
  static readonly XY: ReadonlyPlane = /* @__PURE__ */ (() => {
    const p = new Plane({ x: 0, y: 0, z: 1 }, 0);
    Object.freeze(p.normal);
    return Object.freeze(p);
  })();

  /** Frozen XZ ground plane at the origin (`normal = (0, 1, 0)`, `constant = 0`). */
  static readonly XZ: ReadonlyPlane = /* @__PURE__ */ (() => {
    const p = new Plane({ x: 0, y: 1, z: 0 }, 0);
    Object.freeze(p.normal);
    return Object.freeze(p);
  })();

  /** Frozen YZ plane at the origin (`normal = (1, 0, 0)`, `constant = 0`). */
  static readonly YZ: ReadonlyPlane = /* @__PURE__ */ (() => {
    const p = new Plane({ x: 1, y: 0, z: 0 }, 0);
    Object.freeze(p.normal);
    return Object.freeze(p);
  })();

  //////// Properties

  readonly normal: Vec3;
  constant: number;

  //////// Constructor

  /**
   * Creates a new 3D plane.
   * Defaults to the XZ ground plane: `normal = (0, 1, 0)` and `constant = 0`.
   */
  constructor(normal?: ReadonlyVec3, constant = 0) {
    this.normal = normal ? new Vec3(normal.x, normal.y, normal.z) : new Vec3(0, 1, 0);
    this.constant = constant;
  }

  //////// Public methods

  /** Sets `normal` and `constant`. */
  set(normal: ReadonlyVec3, constant: number): this {
    this.normal.set(normal.x, normal.y, normal.z);
    this.constant = constant;
    return this;
  }

  /** Sets `normal` components `(nx, ny, nz)` and `constant`. */
  setComponents(nx: number, ny: number, nz: number, constant: number): this {
    this.normal.set(nx, ny, nz);
    this.constant = constant;
    return this;
  }

  /** Sets `normal` components. */
  setNormal(x: number, y: number, z: number): this {
    this.normal.set(x, y, z);
    return this;
  }

  /** Copies `normal` from `v`. */
  setNormalVec(v: ReadonlyVec3): this {
    this.normal.copy(v);
    return this;
  }

  /** Sets `constant`. */
  setConstant(constant: number): this {
    this.constant = constant;
    return this;
  }

  /** Sets this plane from a `normal` and a `point` lying on the plane (`constant = -(normal · point)`). */
  fromNormalAndCoplanarPoint(normal: ReadonlyVec3, point: ReadonlyVec3): this {
    const nx = normal.x;
    const ny = normal.y;
    const nz = normal.z;
    const px = point.x;
    const py = point.y;
    const pz = point.z;
    this.normal.set(nx, ny, nz);
    this.constant = -(nx * px + ny * py + nz * pz);
    return this;
  }

  /**
   * Sets this plane from three coplanar points `a`, `b`, `c` (CCW winding gives outward normal `(b - a) × (c - a)`).
   * Normalizes the resulting normal; if points are collinear, sets `normal = (0, 0, 0)` and `constant = 0`.
   */
  fromCoplanarPoints(a: ReadonlyVec3, b: ReadonlyVec3, c: ReadonlyVec3): this {
    const abx = b.x - a.x;
    const aby = b.y - a.y;
    const abz = b.z - a.z;
    const acx = c.x - a.x;
    const acy = c.y - a.y;
    const acz = c.z - a.z;

    const nx = aby * acz - abz * acy;
    const ny = abz * acx - abx * acz;
    const nz = abx * acy - aby * acx;
    const len = Math.hypot(nx, ny, nz);
    if (len === 0) {
      this.normal.set(0, 0, 0);
      this.constant = 0;
      return this;
    }
    const invLen = 1 / len;
    const ux = nx * invLen;
    const uy = ny * invLen;
    const uz = nz * invLen;
    this.normal.set(ux, uy, uz);
    this.constant = -(ux * a.x + uy * a.y + uz * a.z);
    return this;
  }

  /** Copies `normal` and `constant` from `p`. */
  copy(p: ReadonlyPlane): this {
    this.normal.set(p.normal.x, p.normal.y, p.normal.z);
    this.constant = p.constant;
    return this;
  }

  /** Returns a new `Plane` with the same `normal` and `constant`. */
  clone(): Plane {
    return new Plane(this.normal, this.constant);
  }

  /** Reads `[nx, ny, nz, constant]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.normal.set(array[offset], array[offset + 1], array[offset + 2]);
    this.constant = array[offset + 3];
    return this;
  }

  /** Writes `[nx, ny, nz, constant]` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  toArray(): [number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.normal.x, this.normal.y, this.normal.z, this.constant];
    }
    out[offset] = this.normal.x;
    out[offset + 1] = this.normal.y;
    out[offset + 2] = this.normal.z;
    out[offset + 3] = this.constant;
    return out;
  }

  /** Reads `(normal.x, normal.y, normal.z, constant)` from separate SoA buffers at `index`. */
  fromSoA(
    nxs: ArrayLike<number>,
    nys: ArrayLike<number>,
    nzs: ArrayLike<number>,
    constants: ArrayLike<number>,
    index: number,
  ): this {
    this.normal.set(nxs[index], nys[index], nzs[index]);
    this.constant = constants[index];
    return this;
  }

  /** Writes `(normal.x, normal.y, normal.z, constant)` into separate SoA buffers at `index`. */
  toSoA(
    nxs: MutableArrayLike<number>,
    nys: MutableArrayLike<number>,
    nzs: MutableArrayLike<number>,
    constants: MutableArrayLike<number>,
    index: number,
  ): this {
    nxs[index] = this.normal.x;
    nys[index] = this.normal.y;
    nzs[index] = this.normal.z;
    constants[index] = this.constant;
    return this;
  }

  //////// Transformations (in-place)

  /** Normalizes `normal` to unit length and scales `constant` accordingly (no-op if `normal` is zero). */
  normalize(): this {
    const len = Math.hypot(this.normal.x, this.normal.y, this.normal.z);
    if (len > 0) {
      const invLen = 1 / len;
      this.normal.x *= invLen;
      this.normal.y *= invLen;
      this.normal.z *= invLen;
      this.constant *= invLen;
    }
    return this;
  }

  /** Flips the plane orientation by negating `normal` and `constant`. */
  negate(): this {
    this.normal.x = -this.normal.x;
    this.normal.y = -this.normal.y;
    this.normal.z = -this.normal.z;
    this.constant = -this.constant;
    return this;
  }

  /** Translates this plane by `offset`. */
  translate(offset: ReadonlyVec3): this {
    this.constant -= this.normal.x * offset.x + this.normal.y * offset.y + this.normal.z * offset.z;
    return this;
  }

  /**
   * Transforms this plane by a 3D TRS transform `t`.
   * Transforms a coplanar reference point by `t`, transforms `normal` by inverse-scale then rotation,
   * normalizes `normal`, and recomputes `constant`.
   */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    const lenSq =
      this.normal.x * this.normal.x + this.normal.y * this.normal.y + this.normal.z * this.normal.z;
    if (lenSq === 0) {
      return this;
    }

    // Coplanar point p0 = normal * (-constant / lenSq)
    const k = -this.constant / lenSq;
    const p0x = this.normal.x * k * t.scale.x;
    const p0y = this.normal.y * k * t.scale.y;
    const p0z = this.normal.z * k * t.scale.z;

    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;

    // Rotate p0 and add translation
    const ptx = 2 * (qy * p0z - qz * p0y);
    const pty = 2 * (qz * p0x - qx * p0z);
    const ptz = 2 * (qx * p0y - qy * p0x);
    const px = p0x + qw * ptx + (qy * ptz - qz * pty) + t.position.x;
    const py = p0y + qw * pty + (qz * ptx - qx * ptz) + t.position.y;
    const pz = p0z + qw * ptz + (qx * pty - qy * ptx) + t.position.z;

    // Inverse-scale normal (skip if any scale is zero)
    if (t.scale.x === 0 || t.scale.y === 0 || t.scale.z === 0) {
      return this;
    }
    const nvx = this.normal.x / t.scale.x;
    const nvy = this.normal.y / t.scale.y;
    const nvz = this.normal.z / t.scale.z;
    const ntx = 2 * (qy * nvz - qz * nvy);
    const nty = 2 * (qz * nvx - qx * nvz);
    const ntz = 2 * (qx * nvy - qy * nvx);
    const nx = nvx + qw * ntx + (qy * ntz - qz * nty);
    const ny = nvy + qw * nty + (qz * ntx - qx * ntz);
    const nz = nvz + qw * ntz + (qx * nty - qy * ntx);

    const nLen = Math.hypot(nx, ny, nz);
    if (nLen > 0) {
      const invLen = 1 / nLen;
      this.normal.set(nx * invLen, ny * invLen, nz * invLen);
      this.constant = -(this.normal.x * px + this.normal.y * py + this.normal.z * pz);
    }
    return this;
  }

  /**
   * Transforms this plane by a 3D affine 4x4 column-major matrix `m`.
   * Transforms a coplanar reference point by `m`, transforms `normal` by the inverse-transpose
   * of the upper-left 3x3 submatrix, normalizes `normal`, and recomputes `constant`.
   */
  transformByMat4(m: ReadonlyMat4): this {
    const lenSq =
      this.normal.x * this.normal.x + this.normal.y * this.normal.y + this.normal.z * this.normal.z;
    if (lenSq === 0) {
      return this;
    }

    // Coplanar point p0 = normal * (-constant / lenSq)
    const k = -this.constant / lenSq;
    const p0x = this.normal.x * k;
    const p0y = this.normal.y * k;
    const p0z = this.normal.z * k;
    const px = m.m00 * p0x + m.m01 * p0y + m.m02 * p0z + m.m03;
    const py = m.m10 * p0x + m.m11 * p0y + m.m12 * p0z + m.m13;
    const pz = m.m20 * p0x + m.m21 * p0y + m.m22 * p0z + m.m23;

    // Cofactor matrix of upper-left 3x3
    const c00 = m.m11 * m.m22 - m.m12 * m.m21;
    const c01 = m.m12 * m.m20 - m.m10 * m.m22;
    const c02 = m.m10 * m.m21 - m.m11 * m.m20;

    const det = m.m00 * c00 + m.m01 * c01 + m.m02 * c02;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return this;
    }

    const c10 = m.m02 * m.m21 - m.m01 * m.m22;
    const c11 = m.m00 * m.m22 - m.m02 * m.m20;
    const c12 = m.m01 * m.m20 - m.m00 * m.m21;

    const c20 = m.m01 * m.m12 - m.m02 * m.m11;
    const c21 = m.m02 * m.m10 - m.m00 * m.m12;
    const c22 = m.m00 * m.m11 - m.m01 * m.m10;

    const invDet = 1 / det;
    const nx = (c00 * this.normal.x + c01 * this.normal.y + c02 * this.normal.z) * invDet;
    const ny = (c10 * this.normal.x + c11 * this.normal.y + c12 * this.normal.z) * invDet;
    const nz = (c20 * this.normal.x + c21 * this.normal.y + c22 * this.normal.z) * invDet;

    const nLen = Math.hypot(nx, ny, nz);
    if (nLen > 0) {
      const invLen = 1 / nLen;
      this.normal.set(nx * invLen, ny * invLen, nz * invLen);
      this.constant = -(this.normal.x * px + this.normal.y * py + this.normal.z * pz);
    }
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the signed distance from this plane to `p` (`normal · p + constant`).
   * Positive on the side the normal points toward, negative on the opposite side.
   * Assumes `normal` is unit-length.
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return this.normal.x * p.x + this.normal.y * p.y + this.normal.z * p.z + this.constant;
  }

  /**
   * Returns the unsigned Euclidean distance from this plane to `p` (`|normal · p + constant|`).
   * Assumes `normal` is unit-length.
   */
  distanceToPoint(p: ReadonlyVec3): number {
    return Math.abs(this.signedDistanceToPoint(p));
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Plane.distanceToPointSq(this, p);
  }

  /**
   * Projects `p` orthogonally onto this plane into `out`.
   * Assumes `normal` is unit-length.
   */
  projectPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dist = this.signedDistanceToPoint(p);
    return out.set(
      p.x - this.normal.x * dist,
      p.y - this.normal.y * dist,
      p.z - this.normal.z * dist,
    );
  }

  /**
   * Writes a point lying on this plane (`normal * (-constant)`) into `out`.
   * Assumes `normal` is unit-length.
   */
  coplanarPoint(out = new Vec3()): Vec3 {
    return out.set(
      this.normal.x * -this.constant,
      this.normal.y * -this.constant,
      this.normal.z * -this.constant,
    );
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this plane strictly equals `p`. */
  equals(p: ReadonlyPlane): boolean {
    return (
      this.normal.x === p.normal.x &&
      this.normal.y === p.normal.y &&
      this.normal.z === p.normal.z &&
      this.constant === p.constant
    );
  }

  /** Returns `true` if `normal` and `constant` are within `epsilon` of `p`. */
  approxEquals(p: ReadonlyPlane, epsilon = Plane.EPSILON): boolean {
    return (
      Math.abs(this.normal.x - p.normal.x) <= epsilon &&
      Math.abs(this.normal.y - p.normal.y) <= epsilon &&
      Math.abs(this.normal.z - p.normal.z) <= epsilon &&
      Math.abs(this.constant - p.constant) <= epsilon
    );
  }

  /** Returns `true` if `normal` components and `constant` are finite numbers. */
  isFinite(): boolean {
    return this.normal.isFinite() && Number.isFinite(this.constant);
  }

  toString(): string {
    return `Plane(normal=(${this.normal.x}, ${this.normal.y}, ${this.normal.z}), constant=${this.constant})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `p` into `out`. */
  static from(p: ReadonlyPlane, out = new Plane()): Plane {
    return out.copy(p);
  }

  /** Creates a plane from `normal` and a coplanar `point` into `out`. */
  static fromNormalAndCoplanarPoint(
    normal: ReadonlyVec3,
    point: ReadonlyVec3,
    out = new Plane(),
  ): Plane {
    return out.fromNormalAndCoplanarPoint(normal, point);
  }

  /** Creates a plane from three coplanar points `a`, `b`, `c` into `out`. */
  static fromCoplanarPoints(
    a: ReadonlyVec3,
    b: ReadonlyVec3,
    c: ReadonlyVec3,
    out = new Plane(),
  ): Plane {
    return out.fromCoplanarPoints(a, b, c);
  }

  /** Reads `[nx, ny, nz, constant]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Plane()): Plane {
    return out.fromArray(array, offset);
  }

  /** Writes `[nx, ny, nz, constant]` of `p` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  static toArray(p: ReadonlyPlane): [number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(p: ReadonlyPlane, out: T, offset?: number): T;
  static toArray(
    p: ReadonlyPlane,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [p.normal.x, p.normal.y, p.normal.z, p.constant];
    }
    out[offset] = p.normal.x;
    out[offset + 1] = p.normal.y;
    out[offset + 2] = p.normal.z;
    out[offset + 3] = p.constant;
    return out;
  }

  /** Reads `(normal.x, normal.y, normal.z, constant)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    nxs: ArrayLike<number>,
    nys: ArrayLike<number>,
    nzs: ArrayLike<number>,
    constants: ArrayLike<number>,
    index: number,
    out = new Plane(),
  ): Plane {
    return out.fromSoA(nxs, nys, nzs, constants, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Normalizes `p` into `out`. */
  static normalize(p: ReadonlyPlane, out = new Plane()): Plane {
    return out.copy(p).normalize();
  }

  /** Negates `p` into `out`. */
  static negate(p: ReadonlyPlane, out = new Plane()): Plane {
    return out.copy(p).negate();
  }

  /** Translates `p` by `offset` into `out`. */
  static translate(p: ReadonlyPlane, offset: ReadonlyVec3, out = new Plane()): Plane {
    return out.copy(p).translate(offset);
  }

  /** Transforms `p` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    p: ReadonlyPlane,
    t: ReadonlyTransform3D,
    out = new Plane(),
  ): Plane {
    return out.copy(p).transformByTransform3D(t);
  }

  /** Transforms `p` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(p: ReadonlyPlane, m: ReadonlyMat4, out = new Plane()): Plane {
    return out.copy(p).transformByMat4(m);
  }

  /** Projects `point` orthogonally onto `plane` into `out`. */
  static projectPoint(plane: ReadonlyPlane, point: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dist =
      plane.normal.x * point.x +
      plane.normal.y * point.y +
      plane.normal.z * point.z +
      plane.constant;
    return out.set(
      point.x - plane.normal.x * dist,
      point.y - plane.normal.y * dist,
      point.z - plane.normal.z * dist,
    );
  }

  /** Writes a coplanar point on `plane` (`normal * (-constant)`) into `out`. */
  static coplanarPoint(plane: ReadonlyPlane, out = new Vec3()): Vec3 {
    return out.set(
      plane.normal.x * -plane.constant,
      plane.normal.y * -plane.constant,
      plane.normal.z * -plane.constant,
    );
  }

  //////// Static scalar & query operations

  /** Returns the signed distance from `plane` to `point` (`normal · point + constant`). */
  static signedDistanceToPoint(plane: ReadonlyPlane, point: ReadonlyVec3): number {
    return (
      plane.normal.x * point.x +
      plane.normal.y * point.y +
      plane.normal.z * point.z +
      plane.constant
    );
  }

  /** Returns the unsigned Euclidean distance from `plane` to `point` (`|normal · point + constant|`). */
  static distanceToPoint(plane: ReadonlyPlane, point: ReadonlyVec3): number {
    return Math.abs(Plane.signedDistanceToPoint(plane, point));
  }

  /** Returns the squared Euclidean distance from `plane` to `p`. */
  static distanceToPointSq(plane: ReadonlyPlane, p: ReadonlyVec3): number {
    const d = Plane.signedDistanceToPoint(plane, p);
    return d * d;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyPlane, b: ReadonlyPlane): boolean {
    return (
      a.normal.x === b.normal.x &&
      a.normal.y === b.normal.y &&
      a.normal.z === b.normal.z &&
      a.constant === b.constant
    );
  }

  /** Returns `true` if `normal` and `constant` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyPlane, b: ReadonlyPlane, epsilon = Plane.EPSILON): boolean {
    return (
      Math.abs(a.normal.x - b.normal.x) <= epsilon &&
      Math.abs(a.normal.y - b.normal.y) <= epsilon &&
      Math.abs(a.normal.z - b.normal.z) <= epsilon &&
      Math.abs(a.constant - b.constant) <= epsilon
    );
  }
}
