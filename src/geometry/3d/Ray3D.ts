import type { ReadonlyMat4, ReadonlyViewport } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D ray-like object with `origin` and `direction`. */
export interface Ray3DLike {
  origin: Vec3Like;
  direction: Vec3Like;
}

/** A read-only 3D ray-like object with `origin` and `direction`. */
export interface ReadonlyRay3D {
  readonly origin: ReadonlyVec3;
  readonly direction: ReadonlyVec3;
}

function unprojectRayFromNDC(
  screenX: number,
  screenY: number,
  viewport: ReadonlyViewport,
  invViewProj: ReadonlyMat4,
  zNear: number,
  zMid: number,
  out: Ray3D,
): Ray3D {
  const vpX = viewport.x ?? 0;
  const vpY = viewport.y ?? 0;
  const ndcX = ((screenX - vpX) / viewport.width) * 2 - 1;
  const ndcY = 1 - ((screenY - vpY) / viewport.height) * 2;

  const w0 =
    invViewProj.m30 * ndcX + invViewProj.m31 * ndcY + invViewProj.m32 * zNear + invViewProj.m33;
  const invW0 = w0 !== 0 ? 1 / w0 : 1;
  const ox =
    (invViewProj.m00 * ndcX + invViewProj.m01 * ndcY + invViewProj.m02 * zNear + invViewProj.m03) *
    invW0;
  const oy =
    (invViewProj.m10 * ndcX + invViewProj.m11 * ndcY + invViewProj.m12 * zNear + invViewProj.m13) *
    invW0;
  const oz =
    (invViewProj.m20 * ndcX + invViewProj.m21 * ndcY + invViewProj.m22 * zNear + invViewProj.m23) *
    invW0;

  const w1 =
    invViewProj.m30 * ndcX + invViewProj.m31 * ndcY + invViewProj.m32 * zMid + invViewProj.m33;
  const invW1 = w1 !== 0 ? 1 / w1 : 1;
  const tx =
    (invViewProj.m00 * ndcX + invViewProj.m01 * ndcY + invViewProj.m02 * zMid + invViewProj.m03) *
    invW1;
  const ty =
    (invViewProj.m10 * ndcX + invViewProj.m11 * ndcY + invViewProj.m12 * zMid + invViewProj.m13) *
    invW1;
  const tz =
    (invViewProj.m20 * ndcX + invViewProj.m21 * ndcY + invViewProj.m22 * zMid + invViewProj.m23) *
    invW1;

  out.origin.set(ox, oy, oz);
  const dx = tx - ox;
  const dy = ty - oy;
  const dz = tz - oz;
  const len = Math.hypot(dx, dy, dz);
  if (len > 0) {
    const invLen = 1 / len;
    out.direction.set(dx * invLen, dy * invLen, dz * invLen);
  } else {
    out.direction.set(0, 0, 0);
  }
  return out;
}

/**
 * 3D semi-infinite ray defined by an `origin` point and a `direction` vector (`origin + direction * t`, `t >= 0`).
 *
 * Right-handed, Y-up. Most distance and intersection queries assume `direction` is unit-length (see `normalize()`).
 */
export class Ray3D implements Ray3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 6;

  /** Frozen ray at the origin pointing forward along `-Z` (`origin = (0, 0, 0)`, `direction = (0, 0, -1)`). */
  static readonly FORWARD: ReadonlyRay3D = /* @__PURE__ */ (() => {
    const r = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -1 });
    Object.freeze(r.origin);
    Object.freeze(r.direction);
    return Object.freeze(r);
  })();

  /** Frozen ray at the origin pointing along `+X` (`origin = (0, 0, 0)`, `direction = (1, 0, 0)`). */
  static readonly UNIT_X: ReadonlyRay3D = /* @__PURE__ */ (() => {
    const r = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
    Object.freeze(r.origin);
    Object.freeze(r.direction);
    return Object.freeze(r);
  })();

  /** Frozen ray at the origin pointing along `+Y` (`origin = (0, 0, 0)`, `direction = (0, 1, 0)`). */
  static readonly UNIT_Y: ReadonlyRay3D = /* @__PURE__ */ (() => {
    const r = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
    Object.freeze(r.origin);
    Object.freeze(r.direction);
    return Object.freeze(r);
  })();

  /** Frozen ray at the origin pointing along `+Z` (`origin = (0, 0, 0)`, `direction = (0, 0, 1)`). */
  static readonly UNIT_Z: ReadonlyRay3D = /* @__PURE__ */ (() => {
    const r = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    Object.freeze(r.origin);
    Object.freeze(r.direction);
    return Object.freeze(r);
  })();

  //////// Properties

  readonly origin: Vec3;
  readonly direction: Vec3;

  //////// Constructor

  /**
   * Creates a new 3D ray.
   * Defaults to `origin = (0, 0, 0)` and `direction = (0, 0, -1)` (forward in right-handed Y-up).
   */
  constructor(origin?: ReadonlyVec3, direction?: ReadonlyVec3) {
    this.origin = origin ? new Vec3(origin.x, origin.y, origin.z) : new Vec3(0, 0, 0);
    this.direction = direction
      ? new Vec3(direction.x, direction.y, direction.z)
      : new Vec3(0, 0, -1);
  }

  //////// Public methods

  /** Sets `origin` and `direction`. */
  set(origin: ReadonlyVec3, direction: ReadonlyVec3): this {
    this.origin.set(origin.x, origin.y, origin.z);
    this.direction.set(direction.x, direction.y, direction.z);
    return this;
  }

  /** Sets `origin` components. */
  setOrigin(x: number, y: number, z: number): this {
    this.origin.set(x, y, z);
    return this;
  }

  /** Copies `origin` from `v`. */
  setOriginVec(v: ReadonlyVec3): this {
    this.origin.copy(v);
    return this;
  }

  /** Sets `direction` components. */
  setDirection(x: number, y: number, z: number): this {
    this.direction.set(x, y, z);
    return this;
  }

  /** Copies `direction` from `v`. */
  setDirectionVec(v: ReadonlyVec3): this {
    this.direction.copy(v);
    return this;
  }

  /** Sets `origin` and computes a unit `direction` pointing from `origin` toward `target`. */
  fromPoints(origin: ReadonlyVec3, target: ReadonlyVec3): this {
    const dx = target.x - origin.x;
    const dy = target.y - origin.y;
    const dz = target.z - origin.z;
    this.origin.set(origin.x, origin.y, origin.z);
    const len = Math.hypot(dx, dy, dz);
    if (len > 0) {
      const invLen = 1 / len;
      this.direction.set(dx * invLen, dy * invLen, dz * invLen);
    } else {
      this.direction.set(0, 0, 0);
    }
    return this;
  }

  /**
   * Builds a world-space picking ray from top-left viewport pixel coordinates `(screenX, screenY)`
   * and an inverse WebGL (`[-1, 1]` NDC depth) view-projection matrix `invViewProj`.
   *
   * Sets `origin` on the near plane and unit `direction` pointing into the scene (works for
   * perspective, orthographic, and infinite-far projections).
   */
  fromScreen(
    screenX: number,
    screenY: number,
    viewport: ReadonlyViewport,
    invViewProj: ReadonlyMat4,
  ): this {
    Ray3D.fromScreen(screenX, screenY, viewport, invViewProj, this);
    return this;
  }

  /**
   * Builds a world-space picking ray from top-left viewport pixel coordinates `(screenX, screenY)`
   * and an inverse WebGPU standard-Z (`[0, 1]` NDC depth) view-projection matrix `invViewProj`.
   */
  fromScreenZO(
    screenX: number,
    screenY: number,
    viewport: ReadonlyViewport,
    invViewProj: ReadonlyMat4,
  ): this {
    Ray3D.fromScreenZO(screenX, screenY, viewport, invViewProj, this);
    return this;
  }

  /**
   * Builds a world-space picking ray from top-left viewport pixel coordinates `(screenX, screenY)`
   * and an inverse WebGPU reversed-Z (`[1, 0]` NDC depth) view-projection matrix `invViewProj`
   * (supports infinite far planes).
   */
  fromScreenReversedZO(
    screenX: number,
    screenY: number,
    viewport: ReadonlyViewport,
    invViewProj: ReadonlyMat4,
  ): this {
    Ray3D.fromScreenReversedZO(screenX, screenY, viewport, invViewProj, this);
    return this;
  }

  /** Copies `origin` and `direction` from `r`. */
  copy(r: ReadonlyRay3D): this {
    this.origin.set(r.origin.x, r.origin.y, r.origin.z);
    this.direction.set(r.direction.x, r.direction.y, r.direction.z);
    return this;
  }

  /** Returns a new `Ray3D` with the same `origin` and `direction`. */
  clone(): Ray3D {
    return new Ray3D(this.origin, this.direction);
  }

  /** Reads `[ox, oy, oz, dx, dy, dz]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.origin.set(array[offset], array[offset + 1], array[offset + 2]);
    this.direction.set(array[offset + 3], array[offset + 4], array[offset + 5]);
    return this;
  }

  /** Writes `[ox, oy, oz, dx, dy, dz]` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  toArray(): [number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.origin.x,
        this.origin.y,
        this.origin.z,
        this.direction.x,
        this.direction.y,
        this.direction.z,
      ];
    }
    out[offset] = this.origin.x;
    out[offset + 1] = this.origin.y;
    out[offset + 2] = this.origin.z;
    out[offset + 3] = this.direction.x;
    out[offset + 4] = this.direction.y;
    out[offset + 5] = this.direction.z;
    return out;
  }

  /** Reads `(origin.x, origin.y, origin.z, direction.x, direction.y, direction.z)` from separate SoA buffers at `index`. */
  fromSoA(
    originXs: ArrayLike<number>,
    originYs: ArrayLike<number>,
    originZs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    dirZs: ArrayLike<number>,
    index: number,
  ): this {
    this.origin.set(originXs[index], originYs[index], originZs[index]);
    this.direction.set(dirXs[index], dirYs[index], dirZs[index]);
    return this;
  }

  /** Writes `(origin.x, origin.y, origin.z, direction.x, direction.y, direction.z)` into separate SoA buffers at `index`. */
  toSoA(
    originXs: MutableArrayLike<number>,
    originYs: MutableArrayLike<number>,
    originZs: MutableArrayLike<number>,
    dirXs: MutableArrayLike<number>,
    dirYs: MutableArrayLike<number>,
    dirZs: MutableArrayLike<number>,
    index: number,
  ): this {
    originXs[index] = this.origin.x;
    originYs[index] = this.origin.y;
    originZs[index] = this.origin.z;
    dirXs[index] = this.direction.x;
    dirYs[index] = this.direction.y;
    dirZs[index] = this.direction.z;
    return this;
  }

  //////// Transformations (in-place)

  /** Normalizes `direction` to unit length (no-op if zero-length). */
  normalize(): this {
    const len = Math.hypot(this.direction.x, this.direction.y, this.direction.z);
    if (len > 0) {
      const invLen = 1 / len;
      this.direction.x *= invLen;
      this.direction.y *= invLen;
      this.direction.z *= invLen;
    }
    return this;
  }

  /** Advances `origin` along `direction` by `t`. */
  recast(t: number): this {
    this.origin.x += this.direction.x * t;
    this.origin.y += this.direction.y * t;
    this.origin.z += this.direction.z * t;
    return this;
  }

  /** Points `direction` (normalized) from `origin` toward `target`. */
  lookAt(target: ReadonlyVec3): this {
    const dx = target.x - this.origin.x;
    const dy = target.y - this.origin.y;
    const dz = target.z - this.origin.z;
    const len = Math.hypot(dx, dy, dz);
    if (len > 0) {
      const invLen = 1 / len;
      this.direction.set(dx * invLen, dy * invLen, dz * invLen);
    } else {
      this.direction.set(0, 0, 0);
    }
    return this;
  }

  /** Translates `origin` by `offset`. */
  translate(offset: ReadonlyVec3): this {
    this.origin.x += offset.x;
    this.origin.y += offset.y;
    this.origin.z += offset.z;
    return this;
  }

  /**
   * Transforms this ray by a 3D TRS transform `t`.
   * Transforms `origin` as a point and `direction` as a direction vector (re-normalized).
   */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;

    const ovx = this.origin.x * t.scale.x;
    const ovy = this.origin.y * t.scale.y;
    const ovz = this.origin.z * t.scale.z;
    const otx = 2 * (qy * ovz - qz * ovy);
    const oty = 2 * (qz * ovx - qx * ovz);
    const otz = 2 * (qx * ovy - qy * ovx);
    this.origin.x = ovx + qw * otx + (qy * otz - qz * oty) + t.position.x;
    this.origin.y = ovy + qw * oty + (qz * otx - qx * otz) + t.position.y;
    this.origin.z = ovz + qw * otz + (qx * oty - qy * otx) + t.position.z;

    const dvx = this.direction.x * t.scale.x;
    const dvy = this.direction.y * t.scale.y;
    const dvz = this.direction.z * t.scale.z;
    const dtx = 2 * (qy * dvz - qz * dvy);
    const dty = 2 * (qz * dvx - qx * dvz);
    const dtz = 2 * (qx * dvy - qy * dvx);
    this.direction.x = dvx + qw * dtx + (qy * dtz - qz * dty);
    this.direction.y = dvy + qw * dty + (qz * dtx - qx * dtz);
    this.direction.z = dvz + qw * dtz + (qx * dty - qy * dtx);
    return this.normalize();
  }

  /**
   * Transforms this ray by a 3D affine 4x4 column-major matrix `m`.
   * Transforms `origin` as a point and `direction` by the upper-left 3x3 submatrix (re-normalized).
   */
  transformByMat4(m: ReadonlyMat4): this {
    const ox = this.origin.x;
    const oy = this.origin.y;
    const oz = this.origin.z;
    this.origin.x = m.m00 * ox + m.m01 * oy + m.m02 * oz + m.m03;
    this.origin.y = m.m10 * ox + m.m11 * oy + m.m12 * oz + m.m13;
    this.origin.z = m.m20 * ox + m.m21 * oy + m.m22 * oz + m.m23;

    const dx = this.direction.x;
    const dy = this.direction.y;
    const dz = this.direction.z;
    this.direction.x = m.m00 * dx + m.m01 * dy + m.m02 * dz;
    this.direction.y = m.m10 * dx + m.m11 * dy + m.m12 * dz;
    this.direction.z = m.m20 * dx + m.m21 * dy + m.m22 * dz;
    return this.normalize();
  }

  //////// Spatial queries

  /** Evaluates the point `origin + direction * t` into `out`. */
  at(t: number, out = new Vec3()): Vec3 {
    return out.set(
      this.origin.x + this.direction.x * t,
      this.origin.y + this.direction.y * t,
      this.origin.z + this.direction.z * t,
    );
  }

  /**
   * Writes the closest point on this ray (`t >= 0`) to `p` into `out`.
   * Works for any non-zero `direction` (need not be unit-length).
   */
  closestPointToPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Ray3D.closestPointToPoint(this, p, out);
  }

  /** Returns the squared Euclidean distance from this ray (`t >= 0`) to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Ray3D.distanceToPointSq(this, p);
  }

  /** Returns the Euclidean distance from this ray (`t >= 0`) to `p`. */
  distanceToPoint(p: ReadonlyVec3): number {
    return Math.sqrt(Ray3D.distanceToPointSq(this, p));
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this ray strictly equals `r`. */
  equals(r: ReadonlyRay3D): boolean {
    return (
      this.origin.x === r.origin.x &&
      this.origin.y === r.origin.y &&
      this.origin.z === r.origin.z &&
      this.direction.x === r.direction.x &&
      this.direction.y === r.direction.y &&
      this.direction.z === r.direction.z
    );
  }

  /** Returns `true` if `origin` and `direction` are within `epsilon` of `r`. */
  approxEquals(r: ReadonlyRay3D, epsilon = Ray3D.EPSILON): boolean {
    return (
      Math.abs(this.origin.x - r.origin.x) <= epsilon &&
      Math.abs(this.origin.y - r.origin.y) <= epsilon &&
      Math.abs(this.origin.z - r.origin.z) <= epsilon &&
      Math.abs(this.direction.x - r.direction.x) <= epsilon &&
      Math.abs(this.direction.y - r.direction.y) <= epsilon &&
      Math.abs(this.direction.z - r.direction.z) <= epsilon
    );
  }

  /** Returns `true` if all `origin` and `direction` components are finite numbers. */
  isFinite(): boolean {
    return this.origin.isFinite() && this.direction.isFinite();
  }

  toString(): string {
    return `Ray3D(origin=(${this.origin.x}, ${this.origin.y}, ${this.origin.z}), direction=(${this.direction.x}, ${this.direction.y}, ${this.direction.z}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `r` into `out`. */
  static from(r: ReadonlyRay3D, out = new Ray3D()): Ray3D {
    return out.copy(r);
  }

  /** Creates a ray starting at `origin` with unit direction toward `target` into `out`. */
  static fromPoints(origin: ReadonlyVec3, target: ReadonlyVec3, out = new Ray3D()): Ray3D {
    return out.fromPoints(origin, target);
  }

  /**
   * Creates a world-space picking ray from top-left viewport coordinates `(screenX, screenY)`
   * and an inverse WebGL (`[-1, 1]` NDC depth) view-projection matrix `invViewProj` into `out`.
   */
  static fromScreen(
    screenX: number,
    screenY: number,
    viewport: ReadonlyViewport,
    invViewProj: ReadonlyMat4,
    out = new Ray3D(),
  ): Ray3D {
    return unprojectRayFromNDC(screenX, screenY, viewport, invViewProj, -1, 0, out);
  }

  /**
   * Creates a world-space picking ray from top-left viewport coordinates `(screenX, screenY)`
   * and an inverse WebGPU standard-Z (`[0, 1]` NDC depth) view-projection matrix `invViewProj`
   * into `out`.
   */
  static fromScreenZO(
    screenX: number,
    screenY: number,
    viewport: ReadonlyViewport,
    invViewProj: ReadonlyMat4,
    out = new Ray3D(),
  ): Ray3D {
    return unprojectRayFromNDC(screenX, screenY, viewport, invViewProj, 0, 0.5, out);
  }

  /**
   * Creates a world-space picking ray from top-left viewport coordinates `(screenX, screenY)`
   * and an inverse WebGPU reversed-Z (`[1, 0]` NDC depth) view-projection matrix `invViewProj`
   * into `out` (supports infinite far planes).
   */
  static fromScreenReversedZO(
    screenX: number,
    screenY: number,
    viewport: ReadonlyViewport,
    invViewProj: ReadonlyMat4,
    out = new Ray3D(),
  ): Ray3D {
    return unprojectRayFromNDC(screenX, screenY, viewport, invViewProj, 1, 0.5, out);
  }

  /** Reads `[ox, oy, oz, dx, dy, dz]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Ray3D()): Ray3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[ox, oy, oz, dx, dy, dz]` of `r` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  static toArray(r: ReadonlyRay3D): [number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(r: ReadonlyRay3D, out: T, offset?: number): T;
  static toArray(
    r: ReadonlyRay3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [r.origin.x, r.origin.y, r.origin.z, r.direction.x, r.direction.y, r.direction.z];
    }
    out[offset] = r.origin.x;
    out[offset + 1] = r.origin.y;
    out[offset + 2] = r.origin.z;
    out[offset + 3] = r.direction.x;
    out[offset + 4] = r.direction.y;
    out[offset + 5] = r.direction.z;
    return out;
  }

  /** Reads `(origin, direction)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    originXs: ArrayLike<number>,
    originYs: ArrayLike<number>,
    originZs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    dirZs: ArrayLike<number>,
    index: number,
    out = new Ray3D(),
  ): Ray3D {
    return out.fromSoA(originXs, originYs, originZs, dirXs, dirYs, dirZs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Normalizes `r`'s direction into `out`. */
  static normalize(r: ReadonlyRay3D, out = new Ray3D()): Ray3D {
    return out.copy(r).normalize();
  }

  /** Advances `r`'s origin along its direction by `t` into `out`. */
  static recast(r: ReadonlyRay3D, t: number, out = new Ray3D()): Ray3D {
    return out.copy(r).recast(t);
  }

  /** Translates `r` by `offset` into `out`. */
  static translate(r: ReadonlyRay3D, offset: ReadonlyVec3, out = new Ray3D()): Ray3D {
    return out.copy(r).translate(offset);
  }

  /** Transforms `r` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    r: ReadonlyRay3D,
    t: ReadonlyTransform3D,
    out = new Ray3D(),
  ): Ray3D {
    return out.copy(r).transformByTransform3D(t);
  }

  /** Transforms `r` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(r: ReadonlyRay3D, m: ReadonlyMat4, out = new Ray3D()): Ray3D {
    return out.copy(r).transformByMat4(m);
  }

  /** Evaluates `r.origin + r.direction * t` into `out`. */
  static at(r: ReadonlyRay3D, t: number, out = new Vec3()): Vec3 {
    return out.set(
      r.origin.x + r.direction.x * t,
      r.origin.y + r.direction.y * t,
      r.origin.z + r.direction.z * t,
    );
  }

  /** Writes the closest point on `r` (`t >= 0`) to `p` into `out`. */
  static closestPointToPoint(r: ReadonlyRay3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dx = r.direction.x;
    const dy = r.direction.y;
    const dz = r.direction.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    if (lenSq === 0) {
      return out.set(r.origin.x, r.origin.y, r.origin.z);
    }
    const t = ((p.x - r.origin.x) * dx + (p.y - r.origin.y) * dy + (p.z - r.origin.z) * dz) / lenSq;
    if (t <= 0) {
      return out.set(r.origin.x, r.origin.y, r.origin.z);
    }
    return out.set(r.origin.x + dx * t, r.origin.y + dy * t, r.origin.z + dz * t);
  }

  //////// Static scalar & query operations

  /** Returns the squared Euclidean distance from ray `r` (`t >= 0`) to `p`. */
  static distanceToPointSq(r: ReadonlyRay3D, p: ReadonlyVec3): number {
    const dx = r.direction.x;
    const dy = r.direction.y;
    const dz = r.direction.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    let cx = r.origin.x;
    let cy = r.origin.y;
    let cz = r.origin.z;
    if (lenSq > 0) {
      const t = ((p.x - cx) * dx + (p.y - cy) * dy + (p.z - cz) * dz) / lenSq;
      if (t > 0) {
        cx += dx * t;
        cy += dy * t;
        cz += dz * t;
      }
    }
    const px = p.x - cx;
    const py = p.y - cy;
    const pz = p.z - cz;
    return px * px + py * py + pz * pz;
  }

  /** Returns the Euclidean distance from ray `r` (`t >= 0`) to `p`. */
  static distanceToPoint(r: ReadonlyRay3D, p: ReadonlyVec3): number {
    return Math.sqrt(Ray3D.distanceToPointSq(r, p));
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyRay3D, b: ReadonlyRay3D): boolean {
    return (
      a.origin.x === b.origin.x &&
      a.origin.y === b.origin.y &&
      a.origin.z === b.origin.z &&
      a.direction.x === b.direction.x &&
      a.direction.y === b.direction.y &&
      a.direction.z === b.direction.z
    );
  }

  /** Returns `true` if `origin` and `direction` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyRay3D, b: ReadonlyRay3D, epsilon = Ray3D.EPSILON): boolean {
    return (
      Math.abs(a.origin.x - b.origin.x) <= epsilon &&
      Math.abs(a.origin.y - b.origin.y) <= epsilon &&
      Math.abs(a.origin.z - b.origin.z) <= epsilon &&
      Math.abs(a.direction.x - b.direction.x) <= epsilon &&
      Math.abs(a.direction.y - b.direction.y) <= epsilon &&
      Math.abs(a.direction.z - b.direction.z) <= epsilon
    );
  }
}
