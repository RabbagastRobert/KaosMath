import { maxSingularValue3x3, setQuatFromBasis } from "../../core/_internal.js";
import { EPSILON } from "../../core/scalar.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { QuatLike, ReadonlyQuat } from "../../linear/Quat.js";
import { Quat } from "../../linear/Quat.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import { AABB3D } from "./AABB3D.js";
import type { ReadonlyCylinder } from "./Cylinder.js";

/** A mutable 3D oriented cylinder-like object with `center`, `radius`, `height`, and `rotation`. */
export interface OrientedCylinderLike {
  center: Vec3Like;
  radius: number;
  height: number;
  rotation: QuatLike;
}

/** A read-only 3D oriented cylinder-like object with `center`, `radius`, `height`, and `rotation`. */
export interface ReadonlyOrientedCylinder {
  readonly center: ReadonlyVec3;
  readonly radius: number;
  readonly height: number;
  readonly rotation: ReadonlyQuat;
}

const TWO_PI = Math.PI * 2;

/** Computes the normalized local Y-axis of `q` into `(out.x, out.y, out.z)`. */
function getUnitAxisY(q: ReadonlyQuat, out: Vec3): Vec3 {
  let qx = q.x;
  let qy = q.y;
  let qz = q.z;
  let qw = q.w;
  const len = Math.hypot(qx, qy, qz, qw);
  if (len > 0) {
    const inv = 1 / len;
    qx *= inv;
    qy *= inv;
    qz *= inv;
    qw *= inv;
  } else {
    return out.set(0, 1, 0);
  }
  return out.set(2 * (qx * qy - qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz + qw * qx));
}

const scratchAxis = /* @__PURE__ */ new Vec3();
const scratchQuat = /* @__PURE__ */ new Quat();

/**
 * 3D freely oriented cylinder defined by `center`, `radius`, total `height`, and `rotation` (quaternion).
 *
 * In local space, the cylinder is aligned with the Y axis spanning `[-height / 2, +height / 2]`
 * with circular cross-section of `radius` in the XZ plane, matching `Cylinder` 1:1 when `rotation` is identity.
 *
 * A negative `radius` or `height` represents an empty cylinder (`isEmpty() === true`).
 */
export class OrientedCylinder implements OrientedCylinderLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 9;

  /** Frozen zero-size oriented cylinder at the origin with identity rotation. */
  static readonly ZERO: ReadonlyOrientedCylinder = /* @__PURE__ */ (() => {
    const c = new OrientedCylinder(undefined, 0, 0);
    Object.freeze(c.center);
    Object.freeze(c.rotation);
    return Object.freeze(c);
  })();

  /** Frozen unit oriented cylinder at the origin (`radius = 1`, `height = 1`, identity rotation). */
  static readonly UNIT: ReadonlyOrientedCylinder = /* @__PURE__ */ (() => {
    const c = new OrientedCylinder(undefined, 1, 1);
    Object.freeze(c.center);
    Object.freeze(c.rotation);
    return Object.freeze(c);
  })();

  //////// Properties

  readonly center: Vec3;
  radius: number;
  height: number;
  readonly rotation: Quat;

  //////// Constructor

  /**
   * Creates a new 3D oriented cylinder.
   * Defaults to `center = (0, 0, 0)`, `radius = 0`, `height = 0`, and `rotation = Quat.IDENTITY`.
   */
  constructor(center?: ReadonlyVec3, radius = 0, height = 0, rotation?: ReadonlyQuat) {
    this.center = center ? new Vec3(center.x, center.y, center.z) : new Vec3(0, 0, 0);
    this.radius = radius;
    this.height = height;
    this.rotation = rotation
      ? new Quat(rotation.x, rotation.y, rotation.z, rotation.w)
      : new Quat(0, 0, 0, 1);
  }

  //////// Public methods

  /** Sets `center`, `radius`, `height`, and `rotation`. */
  set(center: ReadonlyVec3, radius: number, height: number, rotation?: ReadonlyQuat): this {
    this.center.set(center.x, center.y, center.z);
    this.radius = radius;
    this.height = height;
    if (rotation) {
      this.rotation.set(rotation.x, rotation.y, rotation.z, rotation.w);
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

  /** Sets the radius. */
  setRadius(radius: number): this {
    this.radius = radius;
    return this;
  }

  /** Sets the total height. */
  setHeight(height: number): this {
    this.height = height;
    return this;
  }

  /** Sets the rotation quaternion. */
  setRotation(q: ReadonlyQuat): this {
    this.rotation.copy(q);
    return this;
  }

  /** Resets to empty (`center = (0, 0, 0)`, `radius = -1`, `height = -1`, `rotation = identity`). */
  makeEmpty(): this {
    this.center.set(0, 0, 0);
    this.radius = -1;
    this.height = -1;
    this.rotation.identity();
    return this;
  }

  /** Copies all fields from `c`. */
  copy(c: ReadonlyOrientedCylinder): this {
    this.center.copy(c.center);
    this.radius = c.radius;
    this.height = c.height;
    this.rotation.copy(c.rotation);
    return this;
  }

  /** Initializes this oriented cylinder from an axis-aligned `Cylinder` with identity rotation. */
  fromCylinder(c: ReadonlyCylinder): this {
    this.center.copy(c.center);
    this.radius = c.radius;
    this.height = c.height;
    this.rotation.identity();
    return this;
  }

  /** Returns a new `OrientedCylinder` with identical values. */
  clone(): OrientedCylinder {
    return new OrientedCylinder(this.center, this.radius, this.height, this.rotation);
  }

  /** Translates `center` by `offset`. */
  translate(offset: ReadonlyVec3): this {
    this.center.add(offset);
    return this;
  }

  /** Scales `radius` and `height` by `s` (if `s < 0`, becomes empty). */
  scale(s: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.radius *= s;
    this.height *= s;
    return this;
  }

  /** Expands `radius` and `height` by `delta` (height increases by `2 * delta`). */
  expandByScalar(delta: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.radius += delta;
    this.height += delta * 2;
    return this;
  }

  /**
   * Transforms this oriented cylinder by a 4x4 affine matrix `m` in-place.
   * For non-uniform scale, `radius` is conservatively scaled by the maximum singular value of the
   * linear 3x3 basis in the local XZ plane and `height` is scaled by the transformed local Y-axis length.
   */
  transformMat4(m: ReadonlyMat4): this {
    OrientedCylinder.transformMat4(this, m, this);
    return this;
  }

  /** Transforms this oriented cylinder by a `Transform3D` in-place. */
  transform(t: ReadonlyTransform3D): this {
    OrientedCylinder.transform(this, t, this);
    return this;
  }

  /** Reads `[cx, cy, cz, radius, height, qx, qy, qz, qw]` from `array` at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.center.set(array[offset], array[offset + 1], array[offset + 2]);
    this.radius = array[offset + 3];
    this.height = array[offset + 4];
    this.rotation.set(array[offset + 5], array[offset + 6], array[offset + 7], array[offset + 8]);
    return this;
  }

  /** Writes `[cx, cy, cz, radius, height, qx, qy, qz, qw]` into `out` at `offset`. */
  toArray(): number[];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out: MutableArrayLike<number> = [], offset = 0): MutableArrayLike<number> {
    out[offset] = this.center.x;
    out[offset + 1] = this.center.y;
    out[offset + 2] = this.center.z;
    out[offset + 3] = this.radius;
    out[offset + 4] = this.height;
    out[offset + 5] = this.rotation.x;
    out[offset + 6] = this.rotation.y;
    out[offset + 7] = this.rotation.z;
    out[offset + 8] = this.rotation.w;
    return out;
  }

  /** Reads from Structure-of-Arrays buffers at `index`. */
  fromSoA(
    cxs: ArrayLike<number>,
    cys: ArrayLike<number>,
    czs: ArrayLike<number>,
    radii: ArrayLike<number>,
    heights: ArrayLike<number>,
    qxs: ArrayLike<number>,
    qys: ArrayLike<number>,
    qzs: ArrayLike<number>,
    qws: ArrayLike<number>,
    index: number,
  ): this {
    this.center.set(cxs[index], cys[index], czs[index]);
    this.radius = radii[index];
    this.height = heights[index];
    this.rotation.set(qxs[index], qys[index], qzs[index], qws[index]);
    return this;
  }

  /** Writes into Structure-of-Arrays buffers at `index`. */
  toSoA(
    cxs: MutableArrayLike<number>,
    cys: MutableArrayLike<number>,
    czs: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    heights: MutableArrayLike<number>,
    qxs: MutableArrayLike<number>,
    qys: MutableArrayLike<number>,
    qzs: MutableArrayLike<number>,
    qws: MutableArrayLike<number>,
    index: number,
  ): this {
    cxs[index] = this.center.x;
    cys[index] = this.center.y;
    czs[index] = this.center.z;
    radii[index] = this.radius;
    heights[index] = this.height;
    qxs[index] = this.rotation.x;
    qys[index] = this.rotation.y;
    qzs[index] = this.rotation.z;
    qws[index] = this.rotation.w;
    return this;
  }

  //////// Query methods

  /** Writes the unit local Y-axis direction in world space into `out`. */
  getAxis(out = new Vec3()): Vec3 {
    return OrientedCylinder.getAxis(this, out);
  }

  /** Writes the center of the top cap (`center + axis * height / 2`) into `out`. */
  getTopCenter(out = new Vec3()): Vec3 {
    return OrientedCylinder.getTopCenter(this, out);
  }

  /** Writes the center of the bottom cap (`center - axis * height / 2`) into `out`. */
  getBottomCenter(out = new Vec3()): Vec3 {
    return OrientedCylinder.getBottomCenter(this, out);
  }

  /** Writes the closest point on/in this cylinder to `p` into `out`. */
  closestPointToPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OrientedCylinder.closestPointToPoint(this, p, out);
  }

  /** Writes the farthest point on this cylinder in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return OrientedCylinder.getSupport(this, direction, out);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of this cylinder into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return OrientedCylinder.getBounds(this, out);
  }

  /** Returns `true` if `p` is inside or on the boundary of this cylinder. */
  containsPoint(p: ReadonlyVec3): boolean {
    return OrientedCylinder.containsPoint(this, p);
  }

  /** Returns the diameter (`2 * radius`, or `0` if empty). */
  diameter(): number {
    return OrientedCylinder.diameter(this);
  }

  /** Returns `height / 2` (`0` if empty). */
  halfHeight(): number {
    return OrientedCylinder.halfHeight(this);
  }

  /** Returns the lateral surface area (`0` if empty). */
  lateralArea(): number {
    return OrientedCylinder.lateralArea(this);
  }

  /** Returns the total surface area (`0` if empty). */
  surfaceArea(): number {
    return OrientedCylinder.surfaceArea(this);
  }

  /** Returns the volume (`0` if empty). */
  volume(): number {
    return OrientedCylinder.volume(this);
  }

  /** Returns `true` if this cylinder is empty (`radius < 0 || height < 0`). */
  isEmpty(): boolean {
    return OrientedCylinder.isEmpty(this);
  }

  /** Returns the signed Euclidean distance from this cylinder's surface to `p` (`Infinity` if empty). */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return OrientedCylinder.signedDistanceToPoint(this, p);
  }

  /** Returns the Euclidean distance from this cylinder's volume to `p` (`0` inside, `Infinity` if empty). */
  distanceToPoint(p: ReadonlyVec3): number {
    return OrientedCylinder.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this cylinder to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return OrientedCylinder.distanceToPointSq(this, p);
  }

  /** Returns `true` if all fields strictly equal `c`. */
  equals(c: ReadonlyOrientedCylinder): boolean {
    return OrientedCylinder.equals(this, c);
  }

  /** Returns `true` if all fields are within `epsilon` of `c` (accounting for quaternion `q === -q`). */
  approxEquals(c: ReadonlyOrientedCylinder, epsilon = OrientedCylinder.EPSILON): boolean {
    return OrientedCylinder.approxEquals(this, c, epsilon);
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return (
      this.center.isFinite() &&
      Number.isFinite(this.radius) &&
      Number.isFinite(this.height) &&
      this.rotation.isFinite()
    );
  }

  /** Returns a readable string representation. */
  toString(): string {
    return `OrientedCylinder(center=${this.center.toString()}, radius=${this.radius}, height=${this.height}, rotation=${this.rotation.toString()})`;
  }

  //////// Static factory & transform operations

  /** Creates a copy of `c` into `out`. */
  static from(c: ReadonlyOrientedCylinder, out = new OrientedCylinder()): OrientedCylinder {
    return out.copy(c);
  }

  /** Creates an `OrientedCylinder` from an axis-aligned `Cylinder` with identity rotation. */
  static fromCylinder(c: ReadonlyCylinder, out = new OrientedCylinder()): OrientedCylinder {
    return out.fromCylinder(c);
  }

  /** Reads an `OrientedCylinder` from `array` at `offset` into `out`. */
  static fromArray(
    array: ArrayLike<number>,
    offset = 0,
    out = new OrientedCylinder(),
  ): OrientedCylinder {
    return out.fromArray(array, offset);
  }

  /** Writes `[cx, cy, cz, radius, height, qx, qy, qz, qw]` of `c` into `out` starting at `offset`, or returns a new 9-element tuple. */
  static toArray(
    c: ReadonlyOrientedCylinder,
  ): [number, number, number, number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    c: ReadonlyOrientedCylinder,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    c: ReadonlyOrientedCylinder,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        c.center.x,
        c.center.y,
        c.center.z,
        c.radius,
        c.height,
        c.rotation.x,
        c.rotation.y,
        c.rotation.z,
        c.rotation.w,
      ];
    }
    out[offset] = c.center.x;
    out[offset + 1] = c.center.y;
    out[offset + 2] = c.center.z;
    out[offset + 3] = c.radius;
    out[offset + 4] = c.height;
    out[offset + 5] = c.rotation.x;
    out[offset + 6] = c.rotation.y;
    out[offset + 7] = c.rotation.z;
    out[offset + 8] = c.rotation.w;
    return out;
  }

  /** Transforms `c` by a 4x4 affine matrix `m` into `out`. */
  static transformMat4(
    c: ReadonlyOrientedCylinder,
    m: ReadonlyMat4,
    out = new OrientedCylinder(),
  ): OrientedCylinder {
    if (c.radius < 0 || c.height < 0) {
      return out.makeEmpty();
    }
    // Transform center
    const cx = c.center.x;
    const cy = c.center.y;
    const cz = c.center.z;
    const ncx = m.m00 * cx + m.m01 * cy + m.m02 * cz + m.m03;
    const ncy = m.m10 * cx + m.m11 * cy + m.m12 * cz + m.m13;
    const ncz = m.m20 * cx + m.m21 * cy + m.m22 * cz + m.m23;

    // Extract rotation matrix columns of c.rotation
    const q = c.rotation;
    const qLen = Math.hypot(q.x, q.y, q.z, q.w);
    const invQ = qLen > 0 ? 1 / qLen : 1;
    const qx = qLen > 0 ? q.x * invQ : 0;
    const qy = qLen > 0 ? q.y * invQ : 0;
    const qz = qLen > 0 ? q.z * invQ : 0;
    const qw = qLen > 0 ? q.w * invQ : 1;

    const r00 = 1 - 2 * (qy * qy + qz * qz);
    const r10 = 2 * (qx * qy + qw * qz);
    const r20 = 2 * (qx * qz - qw * qy);
    const r01 = 2 * (qx * qy - qw * qz);
    const r11 = 1 - 2 * (qx * qx + qz * qz);
    const r21 = 2 * (qy * qz + qw * qx);
    const r02 = 2 * (qx * qz + qw * qy);
    const r12 = 2 * (qy * qz - qw * qx);
    const r22 = 1 - 2 * (qx * qx + qy * qy);

    // Combined linear 3x3 basis B = M3 * R
    const b00 = m.m00 * r00 + m.m01 * r10 + m.m02 * r20;
    const b10 = m.m10 * r00 + m.m11 * r10 + m.m12 * r20;
    const b20 = m.m20 * r00 + m.m21 * r10 + m.m22 * r20;
    const b01 = m.m00 * r01 + m.m01 * r11 + m.m02 * r21;
    const b11 = m.m10 * r01 + m.m11 * r11 + m.m12 * r21;
    const b21 = m.m20 * r01 + m.m21 * r11 + m.m22 * r21;
    const b02 = m.m00 * r02 + m.m01 * r12 + m.m02 * r22;
    const b12 = m.m10 * r02 + m.m11 * r12 + m.m12 * r22;
    const b22 = m.m20 * r02 + m.m21 * r12 + m.m22 * r22;

    const sx = Math.hypot(b00, b10, b20);
    const sy = Math.hypot(b01, b11, b21);
    const sz = Math.hypot(b02, b12, b22);
    const maxS = maxSingularValue3x3(b00, b10, b20, b01, b11, b21, b02, b12, b22);

    out.center.set(ncx, ncy, ncz);
    out.height = c.height * sy;
    out.radius = c.radius * Math.max(sx, sz, maxS);

    if (sx > 1e-12 && sy > 1e-12 && sz > 1e-12) {
      const det =
        b00 * (b11 * b22 - b12 * b21) -
        b01 * (b10 * b22 - b12 * b20) +
        b02 * (b10 * b21 - b11 * b20);
      const sign = det < 0 ? -1 : 1;
      const isx = sign / sx;
      const isy = 1 / sy;
      const isz = 1 / sz;
      setQuatFromBasis(
        out.rotation,
        b00 * isx,
        b10 * isx,
        b20 * isx,
        b01 * isy,
        b11 * isy,
        b21 * isy,
        b02 * isz,
        b12 * isz,
        b22 * isz,
      );
    } else {
      out.rotation.identity();
    }
    return out;
  }

  /** Transforms `c` by a `Transform3D` into `out`. */
  static transform(
    c: ReadonlyOrientedCylinder,
    t: ReadonlyTransform3D,
    out = new OrientedCylinder(),
  ): OrientedCylinder {
    if (c.radius < 0 || c.height < 0) {
      return out.makeEmpty();
    }
    const sx = Math.abs(t.scale.x);
    const sy = Math.abs(t.scale.y);
    const sz = Math.abs(t.scale.z);
    // Transform center: t.position + rotate(t.rotation, c.center * t.scale)
    const scx = c.center.x * t.scale.x;
    const scy = c.center.y * t.scale.y;
    const scz = c.center.z * t.scale.z;
    scratchAxis.set(scx, scy, scz);
    Quat.transformVec3(t.rotation, scratchAxis, out.center);
    out.center.add(t.position);
    Quat.mul(t.rotation, c.rotation, scratchQuat);
    out.rotation.copy(scratchQuat).normalize();
    const maxScale = Math.max(sx, sy, sz);
    out.radius = c.radius * maxScale;
    out.height = c.height * maxScale;
    return out;
  }

  //////// Static geometric queries

  /** Writes the unit local Y-axis direction of `c` in world space into `out`. */
  static getAxis(c: ReadonlyOrientedCylinder, out = new Vec3()): Vec3 {
    return getUnitAxisY(c.rotation, out);
  }

  /** Writes the center of the top cap (`center + axis * height / 2`) into `out`. */
  static getTopCenter(c: ReadonlyOrientedCylinder, out = new Vec3()): Vec3 {
    getUnitAxisY(c.rotation, scratchAxis);
    const hh = c.height * 0.5;
    return out.set(
      c.center.x + scratchAxis.x * hh,
      c.center.y + scratchAxis.y * hh,
      c.center.z + scratchAxis.z * hh,
    );
  }

  /** Writes the center of the bottom cap (`center - axis * height / 2`) into `out`. */
  static getBottomCenter(c: ReadonlyOrientedCylinder, out = new Vec3()): Vec3 {
    getUnitAxisY(c.rotation, scratchAxis);
    const hh = c.height * 0.5;
    return out.set(
      c.center.x - scratchAxis.x * hh,
      c.center.y - scratchAxis.y * hh,
      c.center.z - scratchAxis.z * hh,
    );
  }

  /** Writes the closest point on/in `c` to `p` into `out`. */
  static closestPointToPoint(c: ReadonlyOrientedCylinder, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.radius < 0 || c.height < 0) {
      return out.set(0, 0, 0);
    }
    getUnitAxisY(c.rotation, scratchAxis);
    const ux = scratchAxis.x;
    const uy = scratchAxis.y;
    const uz = scratchAxis.z;

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;

    const hh = c.height * 0.5;
    const yProj = dx * ux + dy * uy + dz * uz;
    const yClamped = yProj < -hh ? -hh : yProj > hh ? hh : yProj;

    const rx = dx - yProj * ux;
    const ry = dy - yProj * uy;
    const rz = dz - yProj * uz;
    const rSq = rx * rx + ry * ry + rz * rz;
    const r2 = c.radius * c.radius;
    if (rSq <= r2) {
      return out.set(
        c.center.x + yClamped * ux + rx,
        c.center.y + yClamped * uy + ry,
        c.center.z + yClamped * uz + rz,
      );
    }
    const scale = c.radius / Math.sqrt(rSq);
    return out.set(
      c.center.x + yClamped * ux + rx * scale,
      c.center.y + yClamped * uy + ry * scale,
      c.center.z + yClamped * uz + rz * scale,
    );
  }

  /** Writes the farthest point on `c` in `direction` (convex support point) into `out`. */
  static getSupport(c: ReadonlyOrientedCylinder, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (c.radius < 0 || c.height < 0) {
      return out.set(0, 0, 0);
    }
    getUnitAxisY(c.rotation, scratchAxis);
    const ux = scratchAxis.x;
    const uy = scratchAxis.y;
    const uz = scratchAxis.z;

    const dDotU = direction.x * ux + direction.y * uy + direction.z * uz;
    const signY = dDotU >= 0 ? c.height * 0.5 : -c.height * 0.5;

    const rx = direction.x - dDotU * ux;
    const ry = direction.y - dDotU * uy;
    const rz = direction.z - dDotU * uz;
    const rLen = Math.hypot(rx, ry, rz);

    if (rLen > 0) {
      const scale = c.radius / rLen;
      return out.set(
        c.center.x + ux * signY + rx * scale,
        c.center.y + uy * signY + ry * scale,
        c.center.z + uz * signY + rz * scale,
      );
    }
    return out.set(c.center.x + ux * signY, c.center.y + uy * signY, c.center.z + uz * signY);
  }

  /** Writes the exact tight axis-aligned bounding `AABB3D` of `c` into `out`. */
  static getBounds(c: ReadonlyOrientedCylinder, out = new AABB3D()): AABB3D {
    if (c.radius < 0 || c.height < 0) {
      return out.makeEmpty();
    }
    getUnitAxisY(c.rotation, scratchAxis);
    const ux = scratchAxis.x;
    const uy = scratchAxis.y;
    const uz = scratchAxis.z;
    const hh = c.height * 0.5;
    const r = c.radius;

    const ex = hh * Math.abs(ux) + r * Math.sqrt(Math.max(0, 1 - ux * ux));
    const ey = hh * Math.abs(uy) + r * Math.sqrt(Math.max(0, 1 - uy * uy));
    const ez = hh * Math.abs(uz) + r * Math.sqrt(Math.max(0, 1 - uz * uz));

    out.min.set(c.center.x - ex, c.center.y - ey, c.center.z - ez);
    out.max.set(c.center.x + ex, c.center.y + ey, c.center.z + ez);
    return out;
  }

  //////// Static scalar & query operations

  /** Returns `true` if `p` is inside or on the boundary of `c` (`false` if empty). */
  static containsPoint(c: ReadonlyOrientedCylinder, p: ReadonlyVec3): boolean {
    if (c.radius < 0 || c.height < 0) {
      return false;
    }
    getUnitAxisY(c.rotation, scratchAxis);
    const ux = scratchAxis.x;
    const uy = scratchAxis.y;
    const uz = scratchAxis.z;

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;

    const y = dx * ux + dy * uy + dz * uz;
    if (Math.abs(y) > c.height * 0.5) {
      return false;
    }
    const rx = dx - y * ux;
    const ry = dy - y * uy;
    const rz = dz - y * uz;
    return rx * rx + ry * ry + rz * rz <= c.radius * c.radius;
  }

  /** Returns the diameter of `c` (`0` if empty). */
  static diameter(c: ReadonlyOrientedCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : c.radius * 2;
  }

  /** Returns `height / 2` of `c` (`0` if empty). */
  static halfHeight(c: ReadonlyOrientedCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : c.height * 0.5;
  }

  /** Returns the lateral surface area of `c` (`0` if empty). */
  static lateralArea(c: ReadonlyOrientedCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : TWO_PI * c.radius * c.height;
  }

  /** Returns the total surface area of `c` (`0` if empty). */
  static surfaceArea(c: ReadonlyOrientedCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : TWO_PI * c.radius * (c.radius + c.height);
  }

  /** Returns the volume of `c` (`0` if empty). */
  static volume(c: ReadonlyOrientedCylinder): number {
    return c.radius < 0 || c.height < 0 ? 0 : Math.PI * c.radius * c.radius * c.height;
  }

  /** Returns `true` if `c` is empty (`radius < 0 || height < 0`). */
  static isEmpty(c: ReadonlyOrientedCylinder): boolean {
    return c.radius < 0 || c.height < 0;
  }

  /** Returns the signed Euclidean distance from `c`'s surface to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(c: ReadonlyOrientedCylinder, p: ReadonlyVec3): number {
    if (c.radius < 0 || c.height < 0) {
      return Infinity;
    }
    getUnitAxisY(c.rotation, scratchAxis);
    const ux = scratchAxis.x;
    const uy = scratchAxis.y;
    const uz = scratchAxis.z;

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;

    const y = dx * ux + dy * uy + dz * uz;
    const rx = dx - y * ux;
    const ry = dy - y * uy;
    const rz = dz - y * uz;

    const dr = Math.hypot(rx, ry, rz) - c.radius;
    const dY = Math.abs(y) - c.height * 0.5;
    const outR = dr > 0 ? dr : 0;
    const outY = dY > 0 ? dY : 0;
    const outside = Math.hypot(outR, outY);
    const inside = Math.min(Math.max(dr, dY), 0);
    return outside + inside;
  }

  /** Returns the Euclidean distance from `c`'s volume to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(c: ReadonlyOrientedCylinder, p: ReadonlyVec3): number {
    if (c.radius < 0 || c.height < 0) {
      return Infinity;
    }
    getUnitAxisY(c.rotation, scratchAxis);
    const ux = scratchAxis.x;
    const uy = scratchAxis.y;
    const uz = scratchAxis.z;

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;

    const y = dx * ux + dy * uy + dz * uz;
    const rx = dx - y * ux;
    const ry = dy - y * uy;
    const rz = dz - y * uz;

    const dr = Math.max(0, Math.hypot(rx, ry, rz) - c.radius);
    const dY = Math.max(0, Math.abs(y) - c.height * 0.5);
    return Math.hypot(dr, dY);
  }

  /** Returns the squared Euclidean distance from `c` to `p`. */
  static distanceToPointSq(c: ReadonlyOrientedCylinder, p: ReadonlyVec3): number {
    if (c.radius < 0 || c.height < 0) {
      return Infinity;
    }
    getUnitAxisY(c.rotation, scratchAxis);
    const ux = scratchAxis.x;
    const uy = scratchAxis.y;
    const uz = scratchAxis.z;

    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const dz = p.z - c.center.z;

    const y = dx * ux + dy * uy + dz * uz;
    const dY = Math.max(0, Math.abs(y) - c.height * 0.5);
    const rx = dx - y * ux;
    const ry = dy - y * uy;
    const rz = dz - y * uz;
    const rSq = rx * rx + ry * ry + rz * rz;
    if (rSq <= c.radius * c.radius) {
      return dY * dY;
    }
    const dr = Math.sqrt(rSq) - c.radius;
    return dr * dr + dY * dY;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyOrientedCylinder, b: ReadonlyOrientedCylinder): boolean {
    return (
      a.center.x === b.center.x &&
      a.center.y === b.center.y &&
      a.center.z === b.center.z &&
      a.radius === b.radius &&
      a.height === b.height &&
      a.rotation.x === b.rotation.x &&
      a.rotation.y === b.rotation.y &&
      a.rotation.z === b.rotation.z &&
      a.rotation.w === b.rotation.w
    );
  }

  /** Returns `true` if `a` and `b` are within `epsilon` (handling quaternion double-cover `q === -q`). */
  static approxEquals(
    a: ReadonlyOrientedCylinder,
    b: ReadonlyOrientedCylinder,
    epsilon = OrientedCylinder.EPSILON,
  ): boolean {
    const qSame =
      Math.abs(a.rotation.x - b.rotation.x) <= epsilon &&
      Math.abs(a.rotation.y - b.rotation.y) <= epsilon &&
      Math.abs(a.rotation.z - b.rotation.z) <= epsilon &&
      Math.abs(a.rotation.w - b.rotation.w) <= epsilon;
    const qNeg =
      Math.abs(a.rotation.x + b.rotation.x) <= epsilon &&
      Math.abs(a.rotation.y + b.rotation.y) <= epsilon &&
      Math.abs(a.rotation.z + b.rotation.z) <= epsilon &&
      Math.abs(a.rotation.w + b.rotation.w) <= epsilon;
    return (
      Math.abs(a.center.x - b.center.x) <= epsilon &&
      Math.abs(a.center.y - b.center.y) <= epsilon &&
      Math.abs(a.center.z - b.center.z) <= epsilon &&
      Math.abs(a.radius - b.radius) <= epsilon &&
      Math.abs(a.height - b.height) <= epsilon &&
      (qSame || qNeg)
    );
  }
}
