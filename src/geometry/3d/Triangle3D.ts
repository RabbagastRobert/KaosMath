import { closestPointOnTriangle3DCoords } from "../../core/_internal.js";
import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3, Vec3Like } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { Plane } from "./Plane.js";
import { AABB3D } from "./AABB3D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D triangle-like object with vertices `a`, `b`, and `c`. */
export interface Triangle3DLike {
  a: Vec3Like;
  b: Vec3Like;
  c: Vec3Like;
}

/** A read-only 3D triangle-like object with vertices `a`, `b`, and `c`. */
export interface ReadonlyTriangle3D {
  readonly a: ReadonlyVec3;
  readonly b: ReadonlyVec3;
  readonly c: ReadonlyVec3;
}

const ONE_THIRD = 1 / 3;

/**
 * 3D triangle defined by vertices `a`, `b`, and `c` (right-handed, Y-up; CCW front-face normal is `(b - a) × (c - a)`).
 */
export class Triangle3D implements Triangle3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 9;

  /** Frozen degenerate triangle at the origin (`a = b = c = (0, 0, 0)`). */
  static readonly ZERO: ReadonlyTriangle3D = /* @__PURE__ */ (() => {
    const t = new Triangle3D();
    Object.freeze(t.a);
    Object.freeze(t.b);
    Object.freeze(t.c);
    return Object.freeze(t);
  })();

  /** Frozen unit right triangle in the XY plane (`a = (0, 0, 0)`, `b = (1, 0, 0)`, `c = (0, 1, 0)`). */
  static readonly UNIT: ReadonlyTriangle3D = /* @__PURE__ */ (() => {
    const t = new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
    Object.freeze(t.a);
    Object.freeze(t.b);
    Object.freeze(t.c);
    return Object.freeze(t);
  })();

  //////// Properties

  readonly a: Vec3;
  readonly b: Vec3;
  readonly c: Vec3;

  //////// Constructor

  /**
   * Creates a new 3D triangle.
   * Defaults to `a = (0, 0, 0)`, `b = (0, 0, 0)`, `c = (0, 0, 0)`.
   */
  constructor(a?: ReadonlyVec3, b?: ReadonlyVec3, c?: ReadonlyVec3) {
    this.a = a ? new Vec3(a.x, a.y, a.z) : new Vec3(0, 0, 0);
    this.b = b ? new Vec3(b.x, b.y, b.z) : new Vec3(0, 0, 0);
    this.c = c ? new Vec3(c.x, c.y, c.z) : new Vec3(0, 0, 0);
  }

  //////// Public methods

  /** Sets vertices `a`, `b`, and `c`. */
  set(a: ReadonlyVec3, b: ReadonlyVec3, c: ReadonlyVec3): this {
    this.a.set(a.x, a.y, a.z);
    this.b.set(b.x, b.y, b.z);
    this.c.set(c.x, c.y, c.z);
    return this;
  }

  /** Sets vertex `a` components. */
  setA(x: number, y: number, z: number): this {
    this.a.set(x, y, z);
    return this;
  }

  /** Copies vertex `a` from `v`. */
  setAVec(v: ReadonlyVec3): this {
    this.a.copy(v);
    return this;
  }

  /** Sets vertex `b` components. */
  setB(x: number, y: number, z: number): this {
    this.b.set(x, y, z);
    return this;
  }

  /** Copies vertex `b` from `v`. */
  setBVec(v: ReadonlyVec3): this {
    this.b.copy(v);
    return this;
  }

  /** Sets vertex `c` components. */
  setC(x: number, y: number, z: number): this {
    this.c.set(x, y, z);
    return this;
  }

  /** Copies vertex `c` from `v`. */
  setCVec(v: ReadonlyVec3): this {
    this.c.copy(v);
    return this;
  }

  /** Resets all vertices to `(0, 0, 0)`. */
  zero(): this {
    this.a.set(0, 0, 0);
    this.b.set(0, 0, 0);
    this.c.set(0, 0, 0);
    return this;
  }

  /** Copies vertices `a`, `b`, and `c` from `tri`. */
  copy(tri: ReadonlyTriangle3D): this {
    this.a.set(tri.a.x, tri.a.y, tri.a.z);
    this.b.set(tri.b.x, tri.b.y, tri.b.z);
    this.c.set(tri.c.x, tri.c.y, tri.c.z);
    return this;
  }

  /** Returns a new `Triangle3D` with the same vertices. */
  clone(): Triangle3D {
    return new Triangle3D(this.a, this.b, this.c);
  }

  /** Reads `[ax, ay, az, bx, by, bz, cx, cy, cz]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.a.set(array[offset], array[offset + 1], array[offset + 2]);
    this.b.set(array[offset + 3], array[offset + 4], array[offset + 5]);
    this.c.set(array[offset + 6], array[offset + 7], array[offset + 8]);
    return this;
  }

  /** Writes `[ax, ay, az, bx, by, bz, cx, cy, cz]` into an interleaved array/TypedArray starting at `offset`, or returns a new 9-element tuple. */
  toArray(): [number, number, number, number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.a.x,
        this.a.y,
        this.a.z,
        this.b.x,
        this.b.y,
        this.b.z,
        this.c.x,
        this.c.y,
        this.c.z,
      ];
    }
    out[offset] = this.a.x;
    out[offset + 1] = this.a.y;
    out[offset + 2] = this.a.z;
    out[offset + 3] = this.b.x;
    out[offset + 4] = this.b.y;
    out[offset + 5] = this.b.z;
    out[offset + 6] = this.c.x;
    out[offset + 7] = this.c.y;
    out[offset + 8] = this.c.z;
    return out;
  }

  /** Reads `(a, b, c)` components from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    aXs: ArrayLike<number>,
    aYs: ArrayLike<number>,
    aZs: ArrayLike<number>,
    bXs: ArrayLike<number>,
    bYs: ArrayLike<number>,
    bZs: ArrayLike<number>,
    cXs: ArrayLike<number>,
    cYs: ArrayLike<number>,
    cZs: ArrayLike<number>,
    index: number,
  ): this {
    this.a.set(aXs[index], aYs[index], aZs[index]);
    this.b.set(bXs[index], bYs[index], bZs[index]);
    this.c.set(cXs[index], cYs[index], cZs[index]);
    return this;
  }

  /** Writes `(a, b, c)` components into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    aXs: MutableArrayLike<number>,
    aYs: MutableArrayLike<number>,
    aZs: MutableArrayLike<number>,
    bXs: MutableArrayLike<number>,
    bYs: MutableArrayLike<number>,
    bZs: MutableArrayLike<number>,
    cXs: MutableArrayLike<number>,
    cYs: MutableArrayLike<number>,
    cZs: MutableArrayLike<number>,
    index: number,
  ): this {
    aXs[index] = this.a.x;
    aYs[index] = this.a.y;
    aZs[index] = this.a.z;
    bXs[index] = this.b.x;
    bYs[index] = this.b.y;
    bZs[index] = this.b.z;
    cXs[index] = this.c.x;
    cYs[index] = this.c.y;
    cZs[index] = this.c.z;
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the area of this triangle. */
  area(): number {
    return Triangle3D.area(this);
  }

  /** Returns the perimeter of this triangle. */
  perimeter(): number {
    return Triangle3D.perimeter(this);
  }

  /** Writes the centroid `(a + b + c) / 3` into `out`. */
  getMidpoint(out = new Vec3()): Vec3 {
    return out.set(
      (this.a.x + this.b.x + this.c.x) * ONE_THIRD,
      (this.a.y + this.b.y + this.c.y) * ONE_THIRD,
      (this.a.z + this.b.z + this.c.z) * ONE_THIRD,
    );
  }

  /** Writes the unit front-face normal `normalize((b - a) × (c - a))` into `out` (`(0, 0, 0)` if degenerate). */
  getNormal(out = new Vec3()): Vec3 {
    return Triangle3D.getNormal(this, out);
  }

  /** Writes the plane containing this triangle into `out`. */
  getPlane(out = new Plane()): Plane {
    return out.fromCoplanarPoints(this.a, this.b, this.c);
  }

  /**
   * Computes the barycentric coordinates `(u, v, w)` of `p` projected onto this triangle's plane into `out`,
   * such that `u * a + v * b + w * c` is the projection of `p` and `u + v + w = 1`.
   * Writes `(0, 0, 0)` if this triangle is degenerate.
   */
  getBarycoord(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Triangle3D.getBarycoord(this, p, out);
  }

  //////// Transformations (in-place)

  /** Swaps `b` and `c`, flipping the winding order and normal. */
  flip(): this {
    const bx = this.b.x;
    const by = this.b.y;
    const bz = this.b.z;
    this.b.set(this.c.x, this.c.y, this.c.z);
    this.c.set(bx, by, bz);
    return this;
  }

  /** Translates all vertices by `offset`. */
  translate(offset: ReadonlyVec3): this {
    this.a.x += offset.x;
    this.a.y += offset.y;
    this.a.z += offset.z;
    this.b.x += offset.x;
    this.b.y += offset.y;
    this.b.z += offset.z;
    this.c.x += offset.x;
    this.c.y += offset.y;
    this.c.z += offset.z;
    return this;
  }

  /** Scales this triangle around its centroid by `factor`. */
  scale(factor: number): this {
    const cx = (this.a.x + this.b.x + this.c.x) * ONE_THIRD;
    const cy = (this.a.y + this.b.y + this.c.y) * ONE_THIRD;
    const cz = (this.a.z + this.b.z + this.c.z) * ONE_THIRD;
    this.a.set(
      cx + (this.a.x - cx) * factor,
      cy + (this.a.y - cy) * factor,
      cz + (this.a.z - cz) * factor,
    );
    this.b.set(
      cx + (this.b.x - cx) * factor,
      cy + (this.b.y - cy) * factor,
      cz + (this.b.z - cz) * factor,
    );
    this.c.set(
      cx + (this.c.x - cx) * factor,
      cy + (this.c.y - cy) * factor,
      cz + (this.c.z - cz) * factor,
    );
    return this;
  }

  /** Transforms all vertices by a 3D TRS transform `t`. */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;

    const avx = this.a.x * t.scale.x;
    const avy = this.a.y * t.scale.y;
    const avz = this.a.z * t.scale.z;
    const atx = 2 * (qy * avz - qz * avy);
    const aty = 2 * (qz * avx - qx * avz);
    const atz = 2 * (qx * avy - qy * avx);
    this.a.x = avx + qw * atx + (qy * atz - qz * aty) + t.position.x;
    this.a.y = avy + qw * aty + (qz * atx - qx * atz) + t.position.y;
    this.a.z = avz + qw * atz + (qx * aty - qy * atx) + t.position.z;

    const bvx = this.b.x * t.scale.x;
    const bvy = this.b.y * t.scale.y;
    const bvz = this.b.z * t.scale.z;
    const btx = 2 * (qy * bvz - qz * bvy);
    const bty = 2 * (qz * bvx - qx * bvz);
    const btz = 2 * (qx * bvy - qy * bvx);
    this.b.x = bvx + qw * btx + (qy * btz - qz * bty) + t.position.x;
    this.b.y = bvy + qw * bty + (qz * btx - qx * btz) + t.position.y;
    this.b.z = bvz + qw * btz + (qx * bty - qy * btx) + t.position.z;

    const cvx = this.c.x * t.scale.x;
    const cvy = this.c.y * t.scale.y;
    const cvz = this.c.z * t.scale.z;
    const ctx = 2 * (qy * cvz - qz * cvy);
    const cty = 2 * (qz * cvx - qx * cvz);
    const ctz = 2 * (qx * cvy - qy * cvx);
    this.c.x = cvx + qw * ctx + (qy * ctz - qz * cty) + t.position.x;
    this.c.y = cvy + qw * cty + (qz * ctx - qx * ctz) + t.position.y;
    this.c.z = cvz + qw * ctz + (qx * cty - qy * ctx) + t.position.z;
    return this;
  }

  /** Transforms all vertices by a 3D affine 4x4 column-major matrix `m`. */
  transformByMat4(m: ReadonlyMat4): this {
    const ax = this.a.x;
    const ay = this.a.y;
    const az = this.a.z;
    this.a.x = m.m00 * ax + m.m01 * ay + m.m02 * az + m.m03;
    this.a.y = m.m10 * ax + m.m11 * ay + m.m12 * az + m.m13;
    this.a.z = m.m20 * ax + m.m21 * ay + m.m22 * az + m.m23;

    const bx = this.b.x;
    const by = this.b.y;
    const bz = this.b.z;
    this.b.x = m.m00 * bx + m.m01 * by + m.m02 * bz + m.m03;
    this.b.y = m.m10 * bx + m.m11 * by + m.m12 * bz + m.m13;
    this.b.z = m.m20 * bx + m.m21 * by + m.m22 * bz + m.m23;

    const cx = this.c.x;
    const cy = this.c.y;
    const cz = this.c.z;
    this.c.x = m.m00 * cx + m.m01 * cy + m.m02 * cz + m.m03;
    this.c.y = m.m10 * cx + m.m11 * cy + m.m12 * cz + m.m13;
    this.c.z = m.m20 * cx + m.m21 * cy + m.m22 * cz + m.m23;
    return this;
  }

  /** Linearly interpolates vertices `a`, `b`, `c` toward `tri` by factor `t`. */
  lerp(tri: ReadonlyTriangle3D, t: number): this {
    this.a.x += (tri.a.x - this.a.x) * t;
    this.a.y += (tri.a.y - this.a.y) * t;
    this.a.z += (tri.a.z - this.a.z) * t;
    this.b.x += (tri.b.x - this.b.x) * t;
    this.b.y += (tri.b.y - this.b.y) * t;
    this.b.z += (tri.b.z - this.b.z) * t;
    this.c.x += (tri.c.x - this.c.x) * t;
    this.c.y += (tri.c.y - this.c.y) * t;
    this.c.z += (tri.c.z - this.c.z) * t;
    return this;
  }

  //////// Spatial queries

  /** Writes the closest point on this triangle to `p` into `out`. */
  closestPointToPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Triangle3D.closestPointToPoint(this, p, out);
  }

  /** Returns the Euclidean distance from this triangle to `p`. */
  distanceToPoint(p: ReadonlyVec3): number {
    return Triangle3D.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Triangle3D.distanceToPointSq(this, p);
  }

  /** Writes the farthest vertex of this triangle in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Triangle3D.getSupport(this, direction, out);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of this triangle into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return Triangle3D.getBounds(this, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this triangle strictly equals `tri`. */
  equals(tri: ReadonlyTriangle3D): boolean {
    return (
      this.a.x === tri.a.x &&
      this.a.y === tri.a.y &&
      this.a.z === tri.a.z &&
      this.b.x === tri.b.x &&
      this.b.y === tri.b.y &&
      this.b.z === tri.b.z &&
      this.c.x === tri.c.x &&
      this.c.y === tri.c.y &&
      this.c.z === tri.c.z
    );
  }

  /** Returns `true` if all vertices are within `epsilon` of `tri`. */
  approxEquals(tri: ReadonlyTriangle3D, epsilon = Triangle3D.EPSILON): boolean {
    return (
      Math.abs(this.a.x - tri.a.x) <= epsilon &&
      Math.abs(this.a.y - tri.a.y) <= epsilon &&
      Math.abs(this.a.z - tri.a.z) <= epsilon &&
      Math.abs(this.b.x - tri.b.x) <= epsilon &&
      Math.abs(this.b.y - tri.b.y) <= epsilon &&
      Math.abs(this.b.z - tri.b.z) <= epsilon &&
      Math.abs(this.c.x - tri.c.x) <= epsilon &&
      Math.abs(this.c.y - tri.c.y) <= epsilon &&
      Math.abs(this.c.z - tri.c.z) <= epsilon
    );
  }

  /** Returns `true` if all vertex components are finite numbers. */
  isFinite(): boolean {
    return this.a.isFinite() && this.b.isFinite() && this.c.isFinite();
  }

  toString(): string {
    return `Triangle3D(a=(${this.a.x}, ${this.a.y}, ${this.a.z}), b=(${this.b.x}, ${this.b.y}, ${this.b.z}), c=(${this.c.x}, ${this.c.y}, ${this.c.z}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `tri` into `out`. */
  static from(tri: ReadonlyTriangle3D, out = new Triangle3D()): Triangle3D {
    return out.copy(tri);
  }

  /** Reads `[ax, ay, az, bx, by, bz, cx, cy, cz]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Triangle3D()): Triangle3D {
    return out.fromArray(array, offset);
  }

  /** Writes `[ax, ay, az, bx, by, bz, cx, cy, cz]` of `t` into an interleaved array/TypedArray starting at `offset`, or returns a new 9-element tuple. */
  static toArray(
    t: ReadonlyTriangle3D,
  ): [number, number, number, number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    t: ReadonlyTriangle3D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    t: ReadonlyTriangle3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [t.a.x, t.a.y, t.a.z, t.b.x, t.b.y, t.b.z, t.c.x, t.c.y, t.c.z];
    }
    out[offset] = t.a.x;
    out[offset + 1] = t.a.y;
    out[offset + 2] = t.a.z;
    out[offset + 3] = t.b.x;
    out[offset + 4] = t.b.y;
    out[offset + 5] = t.b.z;
    out[offset + 6] = t.c.x;
    out[offset + 7] = t.c.y;
    out[offset + 8] = t.c.z;
    return out;
  }

  /** Reads `(a, b, c)` components from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    aXs: ArrayLike<number>,
    aYs: ArrayLike<number>,
    aZs: ArrayLike<number>,
    bXs: ArrayLike<number>,
    bYs: ArrayLike<number>,
    bZs: ArrayLike<number>,
    cXs: ArrayLike<number>,
    cYs: ArrayLike<number>,
    cZs: ArrayLike<number>,
    index: number,
    out = new Triangle3D(),
  ): Triangle3D {
    return out.fromSoA(aXs, aYs, aZs, bXs, bYs, bZs, cXs, cYs, cZs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Flips `tri`'s winding into `out`. */
  static flip(tri: ReadonlyTriangle3D, out = new Triangle3D()): Triangle3D {
    return out.copy(tri).flip();
  }

  /** Translates `tri` by `offset` into `out`. */
  static translate(
    tri: ReadonlyTriangle3D,
    offset: ReadonlyVec3,
    out = new Triangle3D(),
  ): Triangle3D {
    return out.copy(tri).translate(offset);
  }

  /** Scales `tri` around its centroid by `factor` into `out`. */
  static scale(tri: ReadonlyTriangle3D, factor: number, out = new Triangle3D()): Triangle3D {
    return out.copy(tri).scale(factor);
  }

  /** Transforms `tri` by a 3D TRS transform `t` into `out`. */
  static transformByTransform3D(
    tri: ReadonlyTriangle3D,
    t: ReadonlyTransform3D,
    out = new Triangle3D(),
  ): Triangle3D {
    return out.copy(tri).transformByTransform3D(t);
  }

  /** Transforms `tri` by a 3D affine `Mat4` `m` into `out`. */
  static transformByMat4(
    tri: ReadonlyTriangle3D,
    m: ReadonlyMat4,
    out = new Triangle3D(),
  ): Triangle3D {
    return out.copy(tri).transformByMat4(m);
  }

  /** Linearly interpolates between `t1` and `t2` by factor `t` into `out`. */
  static lerp(
    t1: ReadonlyTriangle3D,
    t2: ReadonlyTriangle3D,
    t: number,
    out = new Triangle3D(),
  ): Triangle3D {
    const ax = t1.a.x;
    const ay = t1.a.y;
    const az = t1.a.z;
    const bx = t1.b.x;
    const by = t1.b.y;
    const bz = t1.b.z;
    const cx = t1.c.x;
    const cy = t1.c.y;
    const cz = t1.c.z;
    out.a.x = ax + (t2.a.x - ax) * t;
    out.a.y = ay + (t2.a.y - ay) * t;
    out.a.z = az + (t2.a.z - az) * t;
    out.b.x = bx + (t2.b.x - bx) * t;
    out.b.y = by + (t2.b.y - by) * t;
    out.b.z = bz + (t2.b.z - bz) * t;
    out.c.x = cx + (t2.c.x - cx) * t;
    out.c.y = cy + (t2.c.y - cy) * t;
    out.c.z = cz + (t2.c.z - cz) * t;
    return out;
  }

  /** Writes the centroid of `tri` into `out`. */
  static getMidpoint(tri: ReadonlyTriangle3D, out = new Vec3()): Vec3 {
    return out.set(
      (tri.a.x + tri.b.x + tri.c.x) * ONE_THIRD,
      (tri.a.y + tri.b.y + tri.c.y) * ONE_THIRD,
      (tri.a.z + tri.b.z + tri.c.z) * ONE_THIRD,
    );
  }

  /** Writes the unit front-face normal `normalize((b - a) × (c - a))` of `tri` into `out`. */
  static getNormal(tri: ReadonlyTriangle3D, out = new Vec3()): Vec3 {
    const abx = tri.b.x - tri.a.x;
    const aby = tri.b.y - tri.a.y;
    const abz = tri.b.z - tri.a.z;
    const acx = tri.c.x - tri.a.x;
    const acy = tri.c.y - tri.a.y;
    const acz = tri.c.z - tri.a.z;
    const nx = aby * acz - abz * acy;
    const ny = abz * acx - abx * acz;
    const nz = abx * acy - aby * acx;
    const len = Math.hypot(nx, ny, nz);
    if (len === 0) {
      return out.set(0, 0, 0);
    }
    const invLen = 1 / len;
    return out.set(nx * invLen, ny * invLen, nz * invLen);
  }

  /** Writes the plane containing `tri` into `out`. */
  static getPlane(tri: ReadonlyTriangle3D, out = new Plane()): Plane {
    return out.fromCoplanarPoints(tri.a, tri.b, tri.c);
  }

  /** Computes the barycentric coordinates `(u, v, w)` of `p` projected onto `tri`'s plane into `out`. */
  static getBarycoord(tri: ReadonlyTriangle3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const v0x = tri.c.x - tri.a.x;
    const v0y = tri.c.y - tri.a.y;
    const v0z = tri.c.z - tri.a.z;
    const v1x = tri.b.x - tri.a.x;
    const v1y = tri.b.y - tri.a.y;
    const v1z = tri.b.z - tri.a.z;
    const v2x = p.x - tri.a.x;
    const v2y = p.y - tri.a.y;
    const v2z = p.z - tri.a.z;

    const dot00 = v0x * v0x + v0y * v0y + v0z * v0z;
    const dot01 = v0x * v1x + v0y * v1y + v0z * v1z;
    const dot02 = v0x * v2x + v0y * v2y + v0z * v2z;
    const dot11 = v1x * v1x + v1y * v1y + v1z * v1z;
    const dot12 = v1x * v2x + v1y * v2y + v1z * v2z;

    const denom = dot00 * dot11 - dot01 * dot01;
    if (denom === 0) {
      return out.set(0, 0, 0);
    }
    const invDenom = 1 / denom;
    const w = (dot11 * dot02 - dot01 * dot12) * invDenom;
    const v = (dot00 * dot12 - dot01 * dot02) * invDenom;
    return out.set(1 - v - w, v, w);
  }

  /** Writes the closest point on `tri` to `p` into `out` (Ericson, Real-Time Collision Detection). */
  static closestPointToPoint(tri: ReadonlyTriangle3D, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    closestPointOnTriangle3DCoords(
      p.x,
      p.y,
      p.z,
      tri.a.x,
      tri.a.y,
      tri.a.z,
      tri.b.x,
      tri.b.y,
      tri.b.z,
      tri.c.x,
      tri.c.y,
      tri.c.z,
      out,
    );
    return out;
  }

  /** Writes the farthest vertex of `tri` in `direction` (convex support point) into `out`. */
  static getSupport(tri: ReadonlyTriangle3D, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    const da = tri.a.x * dx + tri.a.y * dy + tri.a.z * dz;
    const db = tri.b.x * dx + tri.b.y * dy + tri.b.z * dz;
    const dc = tri.c.x * dx + tri.c.y * dy + tri.c.z * dz;
    if (da >= db && da >= dc) {
      return out.set(tri.a.x, tri.a.y, tri.a.z);
    }
    if (db >= dc) {
      return out.set(tri.b.x, tri.b.y, tri.b.z);
    }
    return out.set(tri.c.x, tri.c.y, tri.c.z);
  }

  /** Writes the tight axis-aligned bounding `AABB3D` of `tri` into `out`. */
  static getBounds(tri: ReadonlyTriangle3D, out = new AABB3D()): AABB3D {
    out.min.set(
      Math.min(tri.a.x, tri.b.x, tri.c.x),
      Math.min(tri.a.y, tri.b.y, tri.c.y),
      Math.min(tri.a.z, tri.b.z, tri.c.z),
    );
    out.max.set(
      Math.max(tri.a.x, tri.b.x, tri.c.x),
      Math.max(tri.a.y, tri.b.y, tri.c.y),
      Math.max(tri.a.z, tri.b.z, tri.c.z),
    );
    return out;
  }

  //////// Static scalar & query operations

  /** Returns the area of `tri`. */
  static area(tri: ReadonlyTriangle3D): number {
    const abx = tri.b.x - tri.a.x;
    const aby = tri.b.y - tri.a.y;
    const abz = tri.b.z - tri.a.z;
    const acx = tri.c.x - tri.a.x;
    const acy = tri.c.y - tri.a.y;
    const acz = tri.c.z - tri.a.z;
    const cx = aby * acz - abz * acy;
    const cy = abz * acx - abx * acz;
    const cz = abx * acy - aby * acx;
    return 0.5 * Math.hypot(cx, cy, cz);
  }

  /** Returns the perimeter of `tri`. */
  static perimeter(tri: ReadonlyTriangle3D): number {
    return (
      Math.hypot(tri.b.x - tri.a.x, tri.b.y - tri.a.y, tri.b.z - tri.a.z) +
      Math.hypot(tri.c.x - tri.b.x, tri.c.y - tri.b.y, tri.c.z - tri.b.z) +
      Math.hypot(tri.a.x - tri.c.x, tri.a.y - tri.c.y, tri.a.z - tri.c.z)
    );
  }

  /** Returns the Euclidean distance from `tri` to `p`. */
  static distanceToPoint(tri: ReadonlyTriangle3D, p: ReadonlyVec3): number {
    return Math.sqrt(
      closestPointOnTriangle3DCoords(
        p.x,
        p.y,
        p.z,
        tri.a.x,
        tri.a.y,
        tri.a.z,
        tri.b.x,
        tri.b.y,
        tri.b.z,
        tri.c.x,
        tri.c.y,
        tri.c.z,
        null,
      ),
    );
  }

  /** Returns the squared Euclidean distance from `tri` to `p`. */
  static distanceToPointSq(tri: ReadonlyTriangle3D, p: ReadonlyVec3): number {
    return closestPointOnTriangle3DCoords(
      p.x,
      p.y,
      p.z,
      tri.a.x,
      tri.a.y,
      tri.a.z,
      tri.b.x,
      tri.b.y,
      tri.b.z,
      tri.c.x,
      tri.c.y,
      tri.c.z,
      null,
    );
  }

  /** Returns `true` if `t1` strictly equals `t2`. */
  static equals(t1: ReadonlyTriangle3D, t2: ReadonlyTriangle3D): boolean {
    return (
      t1.a.x === t2.a.x &&
      t1.a.y === t2.a.y &&
      t1.a.z === t2.a.z &&
      t1.b.x === t2.b.x &&
      t1.b.y === t2.b.y &&
      t1.b.z === t2.b.z &&
      t1.c.x === t2.c.x &&
      t1.c.y === t2.c.y &&
      t1.c.z === t2.c.z
    );
  }

  /** Returns `true` if all vertices of `t1` and `t2` are within `epsilon`. */
  static approxEquals(
    t1: ReadonlyTriangle3D,
    t2: ReadonlyTriangle3D,
    epsilon = Triangle3D.EPSILON,
  ): boolean {
    return (
      Math.abs(t1.a.x - t2.a.x) <= epsilon &&
      Math.abs(t1.a.y - t2.a.y) <= epsilon &&
      Math.abs(t1.a.z - t2.a.z) <= epsilon &&
      Math.abs(t1.b.x - t2.b.x) <= epsilon &&
      Math.abs(t1.b.y - t2.b.y) <= epsilon &&
      Math.abs(t1.b.z - t2.b.z) <= epsilon &&
      Math.abs(t1.c.x - t2.c.x) <= epsilon &&
      Math.abs(t1.c.y - t2.c.y) <= epsilon &&
      Math.abs(t1.c.z - t2.c.z) <= epsilon
    );
  }
}
