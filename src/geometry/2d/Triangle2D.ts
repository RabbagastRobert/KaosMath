import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import { Vec3 } from "../../linear/Vec3.js";
import { AABB2D } from "./AABB2D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D triangle-like object with vertices `a`, `b`, and `c`. */
export interface Triangle2DLike {
  a: Vec2Like;
  b: Vec2Like;
  c: Vec2Like;
}

/** A read-only 2D triangle-like object with vertices `a`, `b`, and `c`. */
export interface ReadonlyTriangle2D {
  readonly a: ReadonlyVec2;
  readonly b: ReadonlyVec2;
  readonly c: ReadonlyVec2;
}

const ONE_THIRD = 1 / 3;

/**
 * 2D triangle defined by vertices `a`, `b`, and `c` (Y-up; counter-clockwise winding has positive signed area).
 */
export class Triangle2D implements Triangle2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 6;

  /** Frozen degenerate triangle at the origin (`a = b = c = (0, 0)`). */
  static readonly ZERO: ReadonlyTriangle2D = /* @__PURE__ */ (() => {
    const t = new Triangle2D();
    Object.freeze(t.a);
    Object.freeze(t.b);
    Object.freeze(t.c);
    return Object.freeze(t);
  })();

  /** Frozen unit right triangle (`a = (0, 0)`, `b = (1, 0)`, `c = (0, 1)`, CCW). */
  static readonly UNIT: ReadonlyTriangle2D = /* @__PURE__ */ (() => {
    const t = new Triangle2D({ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 0, y: 1 });
    Object.freeze(t.a);
    Object.freeze(t.b);
    Object.freeze(t.c);
    return Object.freeze(t);
  })();

  //////// Properties

  readonly a: Vec2;
  readonly b: Vec2;
  readonly c: Vec2;

  //////// Constructor

  /**
   * Creates a new 2D triangle.
   * Defaults to `a = (0, 0)`, `b = (0, 0)`, `c = (0, 0)`.
   */
  constructor(a?: ReadonlyVec2, b?: ReadonlyVec2, c?: ReadonlyVec2) {
    this.a = a ? new Vec2(a.x, a.y) : new Vec2(0, 0);
    this.b = b ? new Vec2(b.x, b.y) : new Vec2(0, 0);
    this.c = c ? new Vec2(c.x, c.y) : new Vec2(0, 0);
  }

  //////// Public methods

  /** Sets vertices `a`, `b`, and `c`. */
  set(a: ReadonlyVec2, b: ReadonlyVec2, c: ReadonlyVec2): this {
    this.a.set(a.x, a.y);
    this.b.set(b.x, b.y);
    this.c.set(c.x, c.y);
    return this;
  }

  /** Sets vertex `a` components. */
  setA(x: number, y: number): this {
    this.a.set(x, y);
    return this;
  }

  /** Copies vertex `a` from `v`. */
  setAVec(v: ReadonlyVec2): this {
    this.a.copy(v);
    return this;
  }

  /** Sets vertex `b` components. */
  setB(x: number, y: number): this {
    this.b.set(x, y);
    return this;
  }

  /** Copies vertex `b` from `v`. */
  setBVec(v: ReadonlyVec2): this {
    this.b.copy(v);
    return this;
  }

  /** Sets vertex `c` components. */
  setC(x: number, y: number): this {
    this.c.set(x, y);
    return this;
  }

  /** Copies vertex `c` from `v`. */
  setCVec(v: ReadonlyVec2): this {
    this.c.copy(v);
    return this;
  }

  /** Resets all vertices to `(0, 0)`. */
  zero(): this {
    this.a.set(0, 0);
    this.b.set(0, 0);
    this.c.set(0, 0);
    return this;
  }

  /** Copies vertices `a`, `b`, and `c` from `tri`. */
  copy(tri: ReadonlyTriangle2D): this {
    this.a.set(tri.a.x, tri.a.y);
    this.b.set(tri.b.x, tri.b.y);
    this.c.set(tri.c.x, tri.c.y);
    return this;
  }

  /** Returns a new `Triangle2D` with the same vertices. */
  clone(): Triangle2D {
    return new Triangle2D(this.a, this.b, this.c);
  }

  /** Reads `[ax, ay, bx, by, cx, cy]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.a.set(array[offset], array[offset + 1]);
    this.b.set(array[offset + 2], array[offset + 3]);
    this.c.set(array[offset + 4], array[offset + 5]);
    return this;
  }

  /** Writes `[ax, ay, bx, by, cx, cy]` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  toArray(): [number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.a.x, this.a.y, this.b.x, this.b.y, this.c.x, this.c.y];
    }
    out[offset] = this.a.x;
    out[offset + 1] = this.a.y;
    out[offset + 2] = this.b.x;
    out[offset + 3] = this.b.y;
    out[offset + 4] = this.c.x;
    out[offset + 5] = this.c.y;
    return out;
  }

  /** Reads `(a.x, a.y, b.x, b.y, c.x, c.y)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    aXs: ArrayLike<number>,
    aYs: ArrayLike<number>,
    bXs: ArrayLike<number>,
    bYs: ArrayLike<number>,
    cXs: ArrayLike<number>,
    cYs: ArrayLike<number>,
    index: number,
  ): this {
    this.a.set(aXs[index], aYs[index]);
    this.b.set(bXs[index], bYs[index]);
    this.c.set(cXs[index], cYs[index]);
    return this;
  }

  /** Writes `(a.x, a.y, b.x, b.y, c.x, c.y)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    aXs: MutableArrayLike<number>,
    aYs: MutableArrayLike<number>,
    bXs: MutableArrayLike<number>,
    bYs: MutableArrayLike<number>,
    cXs: MutableArrayLike<number>,
    cYs: MutableArrayLike<number>,
    index: number,
  ): this {
    aXs[index] = this.a.x;
    aYs[index] = this.a.y;
    bXs[index] = this.b.x;
    bYs[index] = this.b.y;
    cXs[index] = this.c.x;
    cYs[index] = this.c.y;
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the signed area of this triangle (positive for CCW winding, negative for CW). */
  signedArea(): number {
    return (
      0.5 *
      ((this.b.x - this.a.x) * (this.c.y - this.a.y) -
        (this.b.y - this.a.y) * (this.c.x - this.a.x))
    );
  }

  /** Returns the unsigned area of this triangle. */
  area(): number {
    return Math.abs(this.signedArea());
  }

  /** Returns the perimeter of this triangle. */
  perimeter(): number {
    return (
      Math.hypot(this.b.x - this.a.x, this.b.y - this.a.y) +
      Math.hypot(this.c.x - this.b.x, this.c.y - this.b.y) +
      Math.hypot(this.a.x - this.c.x, this.a.y - this.c.y)
    );
  }

  /** Returns `true` if vertices `a`, `b`, `c` are wound counter-clockwise (`signedArea() > 0`). */
  isCCW(): boolean {
    return this.signedArea() > 0;
  }

  /** Writes the centroid `(a + b + c) / 3` into `out`. */
  getMidpoint(out = new Vec2()): Vec2 {
    return out.set(
      (this.a.x + this.b.x + this.c.x) * ONE_THIRD,
      (this.a.y + this.b.y + this.c.y) * ONE_THIRD,
    );
  }

  /**
   * Computes the barycentric coordinates `(u, v, w)` of `p` with respect to `(a, b, c)` into `out`,
   * such that `p = u * a + v * b + w * c` and `u + v + w = 1`.
   * Writes `(0, 0, 0)` if this triangle is degenerate (collinear or zero-area).
   */
  getBarycoord(p: ReadonlyVec2, out = new Vec3()): Vec3 {
    return Triangle2D.getBarycoord(this, p, out);
  }

  //////// Transformations (in-place)

  /** Swaps `b` and `c`, flipping the winding order. */
  flip(): this {
    const bx = this.b.x;
    const by = this.b.y;
    this.b.set(this.c.x, this.c.y);
    this.c.set(bx, by);
    return this;
  }

  /** Translates all vertices by `offset`. */
  translate(offset: ReadonlyVec2): this {
    this.a.x += offset.x;
    this.a.y += offset.y;
    this.b.x += offset.x;
    this.b.y += offset.y;
    this.c.x += offset.x;
    this.c.y += offset.y;
    return this;
  }

  /** Scales this triangle around its centroid by `factor`. */
  scale(factor: number): this {
    const cx = (this.a.x + this.b.x + this.c.x) * ONE_THIRD;
    const cy = (this.a.y + this.b.y + this.c.y) * ONE_THIRD;
    this.a.set(cx + (this.a.x - cx) * factor, cy + (this.a.y - cy) * factor);
    this.b.set(cx + (this.b.x - cx) * factor, cy + (this.b.y - cy) * factor);
    this.c.set(cx + (this.c.x - cx) * factor, cy + (this.c.y - cy) * factor);
    return this;
  }

  /** Transforms all vertices by a 2D TRS transform `t`. */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    const cos = Math.cos(t.rotation);
    const sin = Math.sin(t.rotation);

    const ax = this.a.x * t.scale.x;
    const ay = this.a.y * t.scale.y;
    this.a.x = ax * cos - ay * sin + t.position.x;
    this.a.y = ax * sin + ay * cos + t.position.y;

    const bx = this.b.x * t.scale.x;
    const by = this.b.y * t.scale.y;
    this.b.x = bx * cos - by * sin + t.position.x;
    this.b.y = bx * sin + by * cos + t.position.y;

    const cx = this.c.x * t.scale.x;
    const cy = this.c.y * t.scale.y;
    this.c.x = cx * cos - cy * sin + t.position.x;
    this.c.y = cx * sin + cy * cos + t.position.y;
    return this;
  }

  /** Transforms all vertices by a 2D affine 3x3 column-major matrix `m`. */
  transformByMat3(m: ReadonlyMat3): this {
    const ax = this.a.x;
    const ay = this.a.y;
    this.a.x = m.m00 * ax + m.m01 * ay + m.m02;
    this.a.y = m.m10 * ax + m.m11 * ay + m.m12;

    const bx = this.b.x;
    const by = this.b.y;
    this.b.x = m.m00 * bx + m.m01 * by + m.m02;
    this.b.y = m.m10 * bx + m.m11 * by + m.m12;

    const cx = this.c.x;
    const cy = this.c.y;
    this.c.x = m.m00 * cx + m.m01 * cy + m.m02;
    this.c.y = m.m10 * cx + m.m11 * cy + m.m12;
    return this;
  }

  /** Linearly interpolates vertices `a`, `b`, `c` toward `tri` by factor `t`. */
  lerp(tri: ReadonlyTriangle2D, t: number): this {
    this.a.x += (tri.a.x - this.a.x) * t;
    this.a.y += (tri.a.y - this.a.y) * t;
    this.b.x += (tri.b.x - this.b.x) * t;
    this.b.y += (tri.b.y - this.b.y) * t;
    this.c.x += (tri.c.x - this.c.x) * t;
    this.c.y += (tri.c.y - this.c.y) * t;
    return this;
  }

  //////// Spatial queries

  /** Writes the closest point on or inside this triangle to `p` into `out`. */
  closestPointToPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Triangle2D.closestPointToPoint(this, p, out);
  }

  /** Returns the Euclidean distance from this triangle to `p` (`0` if inside or on the boundary). */
  distanceToPoint(p: ReadonlyVec2): number {
    return Triangle2D.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return Triangle2D.distanceToPointSq(this, p);
  }

  /**
   * Returns the signed Euclidean distance from this triangle's boundary to `p`:
   * negative inside, `0` on the boundary, positive outside.
   */
  signedDistanceToPoint(p: ReadonlyVec2): number {
    return Triangle2D.signedDistanceToPoint(this, p);
  }

  /** Writes the farthest vertex of this triangle in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Triangle2D.getSupport(this, direction, out);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of this triangle into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return Triangle2D.getBounds(this, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this triangle strictly equals `tri`. */
  equals(tri: ReadonlyTriangle2D): boolean {
    return (
      this.a.x === tri.a.x &&
      this.a.y === tri.a.y &&
      this.b.x === tri.b.x &&
      this.b.y === tri.b.y &&
      this.c.x === tri.c.x &&
      this.c.y === tri.c.y
    );
  }

  /** Returns `true` if all vertices are within `epsilon` of `tri`. */
  approxEquals(tri: ReadonlyTriangle2D, epsilon = Triangle2D.EPSILON): boolean {
    return (
      Math.abs(this.a.x - tri.a.x) <= epsilon &&
      Math.abs(this.a.y - tri.a.y) <= epsilon &&
      Math.abs(this.b.x - tri.b.x) <= epsilon &&
      Math.abs(this.b.y - tri.b.y) <= epsilon &&
      Math.abs(this.c.x - tri.c.x) <= epsilon &&
      Math.abs(this.c.y - tri.c.y) <= epsilon
    );
  }

  /** Returns `true` if all vertex components are finite numbers. */
  isFinite(): boolean {
    return this.a.isFinite() && this.b.isFinite() && this.c.isFinite();
  }

  toString(): string {
    return `Triangle2D(a=(${this.a.x}, ${this.a.y}), b=(${this.b.x}, ${this.b.y}), c=(${this.c.x}, ${this.c.y}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `tri` into `out`. */
  static from(tri: ReadonlyTriangle2D, out = new Triangle2D()): Triangle2D {
    return out.copy(tri);
  }

  /** Reads `[ax, ay, bx, by, cx, cy]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Triangle2D()): Triangle2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[ax, ay, bx, by, cx, cy]` of `t` into an interleaved array/TypedArray starting at `offset`, or returns a new 6-element tuple. */
  static toArray(t: ReadonlyTriangle2D): [number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    t: ReadonlyTriangle2D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    t: ReadonlyTriangle2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [t.a.x, t.a.y, t.b.x, t.b.y, t.c.x, t.c.y];
    }
    out[offset] = t.a.x;
    out[offset + 1] = t.a.y;
    out[offset + 2] = t.b.x;
    out[offset + 3] = t.b.y;
    out[offset + 4] = t.c.x;
    out[offset + 5] = t.c.y;
    return out;
  }

  /** Reads `(a.x, a.y, b.x, b.y, c.x, c.y)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    aXs: ArrayLike<number>,
    aYs: ArrayLike<number>,
    bXs: ArrayLike<number>,
    bYs: ArrayLike<number>,
    cXs: ArrayLike<number>,
    cYs: ArrayLike<number>,
    index: number,
    out = new Triangle2D(),
  ): Triangle2D {
    return out.fromSoA(aXs, aYs, bXs, bYs, cXs, cYs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Flips `tri`'s winding into `out`. */
  static flip(tri: ReadonlyTriangle2D, out = new Triangle2D()): Triangle2D {
    return out.copy(tri).flip();
  }

  /** Translates `tri` by `offset` into `out`. */
  static translate(
    tri: ReadonlyTriangle2D,
    offset: ReadonlyVec2,
    out = new Triangle2D(),
  ): Triangle2D {
    return out.copy(tri).translate(offset);
  }

  /** Scales `tri` around its centroid by `factor` into `out`. */
  static scale(tri: ReadonlyTriangle2D, factor: number, out = new Triangle2D()): Triangle2D {
    return out.copy(tri).scale(factor);
  }

  /** Transforms `tri` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    tri: ReadonlyTriangle2D,
    t: ReadonlyTransform2D,
    out = new Triangle2D(),
  ): Triangle2D {
    return out.copy(tri).transformByTransform2D(t);
  }

  /** Transforms `tri` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(
    tri: ReadonlyTriangle2D,
    m: ReadonlyMat3,
    out = new Triangle2D(),
  ): Triangle2D {
    return out.copy(tri).transformByMat3(m);
  }

  /** Linearly interpolates between `t1` and `t2` by factor `t` into `out`. */
  static lerp(
    t1: ReadonlyTriangle2D,
    t2: ReadonlyTriangle2D,
    t: number,
    out = new Triangle2D(),
  ): Triangle2D {
    const ax = t1.a.x;
    const ay = t1.a.y;
    const bx = t1.b.x;
    const by = t1.b.y;
    const cx = t1.c.x;
    const cy = t1.c.y;
    out.a.x = ax + (t2.a.x - ax) * t;
    out.a.y = ay + (t2.a.y - ay) * t;
    out.b.x = bx + (t2.b.x - bx) * t;
    out.b.y = by + (t2.b.y - by) * t;
    out.c.x = cx + (t2.c.x - cx) * t;
    out.c.y = cy + (t2.c.y - cy) * t;
    return out;
  }

  /** Writes the centroid of `tri` into `out`. */
  static getMidpoint(tri: ReadonlyTriangle2D, out = new Vec2()): Vec2 {
    return out.set(
      (tri.a.x + tri.b.x + tri.c.x) * ONE_THIRD,
      (tri.a.y + tri.b.y + tri.c.y) * ONE_THIRD,
    );
  }

  /** Computes the barycentric coordinates `(u, v, w)` of `p` relative to `tri` into `out`. */
  static getBarycoord(tri: ReadonlyTriangle2D, p: ReadonlyVec2, out = new Vec3()): Vec3 {
    const v0x = tri.b.x - tri.a.x;
    const v0y = tri.b.y - tri.a.y;
    const v1x = tri.c.x - tri.a.x;
    const v1y = tri.c.y - tri.a.y;
    const denom = v0x * v1y - v0y * v1x;
    if (denom === 0) {
      return out.set(0, 0, 0);
    }
    const v2x = p.x - tri.a.x;
    const v2y = p.y - tri.a.y;
    const invDenom = 1 / denom;
    const v = (v2x * v1y - v2y * v1x) * invDenom;
    const w = (v0x * v2y - v0y * v2x) * invDenom;
    return out.set(1 - v - w, v, w);
  }

  /** Writes the closest point on or inside `tri` to `p` into `out`. */
  static closestPointToPoint(tri: ReadonlyTriangle2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    const ax = tri.a.x;
    const ay = tri.a.y;
    const bx = tri.b.x;
    const by = tri.b.y;
    const cx = tri.c.x;
    const cy = tri.c.y;

    const abx = bx - ax;
    const aby = by - ay;
    const acx = cx - ax;
    const acy = cy - ay;
    const apx = p.x - ax;
    const apy = p.y - ay;

    // Vertex region outside A
    const d1 = abx * apx + aby * apy;
    const d2 = acx * apx + acy * apy;
    if (d1 <= 0 && d2 <= 0) {
      return out.set(ax, ay);
    }

    // Vertex region outside B
    const bpx = p.x - bx;
    const bpy = p.y - by;
    const d3 = abx * bpx + aby * bpy;
    const d4 = acx * bpx + acy * bpy;
    if (d3 >= 0 && d4 <= d3) {
      return out.set(bx, by);
    }

    // Edge region of AB
    const vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) {
      const denom = d1 - d3;
      const v = denom !== 0 ? d1 / denom : 0;
      return out.set(ax + abx * v, ay + aby * v);
    }

    // Vertex region outside C
    const cpx = p.x - cx;
    const cpy = p.y - cy;
    const d5 = abx * cpx + aby * cpy;
    const d6 = acx * cpx + acy * cpy;
    if (d6 >= 0 && d5 <= d6) {
      return out.set(cx, cy);
    }

    // Edge region of AC
    const vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) {
      const denom = d2 - d6;
      const w = denom !== 0 ? d2 / denom : 0;
      return out.set(ax + acx * w, ay + acy * w);
    }

    // Edge region of BC
    const va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
      const denom = d4 - d3 + (d5 - d6);
      const w = denom !== 0 ? (d4 - d3) / denom : 0;
      return out.set(bx + (cx - bx) * w, by + (cy - by) * w);
    }

    // Inside face region
    return out.set(p.x, p.y);
  }

  /** Writes the farthest vertex of `tri` in `direction` (convex support point) into `out`. */
  static getSupport(tri: ReadonlyTriangle2D, direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    const dx = direction.x;
    const dy = direction.y;
    const da = tri.a.x * dx + tri.a.y * dy;
    const db = tri.b.x * dx + tri.b.y * dy;
    const dc = tri.c.x * dx + tri.c.y * dy;
    if (da >= db && da >= dc) {
      return out.set(tri.a.x, tri.a.y);
    }
    if (db >= dc) {
      return out.set(tri.b.x, tri.b.y);
    }
    return out.set(tri.c.x, tri.c.y);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of `tri` into `out`. */
  static getBounds(tri: ReadonlyTriangle2D, out = new AABB2D()): AABB2D {
    out.min.set(Math.min(tri.a.x, tri.b.x, tri.c.x), Math.min(tri.a.y, tri.b.y, tri.c.y));
    out.max.set(Math.max(tri.a.x, tri.b.x, tri.c.x), Math.max(tri.a.y, tri.b.y, tri.c.y));
    return out;
  }

  //////// Static scalar & query operations

  /** Returns the signed area of `tri` (positive for CCW winding). */
  static signedArea(tri: ReadonlyTriangle2D): number {
    return (
      0.5 * ((tri.b.x - tri.a.x) * (tri.c.y - tri.a.y) - (tri.b.y - tri.a.y) * (tri.c.x - tri.a.x))
    );
  }

  /** Returns the unsigned area of `tri`. */
  static area(tri: ReadonlyTriangle2D): number {
    return Math.abs(Triangle2D.signedArea(tri));
  }

  /** Returns the perimeter of `tri`. */
  static perimeter(tri: ReadonlyTriangle2D): number {
    return (
      Math.hypot(tri.b.x - tri.a.x, tri.b.y - tri.a.y) +
      Math.hypot(tri.c.x - tri.b.x, tri.c.y - tri.b.y) +
      Math.hypot(tri.a.x - tri.c.x, tri.a.y - tri.c.y)
    );
  }

  /** Returns `true` if `tri` is wound counter-clockwise (`signedArea(tri) > 0`). */
  static isCCW(tri: ReadonlyTriangle2D): boolean {
    return Triangle2D.signedArea(tri) > 0;
  }

  /** Returns the Euclidean distance from `tri` to `p` (`0` if inside or on the boundary). */
  static distanceToPoint(tri: ReadonlyTriangle2D, p: ReadonlyVec2): number {
    return Math.max(0, Triangle2D.signedDistanceToPoint(tri, p));
  }

  /** Returns the squared Euclidean distance from `tri` to `p` (`0` if inside or on the boundary). */
  static distanceToPointSq(tri: ReadonlyTriangle2D, p: ReadonlyVec2): number {
    const e0x = tri.b.x - tri.a.x;
    const e0y = tri.b.y - tri.a.y;
    const e1x = tri.c.x - tri.b.x;
    const e1y = tri.c.y - tri.b.y;
    const e2x = tri.a.x - tri.c.x;
    const e2y = tri.a.y - tri.c.y;

    const v0x = p.x - tri.a.x;
    const v0y = p.y - tri.a.y;
    const v1x = p.x - tri.b.x;
    const v1y = p.y - tri.b.y;
    const v2x = p.x - tri.c.x;
    const v2y = p.y - tri.c.y;

    const s = Math.sign(e0x * e2y - e0y * e2x);
    if (
      s !== 0 &&
      s * (v0x * e0y - v0y * e0x) >= 0 &&
      s * (v1x * e1y - v1y * e1x) >= 0 &&
      s * (v2x * e2y - v2y * e2x) >= 0
    ) {
      return 0;
    }

    const e0LenSq = e0x * e0x + e0y * e0y;
    const t0 = e0LenSq !== 0 ? Math.max(0, Math.min(1, (v0x * e0x + v0y * e0y) / e0LenSq)) : 0;
    const pq0x = v0x - e0x * t0;
    const pq0y = v0y - e0y * t0;

    const e1LenSq = e1x * e1x + e1y * e1y;
    const t1 = e1LenSq !== 0 ? Math.max(0, Math.min(1, (v1x * e1x + v1y * e1y) / e1LenSq)) : 0;
    const pq1x = v1x - e1x * t1;
    const pq1y = v1y - e1y * t1;

    const e2LenSq = e2x * e2x + e2y * e2y;
    const t2 = e2LenSq !== 0 ? Math.max(0, Math.min(1, (v2x * e2x + v2y * e2y) / e2LenSq)) : 0;
    const pq2x = v2x - e2x * t2;
    const pq2y = v2y - e2y * t2;

    return Math.min(
      pq0x * pq0x + pq0y * pq0y,
      pq1x * pq1x + pq1y * pq1y,
      pq2x * pq2x + pq2y * pq2y,
    );
  }

  /**
   * Returns the signed Euclidean distance from `tri`'s boundary to `p`:
   * negative inside, `0` on the boundary, positive outside.
   */
  static signedDistanceToPoint(tri: ReadonlyTriangle2D, p: ReadonlyVec2): number {
    const e0x = tri.b.x - tri.a.x;
    const e0y = tri.b.y - tri.a.y;
    const e1x = tri.c.x - tri.b.x;
    const e1y = tri.c.y - tri.b.y;
    const e2x = tri.a.x - tri.c.x;
    const e2y = tri.a.y - tri.c.y;

    const v0x = p.x - tri.a.x;
    const v0y = p.y - tri.a.y;
    const v1x = p.x - tri.b.x;
    const v1y = p.y - tri.b.y;
    const v2x = p.x - tri.c.x;
    const v2y = p.y - tri.c.y;

    const e0LenSq = e0x * e0x + e0y * e0y;
    const t0 = e0LenSq !== 0 ? Math.max(0, Math.min(1, (v0x * e0x + v0y * e0y) / e0LenSq)) : 0;
    const pq0x = v0x - e0x * t0;
    const pq0y = v0y - e0y * t0;

    const e1LenSq = e1x * e1x + e1y * e1y;
    const t1 = e1LenSq !== 0 ? Math.max(0, Math.min(1, (v1x * e1x + v1y * e1y) / e1LenSq)) : 0;
    const pq1x = v1x - e1x * t1;
    const pq1y = v1y - e1y * t1;

    const e2LenSq = e2x * e2x + e2y * e2y;
    const t2 = e2LenSq !== 0 ? Math.max(0, Math.min(1, (v2x * e2x + v2y * e2y) / e2LenSq)) : 0;
    const pq2x = v2x - e2x * t2;
    const pq2y = v2y - e2y * t2;

    const minDistSq = Math.min(
      pq0x * pq0x + pq0y * pq0y,
      pq1x * pq1x + pq1y * pq1y,
      pq2x * pq2x + pq2y * pq2y,
    );
    const dist = Math.sqrt(minDistSq);
    if (dist === 0) {
      return 0;
    }

    const s = Math.sign(e0x * e2y - e0y * e2x);
    if (s === 0) {
      return dist;
    }
    const c0 = s * (v0x * e0y - v0y * e0x);
    const c1 = s * (v1x * e1y - v1y * e1x);
    const c2 = s * (v2x * e2y - v2y * e2x);
    return c0 >= 0 && c1 >= 0 && c2 >= 0 ? -dist : dist;
  }

  /** Returns `true` if `t1` strictly equals `t2`. */
  static equals(t1: ReadonlyTriangle2D, t2: ReadonlyTriangle2D): boolean {
    return (
      t1.a.x === t2.a.x &&
      t1.a.y === t2.a.y &&
      t1.b.x === t2.b.x &&
      t1.b.y === t2.b.y &&
      t1.c.x === t2.c.x &&
      t1.c.y === t2.c.y
    );
  }

  /** Returns `true` if all vertices of `t1` and `t2` are within `epsilon`. */
  static approxEquals(
    t1: ReadonlyTriangle2D,
    t2: ReadonlyTriangle2D,
    epsilon = Triangle2D.EPSILON,
  ): boolean {
    return (
      Math.abs(t1.a.x - t2.a.x) <= epsilon &&
      Math.abs(t1.a.y - t2.a.y) <= epsilon &&
      Math.abs(t1.b.x - t2.b.x) <= epsilon &&
      Math.abs(t1.b.y - t2.b.y) <= epsilon &&
      Math.abs(t1.c.x - t2.c.x) <= epsilon &&
      Math.abs(t1.c.y - t2.c.y) <= epsilon
    );
  }
}
