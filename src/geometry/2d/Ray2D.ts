import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D ray-like object with `origin` and `direction`. */
export interface Ray2DLike {
  origin: Vec2Like;
  direction: Vec2Like;
}

/** A read-only 2D ray-like object with `origin` and `direction`. */
export interface ReadonlyRay2D {
  readonly origin: ReadonlyVec2;
  readonly direction: ReadonlyVec2;
}

/**
 * 2D semi-infinite ray defined by an `origin` point and a `direction` vector (`origin + direction * t`, `t >= 0`).
 *
 * Most distance and intersection queries assume `direction` is unit-length (see `normalize()`).
 */
export class Ray2D implements Ray2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 4;

  /** Frozen ray at the origin pointing along `+X` (`origin = (0, 0)`, `direction = (1, 0)`). */
  static readonly UNIT_X: ReadonlyRay2D = /* @__PURE__ */ (() => {
    const r = new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 });
    Object.freeze(r.origin);
    Object.freeze(r.direction);
    return Object.freeze(r);
  })();

  /** Frozen ray at the origin pointing along `+Y` (`origin = (0, 0)`, `direction = (0, 1)`). */
  static readonly UNIT_Y: ReadonlyRay2D = /* @__PURE__ */ (() => {
    const r = new Ray2D({ x: 0, y: 0 }, { x: 0, y: 1 });
    Object.freeze(r.origin);
    Object.freeze(r.direction);
    return Object.freeze(r);
  })();

  //////// Properties

  readonly origin: Vec2;
  readonly direction: Vec2;

  //////// Constructor

  /**
   * Creates a new 2D ray.
   * Defaults to `origin = (0, 0)` and `direction = (1, 0)`.
   */
  constructor(origin?: ReadonlyVec2, direction?: ReadonlyVec2) {
    this.origin = origin ? new Vec2(origin.x, origin.y) : new Vec2(0, 0);
    this.direction = direction ? new Vec2(direction.x, direction.y) : new Vec2(1, 0);
  }

  //////// Public methods

  /** Sets `origin` and `direction`. */
  set(origin: ReadonlyVec2, direction: ReadonlyVec2): this {
    this.origin.set(origin.x, origin.y);
    this.direction.set(direction.x, direction.y);
    return this;
  }

  /** Sets `origin` components. */
  setOrigin(x: number, y: number): this {
    this.origin.set(x, y);
    return this;
  }

  /** Copies `origin` from `v`. */
  setOriginVec(v: ReadonlyVec2): this {
    this.origin.copy(v);
    return this;
  }

  /** Sets `direction` components. */
  setDirection(x: number, y: number): this {
    this.direction.set(x, y);
    return this;
  }

  /** Copies `direction` from `v`. */
  setDirectionVec(v: ReadonlyVec2): this {
    this.direction.copy(v);
    return this;
  }

  /** Sets `origin` and computes a unit `direction` pointing from `origin` toward `target`. */
  fromPoints(origin: ReadonlyVec2, target: ReadonlyVec2): this {
    const dx = target.x - origin.x;
    const dy = target.y - origin.y;
    this.origin.set(origin.x, origin.y);
    const len = Math.hypot(dx, dy);
    if (len > 0) {
      this.direction.set(dx / len, dy / len);
    } else {
      this.direction.set(0, 0);
    }
    return this;
  }

  /** Copies `origin` and `direction` from `r`. */
  copy(r: ReadonlyRay2D): this {
    this.origin.set(r.origin.x, r.origin.y);
    this.direction.set(r.direction.x, r.direction.y);
    return this;
  }

  /** Returns a new `Ray2D` with the same `origin` and `direction`. */
  clone(): Ray2D {
    return new Ray2D(this.origin, this.direction);
  }

  /** Reads `[ox, oy, dx, dy]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.origin.set(array[offset], array[offset + 1]);
    this.direction.set(array[offset + 2], array[offset + 3]);
    return this;
  }

  /** Writes `[ox, oy, dx, dy]` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  toArray(): [number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.origin.x, this.origin.y, this.direction.x, this.direction.y];
    }
    out[offset] = this.origin.x;
    out[offset + 1] = this.origin.y;
    out[offset + 2] = this.direction.x;
    out[offset + 3] = this.direction.y;
    return out;
  }

  /** Reads `(origin.x, origin.y, direction.x, direction.y)` from separate SoA buffers at `index`. */
  fromSoA(
    originXs: ArrayLike<number>,
    originYs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    index: number,
  ): this {
    this.origin.set(originXs[index], originYs[index]);
    this.direction.set(dirXs[index], dirYs[index]);
    return this;
  }

  /** Writes `(origin.x, origin.y, direction.x, direction.y)` into separate SoA buffers at `index`. */
  toSoA(
    originXs: MutableArrayLike<number>,
    originYs: MutableArrayLike<number>,
    dirXs: MutableArrayLike<number>,
    dirYs: MutableArrayLike<number>,
    index: number,
  ): this {
    originXs[index] = this.origin.x;
    originYs[index] = this.origin.y;
    dirXs[index] = this.direction.x;
    dirYs[index] = this.direction.y;
    return this;
  }

  //////// Transformations (in-place)

  /** Normalizes `direction` to unit length (no-op if zero-length). */
  normalize(): this {
    const len = Math.hypot(this.direction.x, this.direction.y);
    if (len > 0) {
      this.direction.x /= len;
      this.direction.y /= len;
    }
    return this;
  }

  /** Advances `origin` along `direction` by `t`. */
  recast(t: number): this {
    this.origin.x += this.direction.x * t;
    this.origin.y += this.direction.y * t;
    return this;
  }

  /** Points `direction` (normalized) from `origin` toward `target`. */
  lookAt(target: ReadonlyVec2): this {
    const dx = target.x - this.origin.x;
    const dy = target.y - this.origin.y;
    const len = Math.hypot(dx, dy);
    if (len > 0) {
      this.direction.set(dx / len, dy / len);
    } else {
      this.direction.set(0, 0);
    }
    return this;
  }

  /** Translates `origin` by `offset`. */
  translate(offset: ReadonlyVec2): this {
    this.origin.x += offset.x;
    this.origin.y += offset.y;
    return this;
  }

  /**
   * Transforms this ray by a 2D TRS transform `t`.
   * Transforms `origin` as a point and `direction` as a direction vector (re-normalized).
   */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);

    const ox = this.origin.x * t.scale.x;
    const oy = this.origin.y * t.scale.y;
    this.origin.x = ox * c - oy * s + t.position.x;
    this.origin.y = ox * s + oy * c + t.position.y;

    const dx = this.direction.x * t.scale.x;
    const dy = this.direction.y * t.scale.y;
    this.direction.x = dx * c - dy * s;
    this.direction.y = dx * s + dy * c;
    return this.normalize();
  }

  /**
   * Transforms this ray by a 2D affine 3x3 column-major matrix `m`.
   * Transforms `origin` as a point and `direction` by the linear 2x2 part (re-normalized).
   */
  transformByMat3(m: ReadonlyMat3): this {
    const ox = this.origin.x;
    const oy = this.origin.y;
    this.origin.x = m.m00 * ox + m.m01 * oy + m.m02;
    this.origin.y = m.m10 * ox + m.m11 * oy + m.m12;

    const dx = this.direction.x;
    const dy = this.direction.y;
    this.direction.x = m.m00 * dx + m.m01 * dy;
    this.direction.y = m.m10 * dx + m.m11 * dy;
    return this.normalize();
  }

  //////// Spatial queries

  /** Evaluates the point `origin + direction * t` into `out`. */
  at(t: number, out = new Vec2()): Vec2 {
    return out.set(this.origin.x + this.direction.x * t, this.origin.y + this.direction.y * t);
  }

  /**
   * Writes the closest point on this ray (`t >= 0`) to `p` into `out`.
   * Works for any non-zero `direction` (need not be unit-length).
   */
  closestPointToPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Ray2D.closestPointToPoint(this, p, out);
  }

  /** Returns the squared Euclidean distance from this ray (`t >= 0`) to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return Ray2D.distanceToPointSq(this, p);
  }

  /** Returns the Euclidean distance from this ray (`t >= 0`) to `p`. */
  distanceToPoint(p: ReadonlyVec2): number {
    return Math.sqrt(Ray2D.distanceToPointSq(this, p));
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this ray strictly equals `r`. */
  equals(r: ReadonlyRay2D): boolean {
    return (
      this.origin.x === r.origin.x &&
      this.origin.y === r.origin.y &&
      this.direction.x === r.direction.x &&
      this.direction.y === r.direction.y
    );
  }

  /** Returns `true` if `origin` and `direction` are within `epsilon` of `r`. */
  approxEquals(r: ReadonlyRay2D, epsilon = Ray2D.EPSILON): boolean {
    return (
      Math.abs(this.origin.x - r.origin.x) <= epsilon &&
      Math.abs(this.origin.y - r.origin.y) <= epsilon &&
      Math.abs(this.direction.x - r.direction.x) <= epsilon &&
      Math.abs(this.direction.y - r.direction.y) <= epsilon
    );
  }

  /** Returns `true` if all `origin` and `direction` components are finite numbers. */
  isFinite(): boolean {
    return this.origin.isFinite() && this.direction.isFinite();
  }

  toString(): string {
    return `Ray2D(origin=(${this.origin.x}, ${this.origin.y}), direction=(${this.direction.x}, ${this.direction.y}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `r` into `out`. */
  static from(r: ReadonlyRay2D, out = new Ray2D()): Ray2D {
    return out.copy(r);
  }

  /** Creates a ray starting at `origin` with unit direction toward `target` into `out`. */
  static fromPoints(origin: ReadonlyVec2, target: ReadonlyVec2, out = new Ray2D()): Ray2D {
    return out.fromPoints(origin, target);
  }

  /** Reads `[ox, oy, dx, dy]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Ray2D()): Ray2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[ox, oy, dx, dy]` of `r` into an interleaved array/TypedArray starting at `offset`, or returns a new 4-element tuple. */
  static toArray(r: ReadonlyRay2D): [number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(r: ReadonlyRay2D, out: T, offset?: number): T;
  static toArray(
    r: ReadonlyRay2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [r.origin.x, r.origin.y, r.direction.x, r.direction.y];
    }
    out[offset] = r.origin.x;
    out[offset + 1] = r.origin.y;
    out[offset + 2] = r.direction.x;
    out[offset + 3] = r.direction.y;
    return out;
  }

  /** Reads `(origin.x, origin.y, direction.x, direction.y)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    originXs: ArrayLike<number>,
    originYs: ArrayLike<number>,
    dirXs: ArrayLike<number>,
    dirYs: ArrayLike<number>,
    index: number,
    out = new Ray2D(),
  ): Ray2D {
    return out.fromSoA(originXs, originYs, dirXs, dirYs, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Normalizes `r`'s direction into `out`. */
  static normalize(r: ReadonlyRay2D, out = new Ray2D()): Ray2D {
    return out.copy(r).normalize();
  }

  /** Advances `r`'s origin along its direction by `t` into `out`. */
  static recast(r: ReadonlyRay2D, t: number, out = new Ray2D()): Ray2D {
    return out.copy(r).recast(t);
  }

  /** Translates `r` by `offset` into `out`. */
  static translate(r: ReadonlyRay2D, offset: ReadonlyVec2, out = new Ray2D()): Ray2D {
    return out.copy(r).translate(offset);
  }

  /** Transforms `r` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    r: ReadonlyRay2D,
    t: ReadonlyTransform2D,
    out = new Ray2D(),
  ): Ray2D {
    return out.copy(r).transformByTransform2D(t);
  }

  /** Transforms `r` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(r: ReadonlyRay2D, m: ReadonlyMat3, out = new Ray2D()): Ray2D {
    return out.copy(r).transformByMat3(m);
  }

  /** Evaluates `r.origin + r.direction * t` into `out`. */
  static at(r: ReadonlyRay2D, t: number, out = new Vec2()): Vec2 {
    return out.set(r.origin.x + r.direction.x * t, r.origin.y + r.direction.y * t);
  }

  /** Writes the closest point on `r` (`t >= 0`) to `p` into `out`. */
  static closestPointToPoint(r: ReadonlyRay2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    const dx = r.direction.x;
    const dy = r.direction.y;
    const lenSq = dx * dx + dy * dy;
    if (lenSq === 0) {
      return out.set(r.origin.x, r.origin.y);
    }
    const t = ((p.x - r.origin.x) * dx + (p.y - r.origin.y) * dy) / lenSq;
    if (t <= 0) {
      return out.set(r.origin.x, r.origin.y);
    }
    return out.set(r.origin.x + dx * t, r.origin.y + dy * t);
  }

  //////// Static scalar & query operations

  /** Returns the squared Euclidean distance from ray `r` (`t >= 0`) to `p`. */
  static distanceToPointSq(r: ReadonlyRay2D, p: ReadonlyVec2): number {
    const dx = r.direction.x;
    const dy = r.direction.y;
    const lenSq = dx * dx + dy * dy;
    let cx = r.origin.x;
    let cy = r.origin.y;
    if (lenSq > 0) {
      const t = ((p.x - cx) * dx + (p.y - cy) * dy) / lenSq;
      if (t > 0) {
        cx += dx * t;
        cy += dy * t;
      }
    }
    const px = p.x - cx;
    const py = p.y - cy;
    return px * px + py * py;
  }

  /** Returns the Euclidean distance from ray `r` (`t >= 0`) to `p`. */
  static distanceToPoint(r: ReadonlyRay2D, p: ReadonlyVec2): number {
    return Math.sqrt(Ray2D.distanceToPointSq(r, p));
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyRay2D, b: ReadonlyRay2D): boolean {
    return (
      a.origin.x === b.origin.x &&
      a.origin.y === b.origin.y &&
      a.direction.x === b.direction.x &&
      a.direction.y === b.direction.y
    );
  }

  /** Returns `true` if `origin` and `direction` of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyRay2D, b: ReadonlyRay2D, epsilon = Ray2D.EPSILON): boolean {
    return (
      Math.abs(a.origin.x - b.origin.x) <= epsilon &&
      Math.abs(a.origin.y - b.origin.y) <= epsilon &&
      Math.abs(a.direction.x - b.direction.x) <= epsilon &&
      Math.abs(a.direction.y - b.direction.y) <= epsilon
    );
  }
}
