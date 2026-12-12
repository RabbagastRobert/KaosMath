import type { MutableArrayLike } from "../core/types.js";
import { EPSILON } from "../core/scalar.js";

/** A mutable 2D vector-like object with `x` and `y` components. */
export interface Vec2Like {
  x: number;
  y: number;
}

/** A read-only 2D vector-like object with `x` and `y` components. */
export interface ReadonlyVec2 {
  readonly x: number;
  readonly y: number;
}

/**
 * 2D vector
 */
export class Vec2 implements Vec2Like {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 2;

  /** Frozen `(0, 0)` vector. */
  static readonly ZERO: ReadonlyVec2 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec2(0, 0),
  );
  /** Frozen `(1, 1)` vector. */
  static readonly ONE: ReadonlyVec2 = /* @__PURE__ */ Object.freeze(/* @__PURE__ */ new Vec2(1, 1));
  /** Frozen `(1, 0)` unit X vector. */
  static readonly UNIT_X: ReadonlyVec2 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec2(1, 0),
  );
  /** Frozen `(0, 1)` unit Y vector. */
  static readonly UNIT_Y: ReadonlyVec2 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec2(0, 1),
  );
  /** Frozen `(0, 1)` up vector (Y-up). */
  static readonly UP: ReadonlyVec2 = /* @__PURE__ */ Object.freeze(/* @__PURE__ */ new Vec2(0, 1));
  /** Frozen `(0, -1)` down vector (Y-up). */
  static readonly DOWN: ReadonlyVec2 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec2(0, -1),
  );
  /** Frozen `(-1, 0)` left vector. */
  static readonly LEFT: ReadonlyVec2 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec2(-1, 0),
  );
  /** Frozen `(1, 0)` right vector. */
  static readonly RIGHT: ReadonlyVec2 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec2(1, 0),
  );

  //////// Properties

  x: number;
  y: number;

  //////// Constructor

  /** Creates a new vector. If no arguments are passed, an `(0, 0)` vector is created. */
  constructor(x = 0, y = 0) {
    this.x = x;
    this.y = y;
  }

  //////// Public methods

  /** Sets both components. */
  set(x: number, y: number): this {
    this.x = x;
    this.y = y;
    return this;
  }

  /** Sets both components to `s`. */
  setScalar(s: number): this {
    this.x = s;
    this.y = s;
    return this;
  }

  /** Resets this vector to `(0, 0)`. */
  zero(): this {
    this.x = 0;
    this.y = 0;
    return this;
  }

  /** Copies components from `v`. */
  copy(v: ReadonlyVec2): this {
    this.x = v.x;
    this.y = v.y;
    return this;
  }

  /** Returns a new `Vec2` with the same components. */
  clone(): Vec2 {
    return new Vec2(this.x, this.y);
  }

  /** Reads `(x, y)` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.x = array[offset];
    this.y = array[offset + 1];
    return this;
  }

  /** Writes `(x, y)` into an interleaved array/TypedArray starting at `offset`, or returns a new `[x, y]` tuple. */
  toArray(): [number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.x, this.y];
    }
    out[offset] = this.x;
    out[offset + 1] = this.y;
    return out;
  }

  /** Reads `(x, y)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(xs: ArrayLike<number>, ys: ArrayLike<number>, index: number): this {
    this.x = xs[index];
    this.y = ys[index];
    return this;
  }

  /** Writes `(x, y)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(xs: MutableArrayLike<number>, ys: MutableArrayLike<number>, index: number): this {
    xs[index] = this.x;
    ys[index] = this.y;
    return this;
  }

  //////// Arithmetic (in-place)

  /** Adds `v` to this vector. */
  add(v: ReadonlyVec2): this {
    this.x += v.x;
    this.y += v.y;
    return this;
  }

  /** Adds scalar `s` to both components. */
  addScalar(s: number): this {
    this.x += s;
    this.y += s;
    return this;
  }

  /** Adds `v * scale` to this vector (useful for ECS integration like `pos.addScaled(vel, dt)`). */
  addScaled(v: ReadonlyVec2, scale: number): this {
    this.x += v.x * scale;
    this.y += v.y * scale;
    return this;
  }

  /** Subtracts `v` from this vector. */
  sub(v: ReadonlyVec2): this {
    this.x -= v.x;
    this.y -= v.y;
    return this;
  }

  /** Subtracts scalar `s` from both components. */
  subScalar(s: number): this {
    this.x -= s;
    this.y -= s;
    return this;
  }

  /** Multiplies this vector component-wise by `v`. */
  mul(v: ReadonlyVec2): this {
    this.x *= v.x;
    this.y *= v.y;
    return this;
  }

  /** Scales both components by `s`. */
  scale(s: number): this {
    this.x *= s;
    this.y *= s;
    return this;
  }

  /** Divides this vector component-wise by `v` (standard IEEE 754). */
  div(v: ReadonlyVec2): this {
    this.x /= v.x;
    this.y /= v.y;
    return this;
  }

  /** Divides both components by scalar `s` (standard IEEE 754). */
  divScalar(s: number): this {
    this.x /= s;
    this.y /= s;
    return this;
  }

  /** Negates both components. */
  negate(): this {
    this.x = -this.x;
    this.y = -this.y;
    return this;
  }

  /** Sets each component to its absolute value. */
  abs(): this {
    this.x = Math.abs(this.x);
    this.y = Math.abs(this.y);
    return this;
  }

  /** Floors both components. */
  floor(): this {
    this.x = Math.floor(this.x);
    this.y = Math.floor(this.y);
    return this;
  }

  /** Ceils both components. */
  ceil(): this {
    this.x = Math.ceil(this.x);
    this.y = Math.ceil(this.y);
    return this;
  }

  /** Rounds both components to the nearest integer. */
  round(): this {
    this.x = Math.round(this.x);
    this.y = Math.round(this.y);
    return this;
  }

  /** Sets each component to the minimum of this vector and `v`. */
  min(v: ReadonlyVec2): this {
    if (v.x < this.x) this.x = v.x;
    if (v.y < this.y) this.y = v.y;
    return this;
  }

  /** Sets each component to the maximum of this vector and `v`. */
  max(v: ReadonlyVec2): this {
    if (v.x > this.x) this.x = v.x;
    if (v.y > this.y) this.y = v.y;
    return this;
  }

  /** Clamps each component between the corresponding components of `min` and `max`. */
  clamp(min: ReadonlyVec2, max: ReadonlyVec2): this {
    this.x = Math.max(min.x, Math.min(max.x, this.x));
    this.y = Math.max(min.y, Math.min(max.y, this.y));
    return this;
  }

  /** Clamps both components between scalar `min` and `max`. */
  clampScalar(min: number, max: number): this {
    this.x = Math.max(min, Math.min(max, this.x));
    this.y = Math.max(min, Math.min(max, this.y));
    return this;
  }

  //////// Length, normalization & distance

  /** Returns the squared Euclidean length of this vector. */
  lengthSq(): number {
    return this.x * this.x + this.y * this.y;
  }

  /** Returns the Euclidean length of this vector. */
  length(): number {
    return Math.hypot(this.x, this.y);
  }

  /** Returns the Manhattan (L1) length of this vector. */
  manhattanLength(): number {
    return Math.abs(this.x) + Math.abs(this.y);
  }

  /**
   * Normalizes this vector to unit length.
   * Safe for zero vectors: leaves `(0, 0)` unchanged instead of producing `NaN`.
   */
  normalize(): this {
    const lenSq = this.x * this.x + this.y * this.y;
    if (lenSq > 0) {
      const invLen = 1 / Math.sqrt(lenSq);
      this.x *= invLen;
      this.y *= invLen;
    }
    return this;
  }

  /**
   * Normalizes this vector to unit length and returns its original length.
   * Safe for zero vectors: leaves `(0, 0)` unchanged and returns `0`.
   */
  normalizeAndGetLength(): number {
    const lenSq = this.x * this.x + this.y * this.y;
    if (lenSq > 0) {
      const len = Math.sqrt(lenSq);
      const invLen = 1 / len;
      this.x *= invLen;
      this.y *= invLen;
      return len;
    }
    return 0;
  }

  /**
   * Sets this vector's length while preserving its direction.
   * Safe for zero vectors: leaves `(0, 0)` unchanged.
   */
  setLength(length: number): this {
    const lenSq = this.x * this.x + this.y * this.y;
    if (lenSq > 0) {
      const factor = length / Math.sqrt(lenSq);
      this.x *= factor;
      this.y *= factor;
    }
    return this;
  }

  /** Clamps this vector's length to `[min, max]`. */
  clampLength(min: number, max: number): this {
    const lenSq = this.x * this.x + this.y * this.y;
    if (lenSq > 0) {
      const len = Math.sqrt(lenSq);
      const clamped = Math.max(min, Math.min(max, len));
      if (clamped !== len) {
        const factor = clamped / len;
        this.x *= factor;
        this.y *= factor;
      }
    }
    return this;
  }

  /** Returns the dot product of this vector and `v`. */
  dot(v: ReadonlyVec2): number {
    return this.x * v.x + this.y * v.y;
  }

  /** Returns the 2D scalar cross product (`x * v.y - y * v.x`). */
  cross(v: ReadonlyVec2): number {
    return this.x * v.y - this.y * v.x;
  }

  /** Sets this vector to the 2D vector-scalar cross product `this × s = (y * s, -x * s)`. */
  crossScalar(s: number): this {
    const x = this.x;
    this.x = this.y * s;
    this.y = -x * s;
    return this;
  }

  /**
   * Sets this vector to the 2D scalar-vector cross product `s × this = (-s * y, s * x)`
   * (useful for 2D rigid-body rotational velocity `ω × r`).
   */
  scalarCross(s: number): this {
    const x = this.x;
    this.x = -s * this.y;
    this.y = s * x;
    return this;
  }

  /** Returns the squared Euclidean distance from this vector to `v`. */
  distanceToSq(v: ReadonlyVec2): number {
    const dx = this.x - v.x;
    const dy = this.y - v.y;
    return dx * dx + dy * dy;
  }

  /** Returns the Euclidean distance from this vector to `v`. */
  distanceTo(v: ReadonlyVec2): number {
    return Math.hypot(this.x - v.x, this.y - v.y);
  }

  /** Returns the Manhattan (L1) distance from this vector to `v`. */
  manhattanDistanceTo(v: ReadonlyVec2): number {
    return Math.abs(this.x - v.x) + Math.abs(this.y - v.y);
  }

  //////// Interpolation & movement

  /** Linearly interpolates this vector toward `v` by factor `t`. */
  lerp(v: ReadonlyVec2, t: number): this {
    this.x += (v.x - this.x) * t;
    this.y += (v.y - this.y) * t;
    return this;
  }

  /** Moves this vector toward `target` by at most `maxDelta` units. */
  moveTowards(target: ReadonlyVec2, maxDelta: number): this {
    const dx = target.x - this.x;
    const dy = target.y - this.y;
    const distSq = dx * dx + dy * dy;
    if (distSq === 0 || (maxDelta >= 0 && distSq <= maxDelta * maxDelta)) {
      this.x = target.x;
      this.y = target.y;
      return this;
    }
    const factor = maxDelta / Math.sqrt(distSq);
    this.x += dx * factor;
    this.y += dy * factor;
    return this;
  }

  //////// Angles, rotation & geometry

  /** Returns the angle in radians from the positive X-axis in `[-PI, PI]`. */
  angle(): number {
    return Math.atan2(this.y, this.x);
  }

  /** Returns the unsigned angle in radians `[0, PI]` between this vector and `v` (`0` if either is zero). */
  angleTo(v: ReadonlyVec2): number {
    const denom = Math.sqrt((this.x * this.x + this.y * this.y) * (v.x * v.x + v.y * v.y));
    if (denom === 0) return 0;
    const cos = Math.max(-1, Math.min(1, (this.x * v.x + this.y * v.y) / denom));
    return Math.acos(cos);
  }

  /** Returns the signed CCW angle in radians `[-PI, PI]` from this vector to `v`. */
  signedAngleTo(v: ReadonlyVec2): number {
    return Math.atan2(this.x * v.y - this.y * v.x, this.x * v.x + this.y * v.y);
  }

  /** Rotates this vector counter-clockwise by `radians` around the origin. */
  rotate(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const x = this.x;
    const y = this.y;
    this.x = x * cos - y * sin;
    this.y = x * sin + y * cos;
    return this;
  }

  /** Rotates this vector counter-clockwise by `radians` around `center`. */
  rotateAround(center: ReadonlyVec2, radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const dx = this.x - center.x;
    const dy = this.y - center.y;
    this.x = dx * cos - dy * sin + center.x;
    this.y = dx * sin + dy * cos + center.y;
    return this;
  }

  /** Rotates this vector 90° counter-clockwise: `(-y, x)`. */
  perp(): this {
    const x = this.x;
    this.x = -this.y;
    this.y = x;
    return this;
  }

  /** Rotates this vector 90° clockwise: `(y, -x)`. */
  perpCW(): this {
    const x = this.x;
    this.x = this.y;
    this.y = -x;
    return this;
  }

  /** Reflects this vector across a surface with unit normal `normal`. */
  reflect(normal: ReadonlyVec2): this {
    const dot2 = 2 * (this.x * normal.x + this.y * normal.y);
    this.x -= dot2 * normal.x;
    this.y -= dot2 * normal.y;
    return this;
  }

  /**
   * Refracts this unit incident vector across a surface with unit normal `normal` and
   * ratio of indices of refraction `eta` (`n1 / n2`), matching GLSL/WGSL `refract(I, N, eta)`.
   * Sets to `(0, 0)` on total internal reflection.
   */
  refract(normal: ReadonlyVec2, eta: number): this {
    const ix = this.x;
    const iy = this.y;
    const nx = normal.x;
    const ny = normal.y;
    const nDotI = nx * ix + ny * iy;
    const k = 1 - eta * eta * (1 - nDotI * nDotI);
    if (k < 0) {
      this.x = 0;
      this.y = 0;
      return this;
    }
    const scale = eta * nDotI + Math.sqrt(k);
    this.x = eta * ix - scale * nx;
    this.y = eta * iy - scale * ny;
    return this;
  }

  /** Projects this vector onto `onto`. Sets to `(0, 0)` if `onto` is zero. */
  project(onto: ReadonlyVec2): this {
    const denom = onto.x * onto.x + onto.y * onto.y;
    if (denom === 0) {
      this.x = 0;
      this.y = 0;
      return this;
    }
    const factor = (this.x * onto.x + this.y * onto.y) / denom;
    this.x = onto.x * factor;
    this.y = onto.y * factor;
    return this;
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this vector strictly equals `v`. */
  equals(v: ReadonlyVec2): boolean {
    return this.x === v.x && this.y === v.y;
  }

  /** Returns `true` if both components are within `epsilon` of `v`. */
  approxEquals(v: ReadonlyVec2, epsilon = Vec2.EPSILON): boolean {
    return Math.abs(this.x - v.x) <= epsilon && Math.abs(this.y - v.y) <= epsilon;
  }

  /** Returns `true` if both components are within `epsilon` of `0`. */
  isZero(epsilon = 0): boolean {
    return Math.abs(this.x) <= epsilon && Math.abs(this.y) <= epsilon;
  }

  /** Returns `true` if both components are finite numbers. */
  isFinite(): boolean {
    return Number.isFinite(this.x) && Number.isFinite(this.y);
  }

  toString(): string {
    return `Vec2(${this.x}, ${this.y})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `v` into `out`. */
  static from(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    return out.set(v.x, v.y);
  }

  /** Creates a vector from an angle in radians and optional `length` (default `1`). */
  static fromAngle(radians: number, length = 1, out = new Vec2()): Vec2 {
    return out.set(Math.cos(radians) * length, Math.sin(radians) * length);
  }

  /** Reads `(x, y)` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Vec2()): Vec2 {
    return out.fromArray(array, offset);
  }

  /** Writes `(x, y)` of `v` into an interleaved array/TypedArray starting at `offset`, or returns a new `[x, y]` tuple. */
  static toArray(v: ReadonlyVec2): [number, number];
  static toArray<T extends MutableArrayLike<number>>(v: ReadonlyVec2, out: T, offset?: number): T;
  static toArray(
    v: ReadonlyVec2,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [v.x, v.y];
    }
    out[offset] = v.x;
    out[offset + 1] = v.y;
    return out;
  }

  /** Reads `(x, y)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    index: number,
    out = new Vec2(),
  ): Vec2 {
    return out.fromSoA(xs, ys, index);
  }

  // Static Non-Destructive Operations (Zero-Alloc with `out`)

  static add(a: ReadonlyVec2, b: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = a.x + b.x;
    out.y = a.y + b.y;
    return out;
  }

  static addScalar(a: ReadonlyVec2, s: number, out = new Vec2()): Vec2 {
    out.x = a.x + s;
    out.y = a.y + s;
    return out;
  }

  static addScaled(a: ReadonlyVec2, b: ReadonlyVec2, scale: number, out = new Vec2()): Vec2 {
    out.x = a.x + b.x * scale;
    out.y = a.y + b.y * scale;
    return out;
  }

  static sub(a: ReadonlyVec2, b: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = a.x - b.x;
    out.y = a.y - b.y;
    return out;
  }

  static subScalar(a: ReadonlyVec2, s: number, out = new Vec2()): Vec2 {
    out.x = a.x - s;
    out.y = a.y - s;
    return out;
  }

  static mul(a: ReadonlyVec2, b: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = a.x * b.x;
    out.y = a.y * b.y;
    return out;
  }

  static scale(a: ReadonlyVec2, s: number, out = new Vec2()): Vec2 {
    out.x = a.x * s;
    out.y = a.y * s;
    return out;
  }

  static div(a: ReadonlyVec2, b: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = a.x / b.x;
    out.y = a.y / b.y;
    return out;
  }

  static divScalar(a: ReadonlyVec2, s: number, out = new Vec2()): Vec2 {
    out.x = a.x / s;
    out.y = a.y / s;
    return out;
  }

  static negate(a: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = -a.x;
    out.y = -a.y;
    return out;
  }

  static abs(a: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = Math.abs(a.x);
    out.y = Math.abs(a.y);
    return out;
  }

  static floor(a: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = Math.floor(a.x);
    out.y = Math.floor(a.y);
    return out;
  }

  static ceil(a: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = Math.ceil(a.x);
    out.y = Math.ceil(a.y);
    return out;
  }

  static round(a: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = Math.round(a.x);
    out.y = Math.round(a.y);
    return out;
  }

  static min(a: ReadonlyVec2, b: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = a.x < b.x ? a.x : b.x;
    out.y = a.y < b.y ? a.y : b.y;
    return out;
  }

  static max(a: ReadonlyVec2, b: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = a.x > b.x ? a.x : b.x;
    out.y = a.y > b.y ? a.y : b.y;
    return out;
  }

  static clamp(a: ReadonlyVec2, min: ReadonlyVec2, max: ReadonlyVec2, out = new Vec2()): Vec2 {
    out.x = Math.max(min.x, Math.min(max.x, a.x));
    out.y = Math.max(min.y, Math.min(max.y, a.y));
    return out;
  }

  static clampScalar(a: ReadonlyVec2, min: number, max: number, out = new Vec2()): Vec2 {
    out.x = Math.max(min, Math.min(max, a.x));
    out.y = Math.max(min, Math.min(max, a.y));
    return out;
  }

  static normalize(a: ReadonlyVec2, out = new Vec2()): Vec2 {
    const lenSq = a.x * a.x + a.y * a.y;
    if (lenSq > 0) {
      const invLen = 1 / Math.sqrt(lenSq);
      out.x = a.x * invLen;
      out.y = a.y * invLen;
    } else {
      out.x = 0;
      out.y = 0;
    }
    return out;
  }

  static setLength(a: ReadonlyVec2, length: number, out = new Vec2()): Vec2 {
    const lenSq = a.x * a.x + a.y * a.y;
    if (lenSq > 0) {
      const factor = length / Math.sqrt(lenSq);
      out.x = a.x * factor;
      out.y = a.y * factor;
    } else {
      out.x = 0;
      out.y = 0;
    }
    return out;
  }

  static clampLength(a: ReadonlyVec2, min: number, max: number, out = new Vec2()): Vec2 {
    const lenSq = a.x * a.x + a.y * a.y;
    if (lenSq > 0) {
      const len = Math.sqrt(lenSq);
      const clamped = Math.max(min, Math.min(max, len));
      const factor = clamped / len;
      out.x = a.x * factor;
      out.y = a.y * factor;
    } else {
      out.x = 0;
      out.y = 0;
    }
    return out;
  }

  static lerp(a: ReadonlyVec2, b: ReadonlyVec2, t: number, out = new Vec2()): Vec2 {
    out.x = a.x + (b.x - a.x) * t;
    out.y = a.y + (b.y - a.y) * t;
    return out;
  }

  static moveTowards(
    current: ReadonlyVec2,
    target: ReadonlyVec2,
    maxDelta: number,
    out = new Vec2(),
  ): Vec2 {
    const dx = target.x - current.x;
    const dy = target.y - current.y;
    const distSq = dx * dx + dy * dy;
    if (distSq === 0 || (maxDelta >= 0 && distSq <= maxDelta * maxDelta)) {
      out.x = target.x;
      out.y = target.y;
      return out;
    }
    const factor = maxDelta / Math.sqrt(distSq);
    out.x = current.x + dx * factor;
    out.y = current.y + dy * factor;
    return out;
  }

  static rotate(a: ReadonlyVec2, radians: number, out = new Vec2()): Vec2 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const x = a.x;
    const y = a.y;
    out.x = x * cos - y * sin;
    out.y = x * sin + y * cos;
    return out;
  }

  static rotateAround(
    a: ReadonlyVec2,
    center: ReadonlyVec2,
    radians: number,
    out = new Vec2(),
  ): Vec2 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const dx = a.x - center.x;
    const dy = a.y - center.y;
    out.x = dx * cos - dy * sin + center.x;
    out.y = dx * sin + dy * cos + center.y;
    return out;
  }

  static perp(a: ReadonlyVec2, out = new Vec2()): Vec2 {
    const x = a.x;
    const y = a.y;
    out.x = -y;
    out.y = x;
    return out;
  }

  static perpCW(a: ReadonlyVec2, out = new Vec2()): Vec2 {
    const x = a.x;
    const y = a.y;
    out.x = y;
    out.y = -x;
    return out;
  }

  static crossScalar(a: ReadonlyVec2, s: number, out = new Vec2()): Vec2 {
    const x = a.x;
    out.x = a.y * s;
    out.y = -x * s;
    return out;
  }

  static scalarCross(s: number, a: ReadonlyVec2, out = new Vec2()): Vec2 {
    const x = a.x;
    out.x = -s * a.y;
    out.y = s * x;
    return out;
  }

  static reflect(a: ReadonlyVec2, normal: ReadonlyVec2, out = new Vec2()): Vec2 {
    const dot2 = 2 * (a.x * normal.x + a.y * normal.y);
    out.x = a.x - dot2 * normal.x;
    out.y = a.y - dot2 * normal.y;
    return out;
  }

  /**
   * Computes the refracted vector of unit incident `a` across unit `normal` with index ratio `eta`,
   * matching GLSL/WGSL `refract(I, N, eta)`. Writes `(0, 0)` on total internal reflection.
   */
  static refract(a: ReadonlyVec2, normal: ReadonlyVec2, eta: number, out = new Vec2()): Vec2 {
    const ix = a.x;
    const iy = a.y;
    const nx = normal.x;
    const ny = normal.y;
    const nDotI = nx * ix + ny * iy;
    const k = 1 - eta * eta * (1 - nDotI * nDotI);
    if (k < 0) {
      out.x = 0;
      out.y = 0;
      return out;
    }
    const scale = eta * nDotI + Math.sqrt(k);
    out.x = eta * ix - scale * nx;
    out.y = eta * iy - scale * ny;
    return out;
  }

  static project(a: ReadonlyVec2, onto: ReadonlyVec2, out = new Vec2()): Vec2 {
    const denom = onto.x * onto.x + onto.y * onto.y;
    if (denom === 0) {
      out.x = 0;
      out.y = 0;
      return out;
    }
    const factor = (a.x * onto.x + a.y * onto.y) / denom;
    out.x = onto.x * factor;
    out.y = onto.y * factor;
    return out;
  }

  //////// Static scalar operations

  static dot(a: ReadonlyVec2, b: ReadonlyVec2): number {
    return a.x * b.x + a.y * b.y;
  }

  static cross(a: ReadonlyVec2, b: ReadonlyVec2): number {
    return a.x * b.y - a.y * b.x;
  }

  static lengthSq(a: ReadonlyVec2): number {
    return a.x * a.x + a.y * a.y;
  }

  static length(a: ReadonlyVec2): number {
    return Math.hypot(a.x, a.y);
  }

  static distanceSq(a: ReadonlyVec2, b: ReadonlyVec2): number {
    const dx = a.x - b.x;
    const dy = a.y - b.y;
    return dx * dx + dy * dy;
  }

  static distance(a: ReadonlyVec2, b: ReadonlyVec2): number {
    return Math.hypot(a.x - b.x, a.y - b.y);
  }

  static angle(a: ReadonlyVec2): number {
    return Math.atan2(a.y, a.x);
  }

  static angleBetween(a: ReadonlyVec2, b: ReadonlyVec2): number {
    const denom = Math.sqrt((a.x * a.x + a.y * a.y) * (b.x * b.x + b.y * b.y));
    if (denom === 0) return 0;
    const cos = Math.max(-1, Math.min(1, (a.x * b.x + a.y * b.y) / denom));
    return Math.acos(cos);
  }

  static signedAngleBetween(a: ReadonlyVec2, b: ReadonlyVec2): number {
    return Math.atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y);
  }

  static equals(a: ReadonlyVec2, b: ReadonlyVec2): boolean {
    return a.x === b.x && a.y === b.y;
  }

  static approxEquals(a: ReadonlyVec2, b: ReadonlyVec2, epsilon = Vec2.EPSILON): boolean {
    return Math.abs(a.x - b.x) <= epsilon && Math.abs(a.y - b.y) <= epsilon;
  }
}
