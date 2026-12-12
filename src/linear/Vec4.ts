import type { MutableArrayLike } from "../core/types.js";
import { EPSILON } from "../core/scalar.js";

/** A mutable 4D vector-like object with `x`, `y`, `z`, and `w` components. */
export interface Vec4Like {
  x: number;
  y: number;
  z: number;
  w: number;
}

/** A read-only 4D vector-like object with `x`, `y`, `z`, and `w` components. */
export interface ReadonlyVec4 {
  readonly x: number;
  readonly y: number;
  readonly z: number;
  readonly w: number;
}

/**
 * 4D vector
 */
export class Vec4 implements Vec4Like {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 4;

  /** Frozen `(0, 0, 0, 0)` vector. */
  static readonly ZERO: ReadonlyVec4 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec4(0, 0, 0, 0),
  );
  /** Frozen `(1, 1, 1, 1)` vector. */
  static readonly ONE: ReadonlyVec4 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec4(1, 1, 1, 1),
  );
  /** Frozen `(1, 0, 0, 0)` unit X vector. */
  static readonly UNIT_X: ReadonlyVec4 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec4(1, 0, 0, 0),
  );
  /** Frozen `(0, 1, 0, 0)` unit Y vector. */
  static readonly UNIT_Y: ReadonlyVec4 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec4(0, 1, 0, 0),
  );
  /** Frozen `(0, 0, 1, 0)` unit Z vector. */
  static readonly UNIT_Z: ReadonlyVec4 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec4(0, 0, 1, 0),
  );
  /** Frozen `(0, 0, 0, 1)` unit W vector. */
  static readonly UNIT_W: ReadonlyVec4 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec4(0, 0, 0, 1),
  );

  //////// Properties

  x: number;
  y: number;
  z: number;
  w: number;

  //////// Constructor

  /** Creates a new vector. If no arguments are passed, a `(0, 0, 0, 0)` vector is created. */
  constructor(x = 0, y = 0, z = 0, w = 0) {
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

  /** Sets all four components to `s`. */
  setScalar(s: number): this {
    this.x = s;
    this.y = s;
    this.z = s;
    this.w = s;
    return this;
  }

  /** Resets this vector to `(0, 0, 0, 0)`. */
  zero(): this {
    this.x = 0;
    this.y = 0;
    this.z = 0;
    this.w = 0;
    return this;
  }

  /** Copies components from `v`. */
  copy(v: ReadonlyVec4): this {
    this.x = v.x;
    this.y = v.y;
    this.z = v.z;
    this.w = v.w;
    return this;
  }

  /** Returns a new `Vec4` with the same components. */
  clone(): Vec4 {
    return new Vec4(this.x, this.y, this.z, this.w);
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

  //////// Arithmetic (in-place)

  /** Adds `v` to this vector. */
  add(v: ReadonlyVec4): this {
    this.x += v.x;
    this.y += v.y;
    this.z += v.z;
    this.w += v.w;
    return this;
  }

  /** Adds scalar `s` to all components. */
  addScalar(s: number): this {
    this.x += s;
    this.y += s;
    this.z += s;
    this.w += s;
    return this;
  }

  /** Adds `v * scale` to this vector. */
  addScaled(v: ReadonlyVec4, scale: number): this {
    this.x += v.x * scale;
    this.y += v.y * scale;
    this.z += v.z * scale;
    this.w += v.w * scale;
    return this;
  }

  /** Subtracts `v` from this vector. */
  sub(v: ReadonlyVec4): this {
    this.x -= v.x;
    this.y -= v.y;
    this.z -= v.z;
    this.w -= v.w;
    return this;
  }

  /** Subtracts scalar `s` from all components. */
  subScalar(s: number): this {
    this.x -= s;
    this.y -= s;
    this.z -= s;
    this.w -= s;
    return this;
  }

  /** Multiplies this vector component-wise by `v`. */
  mul(v: ReadonlyVec4): this {
    this.x *= v.x;
    this.y *= v.y;
    this.z *= v.z;
    this.w *= v.w;
    return this;
  }

  /** Scales all components by `s`. */
  scale(s: number): this {
    this.x *= s;
    this.y *= s;
    this.z *= s;
    this.w *= s;
    return this;
  }

  /** Divides this vector component-wise by `v` (standard IEEE 754). */
  div(v: ReadonlyVec4): this {
    this.x /= v.x;
    this.y /= v.y;
    this.z /= v.z;
    this.w /= v.w;
    return this;
  }

  /** Divides all components by scalar `s` (standard IEEE 754). */
  divScalar(s: number): this {
    this.x /= s;
    this.y /= s;
    this.z /= s;
    this.w /= s;
    return this;
  }

  /** Negates all components. */
  negate(): this {
    this.x = -this.x;
    this.y = -this.y;
    this.z = -this.z;
    this.w = -this.w;
    return this;
  }

  /** Sets each component to its absolute value. */
  abs(): this {
    this.x = Math.abs(this.x);
    this.y = Math.abs(this.y);
    this.z = Math.abs(this.z);
    this.w = Math.abs(this.w);
    return this;
  }

  /** Floors all components. */
  floor(): this {
    this.x = Math.floor(this.x);
    this.y = Math.floor(this.y);
    this.z = Math.floor(this.z);
    this.w = Math.floor(this.w);
    return this;
  }

  /** Ceils all components. */
  ceil(): this {
    this.x = Math.ceil(this.x);
    this.y = Math.ceil(this.y);
    this.z = Math.ceil(this.z);
    this.w = Math.ceil(this.w);
    return this;
  }

  /** Rounds all components to the nearest integer. */
  round(): this {
    this.x = Math.round(this.x);
    this.y = Math.round(this.y);
    this.z = Math.round(this.z);
    this.w = Math.round(this.w);
    return this;
  }

  /** Sets each component to the minimum of this vector and `v`. */
  min(v: ReadonlyVec4): this {
    if (v.x < this.x) this.x = v.x;
    if (v.y < this.y) this.y = v.y;
    if (v.z < this.z) this.z = v.z;
    if (v.w < this.w) this.w = v.w;
    return this;
  }

  /** Sets each component to the maximum of this vector and `v`. */
  max(v: ReadonlyVec4): this {
    if (v.x > this.x) this.x = v.x;
    if (v.y > this.y) this.y = v.y;
    if (v.z > this.z) this.z = v.z;
    if (v.w > this.w) this.w = v.w;
    return this;
  }

  /** Clamps each component between the corresponding components of `min` and `max`. */
  clamp(min: ReadonlyVec4, max: ReadonlyVec4): this {
    this.x = Math.max(min.x, Math.min(max.x, this.x));
    this.y = Math.max(min.y, Math.min(max.y, this.y));
    this.z = Math.max(min.z, Math.min(max.z, this.z));
    this.w = Math.max(min.w, Math.min(max.w, this.w));
    return this;
  }

  /** Clamps all components between scalar `min` and `max`. */
  clampScalar(min: number, max: number): this {
    this.x = Math.max(min, Math.min(max, this.x));
    this.y = Math.max(min, Math.min(max, this.y));
    this.z = Math.max(min, Math.min(max, this.z));
    this.w = Math.max(min, Math.min(max, this.w));
    return this;
  }

  //////// Length, normalization & distance

  /** Returns the squared Euclidean length of this vector. */
  lengthSq(): number {
    return this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
  }

  /** Returns the Euclidean length of this vector. */
  length(): number {
    return Math.hypot(this.x, this.y, this.z, this.w);
  }

  /** Returns the Manhattan (L1) length of this vector. */
  manhattanLength(): number {
    return Math.abs(this.x) + Math.abs(this.y) + Math.abs(this.z) + Math.abs(this.w);
  }

  /**
   * Normalizes this vector to unit length.
   * Safe for zero vectors: leaves `(0, 0, 0, 0)` unchanged instead of producing `NaN`.
   */
  normalize(): this {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
    if (lenSq > 0) {
      const invLen = 1 / Math.sqrt(lenSq);
      this.x *= invLen;
      this.y *= invLen;
      this.z *= invLen;
      this.w *= invLen;
    }
    return this;
  }

  /**
   * Normalizes this vector to unit length and returns its original length.
   * Safe for zero vectors: leaves `(0, 0, 0, 0)` unchanged and returns `0`.
   */
  normalizeAndGetLength(): number {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
    if (lenSq > 0) {
      const len = Math.sqrt(lenSq);
      const invLen = 1 / len;
      this.x *= invLen;
      this.y *= invLen;
      this.z *= invLen;
      this.w *= invLen;
      return len;
    }
    return 0;
  }

  /**
   * Sets this vector's length while preserving its direction.
   * Safe for zero vectors: leaves `(0, 0, 0, 0)` unchanged.
   */
  setLength(length: number): this {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
    if (lenSq > 0) {
      const factor = length / Math.sqrt(lenSq);
      this.x *= factor;
      this.y *= factor;
      this.z *= factor;
      this.w *= factor;
    }
    return this;
  }

  /** Clamps this vector's length to `[min, max]`. */
  clampLength(min: number, max: number): this {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
    if (lenSq > 0) {
      const len = Math.sqrt(lenSq);
      const clamped = Math.max(min, Math.min(max, len));
      if (clamped !== len) {
        const factor = clamped / len;
        this.x *= factor;
        this.y *= factor;
        this.z *= factor;
        this.w *= factor;
      }
    }
    return this;
  }

  /** Returns the dot product of this vector and `v`. */
  dot(v: ReadonlyVec4): number {
    return this.x * v.x + this.y * v.y + this.z * v.z + this.w * v.w;
  }

  /** Returns the squared Euclidean distance from this vector to `v`. */
  distanceToSq(v: ReadonlyVec4): number {
    const dx = this.x - v.x;
    const dy = this.y - v.y;
    const dz = this.z - v.z;
    const dw = this.w - v.w;
    return dx * dx + dy * dy + dz * dz + dw * dw;
  }

  /** Returns the Euclidean distance from this vector to `v`. */
  distanceTo(v: ReadonlyVec4): number {
    return Math.hypot(this.x - v.x, this.y - v.y, this.z - v.z, this.w - v.w);
  }

  /** Returns the Manhattan (L1) distance from this vector to `v`. */
  manhattanDistanceTo(v: ReadonlyVec4): number {
    return (
      Math.abs(this.x - v.x) +
      Math.abs(this.y - v.y) +
      Math.abs(this.z - v.z) +
      Math.abs(this.w - v.w)
    );
  }

  //////// Interpolation & movement

  /** Linearly interpolates this vector toward `v` by factor `t`. */
  lerp(v: ReadonlyVec4, t: number): this {
    this.x += (v.x - this.x) * t;
    this.y += (v.y - this.y) * t;
    this.z += (v.z - this.z) * t;
    this.w += (v.w - this.w) * t;
    return this;
  }

  /** Moves this vector toward `target` by at most `maxDelta` units. */
  moveTowards(target: ReadonlyVec4, maxDelta: number): this {
    const dx = target.x - this.x;
    const dy = target.y - this.y;
    const dz = target.z - this.z;
    const dw = target.w - this.w;
    const distSq = dx * dx + dy * dy + dz * dz + dw * dw;
    if (distSq === 0 || (maxDelta >= 0 && distSq <= maxDelta * maxDelta)) {
      this.x = target.x;
      this.y = target.y;
      this.z = target.z;
      this.w = target.w;
      return this;
    }
    const factor = maxDelta / Math.sqrt(distSq);
    this.x += dx * factor;
    this.y += dy * factor;
    this.z += dz * factor;
    this.w += dw * factor;
    return this;
  }

  //////// Angles & geometry

  /** Returns the unsigned angle in radians `[0, PI]` between this vector and `v` (`0` if either is zero). */
  angleTo(v: ReadonlyVec4): number {
    const denom = Math.sqrt(
      (this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w) *
        (v.x * v.x + v.y * v.y + v.z * v.z + v.w * v.w),
    );
    if (denom === 0) return 0;
    const cos = Math.max(
      -1,
      Math.min(1, (this.x * v.x + this.y * v.y + this.z * v.z + this.w * v.w) / denom),
    );
    return Math.acos(cos);
  }

  /** Projects this vector onto `onto`. Sets to `(0, 0, 0, 0)` if `onto` is zero. */
  project(onto: ReadonlyVec4): this {
    const denom = onto.x * onto.x + onto.y * onto.y + onto.z * onto.z + onto.w * onto.w;
    if (denom === 0) {
      this.x = 0;
      this.y = 0;
      this.z = 0;
      this.w = 0;
      return this;
    }
    const factor = (this.x * onto.x + this.y * onto.y + this.z * onto.z + this.w * onto.w) / denom;
    this.x = onto.x * factor;
    this.y = onto.y * factor;
    this.z = onto.z * factor;
    this.w = onto.w * factor;
    return this;
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this vector strictly equals `v`. */
  equals(v: ReadonlyVec4): boolean {
    return this.x === v.x && this.y === v.y && this.z === v.z && this.w === v.w;
  }

  /** Returns `true` if all components are within `epsilon` of `v`. */
  approxEquals(v: ReadonlyVec4, epsilon = Vec4.EPSILON): boolean {
    return (
      Math.abs(this.x - v.x) <= epsilon &&
      Math.abs(this.y - v.y) <= epsilon &&
      Math.abs(this.z - v.z) <= epsilon &&
      Math.abs(this.w - v.w) <= epsilon
    );
  }

  /** Returns `true` if all components are within `epsilon` of `0`. */
  isZero(epsilon = 0): boolean {
    return (
      Math.abs(this.x) <= epsilon &&
      Math.abs(this.y) <= epsilon &&
      Math.abs(this.z) <= epsilon &&
      Math.abs(this.w) <= epsilon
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
    return `Vec4(${this.x}, ${this.y}, ${this.z}, ${this.w})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `v` into `out`. */
  static from(v: ReadonlyVec4, out = new Vec4()): Vec4 {
    return out.set(v.x, v.y, v.z, v.w);
  }

  /** Reads `(x, y, z, w)` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Vec4()): Vec4 {
    return out.fromArray(array, offset);
  }

  /** Writes `(x, y, z, w)` of `v` into an interleaved array/TypedArray starting at `offset`, or returns a new `[x, y, z, w]` tuple. */
  static toArray(v: ReadonlyVec4): [number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(v: ReadonlyVec4, out: T, offset?: number): T;
  static toArray(
    v: ReadonlyVec4,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [v.x, v.y, v.z, v.w];
    }
    out[offset] = v.x;
    out[offset + 1] = v.y;
    out[offset + 2] = v.z;
    out[offset + 3] = v.w;
    return out;
  }

  /** Reads `(x, y, z, w)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    zs: ArrayLike<number>,
    ws: ArrayLike<number>,
    index: number,
    out = new Vec4(),
  ): Vec4 {
    return out.fromSoA(xs, ys, zs, ws, index);
  }

  // Static Non-Destructive Operations (Zero-Alloc with `out`)

  static add(a: ReadonlyVec4, b: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = a.x + b.x;
    out.y = a.y + b.y;
    out.z = a.z + b.z;
    out.w = a.w + b.w;
    return out;
  }

  static addScalar(a: ReadonlyVec4, s: number, out = new Vec4()): Vec4 {
    out.x = a.x + s;
    out.y = a.y + s;
    out.z = a.z + s;
    out.w = a.w + s;
    return out;
  }

  static addScaled(a: ReadonlyVec4, b: ReadonlyVec4, scale: number, out = new Vec4()): Vec4 {
    out.x = a.x + b.x * scale;
    out.y = a.y + b.y * scale;
    out.z = a.z + b.z * scale;
    out.w = a.w + b.w * scale;
    return out;
  }

  static sub(a: ReadonlyVec4, b: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = a.x - b.x;
    out.y = a.y - b.y;
    out.z = a.z - b.z;
    out.w = a.w - b.w;
    return out;
  }

  static subScalar(a: ReadonlyVec4, s: number, out = new Vec4()): Vec4 {
    out.x = a.x - s;
    out.y = a.y - s;
    out.z = a.z - s;
    out.w = a.w - s;
    return out;
  }

  static mul(a: ReadonlyVec4, b: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = a.x * b.x;
    out.y = a.y * b.y;
    out.z = a.z * b.z;
    out.w = a.w * b.w;
    return out;
  }

  static scale(a: ReadonlyVec4, s: number, out = new Vec4()): Vec4 {
    out.x = a.x * s;
    out.y = a.y * s;
    out.z = a.z * s;
    out.w = a.w * s;
    return out;
  }

  static div(a: ReadonlyVec4, b: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = a.x / b.x;
    out.y = a.y / b.y;
    out.z = a.z / b.z;
    out.w = a.w / b.w;
    return out;
  }

  static divScalar(a: ReadonlyVec4, s: number, out = new Vec4()): Vec4 {
    out.x = a.x / s;
    out.y = a.y / s;
    out.z = a.z / s;
    out.w = a.w / s;
    return out;
  }

  static negate(a: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = -a.x;
    out.y = -a.y;
    out.z = -a.z;
    out.w = -a.w;
    return out;
  }

  static abs(a: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = Math.abs(a.x);
    out.y = Math.abs(a.y);
    out.z = Math.abs(a.z);
    out.w = Math.abs(a.w);
    return out;
  }

  static floor(a: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = Math.floor(a.x);
    out.y = Math.floor(a.y);
    out.z = Math.floor(a.z);
    out.w = Math.floor(a.w);
    return out;
  }

  static ceil(a: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = Math.ceil(a.x);
    out.y = Math.ceil(a.y);
    out.z = Math.ceil(a.z);
    out.w = Math.ceil(a.w);
    return out;
  }

  static round(a: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = Math.round(a.x);
    out.y = Math.round(a.y);
    out.z = Math.round(a.z);
    out.w = Math.round(a.w);
    return out;
  }

  static min(a: ReadonlyVec4, b: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = a.x < b.x ? a.x : b.x;
    out.y = a.y < b.y ? a.y : b.y;
    out.z = a.z < b.z ? a.z : b.z;
    out.w = a.w < b.w ? a.w : b.w;
    return out;
  }

  static max(a: ReadonlyVec4, b: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = a.x > b.x ? a.x : b.x;
    out.y = a.y > b.y ? a.y : b.y;
    out.z = a.z > b.z ? a.z : b.z;
    out.w = a.w > b.w ? a.w : b.w;
    return out;
  }

  static clamp(a: ReadonlyVec4, min: ReadonlyVec4, max: ReadonlyVec4, out = new Vec4()): Vec4 {
    out.x = Math.max(min.x, Math.min(max.x, a.x));
    out.y = Math.max(min.y, Math.min(max.y, a.y));
    out.z = Math.max(min.z, Math.min(max.z, a.z));
    out.w = Math.max(min.w, Math.min(max.w, a.w));
    return out;
  }

  static clampScalar(a: ReadonlyVec4, min: number, max: number, out = new Vec4()): Vec4 {
    out.x = Math.max(min, Math.min(max, a.x));
    out.y = Math.max(min, Math.min(max, a.y));
    out.z = Math.max(min, Math.min(max, a.z));
    out.w = Math.max(min, Math.min(max, a.w));
    return out;
  }

  static normalize(a: ReadonlyVec4, out = new Vec4()): Vec4 {
    const lenSq = a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w;
    if (lenSq > 0) {
      const invLen = 1 / Math.sqrt(lenSq);
      out.x = a.x * invLen;
      out.y = a.y * invLen;
      out.z = a.z * invLen;
      out.w = a.w * invLen;
    } else {
      out.x = 0;
      out.y = 0;
      out.z = 0;
      out.w = 0;
    }
    return out;
  }

  static setLength(a: ReadonlyVec4, length: number, out = new Vec4()): Vec4 {
    const lenSq = a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w;
    if (lenSq > 0) {
      const factor = length / Math.sqrt(lenSq);
      out.x = a.x * factor;
      out.y = a.y * factor;
      out.z = a.z * factor;
      out.w = a.w * factor;
    } else {
      out.x = 0;
      out.y = 0;
      out.z = 0;
      out.w = 0;
    }
    return out;
  }

  static clampLength(a: ReadonlyVec4, min: number, max: number, out = new Vec4()): Vec4 {
    const lenSq = a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w;
    if (lenSq > 0) {
      const len = Math.sqrt(lenSq);
      const clamped = Math.max(min, Math.min(max, len));
      const factor = clamped / len;
      out.x = a.x * factor;
      out.y = a.y * factor;
      out.z = a.z * factor;
      out.w = a.w * factor;
    } else {
      out.x = 0;
      out.y = 0;
      out.z = 0;
      out.w = 0;
    }
    return out;
  }

  static lerp(a: ReadonlyVec4, b: ReadonlyVec4, t: number, out = new Vec4()): Vec4 {
    out.x = a.x + (b.x - a.x) * t;
    out.y = a.y + (b.y - a.y) * t;
    out.z = a.z + (b.z - a.z) * t;
    out.w = a.w + (b.w - a.w) * t;
    return out;
  }

  static moveTowards(
    current: ReadonlyVec4,
    target: ReadonlyVec4,
    maxDelta: number,
    out = new Vec4(),
  ): Vec4 {
    const dx = target.x - current.x;
    const dy = target.y - current.y;
    const dz = target.z - current.z;
    const dw = target.w - current.w;
    const distSq = dx * dx + dy * dy + dz * dz + dw * dw;
    if (distSq === 0 || (maxDelta >= 0 && distSq <= maxDelta * maxDelta)) {
      out.x = target.x;
      out.y = target.y;
      out.z = target.z;
      out.w = target.w;
      return out;
    }
    const factor = maxDelta / Math.sqrt(distSq);
    out.x = current.x + dx * factor;
    out.y = current.y + dy * factor;
    out.z = current.z + dz * factor;
    out.w = current.w + dw * factor;
    return out;
  }

  static project(a: ReadonlyVec4, onto: ReadonlyVec4, out = new Vec4()): Vec4 {
    const denom = onto.x * onto.x + onto.y * onto.y + onto.z * onto.z + onto.w * onto.w;
    if (denom === 0) {
      out.x = 0;
      out.y = 0;
      out.z = 0;
      out.w = 0;
      return out;
    }
    const factor = (a.x * onto.x + a.y * onto.y + a.z * onto.z + a.w * onto.w) / denom;
    out.x = onto.x * factor;
    out.y = onto.y * factor;
    out.z = onto.z * factor;
    out.w = onto.w * factor;
    return out;
  }

  //////// Static scalar operations

  static dot(a: ReadonlyVec4, b: ReadonlyVec4): number {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  }

  static lengthSq(a: ReadonlyVec4): number {
    return a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w;
  }

  static length(a: ReadonlyVec4): number {
    return Math.hypot(a.x, a.y, a.z, a.w);
  }

  static distanceSq(a: ReadonlyVec4, b: ReadonlyVec4): number {
    const dx = a.x - b.x;
    const dy = a.y - b.y;
    const dz = a.z - b.z;
    const dw = a.w - b.w;
    return dx * dx + dy * dy + dz * dz + dw * dw;
  }

  static distance(a: ReadonlyVec4, b: ReadonlyVec4): number {
    return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w);
  }

  static angleBetween(a: ReadonlyVec4, b: ReadonlyVec4): number {
    const denom = Math.sqrt(
      (a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w) *
        (b.x * b.x + b.y * b.y + b.z * b.z + b.w * b.w),
    );
    if (denom === 0) return 0;
    const cos = Math.max(-1, Math.min(1, (a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w) / denom));
    return Math.acos(cos);
  }

  static equals(a: ReadonlyVec4, b: ReadonlyVec4): boolean {
    return a.x === b.x && a.y === b.y && a.z === b.z && a.w === b.w;
  }

  static approxEquals(a: ReadonlyVec4, b: ReadonlyVec4, epsilon = Vec4.EPSILON): boolean {
    return (
      Math.abs(a.x - b.x) <= epsilon &&
      Math.abs(a.y - b.y) <= epsilon &&
      Math.abs(a.z - b.z) <= epsilon &&
      Math.abs(a.w - b.w) <= epsilon
    );
  }
}
