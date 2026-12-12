import type { MutableArrayLike } from "../core/types.js";
import { EPSILON } from "../core/scalar.js";

/** A mutable 3D vector-like object with `x`, `y`, and `z` components. */
export interface Vec3Like {
  x: number;
  y: number;
  z: number;
}

/** A read-only 3D vector-like object with `x`, `y`, and `z` components. */
export interface ReadonlyVec3 {
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

/**
 * 3D vector (right-handed, Y-up)
 */
export class Vec3 implements Vec3Like {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 3;

  /** Frozen `(0, 0, 0)` vector. */
  static readonly ZERO: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(0, 0, 0),
  );
  /** Frozen `(1, 1, 1)` vector. */
  static readonly ONE: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(1, 1, 1),
  );
  /** Frozen `(1, 0, 0)` unit X vector. */
  static readonly UNIT_X: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(1, 0, 0),
  );
  /** Frozen `(0, 1, 0)` unit Y vector. */
  static readonly UNIT_Y: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(0, 1, 0),
  );
  /** Frozen `(0, 0, 1)` unit Z vector. */
  static readonly UNIT_Z: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(0, 0, 1),
  );
  /** Frozen `(0, 1, 0)` up vector (Y-up). */
  static readonly UP: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(0, 1, 0),
  );
  /** Frozen `(0, -1, 0)` down vector (Y-up). */
  static readonly DOWN: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(0, -1, 0),
  );
  /** Frozen `(-1, 0, 0)` left vector. */
  static readonly LEFT: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(-1, 0, 0),
  );
  /** Frozen `(1, 0, 0)` right vector. */
  static readonly RIGHT: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(1, 0, 0),
  );
  /** Frozen `(0, 0, -1)` forward vector (right-handed Y-up). */
  static readonly FORWARD: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(0, 0, -1),
  );
  /** Frozen `(0, 0, 1)` back vector (right-handed Y-up). */
  static readonly BACK: ReadonlyVec3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Vec3(0, 0, 1),
  );

  //////// Properties

  x: number;
  y: number;
  z: number;

  //////// Constructor

  /** Creates a new vector. If no arguments are passed, a `(0, 0, 0)` vector is created. */
  constructor(x = 0, y = 0, z = 0) {
    this.x = x;
    this.y = y;
    this.z = z;
  }

  //////// Public methods

  /** Sets all three components. */
  set(x: number, y: number, z: number): this {
    this.x = x;
    this.y = y;
    this.z = z;
    return this;
  }

  /** Sets all three components to `s`. */
  setScalar(s: number): this {
    this.x = s;
    this.y = s;
    this.z = s;
    return this;
  }

  /** Resets this vector to `(0, 0, 0)`. */
  zero(): this {
    this.x = 0;
    this.y = 0;
    this.z = 0;
    return this;
  }

  /** Copies components from `v`. */
  copy(v: ReadonlyVec3): this {
    this.x = v.x;
    this.y = v.y;
    this.z = v.z;
    return this;
  }

  /** Returns a new `Vec3` with the same components. */
  clone(): Vec3 {
    return new Vec3(this.x, this.y, this.z);
  }

  /** Reads `(x, y, z)` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.x = array[offset];
    this.y = array[offset + 1];
    this.z = array[offset + 2];
    return this;
  }

  /** Writes `(x, y, z)` into an interleaved array/TypedArray starting at `offset`, or returns a new `[x, y, z]` tuple. */
  toArray(): [number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.x, this.y, this.z];
    }
    out[offset] = this.x;
    out[offset + 1] = this.y;
    out[offset + 2] = this.z;
    return out;
  }

  /**
   * Writes `(x, y, z, w)` as a 16-byte aligned 4-float vector (WGSL `vec3<f32>` / WebGL2 `std140` layout)
   * into `out` starting at `offset`, or returns a new `[x, y, z, w]` tuple.
   */
  toPaddedArray(out?: undefined, offset?: number, w?: number): [number, number, number, number];
  toPaddedArray<T extends MutableArrayLike<number>>(out: T, offset?: number, w?: number): T;
  toPaddedArray(out?: MutableArrayLike<number>, offset = 0, w = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.x, this.y, this.z, w];
    }
    out[offset] = this.x;
    out[offset + 1] = this.y;
    out[offset + 2] = this.z;
    out[offset + 3] = w;
    return out;
  }

  /** Reads `(x, y, z)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    zs: ArrayLike<number>,
    index: number,
  ): this {
    this.x = xs[index];
    this.y = ys[index];
    this.z = zs[index];
    return this;
  }

  /** Writes `(x, y, z)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    xs: MutableArrayLike<number>,
    ys: MutableArrayLike<number>,
    zs: MutableArrayLike<number>,
    index: number,
  ): this {
    xs[index] = this.x;
    ys[index] = this.y;
    zs[index] = this.z;
    return this;
  }

  //////// Arithmetic (in-place)

  /** Adds `v` to this vector. */
  add(v: ReadonlyVec3): this {
    this.x += v.x;
    this.y += v.y;
    this.z += v.z;
    return this;
  }

  /** Adds scalar `s` to all components. */
  addScalar(s: number): this {
    this.x += s;
    this.y += s;
    this.z += s;
    return this;
  }

  /** Adds `v * scale` to this vector (useful for ECS integration like `pos.addScaled(vel, dt)`). */
  addScaled(v: ReadonlyVec3, scale: number): this {
    this.x += v.x * scale;
    this.y += v.y * scale;
    this.z += v.z * scale;
    return this;
  }

  /** Subtracts `v` from this vector. */
  sub(v: ReadonlyVec3): this {
    this.x -= v.x;
    this.y -= v.y;
    this.z -= v.z;
    return this;
  }

  /** Subtracts scalar `s` from all components. */
  subScalar(s: number): this {
    this.x -= s;
    this.y -= s;
    this.z -= s;
    return this;
  }

  /** Multiplies this vector component-wise by `v`. */
  mul(v: ReadonlyVec3): this {
    this.x *= v.x;
    this.y *= v.y;
    this.z *= v.z;
    return this;
  }

  /** Scales all components by `s`. */
  scale(s: number): this {
    this.x *= s;
    this.y *= s;
    this.z *= s;
    return this;
  }

  /** Divides this vector component-wise by `v` (standard IEEE 754). */
  div(v: ReadonlyVec3): this {
    this.x /= v.x;
    this.y /= v.y;
    this.z /= v.z;
    return this;
  }

  /** Divides all components by scalar `s` (standard IEEE 754). */
  divScalar(s: number): this {
    this.x /= s;
    this.y /= s;
    this.z /= s;
    return this;
  }

  /** Negates all components. */
  negate(): this {
    this.x = -this.x;
    this.y = -this.y;
    this.z = -this.z;
    return this;
  }

  /** Sets each component to its absolute value. */
  abs(): this {
    this.x = Math.abs(this.x);
    this.y = Math.abs(this.y);
    this.z = Math.abs(this.z);
    return this;
  }

  /** Floors all components. */
  floor(): this {
    this.x = Math.floor(this.x);
    this.y = Math.floor(this.y);
    this.z = Math.floor(this.z);
    return this;
  }

  /** Ceils all components. */
  ceil(): this {
    this.x = Math.ceil(this.x);
    this.y = Math.ceil(this.y);
    this.z = Math.ceil(this.z);
    return this;
  }

  /** Rounds all components to the nearest integer. */
  round(): this {
    this.x = Math.round(this.x);
    this.y = Math.round(this.y);
    this.z = Math.round(this.z);
    return this;
  }

  /** Sets each component to the minimum of this vector and `v`. */
  min(v: ReadonlyVec3): this {
    if (v.x < this.x) this.x = v.x;
    if (v.y < this.y) this.y = v.y;
    if (v.z < this.z) this.z = v.z;
    return this;
  }

  /** Sets each component to the maximum of this vector and `v`. */
  max(v: ReadonlyVec3): this {
    if (v.x > this.x) this.x = v.x;
    if (v.y > this.y) this.y = v.y;
    if (v.z > this.z) this.z = v.z;
    return this;
  }

  /** Clamps each component between the corresponding components of `min` and `max`. */
  clamp(min: ReadonlyVec3, max: ReadonlyVec3): this {
    this.x = Math.max(min.x, Math.min(max.x, this.x));
    this.y = Math.max(min.y, Math.min(max.y, this.y));
    this.z = Math.max(min.z, Math.min(max.z, this.z));
    return this;
  }

  /** Clamps all components between scalar `min` and `max`. */
  clampScalar(min: number, max: number): this {
    this.x = Math.max(min, Math.min(max, this.x));
    this.y = Math.max(min, Math.min(max, this.y));
    this.z = Math.max(min, Math.min(max, this.z));
    return this;
  }

  //////// Length, normalization & distance

  /** Returns the squared Euclidean length of this vector. */
  lengthSq(): number {
    return this.x * this.x + this.y * this.y + this.z * this.z;
  }

  /** Returns the Euclidean length of this vector. */
  length(): number {
    return Math.hypot(this.x, this.y, this.z);
  }

  /** Returns the Manhattan (L1) length of this vector. */
  manhattanLength(): number {
    return Math.abs(this.x) + Math.abs(this.y) + Math.abs(this.z);
  }

  /**
   * Normalizes this vector to unit length.
   * Safe for zero vectors: leaves `(0, 0, 0)` unchanged instead of producing `NaN`.
   */
  normalize(): this {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z;
    if (lenSq > 0) {
      const invLen = 1 / Math.sqrt(lenSq);
      this.x *= invLen;
      this.y *= invLen;
      this.z *= invLen;
    }
    return this;
  }

  /**
   * Normalizes this vector to unit length and returns its original length.
   * Safe for zero vectors: leaves `(0, 0, 0)` unchanged and returns `0`.
   */
  normalizeAndGetLength(): number {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z;
    if (lenSq > 0) {
      const len = Math.sqrt(lenSq);
      const invLen = 1 / len;
      this.x *= invLen;
      this.y *= invLen;
      this.z *= invLen;
      return len;
    }
    return 0;
  }

  /**
   * Sets this vector's length while preserving its direction.
   * Safe for zero vectors: leaves `(0, 0, 0)` unchanged.
   */
  setLength(length: number): this {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z;
    if (lenSq > 0) {
      const factor = length / Math.sqrt(lenSq);
      this.x *= factor;
      this.y *= factor;
      this.z *= factor;
    }
    return this;
  }

  /** Clamps this vector's length to `[min, max]`. */
  clampLength(min: number, max: number): this {
    const lenSq = this.x * this.x + this.y * this.y + this.z * this.z;
    if (lenSq > 0) {
      const len = Math.sqrt(lenSq);
      const clamped = Math.max(min, Math.min(max, len));
      if (clamped !== len) {
        const factor = clamped / len;
        this.x *= factor;
        this.y *= factor;
        this.z *= factor;
      }
    }
    return this;
  }

  /** Returns the dot product of this vector and `v`. */
  dot(v: ReadonlyVec3): number {
    return this.x * v.x + this.y * v.y + this.z * v.z;
  }

  /** Sets this vector to the 3D cross product `this × v`. */
  cross(v: ReadonlyVec3): this {
    const ax = this.x;
    const ay = this.y;
    const az = this.z;
    const bx = v.x;
    const by = v.y;
    const bz = v.z;
    this.x = ay * bz - az * by;
    this.y = az * bx - ax * bz;
    this.z = ax * by - ay * bx;
    return this;
  }

  /** Returns the squared Euclidean distance from this vector to `v`. */
  distanceToSq(v: ReadonlyVec3): number {
    const dx = this.x - v.x;
    const dy = this.y - v.y;
    const dz = this.z - v.z;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns the Euclidean distance from this vector to `v`. */
  distanceTo(v: ReadonlyVec3): number {
    return Math.hypot(this.x - v.x, this.y - v.y, this.z - v.z);
  }

  /** Returns the Manhattan (L1) distance from this vector to `v`. */
  manhattanDistanceTo(v: ReadonlyVec3): number {
    return Math.abs(this.x - v.x) + Math.abs(this.y - v.y) + Math.abs(this.z - v.z);
  }

  //////// Interpolation & movement

  /** Linearly interpolates this vector toward `v` by factor `t`. */
  lerp(v: ReadonlyVec3, t: number): this {
    this.x += (v.x - this.x) * t;
    this.y += (v.y - this.y) * t;
    this.z += (v.z - this.z) * t;
    return this;
  }

  /**
   * Spherically linearly interpolates this vector toward `v` by factor `t`.
   * Interpolates direction along the shortest great-circle arc and linearly interpolates magnitude.
   */
  slerp(v: ReadonlyVec3, t: number): this {
    Vec3.slerp(this, v, t, this);
    return this;
  }

  /** Moves this vector toward `target` by at most `maxDelta` units. */
  moveTowards(target: ReadonlyVec3, maxDelta: number): this {
    const dx = target.x - this.x;
    const dy = target.y - this.y;
    const dz = target.z - this.z;
    const distSq = dx * dx + dy * dy + dz * dz;
    if (distSq === 0 || (maxDelta >= 0 && distSq <= maxDelta * maxDelta)) {
      this.x = target.x;
      this.y = target.y;
      this.z = target.z;
      return this;
    }
    const factor = maxDelta / Math.sqrt(distSq);
    this.x += dx * factor;
    this.y += dy * factor;
    this.z += dz * factor;
    return this;
  }

  //////// Angles, rotation & geometry

  /** Returns the unsigned angle in radians `[0, PI]` between this vector and `v` (`0` if either is zero). */
  angleTo(v: ReadonlyVec3): number {
    const denom = Math.sqrt(
      (this.x * this.x + this.y * this.y + this.z * this.z) * (v.x * v.x + v.y * v.y + v.z * v.z),
    );
    if (denom === 0) return 0;
    const cos = Math.max(-1, Math.min(1, (this.x * v.x + this.y * v.y + this.z * v.z) / denom));
    return Math.acos(cos);
  }

  /** Returns the signed angle in radians `[-PI, PI]` from this vector to `v` around `axis`. */
  signedAngleTo(v: ReadonlyVec3, axis: ReadonlyVec3): number {
    const cx = this.y * v.z - this.z * v.y;
    const cy = this.z * v.x - this.x * v.z;
    const cz = this.x * v.y - this.y * v.x;
    const angle = Math.atan2(Math.hypot(cx, cy, cz), this.x * v.x + this.y * v.y + this.z * v.z);
    return cx * axis.x + cy * axis.y + cz * axis.z < 0 ? -angle : angle;
  }

  /** Rotates this vector counter-clockwise by `radians` around the X-axis. */
  rotateX(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const y = this.y;
    const z = this.z;
    this.y = y * cos - z * sin;
    this.z = y * sin + z * cos;
    return this;
  }

  /** Rotates this vector counter-clockwise by `radians` around the Y-axis. */
  rotateY(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const x = this.x;
    const z = this.z;
    this.x = x * cos + z * sin;
    this.z = -x * sin + z * cos;
    return this;
  }

  /** Rotates this vector counter-clockwise by `radians` around the Z-axis. */
  rotateZ(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const x = this.x;
    const y = this.y;
    this.x = x * cos - y * sin;
    this.y = x * sin + y * cos;
    return this;
  }

  /**
   * Rotates this vector counter-clockwise by `radians` around an arbitrary `axis` (Rodrigues' formula).
   * Safe for zero axis: leaves this vector unchanged.
   */
  rotateAroundAxis(axis: ReadonlyVec3, radians: number): this {
    const axisLenSq = axis.x * axis.x + axis.y * axis.y + axis.z * axis.z;
    if (axisLenSq === 0) return this;
    const invAxisLen = 1 / Math.sqrt(axisLenSq);
    const kx = axis.x * invAxisLen;
    const ky = axis.y * invAxisLen;
    const kz = axis.z * invAxisLen;

    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const oneMinusCos = 1 - cos;

    const vx = this.x;
    const vy = this.y;
    const vz = this.z;

    const dot = kx * vx + ky * vy + kz * vz;
    const cx = ky * vz - kz * vy;
    const cy = kz * vx - kx * vz;
    const cz = kx * vy - ky * vx;

    this.x = vx * cos + cx * sin + kx * dot * oneMinusCos;
    this.y = vy * cos + cy * sin + ky * dot * oneMinusCos;
    this.z = vz * cos + cz * sin + kz * dot * oneMinusCos;
    return this;
  }

  /** Reflects this vector across a plane with unit normal `normal`. */
  reflect(normal: ReadonlyVec3): this {
    const dot2 = 2 * (this.x * normal.x + this.y * normal.y + this.z * normal.z);
    this.x -= dot2 * normal.x;
    this.y -= dot2 * normal.y;
    this.z -= dot2 * normal.z;
    return this;
  }

  /**
   * Refracts this unit incident vector across a plane with unit normal `normal` and
   * ratio of indices of refraction `eta` (`n1 / n2`), matching GLSL/WGSL `refract(I, N, eta)`.
   * Sets to `(0, 0, 0)` on total internal reflection.
   */
  refract(normal: ReadonlyVec3, eta: number): this {
    const ix = this.x;
    const iy = this.y;
    const iz = this.z;
    const nx = normal.x;
    const ny = normal.y;
    const nz = normal.z;
    const nDotI = nx * ix + ny * iy + nz * iz;
    const k = 1 - eta * eta * (1 - nDotI * nDotI);
    if (k < 0) {
      this.x = 0;
      this.y = 0;
      this.z = 0;
      return this;
    }
    const scale = eta * nDotI + Math.sqrt(k);
    this.x = eta * ix - scale * nx;
    this.y = eta * iy - scale * ny;
    this.z = eta * iz - scale * nz;
    return this;
  }

  /** Projects this vector onto `onto`. Sets to `(0, 0, 0)` if `onto` is zero. */
  project(onto: ReadonlyVec3): this {
    const denom = onto.x * onto.x + onto.y * onto.y + onto.z * onto.z;
    if (denom === 0) {
      this.x = 0;
      this.y = 0;
      this.z = 0;
      return this;
    }
    const factor = (this.x * onto.x + this.y * onto.y + this.z * onto.z) / denom;
    this.x = onto.x * factor;
    this.y = onto.y * factor;
    this.z = onto.z * factor;
    return this;
  }

  /** Projects this vector onto a plane defined by `planeNormal`. Leaves unchanged if `planeNormal` is zero. */
  projectOnPlane(planeNormal: ReadonlyVec3): this {
    const denom =
      planeNormal.x * planeNormal.x + planeNormal.y * planeNormal.y + planeNormal.z * planeNormal.z;
    if (denom === 0) return this;
    const factor =
      (this.x * planeNormal.x + this.y * planeNormal.y + this.z * planeNormal.z) / denom;
    this.x -= planeNormal.x * factor;
    this.y -= planeNormal.y * factor;
    this.z -= planeNormal.z * factor;
    return this;
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this vector strictly equals `v`. */
  equals(v: ReadonlyVec3): boolean {
    return this.x === v.x && this.y === v.y && this.z === v.z;
  }

  /** Returns `true` if all components are within `epsilon` of `v`. */
  approxEquals(v: ReadonlyVec3, epsilon = Vec3.EPSILON): boolean {
    return (
      Math.abs(this.x - v.x) <= epsilon &&
      Math.abs(this.y - v.y) <= epsilon &&
      Math.abs(this.z - v.z) <= epsilon
    );
  }

  /** Returns `true` if all components are within `epsilon` of `0`. */
  isZero(epsilon = 0): boolean {
    return (
      Math.abs(this.x) <= epsilon && Math.abs(this.y) <= epsilon && Math.abs(this.z) <= epsilon
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return Number.isFinite(this.x) && Number.isFinite(this.y) && Number.isFinite(this.z);
  }

  toString(): string {
    return `Vec3(${this.x}, ${this.y}, ${this.z})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `v` into `out`. */
  static from(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    return out.set(v.x, v.y, v.z);
  }

  /** Reads `(x, y, z)` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Vec3()): Vec3 {
    return out.fromArray(array, offset);
  }

  /** Writes `(x, y, z)` of `v` into an interleaved array/TypedArray starting at `offset`, or returns a new `[x, y, z]` tuple. */
  static toArray(v: ReadonlyVec3): [number, number, number];
  static toArray<T extends MutableArrayLike<number>>(v: ReadonlyVec3, out: T, offset?: number): T;
  static toArray(
    v: ReadonlyVec3,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [v.x, v.y, v.z];
    }
    out[offset] = v.x;
    out[offset + 1] = v.y;
    out[offset + 2] = v.z;
    return out;
  }

  /** Reads `(x, y, z)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    zs: ArrayLike<number>,
    index: number,
    out = new Vec3(),
  ): Vec3 {
    return out.fromSoA(xs, ys, zs, index);
  }

  // Static Non-Destructive Operations (Zero-Alloc with `out`)

  static add(a: ReadonlyVec3, b: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = a.x + b.x;
    out.y = a.y + b.y;
    out.z = a.z + b.z;
    return out;
  }

  static addScalar(a: ReadonlyVec3, s: number, out = new Vec3()): Vec3 {
    out.x = a.x + s;
    out.y = a.y + s;
    out.z = a.z + s;
    return out;
  }

  static addScaled(a: ReadonlyVec3, b: ReadonlyVec3, scale: number, out = new Vec3()): Vec3 {
    out.x = a.x + b.x * scale;
    out.y = a.y + b.y * scale;
    out.z = a.z + b.z * scale;
    return out;
  }

  static sub(a: ReadonlyVec3, b: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = a.x - b.x;
    out.y = a.y - b.y;
    out.z = a.z - b.z;
    return out;
  }

  static subScalar(a: ReadonlyVec3, s: number, out = new Vec3()): Vec3 {
    out.x = a.x - s;
    out.y = a.y - s;
    out.z = a.z - s;
    return out;
  }

  static mul(a: ReadonlyVec3, b: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = a.x * b.x;
    out.y = a.y * b.y;
    out.z = a.z * b.z;
    return out;
  }

  static scale(a: ReadonlyVec3, s: number, out = new Vec3()): Vec3 {
    out.x = a.x * s;
    out.y = a.y * s;
    out.z = a.z * s;
    return out;
  }

  static div(a: ReadonlyVec3, b: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = a.x / b.x;
    out.y = a.y / b.y;
    out.z = a.z / b.z;
    return out;
  }

  static divScalar(a: ReadonlyVec3, s: number, out = new Vec3()): Vec3 {
    out.x = a.x / s;
    out.y = a.y / s;
    out.z = a.z / s;
    return out;
  }

  static negate(a: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = -a.x;
    out.y = -a.y;
    out.z = -a.z;
    return out;
  }

  static abs(a: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = Math.abs(a.x);
    out.y = Math.abs(a.y);
    out.z = Math.abs(a.z);
    return out;
  }

  static floor(a: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = Math.floor(a.x);
    out.y = Math.floor(a.y);
    out.z = Math.floor(a.z);
    return out;
  }

  static ceil(a: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = Math.ceil(a.x);
    out.y = Math.ceil(a.y);
    out.z = Math.ceil(a.z);
    return out;
  }

  static round(a: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = Math.round(a.x);
    out.y = Math.round(a.y);
    out.z = Math.round(a.z);
    return out;
  }

  static min(a: ReadonlyVec3, b: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = a.x < b.x ? a.x : b.x;
    out.y = a.y < b.y ? a.y : b.y;
    out.z = a.z < b.z ? a.z : b.z;
    return out;
  }

  static max(a: ReadonlyVec3, b: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = a.x > b.x ? a.x : b.x;
    out.y = a.y > b.y ? a.y : b.y;
    out.z = a.z > b.z ? a.z : b.z;
    return out;
  }

  static clamp(a: ReadonlyVec3, min: ReadonlyVec3, max: ReadonlyVec3, out = new Vec3()): Vec3 {
    out.x = Math.max(min.x, Math.min(max.x, a.x));
    out.y = Math.max(min.y, Math.min(max.y, a.y));
    out.z = Math.max(min.z, Math.min(max.z, a.z));
    return out;
  }

  static clampScalar(a: ReadonlyVec3, min: number, max: number, out = new Vec3()): Vec3 {
    out.x = Math.max(min, Math.min(max, a.x));
    out.y = Math.max(min, Math.min(max, a.y));
    out.z = Math.max(min, Math.min(max, a.z));
    return out;
  }

  static normalize(a: ReadonlyVec3, out = new Vec3()): Vec3 {
    const lenSq = a.x * a.x + a.y * a.y + a.z * a.z;
    if (lenSq > 0) {
      const invLen = 1 / Math.sqrt(lenSq);
      out.x = a.x * invLen;
      out.y = a.y * invLen;
      out.z = a.z * invLen;
    } else {
      out.x = 0;
      out.y = 0;
      out.z = 0;
    }
    return out;
  }

  static setLength(a: ReadonlyVec3, length: number, out = new Vec3()): Vec3 {
    const lenSq = a.x * a.x + a.y * a.y + a.z * a.z;
    if (lenSq > 0) {
      const factor = length / Math.sqrt(lenSq);
      out.x = a.x * factor;
      out.y = a.y * factor;
      out.z = a.z * factor;
    } else {
      out.x = 0;
      out.y = 0;
      out.z = 0;
    }
    return out;
  }

  static clampLength(a: ReadonlyVec3, min: number, max: number, out = new Vec3()): Vec3 {
    const lenSq = a.x * a.x + a.y * a.y + a.z * a.z;
    if (lenSq > 0) {
      const len = Math.sqrt(lenSq);
      const clamped = Math.max(min, Math.min(max, len));
      const factor = clamped / len;
      out.x = a.x * factor;
      out.y = a.y * factor;
      out.z = a.z * factor;
    } else {
      out.x = 0;
      out.y = 0;
      out.z = 0;
    }
    return out;
  }

  static cross(a: ReadonlyVec3, b: ReadonlyVec3, out = new Vec3()): Vec3 {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const bx = b.x;
    const by = b.y;
    const bz = b.z;
    out.x = ay * bz - az * by;
    out.y = az * bx - ax * bz;
    out.z = ax * by - ay * bx;
    return out;
  }

  static lerp(a: ReadonlyVec3, b: ReadonlyVec3, t: number, out = new Vec3()): Vec3 {
    out.x = a.x + (b.x - a.x) * t;
    out.y = a.y + (b.y - a.y) * t;
    out.z = a.z + (b.z - a.z) * t;
    return out;
  }

  /**
   * Spherically linearly interpolates from `a` to `b` by factor `t` into `out`.
   * Interpolates direction along the shortest great-circle arc and linearly interpolates magnitude.
   */
  static slerp(a: ReadonlyVec3, b: ReadonlyVec3, t: number, out = new Vec3()): Vec3 {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const bx = b.x;
    const by = b.y;
    const bz = b.z;

    const lenA = Math.hypot(ax, ay, az);
    const lenB = Math.hypot(bx, by, bz);
    if (lenA === 0 || lenB === 0) {
      out.x = ax + (bx - ax) * t;
      out.y = ay + (by - ay) * t;
      out.z = az + (bz - az) * t;
      return out;
    }

    const invA = 1 / lenA;
    const invB = 1 / lenB;
    const uax = ax * invA;
    const uay = ay * invA;
    const uaz = az * invA;
    const ubx = bx * invB;
    const uby = by * invB;
    const ubz = bz * invB;

    const len = lenA + (lenB - lenA) * t;
    let dot = uax * ubx + uay * uby + uaz * ubz;
    if (dot > 1) dot = 1;
    else if (dot < -1) dot = -1;

    if (dot > 1 - 1e-6) {
      // Nearly parallel: normalized linear blend avoids sin(theta) -> 0 division
      const dx = uax + (ubx - uax) * t;
      const dy = uay + (uby - uay) * t;
      const dz = uaz + (ubz - uaz) * t;
      const dLen = Math.hypot(dx, dy, dz);
      if (dLen === 0) {
        out.x = 0;
        out.y = 0;
        out.z = 0;
        return out;
      }
      const s = len / dLen;
      out.x = dx * s;
      out.y = dy * s;
      out.z = dz * s;
      return out;
    }

    if (dot < -1 + 1e-6) {
      // Antipodal (180°): rotate deterministically through an orthogonal axis
      let ox: number;
      let oy: number;
      let oz: number;
      if (Math.abs(uax) < 0.9) {
        // cross(ua, (1, 0, 0)) = (0, uaz, -uay)
        ox = 0;
        oy = uaz;
        oz = -uay;
      } else {
        // cross(ua, (0, 1, 0)) = (-uaz, 0, uax)
        ox = -uaz;
        oy = 0;
        oz = uax;
      }
      const oInv = 1 / Math.hypot(ox, oy, oz);
      ox *= oInv;
      oy *= oInv;
      oz *= oInv;
      const angle = Math.PI * t;
      const c = Math.cos(angle) * len;
      const s = Math.sin(angle) * len;
      out.x = uax * c + ox * s;
      out.y = uay * c + oy * s;
      out.z = uaz * c + oz * s;
      return out;
    }

    const theta = Math.acos(dot);
    const invSin = 1 / Math.sin(theta);
    const s0 = Math.sin((1 - t) * theta) * invSin * len;
    const s1 = Math.sin(t * theta) * invSin * len;
    out.x = uax * s0 + ubx * s1;
    out.y = uay * s0 + uby * s1;
    out.z = uaz * s0 + ubz * s1;
    return out;
  }

  static moveTowards(
    current: ReadonlyVec3,
    target: ReadonlyVec3,
    maxDelta: number,
    out = new Vec3(),
  ): Vec3 {
    const dx = target.x - current.x;
    const dy = target.y - current.y;
    const dz = target.z - current.z;
    const distSq = dx * dx + dy * dy + dz * dz;
    if (distSq === 0 || (maxDelta >= 0 && distSq <= maxDelta * maxDelta)) {
      out.x = target.x;
      out.y = target.y;
      out.z = target.z;
      return out;
    }
    const factor = maxDelta / Math.sqrt(distSq);
    out.x = current.x + dx * factor;
    out.y = current.y + dy * factor;
    out.z = current.z + dz * factor;
    return out;
  }

  static rotateX(a: ReadonlyVec3, radians: number, out = new Vec3()): Vec3 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const y = a.y;
    const z = a.z;
    out.x = a.x;
    out.y = y * cos - z * sin;
    out.z = y * sin + z * cos;
    return out;
  }

  static rotateY(a: ReadonlyVec3, radians: number, out = new Vec3()): Vec3 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const x = a.x;
    const z = a.z;
    out.x = x * cos + z * sin;
    out.y = a.y;
    out.z = -x * sin + z * cos;
    return out;
  }

  static rotateZ(a: ReadonlyVec3, radians: number, out = new Vec3()): Vec3 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const x = a.x;
    const y = a.y;
    out.x = x * cos - y * sin;
    out.y = x * sin + y * cos;
    out.z = a.z;
    return out;
  }

  static rotateAroundAxis(
    a: ReadonlyVec3,
    axis: ReadonlyVec3,
    radians: number,
    out = new Vec3(),
  ): Vec3 {
    const axisLenSq = axis.x * axis.x + axis.y * axis.y + axis.z * axis.z;
    if (axisLenSq === 0) {
      out.x = a.x;
      out.y = a.y;
      out.z = a.z;
      return out;
    }
    const invAxisLen = 1 / Math.sqrt(axisLenSq);
    const kx = axis.x * invAxisLen;
    const ky = axis.y * invAxisLen;
    const kz = axis.z * invAxisLen;

    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const oneMinusCos = 1 - cos;

    const vx = a.x;
    const vy = a.y;
    const vz = a.z;

    const dot = kx * vx + ky * vy + kz * vz;
    const cx = ky * vz - kz * vy;
    const cy = kz * vx - kx * vz;
    const cz = kx * vy - ky * vx;

    out.x = vx * cos + cx * sin + kx * dot * oneMinusCos;
    out.y = vy * cos + cy * sin + ky * dot * oneMinusCos;
    out.z = vz * cos + cz * sin + kz * dot * oneMinusCos;
    return out;
  }

  /**
   * Computes the vector triple product `(a × b) × c = b(a·c) - a(b·c)` into `out`
   * (useful for GJK simplex search directions).
   */
  static tripleProduct(a: ReadonlyVec3, b: ReadonlyVec3, c: ReadonlyVec3, out = new Vec3()): Vec3 {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const bx = b.x;
    const by = b.y;
    const bz = b.z;
    const cx = c.x;
    const cy = c.y;
    const cz = c.z;
    const ac = ax * cx + ay * cy + az * cz;
    const bc = bx * cx + by * cy + bz * cz;
    out.x = bx * ac - ax * bc;
    out.y = by * ac - ay * bc;
    out.z = bz * ac - az * bc;
    return out;
  }

  /**
   * Builds a right-handed orthonormal tangent basis `(outT1, outT2)` perpendicular to `normal`
   * such that `outT1 × outT2 ≈ normalize(normal)` (Duff et al. 2017, singularity-free and zero-alloc).
   * Useful for contact friction tangent bases in physics engines and shading tangent frames.
   */
  static orthonormalBasis(normal: ReadonlyVec3, outT1: Vec3, outT2: Vec3): void {
    const len = Math.hypot(normal.x, normal.y, normal.z);
    if (len === 0) {
      outT1.set(1, 0, 0);
      outT2.set(0, 1, 0);
      return;
    }
    const inv = 1 / len;
    const nx = normal.x * inv;
    const ny = normal.y * inv;
    const nz = normal.z * inv;
    const sign = nz >= 0 ? 1 : -1;
    const a = -1 / (sign + nz);
    const b = nx * ny * a;
    outT1.set(1 + sign * nx * nx * a, sign * b, -sign * nx);
    outT2.set(b, sign + ny * ny * a, -ny);
  }

  static reflect(a: ReadonlyVec3, normal: ReadonlyVec3, out = new Vec3()): Vec3 {
    const dot2 = 2 * (a.x * normal.x + a.y * normal.y + a.z * normal.z);
    out.x = a.x - dot2 * normal.x;
    out.y = a.y - dot2 * normal.y;
    out.z = a.z - dot2 * normal.z;
    return out;
  }

  /**
   * Computes the refracted vector of unit incident `a` across unit `normal` with index ratio `eta`,
   * matching GLSL/WGSL `refract(I, N, eta)`. Writes `(0, 0, 0)` on total internal reflection.
   */
  static refract(a: ReadonlyVec3, normal: ReadonlyVec3, eta: number, out = new Vec3()): Vec3 {
    const ix = a.x;
    const iy = a.y;
    const iz = a.z;
    const nx = normal.x;
    const ny = normal.y;
    const nz = normal.z;
    const nDotI = nx * ix + ny * iy + nz * iz;
    const k = 1 - eta * eta * (1 - nDotI * nDotI);
    if (k < 0) {
      out.x = 0;
      out.y = 0;
      out.z = 0;
      return out;
    }
    const scale = eta * nDotI + Math.sqrt(k);
    out.x = eta * ix - scale * nx;
    out.y = eta * iy - scale * ny;
    out.z = eta * iz - scale * nz;
    return out;
  }

  static project(a: ReadonlyVec3, onto: ReadonlyVec3, out = new Vec3()): Vec3 {
    const denom = onto.x * onto.x + onto.y * onto.y + onto.z * onto.z;
    if (denom === 0) {
      out.x = 0;
      out.y = 0;
      out.z = 0;
      return out;
    }
    const factor = (a.x * onto.x + a.y * onto.y + a.z * onto.z) / denom;
    out.x = onto.x * factor;
    out.y = onto.y * factor;
    out.z = onto.z * factor;
    return out;
  }

  static projectOnPlane(a: ReadonlyVec3, planeNormal: ReadonlyVec3, out = new Vec3()): Vec3 {
    const denom =
      planeNormal.x * planeNormal.x + planeNormal.y * planeNormal.y + planeNormal.z * planeNormal.z;
    if (denom === 0) {
      out.x = a.x;
      out.y = a.y;
      out.z = a.z;
      return out;
    }
    const factor = (a.x * planeNormal.x + a.y * planeNormal.y + a.z * planeNormal.z) / denom;
    out.x = a.x - planeNormal.x * factor;
    out.y = a.y - planeNormal.y * factor;
    out.z = a.z - planeNormal.z * factor;
    return out;
  }

  //////// Static scalar operations

  static dot(a: ReadonlyVec3, b: ReadonlyVec3): number {
    return a.x * b.x + a.y * b.y + a.z * b.z;
  }

  static lengthSq(a: ReadonlyVec3): number {
    return a.x * a.x + a.y * a.y + a.z * a.z;
  }

  static length(a: ReadonlyVec3): number {
    return Math.hypot(a.x, a.y, a.z);
  }

  static distanceSq(a: ReadonlyVec3, b: ReadonlyVec3): number {
    const dx = a.x - b.x;
    const dy = a.y - b.y;
    const dz = a.z - b.z;
    return dx * dx + dy * dy + dz * dz;
  }

  static distance(a: ReadonlyVec3, b: ReadonlyVec3): number {
    return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
  }

  static angleBetween(a: ReadonlyVec3, b: ReadonlyVec3): number {
    const denom = Math.sqrt(
      (a.x * a.x + a.y * a.y + a.z * a.z) * (b.x * b.x + b.y * b.y + b.z * b.z),
    );
    if (denom === 0) return 0;
    const cos = Math.max(-1, Math.min(1, (a.x * b.x + a.y * b.y + a.z * b.z) / denom));
    return Math.acos(cos);
  }

  static signedAngleBetween(a: ReadonlyVec3, b: ReadonlyVec3, axis: ReadonlyVec3): number {
    const cx = a.y * b.z - a.z * b.y;
    const cy = a.z * b.x - a.x * b.z;
    const cz = a.x * b.y - a.y * b.x;
    const angle = Math.atan2(Math.hypot(cx, cy, cz), a.x * b.x + a.y * b.y + a.z * b.z);
    return cx * axis.x + cy * axis.y + cz * axis.z < 0 ? -angle : angle;
  }

  static equals(a: ReadonlyVec3, b: ReadonlyVec3): boolean {
    return a.x === b.x && a.y === b.y && a.z === b.z;
  }

  static approxEquals(a: ReadonlyVec3, b: ReadonlyVec3, epsilon = Vec3.EPSILON): boolean {
    return (
      Math.abs(a.x - b.x) <= epsilon &&
      Math.abs(a.y - b.y) <= epsilon &&
      Math.abs(a.z - b.z) <= epsilon
    );
  }
}
