import type { MutableArrayLike } from "../core/types.js";
import { Vec2 } from "./Vec2.js";
import type { ReadonlyVec2 } from "./Vec2.js";
import { EPSILON } from "../core/scalar.js";

/**
 * A mutable 2x2 column-major matrix-like object.
 *
 * Matrix layout (`m{row}{col}`):
 * ```
 * | m00  m01 |
 * | m10  m11 |
 * ```
 * Column-major order: `[m00, m10, m01, m11]`.
 */
export interface Mat2Like {
  m00: number;
  m10: number;
  m01: number;
  m11: number;
}

/** A read-only 2x2 column-major matrix-like object. */
export interface ReadonlyMat2 {
  readonly m00: number;
  readonly m10: number;
  readonly m01: number;
  readonly m11: number;
}

/**
 * 2x2 column-major matrix
 */
export class Mat2 implements Mat2Like {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 4;

  /** Frozen 2x2 identity matrix. */
  static readonly IDENTITY: ReadonlyMat2 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Mat2(1, 0, 0, 1),
  );
  /** Frozen 2x2 zero matrix. */
  static readonly ZERO: ReadonlyMat2 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Mat2(0, 0, 0, 0),
  );

  //////// Properties

  /** Row 0, column 0 (index 0 in column-major order). */
  m00: number;
  /** Row 1, column 0 (index 1 in column-major order). */
  m10: number;
  /** Row 0, column 1 (index 2 in column-major order). */
  m01: number;
  /** Row 1, column 1 (index 3 in column-major order). */
  m11: number;

  //////// Constructor

  /**
   * Creates a new 2x2 matrix in column-major order (`m00, m10, m01, m11`).
   * If no arguments are passed, an identity matrix is created.
   */
  constructor(m00 = 1, m10 = 0, m01 = 0, m11 = 1) {
    this.m00 = m00;
    this.m10 = m10;
    this.m01 = m01;
    this.m11 = m11;
  }

  //////// Public methods

  /** Sets all four elements in column-major order (`m00, m10, m01, m11`). */
  set(m00: number, m10: number, m01: number, m11: number): this {
    this.m00 = m00;
    this.m10 = m10;
    this.m01 = m01;
    this.m11 = m11;
    return this;
  }

  /** Sets all four elements in row-major order (`m00, m01, m10, m11`). */
  setRowMajor(m00: number, m01: number, m10: number, m11: number): this {
    this.m00 = m00;
    this.m10 = m10;
    this.m01 = m01;
    this.m11 = m11;
    return this;
  }

  /** Resets this matrix to the identity matrix. */
  identity(): this {
    this.m00 = 1;
    this.m10 = 0;
    this.m01 = 0;
    this.m11 = 1;
    return this;
  }

  /** Resets all elements of this matrix to `0`. */
  zero(): this {
    this.m00 = 0;
    this.m10 = 0;
    this.m01 = 0;
    this.m11 = 0;
    return this;
  }

  /** Copies elements from `m`. */
  copy(m: ReadonlyMat2): this {
    this.m00 = m.m00;
    this.m10 = m.m10;
    this.m01 = m.m01;
    this.m11 = m.m11;
    return this;
  }

  /** Returns a new `Mat2` with the same elements. */
  clone(): Mat2 {
    return new Mat2(this.m00, this.m10, this.m01, this.m11);
  }

  /** Reads `[m00, m10, m01, m11]` from a column-major array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.m00 = array[offset];
    this.m10 = array[offset + 1];
    this.m01 = array[offset + 2];
    this.m11 = array[offset + 3];
    return this;
  }

  /**
   * Writes `[m00, m10, m01, m11]` in column-major order into an array/TypedArray starting at `offset`,
   * or returns a new `[m00, m10, m01, m11]` tuple.
   */
  toArray(): [number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.m00, this.m10, this.m01, this.m11];
    }
    out[offset] = this.m00;
    out[offset + 1] = this.m10;
    out[offset + 2] = this.m01;
    out[offset + 3] = this.m11;
    return out;
  }

  /**
   * Reads an 8-float WebGL2 `std140` padded column-major 2x2 matrix
   * `[m00, m10, _, _, m01, m11, _, _]` starting at `offset`.
   */
  fromPaddedArray(array: ArrayLike<number>, offset = 0): this {
    this.m00 = array[offset];
    this.m10 = array[offset + 1];
    this.m01 = array[offset + 4];
    this.m11 = array[offset + 5];
    return this;
  }

  /**
   * Writes an 8-float WebGL2 `std140` padded column-major 2x2 matrix
   * `[m00, m10, 0, 0, m01, m11, 0, 0]` into `out` starting at `offset`,
   * or returns a new 8-element tuple.
   */
  toPaddedArray(): [number, number, number, number, number, number, number, number];
  toPaddedArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toPaddedArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.m00, this.m10, 0, 0, this.m01, this.m11, 0, 0];
    }
    out[offset] = this.m00;
    out[offset + 1] = this.m10;
    out[offset + 2] = 0;
    out[offset + 3] = 0;
    out[offset + 4] = this.m01;
    out[offset + 5] = this.m11;
    out[offset + 6] = 0;
    out[offset + 7] = 0;
    return out;
  }

  /** Sets columns 0 and 1 from `col0` and `col1`. */
  fromColumns(col0: ReadonlyVec2, col1: ReadonlyVec2): this {
    this.m00 = col0.x;
    this.m10 = col0.y;
    this.m01 = col1.x;
    this.m11 = col1.y;
    return this;
  }

  /** Sets rows 0 and 1 from `row0` and `row1`. */
  fromRows(row0: ReadonlyVec2, row1: ReadonlyVec2): this {
    this.m00 = row0.x;
    this.m10 = row1.x;
    this.m01 = row0.y;
    this.m11 = row1.y;
    return this;
  }

  /** Extracts column `index` (`0` or `1`) into `out`. */
  getColumn(index: 0 | 1, out = new Vec2()): Vec2 {
    if (index === 0) {
      return out.set(this.m00, this.m10);
    }
    return out.set(this.m01, this.m11);
  }

  /** Sets column `index` (`0` or `1`) from `v`. */
  setColumn(index: 0 | 1, v: ReadonlyVec2): this {
    if (index === 0) {
      this.m00 = v.x;
      this.m10 = v.y;
    } else {
      this.m01 = v.x;
      this.m11 = v.y;
    }
    return this;
  }

  /** Extracts row `index` (`0` or `1`) into `out`. */
  getRow(index: 0 | 1, out = new Vec2()): Vec2 {
    if (index === 0) {
      return out.set(this.m00, this.m01);
    }
    return out.set(this.m10, this.m11);
  }

  /** Sets row `index` (`0` or `1`) from `v`. */
  setRow(index: 0 | 1, v: ReadonlyVec2): this {
    if (index === 0) {
      this.m00 = v.x;
      this.m01 = v.y;
    } else {
      this.m10 = v.x;
      this.m11 = v.y;
    }
    return this;
  }

  //////// Arithmetic (in-place)

  /** Adds `m` element-wise to this matrix. */
  add(m: ReadonlyMat2): this {
    this.m00 += m.m00;
    this.m10 += m.m10;
    this.m01 += m.m01;
    this.m11 += m.m11;
    return this;
  }

  /** Adds `m * scale` element-wise to this matrix. */
  addScaled(m: ReadonlyMat2, scale: number): this {
    this.m00 += m.m00 * scale;
    this.m10 += m.m10 * scale;
    this.m01 += m.m01 * scale;
    this.m11 += m.m11 * scale;
    return this;
  }

  /** Subtracts `m` element-wise from this matrix. */
  sub(m: ReadonlyMat2): this {
    this.m00 -= m.m00;
    this.m10 -= m.m10;
    this.m01 -= m.m01;
    this.m11 -= m.m11;
    return this;
  }

  /** Post-multiplies this matrix by `m` (`this = this * m`). */
  mul(m: ReadonlyMat2): this {
    const a00 = this.m00;
    const a10 = this.m10;
    const a01 = this.m01;
    const a11 = this.m11;

    const b00 = m.m00;
    const b10 = m.m10;
    const b01 = m.m01;
    const b11 = m.m11;

    this.m00 = a00 * b00 + a01 * b10;
    this.m10 = a10 * b00 + a11 * b10;
    this.m01 = a00 * b01 + a01 * b11;
    this.m11 = a10 * b01 + a11 * b11;
    return this;
  }

  /** Pre-multiplies this matrix by `m` (`this = m * this`). */
  premul(m: ReadonlyMat2): this {
    const a00 = m.m00;
    const a10 = m.m10;
    const a01 = m.m01;
    const a11 = m.m11;

    const b00 = this.m00;
    const b10 = this.m10;
    const b01 = this.m01;
    const b11 = this.m11;

    this.m00 = a00 * b00 + a01 * b10;
    this.m10 = a10 * b00 + a11 * b10;
    this.m01 = a00 * b01 + a01 * b11;
    this.m11 = a10 * b01 + a11 * b11;
    return this;
  }

  /** Multiplies all elements by scalar `s`. */
  scale(s: number): this {
    this.m00 *= s;
    this.m10 *= s;
    this.m01 *= s;
    this.m11 *= s;
    return this;
  }

  /** Negates all elements. */
  negate(): this {
    this.m00 = -this.m00;
    this.m10 = -this.m10;
    this.m01 = -this.m01;
    this.m11 = -this.m11;
    return this;
  }

  //////// Matrix operations

  /** Transposes this matrix in-place. */
  transpose(): this {
    const m10 = this.m10;
    this.m10 = this.m01;
    this.m01 = m10;
    return this;
  }

  /** Returns the determinant of this matrix (`m00 * m11 - m01 * m10`). */
  determinant(): number {
    return this.m00 * this.m11 - this.m01 * this.m10;
  }

  /** Returns the trace of this matrix (`m00 + m11`). */
  trace(): number {
    return this.m00 + this.m11;
  }

  /** Returns the Frobenius norm of this matrix. */
  frobeniusNorm(): number {
    return Math.hypot(this.m00, this.m10, this.m01, this.m11);
  }

  /** Sets this matrix to its adjugate (classical adjoint). */
  adjoint(): this {
    const a00 = this.m00;
    this.m00 = this.m11;
    this.m10 = -this.m10;
    this.m01 = -this.m01;
    this.m11 = a00;
    return this;
  }

  /**
   * Attempts to invert this matrix in-place.
   * Returns `true` on success; returns `false` and leaves this matrix unchanged if singular.
   */
  tryInvert(): boolean {
    const a00 = this.m00;
    const a10 = this.m10;
    const a01 = this.m01;
    const a11 = this.m11;
    const det = a00 * a11 - a01 * a10;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return false;
    }
    const invDet = 1 / det;
    this.m00 = a11 * invDet;
    this.m10 = -a10 * invDet;
    this.m01 = -a01 * invDet;
    this.m11 = a00 * invDet;
    return true;
  }

  /**
   * Inverts this matrix in-place.
   * Safe for singular matrices (`determinant === 0`): resets to the zero matrix instead of producing `NaN`/`Infinity`.
   */
  invert(): this {
    if (!this.tryInvert()) {
      this.m00 = 0;
      this.m10 = 0;
      this.m01 = 0;
      this.m11 = 0;
    }
    return this;
  }

  //////// 2D linear transformations & interpolation

  /** Sets this matrix to a 2D counter-clockwise rotation matrix by `radians`. */
  fromRotation(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    this.m00 = cos;
    this.m10 = sin;
    this.m01 = -sin;
    this.m11 = cos;
    return this;
  }

  /** Sets this matrix to a 2D scaling matrix `(x, y)`. */
  fromScaling(x: number, y: number): this {
    this.m00 = x;
    this.m10 = 0;
    this.m01 = 0;
    this.m11 = y;
    return this;
  }

  /** Sets this matrix to a 2D scaling matrix from vector `v`. */
  fromScalingVec(v: ReadonlyVec2): this {
    this.m00 = v.x;
    this.m10 = 0;
    this.m01 = 0;
    this.m11 = v.y;
    return this;
  }

  /** Post-multiplies this matrix by a 2D counter-clockwise rotation of `radians`. */
  rotate(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = this.m00;
    const a10 = this.m10;
    const a01 = this.m01;
    const a11 = this.m11;
    this.m00 = a00 * cos + a01 * sin;
    this.m10 = a10 * cos + a11 * sin;
    this.m01 = -a00 * sin + a01 * cos;
    this.m11 = -a10 * sin + a11 * cos;
    return this;
  }

  /** Post-multiplies this matrix by a 2D non-uniform scale `v` (`this = this * S(v)`). */
  scaleBy(v: ReadonlyVec2): this {
    this.m00 *= v.x;
    this.m10 *= v.x;
    this.m01 *= v.y;
    this.m11 *= v.y;
    return this;
  }

  /** Transforms a 2D column vector `v` by this matrix (`out = this * v`). */
  transformVec2(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const x = v.x;
    const y = v.y;
    out.x = this.m00 * x + this.m01 * y;
    out.y = this.m10 * x + this.m11 * y;
    return out;
  }

  /**
   * Solves the 2x2 linear system `this * x = b` for `x` via Cramer's rule.
   * Returns `out` populated with the solution, or `null` if this matrix is singular (leaving `out` unchanged).
   * Safe when `out === b`.
   */
  solve(b: ReadonlyVec2, out = new Vec2()): Vec2 | null {
    return Mat2.solve(this, b, out);
  }

  /** Linearly interpolates this matrix element-wise toward `m` by factor `t`. */
  lerp(m: ReadonlyMat2, t: number): this {
    this.m00 += (m.m00 - this.m00) * t;
    this.m10 += (m.m10 - this.m10) * t;
    this.m01 += (m.m01 - this.m01) * t;
    this.m11 += (m.m11 - this.m11) * t;
    return this;
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this matrix strictly equals `m`. */
  equals(m: ReadonlyMat2): boolean {
    return this.m00 === m.m00 && this.m10 === m.m10 && this.m01 === m.m01 && this.m11 === m.m11;
  }

  /** Returns `true` if all elements are within `epsilon` of `m`. */
  approxEquals(m: ReadonlyMat2, epsilon = Mat2.EPSILON): boolean {
    return (
      Math.abs(this.m00 - m.m00) <= epsilon &&
      Math.abs(this.m10 - m.m10) <= epsilon &&
      Math.abs(this.m01 - m.m01) <= epsilon &&
      Math.abs(this.m11 - m.m11) <= epsilon
    );
  }

  /** Returns `true` if all elements are within `epsilon` of the identity matrix. */
  isIdentity(epsilon = 0): boolean {
    return (
      Math.abs(this.m00 - 1) <= epsilon &&
      Math.abs(this.m10) <= epsilon &&
      Math.abs(this.m01) <= epsilon &&
      Math.abs(this.m11 - 1) <= epsilon
    );
  }

  /** Returns `true` if all elements are within `epsilon` of `0`. */
  isZero(epsilon = 0): boolean {
    return (
      Math.abs(this.m00) <= epsilon &&
      Math.abs(this.m10) <= epsilon &&
      Math.abs(this.m01) <= epsilon &&
      Math.abs(this.m11) <= epsilon
    );
  }

  /** Returns `true` if all elements are finite numbers. */
  isFinite(): boolean {
    return (
      Number.isFinite(this.m00) &&
      Number.isFinite(this.m10) &&
      Number.isFinite(this.m01) &&
      Number.isFinite(this.m11)
    );
  }

  toString(): string {
    return `Mat2(${this.m00}, ${this.m10}, ${this.m01}, ${this.m11})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `m` into `out`. */
  static from(m: ReadonlyMat2, out = new Mat2()): Mat2 {
    return out.set(m.m00, m.m10, m.m01, m.m11);
  }

  /** Sets `out` from elements in row-major order (`m00, m01, m10, m11`). */
  static fromRowMajor(m00: number, m01: number, m10: number, m11: number, out = new Mat2()): Mat2 {
    return out.setRowMajor(m00, m01, m10, m11);
  }

  /** Reads `[m00, m10, m01, m11]` from a column-major array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Mat2()): Mat2 {
    return out.fromArray(array, offset);
  }

  /**
   * Writes `[m00, m10, m01, m11]` of `m` in column-major order into an array/TypedArray
   * starting at `offset`, or returns a new 4-element tuple.
   */
  static toArray(m: ReadonlyMat2): [number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(m: ReadonlyMat2, out: T, offset?: number): T;
  static toArray(
    m: ReadonlyMat2,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [m.m00, m.m10, m.m01, m.m11];
    }
    out[offset] = m.m00;
    out[offset + 1] = m.m10;
    out[offset + 2] = m.m01;
    out[offset + 3] = m.m11;
    return out;
  }

  /**
   * Reads an 8-float WebGL2 `std140` padded column-major 2x2 matrix
   * `[m00, m10, _, _, m01, m11, _, _]` starting at `offset` into `out`.
   */
  static fromPaddedArray(array: ArrayLike<number>, offset = 0, out = new Mat2()): Mat2 {
    return out.fromPaddedArray(array, offset);
  }

  /** Creates a matrix from two column vectors into `out`. */
  static fromColumns(col0: ReadonlyVec2, col1: ReadonlyVec2, out = new Mat2()): Mat2 {
    return out.fromColumns(col0, col1);
  }

  /** Creates a matrix from two row vectors into `out`. */
  static fromRows(row0: ReadonlyVec2, row1: ReadonlyVec2, out = new Mat2()): Mat2 {
    return out.fromRows(row0, row1);
  }

  /** Creates a 2D counter-clockwise rotation matrix for `radians` into `out`. */
  static fromRotation(radians: number, out = new Mat2()): Mat2 {
    return out.fromRotation(radians);
  }

  /** Creates a 2D scaling matrix `(x, y)` into `out`. */
  static fromScaling(x: number, y: number, out = new Mat2()): Mat2 {
    return out.fromScaling(x, y);
  }

  /** Creates a 2D scaling matrix from vector `v` into `out`. */
  static fromScalingVec(v: ReadonlyVec2, out = new Mat2()): Mat2 {
    return out.fromScalingVec(v);
  }

  // Static Non-Destructive Operations (Zero-Alloc with `out`)

  static add(a: ReadonlyMat2, b: ReadonlyMat2, out = new Mat2()): Mat2 {
    out.m00 = a.m00 + b.m00;
    out.m10 = a.m10 + b.m10;
    out.m01 = a.m01 + b.m01;
    out.m11 = a.m11 + b.m11;
    return out;
  }

  static addScaled(a: ReadonlyMat2, b: ReadonlyMat2, scale: number, out = new Mat2()): Mat2 {
    out.m00 = a.m00 + b.m00 * scale;
    out.m10 = a.m10 + b.m10 * scale;
    out.m01 = a.m01 + b.m01 * scale;
    out.m11 = a.m11 + b.m11 * scale;
    return out;
  }

  static sub(a: ReadonlyMat2, b: ReadonlyMat2, out = new Mat2()): Mat2 {
    out.m00 = a.m00 - b.m00;
    out.m10 = a.m10 - b.m10;
    out.m01 = a.m01 - b.m01;
    out.m11 = a.m11 - b.m11;
    return out;
  }

  static mul(a: ReadonlyMat2, b: ReadonlyMat2, out = new Mat2()): Mat2 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a01 = a.m01;
    const a11 = a.m11;

    const b00 = b.m00;
    const b10 = b.m10;
    const b01 = b.m01;
    const b11 = b.m11;

    out.m00 = a00 * b00 + a01 * b10;
    out.m10 = a10 * b00 + a11 * b10;
    out.m01 = a00 * b01 + a01 * b11;
    out.m11 = a10 * b01 + a11 * b11;
    return out;
  }

  static scale(a: ReadonlyMat2, s: number, out = new Mat2()): Mat2 {
    out.m00 = a.m00 * s;
    out.m10 = a.m10 * s;
    out.m01 = a.m01 * s;
    out.m11 = a.m11 * s;
    return out;
  }

  static negate(a: ReadonlyMat2, out = new Mat2()): Mat2 {
    out.m00 = -a.m00;
    out.m10 = -a.m10;
    out.m01 = -a.m01;
    out.m11 = -a.m11;
    return out;
  }

  static transpose(a: ReadonlyMat2, out = new Mat2()): Mat2 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a01 = a.m01;
    const a11 = a.m11;
    out.m00 = a00;
    out.m10 = a01;
    out.m01 = a10;
    out.m11 = a11;
    return out;
  }

  static adjoint(a: ReadonlyMat2, out = new Mat2()): Mat2 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a01 = a.m01;
    const a11 = a.m11;
    out.m00 = a11;
    out.m10 = -a10;
    out.m01 = -a01;
    out.m11 = a00;
    return out;
  }

  static invert(a: ReadonlyMat2, out = new Mat2()): Mat2 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a01 = a.m01;
    const a11 = a.m11;
    const det = a00 * a11 - a01 * a10;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      out.m00 = 0;
      out.m10 = 0;
      out.m01 = 0;
      out.m11 = 0;
      return out;
    }
    const invDet = 1 / det;
    out.m00 = a11 * invDet;
    out.m10 = -a10 * invDet;
    out.m01 = -a01 * invDet;
    out.m11 = a00 * invDet;
    return out;
  }

  static rotate(a: ReadonlyMat2, radians: number, out = new Mat2()): Mat2 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = a.m00;
    const a10 = a.m10;
    const a01 = a.m01;
    const a11 = a.m11;
    out.m00 = a00 * cos + a01 * sin;
    out.m10 = a10 * cos + a11 * sin;
    out.m01 = -a00 * sin + a01 * cos;
    out.m11 = -a10 * sin + a11 * cos;
    return out;
  }

  static scaleBy(a: ReadonlyMat2, v: ReadonlyVec2, out = new Mat2()): Mat2 {
    out.m00 = a.m00 * v.x;
    out.m10 = a.m10 * v.x;
    out.m01 = a.m01 * v.y;
    out.m11 = a.m11 * v.y;
    return out;
  }

  static lerp(a: ReadonlyMat2, b: ReadonlyMat2, t: number, out = new Mat2()): Mat2 {
    out.m00 = a.m00 + (b.m00 - a.m00) * t;
    out.m10 = a.m10 + (b.m10 - a.m10) * t;
    out.m01 = a.m01 + (b.m01 - a.m01) * t;
    out.m11 = a.m11 + (b.m11 - a.m11) * t;
    return out;
  }

  static transformVec2(m: ReadonlyMat2, v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const x = v.x;
    const y = v.y;
    out.x = m.m00 * x + m.m01 * y;
    out.y = m.m10 * x + m.m11 * y;
    return out;
  }

  /**
   * Solves the 2x2 linear system `m * x = b` for `x` via Cramer's rule.
   * Returns `out` populated with the solution, or `null` if `m` is singular (leaving `out` unchanged).
   * Safe when `out === b`.
   */
  static solve(m: ReadonlyMat2, b: ReadonlyVec2, out = new Vec2()): Vec2 | null {
    const a00 = m.m00;
    const a10 = m.m10;
    const a01 = m.m01;
    const a11 = m.m11;
    const det = a00 * a11 - a01 * a10;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return null;
    }
    const bx = b.x;
    const by = b.y;
    const invDet = 1 / det;
    out.x = (a11 * bx - a01 * by) * invDet;
    out.y = (a00 * by - a10 * bx) * invDet;
    return out;
  }

  //////// Static scalar operations

  static determinant(m: ReadonlyMat2): number {
    return m.m00 * m.m11 - m.m01 * m.m10;
  }

  static trace(m: ReadonlyMat2): number {
    return m.m00 + m.m11;
  }

  static frobeniusNorm(m: ReadonlyMat2): number {
    return Math.hypot(m.m00, m.m10, m.m01, m.m11);
  }

  static equals(a: ReadonlyMat2, b: ReadonlyMat2): boolean {
    return a.m00 === b.m00 && a.m10 === b.m10 && a.m01 === b.m01 && a.m11 === b.m11;
  }

  static approxEquals(a: ReadonlyMat2, b: ReadonlyMat2, epsilon = Mat2.EPSILON): boolean {
    return (
      Math.abs(a.m00 - b.m00) <= epsilon &&
      Math.abs(a.m10 - b.m10) <= epsilon &&
      Math.abs(a.m01 - b.m01) <= epsilon &&
      Math.abs(a.m11 - b.m11) <= epsilon
    );
  }
}
