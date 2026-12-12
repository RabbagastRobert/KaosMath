import { setQuatFromBasis } from "../core/_internal.js";
import type { QuatLike, ReadonlyQuat } from "./Quat.js";
import type { MutableArrayLike } from "../core/types.js";
import { Vec3 } from "./Vec3.js";
import type { ReadonlyVec3 } from "./Vec3.js";
import { Vec4 } from "./Vec4.js";
import type { ReadonlyVec4 } from "./Vec4.js";
import type { ReadonlyMat3 } from "./Mat3.js";
import { EPSILON } from "../core/scalar.js";

/**
 * A mutable 4x4 column-major matrix-like object.
 *
 * Matrix layout (`m{row}{col}`):
 * ```
 * | m00  m01  m02  m03 |
 * | m10  m11  m12  m13 |
 * | m20  m21  m22  m23 |
 * | m30  m31  m32  m33 |
 * ```
 * Column-major order:
 * `[m00, m10, m20, m30, m01, m11, m21, m31, m02, m12, m22, m32, m03, m13, m23, m33]`.
 */
export interface Mat4Like {
  m00: number;
  m10: number;
  m20: number;
  m30: number;
  m01: number;
  m11: number;
  m21: number;
  m31: number;
  m02: number;
  m12: number;
  m22: number;
  m32: number;
  m03: number;
  m13: number;
  m23: number;
  m33: number;
}

/** A read-only screen viewport rectangle (top-left origin, matching DOM/Canvas/WebGPU coordinates). */
export interface ReadonlyViewport {
  readonly x?: number;
  readonly y?: number;
  readonly width: number;
  readonly height: number;
}

/** A read-only 4x4 column-major matrix-like object. */
export interface ReadonlyMat4 {
  readonly m00: number;
  readonly m10: number;
  readonly m20: number;
  readonly m30: number;
  readonly m01: number;
  readonly m11: number;
  readonly m21: number;
  readonly m31: number;
  readonly m02: number;
  readonly m12: number;
  readonly m22: number;
  readonly m32: number;
  readonly m03: number;
  readonly m13: number;
  readonly m23: number;
  readonly m33: number;
}

/**
 * 4x4 column-major matrix (right-handed, Y-up)
 */
export class Mat4 implements Mat4Like {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 16;

  /** Frozen 4x4 identity matrix. */
  static readonly IDENTITY: ReadonlyMat4 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Mat4(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1),
  );
  /** Frozen 4x4 zero matrix. */
  static readonly ZERO: ReadonlyMat4 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Mat4(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
  );

  //////// Properties

  /** Row 0, column 0 (index 0 in column-major order). */
  m00: number;
  /** Row 1, column 0 (index 1 in column-major order). */
  m10: number;
  /** Row 2, column 0 (index 2 in column-major order). */
  m20: number;
  /** Row 3, column 0 (index 3 in column-major order). */
  m30: number;
  /** Row 0, column 1 (index 4 in column-major order). */
  m01: number;
  /** Row 1, column 1 (index 5 in column-major order). */
  m11: number;
  /** Row 2, column 1 (index 6 in column-major order). */
  m21: number;
  /** Row 3, column 1 (index 7 in column-major order). */
  m31: number;
  /** Row 0, column 2 (index 8 in column-major order). */
  m02: number;
  /** Row 1, column 2 (index 9 in column-major order). */
  m12: number;
  /** Row 2, column 2 (index 10 in column-major order). */
  m22: number;
  /** Row 3, column 2 (index 11 in column-major order). */
  m32: number;
  /** Row 0, column 3 (index 12 in column-major order). */
  m03: number;
  /** Row 1, column 3 (index 13 in column-major order). */
  m13: number;
  /** Row 2, column 3 (index 14 in column-major order). */
  m23: number;
  /** Row 3, column 3 (index 15 in column-major order). */
  m33: number;

  //////// Constructor

  /**
   * Creates a new 4x4 matrix in column-major order.
   * If no arguments are passed, an identity matrix is created.
   */
  constructor(
    m00 = 1,
    m10 = 0,
    m20 = 0,
    m30 = 0,
    m01 = 0,
    m11 = 1,
    m21 = 0,
    m31 = 0,
    m02 = 0,
    m12 = 0,
    m22 = 1,
    m32 = 0,
    m03 = 0,
    m13 = 0,
    m23 = 0,
    m33 = 1,
  ) {
    this.m00 = m00;
    this.m10 = m10;
    this.m20 = m20;
    this.m30 = m30;
    this.m01 = m01;
    this.m11 = m11;
    this.m21 = m21;
    this.m31 = m31;
    this.m02 = m02;
    this.m12 = m12;
    this.m22 = m22;
    this.m32 = m32;
    this.m03 = m03;
    this.m13 = m13;
    this.m23 = m23;
    this.m33 = m33;
  }

  //////// Public methods

  /** Sets all sixteen elements in column-major order. */
  set(
    m00: number,
    m10: number,
    m20: number,
    m30: number,
    m01: number,
    m11: number,
    m21: number,
    m31: number,
    m02: number,
    m12: number,
    m22: number,
    m32: number,
    m03: number,
    m13: number,
    m23: number,
    m33: number,
  ): this {
    this.m00 = m00;
    this.m10 = m10;
    this.m20 = m20;
    this.m30 = m30;
    this.m01 = m01;
    this.m11 = m11;
    this.m21 = m21;
    this.m31 = m31;
    this.m02 = m02;
    this.m12 = m12;
    this.m22 = m22;
    this.m32 = m32;
    this.m03 = m03;
    this.m13 = m13;
    this.m23 = m23;
    this.m33 = m33;
    return this;
  }

  /** Sets all sixteen elements in row-major order. */
  setRowMajor(
    m00: number,
    m01: number,
    m02: number,
    m03: number,
    m10: number,
    m11: number,
    m12: number,
    m13: number,
    m20: number,
    m21: number,
    m22: number,
    m23: number,
    m30: number,
    m31: number,
    m32: number,
    m33: number,
  ): this {
    this.m00 = m00;
    this.m10 = m10;
    this.m20 = m20;
    this.m30 = m30;
    this.m01 = m01;
    this.m11 = m11;
    this.m21 = m21;
    this.m31 = m31;
    this.m02 = m02;
    this.m12 = m12;
    this.m22 = m22;
    this.m32 = m32;
    this.m03 = m03;
    this.m13 = m13;
    this.m23 = m23;
    this.m33 = m33;
    return this;
  }

  /** Resets this matrix to the identity matrix. */
  identity(): this {
    this.m00 = 1;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;
    this.m01 = 0;
    this.m11 = 1;
    this.m21 = 0;
    this.m31 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = 1;
    this.m32 = 0;
    this.m03 = 0;
    this.m13 = 0;
    this.m23 = 0;
    this.m33 = 1;
    return this;
  }

  /** Resets all elements of this matrix to `0`. */
  zero(): this {
    this.m00 = 0;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;
    this.m01 = 0;
    this.m11 = 0;
    this.m21 = 0;
    this.m31 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = 0;
    this.m32 = 0;
    this.m03 = 0;
    this.m13 = 0;
    this.m23 = 0;
    this.m33 = 0;
    return this;
  }

  /** Copies elements from `m`. */
  copy(m: ReadonlyMat4): this {
    this.m00 = m.m00;
    this.m10 = m.m10;
    this.m20 = m.m20;
    this.m30 = m.m30;
    this.m01 = m.m01;
    this.m11 = m.m11;
    this.m21 = m.m21;
    this.m31 = m.m31;
    this.m02 = m.m02;
    this.m12 = m.m12;
    this.m22 = m.m22;
    this.m32 = m.m32;
    this.m03 = m.m03;
    this.m13 = m.m13;
    this.m23 = m.m23;
    this.m33 = m.m33;
    return this;
  }

  /** Returns a new `Mat4` with the same elements. */
  clone(): Mat4 {
    return new Mat4(
      this.m00,
      this.m10,
      this.m20,
      this.m30,
      this.m01,
      this.m11,
      this.m21,
      this.m31,
      this.m02,
      this.m12,
      this.m22,
      this.m32,
      this.m03,
      this.m13,
      this.m23,
      this.m33,
    );
  }

  /** Sets the upper-left 3x3 from `m` and resets the remaining elements to identity. */
  fromMat3(m: ReadonlyMat3): this {
    this.m00 = m.m00;
    this.m10 = m.m10;
    this.m20 = m.m20;
    this.m30 = 0;
    this.m01 = m.m01;
    this.m11 = m.m11;
    this.m21 = m.m21;
    this.m31 = 0;
    this.m02 = m.m02;
    this.m12 = m.m12;
    this.m22 = m.m22;
    this.m32 = 0;
    this.m03 = 0;
    this.m13 = 0;
    this.m23 = 0;
    this.m33 = 1;
    return this;
  }

  /** Reads 16 elements from a column-major array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.m00 = array[offset];
    this.m10 = array[offset + 1];
    this.m20 = array[offset + 2];
    this.m30 = array[offset + 3];
    this.m01 = array[offset + 4];
    this.m11 = array[offset + 5];
    this.m21 = array[offset + 6];
    this.m31 = array[offset + 7];
    this.m02 = array[offset + 8];
    this.m12 = array[offset + 9];
    this.m22 = array[offset + 10];
    this.m32 = array[offset + 11];
    this.m03 = array[offset + 12];
    this.m13 = array[offset + 13];
    this.m23 = array[offset + 14];
    this.m33 = array[offset + 15];
    return this;
  }

  /**
   * Writes all 16 elements in column-major order into an array/TypedArray starting at `offset`,
   * or returns a new 16-element tuple.
   */
  toArray(): [
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
  ];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.m00,
        this.m10,
        this.m20,
        this.m30,
        this.m01,
        this.m11,
        this.m21,
        this.m31,
        this.m02,
        this.m12,
        this.m22,
        this.m32,
        this.m03,
        this.m13,
        this.m23,
        this.m33,
      ];
    }
    out[offset] = this.m00;
    out[offset + 1] = this.m10;
    out[offset + 2] = this.m20;
    out[offset + 3] = this.m30;
    out[offset + 4] = this.m01;
    out[offset + 5] = this.m11;
    out[offset + 6] = this.m21;
    out[offset + 7] = this.m31;
    out[offset + 8] = this.m02;
    out[offset + 9] = this.m12;
    out[offset + 10] = this.m22;
    out[offset + 11] = this.m32;
    out[offset + 12] = this.m03;
    out[offset + 13] = this.m13;
    out[offset + 14] = this.m23;
    out[offset + 15] = this.m33;
    return out;
  }

  /** Sets columns 0, 1, 2, and 3 from `col0`, `col1`, `col2`, and `col3`. */
  fromColumns(
    col0: ReadonlyVec4,
    col1: ReadonlyVec4,
    col2: ReadonlyVec4,
    col3: ReadonlyVec4,
  ): this {
    this.m00 = col0.x;
    this.m10 = col0.y;
    this.m20 = col0.z;
    this.m30 = col0.w;
    this.m01 = col1.x;
    this.m11 = col1.y;
    this.m21 = col1.z;
    this.m31 = col1.w;
    this.m02 = col2.x;
    this.m12 = col2.y;
    this.m22 = col2.z;
    this.m32 = col2.w;
    this.m03 = col3.x;
    this.m13 = col3.y;
    this.m23 = col3.z;
    this.m33 = col3.w;
    return this;
  }

  /** Sets rows 0, 1, 2, and 3 from `row0`, `row1`, `row2`, and `row3`. */
  fromRows(row0: ReadonlyVec4, row1: ReadonlyVec4, row2: ReadonlyVec4, row3: ReadonlyVec4): this {
    this.m00 = row0.x;
    this.m10 = row1.x;
    this.m20 = row2.x;
    this.m30 = row3.x;
    this.m01 = row0.y;
    this.m11 = row1.y;
    this.m21 = row2.y;
    this.m31 = row3.y;
    this.m02 = row0.z;
    this.m12 = row1.z;
    this.m22 = row2.z;
    this.m32 = row3.z;
    this.m03 = row0.w;
    this.m13 = row1.w;
    this.m23 = row2.w;
    this.m33 = row3.w;
    return this;
  }

  /** Extracts column `index` (`0`, `1`, `2`, or `3`) into `out`. */
  getColumn(index: 0 | 1 | 2 | 3, out = new Vec4()): Vec4 {
    if (index === 0) {
      return out.set(this.m00, this.m10, this.m20, this.m30);
    }
    if (index === 1) {
      return out.set(this.m01, this.m11, this.m21, this.m31);
    }
    if (index === 2) {
      return out.set(this.m02, this.m12, this.m22, this.m32);
    }
    return out.set(this.m03, this.m13, this.m23, this.m33);
  }

  /** Sets column `index` (`0`, `1`, `2`, or `3`) from `v`. */
  setColumn(index: 0 | 1 | 2 | 3, v: ReadonlyVec4): this {
    if (index === 0) {
      this.m00 = v.x;
      this.m10 = v.y;
      this.m20 = v.z;
      this.m30 = v.w;
    } else if (index === 1) {
      this.m01 = v.x;
      this.m11 = v.y;
      this.m21 = v.z;
      this.m31 = v.w;
    } else if (index === 2) {
      this.m02 = v.x;
      this.m12 = v.y;
      this.m22 = v.z;
      this.m32 = v.w;
    } else {
      this.m03 = v.x;
      this.m13 = v.y;
      this.m23 = v.z;
      this.m33 = v.w;
    }
    return this;
  }

  /** Extracts row `index` (`0`, `1`, `2`, or `3`) into `out`. */
  getRow(index: 0 | 1 | 2 | 3, out = new Vec4()): Vec4 {
    if (index === 0) {
      return out.set(this.m00, this.m01, this.m02, this.m03);
    }
    if (index === 1) {
      return out.set(this.m10, this.m11, this.m12, this.m13);
    }
    if (index === 2) {
      return out.set(this.m20, this.m21, this.m22, this.m23);
    }
    return out.set(this.m30, this.m31, this.m32, this.m33);
  }

  /** Sets row `index` (`0`, `1`, `2`, or `3`) from `v`. */
  setRow(index: 0 | 1 | 2 | 3, v: ReadonlyVec4): this {
    if (index === 0) {
      this.m00 = v.x;
      this.m01 = v.y;
      this.m02 = v.z;
      this.m03 = v.w;
    } else if (index === 1) {
      this.m10 = v.x;
      this.m11 = v.y;
      this.m12 = v.z;
      this.m13 = v.w;
    } else if (index === 2) {
      this.m20 = v.x;
      this.m21 = v.y;
      this.m22 = v.z;
      this.m23 = v.w;
    } else {
      this.m30 = v.x;
      this.m31 = v.y;
      this.m32 = v.z;
      this.m33 = v.w;
    }
    return this;
  }

  /** Extracts the 3D translation component `(m03, m13, m23)` into `out`. */
  getTranslation(out = new Vec3()): Vec3 {
    return out.set(this.m03, this.m13, this.m23);
  }

  /** Extracts the 3D scaling magnitudes from the upper-left 3x3 basis columns into `out`. */
  getScaling(out = new Vec3()): Vec3 {
    return out.set(
      Math.hypot(this.m00, this.m10, this.m20),
      Math.hypot(this.m01, this.m11, this.m21),
      Math.hypot(this.m02, this.m12, this.m22),
    );
  }

  //////// Arithmetic (in-place)

  /** Adds `m` element-wise to this matrix. */
  add(m: ReadonlyMat4): this {
    this.m00 += m.m00;
    this.m10 += m.m10;
    this.m20 += m.m20;
    this.m30 += m.m30;
    this.m01 += m.m01;
    this.m11 += m.m11;
    this.m21 += m.m21;
    this.m31 += m.m31;
    this.m02 += m.m02;
    this.m12 += m.m12;
    this.m22 += m.m22;
    this.m32 += m.m32;
    this.m03 += m.m03;
    this.m13 += m.m13;
    this.m23 += m.m23;
    this.m33 += m.m33;
    return this;
  }

  /** Adds `m * scale` element-wise to this matrix. */
  addScaled(m: ReadonlyMat4, scale: number): this {
    this.m00 += m.m00 * scale;
    this.m10 += m.m10 * scale;
    this.m20 += m.m20 * scale;
    this.m30 += m.m30 * scale;
    this.m01 += m.m01 * scale;
    this.m11 += m.m11 * scale;
    this.m21 += m.m21 * scale;
    this.m31 += m.m31 * scale;
    this.m02 += m.m02 * scale;
    this.m12 += m.m12 * scale;
    this.m22 += m.m22 * scale;
    this.m32 += m.m32 * scale;
    this.m03 += m.m03 * scale;
    this.m13 += m.m13 * scale;
    this.m23 += m.m23 * scale;
    this.m33 += m.m33 * scale;
    return this;
  }

  /** Subtracts `m` element-wise from this matrix. */
  sub(m: ReadonlyMat4): this {
    this.m00 -= m.m00;
    this.m10 -= m.m10;
    this.m20 -= m.m20;
    this.m30 -= m.m30;
    this.m01 -= m.m01;
    this.m11 -= m.m11;
    this.m21 -= m.m21;
    this.m31 -= m.m31;
    this.m02 -= m.m02;
    this.m12 -= m.m12;
    this.m22 -= m.m22;
    this.m32 -= m.m32;
    this.m03 -= m.m03;
    this.m13 -= m.m13;
    this.m23 -= m.m23;
    this.m33 -= m.m33;
    return this;
  }

  /** Post-multiplies this matrix by `m` (`this = this * m`). */
  mul(m: ReadonlyMat4): this {
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a30 = this.m30;
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a31 = this.m31;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;
    const a32 = this.m32;
    const a03 = this.m03;
    const a13 = this.m13;
    const a23 = this.m23;
    const a33 = this.m33;

    const b00 = m.m00;
    const b10 = m.m10;
    const b20 = m.m20;
    const b30 = m.m30;
    const b01 = m.m01;
    const b11 = m.m11;
    const b21 = m.m21;
    const b31 = m.m31;
    const b02 = m.m02;
    const b12 = m.m12;
    const b22 = m.m22;
    const b32 = m.m32;
    const b03 = m.m03;
    const b13 = m.m13;
    const b23 = m.m23;
    const b33 = m.m33;

    this.m00 = a00 * b00 + a01 * b10 + a02 * b20 + a03 * b30;
    this.m10 = a10 * b00 + a11 * b10 + a12 * b20 + a13 * b30;
    this.m20 = a20 * b00 + a21 * b10 + a22 * b20 + a23 * b30;
    this.m30 = a30 * b00 + a31 * b10 + a32 * b20 + a33 * b30;

    this.m01 = a00 * b01 + a01 * b11 + a02 * b21 + a03 * b31;
    this.m11 = a10 * b01 + a11 * b11 + a12 * b21 + a13 * b31;
    this.m21 = a20 * b01 + a21 * b11 + a22 * b21 + a23 * b31;
    this.m31 = a30 * b01 + a31 * b11 + a32 * b21 + a33 * b31;

    this.m02 = a00 * b02 + a01 * b12 + a02 * b22 + a03 * b32;
    this.m12 = a10 * b02 + a11 * b12 + a12 * b22 + a13 * b32;
    this.m22 = a20 * b02 + a21 * b12 + a22 * b22 + a23 * b32;
    this.m32 = a30 * b02 + a31 * b12 + a32 * b22 + a33 * b32;

    this.m03 = a00 * b03 + a01 * b13 + a02 * b23 + a03 * b33;
    this.m13 = a10 * b03 + a11 * b13 + a12 * b23 + a13 * b33;
    this.m23 = a20 * b03 + a21 * b13 + a22 * b23 + a23 * b33;
    this.m33 = a30 * b03 + a31 * b13 + a32 * b23 + a33 * b33;
    return this;
  }

  /** Pre-multiplies this matrix by `m` (`this = m * this`). */
  premul(m: ReadonlyMat4): this {
    const a00 = m.m00;
    const a10 = m.m10;
    const a20 = m.m20;
    const a30 = m.m30;
    const a01 = m.m01;
    const a11 = m.m11;
    const a21 = m.m21;
    const a31 = m.m31;
    const a02 = m.m02;
    const a12 = m.m12;
    const a22 = m.m22;
    const a32 = m.m32;
    const a03 = m.m03;
    const a13 = m.m13;
    const a23 = m.m23;
    const a33 = m.m33;

    const b00 = this.m00;
    const b10 = this.m10;
    const b20 = this.m20;
    const b30 = this.m30;
    const b01 = this.m01;
    const b11 = this.m11;
    const b21 = this.m21;
    const b31 = this.m31;
    const b02 = this.m02;
    const b12 = this.m12;
    const b22 = this.m22;
    const b32 = this.m32;
    const b03 = this.m03;
    const b13 = this.m13;
    const b23 = this.m23;
    const b33 = this.m33;

    this.m00 = a00 * b00 + a01 * b10 + a02 * b20 + a03 * b30;
    this.m10 = a10 * b00 + a11 * b10 + a12 * b20 + a13 * b30;
    this.m20 = a20 * b00 + a21 * b10 + a22 * b20 + a23 * b30;
    this.m30 = a30 * b00 + a31 * b10 + a32 * b20 + a33 * b30;

    this.m01 = a00 * b01 + a01 * b11 + a02 * b21 + a03 * b31;
    this.m11 = a10 * b01 + a11 * b11 + a12 * b21 + a13 * b31;
    this.m21 = a20 * b01 + a21 * b11 + a22 * b21 + a23 * b31;
    this.m31 = a30 * b01 + a31 * b11 + a32 * b21 + a33 * b31;

    this.m02 = a00 * b02 + a01 * b12 + a02 * b22 + a03 * b32;
    this.m12 = a10 * b02 + a11 * b12 + a12 * b22 + a13 * b32;
    this.m22 = a20 * b02 + a21 * b12 + a22 * b22 + a23 * b32;
    this.m32 = a30 * b02 + a31 * b12 + a32 * b22 + a33 * b32;

    this.m03 = a00 * b03 + a01 * b13 + a02 * b23 + a03 * b33;
    this.m13 = a10 * b03 + a11 * b13 + a12 * b23 + a13 * b33;
    this.m23 = a20 * b03 + a21 * b13 + a22 * b23 + a23 * b33;
    this.m33 = a30 * b03 + a31 * b13 + a32 * b23 + a33 * b33;
    return this;
  }

  /** Multiplies all elements by scalar `s`. */
  scale(s: number): this {
    this.m00 *= s;
    this.m10 *= s;
    this.m20 *= s;
    this.m30 *= s;
    this.m01 *= s;
    this.m11 *= s;
    this.m21 *= s;
    this.m31 *= s;
    this.m02 *= s;
    this.m12 *= s;
    this.m22 *= s;
    this.m32 *= s;
    this.m03 *= s;
    this.m13 *= s;
    this.m23 *= s;
    this.m33 *= s;
    return this;
  }

  /** Negates all elements. */
  negate(): this {
    this.m00 = -this.m00;
    this.m10 = -this.m10;
    this.m20 = -this.m20;
    this.m30 = -this.m30;
    this.m01 = -this.m01;
    this.m11 = -this.m11;
    this.m21 = -this.m21;
    this.m31 = -this.m31;
    this.m02 = -this.m02;
    this.m12 = -this.m12;
    this.m22 = -this.m22;
    this.m32 = -this.m32;
    this.m03 = -this.m03;
    this.m13 = -this.m13;
    this.m23 = -this.m23;
    this.m33 = -this.m33;
    return this;
  }

  //////// Matrix operations

  /** Transposes this matrix in-place. */
  transpose(): this {
    const m10 = this.m10;
    const m20 = this.m20;
    const m30 = this.m30;
    const m21 = this.m21;
    const m31 = this.m31;
    const m32 = this.m32;

    this.m10 = this.m01;
    this.m20 = this.m02;
    this.m30 = this.m03;
    this.m01 = m10;
    this.m21 = this.m12;
    this.m31 = this.m13;
    this.m02 = m20;
    this.m12 = m21;
    this.m32 = this.m23;
    this.m03 = m30;
    this.m13 = m31;
    this.m23 = m32;
    return this;
  }

  /** Returns the determinant of this matrix. */
  determinant(): number {
    const b00 = this.m00 * this.m11 - this.m10 * this.m01;
    const b01 = this.m00 * this.m21 - this.m20 * this.m01;
    const b02 = this.m00 * this.m31 - this.m30 * this.m01;
    const b03 = this.m10 * this.m21 - this.m20 * this.m11;
    const b04 = this.m10 * this.m31 - this.m30 * this.m11;
    const b05 = this.m20 * this.m31 - this.m30 * this.m21;

    const b06 = this.m02 * this.m13 - this.m12 * this.m03;
    const b07 = this.m02 * this.m23 - this.m22 * this.m03;
    const b08 = this.m02 * this.m33 - this.m32 * this.m03;
    const b09 = this.m12 * this.m23 - this.m22 * this.m13;
    const b10 = this.m12 * this.m33 - this.m32 * this.m13;
    const b11 = this.m22 * this.m33 - this.m32 * this.m23;

    return b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
  }

  /** Returns the trace of this matrix (`m00 + m11 + m22 + m33`). */
  trace(): number {
    return this.m00 + this.m11 + this.m22 + this.m33;
  }

  /** Returns the Frobenius norm of this matrix. */
  frobeniusNorm(): number {
    return Math.hypot(
      this.m00,
      this.m10,
      this.m20,
      this.m30,
      this.m01,
      this.m11,
      this.m21,
      this.m31,
      this.m02,
      this.m12,
      this.m22,
      this.m32,
      this.m03,
      this.m13,
      this.m23,
      this.m33,
    );
  }

  /** Sets this matrix to its adjugate (classical adjoint). */
  adjoint(): this {
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a30 = this.m30;
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a31 = this.m31;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;
    const a32 = this.m32;
    const a03 = this.m03;
    const a13 = this.m13;
    const a23 = this.m23;
    const a33 = this.m33;

    const b00 = a00 * a11 - a10 * a01;
    const b01 = a00 * a21 - a20 * a01;
    const b02 = a00 * a31 - a30 * a01;
    const b03 = a10 * a21 - a20 * a11;
    const b04 = a10 * a31 - a30 * a11;
    const b05 = a20 * a31 - a30 * a21;
    const b06 = a02 * a13 - a12 * a03;
    const b07 = a02 * a23 - a22 * a03;
    const b08 = a02 * a33 - a32 * a03;
    const b09 = a12 * a23 - a22 * a13;
    const b10 = a12 * a33 - a32 * a13;
    const b11 = a22 * a33 - a32 * a23;

    this.m00 = a11 * b11 - a21 * b10 + a31 * b09;
    this.m10 = -a10 * b11 + a20 * b10 - a30 * b09;
    this.m20 = a13 * b05 - a23 * b04 + a33 * b03;
    this.m30 = -a12 * b05 + a22 * b04 - a32 * b03;

    this.m01 = -a01 * b11 + a21 * b08 - a31 * b07;
    this.m11 = a00 * b11 - a20 * b08 + a30 * b07;
    this.m21 = -a03 * b05 + a23 * b02 - a33 * b01;
    this.m31 = a02 * b05 - a22 * b02 + a32 * b01;

    this.m02 = a01 * b10 - a11 * b08 + a31 * b06;
    this.m12 = -a00 * b10 + a10 * b08 - a30 * b06;
    this.m22 = a03 * b04 - a13 * b02 + a33 * b00;
    this.m32 = -a02 * b04 + a12 * b02 - a32 * b00;

    this.m03 = -a01 * b09 + a11 * b07 - a21 * b06;
    this.m13 = a00 * b09 - a10 * b07 + a20 * b06;
    this.m23 = -a03 * b03 + a13 * b01 - a23 * b00;
    this.m33 = a02 * b03 - a12 * b01 + a22 * b00;
    return this;
  }

  /**
   * Attempts to invert this matrix in-place.
   * Returns `true` on success; returns `false` and leaves this matrix unchanged if singular.
   */
  tryInvert(): boolean {
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a30 = this.m30;
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a31 = this.m31;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;
    const a32 = this.m32;
    const a03 = this.m03;
    const a13 = this.m13;
    const a23 = this.m23;
    const a33 = this.m33;

    const b00 = a00 * a11 - a10 * a01;
    const b01 = a00 * a21 - a20 * a01;
    const b02 = a00 * a31 - a30 * a01;
    const b03 = a10 * a21 - a20 * a11;
    const b04 = a10 * a31 - a30 * a11;
    const b05 = a20 * a31 - a30 * a21;
    const b06 = a02 * a13 - a12 * a03;
    const b07 = a02 * a23 - a22 * a03;
    const b08 = a02 * a33 - a32 * a03;
    const b09 = a12 * a23 - a22 * a13;
    const b10 = a12 * a33 - a32 * a13;
    const b11 = a22 * a33 - a32 * a23;

    const det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return false;
    }

    const invDet = 1 / det;
    this.m00 = (a11 * b11 - a21 * b10 + a31 * b09) * invDet;
    this.m10 = (-a10 * b11 + a20 * b10 - a30 * b09) * invDet;
    this.m20 = (a13 * b05 - a23 * b04 + a33 * b03) * invDet;
    this.m30 = (-a12 * b05 + a22 * b04 - a32 * b03) * invDet;

    this.m01 = (-a01 * b11 + a21 * b08 - a31 * b07) * invDet;
    this.m11 = (a00 * b11 - a20 * b08 + a30 * b07) * invDet;
    this.m21 = (-a03 * b05 + a23 * b02 - a33 * b01) * invDet;
    this.m31 = (a02 * b05 - a22 * b02 + a32 * b01) * invDet;

    this.m02 = (a01 * b10 - a11 * b08 + a31 * b06) * invDet;
    this.m12 = (-a00 * b10 + a10 * b08 - a30 * b06) * invDet;
    this.m22 = (a03 * b04 - a13 * b02 + a33 * b00) * invDet;
    this.m32 = (-a02 * b04 + a12 * b02 - a32 * b00) * invDet;

    this.m03 = (-a01 * b09 + a11 * b07 - a21 * b06) * invDet;
    this.m13 = (a00 * b09 - a10 * b07 + a20 * b06) * invDet;
    this.m23 = (-a03 * b03 + a13 * b01 - a23 * b00) * invDet;
    this.m33 = (a02 * b03 - a12 * b01 + a22 * b00) * invDet;
    return true;
  }

  /**
   * Inverts this matrix in-place.
   * Safe for singular matrices (`determinant === 0`): resets to the zero matrix instead of producing `NaN`/`Infinity`.
   */
  invert(): this {
    if (!this.tryInvert()) {
      return this.zero();
    }
    return this;
  }

  /**
   * Fast in-place inverse for a rigid-body transform (orthonormal rotation `R` + translation `t`,
   * bottom row `[0, 0, 0, 1]`): computes `[R^T, -R^T * t; 0, 1]`.
   */
  invertRigid(): this {
    const r00 = this.m00;
    const r10 = this.m10;
    const r20 = this.m20;
    const r01 = this.m01;
    const r11 = this.m11;
    const r21 = this.m21;
    const r02 = this.m02;
    const r12 = this.m12;
    const r22 = this.m22;
    const tx = this.m03;
    const ty = this.m13;
    const tz = this.m23;

    this.m00 = r00;
    this.m10 = r01;
    this.m20 = r02;
    this.m30 = 0;

    this.m01 = r10;
    this.m11 = r11;
    this.m21 = r12;
    this.m31 = 0;

    this.m02 = r20;
    this.m12 = r21;
    this.m22 = r22;
    this.m32 = 0;

    this.m03 = -(r00 * tx + r10 * ty + r20 * tz);
    this.m13 = -(r01 * tx + r11 * ty + r21 * tz);
    this.m23 = -(r02 * tx + r12 * ty + r22 * tz);
    this.m33 = 1;
    return this;
  }

  /**
   * Fast in-place inverse for a 3D affine matrix (bottom row `[0, 0, 0, 1]`).
   * Returns `true` on success; returns `false` and leaves this matrix unchanged if singular.
   */
  tryInvertAffine(): boolean {
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;
    const tx = this.m03;
    const ty = this.m13;
    const tz = this.m23;

    const b00 = a11 * a22 - a12 * a21;
    const b10 = a12 * a20 - a10 * a22;
    const b20 = a10 * a21 - a11 * a20;

    const det = a00 * b00 + a01 * b10 + a02 * b20;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return false;
    }

    const invDet = 1 / det;
    const i00 = b00 * invDet;
    const i10 = b10 * invDet;
    const i20 = b20 * invDet;
    const i01 = (a02 * a21 - a01 * a22) * invDet;
    const i11 = (a00 * a22 - a02 * a20) * invDet;
    const i21 = (a01 * a20 - a00 * a21) * invDet;
    const i02 = (a01 * a12 - a02 * a11) * invDet;
    const i12 = (a02 * a10 - a00 * a12) * invDet;
    const i22 = (a00 * a11 - a01 * a10) * invDet;

    this.m00 = i00;
    this.m10 = i10;
    this.m20 = i20;
    this.m30 = 0;

    this.m01 = i01;
    this.m11 = i11;
    this.m21 = i21;
    this.m31 = 0;

    this.m02 = i02;
    this.m12 = i12;
    this.m22 = i22;
    this.m32 = 0;

    this.m03 = -(i00 * tx + i01 * ty + i02 * tz);
    this.m13 = -(i10 * tx + i11 * ty + i12 * tz);
    this.m23 = -(i20 * tx + i21 * ty + i22 * tz);
    this.m33 = 1;
    return true;
  }

  /**
   * Fast in-place inverse for a 3D affine matrix (bottom row `[0, 0, 0, 1]`).
   * Resets to zero if the upper-left 3x3 is singular.
   */
  invertAffine(): this {
    if (!this.tryInvertAffine()) {
      return this.zero();
    }
    return this;
  }

  //////// 3D affine transformations, projections & interpolation

  /** Sets this matrix to a 3D rotation matrix from unit quaternion `q`. */
  fromQuat(q: ReadonlyQuat): this {
    const x = q.x;
    const y = q.y;
    const z = q.z;
    const w = q.w;
    const x2 = x + x;
    const y2 = y + y;
    const z2 = z + z;
    const xx = x * x2;
    const xy = x * y2;
    const xz = x * z2;
    const yy = y * y2;
    const yz = y * z2;
    const zz = z * z2;
    const wx = w * x2;
    const wy = w * y2;
    const wz = w * z2;

    this.m00 = 1 - (yy + zz);
    this.m10 = xy + wz;
    this.m20 = xz - wy;
    this.m30 = 0;

    this.m01 = xy - wz;
    this.m11 = 1 - (xx + zz);
    this.m21 = yz + wx;
    this.m31 = 0;

    this.m02 = xz + wy;
    this.m12 = yz - wx;
    this.m22 = 1 - (xx + yy);
    this.m32 = 0;

    this.m03 = 0;
    this.m13 = 0;
    this.m23 = 0;
    this.m33 = 1;
    return this;
  }

  /** Composes this matrix from `position`, unit quaternion `rotation`, and `scale` (`T * R * S`). */
  fromTRS(position: ReadonlyVec3, rotation: ReadonlyQuat, scale: ReadonlyVec3): this {
    const x = rotation.x;
    const y = rotation.y;
    const z = rotation.z;
    const w = rotation.w;
    const x2 = x + x;
    const y2 = y + y;
    const z2 = z + z;
    const xx = x * x2;
    const xy = x * y2;
    const xz = x * z2;
    const yy = y * y2;
    const yz = y * z2;
    const zz = z * z2;
    const wx = w * x2;
    const wy = w * y2;
    const wz = w * z2;

    const sx = scale.x;
    const sy = scale.y;
    const sz = scale.z;

    this.m00 = (1 - (yy + zz)) * sx;
    this.m10 = (xy + wz) * sx;
    this.m20 = (xz - wy) * sx;
    this.m30 = 0;

    this.m01 = (xy - wz) * sy;
    this.m11 = (1 - (xx + zz)) * sy;
    this.m21 = (yz + wx) * sy;
    this.m31 = 0;

    this.m02 = (xz + wy) * sz;
    this.m12 = (yz - wx) * sz;
    this.m22 = (1 - (xx + yy)) * sz;
    this.m32 = 0;

    this.m03 = position.x;
    this.m13 = position.y;
    this.m23 = position.z;
    this.m33 = 1;
    return this;
  }

  /**
   * Decomposes this affine matrix into `outPosition`, `outRotation`, and `outScale` (`T * R * S`)
   * without heap allocation. Returns `false` if any scale axis is zero or non-finite.
   */
  decompose(outPosition: Vec3, outRotation: QuatLike, outScale: Vec3): boolean {
    outPosition.set(this.m03, this.m13, this.m23);

    let sx = Math.hypot(this.m00, this.m10, this.m20);
    const sy = Math.hypot(this.m01, this.m11, this.m21);
    const sz = Math.hypot(this.m02, this.m12, this.m22);

    const det3 =
      this.m00 * (this.m11 * this.m22 - this.m12 * this.m21) -
      this.m01 * (this.m10 * this.m22 - this.m12 * this.m20) +
      this.m02 * (this.m10 * this.m21 - this.m11 * this.m20);
    if (det3 < 0) {
      sx = -sx;
    }

    outScale.set(sx, sy, sz);

    if (
      sx === 0 ||
      sy === 0 ||
      sz === 0 ||
      !Number.isFinite(sx) ||
      !Number.isFinite(sy) ||
      !Number.isFinite(sz)
    ) {
      outRotation.x = 0;
      outRotation.y = 0;
      outRotation.z = 0;
      outRotation.w = 1;
      return false;
    }

    const invSx = 1 / sx;
    const invSy = 1 / sy;
    const invSz = 1 / sz;
    setQuatFromBasis(
      outRotation,
      this.m00 * invSx,
      this.m10 * invSx,
      this.m20 * invSx,
      this.m01 * invSy,
      this.m11 * invSy,
      this.m21 * invSy,
      this.m02 * invSz,
      this.m12 * invSz,
      this.m22 * invSz,
    );
    return true;
  }

  /** Sets this matrix to a 3D translation matrix `(x, y, z)`. */
  fromTranslation(x: number, y: number, z: number): this {
    this.m00 = 1;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;
    this.m01 = 0;
    this.m11 = 1;
    this.m21 = 0;
    this.m31 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = 1;
    this.m32 = 0;
    this.m03 = x;
    this.m13 = y;
    this.m23 = z;
    this.m33 = 1;
    return this;
  }

  /** Sets this matrix to a 3D translation matrix from vector `v`. */
  fromTranslationVec(v: ReadonlyVec3): this {
    return this.fromTranslation(v.x, v.y, v.z);
  }

  /** Sets this matrix to a 3D right-handed rotation matrix around the X axis by `radians`. */
  fromRotationX(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    this.m00 = 1;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;
    this.m01 = 0;
    this.m11 = cos;
    this.m21 = sin;
    this.m31 = 0;
    this.m02 = 0;
    this.m12 = -sin;
    this.m22 = cos;
    this.m32 = 0;
    this.m03 = 0;
    this.m13 = 0;
    this.m23 = 0;
    this.m33 = 1;
    return this;
  }

  /** Sets this matrix to a 3D right-handed rotation matrix around the Y axis by `radians`. */
  fromRotationY(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    this.m00 = cos;
    this.m10 = 0;
    this.m20 = -sin;
    this.m30 = 0;
    this.m01 = 0;
    this.m11 = 1;
    this.m21 = 0;
    this.m31 = 0;
    this.m02 = sin;
    this.m12 = 0;
    this.m22 = cos;
    this.m32 = 0;
    this.m03 = 0;
    this.m13 = 0;
    this.m23 = 0;
    this.m33 = 1;
    return this;
  }

  /** Sets this matrix to a 3D right-handed rotation matrix around the Z axis by `radians`. */
  fromRotationZ(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    this.m00 = cos;
    this.m10 = sin;
    this.m20 = 0;
    this.m30 = 0;
    this.m01 = -sin;
    this.m11 = cos;
    this.m21 = 0;
    this.m31 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = 1;
    this.m32 = 0;
    this.m03 = 0;
    this.m13 = 0;
    this.m23 = 0;
    this.m33 = 1;
    return this;
  }

  /**
   * Sets this matrix to a 3D right-handed rotation matrix around `axis` by `radians`.
   * Safe for a zero-length axis: resets to the identity matrix.
   */
  fromAxisAngle(axis: ReadonlyVec3, radians: number): this {
    const len = Math.hypot(axis.x, axis.y, axis.z);
    if (len === 0) {
      return this.identity();
    }

    const invLen = 1 / len;
    const x = axis.x * invLen;
    const y = axis.y * invLen;
    const z = axis.z * invLen;

    const c = Math.cos(radians);
    const s = Math.sin(radians);
    const t = 1 - c;

    const tx = t * x;
    const ty = t * y;
    const tz = t * z;
    const sx = s * x;
    const sy = s * y;
    const sz = s * z;

    this.m00 = tx * x + c;
    this.m10 = tx * y + sz;
    this.m20 = tx * z - sy;
    this.m30 = 0;

    this.m01 = tx * y - sz;
    this.m11 = ty * y + c;
    this.m21 = ty * z + sx;
    this.m31 = 0;

    this.m02 = tx * z + sy;
    this.m12 = ty * z - sx;
    this.m22 = tz * z + c;
    this.m32 = 0;

    this.m03 = 0;
    this.m13 = 0;
    this.m23 = 0;
    this.m33 = 1;
    return this;
  }

  /** Sets this matrix to a 3D scaling matrix `(x, y, z)`. */
  fromScaling(x: number, y: number, z: number): this {
    this.m00 = x;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;
    this.m01 = 0;
    this.m11 = y;
    this.m21 = 0;
    this.m31 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = z;
    this.m32 = 0;
    this.m03 = 0;
    this.m13 = 0;
    this.m23 = 0;
    this.m33 = 1;
    return this;
  }

  /** Sets this matrix to a 3D scaling matrix from vector `v`. */
  fromScalingVec(v: ReadonlyVec3): this {
    return this.fromScaling(v.x, v.y, v.z);
  }

  /** Post-multiplies this matrix by a 3D translation `v` (`this = this * T(v)`). */
  translate(v: ReadonlyVec3): this {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    this.m03 = this.m00 * x + this.m01 * y + this.m02 * z + this.m03;
    this.m13 = this.m10 * x + this.m11 * y + this.m12 * z + this.m13;
    this.m23 = this.m20 * x + this.m21 * y + this.m22 * z + this.m23;
    this.m33 = this.m30 * x + this.m31 * y + this.m32 * z + this.m33;
    return this;
  }

  /** Post-multiplies this matrix by a 3D right-handed rotation around the X axis of `radians`. */
  rotateX(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a31 = this.m31;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;
    const a32 = this.m32;

    this.m01 = a01 * cos + a02 * sin;
    this.m11 = a11 * cos + a12 * sin;
    this.m21 = a21 * cos + a22 * sin;
    this.m31 = a31 * cos + a32 * sin;

    this.m02 = -a01 * sin + a02 * cos;
    this.m12 = -a11 * sin + a12 * cos;
    this.m22 = -a21 * sin + a22 * cos;
    this.m32 = -a31 * sin + a32 * cos;
    return this;
  }

  /** Post-multiplies this matrix by a 3D right-handed rotation around the Y axis of `radians`. */
  rotateY(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a30 = this.m30;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;
    const a32 = this.m32;

    this.m00 = a00 * cos - a02 * sin;
    this.m10 = a10 * cos - a12 * sin;
    this.m20 = a20 * cos - a22 * sin;
    this.m30 = a30 * cos - a32 * sin;

    this.m02 = a00 * sin + a02 * cos;
    this.m12 = a10 * sin + a12 * cos;
    this.m22 = a20 * sin + a22 * cos;
    this.m32 = a30 * sin + a32 * cos;
    return this;
  }

  /** Post-multiplies this matrix by a 3D right-handed rotation around the Z axis of `radians`. */
  rotateZ(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a30 = this.m30;
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a31 = this.m31;

    this.m00 = a00 * cos + a01 * sin;
    this.m10 = a10 * cos + a11 * sin;
    this.m20 = a20 * cos + a21 * sin;
    this.m30 = a30 * cos + a31 * sin;

    this.m01 = -a00 * sin + a01 * cos;
    this.m11 = -a10 * sin + a11 * cos;
    this.m21 = -a20 * sin + a21 * cos;
    this.m31 = -a30 * sin + a31 * cos;
    return this;
  }

  /** Post-multiplies this matrix by a 3D non-uniform scale `v` (`this = this * S(v)`). */
  scaleBy(v: ReadonlyVec3): this {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    this.m00 *= x;
    this.m10 *= x;
    this.m20 *= x;
    this.m30 *= x;
    this.m01 *= y;
    this.m11 *= y;
    this.m21 *= y;
    this.m31 *= y;
    this.m02 *= z;
    this.m12 *= z;
    this.m22 *= z;
    this.m32 *= z;
    return this;
  }

  /**
   * Sets this matrix to a right-handed view matrix looking from `eye` toward `target` with `up`.
   * Safe for degenerate inputs (`eye === target` or `up` collinear with view direction): resets to identity.
   */
  lookAt(eye: ReadonlyVec3, target: ReadonlyVec3, up: ReadonlyVec3 = Vec3.UP): this {
    let zx = eye.x - target.x;
    let zy = eye.y - target.y;
    let zz = eye.z - target.z;
    const zLen = Math.hypot(zx, zy, zz);
    if (zLen === 0) {
      return this.identity();
    }
    const invZ = 1 / zLen;
    zx *= invZ;
    zy *= invZ;
    zz *= invZ;

    let xx = up.y * zz - up.z * zy;
    let xy = up.z * zx - up.x * zz;
    let xz = up.x * zy - up.y * zx;
    const xLen = Math.hypot(xx, xy, xz);
    if (xLen === 0) {
      return this.identity();
    }
    const invX = 1 / xLen;
    xx *= invX;
    xy *= invX;
    xz *= invX;

    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;

    this.m00 = xx;
    this.m10 = yx;
    this.m20 = zx;
    this.m30 = 0;

    this.m01 = xy;
    this.m11 = yy;
    this.m21 = zy;
    this.m31 = 0;

    this.m02 = xz;
    this.m12 = yz;
    this.m22 = zz;
    this.m32 = 0;

    this.m03 = -(xx * eye.x + xy * eye.y + xz * eye.z);
    this.m13 = -(yx * eye.x + yy * eye.y + yz * eye.z);
    this.m23 = -(zx * eye.x + zy * eye.y + zz * eye.z);
    this.m33 = 1;
    return this;
  }

  /**
   * Sets this matrix to a right-handed perspective projection matrix with NDC depth in `[-1, 1]` (OpenGL/WebGL).
   * Supports `far = Infinity` for an infinite far plane.
   */
  perspective(fovY: number, aspect: number, near: number, far: number): this {
    const f = 1 / Math.tan(fovY * 0.5);
    this.m00 = f / aspect;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;

    this.m01 = 0;
    this.m11 = f;
    this.m21 = 0;
    this.m31 = 0;

    this.m02 = 0;
    this.m12 = 0;
    this.m32 = -1;

    this.m03 = 0;
    this.m13 = 0;
    this.m33 = 0;

    if (far === Number.POSITIVE_INFINITY) {
      this.m22 = -1;
      this.m23 = -2 * near;
    } else {
      const nf = 1 / (near - far);
      this.m22 = (far + near) * nf;
      this.m23 = 2 * far * near * nf;
    }
    return this;
  }

  /**
   * Sets this matrix to a right-handed perspective projection matrix with NDC depth in `[0, 1]` (WebGPU/Vulkan/DirectX).
   * Supports `far = Infinity` for an infinite far plane.
   */
  perspectiveZO(fovY: number, aspect: number, near: number, far: number): this {
    const f = 1 / Math.tan(fovY * 0.5);
    this.m00 = f / aspect;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;

    this.m01 = 0;
    this.m11 = f;
    this.m21 = 0;
    this.m31 = 0;

    this.m02 = 0;
    this.m12 = 0;
    this.m32 = -1;

    this.m03 = 0;
    this.m13 = 0;
    this.m33 = 0;

    if (far === Number.POSITIVE_INFINITY) {
      this.m22 = -1;
      this.m23 = -near;
    } else {
      const nf = 1 / (near - far);
      this.m22 = far * nf;
      this.m23 = far * near * nf;
    }
    return this;
  }

  /**
   * Sets this matrix to a right-handed reversed-Z perspective projection matrix with NDC depth in `[0, 1]`
   * (`near -> 1`, `far -> 0`, for WebGPU/Vulkan/DirectX and WebGL2 with `EXT_clip_control`).
   * Supports `far = Infinity` for an infinite far plane with zero depth precision penalty.
   */
  perspectiveReversedZO(fovY: number, aspect: number, near: number, far: number): this {
    const f = 1 / Math.tan(fovY * 0.5);
    this.m00 = f / aspect;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;

    this.m01 = 0;
    this.m11 = f;
    this.m21 = 0;
    this.m31 = 0;

    this.m02 = 0;
    this.m12 = 0;
    this.m32 = -1;

    this.m03 = 0;
    this.m13 = 0;
    this.m33 = 0;

    if (far === Number.POSITIVE_INFINITY) {
      this.m22 = 0;
      this.m23 = near;
    } else {
      const fn = 1 / (far - near);
      this.m22 = near * fn;
      this.m23 = far * near * fn;
    }
    return this;
  }

  /**
   * Sets this matrix to a right-handed orthographic projection matrix with NDC depth in `[-1, 1]` (OpenGL/WebGL).
   */
  ortho(left: number, right: number, bottom: number, top: number, near: number, far: number): this {
    const lr = 1 / (left - right);
    const bt = 1 / (bottom - top);
    const nf = 1 / (near - far);

    this.m00 = -2 * lr;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;

    this.m01 = 0;
    this.m11 = -2 * bt;
    this.m21 = 0;
    this.m31 = 0;

    this.m02 = 0;
    this.m12 = 0;
    this.m22 = 2 * nf;
    this.m32 = 0;

    this.m03 = (left + right) * lr;
    this.m13 = (top + bottom) * bt;
    this.m23 = (far + near) * nf;
    this.m33 = 1;
    return this;
  }

  /**
   * Sets this matrix to a right-handed orthographic projection matrix with NDC depth in `[0, 1]` (WebGPU/Vulkan/DirectX).
   */
  orthoZO(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
  ): this {
    const lr = 1 / (left - right);
    const bt = 1 / (bottom - top);
    const nf = 1 / (near - far);

    this.m00 = -2 * lr;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;

    this.m01 = 0;
    this.m11 = -2 * bt;
    this.m21 = 0;
    this.m31 = 0;

    this.m02 = 0;
    this.m12 = 0;
    this.m22 = nf;
    this.m32 = 0;

    this.m03 = (left + right) * lr;
    this.m13 = (top + bottom) * bt;
    this.m23 = near * nf;
    this.m33 = 1;
    return this;
  }

  /**
   * Sets this matrix to a right-handed reversed-Z orthographic projection matrix with NDC depth in `[0, 1]`
   * (`near -> 1`, `far -> 0`, for WebGPU/Vulkan/DirectX and WebGL2 with `EXT_clip_control`).
   */
  orthoReversedZO(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
  ): this {
    const lr = 1 / (left - right);
    const bt = 1 / (bottom - top);
    const fn = 1 / (far - near);

    this.m00 = -2 * lr;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;

    this.m01 = 0;
    this.m11 = -2 * bt;
    this.m21 = 0;
    this.m31 = 0;

    this.m02 = 0;
    this.m12 = 0;
    this.m22 = fn;
    this.m32 = 0;

    this.m03 = (left + right) * lr;
    this.m13 = (top + bottom) * bt;
    this.m23 = far * fn;
    this.m33 = 1;
    return this;
  }

  /**
   * Sets this matrix to a right-handed world-space orientation matrix positioned at `eye`
   * with local `-Z` pointing toward `target` (useful for objects, lights, and billboards;
   * inverse of `lookAt`).
   */
  targetTo(eye: ReadonlyVec3, target: ReadonlyVec3, up: ReadonlyVec3 = Vec3.UP): this {
    const zx = eye.x - target.x;
    const zy = eye.y - target.y;
    const zz = eye.z - target.z;
    const zLen = Math.hypot(zx, zy, zz);
    if (zLen === 0) {
      return this.fromTranslation(eye.x, eye.y, eye.z);
    }
    const invZ = 1 / zLen;
    const uzx = zx * invZ;
    const uzy = zy * invZ;
    const uzz = zz * invZ;

    const xx = up.y * uzz - up.z * uzy;
    const xy = up.z * uzx - up.x * uzz;
    const xz = up.x * uzy - up.y * uzx;
    const xLen = Math.hypot(xx, xy, xz);
    if (xLen === 0) {
      return this.fromTranslation(eye.x, eye.y, eye.z);
    }
    const invX = 1 / xLen;
    const uxx = xx * invX;
    const uxy = xy * invX;
    const uxz = xz * invX;

    const uyx = uzy * uxz - uzz * uxy;
    const uyy = uzz * uxx - uzx * uxz;
    const uyz = uzx * uxy - uzy * uxx;

    this.m00 = uxx;
    this.m10 = uxy;
    this.m20 = uxz;
    this.m30 = 0;

    this.m01 = uyx;
    this.m11 = uyy;
    this.m21 = uyz;
    this.m31 = 0;

    this.m02 = uzx;
    this.m12 = uzy;
    this.m22 = uzz;
    this.m32 = 0;

    this.m03 = eye.x;
    this.m13 = eye.y;
    this.m23 = eye.z;
    this.m33 = 1;
    return this;
  }

  /**
   * Sets this matrix to a right-handed asymmetric frustum projection matrix with NDC depth in `[-1, 1]`
   * (OpenGL/WebGL). Supports `far = Infinity` and off-axis / WebXR / TAA jitter frustums.
   */
  frustum(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
  ): this {
    const rl = 1 / (right - left);
    const tb = 1 / (top - bottom);

    this.m00 = 2 * near * rl;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;

    this.m01 = 0;
    this.m11 = 2 * near * tb;
    this.m21 = 0;
    this.m31 = 0;

    this.m02 = (right + left) * rl;
    this.m12 = (top + bottom) * tb;
    this.m32 = -1;

    this.m03 = 0;
    this.m13 = 0;
    this.m33 = 0;

    if (far === Number.POSITIVE_INFINITY) {
      this.m22 = -1;
      this.m23 = -2 * near;
    } else {
      const nf = 1 / (near - far);
      this.m22 = (far + near) * nf;
      this.m23 = 2 * far * near * nf;
    }
    return this;
  }

  /**
   * Sets this matrix to a right-handed asymmetric frustum projection matrix with NDC depth in `[0, 1]`
   * (WebGPU/Vulkan/DirectX). Supports `far = Infinity`.
   */
  frustumZO(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
  ): this {
    const rl = 1 / (right - left);
    const tb = 1 / (top - bottom);

    this.m00 = 2 * near * rl;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;

    this.m01 = 0;
    this.m11 = 2 * near * tb;
    this.m21 = 0;
    this.m31 = 0;

    this.m02 = (right + left) * rl;
    this.m12 = (top + bottom) * tb;
    this.m32 = -1;

    this.m03 = 0;
    this.m13 = 0;
    this.m33 = 0;

    if (far === Number.POSITIVE_INFINITY) {
      this.m22 = -1;
      this.m23 = -near;
    } else {
      const nf = 1 / (near - far);
      this.m22 = far * nf;
      this.m23 = far * near * nf;
    }
    return this;
  }

  /**
   * Sets this matrix to a right-handed reversed-Z asymmetric frustum projection matrix with NDC depth
   * in `[0, 1]` (`near -> 1`, `far -> 0`). Supports `far = Infinity`.
   */
  frustumReversedZO(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
  ): this {
    const rl = 1 / (right - left);
    const tb = 1 / (top - bottom);

    this.m00 = 2 * near * rl;
    this.m10 = 0;
    this.m20 = 0;
    this.m30 = 0;

    this.m01 = 0;
    this.m11 = 2 * near * tb;
    this.m21 = 0;
    this.m31 = 0;

    this.m02 = (right + left) * rl;
    this.m12 = (top + bottom) * tb;
    this.m32 = -1;

    this.m03 = 0;
    this.m13 = 0;
    this.m33 = 0;

    if (far === Number.POSITIVE_INFINITY) {
      this.m22 = 0;
      this.m23 = near;
    } else {
      const fn = 1 / (far - near);
      this.m22 = near * fn;
      this.m23 = far * near * fn;
    }
    return this;
  }

  /** Transforms a 4D column vector `v` by this matrix (`out = this * v`). */
  transformVec4(v: ReadonlyVec4, out = new Vec4()): Vec4 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    const w = v.w;
    out.x = this.m00 * x + this.m01 * y + this.m02 * z + this.m03 * w;
    out.y = this.m10 * x + this.m11 * y + this.m12 * z + this.m13 * w;
    out.z = this.m20 * x + this.m21 * y + this.m22 * z + this.m23 * w;
    out.w = this.m30 * x + this.m31 * y + this.m32 * z + this.m33 * w;
    return out;
  }

  /**
   * Transforms a 3D point `v` (implicit `w = 1`) by this matrix into `out`,
   * applying perspective division when the resulting `w` is non-zero.
   */
  transformPoint(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    const w = this.m30 * x + this.m31 * y + this.m32 * z + this.m33;
    const invW = w !== 0 ? 1 / w : 1;
    out.x = (this.m00 * x + this.m01 * y + this.m02 * z + this.m03) * invW;
    out.y = (this.m10 * x + this.m11 * y + this.m12 * z + this.m13) * invW;
    out.z = (this.m20 * x + this.m21 * y + this.m22 * z + this.m23) * invW;
    return out;
  }

  /**
   * Projects a 3D world-space point `worldPoint` through this WebGL (`[-1, 1]` NDC depth)
   * view-projection matrix into top-left viewport pixel coordinates `(x, y)` and `[0, 1]` depth `z`.
   */
  project(worldPoint: ReadonlyVec3, viewport: ReadonlyViewport, out = new Vec3()): Vec3 {
    return Mat4.project(this, worldPoint, viewport, out);
  }

  /**
   * Projects a 3D world-space point `worldPoint` through this WebGPU (`[0, 1]` or reversed-Z `[1, 0]`
   * NDC depth) view-projection matrix into top-left viewport pixel coordinates `(x, y)` and depth `z`.
   */
  projectZO(worldPoint: ReadonlyVec3, viewport: ReadonlyViewport, out = new Vec3()): Vec3 {
    return Mat4.projectZO(this, worldPoint, viewport, out);
  }

  /**
   * Unprojects a top-left viewport point `(screenX, screenY, depth)` with `depth` in `[0, 1]`
   * through this inverse WebGL (`[-1, 1]` NDC depth) view-projection matrix into 3D world space.
   */
  unproject(screenPoint: ReadonlyVec3, viewport: ReadonlyViewport, out = new Vec3()): Vec3 {
    return Mat4.unproject(this, screenPoint, viewport, out);
  }

  /**
   * Unprojects a top-left viewport point `(screenX, screenY, depth)` with `depth` in `[0, 1]`
   * through this inverse WebGPU (`[0, 1]` or reversed-Z `[1, 0]` NDC depth) view-projection matrix
   * into 3D world space.
   */
  unprojectZO(screenPoint: ReadonlyVec3, viewport: ReadonlyViewport, out = new Vec3()): Vec3 {
    return Mat4.unprojectZO(this, screenPoint, viewport, out);
  }

  /**
   * Transforms a 3D point `v` by this affine matrix (`out = A * v + t`), skipping the 4th-row
   * dot product and perspective divide (faster than `transformPoint` for affine/model/view matrices).
   */
  transformPointAffine(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.x = this.m00 * x + this.m01 * y + this.m02 * z + this.m03;
    out.y = this.m10 * x + this.m11 * y + this.m12 * z + this.m13;
    out.z = this.m20 * x + this.m21 * y + this.m22 * z + this.m23;
    return out;
  }

  /**
   * Transforms a 3D direction vector `v` by the upper-left 3x3 linear part of this matrix
   * (implicit `w = 0`; includes scale and rotation, ignores translation) into `out`.
   */
  transformVector(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.x = this.m00 * x + this.m01 * y + this.m02 * z;
    out.y = this.m10 * x + this.m11 * y + this.m12 * z;
    out.z = this.m20 * x + this.m21 * y + this.m22 * z;
    return out;
  }

  /**
   * Transforms a 3D direction `v` by the upper-left 3x3 linear part of this matrix and normalizes the result into `out`.
   * Produces `(0, 0, 0)` if the transformed direction has zero length.
   */
  transformDirection(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    const rx = this.m00 * x + this.m01 * y + this.m02 * z;
    const ry = this.m10 * x + this.m11 * y + this.m12 * z;
    const rz = this.m20 * x + this.m21 * y + this.m22 * z;
    const len = Math.hypot(rx, ry, rz);
    if (len > 0) {
      const inv = 1 / len;
      out.x = rx * inv;
      out.y = ry * inv;
      out.z = rz * inv;
    } else {
      out.x = 0;
      out.y = 0;
      out.z = 0;
    }
    return out;
  }

  /** Linearly interpolates this matrix element-wise toward `m` by factor `t`. */
  lerp(m: ReadonlyMat4, t: number): this {
    this.m00 += (m.m00 - this.m00) * t;
    this.m10 += (m.m10 - this.m10) * t;
    this.m20 += (m.m20 - this.m20) * t;
    this.m30 += (m.m30 - this.m30) * t;
    this.m01 += (m.m01 - this.m01) * t;
    this.m11 += (m.m11 - this.m11) * t;
    this.m21 += (m.m21 - this.m21) * t;
    this.m31 += (m.m31 - this.m31) * t;
    this.m02 += (m.m02 - this.m02) * t;
    this.m12 += (m.m12 - this.m12) * t;
    this.m22 += (m.m22 - this.m22) * t;
    this.m32 += (m.m32 - this.m32) * t;
    this.m03 += (m.m03 - this.m03) * t;
    this.m13 += (m.m13 - this.m13) * t;
    this.m23 += (m.m23 - this.m23) * t;
    this.m33 += (m.m33 - this.m33) * t;
    return this;
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this matrix strictly equals `m`. */
  equals(m: ReadonlyMat4): boolean {
    return (
      this.m00 === m.m00 &&
      this.m10 === m.m10 &&
      this.m20 === m.m20 &&
      this.m30 === m.m30 &&
      this.m01 === m.m01 &&
      this.m11 === m.m11 &&
      this.m21 === m.m21 &&
      this.m31 === m.m31 &&
      this.m02 === m.m02 &&
      this.m12 === m.m12 &&
      this.m22 === m.m22 &&
      this.m32 === m.m32 &&
      this.m03 === m.m03 &&
      this.m13 === m.m13 &&
      this.m23 === m.m23 &&
      this.m33 === m.m33
    );
  }

  /** Returns `true` if all elements are within `epsilon` of `m`. */
  approxEquals(m: ReadonlyMat4, epsilon = Mat4.EPSILON): boolean {
    return (
      Math.abs(this.m00 - m.m00) <= epsilon &&
      Math.abs(this.m10 - m.m10) <= epsilon &&
      Math.abs(this.m20 - m.m20) <= epsilon &&
      Math.abs(this.m30 - m.m30) <= epsilon &&
      Math.abs(this.m01 - m.m01) <= epsilon &&
      Math.abs(this.m11 - m.m11) <= epsilon &&
      Math.abs(this.m21 - m.m21) <= epsilon &&
      Math.abs(this.m31 - m.m31) <= epsilon &&
      Math.abs(this.m02 - m.m02) <= epsilon &&
      Math.abs(this.m12 - m.m12) <= epsilon &&
      Math.abs(this.m22 - m.m22) <= epsilon &&
      Math.abs(this.m32 - m.m32) <= epsilon &&
      Math.abs(this.m03 - m.m03) <= epsilon &&
      Math.abs(this.m13 - m.m13) <= epsilon &&
      Math.abs(this.m23 - m.m23) <= epsilon &&
      Math.abs(this.m33 - m.m33) <= epsilon
    );
  }

  /** Returns `true` if all elements are within `epsilon` of the identity matrix. */
  isIdentity(epsilon = 0): boolean {
    return (
      Math.abs(this.m00 - 1) <= epsilon &&
      Math.abs(this.m10) <= epsilon &&
      Math.abs(this.m20) <= epsilon &&
      Math.abs(this.m30) <= epsilon &&
      Math.abs(this.m01) <= epsilon &&
      Math.abs(this.m11 - 1) <= epsilon &&
      Math.abs(this.m21) <= epsilon &&
      Math.abs(this.m31) <= epsilon &&
      Math.abs(this.m02) <= epsilon &&
      Math.abs(this.m12) <= epsilon &&
      Math.abs(this.m22 - 1) <= epsilon &&
      Math.abs(this.m32) <= epsilon &&
      Math.abs(this.m03) <= epsilon &&
      Math.abs(this.m13) <= epsilon &&
      Math.abs(this.m23) <= epsilon &&
      Math.abs(this.m33 - 1) <= epsilon
    );
  }

  /** Returns `true` if all elements are within `epsilon` of `0`. */
  isZero(epsilon = 0): boolean {
    return (
      Math.abs(this.m00) <= epsilon &&
      Math.abs(this.m10) <= epsilon &&
      Math.abs(this.m20) <= epsilon &&
      Math.abs(this.m30) <= epsilon &&
      Math.abs(this.m01) <= epsilon &&
      Math.abs(this.m11) <= epsilon &&
      Math.abs(this.m21) <= epsilon &&
      Math.abs(this.m31) <= epsilon &&
      Math.abs(this.m02) <= epsilon &&
      Math.abs(this.m12) <= epsilon &&
      Math.abs(this.m22) <= epsilon &&
      Math.abs(this.m32) <= epsilon &&
      Math.abs(this.m03) <= epsilon &&
      Math.abs(this.m13) <= epsilon &&
      Math.abs(this.m23) <= epsilon &&
      Math.abs(this.m33) <= epsilon
    );
  }

  /** Returns `true` if all elements are finite numbers. */
  isFinite(): boolean {
    return (
      Number.isFinite(this.m00) &&
      Number.isFinite(this.m10) &&
      Number.isFinite(this.m20) &&
      Number.isFinite(this.m30) &&
      Number.isFinite(this.m01) &&
      Number.isFinite(this.m11) &&
      Number.isFinite(this.m21) &&
      Number.isFinite(this.m31) &&
      Number.isFinite(this.m02) &&
      Number.isFinite(this.m12) &&
      Number.isFinite(this.m22) &&
      Number.isFinite(this.m32) &&
      Number.isFinite(this.m03) &&
      Number.isFinite(this.m13) &&
      Number.isFinite(this.m23) &&
      Number.isFinite(this.m33)
    );
  }

  toString(): string {
    return `Mat4(${this.m00}, ${this.m10}, ${this.m20}, ${this.m30}, ${this.m01}, ${this.m11}, ${this.m21}, ${this.m31}, ${this.m02}, ${this.m12}, ${this.m22}, ${this.m32}, ${this.m03}, ${this.m13}, ${this.m23}, ${this.m33})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `m` into `out`. */
  static from(m: ReadonlyMat4, out = new Mat4()): Mat4 {
    return out.copy(m);
  }

  /** Creates a 4x4 matrix from a 3x3 matrix into `out`. */
  static fromMat3(m: ReadonlyMat3, out = new Mat4()): Mat4 {
    return out.fromMat3(m);
  }

  /** Sets `out` from elements in row-major order. */
  static fromRowMajor(
    m00: number,
    m01: number,
    m02: number,
    m03: number,
    m10: number,
    m11: number,
    m12: number,
    m13: number,
    m20: number,
    m21: number,
    m22: number,
    m23: number,
    m30: number,
    m31: number,
    m32: number,
    m33: number,
    out = new Mat4(),
  ): Mat4 {
    return out.setRowMajor(
      m00,
      m01,
      m02,
      m03,
      m10,
      m11,
      m12,
      m13,
      m20,
      m21,
      m22,
      m23,
      m30,
      m31,
      m32,
      m33,
    );
  }

  /** Reads 16 elements from a column-major array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Mat4()): Mat4 {
    return out.fromArray(array, offset);
  }

  /**
   * Writes all 16 elements of `m` in column-major order into an array/TypedArray starting at `offset`,
   * or returns a new 16-element tuple.
   */
  static toArray(
    m: ReadonlyMat4,
  ): [
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
    number,
  ];
  static toArray<T extends MutableArrayLike<number>>(m: ReadonlyMat4, out: T, offset?: number): T;
  static toArray(
    m: ReadonlyMat4,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        m.m00,
        m.m10,
        m.m20,
        m.m30,
        m.m01,
        m.m11,
        m.m21,
        m.m31,
        m.m02,
        m.m12,
        m.m22,
        m.m32,
        m.m03,
        m.m13,
        m.m23,
        m.m33,
      ];
    }
    out[offset] = m.m00;
    out[offset + 1] = m.m10;
    out[offset + 2] = m.m20;
    out[offset + 3] = m.m30;
    out[offset + 4] = m.m01;
    out[offset + 5] = m.m11;
    out[offset + 6] = m.m21;
    out[offset + 7] = m.m31;
    out[offset + 8] = m.m02;
    out[offset + 9] = m.m12;
    out[offset + 10] = m.m22;
    out[offset + 11] = m.m32;
    out[offset + 12] = m.m03;
    out[offset + 13] = m.m13;
    out[offset + 14] = m.m23;
    out[offset + 15] = m.m33;
    return out;
  }

  /** Creates a matrix from four column vectors into `out`. */
  static fromColumns(
    col0: ReadonlyVec4,
    col1: ReadonlyVec4,
    col2: ReadonlyVec4,
    col3: ReadonlyVec4,
    out = new Mat4(),
  ): Mat4 {
    return out.fromColumns(col0, col1, col2, col3);
  }

  /** Creates a matrix from four row vectors into `out`. */
  static fromRows(
    row0: ReadonlyVec4,
    row1: ReadonlyVec4,
    row2: ReadonlyVec4,
    row3: ReadonlyVec4,
    out = new Mat4(),
  ): Mat4 {
    return out.fromRows(row0, row1, row2, row3);
  }

  /** Creates a 3D translation matrix `(x, y, z)` into `out`. */
  static fromTranslation(x: number, y: number, z: number, out = new Mat4()): Mat4 {
    return out.fromTranslation(x, y, z);
  }

  /** Creates a 3D translation matrix from vector `v` into `out`. */
  static fromTranslationVec(v: ReadonlyVec3, out = new Mat4()): Mat4 {
    return out.fromTranslationVec(v);
  }

  /** Creates a 3D right-handed rotation matrix around the X axis for `radians` into `out`. */
  static fromRotationX(radians: number, out = new Mat4()): Mat4 {
    return out.fromRotationX(radians);
  }

  /** Creates a 3D right-handed rotation matrix around the Y axis for `radians` into `out`. */
  static fromRotationY(radians: number, out = new Mat4()): Mat4 {
    return out.fromRotationY(radians);
  }

  /** Creates a 3D right-handed rotation matrix around the Z axis for `radians` into `out`. */
  static fromRotationZ(radians: number, out = new Mat4()): Mat4 {
    return out.fromRotationZ(radians);
  }

  /** Creates a 3D right-handed rotation matrix around `axis` by `radians` into `out`. */
  static fromAxisAngle(axis: ReadonlyVec3, radians: number, out = new Mat4()): Mat4 {
    return out.fromAxisAngle(axis, radians);
  }

  /** Creates a 3D scaling matrix `(x, y, z)` into `out`. */
  static fromScaling(x: number, y: number, z: number, out = new Mat4()): Mat4 {
    return out.fromScaling(x, y, z);
  }

  /** Creates a 3D scaling matrix from vector `v` into `out`. */
  static fromScalingVec(v: ReadonlyVec3, out = new Mat4()): Mat4 {
    return out.fromScalingVec(v);
  }

  /** Creates a right-handed view matrix looking from `eye` toward `target` with `up` into `out`. */
  static lookAt(
    eye: ReadonlyVec3,
    target: ReadonlyVec3,
    up: ReadonlyVec3 = Vec3.UP,
    out = new Mat4(),
  ): Mat4 {
    return out.lookAt(eye, target, up);
  }

  /** Creates a right-handed perspective projection matrix (`z in [-1, 1]`) into `out`. */
  static perspective(
    fovY: number,
    aspect: number,
    near: number,
    far: number,
    out = new Mat4(),
  ): Mat4 {
    return out.perspective(fovY, aspect, near, far);
  }

  /** Creates a right-handed perspective projection matrix (`z in [0, 1]`) into `out`. */
  static perspectiveZO(
    fovY: number,
    aspect: number,
    near: number,
    far: number,
    out = new Mat4(),
  ): Mat4 {
    return out.perspectiveZO(fovY, aspect, near, far);
  }

  /** Creates a right-handed reversed-Z perspective projection matrix (`near -> 1`, `far -> 0`) into `out`. */
  static perspectiveReversedZO(
    fovY: number,
    aspect: number,
    near: number,
    far: number,
    out = new Mat4(),
  ): Mat4 {
    return out.perspectiveReversedZO(fovY, aspect, near, far);
  }

  /** Creates a right-handed orthographic projection matrix (`z in [-1, 1]`) into `out`. */
  static ortho(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
    out = new Mat4(),
  ): Mat4 {
    return out.ortho(left, right, bottom, top, near, far);
  }

  /** Creates a right-handed orthographic projection matrix (`z in [0, 1]`) into `out`. */
  static orthoZO(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
    out = new Mat4(),
  ): Mat4 {
    return out.orthoZO(left, right, bottom, top, near, far);
  }

  /** Creates a right-handed reversed-Z orthographic projection matrix (`near -> 1`, `far -> 0`) into `out`. */
  static orthoReversedZO(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
    out = new Mat4(),
  ): Mat4 {
    return out.orthoReversedZO(left, right, bottom, top, near, far);
  }

  // Static Non-Destructive Operations (Zero-Alloc with `out`)

  static add(a: ReadonlyMat4, b: ReadonlyMat4, out = new Mat4()): Mat4 {
    out.m00 = a.m00 + b.m00;
    out.m10 = a.m10 + b.m10;
    out.m20 = a.m20 + b.m20;
    out.m30 = a.m30 + b.m30;
    out.m01 = a.m01 + b.m01;
    out.m11 = a.m11 + b.m11;
    out.m21 = a.m21 + b.m21;
    out.m31 = a.m31 + b.m31;
    out.m02 = a.m02 + b.m02;
    out.m12 = a.m12 + b.m12;
    out.m22 = a.m22 + b.m22;
    out.m32 = a.m32 + b.m32;
    out.m03 = a.m03 + b.m03;
    out.m13 = a.m13 + b.m13;
    out.m23 = a.m23 + b.m23;
    out.m33 = a.m33 + b.m33;
    return out;
  }

  static addScaled(a: ReadonlyMat4, b: ReadonlyMat4, scale: number, out = new Mat4()): Mat4 {
    out.m00 = a.m00 + b.m00 * scale;
    out.m10 = a.m10 + b.m10 * scale;
    out.m20 = a.m20 + b.m20 * scale;
    out.m30 = a.m30 + b.m30 * scale;
    out.m01 = a.m01 + b.m01 * scale;
    out.m11 = a.m11 + b.m11 * scale;
    out.m21 = a.m21 + b.m21 * scale;
    out.m31 = a.m31 + b.m31 * scale;
    out.m02 = a.m02 + b.m02 * scale;
    out.m12 = a.m12 + b.m12 * scale;
    out.m22 = a.m22 + b.m22 * scale;
    out.m32 = a.m32 + b.m32 * scale;
    out.m03 = a.m03 + b.m03 * scale;
    out.m13 = a.m13 + b.m13 * scale;
    out.m23 = a.m23 + b.m23 * scale;
    out.m33 = a.m33 + b.m33 * scale;
    return out;
  }

  static sub(a: ReadonlyMat4, b: ReadonlyMat4, out = new Mat4()): Mat4 {
    out.m00 = a.m00 - b.m00;
    out.m10 = a.m10 - b.m10;
    out.m20 = a.m20 - b.m20;
    out.m30 = a.m30 - b.m30;
    out.m01 = a.m01 - b.m01;
    out.m11 = a.m11 - b.m11;
    out.m21 = a.m21 - b.m21;
    out.m31 = a.m31 - b.m31;
    out.m02 = a.m02 - b.m02;
    out.m12 = a.m12 - b.m12;
    out.m22 = a.m22 - b.m22;
    out.m32 = a.m32 - b.m32;
    out.m03 = a.m03 - b.m03;
    out.m13 = a.m13 - b.m13;
    out.m23 = a.m23 - b.m23;
    out.m33 = a.m33 - b.m33;
    return out;
  }

  static mul(a: ReadonlyMat4, b: ReadonlyMat4, out = new Mat4()): Mat4 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a30 = a.m30;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a31 = a.m31;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;
    const a32 = a.m32;
    const a03 = a.m03;
    const a13 = a.m13;
    const a23 = a.m23;
    const a33 = a.m33;

    const b00 = b.m00;
    const b10 = b.m10;
    const b20 = b.m20;
    const b30 = b.m30;
    const b01 = b.m01;
    const b11 = b.m11;
    const b21 = b.m21;
    const b31 = b.m31;
    const b02 = b.m02;
    const b12 = b.m12;
    const b22 = b.m22;
    const b32 = b.m32;
    const b03 = b.m03;
    const b13 = b.m13;
    const b23 = b.m23;
    const b33 = b.m33;

    out.m00 = a00 * b00 + a01 * b10 + a02 * b20 + a03 * b30;
    out.m10 = a10 * b00 + a11 * b10 + a12 * b20 + a13 * b30;
    out.m20 = a20 * b00 + a21 * b10 + a22 * b20 + a23 * b30;
    out.m30 = a30 * b00 + a31 * b10 + a32 * b20 + a33 * b30;

    out.m01 = a00 * b01 + a01 * b11 + a02 * b21 + a03 * b31;
    out.m11 = a10 * b01 + a11 * b11 + a12 * b21 + a13 * b31;
    out.m21 = a20 * b01 + a21 * b11 + a22 * b21 + a23 * b31;
    out.m31 = a30 * b01 + a31 * b11 + a32 * b21 + a33 * b31;

    out.m02 = a00 * b02 + a01 * b12 + a02 * b22 + a03 * b32;
    out.m12 = a10 * b02 + a11 * b12 + a12 * b22 + a13 * b32;
    out.m22 = a20 * b02 + a21 * b12 + a22 * b22 + a23 * b32;
    out.m32 = a30 * b02 + a31 * b12 + a32 * b22 + a33 * b32;

    out.m03 = a00 * b03 + a01 * b13 + a02 * b23 + a03 * b33;
    out.m13 = a10 * b03 + a11 * b13 + a12 * b23 + a13 * b33;
    out.m23 = a20 * b03 + a21 * b13 + a22 * b23 + a23 * b33;
    out.m33 = a30 * b03 + a31 * b13 + a32 * b23 + a33 * b33;
    return out;
  }

  static scale(a: ReadonlyMat4, s: number, out = new Mat4()): Mat4 {
    out.m00 = a.m00 * s;
    out.m10 = a.m10 * s;
    out.m20 = a.m20 * s;
    out.m30 = a.m30 * s;
    out.m01 = a.m01 * s;
    out.m11 = a.m11 * s;
    out.m21 = a.m21 * s;
    out.m31 = a.m31 * s;
    out.m02 = a.m02 * s;
    out.m12 = a.m12 * s;
    out.m22 = a.m22 * s;
    out.m32 = a.m32 * s;
    out.m03 = a.m03 * s;
    out.m13 = a.m13 * s;
    out.m23 = a.m23 * s;
    out.m33 = a.m33 * s;
    return out;
  }

  static negate(a: ReadonlyMat4, out = new Mat4()): Mat4 {
    out.m00 = -a.m00;
    out.m10 = -a.m10;
    out.m20 = -a.m20;
    out.m30 = -a.m30;
    out.m01 = -a.m01;
    out.m11 = -a.m11;
    out.m21 = -a.m21;
    out.m31 = -a.m31;
    out.m02 = -a.m02;
    out.m12 = -a.m12;
    out.m22 = -a.m22;
    out.m32 = -a.m32;
    out.m03 = -a.m03;
    out.m13 = -a.m13;
    out.m23 = -a.m23;
    out.m33 = -a.m33;
    return out;
  }

  static transpose(a: ReadonlyMat4, out = new Mat4()): Mat4 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a30 = a.m30;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a31 = a.m31;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;
    const a32 = a.m32;
    const a03 = a.m03;
    const a13 = a.m13;
    const a23 = a.m23;
    const a33 = a.m33;

    out.m00 = a00;
    out.m10 = a01;
    out.m20 = a02;
    out.m30 = a03;
    out.m01 = a10;
    out.m11 = a11;
    out.m21 = a12;
    out.m31 = a13;
    out.m02 = a20;
    out.m12 = a21;
    out.m22 = a22;
    out.m32 = a23;
    out.m03 = a30;
    out.m13 = a31;
    out.m23 = a32;
    out.m33 = a33;
    return out;
  }

  static adjoint(a: ReadonlyMat4, out = new Mat4()): Mat4 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a30 = a.m30;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a31 = a.m31;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;
    const a32 = a.m32;
    const a03 = a.m03;
    const a13 = a.m13;
    const a23 = a.m23;
    const a33 = a.m33;

    const b00 = a00 * a11 - a10 * a01;
    const b01 = a00 * a21 - a20 * a01;
    const b02 = a00 * a31 - a30 * a01;
    const b03 = a10 * a21 - a20 * a11;
    const b04 = a10 * a31 - a30 * a11;
    const b05 = a20 * a31 - a30 * a21;
    const b06 = a02 * a13 - a12 * a03;
    const b07 = a02 * a23 - a22 * a03;
    const b08 = a02 * a33 - a32 * a03;
    const b09 = a12 * a23 - a22 * a13;
    const b10 = a12 * a33 - a32 * a13;
    const b11 = a22 * a33 - a32 * a23;

    out.m00 = a11 * b11 - a21 * b10 + a31 * b09;
    out.m10 = -a10 * b11 + a20 * b10 - a30 * b09;
    out.m20 = a13 * b05 - a23 * b04 + a33 * b03;
    out.m30 = -a12 * b05 + a22 * b04 - a32 * b03;

    out.m01 = -a01 * b11 + a21 * b08 - a31 * b07;
    out.m11 = a00 * b11 - a20 * b08 + a30 * b07;
    out.m21 = -a03 * b05 + a23 * b02 - a33 * b01;
    out.m31 = a02 * b05 - a22 * b02 + a32 * b01;

    out.m02 = a01 * b10 - a11 * b08 + a31 * b06;
    out.m12 = -a00 * b10 + a10 * b08 - a30 * b06;
    out.m22 = a03 * b04 - a13 * b02 + a33 * b00;
    out.m32 = -a02 * b04 + a12 * b02 - a32 * b00;

    out.m03 = -a01 * b09 + a11 * b07 - a21 * b06;
    out.m13 = a00 * b09 - a10 * b07 + a20 * b06;
    out.m23 = -a03 * b03 + a13 * b01 - a23 * b00;
    out.m33 = a02 * b03 - a12 * b01 + a22 * b00;
    return out;
  }

  static invert(a: ReadonlyMat4, out = new Mat4()): Mat4 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a30 = a.m30;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a31 = a.m31;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;
    const a32 = a.m32;
    const a03 = a.m03;
    const a13 = a.m13;
    const a23 = a.m23;
    const a33 = a.m33;

    const b00 = a00 * a11 - a10 * a01;
    const b01 = a00 * a21 - a20 * a01;
    const b02 = a00 * a31 - a30 * a01;
    const b03 = a10 * a21 - a20 * a11;
    const b04 = a10 * a31 - a30 * a11;
    const b05 = a20 * a31 - a30 * a21;
    const b06 = a02 * a13 - a12 * a03;
    const b07 = a02 * a23 - a22 * a03;
    const b08 = a02 * a33 - a32 * a03;
    const b09 = a12 * a23 - a22 * a13;
    const b10 = a12 * a33 - a32 * a13;
    const b11 = a22 * a33 - a32 * a23;

    const det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return out.zero();
    }

    const invDet = 1 / det;
    out.m00 = (a11 * b11 - a21 * b10 + a31 * b09) * invDet;
    out.m10 = (-a10 * b11 + a20 * b10 - a30 * b09) * invDet;
    out.m20 = (a13 * b05 - a23 * b04 + a33 * b03) * invDet;
    out.m30 = (-a12 * b05 + a22 * b04 - a32 * b03) * invDet;

    out.m01 = (-a01 * b11 + a21 * b08 - a31 * b07) * invDet;
    out.m11 = (a00 * b11 - a20 * b08 + a30 * b07) * invDet;
    out.m21 = (-a03 * b05 + a23 * b02 - a33 * b01) * invDet;
    out.m31 = (a02 * b05 - a22 * b02 + a32 * b01) * invDet;

    out.m02 = (a01 * b10 - a11 * b08 + a31 * b06) * invDet;
    out.m12 = (-a00 * b10 + a10 * b08 - a30 * b06) * invDet;
    out.m22 = (a03 * b04 - a13 * b02 + a33 * b00) * invDet;
    out.m32 = (-a02 * b04 + a12 * b02 - a32 * b00) * invDet;

    out.m03 = (-a01 * b09 + a11 * b07 - a21 * b06) * invDet;
    out.m13 = (a00 * b09 - a10 * b07 + a20 * b06) * invDet;
    out.m23 = (-a03 * b03 + a13 * b01 - a23 * b00) * invDet;
    out.m33 = (a02 * b03 - a12 * b01 + a22 * b00) * invDet;
    return out;
  }

  static translate(a: ReadonlyMat4, v: ReadonlyVec3, out = new Mat4()): Mat4 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a30 = a.m30;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a31 = a.m31;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;
    const a32 = a.m32;
    const x = v.x;
    const y = v.y;
    const z = v.z;

    out.m00 = a00;
    out.m10 = a10;
    out.m20 = a20;
    out.m30 = a30;
    out.m01 = a01;
    out.m11 = a11;
    out.m21 = a21;
    out.m31 = a31;
    out.m02 = a02;
    out.m12 = a12;
    out.m22 = a22;
    out.m32 = a32;
    out.m03 = a00 * x + a01 * y + a02 * z + a.m03;
    out.m13 = a10 * x + a11 * y + a12 * z + a.m13;
    out.m23 = a20 * x + a21 * y + a22 * z + a.m23;
    out.m33 = a30 * x + a31 * y + a32 * z + a.m33;
    return out;
  }

  static rotateX(a: ReadonlyMat4, radians: number, out = new Mat4()): Mat4 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a31 = a.m31;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;
    const a32 = a.m32;

    out.m00 = a.m00;
    out.m10 = a.m10;
    out.m20 = a.m20;
    out.m30 = a.m30;

    out.m01 = a01 * cos + a02 * sin;
    out.m11 = a11 * cos + a12 * sin;
    out.m21 = a21 * cos + a22 * sin;
    out.m31 = a31 * cos + a32 * sin;

    out.m02 = -a01 * sin + a02 * cos;
    out.m12 = -a11 * sin + a12 * cos;
    out.m22 = -a21 * sin + a22 * cos;
    out.m32 = -a31 * sin + a32 * cos;

    out.m03 = a.m03;
    out.m13 = a.m13;
    out.m23 = a.m23;
    out.m33 = a.m33;
    return out;
  }

  static rotateY(a: ReadonlyMat4, radians: number, out = new Mat4()): Mat4 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a30 = a.m30;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;
    const a32 = a.m32;

    out.m00 = a00 * cos - a02 * sin;
    out.m10 = a10 * cos - a12 * sin;
    out.m20 = a20 * cos - a22 * sin;
    out.m30 = a30 * cos - a32 * sin;

    out.m01 = a.m01;
    out.m11 = a.m11;
    out.m21 = a.m21;
    out.m31 = a.m31;

    out.m02 = a00 * sin + a02 * cos;
    out.m12 = a10 * sin + a12 * cos;
    out.m22 = a20 * sin + a22 * cos;
    out.m32 = a30 * sin + a32 * cos;

    out.m03 = a.m03;
    out.m13 = a.m13;
    out.m23 = a.m23;
    out.m33 = a.m33;
    return out;
  }

  static rotateZ(a: ReadonlyMat4, radians: number, out = new Mat4()): Mat4 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a30 = a.m30;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a31 = a.m31;

    out.m00 = a00 * cos + a01 * sin;
    out.m10 = a10 * cos + a11 * sin;
    out.m20 = a20 * cos + a21 * sin;
    out.m30 = a30 * cos + a31 * sin;

    out.m01 = -a00 * sin + a01 * cos;
    out.m11 = -a10 * sin + a11 * cos;
    out.m21 = -a20 * sin + a21 * cos;
    out.m31 = -a30 * sin + a31 * cos;

    out.m02 = a.m02;
    out.m12 = a.m12;
    out.m22 = a.m22;
    out.m32 = a.m32;

    out.m03 = a.m03;
    out.m13 = a.m13;
    out.m23 = a.m23;
    out.m33 = a.m33;
    return out;
  }

  static scaleBy(a: ReadonlyMat4, v: ReadonlyVec3, out = new Mat4()): Mat4 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.m00 = a.m00 * x;
    out.m10 = a.m10 * x;
    out.m20 = a.m20 * x;
    out.m30 = a.m30 * x;
    out.m01 = a.m01 * y;
    out.m11 = a.m11 * y;
    out.m21 = a.m21 * y;
    out.m31 = a.m31 * y;
    out.m02 = a.m02 * z;
    out.m12 = a.m12 * z;
    out.m22 = a.m22 * z;
    out.m32 = a.m32 * z;
    out.m03 = a.m03;
    out.m13 = a.m13;
    out.m23 = a.m23;
    out.m33 = a.m33;
    return out;
  }

  static lerp(a: ReadonlyMat4, b: ReadonlyMat4, t: number, out = new Mat4()): Mat4 {
    out.m00 = a.m00 + (b.m00 - a.m00) * t;
    out.m10 = a.m10 + (b.m10 - a.m10) * t;
    out.m20 = a.m20 + (b.m20 - a.m20) * t;
    out.m30 = a.m30 + (b.m30 - a.m30) * t;
    out.m01 = a.m01 + (b.m01 - a.m01) * t;
    out.m11 = a.m11 + (b.m11 - a.m11) * t;
    out.m21 = a.m21 + (b.m21 - a.m21) * t;
    out.m31 = a.m31 + (b.m31 - a.m31) * t;
    out.m02 = a.m02 + (b.m02 - a.m02) * t;
    out.m12 = a.m12 + (b.m12 - a.m12) * t;
    out.m22 = a.m22 + (b.m22 - a.m22) * t;
    out.m32 = a.m32 + (b.m32 - a.m32) * t;
    out.m03 = a.m03 + (b.m03 - a.m03) * t;
    out.m13 = a.m13 + (b.m13 - a.m13) * t;
    out.m23 = a.m23 + (b.m23 - a.m23) * t;
    out.m33 = a.m33 + (b.m33 - a.m33) * t;
    return out;
  }

  static transformVec4(m: ReadonlyMat4, v: ReadonlyVec4, out = new Vec4()): Vec4 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    const w = v.w;
    out.x = m.m00 * x + m.m01 * y + m.m02 * z + m.m03 * w;
    out.y = m.m10 * x + m.m11 * y + m.m12 * z + m.m13 * w;
    out.z = m.m20 * x + m.m21 * y + m.m22 * z + m.m23 * w;
    out.w = m.m30 * x + m.m31 * y + m.m32 * z + m.m33 * w;
    return out;
  }

  static transformPoint(m: ReadonlyMat4, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    const w = m.m30 * x + m.m31 * y + m.m32 * z + m.m33;
    const invW = w !== 0 ? 1 / w : 1;
    out.x = (m.m00 * x + m.m01 * y + m.m02 * z + m.m03) * invW;
    out.y = (m.m10 * x + m.m11 * y + m.m12 * z + m.m13) * invW;
    out.z = (m.m20 * x + m.m21 * y + m.m22 * z + m.m23) * invW;
    return out;
  }

  /**
   * Projects a 3D world-space point `worldPoint` through a WebGL (`[-1, 1]` NDC depth)
   * view-projection matrix `viewProj` into top-left viewport pixel coordinates `(x, y)` and
   * `[0, 1]` depth `z` into `out`.
   */
  static project(
    viewProj: ReadonlyMat4,
    worldPoint: ReadonlyVec3,
    viewport: ReadonlyViewport,
    out = new Vec3(),
  ): Vec3 {
    const x = worldPoint.x;
    const y = worldPoint.y;
    const z = worldPoint.z;
    const w = viewProj.m30 * x + viewProj.m31 * y + viewProj.m32 * z + viewProj.m33;
    const invW = w !== 0 ? 1 / w : 1;
    const ndcX = (viewProj.m00 * x + viewProj.m01 * y + viewProj.m02 * z + viewProj.m03) * invW;
    const ndcY = (viewProj.m10 * x + viewProj.m11 * y + viewProj.m12 * z + viewProj.m13) * invW;
    const ndcZ = (viewProj.m20 * x + viewProj.m21 * y + viewProj.m22 * z + viewProj.m23) * invW;
    const vpX = viewport.x ?? 0;
    const vpY = viewport.y ?? 0;
    out.x = vpX + (ndcX * 0.5 + 0.5) * viewport.width;
    out.y = vpY + (0.5 - ndcY * 0.5) * viewport.height;
    out.z = ndcZ * 0.5 + 0.5;
    return out;
  }

  /**
   * Projects a 3D world-space point `worldPoint` through a WebGPU (`[0, 1]` or reversed-Z `[1, 0]`
   * NDC depth) view-projection matrix `viewProj` into top-left viewport pixel coordinates `(x, y)`
   * and depth `z` into `out`.
   */
  static projectZO(
    viewProj: ReadonlyMat4,
    worldPoint: ReadonlyVec3,
    viewport: ReadonlyViewport,
    out = new Vec3(),
  ): Vec3 {
    const x = worldPoint.x;
    const y = worldPoint.y;
    const z = worldPoint.z;
    const w = viewProj.m30 * x + viewProj.m31 * y + viewProj.m32 * z + viewProj.m33;
    const invW = w !== 0 ? 1 / w : 1;
    const ndcX = (viewProj.m00 * x + viewProj.m01 * y + viewProj.m02 * z + viewProj.m03) * invW;
    const ndcY = (viewProj.m10 * x + viewProj.m11 * y + viewProj.m12 * z + viewProj.m13) * invW;
    const ndcZ = (viewProj.m20 * x + viewProj.m21 * y + viewProj.m22 * z + viewProj.m23) * invW;
    const vpX = viewport.x ?? 0;
    const vpY = viewport.y ?? 0;
    out.x = vpX + (ndcX * 0.5 + 0.5) * viewport.width;
    out.y = vpY + (0.5 - ndcY * 0.5) * viewport.height;
    out.z = ndcZ;
    return out;
  }

  /**
   * Unprojects a top-left viewport point `(screenX, screenY, depth)` with `depth` in `[0, 1]`
   * through an inverse WebGL (`[-1, 1]` NDC depth) view-projection matrix `invViewProj` into
   * 3D world space in `out`.
   */
  static unproject(
    invViewProj: ReadonlyMat4,
    screenPoint: ReadonlyVec3,
    viewport: ReadonlyViewport,
    out = new Vec3(),
  ): Vec3 {
    const vpX = viewport.x ?? 0;
    const vpY = viewport.y ?? 0;
    const ndcX = ((screenPoint.x - vpX) / viewport.width) * 2 - 1;
    const ndcY = 1 - ((screenPoint.y - vpY) / viewport.height) * 2;
    const ndcZ = screenPoint.z * 2 - 1;
    const w =
      invViewProj.m30 * ndcX + invViewProj.m31 * ndcY + invViewProj.m32 * ndcZ + invViewProj.m33;
    const invW = w !== 0 ? 1 / w : 1;
    out.x =
      (invViewProj.m00 * ndcX + invViewProj.m01 * ndcY + invViewProj.m02 * ndcZ + invViewProj.m03) *
      invW;
    out.y =
      (invViewProj.m10 * ndcX + invViewProj.m11 * ndcY + invViewProj.m12 * ndcZ + invViewProj.m13) *
      invW;
    out.z =
      (invViewProj.m20 * ndcX + invViewProj.m21 * ndcY + invViewProj.m22 * ndcZ + invViewProj.m23) *
      invW;
    return out;
  }

  /**
   * Unprojects a top-left viewport point `(screenX, screenY, depth)` with `depth` in `[0, 1]`
   * through an inverse WebGPU (`[0, 1]` or reversed-Z `[1, 0]` NDC depth) view-projection matrix
   * `invViewProj` into 3D world space in `out`.
   */
  static unprojectZO(
    invViewProj: ReadonlyMat4,
    screenPoint: ReadonlyVec3,
    viewport: ReadonlyViewport,
    out = new Vec3(),
  ): Vec3 {
    const vpX = viewport.x ?? 0;
    const vpY = viewport.y ?? 0;
    const ndcX = ((screenPoint.x - vpX) / viewport.width) * 2 - 1;
    const ndcY = 1 - ((screenPoint.y - vpY) / viewport.height) * 2;
    const ndcZ = screenPoint.z;
    const w =
      invViewProj.m30 * ndcX + invViewProj.m31 * ndcY + invViewProj.m32 * ndcZ + invViewProj.m33;
    const invW = w !== 0 ? 1 / w : 1;
    out.x =
      (invViewProj.m00 * ndcX + invViewProj.m01 * ndcY + invViewProj.m02 * ndcZ + invViewProj.m03) *
      invW;
    out.y =
      (invViewProj.m10 * ndcX + invViewProj.m11 * ndcY + invViewProj.m12 * ndcZ + invViewProj.m13) *
      invW;
    out.z =
      (invViewProj.m20 * ndcX + invViewProj.m21 * ndcY + invViewProj.m22 * ndcZ + invViewProj.m23) *
      invW;
    return out;
  }

  static transformVector(m: ReadonlyMat4, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.x = m.m00 * x + m.m01 * y + m.m02 * z;
    out.y = m.m10 * x + m.m11 * y + m.m12 * z;
    out.z = m.m20 * x + m.m21 * y + m.m22 * z;
    return out;
  }

  static transformDirection(m: ReadonlyMat4, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    const rx = m.m00 * x + m.m01 * y + m.m02 * z;
    const ry = m.m10 * x + m.m11 * y + m.m12 * z;
    const rz = m.m20 * x + m.m21 * y + m.m22 * z;
    const len = Math.hypot(rx, ry, rz);
    if (len > 0) {
      const inv = 1 / len;
      out.x = rx * inv;
      out.y = ry * inv;
      out.z = rz * inv;
    } else {
      out.x = 0;
      out.y = 0;
      out.z = 0;
    }
    return out;
  }

  static fromQuat(q: ReadonlyQuat, out = new Mat4()): Mat4 {
    return out.fromQuat(q);
  }

  static fromTRS(
    position: ReadonlyVec3,
    rotation: ReadonlyQuat,
    scale: ReadonlyVec3,
    out = new Mat4(),
  ): Mat4 {
    return out.fromTRS(position, rotation, scale);
  }

  static targetTo(
    eye: ReadonlyVec3,
    target: ReadonlyVec3,
    up: ReadonlyVec3 = Vec3.UP,
    out = new Mat4(),
  ): Mat4 {
    return out.targetTo(eye, target, up);
  }

  static frustum(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
    out = new Mat4(),
  ): Mat4 {
    return out.frustum(left, right, bottom, top, near, far);
  }

  static frustumZO(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
    out = new Mat4(),
  ): Mat4 {
    return out.frustumZO(left, right, bottom, top, near, far);
  }

  static frustumReversedZO(
    left: number,
    right: number,
    bottom: number,
    top: number,
    near: number,
    far: number,
    out = new Mat4(),
  ): Mat4 {
    return out.frustumReversedZO(left, right, bottom, top, near, far);
  }

  static invertRigid(m: ReadonlyMat4, out = new Mat4()): Mat4 {
    return out.copy(m).invertRigid();
  }

  static invertAffine(m: ReadonlyMat4, out = new Mat4()): Mat4 {
    return out.copy(m).invertAffine();
  }

  static transformPointAffine(m: ReadonlyMat4, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.x = m.m00 * x + m.m01 * y + m.m02 * z + m.m03;
    out.y = m.m10 * x + m.m11 * y + m.m12 * z + m.m13;
    out.z = m.m20 * x + m.m21 * y + m.m22 * z + m.m23;
    return out;
  }

  //////// Static scalar operations

  static determinant(m: ReadonlyMat4): number {
    const b00 = m.m00 * m.m11 - m.m10 * m.m01;
    const b01 = m.m00 * m.m21 - m.m20 * m.m01;
    const b02 = m.m00 * m.m31 - m.m30 * m.m01;
    const b03 = m.m10 * m.m21 - m.m20 * m.m11;
    const b04 = m.m10 * m.m31 - m.m30 * m.m11;
    const b05 = m.m20 * m.m31 - m.m30 * m.m21;

    const b06 = m.m02 * m.m13 - m.m12 * m.m03;
    const b07 = m.m02 * m.m23 - m.m22 * m.m03;
    const b08 = m.m02 * m.m33 - m.m32 * m.m03;
    const b09 = m.m12 * m.m23 - m.m22 * m.m13;
    const b10 = m.m12 * m.m33 - m.m32 * m.m13;
    const b11 = m.m22 * m.m33 - m.m32 * m.m23;

    return b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
  }

  static trace(m: ReadonlyMat4): number {
    return m.m00 + m.m11 + m.m22 + m.m33;
  }

  static frobeniusNorm(m: ReadonlyMat4): number {
    return Math.hypot(
      m.m00,
      m.m10,
      m.m20,
      m.m30,
      m.m01,
      m.m11,
      m.m21,
      m.m31,
      m.m02,
      m.m12,
      m.m22,
      m.m32,
      m.m03,
      m.m13,
      m.m23,
      m.m33,
    );
  }

  static equals(a: ReadonlyMat4, b: ReadonlyMat4): boolean {
    return (
      a.m00 === b.m00 &&
      a.m10 === b.m10 &&
      a.m20 === b.m20 &&
      a.m30 === b.m30 &&
      a.m01 === b.m01 &&
      a.m11 === b.m11 &&
      a.m21 === b.m21 &&
      a.m31 === b.m31 &&
      a.m02 === b.m02 &&
      a.m12 === b.m12 &&
      a.m22 === b.m22 &&
      a.m32 === b.m32 &&
      a.m03 === b.m03 &&
      a.m13 === b.m13 &&
      a.m23 === b.m23 &&
      a.m33 === b.m33
    );
  }

  static approxEquals(a: ReadonlyMat4, b: ReadonlyMat4, epsilon = Mat4.EPSILON): boolean {
    return (
      Math.abs(a.m00 - b.m00) <= epsilon &&
      Math.abs(a.m10 - b.m10) <= epsilon &&
      Math.abs(a.m20 - b.m20) <= epsilon &&
      Math.abs(a.m30 - b.m30) <= epsilon &&
      Math.abs(a.m01 - b.m01) <= epsilon &&
      Math.abs(a.m11 - b.m11) <= epsilon &&
      Math.abs(a.m21 - b.m21) <= epsilon &&
      Math.abs(a.m31 - b.m31) <= epsilon &&
      Math.abs(a.m02 - b.m02) <= epsilon &&
      Math.abs(a.m12 - b.m12) <= epsilon &&
      Math.abs(a.m22 - b.m22) <= epsilon &&
      Math.abs(a.m32 - b.m32) <= epsilon &&
      Math.abs(a.m03 - b.m03) <= epsilon &&
      Math.abs(a.m13 - b.m13) <= epsilon &&
      Math.abs(a.m23 - b.m23) <= epsilon &&
      Math.abs(a.m33 - b.m33) <= epsilon
    );
  }
}
