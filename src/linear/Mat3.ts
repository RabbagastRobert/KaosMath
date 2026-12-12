import type { ReadonlyQuat } from "./Quat.js";
import type { MutableArrayLike } from "../core/types.js";
import { Vec2 } from "./Vec2.js";
import type { ReadonlyVec2 } from "./Vec2.js";
import { Vec3 } from "./Vec3.js";
import type { ReadonlyVec3 } from "./Vec3.js";
import type { ReadonlyMat2 } from "./Mat2.js";
import type { ReadonlyMat4 } from "./Mat4.js";
import { EPSILON } from "../core/scalar.js";

/**
 * A mutable 3x3 column-major matrix-like object.
 *
 * Matrix layout (`m{row}{col}`):
 * ```
 * | m00  m01  m02 |
 * | m10  m11  m12 |
 * | m20  m21  m22 |
 * ```
 * Column-major order: `[m00, m10, m20, m01, m11, m21, m02, m12, m22]`.
 */
export interface Mat3Like {
  m00: number;
  m10: number;
  m20: number;
  m01: number;
  m11: number;
  m21: number;
  m02: number;
  m12: number;
  m22: number;
}

/** A read-only 3x3 column-major matrix-like object. */
export interface ReadonlyMat3 {
  readonly m00: number;
  readonly m10: number;
  readonly m20: number;
  readonly m01: number;
  readonly m11: number;
  readonly m21: number;
  readonly m02: number;
  readonly m12: number;
  readonly m22: number;
}

/**
 * 3x3 column-major matrix
 */
export class Mat3 implements Mat3Like {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 9;

  /** Frozen 3x3 identity matrix. */
  static readonly IDENTITY: ReadonlyMat3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Mat3(1, 0, 0, 0, 1, 0, 0, 0, 1),
  );
  /** Frozen 3x3 zero matrix. */
  static readonly ZERO: ReadonlyMat3 = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new Mat3(0, 0, 0, 0, 0, 0, 0, 0, 0),
  );

  //////// Properties

  /** Row 0, column 0 (index 0 in column-major order). */
  m00: number;
  /** Row 1, column 0 (index 1 in column-major order). */
  m10: number;
  /** Row 2, column 0 (index 2 in column-major order). */
  m20: number;
  /** Row 0, column 1 (index 3 in column-major order). */
  m01: number;
  /** Row 1, column 1 (index 4 in column-major order). */
  m11: number;
  /** Row 2, column 1 (index 5 in column-major order). */
  m21: number;
  /** Row 0, column 2 (index 6 in column-major order). */
  m02: number;
  /** Row 1, column 2 (index 7 in column-major order). */
  m12: number;
  /** Row 2, column 2 (index 8 in column-major order). */
  m22: number;

  //////// Constructor

  /**
   * Creates a new 3x3 matrix in column-major order (`m00, m10, m20, m01, m11, m21, m02, m12, m22`).
   * If no arguments are passed, an identity matrix is created.
   */
  constructor(m00 = 1, m10 = 0, m20 = 0, m01 = 0, m11 = 1, m21 = 0, m02 = 0, m12 = 0, m22 = 1) {
    this.m00 = m00;
    this.m10 = m10;
    this.m20 = m20;
    this.m01 = m01;
    this.m11 = m11;
    this.m21 = m21;
    this.m02 = m02;
    this.m12 = m12;
    this.m22 = m22;
  }

  //////// Public methods

  /** Sets all nine elements in column-major order (`m00, m10, m20, m01, m11, m21, m02, m12, m22`). */
  set(
    m00: number,
    m10: number,
    m20: number,
    m01: number,
    m11: number,
    m21: number,
    m02: number,
    m12: number,
    m22: number,
  ): this {
    this.m00 = m00;
    this.m10 = m10;
    this.m20 = m20;
    this.m01 = m01;
    this.m11 = m11;
    this.m21 = m21;
    this.m02 = m02;
    this.m12 = m12;
    this.m22 = m22;
    return this;
  }

  /** Sets all nine elements in row-major order (`m00, m01, m02, m10, m11, m12, m20, m21, m22`). */
  setRowMajor(
    m00: number,
    m01: number,
    m02: number,
    m10: number,
    m11: number,
    m12: number,
    m20: number,
    m21: number,
    m22: number,
  ): this {
    this.m00 = m00;
    this.m10 = m10;
    this.m20 = m20;
    this.m01 = m01;
    this.m11 = m11;
    this.m21 = m21;
    this.m02 = m02;
    this.m12 = m12;
    this.m22 = m22;
    return this;
  }

  /** Resets this matrix to the identity matrix. */
  identity(): this {
    this.m00 = 1;
    this.m10 = 0;
    this.m20 = 0;
    this.m01 = 0;
    this.m11 = 1;
    this.m21 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = 1;
    return this;
  }

  /** Resets all elements of this matrix to `0`. */
  zero(): this {
    this.m00 = 0;
    this.m10 = 0;
    this.m20 = 0;
    this.m01 = 0;
    this.m11 = 0;
    this.m21 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = 0;
    return this;
  }

  /** Copies elements from `m`. */
  copy(m: ReadonlyMat3): this {
    this.m00 = m.m00;
    this.m10 = m.m10;
    this.m20 = m.m20;
    this.m01 = m.m01;
    this.m11 = m.m11;
    this.m21 = m.m21;
    this.m02 = m.m02;
    this.m12 = m.m12;
    this.m22 = m.m22;
    return this;
  }

  /** Returns a new `Mat3` with the same elements. */
  clone(): Mat3 {
    return new Mat3(
      this.m00,
      this.m10,
      this.m20,
      this.m01,
      this.m11,
      this.m21,
      this.m02,
      this.m12,
      this.m22,
    );
  }

  /** Sets the upper-left 2x2 from `m` and resets the remaining elements to identity. */
  fromMat2(m: ReadonlyMat2): this {
    this.m00 = m.m00;
    this.m10 = m.m10;
    this.m20 = 0;
    this.m01 = m.m01;
    this.m11 = m.m11;
    this.m21 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = 1;
    return this;
  }

  /** Extracts the upper-left 3x3 submatrix from `m`. */
  fromMat4(m: ReadonlyMat4): this {
    this.m00 = m.m00;
    this.m10 = m.m10;
    this.m20 = m.m20;
    this.m01 = m.m01;
    this.m11 = m.m11;
    this.m21 = m.m21;
    this.m02 = m.m02;
    this.m12 = m.m12;
    this.m22 = m.m22;
    return this;
  }

  /**
   * Computes the 3x3 normal matrix (`transpose(inverse(mat3(m)))`) from `m` for transforming
   * surface normals under non-uniform scale or shear.
   * Falls back to `identity()` if the upper-left 3x3 is singular.
   */
  normalFromMat4(m: ReadonlyMat4): this {
    const a00 = m.m00;
    const a10 = m.m10;
    const a20 = m.m20;
    const a01 = m.m01;
    const a11 = m.m11;
    const a21 = m.m21;
    const a02 = m.m02;
    const a12 = m.m12;
    const a22 = m.m22;

    const c00 = a11 * a22 - a12 * a21;
    const c01 = a12 * a20 - a10 * a22;
    const c02 = a10 * a21 - a11 * a20;

    const det = a00 * c00 + a01 * c01 + a02 * c02;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return this.identity();
    }

    const invDet = 1 / det;
    // (A^-1)^T = cof(A) / det(A)
    this.m00 = c00 * invDet;
    this.m10 = (a02 * a21 - a01 * a22) * invDet;
    this.m20 = (a01 * a12 - a02 * a11) * invDet;

    this.m01 = c01 * invDet;
    this.m11 = (a00 * a22 - a02 * a20) * invDet;
    this.m21 = (a02 * a10 - a00 * a12) * invDet;

    this.m02 = c02 * invDet;
    this.m12 = (a01 * a20 - a00 * a21) * invDet;
    this.m22 = (a00 * a11 - a01 * a10) * invDet;
    return this;
  }

  /** Sets this matrix to the 3x3 rotation matrix represented by unit quaternion `q`. */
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
    this.m01 = xy - wz;
    this.m11 = 1 - (xx + zz);
    this.m21 = yz + wx;
    this.m02 = xz + wy;
    this.m12 = yz - wx;
    this.m22 = 1 - (xx + yy);
    return this;
  }

  /**
   * Sets this matrix to the skew-symmetric cross-product matrix `[v]_x` such that
   * `this.transformVec3(u) === Vec3.cross(v, u)` (useful for impulse/inertia calculations).
   */
  fromSkewSymmetric(v: ReadonlyVec3): this {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    this.m00 = 0;
    this.m10 = z;
    this.m20 = -y;
    this.m01 = -z;
    this.m11 = 0;
    this.m21 = x;
    this.m02 = y;
    this.m12 = -x;
    this.m22 = 0;
    return this;
  }

  /** Sets this matrix to the outer product `a * b^T` (`m_{ij} = a_i * b_j`). */
  outerProduct(a: ReadonlyVec3, b: ReadonlyVec3): this {
    const ax = a.x;
    const ay = a.y;
    const az = a.z;
    const bx = b.x;
    const by = b.y;
    const bz = b.z;
    this.m00 = ax * bx;
    this.m10 = ay * bx;
    this.m20 = az * bx;
    this.m01 = ax * by;
    this.m11 = ay * by;
    this.m21 = az * by;
    this.m02 = ax * bz;
    this.m12 = ay * bz;
    this.m22 = az * bz;
    return this;
  }

  /**
   * Reads a 12-float WGSL `mat3x3<f32>` / WebGL2 `std140` padded column-major matrix
   * `[m00, m10, m20, _, m01, m11, m21, _, m02, m12, m22, _]` starting at `offset`.
   */
  fromPaddedArray(array: ArrayLike<number>, offset = 0): this {
    this.m00 = array[offset];
    this.m10 = array[offset + 1];
    this.m20 = array[offset + 2];
    this.m01 = array[offset + 4];
    this.m11 = array[offset + 5];
    this.m21 = array[offset + 6];
    this.m02 = array[offset + 8];
    this.m12 = array[offset + 9];
    this.m22 = array[offset + 10];
    return this;
  }

  /**
   * Writes a 12-float WGSL `mat3x3<f32>` / WebGL2 `std140` padded column-major matrix
   * `[m00, m10, m20, 0, m01, m11, m21, 0, m02, m12, m22, 0]` into `out` starting at `offset`,
   * or returns a new 12-element tuple.
   */
  toPaddedArray(): [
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
  toPaddedArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toPaddedArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.m00,
        this.m10,
        this.m20,
        0,
        this.m01,
        this.m11,
        this.m21,
        0,
        this.m02,
        this.m12,
        this.m22,
        0,
      ];
    }
    out[offset] = this.m00;
    out[offset + 1] = this.m10;
    out[offset + 2] = this.m20;
    out[offset + 3] = 0;
    out[offset + 4] = this.m01;
    out[offset + 5] = this.m11;
    out[offset + 6] = this.m21;
    out[offset + 7] = 0;
    out[offset + 8] = this.m02;
    out[offset + 9] = this.m12;
    out[offset + 10] = this.m22;
    out[offset + 11] = 0;
    return out;
  }

  /** Reads `[m00, m10, m20, m01, m11, m21, m02, m12, m22]` from a column-major array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.m00 = array[offset];
    this.m10 = array[offset + 1];
    this.m20 = array[offset + 2];
    this.m01 = array[offset + 3];
    this.m11 = array[offset + 4];
    this.m21 = array[offset + 5];
    this.m02 = array[offset + 6];
    this.m12 = array[offset + 7];
    this.m22 = array[offset + 8];
    return this;
  }

  /**
   * Writes `[m00, m10, m20, m01, m11, m21, m02, m12, m22]` in column-major order into an
   * array/TypedArray starting at `offset`, or returns a new 9-element tuple.
   */
  toArray(): [number, number, number, number, number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        this.m00,
        this.m10,
        this.m20,
        this.m01,
        this.m11,
        this.m21,
        this.m02,
        this.m12,
        this.m22,
      ];
    }
    out[offset] = this.m00;
    out[offset + 1] = this.m10;
    out[offset + 2] = this.m20;
    out[offset + 3] = this.m01;
    out[offset + 4] = this.m11;
    out[offset + 5] = this.m21;
    out[offset + 6] = this.m02;
    out[offset + 7] = this.m12;
    out[offset + 8] = this.m22;
    return out;
  }

  /** Sets columns 0, 1, and 2 from `col0`, `col1`, and `col2`. */
  fromColumns(col0: ReadonlyVec3, col1: ReadonlyVec3, col2: ReadonlyVec3): this {
    this.m00 = col0.x;
    this.m10 = col0.y;
    this.m20 = col0.z;
    this.m01 = col1.x;
    this.m11 = col1.y;
    this.m21 = col1.z;
    this.m02 = col2.x;
    this.m12 = col2.y;
    this.m22 = col2.z;
    return this;
  }

  /** Sets rows 0, 1, and 2 from `row0`, `row1`, and `row2`. */
  fromRows(row0: ReadonlyVec3, row1: ReadonlyVec3, row2: ReadonlyVec3): this {
    this.m00 = row0.x;
    this.m10 = row1.x;
    this.m20 = row2.x;
    this.m01 = row0.y;
    this.m11 = row1.y;
    this.m21 = row2.y;
    this.m02 = row0.z;
    this.m12 = row1.z;
    this.m22 = row2.z;
    return this;
  }

  /** Extracts column `index` (`0`, `1`, or `2`) into `out`. */
  getColumn(index: 0 | 1 | 2, out = new Vec3()): Vec3 {
    if (index === 0) {
      return out.set(this.m00, this.m10, this.m20);
    }
    if (index === 1) {
      return out.set(this.m01, this.m11, this.m21);
    }
    return out.set(this.m02, this.m12, this.m22);
  }

  /** Sets column `index` (`0`, `1`, or `2`) from `v`. */
  setColumn(index: 0 | 1 | 2, v: ReadonlyVec3): this {
    if (index === 0) {
      this.m00 = v.x;
      this.m10 = v.y;
      this.m20 = v.z;
    } else if (index === 1) {
      this.m01 = v.x;
      this.m11 = v.y;
      this.m21 = v.z;
    } else {
      this.m02 = v.x;
      this.m12 = v.y;
      this.m22 = v.z;
    }
    return this;
  }

  /** Extracts row `index` (`0`, `1`, or `2`) into `out`. */
  getRow(index: 0 | 1 | 2, out = new Vec3()): Vec3 {
    if (index === 0) {
      return out.set(this.m00, this.m01, this.m02);
    }
    if (index === 1) {
      return out.set(this.m10, this.m11, this.m12);
    }
    return out.set(this.m20, this.m21, this.m22);
  }

  /** Sets row `index` (`0`, `1`, or `2`) from `v`. */
  setRow(index: 0 | 1 | 2, v: ReadonlyVec3): this {
    if (index === 0) {
      this.m00 = v.x;
      this.m01 = v.y;
      this.m02 = v.z;
    } else if (index === 1) {
      this.m10 = v.x;
      this.m11 = v.y;
      this.m12 = v.z;
    } else {
      this.m20 = v.x;
      this.m21 = v.y;
      this.m22 = v.z;
    }
    return this;
  }

  //////// Arithmetic (in-place)

  /** Adds `m` element-wise to this matrix. */
  add(m: ReadonlyMat3): this {
    this.m00 += m.m00;
    this.m10 += m.m10;
    this.m20 += m.m20;
    this.m01 += m.m01;
    this.m11 += m.m11;
    this.m21 += m.m21;
    this.m02 += m.m02;
    this.m12 += m.m12;
    this.m22 += m.m22;
    return this;
  }

  /** Adds `m * scale` element-wise to this matrix. */
  addScaled(m: ReadonlyMat3, scale: number): this {
    this.m00 += m.m00 * scale;
    this.m10 += m.m10 * scale;
    this.m20 += m.m20 * scale;
    this.m01 += m.m01 * scale;
    this.m11 += m.m11 * scale;
    this.m21 += m.m21 * scale;
    this.m02 += m.m02 * scale;
    this.m12 += m.m12 * scale;
    this.m22 += m.m22 * scale;
    return this;
  }

  /** Subtracts `m` element-wise from this matrix. */
  sub(m: ReadonlyMat3): this {
    this.m00 -= m.m00;
    this.m10 -= m.m10;
    this.m20 -= m.m20;
    this.m01 -= m.m01;
    this.m11 -= m.m11;
    this.m21 -= m.m21;
    this.m02 -= m.m02;
    this.m12 -= m.m12;
    this.m22 -= m.m22;
    return this;
  }

  /** Post-multiplies this matrix by `m` (`this = this * m`). */
  mul(m: ReadonlyMat3): this {
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;

    const b00 = m.m00;
    const b10 = m.m10;
    const b20 = m.m20;
    const b01 = m.m01;
    const b11 = m.m11;
    const b21 = m.m21;
    const b02 = m.m02;
    const b12 = m.m12;
    const b22 = m.m22;

    this.m00 = a00 * b00 + a01 * b10 + a02 * b20;
    this.m10 = a10 * b00 + a11 * b10 + a12 * b20;
    this.m20 = a20 * b00 + a21 * b10 + a22 * b20;

    this.m01 = a00 * b01 + a01 * b11 + a02 * b21;
    this.m11 = a10 * b01 + a11 * b11 + a12 * b21;
    this.m21 = a20 * b01 + a21 * b11 + a22 * b21;

    this.m02 = a00 * b02 + a01 * b12 + a02 * b22;
    this.m12 = a10 * b02 + a11 * b12 + a12 * b22;
    this.m22 = a20 * b02 + a21 * b12 + a22 * b22;
    return this;
  }

  /** Pre-multiplies this matrix by `m` (`this = m * this`). */
  premul(m: ReadonlyMat3): this {
    const a00 = m.m00;
    const a10 = m.m10;
    const a20 = m.m20;
    const a01 = m.m01;
    const a11 = m.m11;
    const a21 = m.m21;
    const a02 = m.m02;
    const a12 = m.m12;
    const a22 = m.m22;

    const b00 = this.m00;
    const b10 = this.m10;
    const b20 = this.m20;
    const b01 = this.m01;
    const b11 = this.m11;
    const b21 = this.m21;
    const b02 = this.m02;
    const b12 = this.m12;
    const b22 = this.m22;

    this.m00 = a00 * b00 + a01 * b10 + a02 * b20;
    this.m10 = a10 * b00 + a11 * b10 + a12 * b20;
    this.m20 = a20 * b00 + a21 * b10 + a22 * b20;

    this.m01 = a00 * b01 + a01 * b11 + a02 * b21;
    this.m11 = a10 * b01 + a11 * b11 + a12 * b21;
    this.m21 = a20 * b01 + a21 * b11 + a22 * b21;

    this.m02 = a00 * b02 + a01 * b12 + a02 * b22;
    this.m12 = a10 * b02 + a11 * b12 + a12 * b22;
    this.m22 = a20 * b02 + a21 * b12 + a22 * b22;
    return this;
  }

  /** Multiplies all elements by scalar `s`. */
  scale(s: number): this {
    this.m00 *= s;
    this.m10 *= s;
    this.m20 *= s;
    this.m01 *= s;
    this.m11 *= s;
    this.m21 *= s;
    this.m02 *= s;
    this.m12 *= s;
    this.m22 *= s;
    return this;
  }

  /** Negates all elements. */
  negate(): this {
    this.m00 = -this.m00;
    this.m10 = -this.m10;
    this.m20 = -this.m20;
    this.m01 = -this.m01;
    this.m11 = -this.m11;
    this.m21 = -this.m21;
    this.m02 = -this.m02;
    this.m12 = -this.m12;
    this.m22 = -this.m22;
    return this;
  }

  //////// Matrix operations

  /** Transposes this matrix in-place. */
  transpose(): this {
    const m10 = this.m10;
    const m20 = this.m20;
    const m21 = this.m21;
    this.m10 = this.m01;
    this.m20 = this.m02;
    this.m01 = m10;
    this.m21 = this.m12;
    this.m02 = m20;
    this.m12 = m21;
    return this;
  }

  /** Returns the determinant of this matrix. */
  determinant(): number {
    return (
      this.m00 * (this.m11 * this.m22 - this.m12 * this.m21) -
      this.m01 * (this.m10 * this.m22 - this.m12 * this.m20) +
      this.m02 * (this.m10 * this.m21 - this.m11 * this.m20)
    );
  }

  /** Returns the trace of this matrix (`m00 + m11 + m22`). */
  trace(): number {
    return this.m00 + this.m11 + this.m22;
  }

  /** Returns the Frobenius norm of this matrix. */
  frobeniusNorm(): number {
    return Math.hypot(
      this.m00,
      this.m10,
      this.m20,
      this.m01,
      this.m11,
      this.m21,
      this.m02,
      this.m12,
      this.m22,
    );
  }

  /** Sets this matrix to its adjugate (classical adjoint). */
  adjoint(): this {
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;

    this.m00 = a11 * a22 - a12 * a21;
    this.m10 = a12 * a20 - a10 * a22;
    this.m20 = a10 * a21 - a11 * a20;

    this.m01 = a02 * a21 - a01 * a22;
    this.m11 = a00 * a22 - a02 * a20;
    this.m21 = a01 * a20 - a00 * a21;

    this.m02 = a01 * a12 - a02 * a11;
    this.m12 = a02 * a10 - a00 * a12;
    this.m22 = a00 * a11 - a01 * a10;
    return this;
  }

  /**
   * Post-multiplies this matrix by the transpose of `m` (`this = this * m^T`).
   * Useful for world-space inertia tensors `R * I_local * R^T`.
   */
  mulTranspose(m: ReadonlyMat3): this {
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;

    const b00 = m.m00;
    const b10 = m.m10;
    const b20 = m.m20;
    const b01 = m.m01;
    const b11 = m.m11;
    const b21 = m.m21;
    const b02 = m.m02;
    const b12 = m.m12;
    const b22 = m.m22;

    this.m00 = a00 * b00 + a01 * b01 + a02 * b02;
    this.m10 = a10 * b00 + a11 * b01 + a12 * b02;
    this.m20 = a20 * b00 + a21 * b01 + a22 * b02;

    this.m01 = a00 * b10 + a01 * b11 + a02 * b12;
    this.m11 = a10 * b10 + a11 * b11 + a12 * b12;
    this.m21 = a20 * b10 + a21 * b11 + a22 * b12;

    this.m02 = a00 * b20 + a01 * b21 + a02 * b22;
    this.m12 = a10 * b20 + a11 * b21 + a12 * b22;
    this.m22 = a20 * b20 + a21 * b21 + a22 * b22;
    return this;
  }

  /**
   * Re-orthonormalizes the columns of this matrix in-place via Gram-Schmidt into a
   * right-handed orthonormal rotation matrix (`det = +1`).
   */
  orthonormalize(): this {
    let x0 = this.m00;
    let y0 = this.m10;
    let z0 = this.m20;
    const l0 = Math.hypot(x0, y0, z0);
    if (l0 > 0) {
      const inv0 = 1 / l0;
      x0 *= inv0;
      y0 *= inv0;
      z0 *= inv0;
    } else {
      x0 = 1;
      y0 = 0;
      z0 = 0;
    }

    const dot01 = this.m01 * x0 + this.m11 * y0 + this.m21 * z0;
    let x1 = this.m01 - dot01 * x0;
    let y1 = this.m11 - dot01 * y0;
    let z1 = this.m21 - dot01 * z0;
    const l1 = Math.hypot(x1, y1, z1);
    if (l1 > 0) {
      const inv1 = 1 / l1;
      x1 *= inv1;
      y1 *= inv1;
      z1 *= inv1;
    } else {
      // Pick arbitrary vector perpendicular to col0
      if (Math.abs(x0) < 0.9) {
        const inv = 1 / Math.hypot(z0, y0);
        x1 = 0;
        y1 = -z0 * inv;
        z1 = y0 * inv;
      } else {
        const inv = 1 / Math.hypot(z0, x0);
        x1 = z0 * inv;
        y1 = 0;
        z1 = -x0 * inv;
      }
    }

    // col2 = col0 × col1 (guaranteed unit, orthogonal, and right-handed)
    this.m00 = x0;
    this.m10 = y0;
    this.m20 = z0;
    this.m01 = x1;
    this.m11 = y1;
    this.m21 = z1;
    this.m02 = y0 * z1 - z0 * y1;
    this.m12 = z0 * x1 - x0 * z1;
    this.m22 = x0 * y1 - y0 * x1;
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
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;

    const b00 = a11 * a22 - a12 * a21;
    const b10 = a12 * a20 - a10 * a22;
    const b20 = a10 * a21 - a11 * a20;

    const det = a00 * b00 + a01 * b10 + a02 * b20;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return false;
    }

    const invDet = 1 / det;
    this.m00 = b00 * invDet;
    this.m10 = b10 * invDet;
    this.m20 = b20 * invDet;

    this.m01 = (a02 * a21 - a01 * a22) * invDet;
    this.m11 = (a00 * a22 - a02 * a20) * invDet;
    this.m21 = (a01 * a20 - a00 * a21) * invDet;

    this.m02 = (a01 * a12 - a02 * a11) * invDet;
    this.m12 = (a02 * a10 - a00 * a12) * invDet;
    this.m22 = (a00 * a11 - a01 * a10) * invDet;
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
   * Solves the linear system `this * x = b` for `x` into `out`, or returns `null` if singular
   * (leaves `out` untouched on failure).
   */
  solve(b: ReadonlyVec3, out = new Vec3()): Vec3 | null {
    return Mat3.solve(this, b, out);
  }

  //////// 2D affine & 3D linear transformations & interpolation

  /** Sets this matrix to a 2D affine translation matrix `(x, y)`. */
  fromTranslation(x: number, y: number): this {
    this.m00 = 1;
    this.m10 = 0;
    this.m20 = 0;
    this.m01 = 0;
    this.m11 = 1;
    this.m21 = 0;
    this.m02 = x;
    this.m12 = y;
    this.m22 = 1;
    return this;
  }

  /** Sets this matrix to a 2D affine translation matrix from vector `v`. */
  fromTranslationVec(v: ReadonlyVec2): this {
    return this.fromTranslation(v.x, v.y);
  }

  /** Sets this matrix to a 2D counter-clockwise rotation matrix by `radians` (equivalent to `fromRotationZ`). */
  fromRotation(radians: number): this {
    return this.fromRotationZ(radians);
  }

  /** Sets this matrix to a 3D right-handed rotation matrix around the X axis by `radians`. */
  fromRotationX(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    this.m00 = 1;
    this.m10 = 0;
    this.m20 = 0;
    this.m01 = 0;
    this.m11 = cos;
    this.m21 = sin;
    this.m02 = 0;
    this.m12 = -sin;
    this.m22 = cos;
    return this;
  }

  /** Sets this matrix to a 3D right-handed rotation matrix around the Y axis by `radians`. */
  fromRotationY(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    this.m00 = cos;
    this.m10 = 0;
    this.m20 = -sin;
    this.m01 = 0;
    this.m11 = 1;
    this.m21 = 0;
    this.m02 = sin;
    this.m12 = 0;
    this.m22 = cos;
    return this;
  }

  /** Sets this matrix to a 3D right-handed rotation matrix around the Z axis by `radians`. */
  fromRotationZ(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    this.m00 = cos;
    this.m10 = sin;
    this.m20 = 0;
    this.m01 = -sin;
    this.m11 = cos;
    this.m21 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = 1;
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

    this.m01 = tx * y - sz;
    this.m11 = ty * y + c;
    this.m21 = ty * z + sx;

    this.m02 = tx * z + sy;
    this.m12 = ty * z - sx;
    this.m22 = tz * z + c;
    return this;
  }

  /** Sets this matrix to a scaling matrix `(x, y, z)` (defaults `z = 1` for 2D affine scaling). */
  fromScaling(x: number, y: number, z = 1): this {
    this.m00 = x;
    this.m10 = 0;
    this.m20 = 0;
    this.m01 = 0;
    this.m11 = y;
    this.m21 = 0;
    this.m02 = 0;
    this.m12 = 0;
    this.m22 = z;
    return this;
  }

  /** Sets this matrix to a 3D scaling matrix from vector `v`. */
  fromScalingVec(v: ReadonlyVec3): this {
    return this.fromScaling(v.x, v.y, v.z);
  }

  /** Sets this matrix to a 2D affine scaling matrix from vector `v` (`m22 = 1`). */
  fromScalingVec2(v: ReadonlyVec2): this {
    return this.fromScaling(v.x, v.y, 1);
  }

  /** Post-multiplies this matrix by a 2D affine translation `v` (`this = this * T(v)`). */
  translate(v: ReadonlyVec2): this {
    const x = v.x;
    const y = v.y;
    this.m02 = this.m00 * x + this.m01 * y + this.m02;
    this.m12 = this.m10 * x + this.m11 * y + this.m12;
    this.m22 = this.m20 * x + this.m21 * y + this.m22;
    return this;
  }

  /** Post-multiplies this matrix by a 2D counter-clockwise rotation of `radians` (equivalent to `rotateZ`). */
  rotate(radians: number): this {
    return this.rotateZ(radians);
  }

  /** Post-multiplies this matrix by a 3D right-handed rotation around the X axis of `radians`. */
  rotateX(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;

    this.m01 = a01 * cos + a02 * sin;
    this.m11 = a11 * cos + a12 * sin;
    this.m21 = a21 * cos + a22 * sin;

    this.m02 = -a01 * sin + a02 * cos;
    this.m12 = -a11 * sin + a12 * cos;
    this.m22 = -a21 * sin + a22 * cos;
    return this;
  }

  /** Post-multiplies this matrix by a 3D right-handed rotation around the Y axis of `radians`. */
  rotateY(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a02 = this.m02;
    const a12 = this.m12;
    const a22 = this.m22;

    this.m00 = a00 * cos - a02 * sin;
    this.m10 = a10 * cos - a12 * sin;
    this.m20 = a20 * cos - a22 * sin;

    this.m02 = a00 * sin + a02 * cos;
    this.m12 = a10 * sin + a12 * cos;
    this.m22 = a20 * sin + a22 * cos;
    return this;
  }

  /** Post-multiplies this matrix by a 3D right-handed rotation around the Z axis of `radians`. */
  rotateZ(radians: number): this {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = this.m00;
    const a10 = this.m10;
    const a20 = this.m20;
    const a01 = this.m01;
    const a11 = this.m11;
    const a21 = this.m21;

    this.m00 = a00 * cos + a01 * sin;
    this.m10 = a10 * cos + a11 * sin;
    this.m20 = a20 * cos + a21 * sin;

    this.m01 = -a00 * sin + a01 * cos;
    this.m11 = -a10 * sin + a11 * cos;
    this.m21 = -a20 * sin + a21 * cos;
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
    this.m01 *= y;
    this.m11 *= y;
    this.m21 *= y;
    this.m02 *= z;
    this.m12 *= z;
    this.m22 *= z;
    return this;
  }

  /** Post-multiplies this matrix by a 2D affine non-uniform scale `v` (`this = this * S(v.x, v.y, 1)`). */
  scaleBy2D(v: ReadonlyVec2): this {
    const x = v.x;
    const y = v.y;
    this.m00 *= x;
    this.m10 *= x;
    this.m20 *= x;
    this.m01 *= y;
    this.m11 *= y;
    this.m21 *= y;
    return this;
  }

  /** Transforms a 3D column vector `v` by this matrix (`out = this * v`). */
  transformVec3(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.x = this.m00 * x + this.m01 * y + this.m02 * z;
    out.y = this.m10 * x + this.m11 * y + this.m12 * z;
    out.z = this.m20 * x + this.m21 * y + this.m22 * z;
    return out;
  }

  /** Transforms a 3D column vector `v` by the transpose of this matrix (`out = this^T * v`). */
  transformVec3Transpose(v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.x = this.m00 * x + this.m10 * y + this.m20 * z;
    out.y = this.m01 * x + this.m11 * y + this.m21 * z;
    out.z = this.m02 * x + this.m12 * y + this.m22 * z;
    return out;
  }

  /** Transforms a 2D affine point `v` (implicit `z = 1`) by this matrix into `out`. */
  transformPoint2D(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const x = v.x;
    const y = v.y;
    out.x = this.m00 * x + this.m01 * y + this.m02;
    out.y = this.m10 * x + this.m11 * y + this.m12;
    return out;
  }

  /** Transforms a 2D direction vector `v` (implicit `z = 0`, ignoring translation) by this matrix into `out`. */
  transformVector2D(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const x = v.x;
    const y = v.y;
    out.x = this.m00 * x + this.m01 * y;
    out.y = this.m10 * x + this.m11 * y;
    return out;
  }

  /** Linearly interpolates this matrix element-wise toward `m` by factor `t`. */
  lerp(m: ReadonlyMat3, t: number): this {
    this.m00 += (m.m00 - this.m00) * t;
    this.m10 += (m.m10 - this.m10) * t;
    this.m20 += (m.m20 - this.m20) * t;
    this.m01 += (m.m01 - this.m01) * t;
    this.m11 += (m.m11 - this.m11) * t;
    this.m21 += (m.m21 - this.m21) * t;
    this.m02 += (m.m02 - this.m02) * t;
    this.m12 += (m.m12 - this.m12) * t;
    this.m22 += (m.m22 - this.m22) * t;
    return this;
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this matrix strictly equals `m`. */
  equals(m: ReadonlyMat3): boolean {
    return (
      this.m00 === m.m00 &&
      this.m10 === m.m10 &&
      this.m20 === m.m20 &&
      this.m01 === m.m01 &&
      this.m11 === m.m11 &&
      this.m21 === m.m21 &&
      this.m02 === m.m02 &&
      this.m12 === m.m12 &&
      this.m22 === m.m22
    );
  }

  /** Returns `true` if all elements are within `epsilon` of `m`. */
  approxEquals(m: ReadonlyMat3, epsilon = Mat3.EPSILON): boolean {
    return (
      Math.abs(this.m00 - m.m00) <= epsilon &&
      Math.abs(this.m10 - m.m10) <= epsilon &&
      Math.abs(this.m20 - m.m20) <= epsilon &&
      Math.abs(this.m01 - m.m01) <= epsilon &&
      Math.abs(this.m11 - m.m11) <= epsilon &&
      Math.abs(this.m21 - m.m21) <= epsilon &&
      Math.abs(this.m02 - m.m02) <= epsilon &&
      Math.abs(this.m12 - m.m12) <= epsilon &&
      Math.abs(this.m22 - m.m22) <= epsilon
    );
  }

  /** Returns `true` if all elements are within `epsilon` of the identity matrix. */
  isIdentity(epsilon = 0): boolean {
    return (
      Math.abs(this.m00 - 1) <= epsilon &&
      Math.abs(this.m10) <= epsilon &&
      Math.abs(this.m20) <= epsilon &&
      Math.abs(this.m01) <= epsilon &&
      Math.abs(this.m11 - 1) <= epsilon &&
      Math.abs(this.m21) <= epsilon &&
      Math.abs(this.m02) <= epsilon &&
      Math.abs(this.m12) <= epsilon &&
      Math.abs(this.m22 - 1) <= epsilon
    );
  }

  /** Returns `true` if all elements are within `epsilon` of `0`. */
  isZero(epsilon = 0): boolean {
    return (
      Math.abs(this.m00) <= epsilon &&
      Math.abs(this.m10) <= epsilon &&
      Math.abs(this.m20) <= epsilon &&
      Math.abs(this.m01) <= epsilon &&
      Math.abs(this.m11) <= epsilon &&
      Math.abs(this.m21) <= epsilon &&
      Math.abs(this.m02) <= epsilon &&
      Math.abs(this.m12) <= epsilon &&
      Math.abs(this.m22) <= epsilon
    );
  }

  /** Returns `true` if all elements are finite numbers. */
  isFinite(): boolean {
    return (
      Number.isFinite(this.m00) &&
      Number.isFinite(this.m10) &&
      Number.isFinite(this.m20) &&
      Number.isFinite(this.m01) &&
      Number.isFinite(this.m11) &&
      Number.isFinite(this.m21) &&
      Number.isFinite(this.m02) &&
      Number.isFinite(this.m12) &&
      Number.isFinite(this.m22)
    );
  }

  toString(): string {
    return `Mat3(${this.m00}, ${this.m10}, ${this.m20}, ${this.m01}, ${this.m11}, ${this.m21}, ${this.m02}, ${this.m12}, ${this.m22})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `m` into `out`. */
  static from(m: ReadonlyMat3, out = new Mat3()): Mat3 {
    return out.set(m.m00, m.m10, m.m20, m.m01, m.m11, m.m21, m.m02, m.m12, m.m22);
  }

  /** Creates a 3x3 matrix from a 2x2 matrix into `out`. */
  static fromMat2(m: ReadonlyMat2, out = new Mat3()): Mat3 {
    return out.fromMat2(m);
  }

  /** Sets `out` from elements in row-major order (`m00, m01, m02, m10, m11, m12, m20, m21, m22`). */
  static fromRowMajor(
    m00: number,
    m01: number,
    m02: number,
    m10: number,
    m11: number,
    m12: number,
    m20: number,
    m21: number,
    m22: number,
    out = new Mat3(),
  ): Mat3 {
    return out.setRowMajor(m00, m01, m02, m10, m11, m12, m20, m21, m22);
  }

  /** Reads `[m00, m10, m20, m01, m11, m21, m02, m12, m22]` from a column-major array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Mat3()): Mat3 {
    return out.fromArray(array, offset);
  }

  /**
   * Writes `[m00, m10, m20, m01, m11, m21, m02, m12, m22]` of `m` in column-major order into an
   * array/TypedArray starting at `offset`, or returns a new 9-element tuple.
   */
  static toArray(
    m: ReadonlyMat3,
  ): [number, number, number, number, number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(m: ReadonlyMat3, out: T, offset?: number): T;
  static toArray(
    m: ReadonlyMat3,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [m.m00, m.m10, m.m20, m.m01, m.m11, m.m21, m.m02, m.m12, m.m22];
    }
    out[offset] = m.m00;
    out[offset + 1] = m.m10;
    out[offset + 2] = m.m20;
    out[offset + 3] = m.m01;
    out[offset + 4] = m.m11;
    out[offset + 5] = m.m21;
    out[offset + 6] = m.m02;
    out[offset + 7] = m.m12;
    out[offset + 8] = m.m22;
    return out;
  }

  /** Creates a matrix from three column vectors into `out`. */
  static fromColumns(
    col0: ReadonlyVec3,
    col1: ReadonlyVec3,
    col2: ReadonlyVec3,
    out = new Mat3(),
  ): Mat3 {
    return out.fromColumns(col0, col1, col2);
  }

  /** Creates a matrix from three row vectors into `out`. */
  static fromRows(
    row0: ReadonlyVec3,
    row1: ReadonlyVec3,
    row2: ReadonlyVec3,
    out = new Mat3(),
  ): Mat3 {
    return out.fromRows(row0, row1, row2);
  }

  /** Creates a 2D affine translation matrix `(x, y)` into `out`. */
  static fromTranslation(x: number, y: number, out = new Mat3()): Mat3 {
    return out.fromTranslation(x, y);
  }

  /** Creates a 2D affine translation matrix from vector `v` into `out`. */
  static fromTranslationVec(v: ReadonlyVec2, out = new Mat3()): Mat3 {
    return out.fromTranslationVec(v);
  }

  /** Creates a 2D counter-clockwise rotation matrix for `radians` into `out`. */
  static fromRotation(radians: number, out = new Mat3()): Mat3 {
    return out.fromRotation(radians);
  }

  /** Creates a 3D right-handed rotation matrix around the X axis for `radians` into `out`. */
  static fromRotationX(radians: number, out = new Mat3()): Mat3 {
    return out.fromRotationX(radians);
  }

  /** Creates a 3D right-handed rotation matrix around the Y axis for `radians` into `out`. */
  static fromRotationY(radians: number, out = new Mat3()): Mat3 {
    return out.fromRotationY(radians);
  }

  /** Creates a 3D right-handed rotation matrix around the Z axis for `radians` into `out`. */
  static fromRotationZ(radians: number, out = new Mat3()): Mat3 {
    return out.fromRotationZ(radians);
  }

  /** Creates a 3D right-handed rotation matrix around `axis` by `radians` into `out`. */
  static fromAxisAngle(axis: ReadonlyVec3, radians: number, out = new Mat3()): Mat3 {
    return out.fromAxisAngle(axis, radians);
  }

  /** Creates a scaling matrix `(x, y, z)` into `out` (defaults `z = 1` for 2D affine scaling). */
  static fromScaling(x: number, y: number, z = 1, out = new Mat3()): Mat3 {
    return out.fromScaling(x, y, z);
  }

  /** Creates a 3D scaling matrix from vector `v` into `out`. */
  static fromScalingVec(v: ReadonlyVec3, out = new Mat3()): Mat3 {
    return out.fromScalingVec(v);
  }

  /** Creates a 2D affine scaling matrix from vector `v` into `out`. */
  static fromScalingVec2(v: ReadonlyVec2, out = new Mat3()): Mat3 {
    return out.fromScalingVec2(v);
  }

  // Static Non-Destructive Operations (Zero-Alloc with `out`)

  static add(a: ReadonlyMat3, b: ReadonlyMat3, out = new Mat3()): Mat3 {
    out.m00 = a.m00 + b.m00;
    out.m10 = a.m10 + b.m10;
    out.m20 = a.m20 + b.m20;
    out.m01 = a.m01 + b.m01;
    out.m11 = a.m11 + b.m11;
    out.m21 = a.m21 + b.m21;
    out.m02 = a.m02 + b.m02;
    out.m12 = a.m12 + b.m12;
    out.m22 = a.m22 + b.m22;
    return out;
  }

  static addScaled(a: ReadonlyMat3, b: ReadonlyMat3, scale: number, out = new Mat3()): Mat3 {
    out.m00 = a.m00 + b.m00 * scale;
    out.m10 = a.m10 + b.m10 * scale;
    out.m20 = a.m20 + b.m20 * scale;
    out.m01 = a.m01 + b.m01 * scale;
    out.m11 = a.m11 + b.m11 * scale;
    out.m21 = a.m21 + b.m21 * scale;
    out.m02 = a.m02 + b.m02 * scale;
    out.m12 = a.m12 + b.m12 * scale;
    out.m22 = a.m22 + b.m22 * scale;
    return out;
  }

  static sub(a: ReadonlyMat3, b: ReadonlyMat3, out = new Mat3()): Mat3 {
    out.m00 = a.m00 - b.m00;
    out.m10 = a.m10 - b.m10;
    out.m20 = a.m20 - b.m20;
    out.m01 = a.m01 - b.m01;
    out.m11 = a.m11 - b.m11;
    out.m21 = a.m21 - b.m21;
    out.m02 = a.m02 - b.m02;
    out.m12 = a.m12 - b.m12;
    out.m22 = a.m22 - b.m22;
    return out;
  }

  static mul(a: ReadonlyMat3, b: ReadonlyMat3, out = new Mat3()): Mat3 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;

    const b00 = b.m00;
    const b10 = b.m10;
    const b20 = b.m20;
    const b01 = b.m01;
    const b11 = b.m11;
    const b21 = b.m21;
    const b02 = b.m02;
    const b12 = b.m12;
    const b22 = b.m22;

    out.m00 = a00 * b00 + a01 * b10 + a02 * b20;
    out.m10 = a10 * b00 + a11 * b10 + a12 * b20;
    out.m20 = a20 * b00 + a21 * b10 + a22 * b20;

    out.m01 = a00 * b01 + a01 * b11 + a02 * b21;
    out.m11 = a10 * b01 + a11 * b11 + a12 * b21;
    out.m21 = a20 * b01 + a21 * b11 + a22 * b21;

    out.m02 = a00 * b02 + a01 * b12 + a02 * b22;
    out.m12 = a10 * b02 + a11 * b12 + a12 * b22;
    out.m22 = a20 * b02 + a21 * b12 + a22 * b22;
    return out;
  }

  static scale(a: ReadonlyMat3, s: number, out = new Mat3()): Mat3 {
    out.m00 = a.m00 * s;
    out.m10 = a.m10 * s;
    out.m20 = a.m20 * s;
    out.m01 = a.m01 * s;
    out.m11 = a.m11 * s;
    out.m21 = a.m21 * s;
    out.m02 = a.m02 * s;
    out.m12 = a.m12 * s;
    out.m22 = a.m22 * s;
    return out;
  }

  static negate(a: ReadonlyMat3, out = new Mat3()): Mat3 {
    out.m00 = -a.m00;
    out.m10 = -a.m10;
    out.m20 = -a.m20;
    out.m01 = -a.m01;
    out.m11 = -a.m11;
    out.m21 = -a.m21;
    out.m02 = -a.m02;
    out.m12 = -a.m12;
    out.m22 = -a.m22;
    return out;
  }

  static transpose(a: ReadonlyMat3, out = new Mat3()): Mat3 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;

    out.m00 = a00;
    out.m10 = a01;
    out.m20 = a02;
    out.m01 = a10;
    out.m11 = a11;
    out.m21 = a12;
    out.m02 = a20;
    out.m12 = a21;
    out.m22 = a22;
    return out;
  }

  static adjoint(a: ReadonlyMat3, out = new Mat3()): Mat3 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;

    out.m00 = a11 * a22 - a12 * a21;
    out.m10 = a12 * a20 - a10 * a22;
    out.m20 = a10 * a21 - a11 * a20;

    out.m01 = a02 * a21 - a01 * a22;
    out.m11 = a00 * a22 - a02 * a20;
    out.m21 = a01 * a20 - a00 * a21;

    out.m02 = a01 * a12 - a02 * a11;
    out.m12 = a02 * a10 - a00 * a12;
    out.m22 = a00 * a11 - a01 * a10;
    return out;
  }

  static invert(a: ReadonlyMat3, out = new Mat3()): Mat3 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;

    const b00 = a11 * a22 - a12 * a21;
    const b10 = a12 * a20 - a10 * a22;
    const b20 = a10 * a21 - a11 * a20;

    const det = a00 * b00 + a01 * b10 + a02 * b20;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return out.zero();
    }

    const invDet = 1 / det;
    out.m00 = b00 * invDet;
    out.m10 = b10 * invDet;
    out.m20 = b20 * invDet;

    out.m01 = (a02 * a21 - a01 * a22) * invDet;
    out.m11 = (a00 * a22 - a02 * a20) * invDet;
    out.m21 = (a01 * a20 - a00 * a21) * invDet;

    out.m02 = (a01 * a12 - a02 * a11) * invDet;
    out.m12 = (a02 * a10 - a00 * a12) * invDet;
    out.m22 = (a00 * a11 - a01 * a10) * invDet;
    return out;
  }

  static translate(a: ReadonlyMat3, v: ReadonlyVec2, out = new Mat3()): Mat3 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const x = v.x;
    const y = v.y;

    out.m00 = a00;
    out.m10 = a10;
    out.m20 = a20;
    out.m01 = a01;
    out.m11 = a11;
    out.m21 = a21;
    out.m02 = a00 * x + a01 * y + a.m02;
    out.m12 = a10 * x + a11 * y + a.m12;
    out.m22 = a20 * x + a21 * y + a.m22;
    return out;
  }

  static rotate(a: ReadonlyMat3, radians: number, out = new Mat3()): Mat3 {
    return Mat3.rotateZ(a, radians, out);
  }

  static rotateX(a: ReadonlyMat3, radians: number, out = new Mat3()): Mat3 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;

    out.m00 = a.m00;
    out.m10 = a.m10;
    out.m20 = a.m20;

    out.m01 = a01 * cos + a02 * sin;
    out.m11 = a11 * cos + a12 * sin;
    out.m21 = a21 * cos + a22 * sin;

    out.m02 = -a01 * sin + a02 * cos;
    out.m12 = -a11 * sin + a12 * cos;
    out.m22 = -a21 * sin + a22 * cos;
    return out;
  }

  static rotateY(a: ReadonlyMat3, radians: number, out = new Mat3()): Mat3 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;

    out.m00 = a00 * cos - a02 * sin;
    out.m10 = a10 * cos - a12 * sin;
    out.m20 = a20 * cos - a22 * sin;

    out.m01 = a.m01;
    out.m11 = a.m11;
    out.m21 = a.m21;

    out.m02 = a00 * sin + a02 * cos;
    out.m12 = a10 * sin + a12 * cos;
    out.m22 = a20 * sin + a22 * cos;
    return out;
  }

  static rotateZ(a: ReadonlyMat3, radians: number, out = new Mat3()): Mat3 {
    const cos = Math.cos(radians);
    const sin = Math.sin(radians);
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;

    out.m00 = a00 * cos + a01 * sin;
    out.m10 = a10 * cos + a11 * sin;
    out.m20 = a20 * cos + a21 * sin;

    out.m01 = -a00 * sin + a01 * cos;
    out.m11 = -a10 * sin + a11 * cos;
    out.m21 = -a20 * sin + a21 * cos;

    out.m02 = a.m02;
    out.m12 = a.m12;
    out.m22 = a.m22;
    return out;
  }

  static scaleBy(a: ReadonlyMat3, v: ReadonlyVec3, out = new Mat3()): Mat3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.m00 = a.m00 * x;
    out.m10 = a.m10 * x;
    out.m20 = a.m20 * x;
    out.m01 = a.m01 * y;
    out.m11 = a.m11 * y;
    out.m21 = a.m21 * y;
    out.m02 = a.m02 * z;
    out.m12 = a.m12 * z;
    out.m22 = a.m22 * z;
    return out;
  }

  static scaleBy2D(a: ReadonlyMat3, v: ReadonlyVec2, out = new Mat3()): Mat3 {
    const x = v.x;
    const y = v.y;
    out.m00 = a.m00 * x;
    out.m10 = a.m10 * x;
    out.m20 = a.m20 * x;
    out.m01 = a.m01 * y;
    out.m11 = a.m11 * y;
    out.m21 = a.m21 * y;
    out.m02 = a.m02;
    out.m12 = a.m12;
    out.m22 = a.m22;
    return out;
  }

  static lerp(a: ReadonlyMat3, b: ReadonlyMat3, t: number, out = new Mat3()): Mat3 {
    out.m00 = a.m00 + (b.m00 - a.m00) * t;
    out.m10 = a.m10 + (b.m10 - a.m10) * t;
    out.m20 = a.m20 + (b.m20 - a.m20) * t;
    out.m01 = a.m01 + (b.m01 - a.m01) * t;
    out.m11 = a.m11 + (b.m11 - a.m11) * t;
    out.m21 = a.m21 + (b.m21 - a.m21) * t;
    out.m02 = a.m02 + (b.m02 - a.m02) * t;
    out.m12 = a.m12 + (b.m12 - a.m12) * t;
    out.m22 = a.m22 + (b.m22 - a.m22) * t;
    return out;
  }

  static transformVec3(m: ReadonlyMat3, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.x = m.m00 * x + m.m01 * y + m.m02 * z;
    out.y = m.m10 * x + m.m11 * y + m.m12 * z;
    out.z = m.m20 * x + m.m21 * y + m.m22 * z;
    return out;
  }

  static transformPoint2D(m: ReadonlyMat3, v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const x = v.x;
    const y = v.y;
    out.x = m.m00 * x + m.m01 * y + m.m02;
    out.y = m.m10 * x + m.m11 * y + m.m12;
    return out;
  }

  static transformVector2D(m: ReadonlyMat3, v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const x = v.x;
    const y = v.y;
    out.x = m.m00 * x + m.m01 * y;
    out.y = m.m10 * x + m.m11 * y;
    return out;
  }

  static fromMat4(m: ReadonlyMat4, out = new Mat3()): Mat3 {
    return out.fromMat4(m);
  }

  static normalFromMat4(m: ReadonlyMat4, out = new Mat3()): Mat3 {
    return out.normalFromMat4(m);
  }

  static fromQuat(q: ReadonlyQuat, out = new Mat3()): Mat3 {
    return out.fromQuat(q);
  }

  static fromSkewSymmetric(v: ReadonlyVec3, out = new Mat3()): Mat3 {
    return out.fromSkewSymmetric(v);
  }

  static outerProduct(a: ReadonlyVec3, b: ReadonlyVec3, out = new Mat3()): Mat3 {
    return out.outerProduct(a, b);
  }

  static fromPaddedArray(array: ArrayLike<number>, offset = 0, out = new Mat3()): Mat3 {
    return out.fromPaddedArray(array, offset);
  }

  static mulTranspose(a: ReadonlyMat3, b: ReadonlyMat3, out = new Mat3()): Mat3 {
    const a00 = a.m00;
    const a10 = a.m10;
    const a20 = a.m20;
    const a01 = a.m01;
    const a11 = a.m11;
    const a21 = a.m21;
    const a02 = a.m02;
    const a12 = a.m12;
    const a22 = a.m22;

    const b00 = b.m00;
    const b10 = b.m10;
    const b20 = b.m20;
    const b01 = b.m01;
    const b11 = b.m11;
    const b21 = b.m21;
    const b02 = b.m02;
    const b12 = b.m12;
    const b22 = b.m22;

    out.m00 = a00 * b00 + a01 * b01 + a02 * b02;
    out.m10 = a10 * b00 + a11 * b01 + a12 * b02;
    out.m20 = a20 * b00 + a21 * b01 + a22 * b02;

    out.m01 = a00 * b10 + a01 * b11 + a02 * b12;
    out.m11 = a10 * b10 + a11 * b11 + a12 * b12;
    out.m21 = a20 * b10 + a21 * b11 + a22 * b12;

    out.m02 = a00 * b20 + a01 * b21 + a02 * b22;
    out.m12 = a10 * b20 + a11 * b21 + a12 * b22;
    out.m22 = a20 * b20 + a21 * b21 + a22 * b22;
    return out;
  }

  static orthonormalize(m: ReadonlyMat3, out = new Mat3()): Mat3 {
    return out.copy(m).orthonormalize();
  }

  static transformVec3Transpose(m: ReadonlyMat3, v: ReadonlyVec3, out = new Vec3()): Vec3 {
    const x = v.x;
    const y = v.y;
    const z = v.z;
    out.x = m.m00 * x + m.m10 * y + m.m20 * z;
    out.y = m.m01 * x + m.m11 * y + m.m21 * z;
    out.z = m.m02 * x + m.m12 * y + m.m22 * z;
    return out;
  }

  static solve(m: ReadonlyMat3, b: ReadonlyVec3, out = new Vec3()): Vec3 | null {
    const a00 = m.m00;
    const a10 = m.m10;
    const a20 = m.m20;
    const a01 = m.m01;
    const a11 = m.m11;
    const a21 = m.m21;
    const a02 = m.m02;
    const a12 = m.m12;
    const a22 = m.m22;

    const c00 = a11 * a22 - a12 * a21;
    const c10 = a12 * a20 - a10 * a22;
    const c20 = a10 * a21 - a11 * a20;

    const det = a00 * c00 + a01 * c10 + a02 * c20;
    if (!(Math.abs(det) > 1e-30) || !Number.isFinite(det)) {
      return null;
    }

    const bx = b.x;
    const by = b.y;
    const bz = b.z;
    const invDet = 1 / det;
    const x = (c00 * bx + (a02 * a21 - a01 * a22) * by + (a01 * a12 - a02 * a11) * bz) * invDet;
    const y = (c10 * bx + (a00 * a22 - a02 * a20) * by + (a02 * a10 - a00 * a12) * bz) * invDet;
    const z = (c20 * bx + (a01 * a20 - a00 * a21) * by + (a00 * a11 - a01 * a10) * bz) * invDet;
    out.x = x;
    out.y = y;
    out.z = z;
    return out;
  }

  //////// Static scalar operations

  static determinant(m: ReadonlyMat3): number {
    return (
      m.m00 * (m.m11 * m.m22 - m.m12 * m.m21) -
      m.m01 * (m.m10 * m.m22 - m.m12 * m.m20) +
      m.m02 * (m.m10 * m.m21 - m.m11 * m.m20)
    );
  }

  static trace(m: ReadonlyMat3): number {
    return m.m00 + m.m11 + m.m22;
  }

  static frobeniusNorm(m: ReadonlyMat3): number {
    return Math.hypot(m.m00, m.m10, m.m20, m.m01, m.m11, m.m21, m.m02, m.m12, m.m22);
  }

  static equals(a: ReadonlyMat3, b: ReadonlyMat3): boolean {
    return (
      a.m00 === b.m00 &&
      a.m10 === b.m10 &&
      a.m20 === b.m20 &&
      a.m01 === b.m01 &&
      a.m11 === b.m11 &&
      a.m21 === b.m21 &&
      a.m02 === b.m02 &&
      a.m12 === b.m12 &&
      a.m22 === b.m22
    );
  }

  static approxEquals(a: ReadonlyMat3, b: ReadonlyMat3, epsilon = Mat3.EPSILON): boolean {
    return (
      Math.abs(a.m00 - b.m00) <= epsilon &&
      Math.abs(a.m10 - b.m10) <= epsilon &&
      Math.abs(a.m20 - b.m20) <= epsilon &&
      Math.abs(a.m01 - b.m01) <= epsilon &&
      Math.abs(a.m11 - b.m11) <= epsilon &&
      Math.abs(a.m21 - b.m21) <= epsilon &&
      Math.abs(a.m02 - b.m02) <= epsilon &&
      Math.abs(a.m12 - b.m12) <= epsilon &&
      Math.abs(a.m22 - b.m22) <= epsilon
    );
  }
}
