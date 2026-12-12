import { Vec2 } from "../linear/Vec2.js";
import type { ReadonlyVec2, Vec2Like } from "../linear/Vec2.js";
import type { ReadonlyMat3 } from "../linear/Mat3.js";
import { Mat3 } from "../linear/Mat3.js";
import { Mat4 } from "../linear/Mat4.js";
import type { MutableArrayLike } from "../core/types.js";
import { EPSILON, lerpAngle } from "../core/scalar.js";

/** A mutable 2D TRS transform-like object with `position`, `rotation` (radians), and `scale`. */
export interface Transform2DLike {
  position: Vec2Like;
  rotation: number;
  scale: Vec2Like;
}

/** A read-only 2D TRS transform-like object with `position`, `rotation` (radians), and `scale`. */
export interface ReadonlyTransform2D {
  readonly position: ReadonlyVec2;
  readonly rotation: number;
  readonly scale: ReadonlyVec2;
}

/**
 * 2D TRS (Translation, Rotation, Scale) transform (Y-up, counter-clockwise rotation in radians).
 *
 * Represents the affine transformation `M = T(position) * R(rotation) * S(scale)`.
 */
export class Transform2D implements Transform2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 5;

  /** Frozen identity transform (`position = (0, 0)`, `rotation = 0`, `scale = (1, 1)`). */
  static readonly IDENTITY: ReadonlyTransform2D = /* @__PURE__ */ (() => {
    const t = new Transform2D();
    Object.freeze(t.position);
    Object.freeze(t.scale);
    return Object.freeze(t);
  })();

  //////// Properties

  readonly position: Vec2;
  rotation: number;
  readonly scale: Vec2;

  //////// Constructor

  /**
   * Creates a new 2D transform.
   * Defaults to the identity transform (`position = (0, 0)`, `rotation = 0`, `scale = (1, 1)`).
   */
  constructor(position?: ReadonlyVec2, rotation = 0, scale?: ReadonlyVec2) {
    this.position = position ? new Vec2(position.x, position.y) : new Vec2(0, 0);
    this.rotation = rotation;
    this.scale = scale ? new Vec2(scale.x, scale.y) : new Vec2(1, 1);
  }

  //////// Public methods

  /** Sets `position`, `rotation`, and `scale`. */
  set(position: ReadonlyVec2, rotation: number, scale: ReadonlyVec2): this {
    this.position.set(position.x, position.y);
    this.rotation = rotation;
    this.scale.set(scale.x, scale.y);
    return this;
  }

  /** Sets the position components. */
  setPosition(x: number, y: number): this {
    this.position.set(x, y);
    return this;
  }

  /** Copies position from `v`. */
  setPositionVec(v: ReadonlyVec2): this {
    this.position.copy(v);
    return this;
  }

  /** Sets the counter-clockwise rotation in radians. */
  setRotation(radians: number): this {
    this.rotation = radians;
    return this;
  }

  /** Sets the scale components. */
  setScale(x: number, y: number): this {
    this.scale.set(x, y);
    return this;
  }

  /** Sets uniform scale `(s, s)`. */
  setScaleScalar(s: number): this {
    this.scale.set(s, s);
    return this;
  }

  /** Copies scale from `v`. */
  setScaleVec(v: ReadonlyVec2): this {
    this.scale.copy(v);
    return this;
  }

  /** Resets this transform to the identity transform. */
  identity(): this {
    this.position.set(0, 0);
    this.rotation = 0;
    this.scale.set(1, 1);
    return this;
  }

  /** Copies `position`, `rotation`, and `scale` from `t`. */
  copy(t: ReadonlyTransform2D): this {
    this.position.set(t.position.x, t.position.y);
    this.rotation = t.rotation;
    this.scale.set(t.scale.x, t.scale.y);
    return this;
  }

  /** Returns a new `Transform2D` with the same values. */
  clone(): Transform2D {
    return new Transform2D(this.position, this.rotation, this.scale);
  }

  /** Reads `[px, py, rotation, sx, sy]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.position.set(array[offset], array[offset + 1]);
    this.rotation = array[offset + 2];
    this.scale.set(array[offset + 3], array[offset + 4]);
    return this;
  }

  /** Writes `[px, py, rotation, sx, sy]` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  toArray(): [number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.position.x, this.position.y, this.rotation, this.scale.x, this.scale.y];
    }
    out[offset] = this.position.x;
    out[offset + 1] = this.position.y;
    out[offset + 2] = this.rotation;
    out[offset + 3] = this.scale.x;
    out[offset + 4] = this.scale.y;
    return out;
  }

  /** Reads `(position, rotation, scale)` from separate Structure-of-Arrays (SoA) buffers at `index`. */
  fromSoA(
    pxs: ArrayLike<number>,
    pys: ArrayLike<number>,
    rotations: ArrayLike<number>,
    sxs: ArrayLike<number>,
    sys: ArrayLike<number>,
    index: number,
  ): this {
    this.position.set(pxs[index], pys[index]);
    this.rotation = rotations[index];
    this.scale.set(sxs[index], sys[index]);
    return this;
  }

  /** Writes `(position, rotation, scale)` into separate Structure-of-Arrays (SoA) buffers at `index`. */
  toSoA(
    pxs: MutableArrayLike<number>,
    pys: MutableArrayLike<number>,
    rotations: MutableArrayLike<number>,
    sxs: MutableArrayLike<number>,
    sys: MutableArrayLike<number>,
    index: number,
  ): this {
    pxs[index] = this.position.x;
    pys[index] = this.position.y;
    rotations[index] = this.rotation;
    sxs[index] = this.scale.x;
    sys[index] = this.scale.y;
    return this;
  }

  //////// Transform operations (in-place)

  /** Translates `position` by `v` in world space (`position += v`). */
  translate(v: ReadonlyVec2): this {
    this.position.x += v.x;
    this.position.y += v.y;
    return this;
  }

  /** Translates `position` by `v` rotated by this transform's `rotation` (ignoring `scale`). */
  translateLocal(v: ReadonlyVec2): this {
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    const vx = v.x;
    const vy = v.y;
    this.position.x += vx * c - vy * s;
    this.position.y += vx * s + vy * c;
    return this;
  }

  /** Adds `radians` to `rotation` (counter-clockwise). */
  rotate(radians: number): this {
    this.rotation += radians;
    return this;
  }

  /** Multiplies `scale` component-wise by `v`. */
  scaleBy(v: ReadonlyVec2): this {
    this.scale.x *= v.x;
    this.scale.y *= v.y;
    return this;
  }

  /** Multiplies `scale` uniformly by `s`. */
  scaleByScalar(s: number): this {
    this.scale.x *= s;
    this.scale.y *= s;
    return this;
  }

  /**
   * Rotates this transform so its local `+X` (`right`) axis points toward `target`.
   * Leaves `rotation` unchanged if `target` coincides with `position`.
   */
  lookAt(target: ReadonlyVec2): this {
    const dx = target.x - this.position.x;
    const dy = target.y - this.position.y;
    if (dx === 0 && dy === 0) {
      return this;
    }
    this.rotation = Math.atan2(dy, dx);
    return this;
  }

  /**
   * Post-multiplies this transform by `child` (`this = this * child`, parent * child).
   *
   * Note: Standard TRS composition assumes uniform parent scale when the child is rotated,
   * as TRS transforms cannot represent shear.
   */
  mul(child: ReadonlyTransform2D): this {
    const px = this.position.x;
    const py = this.position.y;
    const pr = this.rotation;
    const psx = this.scale.x;
    const psy = this.scale.y;

    const cx = child.position.x * psx;
    const cy = child.position.y * psy;
    const cr = child.rotation;
    const csx = child.scale.x;
    const csy = child.scale.y;

    const c = Math.cos(pr);
    const s = Math.sin(pr);

    this.position.x = px + cx * c - cy * s;
    this.position.y = py + cx * s + cy * c;
    this.rotation = pr + cr;
    this.scale.x = psx * csx;
    this.scale.y = psy * csy;
    return this;
  }

  /**
   * Pre-multiplies this transform by `parent` (`this = parent * this`).
   *
   * Note: Standard TRS composition assumes uniform parent scale when the child is rotated,
   * as TRS transforms cannot represent shear.
   */
  premul(parent: ReadonlyTransform2D): this {
    const px = parent.position.x;
    const py = parent.position.y;
    const pr = parent.rotation;
    const psx = parent.scale.x;
    const psy = parent.scale.y;

    const cx = this.position.x * psx;
    const cy = this.position.y * psy;
    const cr = this.rotation;
    const csx = this.scale.x;
    const csy = this.scale.y;

    const c = Math.cos(pr);
    const s = Math.sin(pr);

    this.position.x = px + cx * c - cy * s;
    this.position.y = py + cx * s + cy * c;
    this.rotation = pr + cr;
    this.scale.x = psx * csx;
    this.scale.y = psy * csy;
    return this;
  }

  /**
   * Inverts this TRS transform in-place.
   *
   * Safe for zero scale components (inverted to `0`). Exact for uniform scale;
   * for non-uniform scale with rotation, use `inverseTransformPoint`/`inverseTransformVector`
   * or invert via `toMat3()`.
   */
  invert(): this {
    const invSx = this.scale.x !== 0 ? 1 / this.scale.x : 0;
    const invSy = this.scale.y !== 0 ? 1 / this.scale.y : 0;
    const invRot = -this.rotation;

    const c = Math.cos(invRot);
    const s = Math.sin(invRot);
    const px = this.position.x;
    const py = this.position.y;

    const rx = px * c - py * s;
    const ry = px * s + py * c;

    this.position.x = -rx * invSx;
    this.position.y = -ry * invSy;
    this.rotation = invRot;
    this.scale.x = invSx;
    this.scale.y = invSy;
    return this;
  }

  /**
   * Linearly interpolates this transform toward `t` by factor `alpha`.
   * Uses shortest-arc angular interpolation for `rotation`.
   */
  lerp(t: ReadonlyTransform2D, alpha: number): this {
    this.position.x += (t.position.x - this.position.x) * alpha;
    this.position.y += (t.position.y - this.position.y) * alpha;
    this.rotation = lerpAngle(this.rotation, t.rotation, alpha);
    this.scale.x += (t.scale.x - this.scale.x) * alpha;
    this.scale.y += (t.scale.y - this.scale.y) * alpha;
    return this;
  }

  //////// Matrix conversions

  /**
   * Decomposes a 2D affine `Mat3` into `position`, `rotation`, and `scale`.
   *
   * Ignores shear. Reflections (`det < 0`) are encoded as a negative `scale.y`.
   */
  fromMat3(m: ReadonlyMat3): this {
    this.position.set(m.m02, m.m12);

    const sx = Math.hypot(m.m00, m.m10);
    let sy = Math.hypot(m.m01, m.m11);

    const det = m.m00 * m.m11 - m.m01 * m.m10;
    if (det < 0) {
      sy = -sy;
    }

    this.scale.set(sx, sy);

    if (sx > 0) {
      this.rotation = Math.atan2(m.m10, m.m00);
    } else if (sy !== 0) {
      const signY = sy < 0 ? -1 : 1;
      this.rotation = Math.atan2(-m.m01 * signY, m.m11 * signY);
    } else {
      this.rotation = 0;
    }

    return this;
  }

  /** Converts this transform to a 2D affine 3x3 column-major matrix (`T * R * S`) into `out`. */
  toMat3(out = new Mat3()): Mat3 {
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    const sx = this.scale.x;
    const sy = this.scale.y;

    return out.set(c * sx, s * sx, 0, -s * sy, c * sy, 0, this.position.x, this.position.y, 1);
  }

  /** Converts this transform to a 4x4 column-major matrix (`z` translation optional, `sz = 1`) into `out`. */
  toMat4(z = 0, out = new Mat4()): Mat4 {
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    const sx = this.scale.x;
    const sy = this.scale.y;

    return out.set(
      c * sx,
      s * sx,
      0,
      0,
      -s * sy,
      c * sy,
      0,
      0,
      0,
      0,
      1,
      0,
      this.position.x,
      this.position.y,
      z,
      1,
    );
  }

  //////// Point, vector & direction transforms

  /** Transforms a 2D point `v` from local space to world space (`R * (S * v) + position`). */
  transformPoint(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    const sx = v.x * this.scale.x;
    const sy = v.y * this.scale.y;
    out.x = sx * c - sy * s + this.position.x;
    out.y = sx * s + sy * c + this.position.y;
    return out;
  }

  /** Transforms a 2D vector `v` by scale and rotation, ignoring translation (`R * (S * v)`). */
  transformVector(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    const sx = v.x * this.scale.x;
    const sy = v.y * this.scale.y;
    out.x = sx * c - sy * s;
    out.y = sx * s + sy * c;
    return out;
  }

  /** Transforms a 2D direction `v` by rotation only, ignoring scale and translation (`R * v`). */
  transformDirection(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    const vx = v.x;
    const vy = v.y;
    out.x = vx * c - vy * s;
    out.y = vx * s + vy * c;
    return out;
  }

  /**
   * Transforms a 2D point `v` from world space to local space (`S^-1 * R^-1 * (v - position)`).
   * Exact even for non-uniform scale. Safe for zero scale components (mapped to `0`).
   */
  inverseTransformPoint(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const dx = v.x - this.position.x;
    const dy = v.y - this.position.y;
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    const rx = dx * c + dy * s;
    const ry = -dx * s + dy * c;
    out.x = this.scale.x !== 0 ? rx / this.scale.x : 0;
    out.y = this.scale.y !== 0 ? ry / this.scale.y : 0;
    return out;
  }

  /**
   * Transforms a 2D vector `v` by the inverse of scale and rotation (`S^-1 * R^-1 * v`).
   * Exact even for non-uniform scale. Safe for zero scale components (mapped to `0`).
   */
  inverseTransformVector(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const vx = v.x;
    const vy = v.y;
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    const rx = vx * c + vy * s;
    const ry = -vx * s + vy * c;
    out.x = this.scale.x !== 0 ? rx / this.scale.x : 0;
    out.y = this.scale.y !== 0 ? ry / this.scale.y : 0;
    return out;
  }

  /** Transforms a 2D direction `v` by the inverse rotation (`R^-1 * v`). */
  inverseTransformDirection(v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const vx = v.x;
    const vy = v.y;
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    out.x = vx * c + vy * s;
    out.y = -vx * s + vy * c;
    return out;
  }

  //////// Local basis vectors

  /** Returns the unit local `+X` (right) axis `(cos(rotation), sin(rotation))` into `out`. */
  right(out = new Vec2()): Vec2 {
    return out.set(Math.cos(this.rotation), Math.sin(this.rotation));
  }

  /** Returns the unit local `-X` (left) axis `(-cos(rotation), -sin(rotation))` into `out`. */
  left(out = new Vec2()): Vec2 {
    return out.set(-Math.cos(this.rotation), -Math.sin(this.rotation));
  }

  /** Returns the unit local `+Y` (up, Y-up) axis `(-sin(rotation), cos(rotation))` into `out`. */
  up(out = new Vec2()): Vec2 {
    return out.set(-Math.sin(this.rotation), Math.cos(this.rotation));
  }

  /** Returns the unit local `-Y` (down, Y-up) axis `(sin(rotation), -cos(rotation))` into `out`. */
  down(out = new Vec2()): Vec2 {
    return out.set(Math.sin(this.rotation), -Math.cos(this.rotation));
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this transform strictly equals `t`. */
  equals(t: ReadonlyTransform2D): boolean {
    return (
      this.position.x === t.position.x &&
      this.position.y === t.position.y &&
      this.rotation === t.rotation &&
      this.scale.x === t.scale.x &&
      this.scale.y === t.scale.y
    );
  }

  /** Returns `true` if all components are within `epsilon` of `t`. */
  approxEquals(t: ReadonlyTransform2D, epsilon = Transform2D.EPSILON): boolean {
    return (
      Math.abs(this.position.x - t.position.x) <= epsilon &&
      Math.abs(this.position.y - t.position.y) <= epsilon &&
      Math.abs(this.rotation - t.rotation) <= epsilon &&
      Math.abs(this.scale.x - t.scale.x) <= epsilon &&
      Math.abs(this.scale.y - t.scale.y) <= epsilon
    );
  }

  /** Returns `true` if this transform is within `epsilon` of the identity transform. */
  isIdentity(epsilon = 0): boolean {
    return (
      Math.abs(this.position.x) <= epsilon &&
      Math.abs(this.position.y) <= epsilon &&
      Math.abs(this.rotation) <= epsilon &&
      Math.abs(this.scale.x - 1) <= epsilon &&
      Math.abs(this.scale.y - 1) <= epsilon
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return this.position.isFinite() && Number.isFinite(this.rotation) && this.scale.isFinite();
  }

  toString(): string {
    return `Transform2D(position=(${this.position.x}, ${this.position.y}), rotation=${this.rotation}, scale=(${this.scale.x}, ${this.scale.y}))`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `t` into `out`. */
  static from(t: ReadonlyTransform2D, out = new Transform2D()): Transform2D {
    return out.copy(t);
  }

  /** Creates a translation-only transform `(x, y)` into `out`. */
  static fromPosition(x: number, y: number, out = new Transform2D()): Transform2D {
    return out.identity().setPosition(x, y);
  }

  /** Creates a translation-only transform from vector `v` into `out`. */
  static fromPositionVec(v: ReadonlyVec2, out = new Transform2D()): Transform2D {
    return out.identity().setPositionVec(v);
  }

  /** Creates a rotation-only transform for `radians` into `out`. */
  static fromRotation(radians: number, out = new Transform2D()): Transform2D {
    return out.identity().setRotation(radians);
  }

  /** Creates a scale-only transform `(x, y)` into `out`. */
  static fromScale(x: number, y: number, out = new Transform2D()): Transform2D {
    return out.identity().setScale(x, y);
  }

  /** Creates a scale-only transform from vector `v` into `out`. */
  static fromScaleVec(v: ReadonlyVec2, out = new Transform2D()): Transform2D {
    return out.identity().setScaleVec(v);
  }

  /** Decomposes a 2D affine `Mat3` into `out`. */
  static fromMat3(m: ReadonlyMat3, out = new Transform2D()): Transform2D {
    return out.fromMat3(m);
  }

  /** Reads `[px, py, rotation, sx, sy]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Transform2D()): Transform2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[px, py, rotation, sx, sy]` of `t` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  static toArray(t: ReadonlyTransform2D): [number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    t: ReadonlyTransform2D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    t: ReadonlyTransform2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [t.position.x, t.position.y, t.rotation, t.scale.x, t.scale.y];
    }
    out[offset] = t.position.x;
    out[offset + 1] = t.position.y;
    out[offset + 2] = t.rotation;
    out[offset + 3] = t.scale.x;
    out[offset + 4] = t.scale.y;
    return out;
  }

  /** Reads `(position, rotation, scale)` from SoA buffers at `index` into `out`. */
  static fromSoA(
    pxs: ArrayLike<number>,
    pys: ArrayLike<number>,
    rotations: ArrayLike<number>,
    sxs: ArrayLike<number>,
    sys: ArrayLike<number>,
    index: number,
    out = new Transform2D(),
  ): Transform2D {
    return out.fromSoA(pxs, pys, rotations, sxs, sys, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Composes `out = a * b` (parent * child). */
  static mul(a: ReadonlyTransform2D, b: ReadonlyTransform2D, out = new Transform2D()): Transform2D {
    const px = a.position.x;
    const py = a.position.y;
    const pr = a.rotation;
    const psx = a.scale.x;
    const psy = a.scale.y;

    const cx = b.position.x * psx;
    const cy = b.position.y * psy;
    const cr = b.rotation;
    const csx = b.scale.x;
    const csy = b.scale.y;

    const c = Math.cos(pr);
    const s = Math.sin(pr);

    out.position.x = px + cx * c - cy * s;
    out.position.y = py + cx * s + cy * c;
    out.rotation = pr + cr;
    out.scale.x = psx * csx;
    out.scale.y = psy * csy;
    return out;
  }

  /** Writes the inverse of `t` into `out`. */
  static invert(t: ReadonlyTransform2D, out = new Transform2D()): Transform2D {
    return out.copy(t).invert();
  }

  /** Interpolates between `a` and `b` by `alpha` (shortest-arc rotation) into `out`. */
  static lerp(
    a: ReadonlyTransform2D,
    b: ReadonlyTransform2D,
    alpha: number,
    out = new Transform2D(),
  ): Transform2D {
    const ax = a.position.x;
    const ay = a.position.y;
    const bx = b.position.x;
    const by = b.position.y;
    const aRot = a.rotation;
    const bRot = b.rotation;
    const aSx = a.scale.x;
    const aSy = a.scale.y;
    const bSx = b.scale.x;
    const bSy = b.scale.y;

    out.position.x = ax + (bx - ax) * alpha;
    out.position.y = ay + (by - ay) * alpha;
    out.rotation = lerpAngle(aRot, bRot, alpha);
    out.scale.x = aSx + (bSx - aSx) * alpha;
    out.scale.y = aSy + (bSy - aSy) * alpha;
    return out;
  }

  /** Transforms a 2D point `v` by `t` into `out`. */
  static transformPoint(t: ReadonlyTransform2D, v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const sx = v.x * t.scale.x;
    const sy = v.y * t.scale.y;
    out.x = sx * c - sy * s + t.position.x;
    out.y = sx * s + sy * c + t.position.y;
    return out;
  }

  /** Transforms a 2D vector `v` by `t`'s scale and rotation into `out`. */
  static transformVector(t: ReadonlyTransform2D, v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const sx = v.x * t.scale.x;
    const sy = v.y * t.scale.y;
    out.x = sx * c - sy * s;
    out.y = sx * s + sy * c;
    return out;
  }

  /** Transforms a 2D direction `v` by `t`'s rotation into `out`. */
  static transformDirection(t: ReadonlyTransform2D, v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const vx = v.x;
    const vy = v.y;
    out.x = vx * c - vy * s;
    out.y = vx * s + vy * c;
    return out;
  }

  /** Inverse-transforms a 2D point `v` by `t` into `out`. */
  static inverseTransformPoint(t: ReadonlyTransform2D, v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const dx = v.x - t.position.x;
    const dy = v.y - t.position.y;
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const rx = dx * c + dy * s;
    const ry = -dx * s + dy * c;
    out.x = t.scale.x !== 0 ? rx / t.scale.x : 0;
    out.y = t.scale.y !== 0 ? ry / t.scale.y : 0;
    return out;
  }

  /** Inverse-transforms a 2D vector `v` by `t` into `out`. */
  static inverseTransformVector(t: ReadonlyTransform2D, v: ReadonlyVec2, out = new Vec2()): Vec2 {
    const vx = v.x;
    const vy = v.y;
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const rx = vx * c + vy * s;
    const ry = -vx * s + vy * c;
    out.x = t.scale.x !== 0 ? rx / t.scale.x : 0;
    out.y = t.scale.y !== 0 ? ry / t.scale.y : 0;
    return out;
  }

  /** Inverse-transforms a 2D direction `v` by `t` into `out`. */
  static inverseTransformDirection(
    t: ReadonlyTransform2D,
    v: ReadonlyVec2,
    out = new Vec2(),
  ): Vec2 {
    const vx = v.x;
    const vy = v.y;
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    out.x = vx * c + vy * s;
    out.y = -vx * s + vy * c;
    return out;
  }

  /** Converts `t` to a 2D affine `Mat3` into `out`. */
  static toMat3(t: ReadonlyTransform2D, out = new Mat3()): Mat3 {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const sx = t.scale.x;
    const sy = t.scale.y;

    return out.set(c * sx, s * sx, 0, -s * sy, c * sy, 0, t.position.x, t.position.y, 1);
  }

  /** Converts `t` to a `Mat4` into `out`. */
  static toMat4(t: ReadonlyTransform2D, z = 0, out = new Mat4()): Mat4 {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const sx = t.scale.x;
    const sy = t.scale.y;

    return out.set(
      c * sx,
      s * sx,
      0,
      0,
      -s * sy,
      c * sy,
      0,
      0,
      0,
      0,
      1,
      0,
      t.position.x,
      t.position.y,
      z,
      1,
    );
  }

  //////// Static scalar operations

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyTransform2D, b: ReadonlyTransform2D): boolean {
    return (
      a.position.x === b.position.x &&
      a.position.y === b.position.y &&
      a.rotation === b.rotation &&
      a.scale.x === b.scale.x &&
      a.scale.y === b.scale.y
    );
  }

  /** Returns `true` if all components of `a` and `b` are within `epsilon`. */
  static approxEquals(
    a: ReadonlyTransform2D,
    b: ReadonlyTransform2D,
    epsilon = Transform2D.EPSILON,
  ): boolean {
    return (
      Math.abs(a.position.x - b.position.x) <= epsilon &&
      Math.abs(a.position.y - b.position.y) <= epsilon &&
      Math.abs(a.rotation - b.rotation) <= epsilon &&
      Math.abs(a.scale.x - b.scale.x) <= epsilon &&
      Math.abs(a.scale.y - b.scale.y) <= epsilon
    );
  }
}
