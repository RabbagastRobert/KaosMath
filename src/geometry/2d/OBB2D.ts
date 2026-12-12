import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import type { ReadonlyAABB2D } from "./AABB2D.js";
import { AABB2D } from "./AABB2D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D oriented bounding box-like object with `center`, `halfExtents`, and `rotation`. */
export interface OBB2DLike {
  center: Vec2Like;
  halfExtents: Vec2Like;
  rotation: number;
}

/** A read-only 2D oriented bounding box-like object with `center`, `halfExtents`, and `rotation`. */
export interface ReadonlyOBB2D {
  readonly center: ReadonlyVec2;
  readonly halfExtents: ReadonlyVec2;
  readonly rotation: number;
}

/**
 * 2D oriented bounding box (OBB) defined by `center`, `halfExtents`, and `rotation` (radians, CCW, Y-up).
 *
 * A box with `halfExtents.x < 0 || halfExtents.y < 0` represents an empty bounding box
 * (see `makeEmpty()` / `isEmpty()`), allowing incremental accumulation with `expandByPoint()`.
 */
export class OBB2D implements OBB2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 5;

  /** Frozen zero-area box at the origin (`center = (0, 0)`, `halfExtents = (0, 0)`, `rotation = 0`). */
  static readonly ZERO: ReadonlyOBB2D = /* @__PURE__ */ (() => {
    const b = new OBB2D();
    Object.freeze(b.center);
    Object.freeze(b.halfExtents);
    return Object.freeze(b);
  })();

  /** Frozen 1x1 unit box centered at the origin (`center = (0, 0)`, `halfExtents = (0.5, 0.5)`, `rotation = 0`). */
  static readonly UNIT: ReadonlyOBB2D = /* @__PURE__ */ (() => {
    const b = new OBB2D({ x: 0, y: 0 }, { x: 0.5, y: 0.5 }, 0);
    Object.freeze(b.center);
    Object.freeze(b.halfExtents);
    return Object.freeze(b);
  })();

  //////// Properties

  readonly center: Vec2;
  readonly halfExtents: Vec2;
  rotation: number;

  //////// Constructor

  /**
   * Creates a new 2D oriented bounding box.
   * Defaults to `center = (0, 0)`, `halfExtents = (0, 0)`, and `rotation = 0`.
   */
  constructor(center?: ReadonlyVec2, halfExtents?: ReadonlyVec2, rotation = 0) {
    this.center = center ? new Vec2(center.x, center.y) : new Vec2(0, 0);
    this.halfExtents = halfExtents ? new Vec2(halfExtents.x, halfExtents.y) : new Vec2(0, 0);
    this.rotation = rotation;
  }

  //////// Public methods

  /** Sets `center`, `halfExtents`, and `rotation`. */
  set(center: ReadonlyVec2, halfExtents: ReadonlyVec2, rotation = 0): this {
    this.center.set(center.x, center.y);
    this.halfExtents.set(halfExtents.x, halfExtents.y);
    this.rotation = rotation;
    return this;
  }

  /** Sets the center components. */
  setCenter(x: number, y: number): this {
    this.center.set(x, y);
    return this;
  }

  /** Copies center from `v`. */
  setCenterVec(v: ReadonlyVec2): this {
    this.center.copy(v);
    return this;
  }

  /** Sets the half-extents components. */
  setHalfExtents(x: number, y: number): this {
    this.halfExtents.set(x, y);
    return this;
  }

  /** Copies half-extents from `v`. */
  setHalfExtentsVec(v: ReadonlyVec2): this {
    this.halfExtents.copy(v);
    return this;
  }

  /** Sets full size `(width, height)`, storing half-extents `(width / 2, height / 2)`. */
  setSize(width: number, height: number): this {
    this.halfExtents.set(width * 0.5, height * 0.5);
    return this;
  }

  /** Sets the rotation angle in radians (counter-clockwise). */
  setRotation(radians: number): this {
    this.rotation = radians;
    return this;
  }

  /** Resets this box to `center = (0, 0)`, `halfExtents = (0, 0)`, and `rotation = 0`. */
  zero(): this {
    this.center.set(0, 0);
    this.halfExtents.set(0, 0);
    this.rotation = 0;
    return this;
  }

  /** Resets this box to the empty state (`center = (0, 0)`, `halfExtents = (-1, -1)`, `rotation = 0`). */
  makeEmpty(): this {
    this.center.set(0, 0);
    this.halfExtents.set(-1, -1);
    this.rotation = 0;
    return this;
  }

  /** Copies `center`, `halfExtents`, and `rotation` from `b`. */
  copy(b: ReadonlyOBB2D): this {
    this.center.set(b.center.x, b.center.y);
    this.halfExtents.set(b.halfExtents.x, b.halfExtents.y);
    this.rotation = b.rotation;
    return this;
  }

  /** Returns a new `OBB2D` with the same properties. */
  clone(): OBB2D {
    return new OBB2D(this.center, this.halfExtents, this.rotation);
  }

  /** Reads `[cx, cy, hx, hy, rotation]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.center.set(array[offset], array[offset + 1]);
    this.halfExtents.set(array[offset + 2], array[offset + 3]);
    this.rotation = array[offset + 4];
    return this;
  }

  /** Writes `[cx, cy, hx, hy, rotation]` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  toArray(): [number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.center.x, this.center.y, this.halfExtents.x, this.halfExtents.y, this.rotation];
    }
    out[offset] = this.center.x;
    out[offset + 1] = this.center.y;
    out[offset + 2] = this.halfExtents.x;
    out[offset + 3] = this.halfExtents.y;
    out[offset + 4] = this.rotation;
    return out;
  }

  /** Reads `(center.x, center.y, halfExtents.x, halfExtents.y, rotation)` from separate SoA buffers at `index`. */
  fromSoA(
    cxs: ArrayLike<number>,
    cys: ArrayLike<number>,
    hxs: ArrayLike<number>,
    hys: ArrayLike<number>,
    rotations: ArrayLike<number>,
    index: number,
  ): this {
    this.center.set(cxs[index], cys[index]);
    this.halfExtents.set(hxs[index], hys[index]);
    this.rotation = rotations[index];
    return this;
  }

  /** Writes `(center.x, center.y, halfExtents.x, halfExtents.y, rotation)` into separate SoA buffers at `index`. */
  toSoA(
    cxs: MutableArrayLike<number>,
    cys: MutableArrayLike<number>,
    hxs: MutableArrayLike<number>,
    hys: MutableArrayLike<number>,
    rotations: MutableArrayLike<number>,
    index: number,
  ): this {
    cxs[index] = this.center.x;
    cys[index] = this.center.y;
    hxs[index] = this.halfExtents.x;
    hys[index] = this.halfExtents.y;
    rotations[index] = this.rotation;
    return this;
  }

  //////// Construction & fitting helpers

  /** Sets this box from its `center`, full `size` `(width, height)`, and `rotation`. */
  fromCenterSize(center: ReadonlyVec2, size: ReadonlyVec2, rotation = 0): this {
    this.center.set(center.x, center.y);
    this.halfExtents.set(size.x * 0.5, size.y * 0.5);
    this.rotation = rotation;
    return this;
  }

  /**
   * Sets this OBB from an axis-aligned `AABB2D` `b` with optional `rotation` around its center.
   * Sets this box to empty if `b` is empty.
   */
  fromAABB(b: ReadonlyAABB2D, rotation = 0): this {
    if (b.max.x < b.min.x || b.max.y < b.min.y) {
      return this.makeEmpty();
    }
    this.center.set((b.min.x + b.max.x) * 0.5, (b.min.y + b.max.y) * 0.5);
    this.halfExtents.set((b.max.x - b.min.x) * 0.5, (b.max.y - b.min.y) * 0.5);
    this.rotation = rotation;
    return this;
  }

  /**
   * Fits a tight oriented bounding box with orientation `rotation` around `points`.
   * Sets this box to empty if `points` is empty.
   */
  fromPoints(points: ArrayLike<ReadonlyVec2>, rotation = 0): this {
    const len = points.length;
    if (len === 0) {
      return this.makeEmpty();
    }
    const c = Math.cos(rotation);
    const s = Math.sin(rotation);

    const p0 = points[0];
    let minX = p0.x * c + p0.y * s;
    let maxX = minX;
    let minY = -p0.x * s + p0.y * c;
    let maxY = minY;

    for (let i = 1; i < len; i++) {
      const p = points[i];
      const lx = p.x * c + p.y * s;
      const ly = -p.x * s + p.y * c;
      if (lx < minX) minX = lx;
      if (lx > maxX) maxX = lx;
      if (ly < minY) minY = ly;
      if (ly > maxY) maxY = ly;
    }

    const lcx = (minX + maxX) * 0.5;
    const lcy = (minY + maxY) * 0.5;
    this.center.set(lcx * c - lcy * s, lcx * s + lcy * c);
    this.halfExtents.set((maxX - minX) * 0.5, (maxY - minY) * 0.5);
    this.rotation = rotation;
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the width (`2 * halfExtents.x`), or `0` if empty. */
  width(): number {
    return this.isEmpty() ? 0 : this.halfExtents.x * 2;
  }

  /** Returns the height (`2 * halfExtents.y`), or `0` if empty. */
  height(): number {
    return this.isEmpty() ? 0 : this.halfExtents.y * 2;
  }

  /** Returns the area of this box (`0` if empty). */
  area(): number {
    return this.isEmpty() ? 0 : 4 * this.halfExtents.x * this.halfExtents.y;
  }

  /** Returns the perimeter of this box (`0` if empty). */
  perimeter(): number {
    return this.isEmpty() ? 0 : 4 * (this.halfExtents.x + this.halfExtents.y);
  }

  /** Writes the full size `(width, height)` into `out` (`(0, 0)` if empty). */
  getSize(out = new Vec2()): Vec2 {
    if (this.isEmpty()) {
      return out.set(0, 0);
    }
    return out.set(this.halfExtents.x * 2, this.halfExtents.y * 2);
  }

  /** Writes the unit local `+X` axis `(cos(rotation), sin(rotation))` into `out`. */
  getAxisX(out = new Vec2()): Vec2 {
    return out.set(Math.cos(this.rotation), Math.sin(this.rotation));
  }

  /** Writes the unit local `+Y` axis `(-sin(rotation), cos(rotation))` into `out`. */
  getAxisY(out = new Vec2()): Vec2 {
    return out.set(-Math.sin(this.rotation), Math.cos(this.rotation));
  }

  /** Writes the orthonormal local axes `(axisX, axisY)` into `outX` and `outY`. */
  getAxes(outX = new Vec2(), outY = new Vec2()): [Vec2, Vec2] {
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    outX.set(c, s);
    outY.set(-s, c);
    return [outX, outY];
  }

  /**
   * Writes the 4 corners of this OBB in counter-clockwise local order
   * `[(-hx, -hy), (+hx, -hy), (+hx, +hy), (-hx, +hy)]` in world space into `out`.
   * If empty, all 4 corners are set to `center`.
   */
  getCorners(
    out: [Vec2, Vec2, Vec2, Vec2] = [new Vec2(), new Vec2(), new Vec2(), new Vec2()],
  ): [Vec2, Vec2, Vec2, Vec2] {
    return OBB2D.getCorners(this, out);
  }

  /** Writes the exact tight axis-aligned bounding `AABB2D` of this OBB into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return OBB2D.getBounds(this, out);
  }

  //////// Transformations & bounding operations (in-place)

  /** Translates `center` by `offset`. No-op if empty. */
  translate(offset: ReadonlyVec2): this {
    if (this.isEmpty()) {
      return this;
    }
    this.center.x += offset.x;
    this.center.y += offset.y;
    return this;
  }

  /** Rotates this box counter-clockwise around its `center` by `radians`. No-op if empty. */
  rotate(radians: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.rotation += radians;
    return this;
  }

  /** Scales `halfExtents` uniformly by `Math.abs(factor)`. No-op if empty. */
  scale(factor: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const f = Math.abs(factor);
    this.halfExtents.x *= f;
    this.halfExtents.y *= f;
    return this;
  }

  /** Scales `halfExtents` by `(|v.x|, |v.y|)` in local axes. No-op if empty. */
  scaleBy(v: ReadonlyVec2): this {
    if (this.isEmpty()) {
      return this;
    }
    this.halfExtents.x *= Math.abs(v.x);
    this.halfExtents.y *= Math.abs(v.y);
    return this;
  }

  /**
   * Expands (or shrinks) each half-extent by `delta`, clamping to `0` when shrinking.
   * No-op if empty.
   */
  expandByScalar(delta: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.halfExtents.x = Math.max(0, this.halfExtents.x + delta);
    this.halfExtents.y = Math.max(0, this.halfExtents.y + delta);
    return this;
  }

  /**
   * Expands (or shrinks) `halfExtents.x` by `v.x` and `halfExtents.y` by `v.y`,
   * clamping collapsed axes to `0`. No-op if empty.
   */
  expandByVec(v: ReadonlyVec2): this {
    if (this.isEmpty()) {
      return this;
    }
    this.halfExtents.x = Math.max(0, this.halfExtents.x + v.x);
    this.halfExtents.y = Math.max(0, this.halfExtents.y + v.y);
    return this;
  }

  /**
   * Expands this OBB minimally (preserving its current `rotation`) to include `point`.
   * If empty, initializes at `point` with zero half-extents.
   */
  expandByPoint(point: ReadonlyVec2): this {
    if (this.isEmpty()) {
      this.center.set(point.x, point.y);
      this.halfExtents.set(0, 0);
      return this;
    }
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    const dx = point.x - this.center.x;
    const dy = point.y - this.center.y;
    const lx = dx * c + dy * s;
    const ly = -dx * s + dy * c;

    let minX = -this.halfExtents.x;
    let maxX = this.halfExtents.x;
    let minY = -this.halfExtents.y;
    let maxY = this.halfExtents.y;

    if (lx < minX) minX = lx;
    if (lx > maxX) maxX = lx;
    if (ly < minY) minY = ly;
    if (ly > maxY) maxY = ly;

    const shiftX = (minX + maxX) * 0.5;
    const shiftY = (minY + maxY) * 0.5;
    this.center.x += shiftX * c - shiftY * s;
    this.center.y += shiftX * s + shiftY * c;
    this.halfExtents.x = (maxX - minX) * 0.5;
    this.halfExtents.y = (maxY - minY) * 0.5;
    return this;
  }

  /**
   * Transforms this OBB by a 2D TRS transform `t`.
   * Exact for rigid transforms, uniform scaling, and unrotated boxes with non-uniform scaling;
   * for sheared results (rotated box with non-uniform scale), fits a tight enclosing OBB.
   * No-op if empty.
   */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    if (this.isEmpty()) {
      return this;
    }
    const ct = Math.cos(t.rotation);
    const st = Math.sin(t.rotation);
    const sx = t.scale.x;
    const sy = t.scale.y;

    const m00 = ct * sx;
    const m10 = st * sx;
    const m01 = -st * sy;
    const m11 = ct * sy;

    const cx = this.center.x;
    const cy = this.center.y;
    this.center.x = m00 * cx + m01 * cy + t.position.x;
    this.center.y = m10 * cx + m11 * cy + t.position.y;

    if (Math.abs(sx) === Math.abs(sy)) {
      const f = Math.abs(sx);
      this.halfExtents.x *= f;
      this.halfExtents.y *= f;
      if (sx * sy < 0) {
        this.rotation = -this.rotation + t.rotation;
      } else {
        this.rotation += t.rotation;
      }
      return this;
    }

    const cb = Math.cos(this.rotation);
    const sb = Math.sin(this.rotation);

    // Transformed local axis vectors scaled by halfExtents
    const exX = (m00 * cb + m01 * sb) * this.halfExtents.x;
    const exY = (m10 * cb + m11 * sb) * this.halfExtents.x;
    const eyX = (-m00 * sb + m01 * cb) * this.halfExtents.y;
    const eyY = (-m10 * sb + m11 * cb) * this.halfExtents.y;

    // Direction of transformed local X axis (fallback to t.rotation if degenerate)
    const dirX = m00 * cb + m01 * sb;
    const dirY = m10 * cb + m11 * sb;
    const dirLen = Math.hypot(dirX, dirY);
    const newRot = dirLen > 0 ? Math.atan2(dirY, dirX) : t.rotation;
    const nc = Math.cos(newRot);
    const ns = Math.sin(newRot);

    this.rotation = newRot;
    this.halfExtents.x = Math.abs(exX * nc + exY * ns) + Math.abs(eyX * nc + eyY * ns);
    this.halfExtents.y = Math.abs(-exX * ns + exY * nc) + Math.abs(-eyX * ns + eyY * nc);
    return this;
  }

  /**
   * Transforms this OBB by a 2D affine 3x3 column-major matrix `m`.
   * Fits a tight enclosing OBB aligned with the transformed local X axis.
   * No-op if empty.
   */
  transformByMat3(m: ReadonlyMat3): this {
    if (this.isEmpty()) {
      return this;
    }
    const cx = this.center.x;
    const cy = this.center.y;
    this.center.x = m.m00 * cx + m.m01 * cy + m.m02;
    this.center.y = m.m10 * cx + m.m11 * cy + m.m12;

    const cb = Math.cos(this.rotation);
    const sb = Math.sin(this.rotation);

    const dirX = m.m00 * cb + m.m01 * sb;
    const dirY = m.m10 * cb + m.m11 * sb;
    const exX = dirX * this.halfExtents.x;
    const exY = dirY * this.halfExtents.x;
    const eyX = (-m.m00 * sb + m.m01 * cb) * this.halfExtents.y;
    const eyY = (-m.m10 * sb + m.m11 * cb) * this.halfExtents.y;

    const dirLen = Math.hypot(dirX, dirY);
    const newRot = dirLen > 0 ? Math.atan2(dirY, dirX) : 0;
    const nc = Math.cos(newRot);
    const ns = Math.sin(newRot);

    this.rotation = newRot;
    this.halfExtents.x = Math.abs(exX * nc + exY * ns) + Math.abs(eyX * nc + eyY * ns);
    this.halfExtents.y = Math.abs(-exX * ns + exY * nc) + Math.abs(-eyX * ns + eyY * nc);
    return this;
  }

  /** Linearly interpolates `center`, `halfExtents`, and `rotation` toward `b` by factor `t`. */
  lerp(b: ReadonlyOBB2D, t: number): this {
    this.center.x += (b.center.x - this.center.x) * t;
    this.center.y += (b.center.y - this.center.y) * t;
    this.halfExtents.x += (b.halfExtents.x - this.halfExtents.x) * t;
    this.halfExtents.y += (b.halfExtents.y - this.halfExtents.y) * t;
    this.rotation += (b.rotation - this.rotation) * t;
    return this;
  }

  //////// Spatial queries

  /** Transforms a world-space point `p` into this OBB's local space (centered at origin) into `out`. */
  worldToLocal(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OBB2D.worldToLocal(this, p, out);
  }

  /** Transforms a local-space point `p` into world space into `out`. */
  localToWorld(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OBB2D.localToWorld(this, p, out);
  }

  /** Returns `true` if `p` is inside or on the boundary of this OBB (`false` if empty). */
  containsPoint(p: ReadonlyVec2): boolean {
    return OBB2D.containsPoint(this, p);
  }

  /**
   * Returns the signed Euclidean distance from this OBB's boundary to `p`:
   * negative inside, `0` on the boundary, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec2): number {
    return OBB2D.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this OBB to `p` (`0` if inside or on the boundary,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec2): number {
    return OBB2D.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return OBB2D.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this OBB into `out`.
   * If this OBB is empty, writes `(0, 0)` into `out`.
   */
  clampPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OBB2D.clampPoint(this, p, out);
  }

  /**
   * Returns `p` as normalized local coordinates in `[0, 1]` relative to `[-halfExtents, +halfExtents]`
   * into `out` (`(0, 0)` at local min corner, `(1, 1)` at local max corner).
   * Axes with zero span map to `0`. If empty, writes `(0, 0)` into `out`.
   */
  getParameter(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OBB2D.getParameter(this, p, out);
  }

  /** Returns `true` if this OBB intersects `b` using the Separating Axis Theorem (`false` if either is empty). */
  intersects(b: ReadonlyOBB2D): boolean {
    return OBB2D.intersects(this, b);
  }

  /** Writes the farthest point on this OBB in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OBB2D.getSupport(this, direction, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this box is empty (`halfExtents.x < 0 || halfExtents.y < 0`). */
  isEmpty(): boolean {
    return this.halfExtents.x < 0 || this.halfExtents.y < 0;
  }

  /** Returns `true` if this box strictly equals `b`. */
  equals(b: ReadonlyOBB2D): boolean {
    return (
      this.center.x === b.center.x &&
      this.center.y === b.center.y &&
      this.halfExtents.x === b.halfExtents.x &&
      this.halfExtents.y === b.halfExtents.y &&
      this.rotation === b.rotation
    );
  }

  /** Returns `true` if all properties are within `epsilon` of `b`. */
  approxEquals(b: ReadonlyOBB2D, epsilon = OBB2D.EPSILON): boolean {
    return (
      Math.abs(this.center.x - b.center.x) <= epsilon &&
      Math.abs(this.center.y - b.center.y) <= epsilon &&
      Math.abs(this.halfExtents.x - b.halfExtents.x) <= epsilon &&
      Math.abs(this.halfExtents.y - b.halfExtents.y) <= epsilon &&
      Math.abs(this.rotation - b.rotation) <= epsilon
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return this.center.isFinite() && this.halfExtents.isFinite() && Number.isFinite(this.rotation);
  }

  toString(): string {
    return `OBB2D(center=(${this.center.x}, ${this.center.y}), halfExtents=(${this.halfExtents.x}, ${this.halfExtents.y}), rotation=${this.rotation})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `b` into `out`. */
  static from(b: ReadonlyOBB2D, out = new OBB2D()): OBB2D {
    return out.copy(b);
  }

  /** Creates an OBB from `center`, full `size`, and `rotation` into `out`. */
  static fromCenterSize(
    center: ReadonlyVec2,
    size: ReadonlyVec2,
    rotation = 0,
    out = new OBB2D(),
  ): OBB2D {
    return out.fromCenterSize(center, size, rotation);
  }

  /** Creates an OBB from axis-aligned `AABB2D` `b` and optional `rotation` into `out`. */
  static fromAABB(b: ReadonlyAABB2D, rotation = 0, out = new OBB2D()): OBB2D {
    return out.fromAABB(b, rotation);
  }

  /** Fits a tight OBB with orientation `rotation` around `points` into `out`. */
  static fromPoints(points: ArrayLike<ReadonlyVec2>, rotation = 0, out = new OBB2D()): OBB2D {
    return out.fromPoints(points, rotation);
  }

  /** Reads `[cx, cy, hx, hy, rotation]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new OBB2D()): OBB2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[cx, cy, hx, hy, rotation]` of `b` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  static toArray(b: ReadonlyOBB2D): [number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(b: ReadonlyOBB2D, out: T, offset?: number): T;
  static toArray(
    b: ReadonlyOBB2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [b.center.x, b.center.y, b.halfExtents.x, b.halfExtents.y, b.rotation];
    }
    out[offset] = b.center.x;
    out[offset + 1] = b.center.y;
    out[offset + 2] = b.halfExtents.x;
    out[offset + 3] = b.halfExtents.y;
    out[offset + 4] = b.rotation;
    return out;
  }

  /** Reads `(center.x, center.y, halfExtents.x, halfExtents.y, rotation)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    cxs: ArrayLike<number>,
    cys: ArrayLike<number>,
    hxs: ArrayLike<number>,
    hys: ArrayLike<number>,
    rotations: ArrayLike<number>,
    index: number,
    out = new OBB2D(),
  ): OBB2D {
    return out.fromSoA(cxs, cys, hxs, hys, rotations, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `b` by `offset` into `out`. */
  static translate(b: ReadonlyOBB2D, offset: ReadonlyVec2, out = new OBB2D()): OBB2D {
    return out.copy(b).translate(offset);
  }

  /** Rotates `b` around its center by `radians` into `out`. */
  static rotate(b: ReadonlyOBB2D, radians: number, out = new OBB2D()): OBB2D {
    return out.copy(b).rotate(radians);
  }

  /** Scales `b` uniformly by `Math.abs(factor)` into `out`. */
  static scale(b: ReadonlyOBB2D, factor: number, out = new OBB2D()): OBB2D {
    return out.copy(b).scale(factor);
  }

  /** Scales `b`'s local half-extents by `(|v.x|, |v.y|)` into `out`. */
  static scaleBy(b: ReadonlyOBB2D, v: ReadonlyVec2, out = new OBB2D()): OBB2D {
    return out.copy(b).scaleBy(v);
  }

  /** Expands `b`'s half-extents by `delta` into `out`. */
  static expandByScalar(b: ReadonlyOBB2D, delta: number, out = new OBB2D()): OBB2D {
    return out.copy(b).expandByScalar(delta);
  }

  /** Expands `b`'s half-extents by `(v.x, v.y)` into `out`. */
  static expandByVec(b: ReadonlyOBB2D, v: ReadonlyVec2, out = new OBB2D()): OBB2D {
    return out.copy(b).expandByVec(v);
  }

  /** Expands `b` minimally (preserving orientation) to include `point` into `out`. */
  static expandByPoint(b: ReadonlyOBB2D, point: ReadonlyVec2, out = new OBB2D()): OBB2D {
    return out.copy(b).expandByPoint(point);
  }

  /** Transforms `b` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    b: ReadonlyOBB2D,
    t: ReadonlyTransform2D,
    out = new OBB2D(),
  ): OBB2D {
    return out.copy(b).transformByTransform2D(t);
  }

  /** Transforms `b` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(b: ReadonlyOBB2D, m: ReadonlyMat3, out = new OBB2D()): OBB2D {
    return out.copy(b).transformByMat3(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyOBB2D, b: ReadonlyOBB2D, t: number, out = new OBB2D()): OBB2D {
    const acx = a.center.x;
    const acy = a.center.y;
    const ahx = a.halfExtents.x;
    const ahy = a.halfExtents.y;
    const arot = a.rotation;
    out.center.x = acx + (b.center.x - acx) * t;
    out.center.y = acy + (b.center.y - acy) * t;
    out.halfExtents.x = ahx + (b.halfExtents.x - ahx) * t;
    out.halfExtents.y = ahy + (b.halfExtents.y - ahy) * t;
    out.rotation = arot + (b.rotation - arot) * t;
    return out;
  }

  /** Writes the full size `(width, height)` of `b` into `out` (`(0, 0)` if empty). */
  static getSize(b: ReadonlyOBB2D, out = new Vec2()): Vec2 {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      return out.set(0, 0);
    }
    return out.set(b.halfExtents.x * 2, b.halfExtents.y * 2);
  }

  /** Writes the 4 corners of `b` in CCW local order into `out`. */
  static getCorners(
    b: ReadonlyOBB2D,
    out: [Vec2, Vec2, Vec2, Vec2] = [new Vec2(), new Vec2(), new Vec2(), new Vec2()],
  ): [Vec2, Vec2, Vec2, Vec2] {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      out[0].set(b.center.x, b.center.y);
      out[1].set(b.center.x, b.center.y);
      out[2].set(b.center.x, b.center.y);
      out[3].set(b.center.x, b.center.y);
      return out;
    }
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    const ux = c * b.halfExtents.x;
    const uy = s * b.halfExtents.x;
    const vx = -s * b.halfExtents.y;
    const vy = c * b.halfExtents.y;
    const cx = b.center.x;
    const cy = b.center.y;

    out[0].set(cx - ux - vx, cy - uy - vy);
    out[1].set(cx + ux - vx, cy + uy - vy);
    out[2].set(cx + ux + vx, cy + uy + vy);
    out[3].set(cx - ux + vx, cy - uy + vy);
    return out;
  }

  /** Writes the exact tight axis-aligned bounding `AABB2D` of `b` into `out`. */
  static getBounds(b: ReadonlyOBB2D, out = new AABB2D()): AABB2D {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      return out.makeEmpty();
    }
    const ac = Math.abs(Math.cos(b.rotation));
    const as = Math.abs(Math.sin(b.rotation));
    const halfW = ac * b.halfExtents.x + as * b.halfExtents.y;
    const halfH = as * b.halfExtents.x + ac * b.halfExtents.y;
    out.min.set(b.center.x - halfW, b.center.y - halfH);
    out.max.set(b.center.x + halfW, b.center.y + halfH);
    return out;
  }

  /** Transforms a world-space point `p` into `b`'s local space into `out`. */
  static worldToLocal(b: ReadonlyOBB2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    return out.set(dx * c + dy * s, -dx * s + dy * c);
  }

  /** Transforms a local-space point `p` in `b` into world space into `out`. */
  static localToWorld(b: ReadonlyOBB2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    const lx = p.x;
    const ly = p.y;
    return out.set(b.center.x + lx * c - ly * s, b.center.y + lx * s + ly * c);
  }

  /** Clamps `p` to `b` into `out` (`(0, 0)` if empty). */
  static clampPoint(b: ReadonlyOBB2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      return out.set(0, 0);
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    const lx = Math.max(-b.halfExtents.x, Math.min(b.halfExtents.x, dx * c + dy * s));
    const ly = Math.max(-b.halfExtents.y, Math.min(b.halfExtents.y, -dx * s + dy * c));
    return out.set(b.center.x + lx * c - ly * s, b.center.y + lx * s + ly * c);
  }

  /** Returns `p` as normalized local coordinates in `[0, 1]` relative to `b` into `out`. */
  static getParameter(b: ReadonlyOBB2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      return out.set(0, 0);
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    const lx = dx * c + dy * s;
    const ly = -dx * s + dy * c;
    const hx = b.halfExtents.x;
    const hy = b.halfExtents.y;
    return out.set(hx !== 0 ? (lx + hx) / (2 * hx) : 0, hy !== 0 ? (ly + hy) / (2 * hy) : 0);
  }

  /** Writes the farthest point on `b` in `direction` (convex support point) into `out`. */
  static getSupport(b: ReadonlyOBB2D, direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      return out.set(0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    const sx = dx * c + dy * s >= 0 ? b.halfExtents.x : -b.halfExtents.x;
    const sy = -dx * s + dy * c >= 0 ? b.halfExtents.y : -b.halfExtents.y;
    return out.set(b.center.x + c * sx - s * sy, b.center.y + s * sx + c * sy);
  }

  //////// Static scalar & query operations

  /** Returns the width of `b` (`0` if empty). */
  static width(b: ReadonlyOBB2D): number {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0 ? 0 : b.halfExtents.x * 2;
  }

  /** Returns the height of `b` (`0` if empty). */
  static height(b: ReadonlyOBB2D): number {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0 ? 0 : b.halfExtents.y * 2;
  }

  /** Returns the area of `b` (`0` if empty). */
  static area(b: ReadonlyOBB2D): number {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0 ? 0 : 4 * b.halfExtents.x * b.halfExtents.y;
  }

  /** Returns the perimeter of `b` (`0` if empty). */
  static perimeter(b: ReadonlyOBB2D): number {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0 ? 0 : 4 * (b.halfExtents.x + b.halfExtents.y);
  }

  /** Returns `true` if `b` is empty (`halfExtents.x < 0 || halfExtents.y < 0`). */
  static isEmpty(b: ReadonlyOBB2D): boolean {
    return b.halfExtents.x < 0 || b.halfExtents.y < 0;
  }

  /** Returns `true` if `p` is inside or on the boundary of `b` (`false` if empty). */
  static containsPoint(b: ReadonlyOBB2D, p: ReadonlyVec2): boolean {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      return false;
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    const lx = dx * c + dy * s;
    const ly = -dx * s + dy * c;
    return Math.abs(lx) <= b.halfExtents.x && Math.abs(ly) <= b.halfExtents.y;
  }

  /** Returns the signed Euclidean distance from `b`'s boundary to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(b: ReadonlyOBB2D, p: ReadonlyVec2): number {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      return Infinity;
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    const lx = Math.abs(dx * c + dy * s);
    const ly = Math.abs(-dx * s + dy * c);
    const qx = lx - b.halfExtents.x;
    const qy = ly - b.halfExtents.y;
    if (qx > 0 || qy > 0) {
      return Math.hypot(Math.max(qx, 0), Math.max(qy, 0));
    }
    const d = Math.max(qx, qy);
    return d === 0 ? 0 : d;
  }

  /** Returns the Euclidean distance from `b` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(b: ReadonlyOBB2D, p: ReadonlyVec2): number {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      return Infinity;
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    const qx = Math.max(0, Math.abs(dx * c + dy * s) - b.halfExtents.x);
    const qy = Math.max(0, Math.abs(-dx * s + dy * c) - b.halfExtents.y);
    return Math.hypot(qx, qy);
  }

  /** Returns the squared Euclidean distance from `b` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(b: ReadonlyOBB2D, p: ReadonlyVec2): number {
    if (b.halfExtents.x < 0 || b.halfExtents.y < 0) {
      return Infinity;
    }
    const dx = p.x - b.center.x;
    const dy = p.y - b.center.y;
    const c = Math.cos(b.rotation);
    const s = Math.sin(b.rotation);
    const qx = Math.max(0, Math.abs(dx * c + dy * s) - b.halfExtents.x);
    const qy = Math.max(0, Math.abs(-dx * s + dy * c) - b.halfExtents.y);
    return qx * qx + qy * qy;
  }

  /**
   * Returns `true` if `a` and `b` intersect using the Separating Axis Theorem
   * (`false` if either is empty).
   */
  static intersects(a: ReadonlyOBB2D, b: ReadonlyOBB2D): boolean {
    if (!(
      a.halfExtents.x >= 0 &&
      a.halfExtents.y >= 0 &&
      b.halfExtents.x >= 0 &&
      b.halfExtents.y >= 0 &&
      Number.isFinite(a.center.x) &&
      Number.isFinite(a.center.y) &&
      Number.isFinite(a.rotation) &&
      Number.isFinite(b.center.x) &&
      Number.isFinite(b.center.y) &&
      Number.isFinite(b.rotation)
    )) {
      return false;
    }

    const ca = Math.cos(a.rotation);
    const sa = Math.sin(a.rotation);
    const cb = Math.cos(b.rotation);
    const sb = Math.sin(b.rotation);

    // Axes of A: a0 = (ca, sa), a1 = (-sa, ca)
    // Axes of B: b0 = (cb, sb), b1 = (-sb, cb)
    const dx = b.center.x - a.center.x;
    const dy = b.center.y - a.center.y;

    const ahx = a.halfExtents.x;
    const ahy = a.halfExtents.y;
    const bhx = b.halfExtents.x;
    const bhy = b.halfExtents.y;

    // |a_i . b_j|:
    // a0.b0 = ca*cb + sa*sb = cos(a - b)
    // a0.b1 = -ca*sb + sa*cb = sin(a - b)
    const r00 = Math.abs(ca * cb + sa * sb);
    const r01 = Math.abs(-ca * sb + sa * cb);

    // Test A's local X axis
    if (!(Math.abs(dx * ca + dy * sa) <= ahx + bhx * r00 + bhy * r01)) {
      return false;
    }
    // Test A's local Y axis (|a1.b0| = r01, |a1.b1| = r00)
    if (!(Math.abs(-dx * sa + dy * ca) <= ahy + bhx * r01 + bhy * r00)) {
      return false;
    }
    // Test B's local X axis
    if (!(Math.abs(dx * cb + dy * sb) <= bhx + ahx * r00 + ahy * r01)) {
      return false;
    }
    // Test B's local Y axis
    if (!(Math.abs(-dx * sb + dy * cb) <= bhy + ahx * r01 + ahy * r00)) {
      return false;
    }

    return true;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyOBB2D, b: ReadonlyOBB2D): boolean {
    return (
      a.center.x === b.center.x &&
      a.center.y === b.center.y &&
      a.halfExtents.x === b.halfExtents.x &&
      a.halfExtents.y === b.halfExtents.y &&
      a.rotation === b.rotation
    );
  }

  /** Returns `true` if all properties of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyOBB2D, b: ReadonlyOBB2D, epsilon = OBB2D.EPSILON): boolean {
    return (
      Math.abs(a.center.x - b.center.x) <= epsilon &&
      Math.abs(a.center.y - b.center.y) <= epsilon &&
      Math.abs(a.halfExtents.x - b.halfExtents.x) <= epsilon &&
      Math.abs(a.halfExtents.y - b.halfExtents.y) <= epsilon &&
      Math.abs(a.rotation - b.rotation) <= epsilon
    );
  }
}
