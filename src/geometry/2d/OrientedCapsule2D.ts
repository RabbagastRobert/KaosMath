import { maxSingularValue2x2 } from "../../core/_internal.js";
import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import { AABB2D } from "./AABB2D.js";
import type { ReadonlyCapsule2D } from "./Capsule2D.js";
import { Capsule2D } from "./Capsule2D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D oriented capsule-like object with `center`, `halfHeight`, `radius`, and `rotation`. */
export interface OrientedCapsule2DLike {
  center: Vec2Like;
  halfHeight: number;
  radius: number;
  rotation: number;
}

/** A read-only 2D oriented capsule-like object with `center`, `halfHeight`, `radius`, and `rotation`. */
export interface ReadonlyOrientedCapsule2D {
  readonly center: ReadonlyVec2;
  readonly halfHeight: number;
  readonly radius: number;
  readonly rotation: number;
}

const TWO_PI = Math.PI * 2;
const SEG_EPSILON = 1e-12;

/**
 * Computes the squared minimum distance between two 2D line segments `[a0, a1]` and `[b0, b1]`.
 * Based on Ericson, Real-Time Collision Detection §5.1.9.
 */
function segmentSegmentDistanceSq2D(
  a0x: number,
  a0y: number,
  a1x: number,
  a1y: number,
  b0x: number,
  b0y: number,
  b1x: number,
  b1y: number,
): number {
  const d1x = a1x - a0x;
  const d1y = a1y - a0y;
  const d2x = b1x - b0x;
  const d2y = b1y - b0y;
  const rx = a0x - b0x;
  const ry = a0y - b0y;

  const a = d1x * d1x + d1y * d1y;
  const e = d2x * d2x + d2y * d2y;
  const f = d2x * rx + d2y * ry;

  let s: number;
  let t: number;

  if (a <= SEG_EPSILON && e <= SEG_EPSILON) {
    return rx * rx + ry * ry;
  }
  if (a <= SEG_EPSILON) {
    s = 0;
    t = Math.max(0, Math.min(1, f / e));
  } else {
    const c = d1x * rx + d1y * ry;
    if (e <= SEG_EPSILON) {
      t = 0;
      s = Math.max(0, Math.min(1, -c / a));
    } else {
      const b = d1x * d2x + d1y * d2y;
      const denom = a * e - b * b;

      if (denom !== 0) {
        s = Math.max(0, Math.min(1, (b * f - c * e) / denom));
      } else {
        s = 0;
      }

      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = Math.max(0, Math.min(1, -c / a));
      } else if (t > 1) {
        t = 1;
        s = Math.max(0, Math.min(1, (b - c) / a));
      }
    }
  }

  const dx = a0x + d1x * s - (b0x + d2x * t);
  const dy = a0y + d1y * s - (b0y + d2y * t);
  return dx * dx + dy * dy;
}

/**
 * 2D oriented capsule (stadium / swept circle) defined by `center`, `halfHeight` (half of the inner
 * segment length along the local Y axis), `radius`, and `rotation` (radians, CCW, Y-up).
 *
 * At `rotation = 0`, the inner segment spans `[center.y - halfHeight, center.y + halfHeight]` along
 * the Y axis, and the total tip-to-tip length is `2 * halfHeight + 2 * radius`.
 *
 * A negative `radius` or `halfHeight` represents an empty capsule (see `makeEmpty()` / `isEmpty()`).
 */
export class OrientedCapsule2D implements OrientedCapsule2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 5;

  /** Frozen zero-size capsule at the origin (`center = (0, 0)`, `halfHeight = 0`, `radius = 0`, `rotation = 0`). */
  static readonly ZERO: ReadonlyOrientedCapsule2D = /* @__PURE__ */ (() => {
    const c = new OrientedCapsule2D();
    Object.freeze(c.center);
    return Object.freeze(c);
  })();

  /** Frozen unit vertical capsule at the origin (`center = (0, 0)`, `halfHeight = 0.5`, `radius = 1`, `rotation = 0`). */
  static readonly UNIT: ReadonlyOrientedCapsule2D = /* @__PURE__ */ (() => {
    const c = new OrientedCapsule2D({ x: 0, y: 0 }, 0.5, 1, 0);
    Object.freeze(c.center);
    return Object.freeze(c);
  })();

  //////// Properties

  readonly center: Vec2;
  halfHeight: number;
  radius: number;
  rotation: number;

  //////// Constructor

  /**
   * Creates a new 2D oriented capsule.
   * Defaults to `center = (0, 0)`, `halfHeight = 0`, `radius = 0`, and `rotation = 0`.
   */
  constructor(center?: ReadonlyVec2, halfHeight = 0, radius = 0, rotation = 0) {
    this.center = center ? new Vec2(center.x, center.y) : new Vec2(0, 0);
    this.halfHeight = halfHeight;
    this.radius = radius;
    this.rotation = rotation;
  }

  //////// Public methods

  /** Sets `center`, `halfHeight`, `radius`, and `rotation` (defaults to `0`). */
  set(center: ReadonlyVec2, halfHeight: number, radius: number, rotation = 0): this {
    this.center.set(center.x, center.y);
    this.halfHeight = halfHeight;
    this.radius = radius;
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

  /** Sets half of the inner segment length. */
  setHalfHeight(halfHeight: number): this {
    this.halfHeight = halfHeight;
    return this;
  }

  /** Sets the full inner segment length (`halfHeight = length / 2`). */
  setSegmentLength(length: number): this {
    this.halfHeight = length * 0.5;
    return this;
  }

  /** Sets the radius. */
  setRadius(radius: number): this {
    this.radius = radius;
    return this;
  }

  /** Sets the rotation angle in radians (counter-clockwise). */
  setRotation(radians: number): this {
    this.rotation = radians;
    return this;
  }

  /** Resets this capsule to `center = (0, 0)`, `halfHeight = 0`, `radius = 0`, and `rotation = 0`. */
  zero(): this {
    this.center.set(0, 0);
    this.halfHeight = 0;
    this.radius = 0;
    this.rotation = 0;
    return this;
  }

  /** Resets this capsule to the empty state (`center = (0, 0)`, `halfHeight = -1`, `radius = -1`, `rotation = 0`). */
  makeEmpty(): this {
    this.center.set(0, 0);
    this.halfHeight = -1;
    this.radius = -1;
    this.rotation = 0;
    return this;
  }

  /** Copies `center`, `halfHeight`, `radius`, and `rotation` from `c`. */
  copy(c: ReadonlyOrientedCapsule2D): this {
    this.center.set(c.center.x, c.center.y);
    this.halfHeight = c.halfHeight;
    this.radius = c.radius;
    this.rotation = c.rotation;
    return this;
  }

  /** Returns a new `OrientedCapsule2D` with the same properties. */
  clone(): OrientedCapsule2D {
    return new OrientedCapsule2D(this.center, this.halfHeight, this.radius, this.rotation);
  }

  /** Reads `[cx, cy, halfHeight, radius, rotation]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.center.set(array[offset], array[offset + 1]);
    this.halfHeight = array[offset + 2];
    this.radius = array[offset + 3];
    this.rotation = array[offset + 4];
    return this;
  }

  /** Writes `[cx, cy, halfHeight, radius, rotation]` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  toArray(): [number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.center.x, this.center.y, this.halfHeight, this.radius, this.rotation];
    }
    out[offset] = this.center.x;
    out[offset + 1] = this.center.y;
    out[offset + 2] = this.halfHeight;
    out[offset + 3] = this.radius;
    out[offset + 4] = this.rotation;
    return out;
  }

  /** Reads `(center.x, center.y, halfHeight, radius, rotation)` from separate SoA buffers at `index`. */
  fromSoA(
    cxs: ArrayLike<number>,
    cys: ArrayLike<number>,
    halfHeights: ArrayLike<number>,
    radii: ArrayLike<number>,
    rotations: ArrayLike<number>,
    index: number,
  ): this {
    this.center.set(cxs[index], cys[index]);
    this.halfHeight = halfHeights[index];
    this.radius = radii[index];
    this.rotation = rotations[index];
    return this;
  }

  /** Writes `(center.x, center.y, halfHeight, radius, rotation)` into separate SoA buffers at `index`. */
  toSoA(
    cxs: MutableArrayLike<number>,
    cys: MutableArrayLike<number>,
    halfHeights: MutableArrayLike<number>,
    radii: MutableArrayLike<number>,
    rotations: MutableArrayLike<number>,
    index: number,
  ): this {
    cxs[index] = this.center.x;
    cys[index] = this.center.y;
    halfHeights[index] = this.halfHeight;
    radii[index] = this.radius;
    rotations[index] = this.rotation;
    return this;
  }

  //////// Construction & conversion helpers

  /**
   * Sets this capsule from `center`, total tip-to-tip `height`, `radius`, and optional `rotation`.
   * If `height <= 2 * radius`, `halfHeight` collapses to `0`.
   */
  fromCenterHeight(center: ReadonlyVec2, height: number, radius: number, rotation = 0): this {
    this.center.set(center.x, center.y);
    this.halfHeight = Math.max(0, height * 0.5 - radius);
    this.radius = radius;
    this.rotation = rotation;
    return this;
  }

  /**
   * Sets this capsule from segment endpoints `start` and `end` and `radius`.
   * Local `+Y` is aligned with `end - start` (`rotation = 0` if `start` equals `end`).
   */
  fromEndpoints(start: ReadonlyVec2, end: ReadonlyVec2, radius: number): this {
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const len = Math.hypot(dx, dy);
    this.center.set((start.x + end.x) * 0.5, (start.y + end.y) * 0.5);
    this.halfHeight = len * 0.5;
    this.radius = radius;
    this.rotation = len > 0 ? Math.atan2(-dx, dy) : 0;
    return this;
  }

  /**
   * Sets this oriented capsule from a segment-based `Capsule2D` `c`.
   * Sets this capsule to empty if `c` is empty.
   */
  fromCapsule(c: ReadonlyCapsule2D): this {
    if (c.radius < 0) {
      return this.makeEmpty();
    }
    return this.fromEndpoints(c.start, c.end, c.radius);
  }

  /** Converts this oriented capsule to a segment-based `Capsule2D` in `out`. */
  toCapsule(out = new Capsule2D()): Capsule2D {
    return OrientedCapsule2D.toCapsule(this, out);
  }

  //////// Metrics & derived geometry

  /** Returns the length of the inner segment (`2 * halfHeight`, or `0` if empty). */
  segmentLength(): number {
    return this.isEmpty() ? 0 : this.halfHeight * 2;
  }

  /** Returns the total tip-to-tip length (`2 * halfHeight + 2 * radius`, or `0` if empty). */
  totalLength(): number {
    return this.isEmpty() ? 0 : (this.halfHeight + this.radius) * 2;
  }

  /** Returns the diameter (`2 * radius`, or `0` if empty). */
  diameter(): number {
    return this.isEmpty() ? 0 : this.radius * 2;
  }

  /** Returns the perimeter (`4 * halfHeight + 2 * π * radius`, or `0` if empty). */
  perimeter(): number {
    return this.isEmpty() ? 0 : 4 * this.halfHeight + TWO_PI * this.radius;
  }

  /** Returns the area (`4 * radius * halfHeight + π * radius^2`, or `0` if empty). */
  area(): number {
    if (this.isEmpty()) {
      return 0;
    }
    return 4 * this.radius * this.halfHeight + Math.PI * this.radius * this.radius;
  }

  /** Writes the unit local `+X` axis `(cos(rotation), sin(rotation))` into `out`. */
  getAxisX(out = new Vec2()): Vec2 {
    return out.set(Math.cos(this.rotation), Math.sin(this.rotation));
  }

  /** Writes the unit local `+Y` spine axis `(-sin(rotation), cos(rotation))` into `out`. */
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

  /** Writes the bottom endpoint `center - axisY * halfHeight` into `out` (`center` if empty). */
  getStart(out = new Vec2()): Vec2 {
    return OrientedCapsule2D.getStart(this, out);
  }

  /** Writes the top endpoint `center + axisY * halfHeight` into `out` (`center` if empty). */
  getEnd(out = new Vec2()): Vec2 {
    return OrientedCapsule2D.getEnd(this, out);
  }

  /** Writes `[start, end]` segment endpoints into `outStart` and `outEnd` (`center` if empty). */
  getEndpoints(outStart = new Vec2(), outEnd = new Vec2()): [Vec2, Vec2] {
    return OrientedCapsule2D.getEndpoints(this, outStart, outEnd);
  }

  /** Writes the exact tight axis-aligned bounding `AABB2D` of this capsule into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return OrientedCapsule2D.getBounds(this, out);
  }

  //////// Transformations (in-place)

  /** Translates `center` by `offset`. No-op if empty. */
  translate(offset: ReadonlyVec2): this {
    if (this.isEmpty()) {
      return this;
    }
    this.center.x += offset.x;
    this.center.y += offset.y;
    return this;
  }

  /** Rotates this capsule counter-clockwise around its `center` by `radians`. No-op if empty. */
  rotate(radians: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.rotation += radians;
    return this;
  }

  /** Scales `halfHeight` and `radius` uniformly by `Math.abs(factor)`. No-op if empty. */
  scale(factor: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const f = Math.abs(factor);
    this.halfHeight *= f;
    this.radius *= f;
    return this;
  }

  /**
   * Expands (or shrinks) `radius` by `delta`, clamping to `0` when shrinking.
   * No-op if empty.
   */
  expandByScalar(delta: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.radius = Math.max(0, this.radius + delta);
    return this;
  }

  /**
   * Transforms this capsule by a 2D TRS transform `t`.
   * Transforms the center and spine axis by `t` and scales `radius` by `max(|scale.x|, |scale.y|)`.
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

    if (sx === sy && sx >= 0) {
      this.halfHeight *= sx;
      this.radius *= sx;
      this.rotation += t.rotation;
      return this;
    }

    const ux = -Math.sin(this.rotation);
    const uy = Math.cos(this.rotation);
    const dirX = m00 * ux + m01 * uy;
    const dirY = m10 * ux + m11 * uy;
    const dirLen = Math.hypot(dirX, dirY);

    this.halfHeight *= dirLen;
    this.rotation = dirLen > 0 ? Math.atan2(-dirX, dirY) : t.rotation;
    this.radius *= Math.max(Math.abs(sx), Math.abs(sy));
    return this;
  }

  /**
   * Transforms this capsule by a 2D affine 3x3 column-major matrix `m`.
   * Transforms the center and spine axis by `m` and scales `radius` by `max(||col0||, ||col1||)`.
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

    const ux = -Math.sin(this.rotation);
    const uy = Math.cos(this.rotation);
    const dirX = m.m00 * ux + m.m01 * uy;
    const dirY = m.m10 * ux + m.m11 * uy;
    const dirLen = Math.hypot(dirX, dirY);

    this.halfHeight *= dirLen;
    this.rotation = dirLen > 0 ? Math.atan2(-dirX, dirY) : 0;

    this.radius *= maxSingularValue2x2(m.m00, m.m01, m.m10, m.m11);
    return this;
  }

  /** Linearly interpolates `center`, `halfHeight`, `radius`, and `rotation` toward `c` by factor `t`. */
  lerp(c: ReadonlyOrientedCapsule2D, t: number): this {
    this.center.x += (c.center.x - this.center.x) * t;
    this.center.y += (c.center.y - this.center.y) * t;
    this.halfHeight += (c.halfHeight - this.halfHeight) * t;
    this.radius += (c.radius - this.radius) * t;
    this.rotation += (c.rotation - this.rotation) * t;
    return this;
  }

  //////// Spatial queries

  /** Transforms a world-space point `p` into this capsule's local space (centered at origin) into `out`. */
  worldToLocal(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OrientedCapsule2D.worldToLocal(this, p, out);
  }

  /** Transforms a local-space point `p` into world space into `out`. */
  localToWorld(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OrientedCapsule2D.localToWorld(this, p, out);
  }

  /** Writes the closest point on the inner segment to `p` into `out` (`center` if empty). */
  closestPointOnSegment(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OrientedCapsule2D.closestPointOnSegment(this, p, out);
  }

  /** Returns `true` if `p` is inside or on the boundary of this capsule (`false` if empty). */
  containsPoint(p: ReadonlyVec2): boolean {
    return OrientedCapsule2D.containsPoint(this, p);
  }

  /**
   * Returns the signed Euclidean distance from this capsule's boundary to `p`:
   * negative inside, `0` on the boundary, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec2): number {
    return OrientedCapsule2D.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this capsule to `p` (`0` if inside or on the boundary,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec2): number {
    return OrientedCapsule2D.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return OrientedCapsule2D.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this capsule into `out`.
   * If `p` is inside or on the boundary, copies `p`; otherwise projects `p` onto the boundary.
   * If empty, writes `center` into `out`.
   */
  clampPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OrientedCapsule2D.clampPoint(this, p, out);
  }

  /** Returns `true` if this capsule intersects `c` (`false` if either is empty). */
  intersects(c: ReadonlyOrientedCapsule2D): boolean {
    return OrientedCapsule2D.intersects(this, c);
  }

  /** Writes the farthest point on this oriented capsule in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    return OrientedCapsule2D.getSupport(this, direction, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this capsule is empty (`radius < 0 || halfHeight < 0`). */
  isEmpty(): boolean {
    return this.radius < 0 || this.halfHeight < 0;
  }

  /** Returns `true` if this capsule strictly equals `c`. */
  equals(c: ReadonlyOrientedCapsule2D): boolean {
    return (
      this.center.x === c.center.x &&
      this.center.y === c.center.y &&
      this.halfHeight === c.halfHeight &&
      this.radius === c.radius &&
      this.rotation === c.rotation
    );
  }

  /** Returns `true` if all properties are within `epsilon` of `c`. */
  approxEquals(c: ReadonlyOrientedCapsule2D, epsilon = OrientedCapsule2D.EPSILON): boolean {
    return (
      Math.abs(this.center.x - c.center.x) <= epsilon &&
      Math.abs(this.center.y - c.center.y) <= epsilon &&
      Math.abs(this.halfHeight - c.halfHeight) <= epsilon &&
      Math.abs(this.radius - c.radius) <= epsilon &&
      Math.abs(this.rotation - c.rotation) <= epsilon
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return (
      this.center.isFinite() &&
      Number.isFinite(this.halfHeight) &&
      Number.isFinite(this.radius) &&
      Number.isFinite(this.rotation)
    );
  }

  toString(): string {
    return `OrientedCapsule2D(center=(${this.center.x}, ${this.center.y}), halfHeight=${this.halfHeight}, radius=${this.radius}, rotation=${this.rotation})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `c` into `out`. */
  static from(c: ReadonlyOrientedCapsule2D, out = new OrientedCapsule2D()): OrientedCapsule2D {
    return out.copy(c);
  }

  /** Creates a capsule from `center`, total tip-to-tip `height`, `radius`, and optional `rotation` into `out`. */
  static fromCenterHeight(
    center: ReadonlyVec2,
    height: number,
    radius: number,
    rotation = 0,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.fromCenterHeight(center, height, radius, rotation);
  }

  /** Creates a capsule from segment endpoints `start`, `end`, and `radius` into `out`. */
  static fromEndpoints(
    start: ReadonlyVec2,
    end: ReadonlyVec2,
    radius: number,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.fromEndpoints(start, end, radius);
  }

  /** Creates an oriented capsule from a segment-based `Capsule2D` `c` into `out`. */
  static fromCapsule(c: ReadonlyCapsule2D, out = new OrientedCapsule2D()): OrientedCapsule2D {
    return out.fromCapsule(c);
  }

  /** Reads `[cx, cy, halfHeight, radius, rotation]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(
    array: ArrayLike<number>,
    offset = 0,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.fromArray(array, offset);
  }

  /** Writes `[cx, cy, halfHeight, radius, rotation]` of `c` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  static toArray(c: ReadonlyOrientedCapsule2D): [number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    c: ReadonlyOrientedCapsule2D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    c: ReadonlyOrientedCapsule2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [c.center.x, c.center.y, c.halfHeight, c.radius, c.rotation];
    }
    out[offset] = c.center.x;
    out[offset + 1] = c.center.y;
    out[offset + 2] = c.halfHeight;
    out[offset + 3] = c.radius;
    out[offset + 4] = c.rotation;
    return out;
  }

  /** Reads `(center.x, center.y, halfHeight, radius, rotation)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    cxs: ArrayLike<number>,
    cys: ArrayLike<number>,
    halfHeights: ArrayLike<number>,
    radii: ArrayLike<number>,
    rotations: ArrayLike<number>,
    index: number,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.fromSoA(cxs, cys, halfHeights, radii, rotations, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `c` by `offset` into `out`. */
  static translate(
    c: ReadonlyOrientedCapsule2D,
    offset: ReadonlyVec2,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.copy(c).translate(offset);
  }

  /** Rotates `c` around its center by `radians` into `out`. */
  static rotate(
    c: ReadonlyOrientedCapsule2D,
    radians: number,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.copy(c).rotate(radians);
  }

  /** Scales `c` uniformly by `Math.abs(factor)` into `out`. */
  static scale(
    c: ReadonlyOrientedCapsule2D,
    factor: number,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.copy(c).scale(factor);
  }

  /** Expands `c`'s radius by `delta` (clamped to `0` when non-empty) into `out`. */
  static expandByScalar(
    c: ReadonlyOrientedCapsule2D,
    delta: number,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.copy(c).expandByScalar(delta);
  }

  /** Transforms `c` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    c: ReadonlyOrientedCapsule2D,
    t: ReadonlyTransform2D,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.copy(c).transformByTransform2D(t);
  }

  /** Transforms `c` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(
    c: ReadonlyOrientedCapsule2D,
    m: ReadonlyMat3,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    return out.copy(c).transformByMat3(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(
    a: ReadonlyOrientedCapsule2D,
    b: ReadonlyOrientedCapsule2D,
    t: number,
    out = new OrientedCapsule2D(),
  ): OrientedCapsule2D {
    const acx = a.center.x;
    const acy = a.center.y;
    const ahh = a.halfHeight;
    const ar = a.radius;
    const arot = a.rotation;
    out.center.x = acx + (b.center.x - acx) * t;
    out.center.y = acy + (b.center.y - acy) * t;
    out.halfHeight = ahh + (b.halfHeight - ahh) * t;
    out.radius = ar + (b.radius - ar) * t;
    out.rotation = arot + (b.rotation - arot) * t;
    return out;
  }

  /** Converts `c` into a segment-based `Capsule2D` in `out`. */
  static toCapsule(c: ReadonlyOrientedCapsule2D, out = new Capsule2D()): Capsule2D {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.makeEmpty();
    }
    const ux = -Math.sin(c.rotation) * c.halfHeight;
    const uy = Math.cos(c.rotation) * c.halfHeight;
    out.start.set(c.center.x - ux, c.center.y - uy);
    out.end.set(c.center.x + ux, c.center.y + uy);
    out.radius = c.radius;
    return out;
  }

  /** Writes the bottom endpoint of `c` into `out` (`center` if empty). */
  static getStart(c: ReadonlyOrientedCapsule2D, out = new Vec2()): Vec2 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(c.center.x, c.center.y);
    }
    const ux = -Math.sin(c.rotation) * c.halfHeight;
    const uy = Math.cos(c.rotation) * c.halfHeight;
    return out.set(c.center.x - ux, c.center.y - uy);
  }

  /** Writes the top endpoint of `c` into `out` (`center` if empty). */
  static getEnd(c: ReadonlyOrientedCapsule2D, out = new Vec2()): Vec2 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(c.center.x, c.center.y);
    }
    const ux = -Math.sin(c.rotation) * c.halfHeight;
    const uy = Math.cos(c.rotation) * c.halfHeight;
    return out.set(c.center.x + ux, c.center.y + uy);
  }

  /** Writes `[start, end]` endpoints of `c` into `outStart` and `outEnd` (`center` if empty). */
  static getEndpoints(
    c: ReadonlyOrientedCapsule2D,
    outStart = new Vec2(),
    outEnd = new Vec2(),
  ): [Vec2, Vec2] {
    if (c.radius < 0 || c.halfHeight < 0) {
      outStart.set(c.center.x, c.center.y);
      outEnd.set(c.center.x, c.center.y);
      return [outStart, outEnd];
    }
    const ux = -Math.sin(c.rotation) * c.halfHeight;
    const uy = Math.cos(c.rotation) * c.halfHeight;
    outStart.set(c.center.x - ux, c.center.y - uy);
    outEnd.set(c.center.x + ux, c.center.y + uy);
    return [outStart, outEnd];
  }

  /** Writes the exact tight axis-aligned bounding `AABB2D` of `c` into `out`. */
  static getBounds(c: ReadonlyOrientedCapsule2D, out = new AABB2D()): AABB2D {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.makeEmpty();
    }
    const halfW = Math.abs(Math.sin(c.rotation)) * c.halfHeight + c.radius;
    const halfH = Math.abs(Math.cos(c.rotation)) * c.halfHeight + c.radius;
    out.min.set(c.center.x - halfW, c.center.y - halfH);
    out.max.set(c.center.x + halfW, c.center.y + halfH);
    return out;
  }

  /** Transforms a world-space point `p` into `c`'s local space into `out`. */
  static worldToLocal(c: ReadonlyOrientedCapsule2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const cos = Math.cos(c.rotation);
    const sin = Math.sin(c.rotation);
    return out.set(dx * cos + dy * sin, -dx * sin + dy * cos);
  }

  /** Transforms a local-space point `p` in `c` into world space into `out`. */
  static localToWorld(c: ReadonlyOrientedCapsule2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    const cos = Math.cos(c.rotation);
    const sin = Math.sin(c.rotation);
    const lx = p.x;
    const ly = p.y;
    return out.set(c.center.x + lx * cos - ly * sin, c.center.y + lx * sin + ly * cos);
  }

  /** Writes the closest point on `c`'s inner segment to `p` into `out` (`center` if empty). */
  static closestPointOnSegment(
    c: ReadonlyOrientedCapsule2D,
    p: ReadonlyVec2,
    out = new Vec2(),
  ): Vec2 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(c.center.x, c.center.y);
    }
    const ux = -Math.sin(c.rotation);
    const uy = Math.cos(c.rotation);
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const proj = Math.max(-c.halfHeight, Math.min(c.halfHeight, dx * ux + dy * uy));
    return out.set(c.center.x + ux * proj, c.center.y + uy * proj);
  }

  /** Clamps `p` to `c` into `out` (`center` if empty). */
  static clampPoint(c: ReadonlyOrientedCapsule2D, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(c.center.x, c.center.y);
    }
    const ux = -Math.sin(c.rotation);
    const uy = Math.cos(c.rotation);
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const proj = Math.max(-c.halfHeight, Math.min(c.halfHeight, dx * ux + dy * uy));
    const sx = c.center.x + ux * proj;
    const sy = c.center.y + uy * proj;
    const ox = p.x - sx;
    const oy = p.y - sy;
    const distSq = ox * ox + oy * oy;
    if (distSq <= c.radius * c.radius) {
      return out.set(p.x, p.y);
    }
    const factor = c.radius / Math.sqrt(distSq);
    return out.set(sx + ox * factor, sy + oy * factor);
  }

  /** Writes the farthest point on `c` in `direction` (convex support point) into `out`. */
  static getSupport(c: ReadonlyOrientedCapsule2D, direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (c.radius < 0 || c.halfHeight < 0) {
      return out.set(0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const ax = -Math.sin(c.rotation);
    const ay = Math.cos(c.rotation);
    const sign = dx * ax + dy * ay >= 0 ? c.halfHeight : -c.halfHeight;
    let px = c.center.x + ax * sign;
    let py = c.center.y + ay * sign;
    const len = Math.hypot(dx, dy);
    if (len > 0) {
      const scale = c.radius / len;
      px += dx * scale;
      py += dy * scale;
    }
    return out.set(px, py);
  }

  //////// Static scalar & query operations

  /** Returns the inner segment length of `c` (`0` if empty). */
  static segmentLength(c: ReadonlyOrientedCapsule2D): number {
    return c.radius < 0 || c.halfHeight < 0 ? 0 : c.halfHeight * 2;
  }

  /** Returns the total tip-to-tip length of `c` (`0` if empty). */
  static totalLength(c: ReadonlyOrientedCapsule2D): number {
    return c.radius < 0 || c.halfHeight < 0 ? 0 : (c.halfHeight + c.radius) * 2;
  }

  /** Returns the diameter of `c` (`0` if empty). */
  static diameter(c: ReadonlyOrientedCapsule2D): number {
    return c.radius < 0 || c.halfHeight < 0 ? 0 : c.radius * 2;
  }

  /** Returns the perimeter of `c` (`0` if empty). */
  static perimeter(c: ReadonlyOrientedCapsule2D): number {
    return c.radius < 0 || c.halfHeight < 0 ? 0 : 4 * c.halfHeight + TWO_PI * c.radius;
  }

  /** Returns the area of `c` (`0` if empty). */
  static area(c: ReadonlyOrientedCapsule2D): number {
    return c.radius < 0 || c.halfHeight < 0
      ? 0
      : 4 * c.radius * c.halfHeight + Math.PI * c.radius * c.radius;
  }

  /** Returns `true` if `c` is empty (`radius < 0 || halfHeight < 0`). */
  static isEmpty(c: ReadonlyOrientedCapsule2D): boolean {
    return c.radius < 0 || c.halfHeight < 0;
  }

  /** Returns `true` if `p` is inside or on the boundary of `c` (`false` if empty). */
  static containsPoint(c: ReadonlyOrientedCapsule2D, p: ReadonlyVec2): boolean {
    if (c.radius < 0 || c.halfHeight < 0) {
      return false;
    }
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const cos = Math.cos(c.rotation);
    const sin = Math.sin(c.rotation);
    const lx = dx * cos + dy * sin;
    const ly = -dx * sin + dy * cos;
    const cy = Math.max(-c.halfHeight, Math.min(c.halfHeight, ly));
    const py = ly - cy;
    return lx * lx + py * py <= c.radius * c.radius;
  }

  /** Returns the signed Euclidean distance from `c`'s boundary to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(c: ReadonlyOrientedCapsule2D, p: ReadonlyVec2): number {
    if (c.radius < 0 || c.halfHeight < 0) {
      return Infinity;
    }
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const cos = Math.cos(c.rotation);
    const sin = Math.sin(c.rotation);
    const lx = dx * cos + dy * sin;
    const ly = -dx * sin + dy * cos;
    const cy = Math.max(-c.halfHeight, Math.min(c.halfHeight, ly));
    return Math.hypot(lx, ly - cy) - c.radius;
  }

  /** Returns the Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(c: ReadonlyOrientedCapsule2D, p: ReadonlyVec2): number {
    if (c.radius < 0 || c.halfHeight < 0) {
      return Infinity;
    }
    return Math.max(0, OrientedCapsule2D.signedDistanceToPoint(c, p));
  }

  /** Returns the squared Euclidean distance from `c` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(c: ReadonlyOrientedCapsule2D, p: ReadonlyVec2): number {
    if (c.radius < 0 || c.halfHeight < 0) {
      return Infinity;
    }
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    const cos = Math.cos(c.rotation);
    const sin = Math.sin(c.rotation);
    const lx = dx * cos + dy * sin;
    const ly = -dx * sin + dy * cos;
    const cy = Math.max(-c.halfHeight, Math.min(c.halfHeight, ly));
    const py = ly - cy;
    const distSq = lx * lx + py * py;
    if (distSq <= c.radius * c.radius) {
      return 0;
    }
    const d = Math.sqrt(distSq) - c.radius;
    return d * d;
  }

  /** Returns `true` if `a` and `b` intersect (`false` if either is empty). */
  static intersects(a: ReadonlyOrientedCapsule2D, b: ReadonlyOrientedCapsule2D): boolean {
    if (a.radius < 0 || a.halfHeight < 0 || b.radius < 0 || b.halfHeight < 0) {
      return false;
    }
    const aux = -Math.sin(a.rotation) * a.halfHeight;
    const auy = Math.cos(a.rotation) * a.halfHeight;
    const bux = -Math.sin(b.rotation) * b.halfHeight;
    const buy = Math.cos(b.rotation) * b.halfHeight;

    const distSq = segmentSegmentDistanceSq2D(
      a.center.x - aux,
      a.center.y - auy,
      a.center.x + aux,
      a.center.y + auy,
      b.center.x - bux,
      b.center.y - buy,
      b.center.x + bux,
      b.center.y + buy,
    );
    const radiusSum = a.radius + b.radius;
    return distSq <= radiusSum * radiusSum;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyOrientedCapsule2D, b: ReadonlyOrientedCapsule2D): boolean {
    return (
      a.center.x === b.center.x &&
      a.center.y === b.center.y &&
      a.halfHeight === b.halfHeight &&
      a.radius === b.radius &&
      a.rotation === b.rotation
    );
  }

  /** Returns `true` if all properties of `a` and `b` are within `epsilon`. */
  static approxEquals(
    a: ReadonlyOrientedCapsule2D,
    b: ReadonlyOrientedCapsule2D,
    epsilon = OrientedCapsule2D.EPSILON,
  ): boolean {
    return (
      Math.abs(a.center.x - b.center.x) <= epsilon &&
      Math.abs(a.center.y - b.center.y) <= epsilon &&
      Math.abs(a.halfHeight - b.halfHeight) <= epsilon &&
      Math.abs(a.radius - b.radius) <= epsilon &&
      Math.abs(a.rotation - b.rotation) <= epsilon
    );
  }
}
