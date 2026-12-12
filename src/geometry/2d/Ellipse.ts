import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import type { ReadonlyCircle } from "./Circle.js";
import type { ReadonlyAABB2D } from "./AABB2D.js";
import { AABB2D } from "./AABB2D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D oriented ellipse-like object with `center`, `radiusX`, `radiusY`, and `rotation`. */
export interface EllipseLike {
  center: Vec2Like;
  radiusX: number;
  radiusY: number;
  rotation: number;
}

/** A read-only 2D oriented ellipse-like object with `center`, `radiusX`, `radiusY`, and `rotation`. */
export interface ReadonlyEllipse {
  readonly center: ReadonlyVec2;
  readonly radiusX: number;
  readonly radiusY: number;
  readonly rotation: number;
}

/**
 * Computes the signed Euclidean distance from an axis-aligned ellipse `(x/rx)^2 + (y/ry)^2 = 1`
 * to `(lx, ly)`. When `out` is provided, writes the closest boundary point `(bx, by)` in local
 * ellipse coordinates into `out`. Zero heap allocations.
 */
function closestPointLocal(
  rx: number,
  ry: number,
  lx: number,
  ly: number,
  out: Vec2 | null,
  unsignedSq = false,
): number {
  const signX = lx < 0 ? -1 : 1;
  const signY = ly < 0 ? -1 : 1;
  const ax = Math.abs(lx);
  const ay = Math.abs(ly);

  let inside = false;
  if (rx > 0 && ry > 0) {
    const nx = ax / rx;
    const ny = ay / ry;
    inside = nx * nx + ny * ny <= 1;
  } else if (rx === 0 && ry === 0) {
    inside = ax === 0 && ay === 0;
  } else if (rx === 0) {
    inside = ax === 0 && ay <= ry;
  } else {
    inside = ay === 0 && ax <= rx;
  }

  if (unsignedSq && inside) {
    return 0;
  }

  const swapped = rx < ry;
  const a = swapped ? ry : rx;
  const b = swapped ? rx : ry;
  const px = swapped ? ay : ax;
  const py = swapped ? ax : ay;

  let qx: number;
  let qy: number;
  if (a === 0) {
    qx = 0;
    qy = 0;
  } else if (b === 0) {
    qx = Math.min(px, a);
    qy = 0;
  } else if (py === 0) {
    const numer = a * px;
    const denom = a * a - b * b;
    if (denom > 0 && numer < denom) {
      const xde = numer / denom;
      qx = a * xde;
      qy = b * Math.sqrt(Math.max(0, 1 - xde * xde));
    } else {
      qx = a;
      qy = 0;
    }
  } else if (px === 0) {
    qx = 0;
    qy = b;
  } else {
    const z0 = px / a;
    const z1 = py / b;
    const g0 = z0 * z0 + z1 * z1 - 1;
    const r = (a * a) / (b * b);

    let sMin = -1 + z1;
    let sMax = g0 < 0 ? 0 : Math.hypot(r * z0, z1) - 1;
    let s = 0;

    for (let i = 0; i < 64; i++) {
      s = 0.5 * (sMin + sMax);
      if (s === sMin || s === sMax) {
        break;
      }
      const ratio0 = (r * z0) / (s + r);
      const ratio1 = z1 / (s + 1);
      const g = ratio0 * ratio0 + ratio1 * ratio1 - 1;
      if (g > 0) {
        sMin = s;
      } else if (g < 0) {
        sMax = s;
      } else {
        break;
      }
    }
    qx = (r * px) / (s + r);
    qy = py / (s + 1);
  }

  const bx = (swapped ? qy : qx) * signX;
  const by = (swapped ? qx : qy) * signY;
  if (out !== null) {
    out.set(bx, by);
  }
  if (unsignedSq) {
    const odx = lx - bx;
    const ody = ly - by;
    return odx * odx + ody * ody;
  }
  const dist = Math.hypot(lx - bx, ly - by);
  return inside ? (dist === 0 ? 0 : -dist) : dist;
}

/**
 * 2D oriented ellipse defined by `center`, semi-axes `radiusX` and `radiusY`, and `rotation` (radians, CCW).
 *
 * A negative `radiusX` or `radiusY` represents an empty ellipse (see `makeEmpty()` / `isEmpty()`).
 */
export class Ellipse implements EllipseLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 5;

  /** Frozen zero-size ellipse at the origin (`center = (0, 0)`, `radiusX = 0`, `radiusY = 0`, `rotation = 0`). */
  static readonly ZERO: ReadonlyEllipse = /* @__PURE__ */ (() => {
    const e = new Ellipse();
    Object.freeze(e.center);
    return Object.freeze(e);
  })();

  /** Frozen unit ellipse (unit circle) at the origin (`center = (0, 0)`, `radiusX = 1`, `radiusY = 1`, `rotation = 0`). */
  static readonly UNIT: ReadonlyEllipse = /* @__PURE__ */ (() => {
    const e = new Ellipse(undefined, 1, 1, 0);
    Object.freeze(e.center);
    return Object.freeze(e);
  })();

  //////// Properties

  readonly center: Vec2;
  radiusX: number;
  radiusY: number;
  rotation: number;

  //////// Constructor

  /**
   * Creates a new 2D oriented ellipse.
   * Defaults to `center = (0, 0)`, `radiusX = 0`, `radiusY = 0`, and `rotation = 0`.
   */
  constructor(center?: ReadonlyVec2, radiusX = 0, radiusY = 0, rotation = 0) {
    this.center = center ? new Vec2(center.x, center.y) : new Vec2(0, 0);
    this.radiusX = radiusX;
    this.radiusY = radiusY;
    this.rotation = rotation;
  }

  //////// Public methods

  /** Sets `center`, `radiusX`, `radiusY`, and `rotation`. */
  set(center: ReadonlyVec2, radiusX: number, radiusY: number, rotation = 0): this {
    this.center.set(center.x, center.y);
    this.radiusX = radiusX;
    this.radiusY = radiusY;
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

  /** Sets the semi-axes `radiusX` and `radiusY`. */
  setRadii(radiusX: number, radiusY: number): this {
    this.radiusX = radiusX;
    this.radiusY = radiusY;
    return this;
  }

  /** Sets the rotation angle in radians (counter-clockwise). */
  setRotation(rotation: number): this {
    this.rotation = rotation;
    return this;
  }

  /** Resets this ellipse to `center = (0, 0)`, `radiusX = 0`, `radiusY = 0`, and `rotation = 0`. */
  zero(): this {
    this.center.set(0, 0);
    this.radiusX = 0;
    this.radiusY = 0;
    this.rotation = 0;
    return this;
  }

  /** Resets this ellipse to the empty state (`center = (0, 0)`, `radiusX = -1`, `radiusY = -1`, `rotation = 0`). */
  makeEmpty(): this {
    this.center.set(0, 0);
    this.radiusX = -1;
    this.radiusY = -1;
    this.rotation = 0;
    return this;
  }

  /** Copies `center`, `radiusX`, `radiusY`, and `rotation` from `e`. */
  copy(e: ReadonlyEllipse): this {
    this.center.set(e.center.x, e.center.y);
    this.radiusX = e.radiusX;
    this.radiusY = e.radiusY;
    this.rotation = e.rotation;
    return this;
  }

  /** Returns a new `Ellipse` with the same properties. */
  clone(): Ellipse {
    return new Ellipse(this.center, this.radiusX, this.radiusY, this.rotation);
  }

  /** Reads `[cx, cy, radiusX, radiusY, rotation]` from an interleaved array/TypedArray starting at `offset`. */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.center.set(array[offset], array[offset + 1]);
    this.radiusX = array[offset + 2];
    this.radiusY = array[offset + 3];
    this.rotation = array[offset + 4];
    return this;
  }

  /** Writes `[cx, cy, radiusX, radiusY, rotation]` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  toArray(): [number, number, number, number, number];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [this.center.x, this.center.y, this.radiusX, this.radiusY, this.rotation];
    }
    out[offset] = this.center.x;
    out[offset + 1] = this.center.y;
    out[offset + 2] = this.radiusX;
    out[offset + 3] = this.radiusY;
    out[offset + 4] = this.rotation;
    return out;
  }

  /** Reads `(center.x, center.y, radiusX, radiusY, rotation)` from separate SoA buffers at `index`. */
  fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    radiiX: ArrayLike<number>,
    radiiY: ArrayLike<number>,
    rotations: ArrayLike<number>,
    index: number,
  ): this {
    this.center.set(xs[index], ys[index]);
    this.radiusX = radiiX[index];
    this.radiusY = radiiY[index];
    this.rotation = rotations[index];
    return this;
  }

  /** Writes `(center.x, center.y, radiusX, radiusY, rotation)` into separate SoA buffers at `index`. */
  toSoA(
    xs: MutableArrayLike<number>,
    ys: MutableArrayLike<number>,
    radiiX: MutableArrayLike<number>,
    radiiY: MutableArrayLike<number>,
    rotations: MutableArrayLike<number>,
    index: number,
  ): this {
    xs[index] = this.center.x;
    ys[index] = this.center.y;
    radiiX[index] = this.radiusX;
    radiiY[index] = this.radiusY;
    rotations[index] = this.rotation;
    return this;
  }

  //////// Construction helpers

  /** Sets this ellipse from a circle `c` (`rotation = 0`). */
  fromCircle(c: ReadonlyCircle): this {
    if (c.radius < 0) {
      return this.makeEmpty();
    }
    this.center.set(c.center.x, c.center.y);
    this.radiusX = c.radius;
    this.radiusY = c.radius;
    this.rotation = 0;
    return this;
  }

  /** Sets this ellipse to the ellipse inscribed in axis-aligned `AABB2D` `b` (`rotation = 0`). */
  fromAABB(b: ReadonlyAABB2D): this {
    if (b.max.x < b.min.x || b.max.y < b.min.y) {
      return this.makeEmpty();
    }
    this.center.set((b.min.x + b.max.x) * 0.5, (b.min.y + b.max.y) * 0.5);
    this.radiusX = (b.max.x - b.min.x) * 0.5;
    this.radiusY = (b.max.y - b.min.y) * 0.5;
    this.rotation = 0;
    return this;
  }

  //////// Metrics & derived geometry

  /** Returns the semi-major axis `max(radiusX, radiusY)` (`0` if empty). */
  majorRadius(): number {
    return this.isEmpty() ? 0 : Math.max(this.radiusX, this.radiusY);
  }

  /** Returns the semi-minor axis `min(radiusX, radiusY)` (`0` if empty). */
  minorRadius(): number {
    return this.isEmpty() ? 0 : Math.min(this.radiusX, this.radiusY);
  }

  /** Returns the area `π * radiusX * radiusY` (`0` if empty). */
  area(): number {
    return this.isEmpty() ? 0 : Math.PI * this.radiusX * this.radiusY;
  }

  /**
   * Returns the circumference using Ramanujan's second approximation (`0` if empty).
   * Exact for circles and accurate to ~1e-10 for typical eccentricities.
   */
  circumference(): number {
    return Ellipse.circumference(this);
  }

  /**
   * Returns the eccentricity `sqrt(1 - (b/a)^2)` in `[0, 1]` (`0` for circles, empty, or zero-size).
   */
  eccentricity(): number {
    if (this.isEmpty()) {
      return 0;
    }
    const a = Math.max(this.radiusX, this.radiusY);
    const b = Math.min(this.radiusX, this.radiusY);
    if (a === 0) {
      return 0;
    }
    const ratio = b / a;
    return Math.sqrt(Math.max(0, 1 - ratio * ratio));
  }

  /** Writes the two foci of this ellipse into `outA` and `outB`. */
  getFoci(outA = new Vec2(), outB = new Vec2()): [Vec2, Vec2] {
    if (this.isEmpty()) {
      outA.copy(this.center);
      outB.copy(this.center);
      return [outA, outB];
    }
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    if (this.radiusX >= this.radiusY) {
      const f = Math.sqrt(Math.max(0, this.radiusX * this.radiusX - this.radiusY * this.radiusY));
      outA.set(this.center.x - c * f, this.center.y - s * f);
      outB.set(this.center.x + c * f, this.center.y + s * f);
    } else {
      const f = Math.sqrt(Math.max(0, this.radiusY * this.radiusY - this.radiusX * this.radiusX));
      outA.set(this.center.x + s * f, this.center.y - c * f);
      outB.set(this.center.x - s * f, this.center.y + c * f);
    }
    return [outA, outB];
  }

  /**
   * Writes the point on this ellipse's perimeter at parametric angle `radians` (CCW from local `+X`)
   * into `out`. If empty, writes `center`.
   */
  pointAtAngle(radians: number, out = new Vec2()): Vec2 {
    return Ellipse.pointAtAngle(this, radians, out);
  }

  /** Writes the exact tight axis-aligned bounding `AABB2D` of this ellipse into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return Ellipse.getBounds(this, out);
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

  /** Rotates this ellipse counter-clockwise around its `center` by `radians`. No-op if empty. */
  rotate(radians: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.rotation += radians;
    return this;
  }

  /** Scales `radiusX` and `radiusY` uniformly by `Math.abs(factor)`. No-op if empty. */
  scale(factor: number): this {
    if (this.isEmpty()) {
      return this;
    }
    const f = Math.abs(factor);
    this.radiusX *= f;
    this.radiusY *= f;
    return this;
  }

  /** Scales `radiusX` by `|v.x|` and `radiusY` by `|v.y|` in local axes. No-op if empty. */
  scaleBy(v: ReadonlyVec2): this {
    if (this.isEmpty()) {
      return this;
    }
    this.radiusX *= Math.abs(v.x);
    this.radiusY *= Math.abs(v.y);
    return this;
  }

  /**
   * Expands (or shrinks) `radiusX` and `radiusY` by `delta`, clamping to `0` when shrinking.
   * No-op if empty.
   */
  expandByScalar(delta: number): this {
    if (this.isEmpty()) {
      return this;
    }
    this.radiusX = Math.max(0, this.radiusX + delta);
    this.radiusY = Math.max(0, this.radiusY + delta);
    return this;
  }

  /**
   * Transforms this ellipse by a 2D TRS transform `t`.
   * Exact for arbitrary rotation and non-uniform scaling. No-op if empty.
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
      this.radiusX *= f;
      this.radiusY *= f;
      if (sx * sy < 0) {
        this.rotation = -this.rotation + t.rotation;
      } else {
        this.rotation += t.rotation;
      }
      return this;
    }

    const ce = Math.cos(this.rotation);
    const se = Math.sin(this.rotation);
    const ux = (m00 * ce + m01 * se) * this.radiusX;
    const uy = (m10 * ce + m11 * se) * this.radiusX;
    const vx = (-m00 * se + m01 * ce) * this.radiusY;
    const vy = (-m10 * se + m11 * ce) * this.radiusY;

    const p = ux * ux + vx * vx;
    const q = uy * uy + vy * vy;
    const k = ux * uy + vx * vy;
    const avg = 0.5 * (p + q);
    const diff = 0.5 * (p - q);
    const disc = Math.hypot(diff, k);

    this.radiusX = Math.sqrt(Math.max(0, avg + disc));
    this.radiusY = Math.sqrt(Math.max(0, avg - disc));
    this.rotation = disc > 0 ? 0.5 * Math.atan2(2 * k, p - q) : 0;
    return this;
  }

  /**
   * Transforms this ellipse by a 2D affine 3x3 column-major matrix `m`.
   * Computes the exact transformed ellipse axes and orientation. No-op if empty.
   */
  transformByMat3(m: ReadonlyMat3): this {
    if (this.isEmpty()) {
      return this;
    }
    const cx = this.center.x;
    const cy = this.center.y;
    this.center.x = m.m00 * cx + m.m01 * cy + m.m02;
    this.center.y = m.m10 * cx + m.m11 * cy + m.m12;

    const ce = Math.cos(this.rotation);
    const se = Math.sin(this.rotation);
    const ux = (m.m00 * ce + m.m01 * se) * this.radiusX;
    const uy = (m.m10 * ce + m.m11 * se) * this.radiusX;
    const vx = (-m.m00 * se + m.m01 * ce) * this.radiusY;
    const vy = (-m.m10 * se + m.m11 * ce) * this.radiusY;

    const p = ux * ux + vx * vx;
    const q = uy * uy + vy * vy;
    const k = ux * uy + vx * vy;
    const avg = 0.5 * (p + q);
    const diff = 0.5 * (p - q);
    const disc = Math.hypot(diff, k);

    this.radiusX = Math.sqrt(Math.max(0, avg + disc));
    this.radiusY = Math.sqrt(Math.max(0, avg - disc));
    this.rotation = disc > 0 ? 0.5 * Math.atan2(2 * k, p - q) : 0;
    return this;
  }

  /** Linearly interpolates `center`, `radiusX`, `radiusY`, and `rotation` toward `e` by factor `t`. */
  lerp(e: ReadonlyEllipse, t: number): this {
    this.center.x += (e.center.x - this.center.x) * t;
    this.center.y += (e.center.y - this.center.y) * t;
    this.radiusX += (e.radiusX - this.radiusX) * t;
    this.radiusY += (e.radiusY - this.radiusY) * t;
    this.rotation += (e.rotation - this.rotation) * t;
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the signed Euclidean distance from this ellipse's boundary to `p`:
   * negative inside, `0` on the boundary, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec2): number {
    return Ellipse.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this ellipse to `p` (`0` if inside or on the boundary,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec2): number {
    return Ellipse.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return Ellipse.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this ellipse into `out`.
   * If `p` is inside or on the boundary, copies `p`; otherwise projects `p` onto the perimeter.
   * If empty, writes `center` into `out`.
   */
  clampPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Ellipse.clampPoint(this, p, out);
  }

  /** Writes the farthest point on this ellipse in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Ellipse.getSupport(this, direction, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this ellipse is empty (`radiusX < 0 || radiusY < 0`). */
  isEmpty(): boolean {
    return this.radiusX < 0 || this.radiusY < 0;
  }

  /** Returns `true` if this ellipse strictly equals `e`. */
  equals(e: ReadonlyEllipse): boolean {
    return (
      this.center.x === e.center.x &&
      this.center.y === e.center.y &&
      this.radiusX === e.radiusX &&
      this.radiusY === e.radiusY &&
      this.rotation === e.rotation
    );
  }

  /** Returns `true` if all properties are within `epsilon` of `e`. */
  approxEquals(e: ReadonlyEllipse, epsilon = Ellipse.EPSILON): boolean {
    return (
      Math.abs(this.center.x - e.center.x) <= epsilon &&
      Math.abs(this.center.y - e.center.y) <= epsilon &&
      Math.abs(this.radiusX - e.radiusX) <= epsilon &&
      Math.abs(this.radiusY - e.radiusY) <= epsilon &&
      Math.abs(this.rotation - e.rotation) <= epsilon
    );
  }

  /** Returns `true` if all components are finite numbers. */
  isFinite(): boolean {
    return (
      this.center.isFinite() &&
      Number.isFinite(this.radiusX) &&
      Number.isFinite(this.radiusY) &&
      Number.isFinite(this.rotation)
    );
  }

  toString(): string {
    return `Ellipse(center=(${this.center.x}, ${this.center.y}), radiusX=${this.radiusX}, radiusY=${this.radiusY}, rotation=${this.rotation})`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `e` into `out`. */
  static from(e: ReadonlyEllipse, out = new Ellipse()): Ellipse {
    return out.copy(e);
  }

  /** Creates an ellipse from circle `c` into `out`. */
  static fromCircle(c: ReadonlyCircle, out = new Ellipse()): Ellipse {
    return out.fromCircle(c);
  }

  /** Creates an ellipse inscribed in `AABB2D` `b` into `out`. */
  static fromAABB(b: ReadonlyAABB2D, out = new Ellipse()): Ellipse {
    return out.fromAABB(b);
  }

  /** Reads `[cx, cy, radiusX, radiusY, rotation]` from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Ellipse()): Ellipse {
    return out.fromArray(array, offset);
  }

  /** Writes `[cx, cy, radiusX, radiusY, rotation]` of `e` into an interleaved array/TypedArray starting at `offset`, or returns a new 5-element tuple. */
  static toArray(e: ReadonlyEllipse): [number, number, number, number, number];
  static toArray<T extends MutableArrayLike<number>>(
    e: ReadonlyEllipse,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    e: ReadonlyEllipse,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    if (out === undefined) {
      return [e.center.x, e.center.y, e.radiusX, e.radiusY, e.rotation];
    }
    out[offset] = e.center.x;
    out[offset + 1] = e.center.y;
    out[offset + 2] = e.radiusX;
    out[offset + 3] = e.radiusY;
    out[offset + 4] = e.rotation;
    return out;
  }

  /** Reads `(center.x, center.y, radiusX, radiusY, rotation)` from separate SoA buffers at `index` into `out`. */
  static fromSoA(
    xs: ArrayLike<number>,
    ys: ArrayLike<number>,
    radiiX: ArrayLike<number>,
    radiiY: ArrayLike<number>,
    rotations: ArrayLike<number>,
    index: number,
    out = new Ellipse(),
  ): Ellipse {
    return out.fromSoA(xs, ys, radiiX, radiiY, rotations, index);
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `e` by `offset` into `out`. */
  static translate(e: ReadonlyEllipse, offset: ReadonlyVec2, out = new Ellipse()): Ellipse {
    return out.copy(e).translate(offset);
  }

  /** Rotates `e` around its center by `radians` into `out`. */
  static rotate(e: ReadonlyEllipse, radians: number, out = new Ellipse()): Ellipse {
    return out.copy(e).rotate(radians);
  }

  /** Scales `e` uniformly by `Math.abs(factor)` into `out`. */
  static scale(e: ReadonlyEllipse, factor: number, out = new Ellipse()): Ellipse {
    return out.copy(e).scale(factor);
  }

  /** Scales `e`'s local radii by `(|v.x|, |v.y|)` into `out`. */
  static scaleBy(e: ReadonlyEllipse, v: ReadonlyVec2, out = new Ellipse()): Ellipse {
    return out.copy(e).scaleBy(v);
  }

  /** Expands `e`'s radii by `delta` into `out`. */
  static expandByScalar(e: ReadonlyEllipse, delta: number, out = new Ellipse()): Ellipse {
    return out.copy(e).expandByScalar(delta);
  }

  /** Transforms `e` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    e: ReadonlyEllipse,
    t: ReadonlyTransform2D,
    out = new Ellipse(),
  ): Ellipse {
    return out.copy(e).transformByTransform2D(t);
  }

  /** Transforms `e` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(e: ReadonlyEllipse, m: ReadonlyMat3, out = new Ellipse()): Ellipse {
    return out.copy(e).transformByMat3(m);
  }

  /** Linearly interpolates between `a` and `b` by factor `t` into `out`. */
  static lerp(a: ReadonlyEllipse, b: ReadonlyEllipse, t: number, out = new Ellipse()): Ellipse {
    const ax = a.center.x;
    const ay = a.center.y;
    const arx = a.radiusX;
    const ary = a.radiusY;
    const arot = a.rotation;
    out.center.x = ax + (b.center.x - ax) * t;
    out.center.y = ay + (b.center.y - ay) * t;
    out.radiusX = arx + (b.radiusX - arx) * t;
    out.radiusY = ary + (b.radiusY - ary) * t;
    out.rotation = arot + (b.rotation - arot) * t;
    return out;
  }

  /** Writes the point on `e`'s perimeter at parametric angle `radians` into `out`. */
  static pointAtAngle(e: ReadonlyEllipse, radians: number, out = new Vec2()): Vec2 {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return out.set(e.center.x, e.center.y);
    }
    const lx = Math.cos(radians) * e.radiusX;
    const ly = Math.sin(radians) * e.radiusY;
    const c = Math.cos(e.rotation);
    const s = Math.sin(e.rotation);
    return out.set(e.center.x + lx * c - ly * s, e.center.y + lx * s + ly * c);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of `e` into `out`. */
  static getBounds(e: ReadonlyEllipse, out = new AABB2D()): AABB2D {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return out.makeEmpty();
    }
    const c = Math.cos(e.rotation);
    const s = Math.sin(e.rotation);
    const halfW = Math.hypot(e.radiusX * c, e.radiusY * s);
    const halfH = Math.hypot(e.radiusX * s, e.radiusY * c);
    out.min.set(e.center.x - halfW, e.center.y - halfH);
    out.max.set(e.center.x + halfW, e.center.y + halfH);
    return out;
  }

  /** Clamps `p` to `e` into `out`. */
  static clampPoint(e: ReadonlyEllipse, p: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return out.set(e.center.x, e.center.y);
    }
    const dx = p.x - e.center.x;
    const dy = p.y - e.center.y;
    const c = Math.cos(e.rotation);
    const s = Math.sin(e.rotation);
    const lx = dx * c + dy * s;
    const ly = -dx * s + dy * c;
    const sd = closestPointLocal(e.radiusX, e.radiusY, lx, ly, out);
    if (sd <= 0) {
      return out.set(p.x, p.y);
    }
    const bx = out.x;
    const by = out.y;
    return out.set(e.center.x + bx * c - by * s, e.center.y + bx * s + by * c);
  }

  /** Writes the farthest point on `e` in `direction` (convex support point) into `out`. */
  static getSupport(e: ReadonlyEllipse, direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return out.set(0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    const c = Math.cos(e.rotation);
    const s = Math.sin(e.rotation);
    // Direction in local ellipse space
    const lx = dx * c + dy * s;
    const ly = -dx * s + dy * c;
    const sx = e.radiusX * lx;
    const sy = e.radiusY * ly;
    const denom = Math.hypot(sx, sy);
    if (denom === 0) {
      return out.set(e.center.x, e.center.y);
    }
    const inv = 1 / denom;
    const px = e.radiusX * sx * inv;
    const py = e.radiusY * sy * inv;
    return out.set(e.center.x + c * px - s * py, e.center.y + s * px + c * py);
  }

  //////// Static scalar & query operations

  /** Returns the area of `e` (`0` if empty). */
  static area(e: ReadonlyEllipse): number {
    return e.radiusX < 0 || e.radiusY < 0 ? 0 : Math.PI * e.radiusX * e.radiusY;
  }

  /** Returns the circumference of `e` using Ramanujan's second approximation (`0` if empty). */
  static circumference(e: ReadonlyEllipse): number {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return 0;
    }
    const sum = e.radiusX + e.radiusY;
    if (sum === 0) {
      return 0;
    }
    const diff = e.radiusX - e.radiusY;
    const h = (diff * diff) / (sum * sum);
    return Math.PI * sum * (1 + (3 * h) / (10 + Math.sqrt(4 - 3 * h)));
  }

  /** Returns `true` if `e` is empty (`radiusX < 0 || radiusY < 0`). */
  static isEmpty(e: ReadonlyEllipse): boolean {
    return e.radiusX < 0 || e.radiusY < 0;
  }

  /** Returns the signed Euclidean distance from `e`'s boundary to `p` (`Infinity` if empty). */
  static signedDistanceToPoint(e: ReadonlyEllipse, p: ReadonlyVec2): number {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return Infinity;
    }
    const dx = p.x - e.center.x;
    const dy = p.y - e.center.y;
    const c = Math.cos(e.rotation);
    const s = Math.sin(e.rotation);
    const lx = dx * c + dy * s;
    const ly = -dx * s + dy * c;
    return closestPointLocal(e.radiusX, e.radiusY, lx, ly, null);
  }

  /** Returns the Euclidean distance from `e` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(e: ReadonlyEllipse, p: ReadonlyVec2): number {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return Infinity;
    }
    return Math.max(0, Ellipse.signedDistanceToPoint(e, p));
  }

  /** Returns the squared Euclidean distance from `e` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(e: ReadonlyEllipse, p: ReadonlyVec2): number {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return Infinity;
    }
    const dx = p.x - e.center.x;
    const dy = p.y - e.center.y;
    const c = Math.cos(e.rotation);
    const s = Math.sin(e.rotation);
    const lx = dx * c + dy * s;
    const ly = -dx * s + dy * c;
    return closestPointLocal(e.radiusX, e.radiusY, lx, ly, null, true);
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyEllipse, b: ReadonlyEllipse): boolean {
    return (
      a.center.x === b.center.x &&
      a.center.y === b.center.y &&
      a.radiusX === b.radiusX &&
      a.radiusY === b.radiusY &&
      a.rotation === b.rotation
    );
  }

  /** Returns `true` if all properties of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyEllipse, b: ReadonlyEllipse, epsilon = Ellipse.EPSILON): boolean {
    return (
      Math.abs(a.center.x - b.center.x) <= epsilon &&
      Math.abs(a.center.y - b.center.y) <= epsilon &&
      Math.abs(a.radiusX - b.radiusX) <= epsilon &&
      Math.abs(a.radiusY - b.radiusY) <= epsilon &&
      Math.abs(a.rotation - b.rotation) <= epsilon
    );
  }
}
