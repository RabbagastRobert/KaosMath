import type { MutableArrayLike } from "../core/types.js";
import { EPSILON } from "../core/scalar.js";
import { AABB2D } from "../geometry/2d/AABB2D.js";
import { Segment2D } from "../geometry/2d/Segment2D.js";
import type { ReadonlyMat3 } from "../linear/Mat3.js";
import type { ReadonlyVec2, Vec2Like } from "../linear/Vec2.js";
import { Vec2 } from "../linear/Vec2.js";
import type { ReadonlyTransform2D } from "../transform/Transform2D.js";

/** A mutable 2D polyline-like object with ordered `points` and a `closed` loop flag. */
export interface Polyline2DLike {
  points: Vec2Like[];
  closed: boolean;
}

/** A read-only 2D polyline-like object with ordered `points` and a `closed` loop flag. */
export interface ReadonlyPolyline2D {
  readonly points: readonly ReadonlyVec2[];
  readonly closed: boolean;
}

const GEOM_EPS = 1e-12;

function getSegmentCount(points: readonly ReadonlyVec2[], closed: boolean): number {
  const n = points.length;
  if (n < 2) {
    return 0;
  }
  return closed ? n : n - 1;
}

function buildArcLengths2D(points: readonly ReadonlyVec2[], closed: boolean): Float64Array {
  const segCount = getSegmentCount(points, closed);
  const table = new Float64Array(segCount + 1);
  const n = points.length;
  let total = 0;
  for (let i = 0; i < segCount; i++) {
    const a = points[i];
    const b = points[(i + 1) % n];
    total += Math.hypot(b.x - a.x, b.y - a.y);
    table[i + 1] = total;
  }
  return table;
}

/** Binary searches cumulative table `[0, l1, ..., L]` for segment index `i` with `table[i] <= s <= table[i + 1]`. */
function findArcLengthSegment(table: Float64Array, segCount: number, s: number): number {
  let lo = 0;
  let hi = segCount - 1;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (table[mid + 1] < s) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  return lo;
}

function rdpMark2D(
  points: readonly ReadonlyVec2[],
  start: number,
  end: number,
  tolSq: number,
  keep: Uint8Array,
): void {
  if (end <= start + 1) {
    return;
  }
  const ax = points[start].x;
  const ay = points[start].y;
  const bx = points[end].x;
  const by = points[end].y;
  const dx = bx - ax;
  const dy = by - ay;
  const lenSq = dx * dx + dy * dy;

  let maxDistSq = -1;
  let farthest = -1;

  for (let i = start + 1; i < end; i++) {
    const px = points[i].x;
    const py = points[i].y;
    let distSq: number;
    if (lenSq <= GEOM_EPS * GEOM_EPS) {
      const ex = px - ax;
      const ey = py - ay;
      distSq = ex * ex + ey * ey;
    } else {
      const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / lenSq));
      const ex = px - (ax + dx * t);
      const ey = py - (ay + dy * t);
      distSq = ex * ex + ey * ey;
    }
    if (distSq > maxDistSq) {
      maxDistSq = distSq;
      farthest = i;
    }
  }

  if (farthest >= 0 && maxDistSq > tolSq) {
    keep[farthest] = 1;
    rdpMark2D(points, start, farthest, tolSq, keep);
    rdpMark2D(points, farthest, end, tolSq, keep);
  }
}

/**
 * 2D piecewise linear path (`Polyline2D`) defined by an ordered list of `points`
 * and an optional `closed` loop flag, with cached `O(log N)` arc-length lookup.
 *
 * Parameter `t` in `[0, 1]` maps uniformly across segments; arc-length methods
 * (`atArcLength`, `atNormalizedArcLength`, `arcLengthToParameter`) sample by exact distance.
 */
export class Polyline2D implements Polyline2DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;

  /** Frozen empty open polyline (`points = []`, `closed = false`). */
  static readonly EMPTY: ReadonlyPolyline2D = /* @__PURE__ */ (() => {
    const p = new Polyline2D();
    Object.freeze(p.points);
    return Object.freeze(p);
  })();

  //////// Properties

  points: Vec2[];
  closed: boolean;

  private arcLengthsCache: Float64Array | null = null;

  //////// Constructor

  /**
   * Creates a new 2D polyline by deep-copying `points`.
   * Defaults to an empty open polyline (`points = []`, `closed = false`).
   */
  constructor(points?: ArrayLike<ReadonlyVec2>, closed = false) {
    this.points = [];
    this.closed = closed;
    if (points) {
      for (let i = 0; i < points.length; i++) {
        const v = points[i];
        this.points.push(new Vec2(v.x, v.y));
      }
    }
  }

  //////// Public mutators

  /** Replaces `points` with deep copies and optionally updates `closed`. */
  set(points: ArrayLike<ReadonlyVec2>, closed?: boolean): this {
    const len = points.length;
    this.points.length = len;
    for (let i = 0; i < len; i++) {
      const v = points[i];
      if (this.points[i]) {
        this.points[i].set(v.x, v.y);
      } else {
        this.points[i] = new Vec2(v.x, v.y);
      }
    }
    if (closed !== undefined) {
      this.closed = closed;
    }
    this.arcLengthsCache = null;
    return this;
  }

  /** Sets whether this polyline forms a closed loop. */
  setClosed(closed: boolean): this {
    if (this.closed !== closed) {
      this.closed = closed;
      this.arcLengthsCache = null;
    }
    return this;
  }

  /** Appends a copy of `p` to the end of this polyline. */
  addPoint(p: ReadonlyVec2): this {
    this.points.push(new Vec2(p.x, p.y));
    this.arcLengthsCache = null;
    return this;
  }

  /** Updates the `index`-th point in place to `p`. */
  setPoint(index: number, p: ReadonlyVec2): this {
    if (index >= 0 && index < this.points.length) {
      this.points[index].set(p.x, p.y);
      this.arcLengthsCache = null;
    }
    return this;
  }

  /** Inserts a copy of `p` at `index`. */
  insertPoint(index: number, p: ReadonlyVec2): this {
    const idx = Math.max(0, Math.min(this.points.length, Math.floor(index)));
    this.points.splice(idx, 0, new Vec2(p.x, p.y));
    this.arcLengthsCache = null;
    return this;
  }

  /** Removes the point at `index`. */
  removePoint(index: number): this {
    if (index >= 0 && index < this.points.length) {
      this.points.splice(index, 1);
      this.arcLengthsCache = null;
    }
    return this;
  }

  /** Removes all points and resets `closed` to `false`. */
  clear(): this {
    this.points.length = 0;
    this.closed = false;
    this.arcLengthsCache = null;
    return this;
  }

  /** Alias for `clear()`. */
  makeEmpty(): this {
    return this.clear();
  }

  /**
   * Invalidates the cached cumulative arc-length table.
   * Call this if you mutate `points[i].x` / `points[i].y` directly without using mutator methods.
   */
  invalidateArcLengthCache(): this {
    this.arcLengthsCache = null;
    return this;
  }

  /** Copies `points` and `closed` from `p`. */
  copy(p: ReadonlyPolyline2D): this {
    return this.set(p.points, p.closed);
  }

  /** Returns a deep-copied `Polyline2D`. */
  clone(): Polyline2D {
    return new Polyline2D(this.points, this.closed);
  }

  /**
   * Reads `count` 2D points (`[x0, y0, x1, y1, ...]`) from an interleaved array/TypedArray
   * starting at `offset`.
   */
  fromArray(array: ArrayLike<number>, offset = 0, count?: number, closed = false): this {
    const avail = Math.max(0, Math.floor((array.length - offset) / 2));
    const numPts = count === undefined ? avail : Math.max(0, Math.min(count, avail));
    this.points.length = numPts;
    for (let i = 0; i < numPts; i++) {
      const idx = offset + i * 2;
      if (this.points[i]) {
        this.points[i].set(array[idx], array[idx + 1]);
      } else {
        this.points[i] = new Vec2(array[idx], array[idx + 1]);
      }
    }
    this.closed = closed;
    this.arcLengthsCache = null;
    return this;
  }

  /** Writes `[x0, y0, x1, y1, ...]` into `out` starting at `offset`, or returns a new flat `number[]`. */
  toArray(): number[];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    const n = this.points.length;
    if (out === undefined) {
      const result: number[] = [];
      for (let i = 0; i < n; i++) {
        result.push(this.points[i].x, this.points[i].y);
      }
      return result;
    }
    for (let i = 0; i < n; i++) {
      const idx = offset + i * 2;
      out[idx] = this.points[i].x;
      out[idx + 1] = this.points[i].y;
    }
    return out;
  }

  //////// Topology & inspection

  /** Returns the number of points in this polyline. */
  pointCount(): number {
    return this.points.length;
  }

  /** Returns the number of line segments (`0` if fewer than 2 points; `n` when closed, `n - 1` when open). */
  segmentCount(): number {
    return getSegmentCount(this.points, this.closed);
  }

  /** Returns `true` if this polyline has no points. */
  isEmpty(): boolean {
    return this.points.length === 0;
  }

  /** Writes the `index`-th point into `out` (`(0, 0)` if out of bounds). */
  getPoint(index: number, out = new Vec2()): Vec2 {
    if (index < 0 || index >= this.points.length) {
      return out.set(0, 0);
    }
    const p = this.points[index];
    return out.set(p.x, p.y);
  }

  /** Writes the `segmentIndex`-th line segment into `out`. */
  getSegment(segmentIndex: number, out = new Segment2D()): Segment2D {
    return Polyline2D.getSegment(this, segmentIndex, out);
  }

  /**
   * Returns the cached cumulative arc-length table `[0, l1, l1+l2, ..., totalLength]`
   * of length `segmentCount() + 1`.
   */
  getArcLengths(): Float64Array {
    if (this.arcLengthsCache === null) {
      this.arcLengthsCache = buildArcLengths2D(this.points, this.closed);
    }
    return this.arcLengthsCache;
  }

  //////// Evaluation & arc-length parameterization

  /** Evaluates the point at uniform segment parameter `t` in `[0, 1]` into `out`. */
  at(t: number, out = new Vec2()): Vec2 {
    return Polyline2D.at(this, t, out);
  }

  /** Writes the unit tangent vector at uniform segment parameter `t` into `out` (`(0, 0)` if degenerate). */
  getTangent(t: number, out = new Vec2()): Vec2 {
    return Polyline2D.getTangent(this, t, out);
  }

  /** Writes the unit left-hand normal `(-ty, tx)` at uniform segment parameter `t` into `out`. */
  getNormal(t: number, out = new Vec2()): Vec2 {
    return Polyline2D.getNormal(this, t, out);
  }

  /** Returns the total arc length of this polyline (cached). */
  length(): number {
    const table = this.getArcLengths();
    return table[table.length - 1];
  }

  /** Maps arc-length distance `s` (clamped to `[0, length]`) to uniform segment parameter `t` in `[0, 1]`. */
  arcLengthToParameter(s: number): number {
    return Polyline2D.arcLengthToParameter(this, s);
  }

  /** Maps uniform segment parameter `t` in `[0, 1]` to arc-length distance `s` in `[0, length]`. */
  parameterToArcLength(t: number): number {
    return Polyline2D.parameterToArcLength(this, t);
  }

  /** Evaluates the point at arc-length distance `s` (clamped to `[0, length]`) into `out` in `O(log N)` time. */
  atArcLength(s: number, out = new Vec2()): Vec2 {
    return Polyline2D.atArcLength(this, s, out);
  }

  /** Evaluates the point at normalized arc-length fraction `u` in `[0, 1]` into `out` in `O(log N)` time. */
  atNormalizedArcLength(u: number, out = new Vec2()): Vec2 {
    return Polyline2D.atNormalizedArcLength(this, u, out);
  }

  /** Writes the unit tangent at arc-length distance `s` into `out`. */
  getTangentAtArcLength(s: number, out = new Vec2()): Vec2 {
    return Polyline2D.getTangentAtArcLength(this, s, out);
  }

  /** Writes the unit left-hand normal `(-ty, tx)` at arc-length distance `s` into `out`. */
  getNormalAtArcLength(s: number, out = new Vec2()): Vec2 {
    return Polyline2D.getNormalAtArcLength(this, s, out);
  }

  //////// Bounds, sampling & simplification

  /** Writes the tight axis-aligned bounding box of this polyline into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return Polyline2D.getBounds(this, out);
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  sample(segments: number): Vec2[] {
    return Polyline2D.sample(this, segments);
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along this polyline. */
  sampleByArcLength(segments: number): Vec2[] {
    return Polyline2D.sampleByArcLength(this, segments);
  }

  /**
   * Simplifies this polyline in place using Ramer-Douglas-Peucker with perpendicular distance `tolerance`.
   */
  simplify(tolerance: number): this {
    const n = this.points.length;
    if (n <= 2 || tolerance <= 0) {
      return this;
    }
    const tolSq = tolerance * tolerance;
    if (!this.closed) {
      const keep = new Uint8Array(n);
      keep[0] = 1;
      keep[n - 1] = 1;
      rdpMark2D(this.points, 0, n - 1, tolSq, keep);
      const next: Vec2[] = [];
      for (let i = 0; i < n; i++) {
        if (keep[i]) {
          next.push(this.points[i]);
        }
      }
      this.points = next;
    } else {
      // Closed loop: append points[0] temporarily, simplify, then strip the duplicate closing point
      const loop: ReadonlyVec2[] = [...this.points, this.points[0]];
      const m = loop.length;
      const keep = new Uint8Array(m);
      keep[0] = 1;
      keep[m - 1] = 1;
      // Split at the point farthest from points[0] so closed loops don't collapse to a single segment
      let farthest = 0;
      let maxD = -1;
      const x0 = this.points[0].x;
      const y0 = this.points[0].y;
      for (let i = 1; i < n; i++) {
        const dx = this.points[i].x - x0;
        const dy = this.points[i].y - y0;
        const d = dx * dx + dy * dy;
        if (d > maxD) {
          maxD = d;
          farthest = i;
        }
      }
      if (farthest > 0) {
        keep[farthest] = 1;
        rdpMark2D(loop, 0, farthest, tolSq, keep);
        rdpMark2D(loop, farthest, m - 1, tolSq, keep);
      }
      const next: Vec2[] = [];
      for (let i = 0; i < n; i++) {
        if (keep[i]) {
          next.push(this.points[i]);
        }
      }
      this.points = next;
    }
    this.arcLengthsCache = null;
    return this;
  }

  //////// Transformations (in-place)

  /** Reverses the point traversal direction in place. */
  flip(): this {
    const n = this.points.length;
    if (n <= 1) {
      return this;
    }
    if (this.closed) {
      // Keep points[0] as the start point of the closed loop and reverse the remaining ring
      let lo = 1;
      let hi = n - 1;
      while (lo < hi) {
        const tmp = this.points[lo];
        this.points[lo] = this.points[hi];
        this.points[hi] = tmp;
        lo++;
        hi--;
      }
    } else {
      this.points.reverse();
    }
    this.arcLengthsCache = null;
    return this;
  }

  /** Translates all points by `offset`. */
  translate(offset: ReadonlyVec2): this {
    const ox = offset.x;
    const oy = offset.y;
    for (let i = 0; i < this.points.length; i++) {
      this.points[i].x += ox;
      this.points[i].y += oy;
    }
    // Translation preserves arc lengths, so cache remains valid!
    return this;
  }

  /** Scales all points around `pivot` (defaults to origin `(0, 0)`) by `factor`. */
  scale(factor: number, pivot?: ReadonlyVec2): this {
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    for (let i = 0; i < this.points.length; i++) {
      const v = this.points[i];
      v.set(px + (v.x - px) * factor, py + (v.y - py) * factor);
    }
    this.arcLengthsCache = null;
    return this;
  }

  /** Rotates all points counter-clockwise by `angle` radians around `pivot` (defaults to origin `(0, 0)`). */
  rotate(angle: number, pivot?: ReadonlyVec2): this {
    const c = Math.cos(angle);
    const s = Math.sin(angle);
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    for (let i = 0; i < this.points.length; i++) {
      const v = this.points[i];
      const rx = v.x - px;
      const ry = v.y - py;
      v.set(px + rx * c - ry * s, py + rx * s + ry * c);
    }
    return this;
  }

  /** Transforms all points by a 2D TRS transform `t`. */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    const sx = t.scale.x;
    const sy = t.scale.y;
    const tx = t.position.x;
    const ty = t.position.y;
    for (let i = 0; i < this.points.length; i++) {
      const v = this.points[i];
      const x = v.x * sx;
      const y = v.y * sy;
      v.set(x * c - y * s + tx, x * s + y * c + ty);
    }
    this.arcLengthsCache = null;
    return this;
  }

  /** Transforms all points by a 2D affine 3x3 column-major matrix `m`. */
  transformByMat3(m: ReadonlyMat3): this {
    for (let i = 0; i < this.points.length; i++) {
      const v = this.points[i];
      const x = v.x;
      const y = v.y;
      v.set(m.m00 * x + m.m01 * y + m.m02, m.m10 * x + m.m11 * y + m.m12);
    }
    this.arcLengthsCache = null;
    return this;
  }

  //////// Spatial queries

  /** Returns the uniform segment parameter `t` in `[0, 1]` of the closest point on this polyline to `p`. */
  closestPointToPointParameter(p: ReadonlyVec2): number {
    return Polyline2D.closestPointToPointParameter(this, p);
  }

  /** Returns the arc-length distance `s` in `[0, length]` of the closest point on this polyline to `p`. */
  closestPointToPointArcLength(p: ReadonlyVec2): number {
    return Polyline2D.closestPointToPointArcLength(this, p);
  }

  /** Writes the closest point on this polyline to `p` into `out`. */
  closestPointToPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Polyline2D.closestPointToPoint(this, p, out);
  }

  /** Returns the squared Euclidean distance from this polyline to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return Polyline2D.distanceToPointSq(this, p);
  }

  /** Returns the Euclidean distance from this polyline to `p`. */
  distanceToPoint(p: ReadonlyVec2): number {
    return Polyline2D.distanceToPoint(this, p);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if `other` has identical `closed` flag and strictly equal points. */
  equals(other: ReadonlyPolyline2D): boolean {
    return Polyline2D.equals(this, other);
  }

  /** Returns `true` if `other` has identical `closed` flag and points within `epsilon`. */
  approxEquals(other: ReadonlyPolyline2D, epsilon = Polyline2D.EPSILON): boolean {
    return Polyline2D.approxEquals(this, other, epsilon);
  }

  /** Returns `true` if all point coordinates are finite numbers. */
  isFinite(): boolean {
    return Polyline2D.isFinite(this);
  }

  toString(): string {
    return `Polyline2D(points: ${this.points.length}, closed: ${this.closed})`;
  }

  //////// Static constructors & operations

  /** Copies `p` into `out`. */
  static from(p: ReadonlyPolyline2D, out = new Polyline2D()): Polyline2D {
    return out.copy(p);
  }

  /** Reads interleaved 2D points `[x0, y0, ...]` into `out`. */
  static fromArray(
    array: ArrayLike<number>,
    offset = 0,
    count?: number,
    closed = false,
    out = new Polyline2D(),
  ): Polyline2D {
    return out.fromArray(array, offset, count, closed);
  }

  /** Writes `[x0, y0, x1, y1, ...]` of `p` into `out` starting at `offset`, or returns a new flat `number[]`. */
  static toArray(p: ReadonlyPolyline2D): number[];
  static toArray<T extends MutableArrayLike<number>>(
    p: ReadonlyPolyline2D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    p: ReadonlyPolyline2D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    const n = p.points.length;
    if (out === undefined) {
      const result: number[] = [];
      for (let i = 0; i < n; i++) {
        result.push(p.points[i].x, p.points[i].y);
      }
      return result;
    }
    for (let i = 0; i < n; i++) {
      const idx = offset + i * 2;
      out[idx] = p.points[i].x;
      out[idx + 1] = p.points[i].y;
    }
    return out;
  }

  /** Writes the `segmentIndex`-th line segment of `p` into `out`. */
  static getSegment(p: ReadonlyPolyline2D, segmentIndex: number, out = new Segment2D()): Segment2D {
    const segCount = getSegmentCount(p.points, p.closed);
    if (segmentIndex < 0 || segmentIndex >= segCount) {
      return out.zero();
    }
    const a = p.points[segmentIndex];
    const b = p.points[(segmentIndex + 1) % p.points.length];
    return out.set(a, b);
  }

  /** Returns the cumulative arc-length table for `p` (reuses cache when `p instanceof Polyline2D`). */
  static getArcLengths(p: ReadonlyPolyline2D): Float64Array {
    if (p instanceof Polyline2D) {
      return p.getArcLengths();
    }
    return buildArcLengths2D(p.points, p.closed);
  }

  /** Evaluates `p` at uniform segment parameter `t` in `[0, 1]` into `out`. */
  static at(p: ReadonlyPolyline2D, t: number, out = new Vec2()): Vec2 {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return out.set(0, 0);
    }
    if (n === 1) {
      return out.set(pts[0].x, pts[0].y);
    }
    const segCount = p.closed ? n : n - 1;
    const clamped = t <= 0 ? 0 : t >= 1 ? 1 : t;
    const scaled = clamped * segCount;
    let segIdx = Math.floor(scaled);
    let localT = scaled - segIdx;
    if (segIdx >= segCount) {
      segIdx = segCount - 1;
      localT = 1;
    }
    const a = pts[segIdx];
    const b = pts[(segIdx + 1) % n];
    return out.set(a.x + (b.x - a.x) * localT, a.y + (b.y - a.y) * localT);
  }

  /** Writes the unit tangent vector of `p` at uniform segment parameter `t` into `out`. */
  static getTangent(p: ReadonlyPolyline2D, t: number, out = new Vec2()): Vec2 {
    const pts = p.points;
    const n = pts.length;
    if (n < 2) {
      return out.set(0, 0);
    }
    const segCount = p.closed ? n : n - 1;
    const clamped = t <= 0 ? 0 : t >= 1 ? 1 : t;
    let segIdx = Math.floor(clamped * segCount);
    if (segIdx >= segCount) {
      segIdx = segCount - 1;
    }
    const a = pts[segIdx];
    const b = pts[(segIdx + 1) % n];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len = Math.hypot(dx, dy);
    if (len <= GEOM_EPS) {
      return out.set(0, 0);
    }
    return out.set(dx / len, dy / len);
  }

  /** Writes the unit left-hand normal `(-ty, tx)` of `p` at uniform segment parameter `t` into `out`. */
  static getNormal(p: ReadonlyPolyline2D, t: number, out = new Vec2()): Vec2 {
    Polyline2D.getTangent(p, t, out);
    const tx = out.x;
    const ty = out.y;
    return out.set(-ty, tx);
  }

  /** Returns the total arc length of `p`. */
  static length(p: ReadonlyPolyline2D): number {
    const table = Polyline2D.getArcLengths(p);
    return table[table.length - 1];
  }

  /** Maps arc-length distance `s` (clamped to `[0, length]`) to uniform segment parameter `t` in `[0, 1]`. */
  static arcLengthToParameter(p: ReadonlyPolyline2D, s: number): number {
    const segCount = getSegmentCount(p.points, p.closed);
    if (segCount === 0) {
      return 0;
    }
    const table = Polyline2D.getArcLengths(p);
    const total = table[segCount];
    if (total <= GEOM_EPS || s <= 0) {
      return 0;
    }
    if (s >= total) {
      return 1;
    }
    const segIdx = findArcLengthSegment(table, segCount, s);
    const segStart = table[segIdx];
    const segLen = table[segIdx + 1] - segStart;
    const localT = segLen > GEOM_EPS ? (s - segStart) / segLen : 0;
    return (segIdx + localT) / segCount;
  }

  /** Maps uniform segment parameter `t` in `[0, 1]` to arc-length distance `s` in `[0, length]`. */
  static parameterToArcLength(p: ReadonlyPolyline2D, t: number): number {
    const segCount = getSegmentCount(p.points, p.closed);
    if (segCount === 0) {
      return 0;
    }
    const table = Polyline2D.getArcLengths(p);
    if (t <= 0) {
      return 0;
    }
    if (t >= 1) {
      return table[segCount];
    }
    const scaled = t * segCount;
    const segIdx = Math.min(segCount - 1, Math.floor(scaled));
    const localT = scaled - segIdx;
    return table[segIdx] + (table[segIdx + 1] - table[segIdx]) * localT;
  }

  /** Evaluates `p` at arc-length distance `s` (clamped to `[0, length]`) into `out`. */
  static atArcLength(p: ReadonlyPolyline2D, s: number, out = new Vec2()): Vec2 {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return out.set(0, 0);
    }
    if (n === 1) {
      return out.set(pts[0].x, pts[0].y);
    }
    const segCount = p.closed ? n : n - 1;
    const table = Polyline2D.getArcLengths(p);
    const total = table[segCount];
    if (total <= GEOM_EPS || s <= 0) {
      return out.set(pts[0].x, pts[0].y);
    }
    if (s >= total) {
      const last = p.closed ? pts[0] : pts[n - 1];
      return out.set(last.x, last.y);
    }
    const segIdx = findArcLengthSegment(table, segCount, s);
    const segStart = table[segIdx];
    const segLen = table[segIdx + 1] - segStart;
    const localT = segLen > GEOM_EPS ? (s - segStart) / segLen : 0;
    const a = pts[segIdx];
    const b = pts[(segIdx + 1) % n];
    return out.set(a.x + (b.x - a.x) * localT, a.y + (b.y - a.y) * localT);
  }

  /** Evaluates `p` at normalized arc-length fraction `u` in `[0, 1]` into `out`. */
  static atNormalizedArcLength(p: ReadonlyPolyline2D, u: number, out = new Vec2()): Vec2 {
    const total = Polyline2D.length(p);
    return Polyline2D.atArcLength(p, u * total, out);
  }

  /** Writes the unit tangent vector of `p` at arc-length distance `s` into `out`. */
  static getTangentAtArcLength(p: ReadonlyPolyline2D, s: number, out = new Vec2()): Vec2 {
    const pts = p.points;
    const n = pts.length;
    if (n < 2) {
      return out.set(0, 0);
    }
    const segCount = p.closed ? n : n - 1;
    const table = Polyline2D.getArcLengths(p);
    const total = table[segCount];
    if (total <= GEOM_EPS) {
      return out.set(0, 0);
    }
    const clamped = s <= 0 ? 0 : s >= total ? total : s;
    const segIdx = findArcLengthSegment(table, segCount, clamped);
    const a = pts[segIdx];
    const b = pts[(segIdx + 1) % n];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len = Math.hypot(dx, dy);
    if (len <= GEOM_EPS) {
      return out.set(0, 0);
    }
    return out.set(dx / len, dy / len);
  }

  /** Writes the unit left-hand normal `(-ty, tx)` of `p` at arc-length distance `s` into `out`. */
  static getNormalAtArcLength(p: ReadonlyPolyline2D, s: number, out = new Vec2()): Vec2 {
    Polyline2D.getTangentAtArcLength(p, s, out);
    const tx = out.x;
    const ty = out.y;
    return out.set(-ty, tx);
  }

  /** Writes the tight axis-aligned bounding box of `p` into `out`. */
  static getBounds(p: ReadonlyPolyline2D, out = new AABB2D()): AABB2D {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return out.makeEmpty();
    }
    let minX = pts[0].x;
    let minY = pts[0].y;
    let maxX = minX;
    let maxY = minY;
    for (let i = 1; i < n; i++) {
      const x = pts[i].x;
      const y = pts[i].y;
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
    }
    out.min.set(minX, minY);
    out.max.set(maxX, maxY);
    return out;
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  static sample(p: ReadonlyPolyline2D, segments: number): Vec2[] {
    const count = Math.max(1, Math.floor(segments));
    const result: Vec2[] = [];
    for (let i = 0; i <= count; i++) {
      result.push(Polyline2D.at(p, i / count, new Vec2()));
    }
    return result;
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along `p`. */
  static sampleByArcLength(p: ReadonlyPolyline2D, segments: number): Vec2[] {
    const count = Math.max(1, Math.floor(segments));
    const total = Polyline2D.length(p);
    const result: Vec2[] = [];
    for (let i = 0; i <= count; i++) {
      result.push(Polyline2D.atArcLength(p, (total * i) / count, new Vec2()));
    }
    return result;
  }

  /** Returns the uniform segment parameter `t` in `[0, 1]` of the closest point on `p` to `point`. */
  static closestPointToPointParameter(p: ReadonlyPolyline2D, point: ReadonlyVec2): number {
    const pts = p.points;
    const n = pts.length;
    const segCount = getSegmentCount(pts, p.closed);
    if (segCount === 0) {
      return 0;
    }
    const px = point.x;
    const py = point.y;
    let bestDistSq = Infinity;
    let bestSeg = 0;
    let bestLocalT = 0;

    for (let i = 0; i < segCount; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const lenSq = dx * dx + dy * dy;
      const localT =
        lenSq > GEOM_EPS * GEOM_EPS
          ? Math.max(0, Math.min(1, ((px - a.x) * dx + (py - a.y) * dy) / lenSq))
          : 0;
      const cx = a.x + dx * localT - px;
      const cy = a.y + dy * localT - py;
      const dSq = cx * cx + cy * cy;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestSeg = i;
        bestLocalT = localT;
      }
    }
    return (bestSeg + bestLocalT) / segCount;
  }

  /** Returns the arc-length distance `s` in `[0, length]` of the closest point on `p` to `point`. */
  static closestPointToPointArcLength(p: ReadonlyPolyline2D, point: ReadonlyVec2): number {
    const t = Polyline2D.closestPointToPointParameter(p, point);
    return Polyline2D.parameterToArcLength(p, t);
  }

  /** Writes the closest point on `p` to `point` into `out`. */
  static closestPointToPoint(p: ReadonlyPolyline2D, point: ReadonlyVec2, out = new Vec2()): Vec2 {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return out.set(0, 0);
    }
    if (n === 1) {
      return out.set(pts[0].x, pts[0].y);
    }
    const segCount = p.closed ? n : n - 1;
    const px = point.x;
    const py = point.y;
    let bestDistSq = Infinity;
    let bestX = pts[0].x;
    let bestY = pts[0].y;

    for (let i = 0; i < segCount; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const lenSq = dx * dx + dy * dy;
      let cx = a.x;
      let cy = a.y;
      if (lenSq > GEOM_EPS * GEOM_EPS) {
        const localT = Math.max(0, Math.min(1, ((px - a.x) * dx + (py - a.y) * dy) / lenSq));
        cx += dx * localT;
        cy += dy * localT;
      }
      const ex = cx - px;
      const ey = cy - py;
      const dSq = ex * ex + ey * ey;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestX = cx;
        bestY = cy;
      }
    }
    return out.set(bestX, bestY);
  }

  /** Returns the squared Euclidean distance from `p` to `point`. */
  static distanceToPointSq(p: ReadonlyPolyline2D, point: ReadonlyVec2): number {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return Infinity;
    }
    if (n === 1) {
      const dx = point.x - pts[0].x;
      const dy = point.y - pts[0].y;
      return dx * dx + dy * dy;
    }
    const segCount = p.closed ? n : n - 1;
    const px = point.x;
    const py = point.y;
    let bestDistSq = Infinity;

    for (let i = 0; i < segCount; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const lenSq = dx * dx + dy * dy;
      let cx = a.x;
      let cy = a.y;
      if (lenSq > GEOM_EPS * GEOM_EPS) {
        const localT = Math.max(0, Math.min(1, ((px - a.x) * dx + (py - a.y) * dy) / lenSq));
        cx += dx * localT;
        cy += dy * localT;
      }
      const ex = cx - px;
      const ey = cy - py;
      const dSq = ex * ex + ey * ey;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
      }
    }
    return bestDistSq;
  }

  /** Returns the Euclidean distance from `p` to `point`. */
  static distanceToPoint(p: ReadonlyPolyline2D, point: ReadonlyVec2): number {
    return Math.sqrt(Polyline2D.distanceToPointSq(p, point));
  }

  /** Reverses `p` into `out`. */
  static flip(p: ReadonlyPolyline2D, out = new Polyline2D()): Polyline2D {
    return out.copy(p).flip();
  }

  /** Translates `p` by `offset` into `out`. */
  static translate(
    p: ReadonlyPolyline2D,
    offset: ReadonlyVec2,
    out = new Polyline2D(),
  ): Polyline2D {
    return out.copy(p).translate(offset);
  }

  /** Scales `p` around optional `pivot` by `factor` into `out`. */
  static scale(
    p: ReadonlyPolyline2D,
    factor: number,
    pivot?: ReadonlyVec2,
    out = new Polyline2D(),
  ): Polyline2D {
    return out.copy(p).scale(factor, pivot);
  }

  /** Rotates `p` around optional `pivot` by `angle` radians into `out`. */
  static rotate(
    p: ReadonlyPolyline2D,
    angle: number,
    pivot?: ReadonlyVec2,
    out = new Polyline2D(),
  ): Polyline2D {
    return out.copy(p).rotate(angle, pivot);
  }

  /** Transforms `p` by `Transform2D` `t` into `out`. */
  static transformByTransform2D(
    p: ReadonlyPolyline2D,
    t: ReadonlyTransform2D,
    out = new Polyline2D(),
  ): Polyline2D {
    return out.copy(p).transformByTransform2D(t);
  }

  /** Transforms `p` by affine `Mat3` `m` into `out`. */
  static transformByMat3(
    p: ReadonlyPolyline2D,
    m: ReadonlyMat3,
    out = new Polyline2D(),
  ): Polyline2D {
    return out.copy(p).transformByMat3(m);
  }

  /** Simplifies `p` using Ramer-Douglas-Peucker with `tolerance` into `out`. */
  static simplify(p: ReadonlyPolyline2D, tolerance: number, out = new Polyline2D()): Polyline2D {
    return out.copy(p).simplify(tolerance);
  }

  /** Returns `true` if `a` and `b` have identical `closed` flags and strictly equal points. */
  static equals(a: ReadonlyPolyline2D, b: ReadonlyPolyline2D): boolean {
    if (a.closed !== b.closed || a.points.length !== b.points.length) {
      return false;
    }
    for (let i = 0; i < a.points.length; i++) {
      if (a.points[i].x !== b.points[i].x || a.points[i].y !== b.points[i].y) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if `a` and `b` have identical `closed` flags and points within `epsilon`. */
  static approxEquals(
    a: ReadonlyPolyline2D,
    b: ReadonlyPolyline2D,
    epsilon = Polyline2D.EPSILON,
  ): boolean {
    if (a.closed !== b.closed || a.points.length !== b.points.length) {
      return false;
    }
    for (let i = 0; i < a.points.length; i++) {
      if (
        Math.abs(a.points[i].x - b.points[i].x) > epsilon ||
        Math.abs(a.points[i].y - b.points[i].y) > epsilon
      ) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all point coordinates in `p` are finite numbers. */
  static isFinite(p: ReadonlyPolyline2D): boolean {
    for (let i = 0; i < p.points.length; i++) {
      if (!Number.isFinite(p.points[i].x) || !Number.isFinite(p.points[i].y)) {
        return false;
      }
    }
    return true;
  }
}
