import type { MutableArrayLike } from "../core/types.js";
import { EPSILON } from "../core/scalar.js";
import { AABB3D } from "../geometry/3d/AABB3D.js";
import { Segment3D } from "../geometry/3d/Segment3D.js";
import type { ReadonlyMat4 } from "../linear/Mat4.js";
import type { ReadonlyQuat } from "../linear/Quat.js";
import type { ReadonlyVec3, Vec3Like } from "../linear/Vec3.js";
import { Vec3 } from "../linear/Vec3.js";
import type { ReadonlyTransform3D } from "../transform/Transform3D.js";

/** A mutable 3D polyline-like object with ordered `points` and a `closed` loop flag. */
export interface Polyline3DLike {
  points: Vec3Like[];
  closed: boolean;
}

/** A read-only 3D polyline-like object with ordered `points` and a `closed` loop flag. */
export interface ReadonlyPolyline3D {
  readonly points: readonly ReadonlyVec3[];
  readonly closed: boolean;
}

const GEOM_EPS = 1e-12;

function getSegmentCount(points: readonly ReadonlyVec3[], closed: boolean): number {
  const n = points.length;
  if (n < 2) {
    return 0;
  }
  return closed ? n : n - 1;
}

function buildArcLengths3D(points: readonly ReadonlyVec3[], closed: boolean): Float64Array {
  const segCount = getSegmentCount(points, closed);
  const table = new Float64Array(segCount + 1);
  const n = points.length;
  let total = 0;
  for (let i = 0; i < segCount; i++) {
    const a = points[i];
    const b = points[(i + 1) % n];
    total += Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z);
    table[i + 1] = total;
  }
  return table;
}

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

function rdpMark3D(
  points: readonly ReadonlyVec3[],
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
  const az = points[start].z;
  const bx = points[end].x;
  const by = points[end].y;
  const bz = points[end].z;
  const dx = bx - ax;
  const dy = by - ay;
  const dz = bz - az;
  const lenSq = dx * dx + dy * dy + dz * dz;

  let maxDistSq = -1;
  let farthest = -1;

  for (let i = start + 1; i < end; i++) {
    const px = points[i].x;
    const py = points[i].y;
    const pz = points[i].z;
    let distSq: number;
    if (lenSq <= GEOM_EPS * GEOM_EPS) {
      const ex = px - ax;
      const ey = py - ay;
      const ez = pz - az;
      distSq = ex * ex + ey * ey + ez * ez;
    } else {
      const t = Math.max(
        0,
        Math.min(1, ((px - ax) * dx + (py - ay) * dy + (pz - az) * dz) / lenSq),
      );
      const ex = px - (ax + dx * t);
      const ey = py - (ay + dy * t);
      const ez = pz - (az + dz * t);
      distSq = ex * ex + ey * ey + ez * ez;
    }
    if (distSq > maxDistSq) {
      maxDistSq = distSq;
      farthest = i;
    }
  }

  if (farthest >= 0 && maxDistSq > tolSq) {
    keep[farthest] = 1;
    rdpMark3D(points, start, farthest, tolSq, keep);
    rdpMark3D(points, farthest, end, tolSq, keep);
  }
}

/**
 * 3D piecewise linear path (`Polyline3D`) defined by an ordered list of `points`
 * and an optional `closed` loop flag, with cached `O(log N)` arc-length lookup
 * (right-handed, Y-up).
 *
 * Parameter `t` in `[0, 1]` maps uniformly across segments; arc-length methods
 * (`atArcLength`, `atNormalizedArcLength`, `arcLengthToParameter`) sample by exact distance.
 */
export class Polyline3D implements Polyline3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;

  /** Frozen empty open polyline (`points = []`, `closed = false`). */
  static readonly EMPTY: ReadonlyPolyline3D = /* @__PURE__ */ (() => {
    const p = new Polyline3D();
    Object.freeze(p.points);
    return Object.freeze(p);
  })();

  //////// Properties

  points: Vec3[];
  closed: boolean;

  private arcLengthsCache: Float64Array | null = null;

  //////// Constructor

  /**
   * Creates a new 3D polyline by deep-copying `points`.
   * Defaults to an empty open polyline (`points = []`, `closed = false`).
   */
  constructor(points?: ArrayLike<ReadonlyVec3>, closed = false) {
    this.points = [];
    this.closed = closed;
    if (points) {
      for (let i = 0; i < points.length; i++) {
        const v = points[i];
        this.points.push(new Vec3(v.x, v.y, v.z));
      }
    }
  }

  //////// Public mutators

  /** Replaces `points` with deep copies and optionally updates `closed`. */
  set(points: ArrayLike<ReadonlyVec3>, closed?: boolean): this {
    const len = points.length;
    this.points.length = len;
    for (let i = 0; i < len; i++) {
      const v = points[i];
      if (this.points[i]) {
        this.points[i].set(v.x, v.y, v.z);
      } else {
        this.points[i] = new Vec3(v.x, v.y, v.z);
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
  addPoint(p: ReadonlyVec3): this {
    this.points.push(new Vec3(p.x, p.y, p.z));
    this.arcLengthsCache = null;
    return this;
  }

  /** Updates the `index`-th point in place to `p`. */
  setPoint(index: number, p: ReadonlyVec3): this {
    if (index >= 0 && index < this.points.length) {
      this.points[index].set(p.x, p.y, p.z);
      this.arcLengthsCache = null;
    }
    return this;
  }

  /** Inserts a copy of `p` at `index`. */
  insertPoint(index: number, p: ReadonlyVec3): this {
    const idx = Math.max(0, Math.min(this.points.length, Math.floor(index)));
    this.points.splice(idx, 0, new Vec3(p.x, p.y, p.z));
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
   * Call this if you mutate `points[i]` components directly without using mutator methods.
   */
  invalidateArcLengthCache(): this {
    this.arcLengthsCache = null;
    return this;
  }

  /** Copies `points` and `closed` from `p`. */
  copy(p: ReadonlyPolyline3D): this {
    return this.set(p.points, p.closed);
  }

  /** Returns a deep-copied `Polyline3D`. */
  clone(): Polyline3D {
    return new Polyline3D(this.points, this.closed);
  }

  /**
   * Reads `count` 3D points (`[x0, y0, z0, x1, y1, z1, ...]`) from an interleaved array/TypedArray
   * starting at `offset`.
   */
  fromArray(array: ArrayLike<number>, offset = 0, count?: number, closed = false): this {
    const avail = Math.max(0, Math.floor((array.length - offset) / 3));
    const numPts = count === undefined ? avail : Math.max(0, Math.min(count, avail));
    this.points.length = numPts;
    for (let i = 0; i < numPts; i++) {
      const idx = offset + i * 3;
      if (this.points[i]) {
        this.points[i].set(array[idx], array[idx + 1], array[idx + 2]);
      } else {
        this.points[i] = new Vec3(array[idx], array[idx + 1], array[idx + 2]);
      }
    }
    this.closed = closed;
    this.arcLengthsCache = null;
    return this;
  }

  /** Writes `[x0, y0, z0, ...]` into `out` starting at `offset`, or returns a new flat `number[]`. */
  toArray(): number[];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    const n = this.points.length;
    if (out === undefined) {
      const result: number[] = [];
      for (let i = 0; i < n; i++) {
        result.push(this.points[i].x, this.points[i].y, this.points[i].z);
      }
      return result;
    }
    for (let i = 0; i < n; i++) {
      const idx = offset + i * 3;
      out[idx] = this.points[i].x;
      out[idx + 1] = this.points[i].y;
      out[idx + 2] = this.points[i].z;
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

  /** Writes the `index`-th point into `out` (`(0, 0, 0)` if out of bounds). */
  getPoint(index: number, out = new Vec3()): Vec3 {
    if (index < 0 || index >= this.points.length) {
      return out.set(0, 0, 0);
    }
    const p = this.points[index];
    return out.set(p.x, p.y, p.z);
  }

  /** Writes the `segmentIndex`-th line segment into `out`. */
  getSegment(segmentIndex: number, out = new Segment3D()): Segment3D {
    return Polyline3D.getSegment(this, segmentIndex, out);
  }

  /**
   * Returns the cached cumulative arc-length table `[0, l1, l1+l2, ..., totalLength]`
   * of length `segmentCount() + 1`.
   */
  getArcLengths(): Float64Array {
    if (this.arcLengthsCache === null) {
      this.arcLengthsCache = buildArcLengths3D(this.points, this.closed);
    }
    return this.arcLengthsCache;
  }

  //////// Evaluation & arc-length parameterization

  /** Evaluates the point at uniform segment parameter `t` in `[0, 1]` into `out`. */
  at(t: number, out = new Vec3()): Vec3 {
    return Polyline3D.at(this, t, out);
  }

  /** Writes the unit tangent vector at uniform segment parameter `t` into `out` (`(0, 0, 0)` if degenerate). */
  getTangent(t: number, out = new Vec3()): Vec3 {
    return Polyline3D.getTangent(this, t, out);
  }

  /** Returns the total arc length of this polyline (cached). */
  length(): number {
    const table = this.getArcLengths();
    return table[table.length - 1];
  }

  /** Maps arc-length distance `s` (clamped to `[0, length]`) to uniform segment parameter `t` in `[0, 1]`. */
  arcLengthToParameter(s: number): number {
    return Polyline3D.arcLengthToParameter(this, s);
  }

  /** Maps uniform segment parameter `t` in `[0, 1]` to arc-length distance `s` in `[0, length]`. */
  parameterToArcLength(t: number): number {
    return Polyline3D.parameterToArcLength(this, t);
  }

  /** Evaluates the point at arc-length distance `s` (clamped to `[0, length]`) into `out` in `O(log N)` time. */
  atArcLength(s: number, out = new Vec3()): Vec3 {
    return Polyline3D.atArcLength(this, s, out);
  }

  /** Evaluates the point at normalized arc-length fraction `u` in `[0, 1]` into `out` in `O(log N)` time. */
  atNormalizedArcLength(u: number, out = new Vec3()): Vec3 {
    return Polyline3D.atNormalizedArcLength(this, u, out);
  }

  /** Writes the unit tangent at arc-length distance `s` into `out`. */
  getTangentAtArcLength(s: number, out = new Vec3()): Vec3 {
    return Polyline3D.getTangentAtArcLength(this, s, out);
  }

  //////// Bounds, sampling & simplification

  /** Writes the tight axis-aligned bounding box of this polyline into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return Polyline3D.getBounds(this, out);
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  sample(segments: number): Vec3[] {
    return Polyline3D.sample(this, segments);
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along this polyline. */
  sampleByArcLength(segments: number): Vec3[] {
    return Polyline3D.sampleByArcLength(this, segments);
  }

  /**
   * Simplifies this polyline in place using 3D Ramer-Douglas-Peucker with perpendicular distance `tolerance`.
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
      rdpMark3D(this.points, 0, n - 1, tolSq, keep);
      const next: Vec3[] = [];
      for (let i = 0; i < n; i++) {
        if (keep[i]) {
          next.push(this.points[i]);
        }
      }
      this.points = next;
    } else {
      const loop: ReadonlyVec3[] = [...this.points, this.points[0]];
      const m = loop.length;
      const keep = new Uint8Array(m);
      keep[0] = 1;
      keep[m - 1] = 1;
      let farthest = 0;
      let maxD = -1;
      const x0 = this.points[0].x;
      const y0 = this.points[0].y;
      const z0 = this.points[0].z;
      for (let i = 1; i < n; i++) {
        const dx = this.points[i].x - x0;
        const dy = this.points[i].y - y0;
        const dz = this.points[i].z - z0;
        const d = dx * dx + dy * dy + dz * dz;
        if (d > maxD) {
          maxD = d;
          farthest = i;
        }
      }
      if (farthest > 0) {
        keep[farthest] = 1;
        rdpMark3D(loop, 0, farthest, tolSq, keep);
        rdpMark3D(loop, farthest, m - 1, tolSq, keep);
      }
      const next: Vec3[] = [];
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
  translate(offset: ReadonlyVec3): this {
    const ox = offset.x;
    const oy = offset.y;
    const oz = offset.z;
    for (let i = 0; i < this.points.length; i++) {
      this.points[i].x += ox;
      this.points[i].y += oy;
      this.points[i].z += oz;
    }
    return this;
  }

  /** Scales all points around `pivot` (defaults to origin `(0, 0, 0)`) by `factor`. */
  scale(factor: number, pivot?: ReadonlyVec3): this {
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    const pz = pivot ? pivot.z : 0;
    for (let i = 0; i < this.points.length; i++) {
      const v = this.points[i];
      v.set(px + (v.x - px) * factor, py + (v.y - py) * factor, pz + (v.z - pz) * factor);
    }
    this.arcLengthsCache = null;
    return this;
  }

  /** Rotates all points by unit quaternion `q` around `pivot` (defaults to origin `(0, 0, 0)`). */
  rotate(q: ReadonlyQuat, pivot?: ReadonlyVec3): this {
    const qx = q.x;
    const qy = q.y;
    const qz = q.z;
    const qw = q.w;
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    const pz = pivot ? pivot.z : 0;
    for (let i = 0; i < this.points.length; i++) {
      const v = this.points[i];
      const rx = v.x - px;
      const ry = v.y - py;
      const rz = v.z - pz;
      const tx = 2 * (qy * rz - qz * ry);
      const ty = 2 * (qz * rx - qx * rz);
      const tz = 2 * (qx * ry - qy * rx);
      v.set(
        rx + qw * tx + (qy * tz - qz * ty) + px,
        ry + qw * ty + (qz * tx - qx * tz) + py,
        rz + qw * tz + (qx * ty - qy * tx) + pz,
      );
    }
    return this;
  }

  /** Transforms all points by a 3D TRS transform `t`. */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    const qx = t.rotation.x;
    const qy = t.rotation.y;
    const qz = t.rotation.z;
    const qw = t.rotation.w;
    const sx = t.scale.x;
    const sy = t.scale.y;
    const sz = t.scale.z;
    const px = t.position.x;
    const py = t.position.y;
    const pz = t.position.z;
    for (let i = 0; i < this.points.length; i++) {
      const v = this.points[i];
      const vx = v.x * sx;
      const vy = v.y * sy;
      const vz = v.z * sz;
      const tx = 2 * (qy * vz - qz * vy);
      const ty = 2 * (qz * vx - qx * vz);
      const tz = 2 * (qx * vy - qy * vx);
      v.set(
        vx + qw * tx + (qy * tz - qz * ty) + px,
        vy + qw * ty + (qz * tx - qx * tz) + py,
        vz + qw * tz + (qx * ty - qy * tx) + pz,
      );
    }
    this.arcLengthsCache = null;
    return this;
  }

  /** Transforms all points by a 3D affine 4x4 column-major matrix `m`. */
  transformByMat4(m: ReadonlyMat4): this {
    for (let i = 0; i < this.points.length; i++) {
      const v = this.points[i];
      const x = v.x;
      const y = v.y;
      const z = v.z;
      v.set(
        m.m00 * x + m.m01 * y + m.m02 * z + m.m03,
        m.m10 * x + m.m11 * y + m.m12 * z + m.m13,
        m.m20 * x + m.m21 * y + m.m22 * z + m.m23,
      );
    }
    this.arcLengthsCache = null;
    return this;
  }

  //////// Spatial queries

  /** Returns the uniform segment parameter `t` in `[0, 1]` of the closest point on this polyline to `p`. */
  closestPointToPointParameter(p: ReadonlyVec3): number {
    return Polyline3D.closestPointToPointParameter(this, p);
  }

  /** Returns the arc-length distance `s` in `[0, length]` of the closest point on this polyline to `p`. */
  closestPointToPointArcLength(p: ReadonlyVec3): number {
    return Polyline3D.closestPointToPointArcLength(this, p);
  }

  /** Writes the closest point on this polyline to `p` into `out`. */
  closestPointToPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Polyline3D.closestPointToPoint(this, p, out);
  }

  /** Returns the squared Euclidean distance from this polyline to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Polyline3D.distanceToPointSq(this, p);
  }

  /** Returns the Euclidean distance from this polyline to `p`. */
  distanceToPoint(p: ReadonlyVec3): number {
    return Polyline3D.distanceToPoint(this, p);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if `other` has identical `closed` flag and strictly equal points. */
  equals(other: ReadonlyPolyline3D): boolean {
    return Polyline3D.equals(this, other);
  }

  /** Returns `true` if `other` has identical `closed` flag and points within `epsilon`. */
  approxEquals(other: ReadonlyPolyline3D, epsilon = Polyline3D.EPSILON): boolean {
    return Polyline3D.approxEquals(this, other, epsilon);
  }

  /** Returns `true` if all point coordinates are finite numbers. */
  isFinite(): boolean {
    return Polyline3D.isFinite(this);
  }

  toString(): string {
    return `Polyline3D(points: ${this.points.length}, closed: ${this.closed})`;
  }

  //////// Static constructors & operations

  /** Copies `p` into `out`. */
  static from(p: ReadonlyPolyline3D, out = new Polyline3D()): Polyline3D {
    return out.copy(p);
  }

  /** Reads interleaved 3D points `[x0, y0, z0, ...]` into `out`. */
  static fromArray(
    array: ArrayLike<number>,
    offset = 0,
    count?: number,
    closed = false,
    out = new Polyline3D(),
  ): Polyline3D {
    return out.fromArray(array, offset, count, closed);
  }

  /** Writes `[x0, y0, z0, ...]` of `p` into `out` starting at `offset`, or returns a new flat `number[]`. */
  static toArray(p: ReadonlyPolyline3D): number[];
  static toArray<T extends MutableArrayLike<number>>(
    p: ReadonlyPolyline3D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    p: ReadonlyPolyline3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    const n = p.points.length;
    if (out === undefined) {
      const result: number[] = [];
      for (let i = 0; i < n; i++) {
        result.push(p.points[i].x, p.points[i].y, p.points[i].z);
      }
      return result;
    }
    for (let i = 0; i < n; i++) {
      const idx = offset + i * 3;
      out[idx] = p.points[i].x;
      out[idx + 1] = p.points[i].y;
      out[idx + 2] = p.points[i].z;
    }
    return out;
  }

  /** Writes the `segmentIndex`-th line segment of `p` into `out`. */
  static getSegment(p: ReadonlyPolyline3D, segmentIndex: number, out = new Segment3D()): Segment3D {
    const segCount = getSegmentCount(p.points, p.closed);
    if (segmentIndex < 0 || segmentIndex >= segCount) {
      return out.zero();
    }
    const a = p.points[segmentIndex];
    const b = p.points[(segmentIndex + 1) % p.points.length];
    return out.set(a, b);
  }

  /** Returns the cumulative arc-length table for `p` (reuses cache when `p instanceof Polyline3D`). */
  static getArcLengths(p: ReadonlyPolyline3D): Float64Array {
    if (p instanceof Polyline3D) {
      return p.getArcLengths();
    }
    return buildArcLengths3D(p.points, p.closed);
  }

  /** Evaluates `p` at uniform segment parameter `t` in `[0, 1]` into `out`. */
  static at(p: ReadonlyPolyline3D, t: number, out = new Vec3()): Vec3 {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return out.set(0, 0, 0);
    }
    if (n === 1) {
      return out.set(pts[0].x, pts[0].y, pts[0].z);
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
    return out.set(
      a.x + (b.x - a.x) * localT,
      a.y + (b.y - a.y) * localT,
      a.z + (b.z - a.z) * localT,
    );
  }

  /** Writes the unit tangent vector of `p` at uniform segment parameter `t` into `out`. */
  static getTangent(p: ReadonlyPolyline3D, t: number, out = new Vec3()): Vec3 {
    const pts = p.points;
    const n = pts.length;
    if (n < 2) {
      return out.set(0, 0, 0);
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
    const dz = b.z - a.z;
    const len = Math.hypot(dx, dy, dz);
    if (len <= GEOM_EPS) {
      return out.set(0, 0, 0);
    }
    return out.set(dx / len, dy / len, dz / len);
  }

  /** Returns the total arc length of `p`. */
  static length(p: ReadonlyPolyline3D): number {
    const table = Polyline3D.getArcLengths(p);
    return table[table.length - 1];
  }

  /** Maps arc-length distance `s` (clamped to `[0, length]`) to uniform segment parameter `t` in `[0, 1]`. */
  static arcLengthToParameter(p: ReadonlyPolyline3D, s: number): number {
    const segCount = getSegmentCount(p.points, p.closed);
    if (segCount === 0) {
      return 0;
    }
    const table = Polyline3D.getArcLengths(p);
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
  static parameterToArcLength(p: ReadonlyPolyline3D, t: number): number {
    const segCount = getSegmentCount(p.points, p.closed);
    if (segCount === 0) {
      return 0;
    }
    const table = Polyline3D.getArcLengths(p);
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
  static atArcLength(p: ReadonlyPolyline3D, s: number, out = new Vec3()): Vec3 {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return out.set(0, 0, 0);
    }
    if (n === 1) {
      return out.set(pts[0].x, pts[0].y, pts[0].z);
    }
    const segCount = p.closed ? n : n - 1;
    const table = Polyline3D.getArcLengths(p);
    const total = table[segCount];
    if (total <= GEOM_EPS || s <= 0) {
      return out.set(pts[0].x, pts[0].y, pts[0].z);
    }
    if (s >= total) {
      const last = p.closed ? pts[0] : pts[n - 1];
      return out.set(last.x, last.y, last.z);
    }
    const segIdx = findArcLengthSegment(table, segCount, s);
    const segStart = table[segIdx];
    const segLen = table[segIdx + 1] - segStart;
    const localT = segLen > GEOM_EPS ? (s - segStart) / segLen : 0;
    const a = pts[segIdx];
    const b = pts[(segIdx + 1) % n];
    return out.set(
      a.x + (b.x - a.x) * localT,
      a.y + (b.y - a.y) * localT,
      a.z + (b.z - a.z) * localT,
    );
  }

  /** Evaluates `p` at normalized arc-length fraction `u` in `[0, 1]` into `out`. */
  static atNormalizedArcLength(p: ReadonlyPolyline3D, u: number, out = new Vec3()): Vec3 {
    const total = Polyline3D.length(p);
    return Polyline3D.atArcLength(p, u * total, out);
  }

  /** Writes the unit tangent vector of `p` at arc-length distance `s` into `out`. */
  static getTangentAtArcLength(p: ReadonlyPolyline3D, s: number, out = new Vec3()): Vec3 {
    const pts = p.points;
    const n = pts.length;
    if (n < 2) {
      return out.set(0, 0, 0);
    }
    const segCount = p.closed ? n : n - 1;
    const table = Polyline3D.getArcLengths(p);
    const total = table[segCount];
    if (total <= GEOM_EPS) {
      return out.set(0, 0, 0);
    }
    const clamped = s <= 0 ? 0 : s >= total ? total : s;
    const segIdx = findArcLengthSegment(table, segCount, clamped);
    const a = pts[segIdx];
    const b = pts[(segIdx + 1) % n];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const dz = b.z - a.z;
    const len = Math.hypot(dx, dy, dz);
    if (len <= GEOM_EPS) {
      return out.set(0, 0, 0);
    }
    return out.set(dx / len, dy / len, dz / len);
  }

  /** Writes the tight axis-aligned bounding box of `p` into `out`. */
  static getBounds(p: ReadonlyPolyline3D, out = new AABB3D()): AABB3D {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return out.makeEmpty();
    }
    let minX = pts[0].x;
    let minY = pts[0].y;
    let minZ = pts[0].z;
    let maxX = minX;
    let maxY = minY;
    let maxZ = minZ;
    for (let i = 1; i < n; i++) {
      const x = pts[i].x;
      const y = pts[i].y;
      const z = pts[i].z;
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (z < minZ) minZ = z;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
      if (z > maxZ) maxZ = z;
    }
    out.min.set(minX, minY, minZ);
    out.max.set(maxX, maxY, maxZ);
    return out;
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  static sample(p: ReadonlyPolyline3D, segments: number): Vec3[] {
    const count = Math.max(1, Math.floor(segments));
    const result: Vec3[] = [];
    for (let i = 0; i <= count; i++) {
      result.push(Polyline3D.at(p, i / count, new Vec3()));
    }
    return result;
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along `p`. */
  static sampleByArcLength(p: ReadonlyPolyline3D, segments: number): Vec3[] {
    const count = Math.max(1, Math.floor(segments));
    const total = Polyline3D.length(p);
    const result: Vec3[] = [];
    for (let i = 0; i <= count; i++) {
      result.push(Polyline3D.atArcLength(p, (total * i) / count, new Vec3()));
    }
    return result;
  }

  /** Returns the uniform segment parameter `t` in `[0, 1]` of the closest point on `p` to `point`. */
  static closestPointToPointParameter(p: ReadonlyPolyline3D, point: ReadonlyVec3): number {
    const pts = p.points;
    const n = pts.length;
    const segCount = getSegmentCount(pts, p.closed);
    if (segCount === 0) {
      return 0;
    }
    const px = point.x;
    const py = point.y;
    const pz = point.z;
    let bestDistSq = Infinity;
    let bestSeg = 0;
    let bestLocalT = 0;

    for (let i = 0; i < segCount; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const dz = b.z - a.z;
      const lenSq = dx * dx + dy * dy + dz * dz;
      const localT =
        lenSq > GEOM_EPS * GEOM_EPS
          ? Math.max(0, Math.min(1, ((px - a.x) * dx + (py - a.y) * dy + (pz - a.z) * dz) / lenSq))
          : 0;
      const cx = a.x + dx * localT - px;
      const cy = a.y + dy * localT - py;
      const cz = a.z + dz * localT - pz;
      const dSq = cx * cx + cy * cy + cz * cz;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestSeg = i;
        bestLocalT = localT;
      }
    }
    return (bestSeg + bestLocalT) / segCount;
  }

  /** Returns the arc-length distance `s` in `[0, length]` of the closest point on `p` to `point`. */
  static closestPointToPointArcLength(p: ReadonlyPolyline3D, point: ReadonlyVec3): number {
    const t = Polyline3D.closestPointToPointParameter(p, point);
    return Polyline3D.parameterToArcLength(p, t);
  }

  /** Writes the closest point on `p` to `point` into `out`. */
  static closestPointToPoint(p: ReadonlyPolyline3D, point: ReadonlyVec3, out = new Vec3()): Vec3 {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return out.set(0, 0, 0);
    }
    if (n === 1) {
      return out.set(pts[0].x, pts[0].y, pts[0].z);
    }
    const segCount = p.closed ? n : n - 1;
    const px = point.x;
    const py = point.y;
    const pz = point.z;
    let bestDistSq = Infinity;
    let bestX = pts[0].x;
    let bestY = pts[0].y;
    let bestZ = pts[0].z;

    for (let i = 0; i < segCount; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const dz = b.z - a.z;
      const lenSq = dx * dx + dy * dy + dz * dz;
      let cx = a.x;
      let cy = a.y;
      let cz = a.z;
      if (lenSq > GEOM_EPS * GEOM_EPS) {
        const localT = Math.max(
          0,
          Math.min(1, ((px - a.x) * dx + (py - a.y) * dy + (pz - a.z) * dz) / lenSq),
        );
        cx += dx * localT;
        cy += dy * localT;
        cz += dz * localT;
      }
      const ex = cx - px;
      const ey = cy - py;
      const ez = cz - pz;
      const dSq = ex * ex + ey * ey + ez * ez;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestX = cx;
        bestY = cy;
        bestZ = cz;
      }
    }
    return out.set(bestX, bestY, bestZ);
  }

  /** Returns the squared Euclidean distance from `p` to `point`. */
  static distanceToPointSq(p: ReadonlyPolyline3D, point: ReadonlyVec3): number {
    const pts = p.points;
    const n = pts.length;
    if (n === 0) {
      return Infinity;
    }
    if (n === 1) {
      const dx = point.x - pts[0].x;
      const dy = point.y - pts[0].y;
      const dz = point.z - pts[0].z;
      return dx * dx + dy * dy + dz * dz;
    }
    const segCount = p.closed ? n : n - 1;
    const px = point.x;
    const py = point.y;
    const pz = point.z;
    let bestDistSq = Infinity;

    for (let i = 0; i < segCount; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const dz = b.z - a.z;
      const lenSq = dx * dx + dy * dy + dz * dz;
      let cx = a.x;
      let cy = a.y;
      let cz = a.z;
      if (lenSq > GEOM_EPS * GEOM_EPS) {
        const localT = Math.max(
          0,
          Math.min(1, ((px - a.x) * dx + (py - a.y) * dy + (pz - a.z) * dz) / lenSq),
        );
        cx += dx * localT;
        cy += dy * localT;
        cz += dz * localT;
      }
      const ex = cx - px;
      const ey = cy - py;
      const ez = cz - pz;
      const dSq = ex * ex + ey * ey + ez * ez;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
      }
    }
    return bestDistSq;
  }

  /** Returns the Euclidean distance from `p` to `point`. */
  static distanceToPoint(p: ReadonlyPolyline3D, point: ReadonlyVec3): number {
    return Math.sqrt(Polyline3D.distanceToPointSq(p, point));
  }

  /** Reverses `p` into `out`. */
  static flip(p: ReadonlyPolyline3D, out = new Polyline3D()): Polyline3D {
    return out.copy(p).flip();
  }

  /** Translates `p` by `offset` into `out`. */
  static translate(
    p: ReadonlyPolyline3D,
    offset: ReadonlyVec3,
    out = new Polyline3D(),
  ): Polyline3D {
    return out.copy(p).translate(offset);
  }

  /** Scales `p` around optional `pivot` by `factor` into `out`. */
  static scale(
    p: ReadonlyPolyline3D,
    factor: number,
    pivot?: ReadonlyVec3,
    out = new Polyline3D(),
  ): Polyline3D {
    return out.copy(p).scale(factor, pivot);
  }

  /** Rotates `p` by quaternion `q` around optional `pivot` into `out`. */
  static rotate(
    p: ReadonlyPolyline3D,
    q: ReadonlyQuat,
    pivot?: ReadonlyVec3,
    out = new Polyline3D(),
  ): Polyline3D {
    return out.copy(p).rotate(q, pivot);
  }

  /** Transforms `p` by `Transform3D` `t` into `out`. */
  static transformByTransform3D(
    p: ReadonlyPolyline3D,
    t: ReadonlyTransform3D,
    out = new Polyline3D(),
  ): Polyline3D {
    return out.copy(p).transformByTransform3D(t);
  }

  /** Transforms `p` by affine `Mat4` `m` into `out`. */
  static transformByMat4(
    p: ReadonlyPolyline3D,
    m: ReadonlyMat4,
    out = new Polyline3D(),
  ): Polyline3D {
    return out.copy(p).transformByMat4(m);
  }

  /** Simplifies `p` using 3D Ramer-Douglas-Peucker with `tolerance` into `out`. */
  static simplify(p: ReadonlyPolyline3D, tolerance: number, out = new Polyline3D()): Polyline3D {
    return out.copy(p).simplify(tolerance);
  }

  /** Returns `true` if `a` and `b` have identical `closed` flags and strictly equal points. */
  static equals(a: ReadonlyPolyline3D, b: ReadonlyPolyline3D): boolean {
    if (a.closed !== b.closed || a.points.length !== b.points.length) {
      return false;
    }
    for (let i = 0; i < a.points.length; i++) {
      if (
        a.points[i].x !== b.points[i].x ||
        a.points[i].y !== b.points[i].y ||
        a.points[i].z !== b.points[i].z
      ) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if `a` and `b` have identical `closed` flags and points within `epsilon`. */
  static approxEquals(
    a: ReadonlyPolyline3D,
    b: ReadonlyPolyline3D,
    epsilon = Polyline3D.EPSILON,
  ): boolean {
    if (a.closed !== b.closed || a.points.length !== b.points.length) {
      return false;
    }
    for (let i = 0; i < a.points.length; i++) {
      if (
        Math.abs(a.points[i].x - b.points[i].x) > epsilon ||
        Math.abs(a.points[i].y - b.points[i].y) > epsilon ||
        Math.abs(a.points[i].z - b.points[i].z) > epsilon
      ) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all point coordinates in `p` are finite numbers. */
  static isFinite(p: ReadonlyPolyline3D): boolean {
    for (let i = 0; i < p.points.length; i++) {
      if (
        !Number.isFinite(p.points[i].x) ||
        !Number.isFinite(p.points[i].y) ||
        !Number.isFinite(p.points[i].z)
      ) {
        return false;
      }
    }
    return true;
  }
}
