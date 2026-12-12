import type { MutableArrayLike } from "../core/types.js";
import { EPSILON } from "../core/scalar.js";
import { AABB3D } from "../geometry/3d/AABB3D.js";
import type { ReadonlyMat4 } from "../linear/Mat4.js";
import type { ReadonlyQuat } from "../linear/Quat.js";
import type { ReadonlyVec3, Vec3Like } from "../linear/Vec3.js";
import { Vec3 } from "../linear/Vec3.js";
import type { ReadonlyTransform3D } from "../transform/Transform3D.js";
import { Bezier3D } from "./Bezier3D.js";
import type { CatmullRomType } from "./CatmullRom2D.js";
import { Polyline3D } from "./Polyline3D.js";

/** A mutable 3D Catmull-Rom spline-like object. */
export interface CatmullRom3DLike {
  points: Vec3Like[];
  closed: boolean;
  curveType: CatmullRomType;
  tension: number;
}

/** A read-only 3D Catmull-Rom spline-like object. */
export interface ReadonlyCatmullRom3D {
  readonly points: readonly ReadonlyVec3[];
  readonly closed: boolean;
  readonly curveType: CatmullRomType;
  readonly tension: number;
}

const GEOM_EPS = 1e-12;
const ONE_THIRD = 1 / 3;
const DEFAULT_ARC_STEPS = 16;

const scratchBezier = /* @__PURE__ */ new Bezier3D();
const scratchBox = /* @__PURE__ */ new AABB3D();
const scratchPt = /* @__PURE__ */ new Vec3();

function getSegmentCount(points: readonly ReadonlyVec3[], closed: boolean): number {
  const n = points.length;
  if (n < 2) {
    return 0;
  }
  return closed ? n : n - 1;
}

/**
 * Converts segment `segIdx` of `curve` into its algebraically identical cubic Bézier `out`.
 * Uses generalized Barry-Goldman / Yuksel knot parameterization (`uniform`, `centripetal`, `chordal`).
 */
function fillSegmentBezier3D(curve: ReadonlyCatmullRom3D, segIdx: number, out: Bezier3D): Bezier3D {
  const pts = curve.points;
  const n = pts.length;
  const p1 = pts[segIdx];
  const p2 = pts[(segIdx + 1) % n];

  let p0x: number;
  let p0y: number;
  let p0z: number;
  let p3x: number;
  let p3y: number;
  let p3z: number;

  if (curve.closed) {
    const p0 = pts[(segIdx - 1 + n) % n];
    const p3 = pts[(segIdx + 2) % n];
    p0x = p0.x;
    p0y = p0.y;
    p0z = p0.z;
    p3x = p3.x;
    p3y = p3.y;
    p3z = p3.z;
  } else {
    if (segIdx > 0) {
      const p0 = pts[segIdx - 1];
      p0x = p0.x;
      p0y = p0.y;
      p0z = p0.z;
    } else {
      p0x = 2 * p1.x - p2.x;
      p0y = 2 * p1.y - p2.y;
      p0z = 2 * p1.z - p2.z;
    }
    if (segIdx + 2 < n) {
      const p3 = pts[segIdx + 2];
      p3x = p3.x;
      p3y = p3.y;
      p3z = p3.z;
    } else {
      p3x = 2 * p2.x - p1.x;
      p3y = 2 * p2.y - p1.y;
      p3z = 2 * p2.z - p1.z;
    }
  }

  let dt0 = 1;
  let dt1 = 1;
  let dt2 = 1;

  if (curve.curveType !== "uniform") {
    const d01 = Math.hypot(p1.x - p0x, p1.y - p0y, p1.z - p0z);
    const d12 = Math.hypot(p2.x - p1.x, p2.y - p1.y, p2.z - p1.z);
    const d23 = Math.hypot(p3x - p2.x, p3y - p2.y, p3z - p2.z);

    if (curve.curveType === "centripetal") {
      dt0 = Math.sqrt(d01);
      dt1 = Math.sqrt(d12);
      dt2 = Math.sqrt(d23);
    } else {
      dt0 = d01;
      dt1 = d12;
      dt2 = d23;
    }

    if (dt1 <= GEOM_EPS) {
      out.p0.set(p1.x, p1.y, p1.z);
      out.p1.set(p1.x, p1.y, p1.z);
      out.p2.set(p2.x, p2.y, p2.z);
      out.p3.set(p2.x, p2.y, p2.z);
      return out;
    }
    if (dt0 <= GEOM_EPS) dt0 = dt1;
    if (dt2 <= GEOM_EPS) dt2 = dt1;
  }

  const s = 1 - curve.tension;
  const inv0 = 1 / dt0;
  const inv1 = 1 / dt1;
  const inv2 = 1 / dt2;
  const inv01 = 1 / (dt0 + dt1);
  const inv12 = 1 / (dt1 + dt2);

  const m1x = s * dt1 * ((p1.x - p0x) * inv0 - (p2.x - p0x) * inv01 + (p2.x - p1.x) * inv1);
  const m1y = s * dt1 * ((p1.y - p0y) * inv0 - (p2.y - p0y) * inv01 + (p2.y - p1.y) * inv1);
  const m1z = s * dt1 * ((p1.z - p0z) * inv0 - (p2.z - p0z) * inv01 + (p2.z - p1.z) * inv1);

  const m2x = s * dt1 * ((p2.x - p1.x) * inv1 - (p3x - p1.x) * inv12 + (p3x - p2.x) * inv2);
  const m2y = s * dt1 * ((p2.y - p1.y) * inv1 - (p3y - p1.y) * inv12 + (p3y - p2.y) * inv2);
  const m2z = s * dt1 * ((p2.z - p1.z) * inv1 - (p3z - p1.z) * inv12 + (p3z - p2.z) * inv2);

  out.p0.set(p1.x, p1.y, p1.z);
  out.p1.set(p1.x + m1x * ONE_THIRD, p1.y + m1y * ONE_THIRD, p1.z + m1z * ONE_THIRD);
  out.p2.set(p2.x - m2x * ONE_THIRD, p2.y - m2y * ONE_THIRD, p2.z - m2z * ONE_THIRD);
  out.p3.set(p2.x, p2.y, p2.z);
  return out;
}

function buildArcLengths3D(curve: ReadonlyCatmullRom3D, stepsPerSegment: number): Float64Array {
  const segCount = getSegmentCount(curve.points, curve.closed);
  const table = new Float64Array(segCount + 1);
  let total = 0;
  for (let i = 0; i < segCount; i++) {
    fillSegmentBezier3D(curve, i, scratchBezier);
    total += Bezier3D.length(scratchBezier, stepsPerSegment);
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

function mapParamToSegment(segCount: number, t: number): { segIdx: number; localT: number } {
  const clamped = t <= 0 ? 0 : t >= 1 ? 1 : t;
  const scaled = clamped * segCount;
  let segIdx = Math.floor(scaled);
  let localT = scaled - segIdx;
  if (segIdx >= segCount) {
    segIdx = segCount - 1;
    localT = 1;
  }
  return { segIdx, localT };
}

/**
 * 3D interpolating piecewise cubic Catmull-Rom spline (`CatmullRom3D`, right-handed, Y-up).
 *
 * Supports `"centripetal"` (default, cusp-free), `"uniform"`, and `"chordal"` knot parameterizations,
 * open and closed loops, optional `tension` (`0` = standard Catmull-Rom, `1` = linear),
 * exact cubic Bézier conversion (`getSegmentBezier` / `toBeziers`), analytical tight bounds,
 * Frenet-Serret frame (`getTangent` / `getNormal` / `getBinormal`), and cached arc-length lookup.
 */
export class CatmullRom3D implements CatmullRom3DLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;

  /** Frozen empty open centripetal Catmull-Rom spline. */
  static readonly EMPTY: ReadonlyCatmullRom3D = /* @__PURE__ */ (() => {
    const c = new CatmullRom3D();
    Object.freeze(c.points);
    return Object.freeze(c);
  })();

  //////// Properties

  points: Vec3[];
  closed: boolean;
  curveType: CatmullRomType;
  tension: number;

  private arcLengthsCache: Float64Array | null = null;
  private arcLengthsSteps = 0;

  //////// Constructor

  /**
   * Creates a new 3D Catmull-Rom spline by deep-copying `points`.
   * Defaults to an empty open `"centripetal"` spline with `tension = 0`.
   */
  constructor(
    points?: ArrayLike<ReadonlyVec3>,
    closed = false,
    curveType: CatmullRomType = "centripetal",
    tension = 0,
  ) {
    this.points = [];
    this.closed = closed;
    this.curveType = curveType;
    this.tension = tension;
    if (points) {
      for (let i = 0; i < points.length; i++) {
        const v = points[i];
        this.points.push(new Vec3(v.x, v.y, v.z));
      }
    }
  }

  //////// Public mutators

  /** Replaces `points` with deep copies and optionally updates `closed`, `curveType`, and `tension`. */
  set(
    points: ArrayLike<ReadonlyVec3>,
    closed?: boolean,
    curveType?: CatmullRomType,
    tension?: number,
  ): this {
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
    if (closed !== undefined) this.closed = closed;
    if (curveType !== undefined) this.curveType = curveType;
    if (tension !== undefined) this.tension = tension;
    this.arcLengthsCache = null;
    return this;
  }

  /** Sets whether this spline forms a smooth closed loop. */
  setClosed(closed: boolean): this {
    if (this.closed !== closed) {
      this.closed = closed;
      this.arcLengthsCache = null;
    }
    return this;
  }

  /** Sets the knot parameterization (`"centripetal"`, `"uniform"`, or `"chordal"`). */
  setCurveType(curveType: CatmullRomType): this {
    if (this.curveType !== curveType) {
      this.curveType = curveType;
      this.arcLengthsCache = null;
    }
    return this;
  }

  /** Sets the spline tension (`0` = standard Catmull-Rom, `1` = straight linear segments). */
  setTension(tension: number): this {
    if (this.tension !== tension) {
      this.tension = tension;
      this.arcLengthsCache = null;
    }
    return this;
  }

  /** Appends a copy of `p` to the end of this spline. */
  addPoint(p: ReadonlyVec3): this {
    this.points.push(new Vec3(p.x, p.y, p.z));
    this.arcLengthsCache = null;
    return this;
  }

  /** Updates the `index`-th control point in place to `p`. */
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

  /** Removes the control point at `index`. */
  removePoint(index: number): this {
    if (index >= 0 && index < this.points.length) {
      this.points.splice(index, 1);
      this.arcLengthsCache = null;
    }
    return this;
  }

  /** Removes all control points and resets `closed` to `false`. */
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

  /** Deep-copies `c` into this spline. */
  copy(c: ReadonlyCatmullRom3D): this {
    return this.set(c.points, c.closed, c.curveType, c.tension);
  }

  /** Returns a deep-copied `CatmullRom3D`. */
  clone(): CatmullRom3D {
    return new CatmullRom3D(this.points, this.closed, this.curveType, this.tension);
  }

  /**
   * Reads `count` 3D control points (`[x0, y0, z0, x1, y1, z1, ...]`) from an interleaved array/TypedArray
   * starting at `offset`.
   */
  fromArray(
    array: ArrayLike<number>,
    offset = 0,
    count?: number,
    closed = false,
    curveType: CatmullRomType = "centripetal",
    tension = 0,
  ): this {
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
    this.curveType = curveType;
    this.tension = tension;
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

  //////// Topology & conversions

  /** Returns the number of control points. */
  pointCount(): number {
    return this.points.length;
  }

  /** Returns the number of cubic spline segments (`0` if fewer than 2 points; `n` when closed, `n - 1` when open). */
  segmentCount(): number {
    return getSegmentCount(this.points, this.closed);
  }

  /** Returns `true` if this spline has no control points. */
  isEmpty(): boolean {
    return this.points.length === 0;
  }

  /** Writes the `index`-th control point into `out` (`(0, 0, 0)` if out of bounds). */
  getPoint(index: number, out = new Vec3()): Vec3 {
    if (index < 0 || index >= this.points.length) {
      return out.set(0, 0, 0);
    }
    const p = this.points[index];
    return out.set(p.x, p.y, p.z);
  }

  /** Writes the exact equivalent cubic `Bezier3D` for segment `segmentIndex` into `out`. */
  getSegmentBezier(segmentIndex: number, out = new Bezier3D()): Bezier3D {
    return CatmullRom3D.getSegmentBezier(this, segmentIndex, out);
  }

  /** Converts all segments of this spline into an array of exact equivalent `Bezier3D` curves. */
  toBeziers(): Bezier3D[] {
    return CatmullRom3D.toBeziers(this);
  }

  /** Tessellates this spline into a `Polyline3D` with `segmentsPerSpan` subdivisions per spline segment. */
  toPolyline(segmentsPerSpan = 16, out = new Polyline3D()): Polyline3D {
    return CatmullRom3D.toPolyline(this, segmentsPerSpan, out);
  }

  /**
   * Returns the cached cumulative arc-length table `[0, l1, l1+l2, ..., totalLength]`
   * of length `segmentCount() + 1` using 5-point Gauss-Legendre quadrature per segment.
   */
  getArcLengths(stepsPerSegment = DEFAULT_ARC_STEPS): Float64Array {
    const steps = Math.max(1, Math.floor(stepsPerSegment));
    if (this.arcLengthsCache === null || this.arcLengthsSteps !== steps) {
      this.arcLengthsCache = buildArcLengths3D(this, steps);
      this.arcLengthsSteps = steps;
    }
    return this.arcLengthsCache;
  }

  //////// Evaluation & derivatives

  /** Evaluates the spline position at global parameter `t` in `[0, 1]` into `out`. */
  at(t: number, out = new Vec3()): Vec3 {
    return CatmullRom3D.at(this, t, out);
  }

  /** Evaluates the first derivative `dP/dt` at global parameter `t` in `[0, 1]` into `out`. */
  derivative(t: number, out = new Vec3()): Vec3 {
    return CatmullRom3D.derivative(this, t, out);
  }

  /** Evaluates the second derivative `d²P/dt²` at global parameter `t` in `[0, 1]` into `out`. */
  secondDerivative(t: number, out = new Vec3()): Vec3 {
    return CatmullRom3D.secondDerivative(this, t, out);
  }

  /** Writes the unit tangent vector at global parameter `t` into `out` (`(0, 0, 0)` if degenerate). */
  getTangent(t: number, out = new Vec3()): Vec3 {
    return CatmullRom3D.getTangent(this, t, out);
  }

  /** Writes the Frenet-Serret principal unit normal at global parameter `t` into `out`. */
  getNormal(t: number, out = new Vec3()): Vec3 {
    return CatmullRom3D.getNormal(this, t, out);
  }

  /** Writes the Frenet-Serret unit binormal at global parameter `t` into `out`. */
  getBinormal(t: number, out = new Vec3()): Vec3 {
    return CatmullRom3D.getBinormal(this, t, out);
  }

  /** Returns the unsigned curvature at global parameter `t` (`0` if degenerate). */
  curvature(t: number): number {
    return CatmullRom3D.curvature(this, t);
  }

  //////// Arc-length parameterization, bounds & sampling

  /** Returns the total arc length of this spline (cached). */
  length(stepsPerSegment = DEFAULT_ARC_STEPS): number {
    const table = this.getArcLengths(stepsPerSegment);
    return table[table.length - 1];
  }

  /** Maps arc-length distance `s` (clamped to `[0, length]`) to global parameter `t` in `[0, 1]`. */
  arcLengthToParameter(s: number, stepsPerSegment = DEFAULT_ARC_STEPS): number {
    return CatmullRom3D.arcLengthToParameter(this, s, stepsPerSegment);
  }

  /** Maps global parameter `t` in `[0, 1]` to arc-length distance `s` in `[0, length]`. */
  parameterToArcLength(t: number, stepsPerSegment = DEFAULT_ARC_STEPS): number {
    return CatmullRom3D.parameterToArcLength(this, t, stepsPerSegment);
  }

  /** Evaluates the point at arc-length distance `s` into `out`. */
  atArcLength(s: number, stepsPerSegment = DEFAULT_ARC_STEPS, out = new Vec3()): Vec3 {
    return CatmullRom3D.atArcLength(this, s, stepsPerSegment, out);
  }

  /** Evaluates the point at normalized arc-length fraction `u` in `[0, 1]` into `out`. */
  atNormalizedArcLength(u: number, stepsPerSegment = DEFAULT_ARC_STEPS, out = new Vec3()): Vec3 {
    return CatmullRom3D.atNormalizedArcLength(this, u, stepsPerSegment, out);
  }

  /** Writes the unit tangent at arc-length distance `s` into `out`. */
  getTangentAtArcLength(s: number, stepsPerSegment = DEFAULT_ARC_STEPS, out = new Vec3()): Vec3 {
    return CatmullRom3D.getTangentAtArcLength(this, s, stepsPerSegment, out);
  }

  /** Writes the Frenet-Serret principal unit normal at arc-length distance `s` into `out`. */
  getNormalAtArcLength(s: number, stepsPerSegment = DEFAULT_ARC_STEPS, out = new Vec3()): Vec3 {
    return CatmullRom3D.getNormalAtArcLength(this, s, stepsPerSegment, out);
  }

  /** Writes the Frenet-Serret unit binormal at arc-length distance `s` into `out`. */
  getBinormalAtArcLength(s: number, stepsPerSegment = DEFAULT_ARC_STEPS, out = new Vec3()): Vec3 {
    return CatmullRom3D.getBinormalAtArcLength(this, s, stepsPerSegment, out);
  }

  /** Writes the exact analytical tight axis-aligned bounding box of this spline into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return CatmullRom3D.getBounds(this, out);
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  sample(segments: number): Vec3[] {
    return CatmullRom3D.sample(this, segments);
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along this spline. */
  sampleByArcLength(segments: number, stepsPerSegment = DEFAULT_ARC_STEPS): Vec3[] {
    return CatmullRom3D.sampleByArcLength(this, segments, stepsPerSegment);
  }

  //////// Transformations (in-place)

  /** Reverses the spline direction in place. */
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

  /** Translates all control points by `offset`. */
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

  /** Scales all control points around `pivot` (defaults to origin `(0, 0, 0)`) by `factor`. */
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

  /** Rotates all control points by unit quaternion `q` around `pivot` (defaults to origin `(0, 0, 0)`). */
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

  /** Transforms all control points by a 3D TRS transform `t`. */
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

  /** Transforms all control points by a 3D affine 4x4 column-major matrix `m`. */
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

  /** Returns the global parameter `t` in `[0, 1]` of the closest point on this spline to `p`. */
  closestPointToPointParameter(p: ReadonlyVec3, samplesPerSegment = 16): number {
    return CatmullRom3D.closestPointToPointParameter(this, p, samplesPerSegment);
  }

  /** Writes the closest point on this spline to `p` into `out`. */
  closestPointToPoint(p: ReadonlyVec3, samplesPerSegment = 16, out = new Vec3()): Vec3 {
    return CatmullRom3D.closestPointToPoint(this, p, samplesPerSegment, out);
  }

  /** Returns the squared Euclidean distance from this spline to `p`. */
  distanceToPointSq(p: ReadonlyVec3, samplesPerSegment = 16): number {
    return CatmullRom3D.distanceToPointSq(this, p, samplesPerSegment);
  }

  /** Returns the Euclidean distance from this spline to `p`. */
  distanceToPoint(p: ReadonlyVec3, samplesPerSegment = 16): number {
    return CatmullRom3D.distanceToPoint(this, p, samplesPerSegment);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if `other` has identical settings and strictly equal control points. */
  equals(other: ReadonlyCatmullRom3D): boolean {
    return CatmullRom3D.equals(this, other);
  }

  /** Returns `true` if `other` has identical settings and control points/tension within `epsilon`. */
  approxEquals(other: ReadonlyCatmullRom3D, epsilon = CatmullRom3D.EPSILON): boolean {
    return CatmullRom3D.approxEquals(this, other, epsilon);
  }

  /** Returns `true` if all control points and `tension` are finite numbers. */
  isFinite(): boolean {
    return CatmullRom3D.isFinite(this);
  }

  toString(): string {
    return `CatmullRom3D(points: ${this.points.length}, closed: ${this.closed}, type: ${this.curveType}, tension: ${this.tension})`;
  }

  //////// Static constructors & operations

  /** Copies `c` into `out`. */
  static from(c: ReadonlyCatmullRom3D, out = new CatmullRom3D()): CatmullRom3D {
    return out.copy(c);
  }

  /** Reads interleaved 3D control points `[x0, y0, z0, ...]` into `out`. */
  static fromArray(
    array: ArrayLike<number>,
    offset = 0,
    count?: number,
    closed = false,
    curveType: CatmullRomType = "centripetal",
    tension = 0,
    out = new CatmullRom3D(),
  ): CatmullRom3D {
    return out.fromArray(array, offset, count, closed, curveType, tension);
  }

  /** Writes `[x0, y0, z0, ...]` of `c` into `out` starting at `offset`, or returns a new flat `number[]`. */
  static toArray(c: ReadonlyCatmullRom3D): number[];
  static toArray<T extends MutableArrayLike<number>>(
    c: ReadonlyCatmullRom3D,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    c: ReadonlyCatmullRom3D,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    const n = c.points.length;
    if (out === undefined) {
      const result: number[] = [];
      for (let i = 0; i < n; i++) {
        result.push(c.points[i].x, c.points[i].y, c.points[i].z);
      }
      return result;
    }
    for (let i = 0; i < n; i++) {
      const idx = offset + i * 3;
      out[idx] = c.points[i].x;
      out[idx + 1] = c.points[i].y;
      out[idx + 2] = c.points[i].z;
    }
    return out;
  }

  /** Writes the exact equivalent cubic `Bezier3D` for segment `segmentIndex` of `c` into `out`. */
  static getSegmentBezier(
    c: ReadonlyCatmullRom3D,
    segmentIndex: number,
    out = new Bezier3D(),
  ): Bezier3D {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segmentIndex < 0 || segmentIndex >= segCount) {
      return out.zero();
    }
    return fillSegmentBezier3D(c, segmentIndex, out);
  }

  /** Converts all segments of `c` into an array of exact equivalent `Bezier3D` curves. */
  static toBeziers(c: ReadonlyCatmullRom3D): Bezier3D[] {
    const segCount = getSegmentCount(c.points, c.closed);
    const result: Bezier3D[] = [];
    for (let i = 0; i < segCount; i++) {
      result.push(fillSegmentBezier3D(c, i, new Bezier3D()));
    }
    return result;
  }

  /** Tessellates `c` into a `Polyline3D` with `segmentsPerSpan` subdivisions per spline segment. */
  static toPolyline(
    c: ReadonlyCatmullRom3D,
    segmentsPerSpan = 16,
    out = new Polyline3D(),
  ): Polyline3D {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segCount === 0) {
      return out.set(c.points, c.closed);
    }
    const sub = Math.max(1, Math.floor(segmentsPerSpan));
    const pts: Vec3[] = [];
    for (let i = 0; i < segCount; i++) {
      fillSegmentBezier3D(c, i, scratchBezier);
      for (let j = 0; j < sub; j++) {
        pts.push(Bezier3D.at(scratchBezier, j / sub, new Vec3()));
      }
    }
    if (!c.closed) {
      const last = c.points[c.points.length - 1];
      pts.push(new Vec3(last.x, last.y, last.z));
    }
    return out.set(pts, c.closed);
  }

  /** Returns the cumulative arc-length table for `c` (reuses cache when `c instanceof CatmullRom3D`). */
  static getArcLengths(c: ReadonlyCatmullRom3D, stepsPerSegment = DEFAULT_ARC_STEPS): Float64Array {
    if (c instanceof CatmullRom3D) {
      return c.getArcLengths(stepsPerSegment);
    }
    return buildArcLengths3D(c, Math.max(1, Math.floor(stepsPerSegment)));
  }

  /** Evaluates `c` at global parameter `t` in `[0, 1]` into `out`. */
  static at(c: ReadonlyCatmullRom3D, t: number, out = new Vec3()): Vec3 {
    const pts = c.points;
    const n = pts.length;
    if (n === 0) {
      return out.set(0, 0, 0);
    }
    if (n === 1) {
      return out.set(pts[0].x, pts[0].y, pts[0].z);
    }
    const segCount = c.closed ? n : n - 1;
    const { segIdx, localT } = mapParamToSegment(segCount, t);
    fillSegmentBezier3D(c, segIdx, scratchBezier);
    return Bezier3D.at(scratchBezier, localT, out);
  }

  /** Evaluates the first derivative `dP/dt` of `c` at global parameter `t` into `out`. */
  static derivative(c: ReadonlyCatmullRom3D, t: number, out = new Vec3()): Vec3 {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segCount === 0) {
      return out.set(0, 0, 0);
    }
    const { segIdx, localT } = mapParamToSegment(segCount, t);
    fillSegmentBezier3D(c, segIdx, scratchBezier);
    Bezier3D.derivative(scratchBezier, localT, out);
    return out.scale(segCount);
  }

  /** Evaluates the second derivative `d²P/dt²` of `c` at global parameter `t` into `out`. */
  static secondDerivative(c: ReadonlyCatmullRom3D, t: number, out = new Vec3()): Vec3 {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segCount === 0) {
      return out.set(0, 0, 0);
    }
    const { segIdx, localT } = mapParamToSegment(segCount, t);
    fillSegmentBezier3D(c, segIdx, scratchBezier);
    Bezier3D.secondDerivative(scratchBezier, localT, out);
    return out.scale(segCount * segCount);
  }

  /** Writes the unit tangent vector of `c` at global parameter `t` into `out`. */
  static getTangent(c: ReadonlyCatmullRom3D, t: number, out = new Vec3()): Vec3 {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segCount === 0) {
      return out.set(0, 0, 0);
    }
    const { segIdx, localT } = mapParamToSegment(segCount, t);
    fillSegmentBezier3D(c, segIdx, scratchBezier);
    return Bezier3D.getTangent(scratchBezier, localT, out);
  }

  /** Writes the Frenet-Serret principal unit normal of `c` at global parameter `t` into `out`. */
  static getNormal(c: ReadonlyCatmullRom3D, t: number, out = new Vec3()): Vec3 {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segCount === 0) {
      return out.set(0, 0, 0);
    }
    const { segIdx, localT } = mapParamToSegment(segCount, t);
    fillSegmentBezier3D(c, segIdx, scratchBezier);
    return Bezier3D.getNormal(scratchBezier, localT, out);
  }

  /** Writes the Frenet-Serret unit binormal of `c` at global parameter `t` into `out`. */
  static getBinormal(c: ReadonlyCatmullRom3D, t: number, out = new Vec3()): Vec3 {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segCount === 0) {
      return out.set(0, 0, 0);
    }
    const { segIdx, localT } = mapParamToSegment(segCount, t);
    fillSegmentBezier3D(c, segIdx, scratchBezier);
    return Bezier3D.getBinormal(scratchBezier, localT, out);
  }

  /** Returns the unsigned curvature of `c` at global parameter `t`. */
  static curvature(c: ReadonlyCatmullRom3D, t: number): number {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segCount === 0) {
      return 0;
    }
    const { segIdx, localT } = mapParamToSegment(segCount, t);
    fillSegmentBezier3D(c, segIdx, scratchBezier);
    return Bezier3D.curvature(scratchBezier, localT);
  }

  /** Returns the total arc length of `c`. */
  static length(c: ReadonlyCatmullRom3D, stepsPerSegment = DEFAULT_ARC_STEPS): number {
    const table = CatmullRom3D.getArcLengths(c, stepsPerSegment);
    return table[table.length - 1];
  }

  /** Maps arc-length distance `s` (clamped to `[0, length]`) to global parameter `t` in `[0, 1]`. */
  static arcLengthToParameter(
    c: ReadonlyCatmullRom3D,
    s: number,
    stepsPerSegment = DEFAULT_ARC_STEPS,
  ): number {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segCount === 0) {
      return 0;
    }
    const steps = Math.max(1, Math.floor(stepsPerSegment));
    const table = CatmullRom3D.getArcLengths(c, steps);
    const total = table[segCount];
    if (total <= GEOM_EPS || s <= 0) {
      return 0;
    }
    if (s >= total) {
      return 1;
    }
    const segIdx = findArcLengthSegment(table, segCount, s);
    const localS = s - table[segIdx];
    fillSegmentBezier3D(c, segIdx, scratchBezier);
    const localT = Bezier3D.arcLengthToParameter(scratchBezier, localS, steps);
    return (segIdx + localT) / segCount;
  }

  /** Maps global parameter `t` in `[0, 1]` to arc-length distance `s` in `[0, length]`. */
  static parameterToArcLength(
    c: ReadonlyCatmullRom3D,
    t: number,
    stepsPerSegment = DEFAULT_ARC_STEPS,
  ): number {
    const segCount = getSegmentCount(c.points, c.closed);
    if (segCount === 0) {
      return 0;
    }
    const steps = Math.max(1, Math.floor(stepsPerSegment));
    const table = CatmullRom3D.getArcLengths(c, steps);
    if (t <= 0) {
      return 0;
    }
    if (t >= 1) {
      return table[segCount];
    }
    const { segIdx, localT } = mapParamToSegment(segCount, t);
    if (localT <= 0) {
      return table[segIdx];
    }
    if (localT >= 1) {
      return table[segIdx + 1];
    }
    fillSegmentBezier3D(c, segIdx, scratchBezier);
    const sub = Bezier3D.subCurve(scratchBezier, 0, localT, scratchBezier);
    return table[segIdx] + Bezier3D.length(sub, steps);
  }

  /** Evaluates `c` at arc-length distance `s` into `out`. */
  static atArcLength(
    c: ReadonlyCatmullRom3D,
    s: number,
    stepsPerSegment = DEFAULT_ARC_STEPS,
    out = new Vec3(),
  ): Vec3 {
    const t = CatmullRom3D.arcLengthToParameter(c, s, stepsPerSegment);
    return CatmullRom3D.at(c, t, out);
  }

  /** Evaluates `c` at normalized arc-length fraction `u` in `[0, 1]` into `out`. */
  static atNormalizedArcLength(
    c: ReadonlyCatmullRom3D,
    u: number,
    stepsPerSegment = DEFAULT_ARC_STEPS,
    out = new Vec3(),
  ): Vec3 {
    const total = CatmullRom3D.length(c, stepsPerSegment);
    return CatmullRom3D.atArcLength(c, u * total, stepsPerSegment, out);
  }

  /** Writes the unit tangent vector of `c` at arc-length distance `s` into `out`. */
  static getTangentAtArcLength(
    c: ReadonlyCatmullRom3D,
    s: number,
    stepsPerSegment = DEFAULT_ARC_STEPS,
    out = new Vec3(),
  ): Vec3 {
    const t = CatmullRom3D.arcLengthToParameter(c, s, stepsPerSegment);
    return CatmullRom3D.getTangent(c, t, out);
  }

  /** Writes the Frenet-Serret principal unit normal of `c` at arc-length distance `s` into `out`. */
  static getNormalAtArcLength(
    c: ReadonlyCatmullRom3D,
    s: number,
    stepsPerSegment = DEFAULT_ARC_STEPS,
    out = new Vec3(),
  ): Vec3 {
    const t = CatmullRom3D.arcLengthToParameter(c, s, stepsPerSegment);
    return CatmullRom3D.getNormal(c, t, out);
  }

  /** Writes the Frenet-Serret unit binormal of `c` at arc-length distance `s` into `out`. */
  static getBinormalAtArcLength(
    c: ReadonlyCatmullRom3D,
    s: number,
    stepsPerSegment = DEFAULT_ARC_STEPS,
    out = new Vec3(),
  ): Vec3 {
    const t = CatmullRom3D.arcLengthToParameter(c, s, stepsPerSegment);
    return CatmullRom3D.getBinormal(c, t, out);
  }

  /** Writes the exact analytical tight axis-aligned bounding box of `c` into `out`. */
  static getBounds(c: ReadonlyCatmullRom3D, out = new AABB3D()): AABB3D {
    const pts = c.points;
    const n = pts.length;
    if (n === 0) {
      return out.makeEmpty();
    }
    if (n === 1) {
      out.min.set(pts[0].x, pts[0].y, pts[0].z);
      out.max.set(pts[0].x, pts[0].y, pts[0].z);
      return out;
    }
    const segCount = c.closed ? n : n - 1;
    let minX = Infinity;
    let minY = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    let maxZ = -Infinity;
    for (let i = 0; i < segCount; i++) {
      fillSegmentBezier3D(c, i, scratchBezier);
      Bezier3D.getBounds(scratchBezier, scratchBox);
      if (scratchBox.min.x < minX) minX = scratchBox.min.x;
      if (scratchBox.min.y < minY) minY = scratchBox.min.y;
      if (scratchBox.min.z < minZ) minZ = scratchBox.min.z;
      if (scratchBox.max.x > maxX) maxX = scratchBox.max.x;
      if (scratchBox.max.y > maxY) maxY = scratchBox.max.y;
      if (scratchBox.max.z > maxZ) maxZ = scratchBox.max.z;
    }
    out.min.set(minX, minY, minZ);
    out.max.set(maxX, maxY, maxZ);
    return out;
  }

  /** Samples `segments + 1` points at uniform parameter intervals `t = i / segments`. */
  static sample(c: ReadonlyCatmullRom3D, segments: number): Vec3[] {
    const count = Math.max(1, Math.floor(segments));
    const result: Vec3[] = [];
    for (let i = 0; i <= count; i++) {
      result.push(CatmullRom3D.at(c, i / count, new Vec3()));
    }
    return result;
  }

  /** Samples `segments + 1` points at uniform arc-length intervals along `c`. */
  static sampleByArcLength(
    c: ReadonlyCatmullRom3D,
    segments: number,
    stepsPerSegment = DEFAULT_ARC_STEPS,
  ): Vec3[] {
    const count = Math.max(1, Math.floor(segments));
    const total = CatmullRom3D.length(c, stepsPerSegment);
    const result: Vec3[] = [];
    for (let i = 0; i <= count; i++) {
      result.push(CatmullRom3D.atArcLength(c, (total * i) / count, stepsPerSegment, new Vec3()));
    }
    return result;
  }

  /** Returns the global parameter `t` in `[0, 1]` of the closest point on `c` to `point`. */
  static closestPointToPointParameter(
    c: ReadonlyCatmullRom3D,
    point: ReadonlyVec3,
    samplesPerSegment = 16,
  ): number {
    const segCount = getSegmentCount(c.points, c.closed);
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
      fillSegmentBezier3D(c, i, scratchBezier);
      Bezier3D.getControlBounds(scratchBezier, scratchBox);
      if (scratchBox.distanceToPointSq(point) >= bestDistSq) {
        continue;
      }
      const localT = Bezier3D.closestPointToPointParameter(scratchBezier, point, samplesPerSegment);
      Bezier3D.at(scratchBezier, localT, scratchPt);
      const dx = scratchPt.x - px;
      const dy = scratchPt.y - py;
      const dz = scratchPt.z - pz;
      const dSq = dx * dx + dy * dy + dz * dz;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestSeg = i;
        bestLocalT = localT;
      }
    }
    return (bestSeg + bestLocalT) / segCount;
  }

  /** Writes the closest point on `c` to `point` into `out`. */
  static closestPointToPoint(
    c: ReadonlyCatmullRom3D,
    point: ReadonlyVec3,
    samplesPerSegment = 16,
    out = new Vec3(),
  ): Vec3 {
    if (c.points.length === 0) {
      return out.set(0, 0, 0);
    }
    if (c.points.length === 1) {
      return out.set(c.points[0].x, c.points[0].y, c.points[0].z);
    }
    const t = CatmullRom3D.closestPointToPointParameter(c, point, samplesPerSegment);
    return CatmullRom3D.at(c, t, out);
  }

  /** Returns the squared Euclidean distance from `c` to `point`. */
  static distanceToPointSq(
    c: ReadonlyCatmullRom3D,
    point: ReadonlyVec3,
    samplesPerSegment = 16,
  ): number {
    if (c.points.length === 0) {
      return Infinity;
    }
    CatmullRom3D.closestPointToPoint(c, point, samplesPerSegment, scratchPt);
    const dx = scratchPt.x - point.x;
    const dy = scratchPt.y - point.y;
    const dz = scratchPt.z - point.z;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Returns the Euclidean distance from `c` to `point`. */
  static distanceToPoint(
    c: ReadonlyCatmullRom3D,
    point: ReadonlyVec3,
    samplesPerSegment = 16,
  ): number {
    return Math.sqrt(CatmullRom3D.distanceToPointSq(c, point, samplesPerSegment));
  }

  /** Reverses `c` into `out`. */
  static flip(c: ReadonlyCatmullRom3D, out = new CatmullRom3D()): CatmullRom3D {
    return out.copy(c).flip();
  }

  /** Translates `c` by `offset` into `out`. */
  static translate(
    c: ReadonlyCatmullRom3D,
    offset: ReadonlyVec3,
    out = new CatmullRom3D(),
  ): CatmullRom3D {
    return out.copy(c).translate(offset);
  }

  /** Scales `c` around optional `pivot` by `factor` into `out`. */
  static scale(
    c: ReadonlyCatmullRom3D,
    factor: number,
    pivot?: ReadonlyVec3,
    out = new CatmullRom3D(),
  ): CatmullRom3D {
    return out.copy(c).scale(factor, pivot);
  }

  /** Rotates `c` by quaternion `q` around optional `pivot` into `out`. */
  static rotate(
    c: ReadonlyCatmullRom3D,
    q: ReadonlyQuat,
    pivot?: ReadonlyVec3,
    out = new CatmullRom3D(),
  ): CatmullRom3D {
    return out.copy(c).rotate(q, pivot);
  }

  /** Transforms `c` by `Transform3D` `t` into `out`. */
  static transformByTransform3D(
    c: ReadonlyCatmullRom3D,
    t: ReadonlyTransform3D,
    out = new CatmullRom3D(),
  ): CatmullRom3D {
    return out.copy(c).transformByTransform3D(t);
  }

  /** Transforms `c` by affine `Mat4` `m` into `out`. */
  static transformByMat4(
    c: ReadonlyCatmullRom3D,
    m: ReadonlyMat4,
    out = new CatmullRom3D(),
  ): CatmullRom3D {
    return out.copy(c).transformByMat4(m);
  }

  /** Returns `true` if `a` and `b` have identical settings and strictly equal control points. */
  static equals(a: ReadonlyCatmullRom3D, b: ReadonlyCatmullRom3D): boolean {
    if (
      a.closed !== b.closed ||
      a.curveType !== b.curveType ||
      a.tension !== b.tension ||
      a.points.length !== b.points.length
    ) {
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

  /** Returns `true` if `a` and `b` have identical topology/type and control points/tension within `epsilon`. */
  static approxEquals(
    a: ReadonlyCatmullRom3D,
    b: ReadonlyCatmullRom3D,
    epsilon = CatmullRom3D.EPSILON,
  ): boolean {
    if (
      a.closed !== b.closed ||
      a.curveType !== b.curveType ||
      Math.abs(a.tension - b.tension) > epsilon ||
      a.points.length !== b.points.length
    ) {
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

  /** Returns `true` if all control point coordinates and `tension` are finite numbers. */
  static isFinite(c: ReadonlyCatmullRom3D): boolean {
    if (!Number.isFinite(c.tension)) {
      return false;
    }
    for (let i = 0; i < c.points.length; i++) {
      if (
        !Number.isFinite(c.points[i].x) ||
        !Number.isFinite(c.points[i].y) ||
        !Number.isFinite(c.points[i].z)
      ) {
        return false;
      }
    }
    return true;
  }
}
