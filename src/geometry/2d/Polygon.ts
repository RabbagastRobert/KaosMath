import type { ReadonlyMat3 } from "../../linear/Mat3.js";
import type { ReadonlyTransform2D } from "../../transform/Transform2D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec2, Vec2Like } from "../../linear/Vec2.js";
import { Vec2 } from "../../linear/Vec2.js";
import type { ReadonlyAABB2D } from "./AABB2D.js";
import { AABB2D } from "./AABB2D.js";
import { Triangle2D } from "./Triangle2D.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 2D polygon-like object with an ordered array of `vertices`. */
export interface PolygonLike {
  vertices: Vec2Like[];
}

/** A read-only 2D polygon-like object with an ordered array of `vertices`. */
export interface ReadonlyPolygon {
  readonly vertices: readonly ReadonlyVec2[];
}

const TWO_PI = Math.PI * 2;
const GEOM_EPS = 1e-12;

function cross2D(ax: number, ay: number, bx: number, by: number, cx: number, cy: number): number {
  return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

function pointInTriangleCCW(
  px: number,
  py: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
  cx: number,
  cy: number,
): boolean {
  const c1 = cross2D(ax, ay, bx, by, px, py);
  const c2 = cross2D(bx, by, cx, cy, px, py);
  const c3 = cross2D(cx, cy, ax, ay, px, py);
  return c1 >= -GEOM_EPS && c2 >= -GEOM_EPS && c3 >= -GEOM_EPS;
}

function pointInPolygonRayCast(vertices: readonly ReadonlyVec2[], px: number, py: number): boolean {
  const n = vertices.length;
  if (n < 3) {
    return false;
  }
  let inside = false;
  for (let i = 0, j = n - 1; i < n; j = i++) {
    const xi = vertices[i].x;
    const yi = vertices[i].y;
    const xj = vertices[j].x;
    const yj = vertices[j].y;

    // Check if point lies directly on edge (j -> i)
    const dx = xi - xj;
    const dy = yi - yj;
    const lenSq = dx * dx + dy * dy;
    if (lenSq > 0) {
      const t = ((px - xj) * dx + (py - yj) * dy) / lenSq;
      if (t >= 0 && t <= 1) {
        const cx = xj + dx * t - px;
        const cy = yj + dy * t - py;
        if (cx * cx + cy * cy <= GEOM_EPS * GEOM_EPS) {
          return true;
        }
      }
    } else if (px === xi && py === yi) {
      return true;
    }

    const intersect = yi > py !== yj > py && px < ((xj - xi) * (py - yi)) / (yj - yi) + xi;
    if (intersect) {
      inside = !inside;
    }
  }
  return inside;
}

function closestPointOnBoundarySq(
  vertices: readonly ReadonlyVec2[],
  px: number,
  py: number,
  out: Vec2 | null,
): number {
  const n = vertices.length;
  if (n === 0) {
    if (out !== null) {
      out.set(0, 0);
    }
    return Infinity;
  }
  if (n === 1) {
    if (out !== null) {
      out.set(vertices[0].x, vertices[0].y);
    }
    const dx = px - vertices[0].x;
    const dy = py - vertices[0].y;
    return dx * dx + dy * dy;
  }

  let bestDistSq = Infinity;
  let bestX = vertices[0].x;
  let bestY = vertices[0].y;

  const edgeCount = n === 2 ? 1 : n;
  for (let i = 0; i < edgeCount; i++) {
    const a = vertices[i];
    const b = vertices[(i + 1) % n];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const lenSq = dx * dx + dy * dy;
    let cx = a.x;
    let cy = a.y;
    if (lenSq > 0) {
      const t = Math.max(0, Math.min(1, ((px - a.x) * dx + (py - a.y) * dy) / lenSq));
      cx += dx * t;
      cy += dy * t;
    }
    const ox = px - cx;
    const oy = py - cy;
    const distSq = ox * ox + oy * oy;
    if (distSq < bestDistSq) {
      bestDistSq = distSq;
      bestX = cx;
      bestY = cy;
    }
  }

  if (out !== null) {
    out.set(bestX, bestY);
  }
  return bestDistSq;
}

/**
 * 2D polygon defined by an ordered list of `vertices`.
 *
 * Supports both convex and simple concave polygons, including signed area, centroid,
 * winding checks, Andrew's monotone-chain convex hull (`fromConvexHull`), and
 * ear-clipping triangulation (`triangulate` / `triangulateIndices`).
 */
export class Polygon implements PolygonLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;

  /** Frozen empty polygon (`vertices = []`). */
  static readonly EMPTY: ReadonlyPolygon = /* @__PURE__ */ (() => {
    const p = new Polygon();
    Object.freeze(p.vertices);
    return Object.freeze(p);
  })();

  //////// Properties

  vertices: Vec2[];

  //////// Constructor

  /**
   * Creates a new 2D polygon by deep-copying `vertices`.
   * Defaults to an empty polygon (`vertices = []`).
   */
  constructor(vertices?: ArrayLike<ReadonlyVec2>) {
    this.vertices = [];
    if (vertices) {
      for (let i = 0; i < vertices.length; i++) {
        const v = vertices[i];
        this.vertices.push(new Vec2(v.x, v.y));
      }
    }
  }

  //////// Public methods

  /** Replaces `vertices` with deep copies of `vertices`. */
  set(vertices: ArrayLike<ReadonlyVec2>): this {
    const len = vertices.length;
    this.vertices.length = len;
    for (let i = 0; i < len; i++) {
      const v = vertices[i];
      if (this.vertices[i]) {
        this.vertices[i].set(v.x, v.y);
      } else {
        this.vertices[i] = new Vec2(v.x, v.y);
      }
    }
    return this;
  }

  /** Removes all vertices, resetting this polygon to empty. */
  clear(): this {
    this.vertices.length = 0;
    return this;
  }

  /** Alias for `clear()` — resets this polygon to the empty state (`vertices = []`). */
  makeEmpty(): this {
    this.vertices.length = 0;
    return this;
  }

  /** Copies `vertices` from `p`. */
  copy(p: ReadonlyPolygon): this {
    return this.set(p.vertices);
  }

  /** Returns a new `Polygon` with deep-copied vertices. */
  clone(): Polygon {
    return new Polygon(this.vertices);
  }

  /**
   * Reads `count` 2D vertices (`[x0, y0, x1, y1, ...]`) from an interleaved array/TypedArray
   * starting at `offset`. If `count` is omitted, reads `(array.length - offset) >> 1` vertices.
   */
  fromArray(array: ArrayLike<number>, offset = 0, count?: number): this {
    const avail = Math.max(0, Math.floor((array.length - offset) / 2));
    const numVerts = count === undefined ? avail : Math.max(0, Math.min(count, avail));
    this.vertices.length = numVerts;
    for (let i = 0; i < numVerts; i++) {
      const idx = offset + i * 2;
      if (this.vertices[i]) {
        this.vertices[i].set(array[idx], array[idx + 1]);
      } else {
        this.vertices[i] = new Vec2(array[idx], array[idx + 1]);
      }
    }
    return this;
  }

  /**
   * Writes `[x0, y0, x1, y1, ...]` into an interleaved array/TypedArray starting at `offset`,
   * or returns a new flat `number[]`.
   */
  toArray(): number[];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    const n = this.vertices.length;
    if (out === undefined) {
      const result: number[] = [];
      for (let i = 0; i < n; i++) {
        result.push(this.vertices[i].x, this.vertices[i].y);
      }
      return result;
    }
    for (let i = 0; i < n; i++) {
      out[offset + i * 2] = this.vertices[i].x;
      out[offset + i * 2 + 1] = this.vertices[i].y;
    }
    return out;
  }

  //////// Construction helpers

  /**
   * Sets this polygon to a counter-clockwise regular `sides`-gon centered at `center` with `radius`,
   * starting at `startAngle` (radians, CCW from `+X`). Sets to empty if `sides < 3` or `radius < 0`.
   */
  fromRegular(center: ReadonlyVec2, radius: number, sides: number, startAngle = 0): this {
    const n = Math.floor(sides);
    if (n < 3 || radius < 0) {
      return this.makeEmpty();
    }
    this.vertices.length = n;
    const step = TWO_PI / n;
    for (let i = 0; i < n; i++) {
      const angle = startAngle + i * step;
      const vx = center.x + Math.cos(angle) * radius;
      const vy = center.y + Math.sin(angle) * radius;
      if (this.vertices[i]) {
        this.vertices[i].set(vx, vy);
      } else {
        this.vertices[i] = new Vec2(vx, vy);
      }
    }
    return this;
  }

  /** Sets this polygon to the CCW 4-vertex representation of `AABB2D` `r` (empty if `r` is empty). */
  fromAABB(r: ReadonlyAABB2D): this {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return this.makeEmpty();
    }
    const verts = this.vertices;
    verts.length = 4;
    if (verts[0]) verts[0].set(r.min.x, r.min.y);
    else verts[0] = new Vec2(r.min.x, r.min.y);
    if (verts[1]) verts[1].set(r.max.x, r.min.y);
    else verts[1] = new Vec2(r.max.x, r.min.y);
    if (verts[2]) verts[2].set(r.max.x, r.max.y);
    else verts[2] = new Vec2(r.max.x, r.max.y);
    if (verts[3]) verts[3].set(r.min.x, r.max.y);
    else verts[3] = new Vec2(r.min.x, r.max.y);
    return this;
  }

  /**
   * Sets this polygon to the counter-clockwise convex hull of `points` using
   * Andrew's monotone chain algorithm (eliminates duplicate and collinear boundary points).
   */
  fromConvexHull(points: ArrayLike<ReadonlyVec2>): this {
    const n = points.length;
    if (n === 0) {
      return this.makeEmpty();
    }
    const sorted: ReadonlyVec2[] = [];
    for (let i = 0; i < n; i++) {
      sorted.push(points[i]);
    }
    sorted.sort((a, b) => (a.x !== b.x ? a.x - b.x : a.y - b.y));

    // Deduplicate exact points
    const unique: ReadonlyVec2[] = [sorted[0]];
    for (let i = 1; i < n; i++) {
      const prev = unique[unique.length - 1];
      if (sorted[i].x !== prev.x || sorted[i].y !== prev.y) {
        unique.push(sorted[i]);
      }
    }

    if (unique.length <= 2) {
      return this.set(unique);
    }

    const lower: ReadonlyVec2[] = [];
    for (let i = 0; i < unique.length; i++) {
      const p = unique[i];
      while (lower.length >= 2) {
        const a = lower[lower.length - 2];
        const b = lower[lower.length - 1];
        if (cross2D(a.x, a.y, b.x, b.y, p.x, p.y) <= 0) {
          lower.pop();
        } else {
          break;
        }
      }
      lower.push(p);
    }

    const upper: ReadonlyVec2[] = [];
    for (let i = unique.length - 1; i >= 0; i--) {
      const p = unique[i];
      while (upper.length >= 2) {
        const a = upper[upper.length - 2];
        const b = upper[upper.length - 1];
        if (cross2D(a.x, a.y, b.x, b.y, p.x, p.y) <= 0) {
          upper.pop();
        } else {
          break;
        }
      }
      upper.push(p);
    }

    lower.pop();
    upper.pop();
    return this.set(lower.concat(upper));
  }

  //////// Metrics & derived geometry

  /** Returns the number of vertices. */
  vertexCount(): number {
    return this.vertices.length;
  }

  /**
   * Returns the signed area via the shoelace formula:
   * positive for counter-clockwise winding, negative for clockwise winding, `0` if `< 3` vertices.
   */
  signedArea(): number {
    return Polygon.signedArea(this);
  }

  /** Returns the non-negative area of this polygon (`0` if `< 3` vertices). */
  area(): number {
    return Math.abs(this.signedArea());
  }

  /** Returns the perimeter of this polygon (`0` if `< 2` vertices). */
  perimeter(): number {
    return Polygon.perimeter(this);
  }

  /**
   * Writes the area-weighted centroid of this polygon into `out`.
   * Falls back to the vertex average if the polygon has zero area, or `(0, 0)` if empty.
   */
  getCentroid(out = new Vec2()): Vec2 {
    return Polygon.getCentroid(this, out);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of this polygon into `out`. */
  getBounds(out = new AABB2D()): AABB2D {
    return Polygon.getBounds(this, out);
  }

  /** Returns `true` if the vertices are wound counter-clockwise (`signedArea() > 0`). */
  isCounterClockwise(): boolean {
    return this.signedArea() > 0;
  }

  /** Returns `true` if the vertices are wound clockwise (`signedArea() < 0`). */
  isClockwise(): boolean {
    return this.signedArea() < 0;
  }

  /**
   * Returns `true` if this polygon has at least 3 vertices and all consecutive edge turns
   * have consistent orientation (non-reflex), with at least one non-collinear turn.
   */
  isConvex(): boolean {
    return Polygon.isConvex(this);
  }

  //////// Winding & triangulation

  /** Reverses the vertex order in-place. */
  reverse(): this {
    this.vertices.reverse();
    return this;
  }

  /** Ensures counter-clockwise winding (`signedArea() >= 0`), reversing in-place if clockwise. */
  makeCCW(): this {
    if (this.signedArea() < 0) {
      this.vertices.reverse();
    }
    return this;
  }

  /** Ensures clockwise winding (`signedArea() <= 0`), reversing in-place if counter-clockwise. */
  makeCW(): this {
    if (this.signedArea() > 0) {
      this.vertices.reverse();
    }
    return this;
  }

  /**
   * Triangulates this simple polygon via ear-clipping, returning a flat array of vertex indices
   * (`[i0, i1, i2, ...]`, always counter-clockwise per triangle). Returns `[]` if `< 3` vertices.
   */
  triangulateIndices(): number[] {
    return Polygon.triangulateIndices(this);
  }

  /**
   * Triangulates this simple polygon via ear-clipping, returning an array of `Triangle2D` instances.
   * Returns `[]` if `< 3` vertices.
   */
  triangulate(): Triangle2D[] {
    return Polygon.triangulate(this);
  }

  //////// Transformations (in-place)

  /** Translates all vertices by `offset`. */
  translate(offset: ReadonlyVec2): this {
    for (let i = 0; i < this.vertices.length; i++) {
      this.vertices[i].x += offset.x;
      this.vertices[i].y += offset.y;
    }
    return this;
  }

  /** Rotates all vertices counter-clockwise by `radians` around `pivot` (defaults to origin `(0, 0)`). */
  rotate(radians: number, pivot?: ReadonlyVec2): this {
    const c = Math.cos(radians);
    const s = Math.sin(radians);
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      const dx = v.x - px;
      const dy = v.y - py;
      v.x = px + dx * c - dy * s;
      v.y = py + dx * s + dy * c;
    }
    return this;
  }

  /** Scales all vertices uniformly by `factor` around `pivot` (defaults to origin `(0, 0)`). */
  scale(factor: number, pivot?: ReadonlyVec2): this {
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      v.x = px + (v.x - px) * factor;
      v.y = py + (v.y - py) * factor;
    }
    return this;
  }

  /** Scales all vertices non-uniformly by `(v.x, v.y)` around `pivot` (defaults to origin `(0, 0)`). */
  scaleBy(v: ReadonlyVec2, pivot?: ReadonlyVec2): this {
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    for (let i = 0; i < this.vertices.length; i++) {
      const vert = this.vertices[i];
      vert.x = px + (vert.x - px) * v.x;
      vert.y = py + (vert.y - py) * v.y;
    }
    return this;
  }

  /** Transforms all vertices by a 2D TRS transform `t`. */
  transformByTransform2D(t: ReadonlyTransform2D): this {
    const c = Math.cos(t.rotation);
    const s = Math.sin(t.rotation);
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      const sx = v.x * t.scale.x;
      const sy = v.y * t.scale.y;
      v.x = sx * c - sy * s + t.position.x;
      v.y = sx * s + sy * c + t.position.y;
    }
    return this;
  }

  /** Transforms all vertices as 2D points by a 3x3 affine column-major matrix `m`. */
  transformByMat3(m: ReadonlyMat3): this {
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      const x = v.x;
      const y = v.y;
      v.x = m.m00 * x + m.m01 * y + m.m02;
      v.y = m.m10 * x + m.m11 * y + m.m12;
    }
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the signed Euclidean distance from this polygon's boundary to `p`:
   * negative inside, `0` on the boundary, positive outside, and `Infinity` if empty.
   */
  signedDistanceToPoint(p: ReadonlyVec2): number {
    return Polygon.signedDistanceToPoint(this, p);
  }

  /**
   * Returns the Euclidean distance from this polygon to `p` (`0` if inside or on the boundary,
   * `Infinity` if empty).
   */
  distanceToPoint(p: ReadonlyVec2): number {
    return Polygon.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec2): number {
    return Polygon.distanceToPointSq(this, p);
  }

  /**
   * Clamps `p` to this polygon into `out`.
   * If `p` is inside or on the boundary, copies `p`; otherwise projects `p` onto the nearest edge.
   * If empty, writes `(0, 0)` into `out`.
   */
  clampPoint(p: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Polygon.clampPoint(this, p, out);
  }

  /** Writes the farthest vertex of this polygon in `direction` (convex support point) into `out`. */
  getSupport(direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    return Polygon.getSupport(this, direction, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if this polygon has no vertices (`vertices.length === 0`). */
  isEmpty(): boolean {
    return this.vertices.length === 0;
  }

  /** Returns `true` if this polygon strictly equals `p` (same vertex count and coordinates in order). */
  equals(p: ReadonlyPolygon): boolean {
    return Polygon.equals(this, p);
  }

  /** Returns `true` if all vertices of this polygon are within `epsilon` of `p` in order. */
  approxEquals(p: ReadonlyPolygon, epsilon = Polygon.EPSILON): boolean {
    return Polygon.approxEquals(this, p, epsilon);
  }

  /** Returns `true` if all vertex coordinates are finite numbers. */
  isFinite(): boolean {
    for (let i = 0; i < this.vertices.length; i++) {
      if (!this.vertices[i].isFinite()) {
        return false;
      }
    }
    return true;
  }

  toString(): string {
    const verts = this.vertices.map((v) => `(${v.x}, ${v.y})`).join(", ");
    return `Polygon([${verts}])`;
  }

  //////// Static constructors & buffer helpers

  /** Copies `p` into `out`. */
  static from(p: ReadonlyPolygon, out = new Polygon()): Polygon {
    return out.copy(p);
  }

  /** Creates a regular CCW `sides`-gon into `out`. */
  static fromRegular(
    center: ReadonlyVec2,
    radius: number,
    sides: number,
    startAngle = 0,
    out = new Polygon(),
  ): Polygon {
    return out.fromRegular(center, radius, sides, startAngle);
  }

  /** Creates a CCW 4-vertex polygon from `AABB2D` `r` into `out`. */
  static fromAABB(r: ReadonlyAABB2D, out = new Polygon()): Polygon {
    return out.fromAABB(r);
  }

  /** Computes the CCW convex hull of `points` into `out`. */
  static fromConvexHull(points: ArrayLike<ReadonlyVec2>, out = new Polygon()): Polygon {
    return out.fromConvexHull(points);
  }

  /** Reads `count` 2D vertices from an interleaved array/TypedArray starting at `offset` into `out`. */
  static fromArray(
    array: ArrayLike<number>,
    offset = 0,
    count?: number,
    out = new Polygon(),
  ): Polygon {
    return out.fromArray(array, offset, count);
  }

  /**
   * Writes `[x0, y0, x1, y1, ...]` of `p` into an interleaved array/TypedArray starting at `offset`,
   * or returns a new flat `number[]`.
   */
  static toArray(p: ReadonlyPolygon): number[];
  static toArray<T extends MutableArrayLike<number>>(
    p: ReadonlyPolygon,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    p: ReadonlyPolygon,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    const n = p.vertices.length;
    if (out === undefined) {
      const result: number[] = [];
      for (let i = 0; i < n; i++) {
        result.push(p.vertices[i].x, p.vertices[i].y);
      }
      return result;
    }
    for (let i = 0; i < n; i++) {
      out[offset + i * 2] = p.vertices[i].x;
      out[offset + i * 2 + 1] = p.vertices[i].y;
    }
    return out;
  }

  //////// Static operations (non-mutating, optional `out` target)

  /** Translates `p` by `offset` into `out`. */
  static translate(p: ReadonlyPolygon, offset: ReadonlyVec2, out = new Polygon()): Polygon {
    return out.copy(p).translate(offset);
  }

  /** Rotates `p` by `radians` around `pivot` into `out`. */
  static rotate(
    p: ReadonlyPolygon,
    radians: number,
    pivot?: ReadonlyVec2,
    out = new Polygon(),
  ): Polygon {
    return out.copy(p).rotate(radians, pivot);
  }

  /** Scales `p` uniformly by `factor` around `pivot` into `out`. */
  static scale(
    p: ReadonlyPolygon,
    factor: number,
    pivot?: ReadonlyVec2,
    out = new Polygon(),
  ): Polygon {
    return out.copy(p).scale(factor, pivot);
  }

  /** Scales `p` non-uniformly by `v` around `pivot` into `out`. */
  static scaleBy(
    p: ReadonlyPolygon,
    v: ReadonlyVec2,
    pivot?: ReadonlyVec2,
    out = new Polygon(),
  ): Polygon {
    return out.copy(p).scaleBy(v, pivot);
  }

  /** Transforms `p` by a 2D TRS transform `t` into `out`. */
  static transformByTransform2D(
    p: ReadonlyPolygon,
    t: ReadonlyTransform2D,
    out = new Polygon(),
  ): Polygon {
    return out.copy(p).transformByTransform2D(t);
  }

  /** Transforms `p` by a 2D affine `Mat3` `m` into `out`. */
  static transformByMat3(p: ReadonlyPolygon, m: ReadonlyMat3, out = new Polygon()): Polygon {
    return out.copy(p).transformByMat3(m);
  }

  /** Writes the area-weighted centroid of `p` into `out`. */
  static getCentroid(p: ReadonlyPolygon, out = new Vec2()): Vec2 {
    const verts = p.vertices;
    const n = verts.length;
    if (n === 0) {
      return out.set(0, 0);
    }
    let twiceArea = 0;
    let cx = 0;
    let cy = 0;
    for (let i = 0; i < n; i++) {
      const a = verts[i];
      const b = verts[(i + 1) % n];
      const f = a.x * b.y - b.x * a.y;
      twiceArea += f;
      cx += (a.x + b.x) * f;
      cy += (a.y + b.y) * f;
    }
    if (Math.abs(twiceArea) <= GEOM_EPS) {
      let sx = 0;
      let sy = 0;
      for (let i = 0; i < n; i++) {
        sx += verts[i].x;
        sy += verts[i].y;
      }
      return out.set(sx / n, sy / n);
    }
    const inv = 1 / (3 * twiceArea);
    return out.set(cx * inv, cy * inv);
  }

  /** Writes the tight axis-aligned bounding `AABB2D` of `p` into `out`. */
  static getBounds(p: ReadonlyPolygon, out = new AABB2D()): AABB2D {
    return out.fromPoints(p.vertices);
  }

  /** Clamps `point` to `p` into `out`. */
  static clampPoint(p: ReadonlyPolygon, point: ReadonlyVec2, out = new Vec2()): Vec2 {
    if (p.vertices.length === 0) {
      return out.set(0, 0);
    }
    if (pointInPolygonRayCast(p.vertices, point.x, point.y)) {
      return out.set(point.x, point.y);
    }
    closestPointOnBoundarySq(p.vertices, point.x, point.y, out);
    return out;
  }

  /** Writes the farthest vertex of `p` in `direction` (convex support point) into `out`. */
  static getSupport(p: ReadonlyPolygon, direction: ReadonlyVec2, out = new Vec2()): Vec2 {
    const verts = p.vertices;
    const n = verts.length;
    if (n === 0) {
      return out.set(0, 0);
    }
    const dx = direction.x;
    const dy = direction.y;
    let bestIdx = 0;
    let bestDot = verts[0].x * dx + verts[0].y * dy;
    for (let i = 1; i < n; i++) {
      const v = verts[i];
      const d = v.x * dx + v.y * dy;
      if (d > bestDot) {
        bestDot = d;
        bestIdx = i;
      }
    }
    const best = verts[bestIdx];
    return out.set(best.x, best.y);
  }

  //////// Static scalar & query operations

  /** Returns the signed area of `p` (`> 0` CCW, `< 0` CW, `0` if `< 3` vertices). */
  static signedArea(p: ReadonlyPolygon): number {
    const verts = p.vertices;
    const n = verts.length;
    if (n < 3) {
      return 0;
    }
    let sum = 0;
    for (let i = 0; i < n; i++) {
      const a = verts[i];
      const b = verts[(i + 1) % n];
      sum += a.x * b.y - b.x * a.y;
    }
    return sum * 0.5;
  }

  /** Returns the non-negative area of `p` (`0` if `< 3` vertices). */
  static area(p: ReadonlyPolygon): number {
    return Math.abs(Polygon.signedArea(p));
  }

  /** Returns the perimeter of `p` (`0` if `< 2` vertices). */
  static perimeter(p: ReadonlyPolygon): number {
    const verts = p.vertices;
    const n = verts.length;
    if (n < 2) {
      return 0;
    }
    let total = 0;
    const edgeCount = n === 2 ? 1 : n;
    for (let i = 0; i < edgeCount; i++) {
      const a = verts[i];
      const b = verts[(i + 1) % n];
      total += Math.hypot(b.x - a.x, b.y - a.y);
    }
    return total;
  }

  /** Returns `true` if `p` is a simple convex polygon with at least 3 non-collinear vertices. */
  static isConvex(p: ReadonlyPolygon): boolean {
    const verts = p.vertices;
    const n = verts.length;
    if (n < 3) {
      return false;
    }

    // Collect non-zero directed edge vectors while checking turn sign and total exterior turning angle.
    // Checking |totalTurn| ≈ 2*PI rejects self-intersecting star polygons (e.g., pentagrams have |totalTurn| = 4*PI).
    let prevDx = 0;
    let prevDy = 0;
    let prevLen = 0;
    let firstDx = 0;
    let firstDy = 0;
    let firstLen = 0;
    let edgeCount = 0;
    let sign = 0;
    let totalTurn = 0;

    const processTurn = (
      e1x: number,
      e1y: number,
      len1: number,
      e2x: number,
      e2y: number,
      len2: number,
    ): boolean => {
      const cp = e1x * e2y - e1y * e2x;
      const dp = e1x * e2x + e1y * e2y;
      const tol = GEOM_EPS * len1 * len2;
      if (Math.abs(cp) > tol) {
        const s = cp > 0 ? 1 : -1;
        if (sign === 0) {
          sign = s;
        } else if (sign !== s) {
          return false;
        }
        totalTurn += Math.atan2(cp, dp);
      } else if (dp < 0) {
        // 180-degree backtrack along the same line (degenerate / self-overlapping)
        return false;
      }
      return true;
    };

    for (let i = 0; i < n; i++) {
      const a = verts[i];
      const b = verts[(i + 1) % n];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const len = Math.hypot(dx, dy);
      if (len === 0) {
        continue;
      }
      if (edgeCount === 0) {
        firstDx = dx;
        firstDy = dy;
        firstLen = len;
      } else if (!processTurn(prevDx, prevDy, prevLen, dx, dy, len)) {
        return false;
      }
      prevDx = dx;
      prevDy = dy;
      prevLen = len;
      edgeCount++;
    }

    if (edgeCount < 3) {
      return false;
    }
    if (!processTurn(prevDx, prevDy, prevLen, firstDx, firstDy, firstLen)) {
      return false;
    }

    return sign !== 0 && Math.abs(Math.abs(totalTurn) - Math.PI * 2) <= 1e-4;
  }

  /** Returns `true` if `p` is empty (`vertices.length === 0`). */
  static isEmpty(p: ReadonlyPolygon): boolean {
    return p.vertices.length === 0;
  }

  /** Triangulates `p` via ear-clipping, returning a flat array of vertex indices `[i0, i1, i2, ...]`. */
  static triangulateIndices(p: ReadonlyPolygon): number[] {
    const verts = p.vertices;
    const n = verts.length;
    if (n < 3) {
      return [];
    }
    if (n === 3) {
      return Polygon.signedArea(p) >= 0 ? [0, 1, 2] : [0, 2, 1];
    }

    const indices: number[] = [];
    const isCCW = Polygon.signedArea(p) >= 0;
    for (let i = 0; i < n; i++) {
      indices.push(isCCW ? i : n - 1 - i);
    }

    const result: number[] = [];
    let guard = n * n;

    while (indices.length > 3 && guard-- > 0) {
      const m = indices.length;
      let earFound = false;

      for (let i = 0; i < m; i++) {
        const prevIdx = indices[(i + m - 1) % m];
        const currIdx = indices[i];
        const nextIdx = indices[(i + 1) % m];

        const a = verts[prevIdx];
        const b = verts[currIdx];
        const c = verts[nextIdx];

        if (cross2D(a.x, a.y, b.x, b.y, c.x, c.y) <= GEOM_EPS) {
          continue;
        }

        let containsOther = false;
        for (let j = 0; j < m; j++) {
          const testIdx = indices[j];
          if (testIdx === prevIdx || testIdx === currIdx || testIdx === nextIdx) {
            continue;
          }
          const pt = verts[testIdx];
          if (pointInTriangleCCW(pt.x, pt.y, a.x, a.y, b.x, b.y, c.x, c.y)) {
            containsOther = true;
            break;
          }
        }

        if (!containsOther) {
          result.push(prevIdx, currIdx, nextIdx);
          indices.splice(i, 1);
          earFound = true;
          break;
        }
      }

      if (!earFound) {
        // Fallback for collinear/degenerate vertices: clip first non-reflex or remaining vertex
        let clipped = false;
        for (let i = 0; i < m; i++) {
          const prevIdx = indices[(i + m - 1) % m];
          const currIdx = indices[i];
          const nextIdx = indices[(i + 1) % m];
          const a = verts[prevIdx];
          const b = verts[currIdx];
          const c = verts[nextIdx];
          if (cross2D(a.x, a.y, b.x, b.y, c.x, c.y) >= -GEOM_EPS) {
            result.push(prevIdx, currIdx, nextIdx);
            indices.splice(i, 1);
            clipped = true;
            break;
          }
        }
        if (!clipped) {
          break;
        }
      }
    }

    if (indices.length === 3) {
      result.push(indices[0], indices[1], indices[2]);
    }
    return result;
  }

  /** Triangulates `p` via ear-clipping, returning an array of `Triangle2D` instances. */
  static triangulate(p: ReadonlyPolygon): Triangle2D[] {
    const indices = Polygon.triangulateIndices(p);
    const verts = p.vertices;
    const tris: Triangle2D[] = [];
    for (let i = 0; i < indices.length; i += 3) {
      tris.push(new Triangle2D(verts[indices[i]], verts[indices[i + 1]], verts[indices[i + 2]]));
    }
    return tris;
  }

  /** Returns the signed Euclidean distance from `p`'s boundary to `point` (`Infinity` if empty). */
  static signedDistanceToPoint(p: ReadonlyPolygon, point: ReadonlyVec2): number {
    if (p.vertices.length === 0) {
      return Infinity;
    }
    const distSq = closestPointOnBoundarySq(p.vertices, point.x, point.y, null);
    if (distSq <= GEOM_EPS * GEOM_EPS) {
      return 0;
    }
    const dist = Math.sqrt(distSq);
    const inside = pointInPolygonRayCast(p.vertices, point.x, point.y);
    return inside ? -dist : dist;
  }

  /** Returns the Euclidean distance from `p` to `point` (`0` inside, `Infinity` if empty). */
  static distanceToPoint(p: ReadonlyPolygon, point: ReadonlyVec2): number {
    if (p.vertices.length === 0) {
      return Infinity;
    }
    return Math.max(0, Polygon.signedDistanceToPoint(p, point));
  }

  /** Returns the squared Euclidean distance from `poly` to `p` (`0` inside, `Infinity` if empty). */
  static distanceToPointSq(poly: ReadonlyPolygon, p: ReadonlyVec2): number {
    if (poly.vertices.length === 0) {
      return Infinity;
    }
    if (pointInPolygonRayCast(poly.vertices, p.x, p.y)) {
      return 0;
    }
    const distSq = closestPointOnBoundarySq(poly.vertices, p.x, p.y, null);
    return distSq <= GEOM_EPS * GEOM_EPS ? 0 : distSq;
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyPolygon, b: ReadonlyPolygon): boolean {
    if (a.vertices.length !== b.vertices.length) {
      return false;
    }
    for (let i = 0; i < a.vertices.length; i++) {
      if (a.vertices[i].x !== b.vertices[i].x || a.vertices[i].y !== b.vertices[i].y) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertices of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyPolygon, b: ReadonlyPolygon, epsilon = Polygon.EPSILON): boolean {
    if (a.vertices.length !== b.vertices.length) {
      return false;
    }
    for (let i = 0; i < a.vertices.length; i++) {
      if (
        Math.abs(a.vertices[i].x - b.vertices[i].x) > epsilon ||
        Math.abs(a.vertices[i].y - b.vertices[i].y) > epsilon
      ) {
        return false;
      }
    }
    return true;
  }
}
