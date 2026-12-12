import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyQuat } from "../../linear/Quat.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  buildBoxMesh,
  buildConeMesh,
  buildCylinderMesh,
  buildFrustumMesh,
  buildOBBMesh,
  buildSphereMesh,
  computeConvexHull3D,
  computeConvexHull3DPositions,
} from "./_meshBuilders.js";
import type { ReadonlyAABB3D } from "./AABB3D.js";
import { AABB3D } from "./AABB3D.js";
import type { ReadonlyCone } from "./Cone.js";
import type { ReadonlyCylinder } from "./Cylinder.js";
import type { ReadonlyFrustum } from "./Frustum.js";
import type { ReadonlyTriangleMesh } from "./TriangleMesh.js";
import { TriangleMesh } from "./TriangleMesh.js";
import type { ReadonlyOBB3D } from "./OBB3D.js";
import { Plane } from "./Plane.js";
import type { ReadonlySphere } from "./Sphere.js";
import type { ReadonlyTriangle3D } from "./Triangle3D.js";
import { Triangle3D } from "./Triangle3D.js";
import { EPSILON } from "../../core/scalar.js";

const scratchSignedDistClosest = /* @__PURE__ */ new Vec3();

/**
 * A mutable 3D convex polyhedron-like object backed by tightly packed TypedArrays:
 * flat vertex `positions` (`[x0, y0, z0, ...]`) and outward-CCW triangle `indices`.
 */
export interface ConvexMeshLike {
  positions: Float32Array;
  indices: Uint32Array;
}

/**
 * A read-only 3D convex polyhedron-like object backed by tightly packed TypedArrays:
 * flat vertex `positions` (`[x0, y0, z0, ...]`) and outward-CCW triangle `indices`.
 * Structurally assignable to `ReadonlyTriangleMesh`.
 */
export interface ReadonlyConvexMesh {
  readonly positions: Float32Array;
  readonly indices: Uint32Array;
}

const GEOM_EPS = 1e-12;

function flipIndices(indices: Uint32Array): void {
  const triCount = Math.floor(indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    const base = i * 3;
    const tmp = indices[base + 1];
    indices[base + 1] = indices[base + 2];
    indices[base + 2] = tmp;
  }
}

/**
 * 3D convex polyhedron (convex hull) backed by tightly sized TypedArrays:
 * `positions: Float32Array` (`[x0, y0, z0, ...]`) and outward-CCW `indices: Uint32Array`
 * (right-handed, Y-up).
 *
 * Ready for zero-copy GPU upload and structurally assignable to `ReadonlyTriangleMesh`, while providing
 * fast convex-only operations: 3D Quickhull construction (`fromPoints` / `fromTriangleMesh`),
 * support-point queries (`getSupport`), deduplicated outward half-space planes (`getFacePlanes`),
 * fast half-space containment & SDF, and winding-preserving affine transforms.
 */
export class ConvexMesh implements ConvexMeshLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;

  /** Frozen empty convex mesh (`positions = Float32Array(0)`, `indices = Uint32Array(0)`). */
  static readonly EMPTY: ReadonlyConvexMesh = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new ConvexMesh(),
  );

  //////// Properties

  /** Tightly packed vertex positions `[x0, y0, z0, x1, y1, z1, ...]`. */
  positions: Float32Array;

  /** Tightly packed outward-CCW triangle vertex indices `[i0, i1, i2, ...]`. */
  indices: Uint32Array;

  //////// Constructor

  /**
   * Creates a new `ConvexMesh` by copying flat `positions` and `indices` directly (no hull recomputation).
   * Use `ConvexMesh.fromPoints()` or `ConvexMesh.fromTriangleMesh()` to compute a 3D convex hull.
   */
  constructor(positions?: ArrayLike<number>, indices?: ArrayLike<number>) {
    if (!positions || positions.length < 3) {
      this.positions = new Float32Array(0);
      this.indices = indices ? Uint32Array.from(indices) : new Uint32Array(0);
      return;
    }
    const vCount = Math.floor(positions.length / 3);
    const pLen = vCount * 3;
    const pos = new Float32Array(pLen);
    for (let i = 0; i < pLen; i++) {
      pos[i] = positions[i];
    }
    this.positions = pos;
    this.indices = indices ? Uint32Array.from(indices) : new Uint32Array(0);
  }

  //////// Public methods

  /** Replaces all positions and indices by copying directly (no hull recomputation). */
  set(positions: ArrayLike<number>, indices: ArrayLike<number>): this {
    const vCount = Math.floor(positions.length / 3);
    const pLen = vCount * 3;
    if (this.positions.length !== pLen) {
      this.positions = new Float32Array(pLen);
    }
    for (let i = 0; i < pLen; i++) {
      this.positions[i] = positions[i];
    }

    const iLen = indices.length;
    if (this.indices.length !== iLen) {
      this.indices = new Uint32Array(iLen);
    }
    for (let i = 0; i < iLen; i++) {
      this.indices[i] = indices[i];
    }
    return this;
  }

  /**
   * Sets this convex mesh directly from an array of `Vec3`-like vertices and outward-CCW `indices`
   * (no hull recomputation).
   */
  fromVertices(vertices: ArrayLike<ReadonlyVec3>, indices: ArrayLike<number>): this {
    const vCount = vertices.length;
    const pLen = vCount * 3;
    if (this.positions.length !== pLen) {
      this.positions = new Float32Array(pLen);
    }
    for (let i = 0; i < vCount; i++) {
      const v = vertices[i];
      const o = i * 3;
      this.positions[o] = v.x;
      this.positions[o + 1] = v.y;
      this.positions[o + 2] = v.z;
    }

    const iLen = indices.length;
    if (this.indices.length !== iLen) {
      this.indices = new Uint32Array(iLen);
    }
    for (let i = 0; i < iLen; i++) {
      this.indices[i] = indices[i];
    }
    return this;
  }

  /** Writes the `index`-th vertex position into `out`. */
  getVertex(index: number, out = new Vec3()): Vec3 {
    return TriangleMesh.getVertex(this, index, out);
  }

  /** Sets the `index`-th vertex position to `v`. */
  setVertex(index: number, v: ReadonlyVec3): this {
    const o = index * 3;
    if (o >= 0 && o + 2 < this.positions.length) {
      this.positions[o] = v.x;
      this.positions[o + 1] = v.y;
      this.positions[o + 2] = v.z;
    }
    return this;
  }

  /** Removes all vertices and indices (makes the convex mesh empty). */
  clear(): this {
    this.positions = new Float32Array(0);
    this.indices = new Uint32Array(0);
    return this;
  }

  /** Alias for `clear()`. Makes the convex mesh empty. */
  makeEmpty(): this {
    return this.clear();
  }

  /** Deep-copies `m` into this convex mesh. */
  copy(m: ReadonlyConvexMesh): this {
    return this.set(m.positions, m.indices);
  }

  /** Returns a new deep-copied `ConvexMesh`. */
  clone(): ConvexMesh {
    return new ConvexMesh(this.positions, this.indices);
  }

  /** Copies this convex mesh into a general `TriangleMesh` (`out`). */
  toTriangleMesh(out = new TriangleMesh()): TriangleMesh {
    return out.set(this.positions, this.indices);
  }

  /**
   * Computes the 3D convex hull of `points` using 3D Quickhull.
   * Leaves this mesh empty if `points` has fewer than 4 points or is degenerate (coplanar/collinear).
   */
  fromPoints(points: ArrayLike<ReadonlyVec3>): this {
    const raw = computeConvexHull3D(points);
    this.positions = raw.positions;
    this.indices = raw.indices;
    return this;
  }

  /** Computes the 3D convex hull of `mesh`'s vertex positions. */
  fromTriangleMesh(mesh: ReadonlyTriangleMesh): this {
    const raw = computeConvexHull3DPositions(mesh.positions);
    this.positions = raw.positions;
    this.indices = raw.indices;
    return this;
  }

  /** Computes the 3D convex hull of all vertices of `triangles`. */
  fromTriangles(triangles: ArrayLike<ReadonlyTriangle3D>): this {
    const count = triangles.length;
    const flat = new Float64Array(count * 9);
    for (let i = 0; i < count; i++) {
      const tri = triangles[i];
      const o = i * 9;
      flat[o] = tri.a.x;
      flat[o + 1] = tri.a.y;
      flat[o + 2] = tri.a.z;
      flat[o + 3] = tri.b.x;
      flat[o + 4] = tri.b.y;
      flat[o + 5] = tri.b.z;
      flat[o + 6] = tri.c.x;
      flat[o + 7] = tri.c.y;
      flat[o + 8] = tri.c.z;
    }
    const raw = computeConvexHull3DPositions(flat, count * 3, 0);
    this.positions = raw.positions;
    this.indices = raw.indices;
    return this;
  }

  /**
   * Populates this convex mesh from a serialized buffer `[vertexCount, indexCount, ...positions, ...indices]`
   * produced by `toArray()` starting at `offset`.
   */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    if (offset + 2 > array.length) {
      return this.clear();
    }
    const rawVCount = Math.max(0, Math.floor(array[offset]));
    const rawICount = Math.max(0, Math.floor(array[offset + 1]));
    const availPos = Math.max(0, Math.floor((array.length - offset - 2) / 3));
    const vCount = Math.min(rawVCount, availPos);
    const pLen = vCount * 3;
    const idxStart = offset + 2 + pLen;
    const availIdx = Math.max(0, array.length - idxStart);
    const iLen = Math.min(rawICount, availIdx);

    if (this.positions.length !== pLen) {
      this.positions = new Float32Array(pLen);
    }
    for (let i = 0; i < pLen; i++) {
      this.positions[i] = array[offset + 2 + i];
    }

    if (this.indices.length !== iLen) {
      this.indices = new Uint32Array(iLen);
    }
    for (let i = 0; i < iLen; i++) {
      this.indices[i] = array[idxStart + i];
    }
    return this;
  }

  /**
   * Writes `[vertexCount, indexCount, ...positions, ...indices]` into `out` starting at `offset`
   * so `fromArray(toArray())` losslessly round-trips both vertex positions and triangle indices.
   */
  toArray(): number[];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    const target: MutableArrayLike<number> = out ?? [];
    const pLen = this.positions.length;
    const iLen = this.indices.length;
    target[offset] = Math.floor(pLen / 3);
    target[offset + 1] = iLen;
    const posStart = offset + 2;
    for (let i = 0; i < pLen; i++) {
      target[posStart + i] = this.positions[i];
    }
    const idxStart = posStart + pLen;
    for (let i = 0; i < iLen; i++) {
      target[idxStart + i] = this.indices[i];
    }
    return target;
  }

  /** Sets this convex mesh to an axis-aligned `AABB3D` (8 vertices, 12 outward-CCW triangles). */
  fromAABB(box: ReadonlyAABB3D): this {
    const raw = buildBoxMesh(box);
    this.positions = raw.positions;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this convex mesh to an oriented bounding box `OBB3D` (8 vertices, 12 outward-CCW triangles). */
  fromOBB(obb: ReadonlyOBB3D): this {
    const raw = buildOBBMesh(obb);
    this.positions = raw.positions;
    this.indices = raw.indices;
    return this;
  }

  /**
   * Sets this convex mesh to a `Frustum` (8 vertices, 12 outward-CCW triangles).
   * For infinite-far frustums, pass a finite `maxFarDistance`.
   */
  fromFrustum(frustum: ReadonlyFrustum, maxFarDistance?: number): this {
    const raw = buildFrustumMesh(frustum, maxFarDistance);
    this.positions = raw.positions;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this convex mesh to a tessellated `Sphere` (closed, convex, outward-CCW). */
  fromSphere(sphere: ReadonlySphere, widthSegments = 16, heightSegments = 12): this {
    const raw = buildSphereMesh(sphere, widthSegments, heightSegments);
    this.positions = raw.positions;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this convex mesh to a tessellated `Cylinder` (closed, convex, outward-CCW). */
  fromCylinder(cylinder: ReadonlyCylinder, radialSegments = 16): this {
    const raw = buildCylinderMesh(cylinder, radialSegments);
    this.positions = raw.positions;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this convex mesh to a tessellated `Cone` (closed, convex, outward-CCW). */
  fromCone(cone: ReadonlyCone, radialSegments = 16): this {
    const raw = buildConeMesh(cone, radialSegments);
    this.positions = raw.positions;
    this.indices = raw.indices;
    return this;
  }

  //////// Geometric properties & convex queries

  /** Returns the number of vertices. */
  vertexCount(): number {
    return Math.floor(this.positions.length / 3);
  }

  /** Returns the number of triangles (`Math.floor(indices.length / 3)`). */
  triangleCount(): number {
    return Math.floor(this.indices.length / 3);
  }

  /** Writes the `triangleIndex`-th triangle into `out`. */
  getTriangle(triangleIndex: number, out = new Triangle3D()): Triangle3D {
    return TriangleMesh.getTriangle(this, triangleIndex, out);
  }

  /** Returns all triangles as a new `Triangle3D[]` array. */
  getTriangles(): Triangle3D[] {
    return TriangleMesh.getTriangles(this);
  }

  /** Writes the axis-aligned bounding box enclosing all vertices into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    return TriangleMesh.getBounds(this, out);
  }

  /** Returns the signed volume of this convex mesh (positive for outward-CCW meshes). */
  signedVolume(): number {
    return TriangleMesh.signedVolume(this);
  }

  /** Returns the unsigned volume of this convex mesh. */
  volume(): number {
    return TriangleMesh.volume(this);
  }

  /** Returns the total surface area of all triangles. */
  surfaceArea(): number {
    return TriangleMesh.surfaceArea(this);
  }

  /** Writes the volume-weighted centroid of this convex mesh into `out`. */
  getCentroid(out = new Vec3()): Vec3 {
    return TriangleMesh.getCentroid(this, out);
  }

  /** Writes the unit outward-CCW normal of the `triangleIndex`-th triangle into `out`. */
  getFaceNormal(triangleIndex: number, out = new Vec3()): Vec3 {
    return TriangleMesh.getFaceNormal(this, triangleIndex, out);
  }

  /** Writes tightly packed unit face normals (`triangleCount() * 3` floats) into `out`. */
  getFaceNormals(out?: Float32Array): Float32Array {
    return TriangleMesh.getFaceNormals(this, out);
  }

  /** Writes tightly packed area-weighted smooth unit vertex normals (`vertexCount() * 3` floats) into `out`. */
  getVertexNormals(out?: Float32Array): Float32Array {
    return TriangleMesh.getVertexNormals(this, out);
  }

  /**
   * Returns the deduplicated outward-facing unit bounding `Plane`s of this convex mesh.
   * For any point `p` inside or on the mesh, `plane.signedDistanceToPoint(p) <= 0` for all planes.
   */
  getFacePlanes(epsilon = ConvexMesh.EPSILON): Plane[] {
    return ConvexMesh.getFacePlanes(this, epsilon);
  }

  /** Returns the index of the farthest vertex in `direction` (`-1` if empty). */
  getSupportIndex(direction: ReadonlyVec3): number {
    return ConvexMesh.getSupportIndex(this, direction);
  }

  /** Writes the farthest vertex in `direction` (the convex support point) into `out`. */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return ConvexMesh.getSupport(this, direction, out);
  }

  /** Returns `true` if this mesh is a closed, watertight oriented 2-manifold surface. */
  isClosed(): boolean {
    return TriangleMesh.isClosed(this);
  }

  /** Validates that this mesh is a closed, outward-CCW convex polyhedron within `epsilon`. */
  isConvex(epsilon = ConvexMesh.EPSILON): boolean {
    return TriangleMesh.isConvex(this, epsilon);
  }

  //////// Transforms (preserve outward-CCW winding on reflections)

  /** Translates all vertices by `offset`. */
  translate(offset: ReadonlyVec3): this {
    const ox = offset.x;
    const oy = offset.y;
    const oz = offset.z;
    const pos = this.positions;
    const len = Math.floor(pos.length / 3) * 3;
    for (let i = 0; i < len; i += 3) {
      pos[i] += ox;
      pos[i + 1] += oy;
      pos[i + 2] += oz;
    }
    return this;
  }

  /** Rotates all vertices by quaternion `q` around `pivot` (defaults to origin `(0, 0, 0)`). */
  rotate(q: ReadonlyQuat, pivot?: ReadonlyVec3): this {
    const qx = q.x;
    const qy = q.y;
    const qz = q.z;
    const qw = q.w;
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    const pz = pivot ? pivot.z : 0;
    const pos = this.positions;
    const len = Math.floor(pos.length / 3) * 3;
    for (let i = 0; i < len; i += 3) {
      const rx = pos[i] - px;
      const ry = pos[i + 1] - py;
      const rz = pos[i + 2] - pz;
      const tx = 2 * (qy * rz - qz * ry);
      const ty = 2 * (qz * rx - qx * rz);
      const tz = 2 * (qx * ry - qy * rx);
      pos[i] = rx + qw * tx + (qy * tz - qz * ty) + px;
      pos[i + 1] = ry + qw * ty + (qz * tx - qx * tz) + py;
      pos[i + 2] = rz + qw * tz + (qx * ty - qy * tx) + pz;
    }
    return this;
  }

  /**
   * Scales all vertices uniformly by `factor` around `pivot` (defaults to origin).
   * Flips triangle winding if `factor < 0` to preserve outward-CCW orientation.
   */
  scale(factor: number, pivot?: ReadonlyVec3): this {
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    const pz = pivot ? pivot.z : 0;
    const pos = this.positions;
    const len = Math.floor(pos.length / 3) * 3;
    for (let i = 0; i < len; i += 3) {
      pos[i] = px + (pos[i] - px) * factor;
      pos[i + 1] = py + (pos[i + 1] - py) * factor;
      pos[i + 2] = pz + (pos[i + 2] - pz) * factor;
    }
    if (factor < 0) {
      flipIndices(this.indices);
    }
    return this;
  }

  /**
   * Scales all vertices non-uniformly by `s` around `pivot` (defaults to origin).
   * Flips triangle winding if `s.x * s.y * s.z < 0` to preserve outward-CCW orientation.
   */
  scaleBy(s: ReadonlyVec3, pivot?: ReadonlyVec3): this {
    const px = pivot ? pivot.x : 0;
    const py = pivot ? pivot.y : 0;
    const pz = pivot ? pivot.z : 0;
    const sx = s.x;
    const sy = s.y;
    const sz = s.z;
    const pos = this.positions;
    const len = Math.floor(pos.length / 3) * 3;
    for (let i = 0; i < len; i += 3) {
      pos[i] = px + (pos[i] - px) * sx;
      pos[i + 1] = py + (pos[i + 1] - py) * sy;
      pos[i + 2] = pz + (pos[i + 2] - pz) * sz;
    }
    if (sx * sy * sz < 0) {
      flipIndices(this.indices);
    }
    return this;
  }

  /**
   * Transforms all vertices by a 3D TRS transform `t`.
   * Flips triangle winding if `t.scale.x * t.scale.y * t.scale.z < 0` to preserve outward-CCW orientation.
   */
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
    const pos = this.positions;
    const len = Math.floor(pos.length / 3) * 3;
    for (let i = 0; i < len; i += 3) {
      const vx = pos[i] * sx;
      const vy = pos[i + 1] * sy;
      const vz = pos[i + 2] * sz;
      const tx = 2 * (qy * vz - qz * vy);
      const ty = 2 * (qz * vx - qx * vz);
      const tz = 2 * (qx * vy - qy * vx);
      pos[i] = vx + qw * tx + (qy * tz - qz * ty) + px;
      pos[i + 1] = vy + qw * ty + (qz * tx - qx * tz) + py;
      pos[i + 2] = vz + qw * tz + (qx * ty - qy * tx) + pz;
    }
    if (sx * sy * sz < 0) {
      flipIndices(this.indices);
    }
    return this;
  }

  /**
   * Transforms all vertices as 3D points by an affine `Mat4` `m`.
   * Flips triangle winding if the upper-3x3 determinant is negative to preserve outward-CCW orientation.
   */
  transformByMat4(m: ReadonlyMat4): this {
    const pos = this.positions;
    const len = Math.floor(pos.length / 3) * 3;
    for (let i = 0; i < len; i += 3) {
      const x = pos[i];
      const y = pos[i + 1];
      const z = pos[i + 2];
      pos[i] = m.m00 * x + m.m01 * y + m.m02 * z + m.m03;
      pos[i + 1] = m.m10 * x + m.m11 * y + m.m12 * z + m.m13;
      pos[i + 2] = m.m20 * x + m.m21 * y + m.m22 * z + m.m23;
    }
    const det3 =
      m.m00 * (m.m11 * m.m22 - m.m12 * m.m21) -
      m.m01 * (m.m10 * m.m22 - m.m12 * m.m20) +
      m.m02 * (m.m10 * m.m21 - m.m11 * m.m20);
    if (det3 < 0) {
      flipIndices(this.indices);
    }
    return this;
  }

  //////// Spatial queries (convex-optimized)

  /**
   * Returns `true` if `p` is inside or on the surface of this convex mesh
   * using fast half-space testing (`n · (p - a) <= epsilon` for every outward face).
   */
  containsPoint(p: ReadonlyVec3, epsilon = ConvexMesh.EPSILON): boolean {
    return ConvexMesh.containsPoint(this, p, epsilon);
  }

  /** Writes the closest point on the surface of this convex mesh to `p` into `out`. */
  closestPointOnSurface(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return TriangleMesh.closestPointOnSurface(this, p, out);
  }

  /**
   * Clamps `p` to this convex mesh into `out`.
   * Returns `p` unchanged if inside; otherwise returns the closest surface point.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return ConvexMesh.clampPoint(this, p, out);
  }

  /**
   * Returns the exact signed distance from `p` to the boundary of this convex mesh
   * (negative inside, `0` on surface, positive outside).
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return ConvexMesh.signedDistanceToPoint(this, p);
  }

  /** Returns the unsigned distance from `p` to this convex mesh (`0` if inside or on surface). */
  distanceToPoint(p: ReadonlyVec3): number {
    return ConvexMesh.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return ConvexMesh.distanceToPointSq(this, p);
  }

  //////// Validation & comparison

  /** Returns `true` if the convex mesh has no vertices or fewer than 3 indices. */
  isEmpty(): boolean {
    return TriangleMesh.isEmpty(this);
  }

  /** Returns `true` if `m` has identical positions and indices. */
  equals(m: ReadonlyConvexMesh): boolean {
    return TriangleMesh.equals(this, m);
  }

  /** Returns `true` if `m` has identical indices and positions within `epsilon`. */
  approxEquals(m: ReadonlyConvexMesh, epsilon = ConvexMesh.EPSILON): boolean {
    return TriangleMesh.approxEquals(this, m, epsilon);
  }

  /** Returns `true` if all vertex coordinates are finite and all indices are in bounds. */
  isFinite(): boolean {
    return TriangleMesh.isFinite(this);
  }

  toString(): string {
    return `ConvexMesh(vertices: ${this.vertexCount()}, triangles: ${this.triangleCount()})`;
  }

  //////// Static methods

  /** Creates a new `ConvexMesh` copied from `m` into `out`. */
  static from(m: ReadonlyConvexMesh, out = new ConvexMesh()): ConvexMesh {
    return out.copy(m);
  }

  /** Populates `out` directly from `Vec3`-like vertices and outward-CCW `indices`. */
  static fromVertices(
    vertices: ArrayLike<ReadonlyVec3>,
    indices: ArrayLike<number>,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.fromVertices(vertices, indices);
  }

  /** Computes the 3D convex hull of `points` into `out`. */
  static fromPoints(points: ArrayLike<ReadonlyVec3>, out = new ConvexMesh()): ConvexMesh {
    return out.fromPoints(points);
  }

  /** Computes the 3D convex hull of `mesh`'s vertices into `out`. */
  static fromTriangleMesh(mesh: ReadonlyTriangleMesh, out = new ConvexMesh()): ConvexMesh {
    return out.fromTriangleMesh(mesh);
  }

  /** Computes the 3D convex hull of `triangles` into `out`. */
  static fromTriangles(
    triangles: ArrayLike<ReadonlyTriangle3D>,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.fromTriangles(triangles);
  }

  /** Populates `out` from a serialized buffer `[vertexCount, indexCount, ...positions, ...indices]` starting at `offset`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new ConvexMesh()): ConvexMesh {
    return out.fromArray(array, offset);
  }

  /**
   * Writes `[vertexCount, indexCount, ...positions, ...indices]` of `m` into `out` starting at
   * `offset` so `fromArray(toArray(m))` losslessly round-trips both vertex positions and triangle
   * indices.
   */
  static toArray(m: ReadonlyConvexMesh): number[];
  static toArray<T extends MutableArrayLike<number>>(
    m: ReadonlyConvexMesh,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    m: ReadonlyConvexMesh,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    const target: MutableArrayLike<number> = out ?? [];
    const pLen = m.positions.length;
    const iLen = m.indices.length;
    target[offset] = Math.floor(pLen / 3);
    target[offset + 1] = iLen;
    const posStart = offset + 2;
    for (let i = 0; i < pLen; i++) {
      target[posStart + i] = m.positions[i];
    }
    const idxStart = posStart + pLen;
    for (let i = 0; i < iLen; i++) {
      target[idxStart + i] = m.indices[i];
    }
    return target;
  }

  /** Builds a `ConvexMesh` from a `AABB3D` into `out`. */
  static fromAABB(box: ReadonlyAABB3D, out = new ConvexMesh()): ConvexMesh {
    return out.fromAABB(box);
  }

  /** Builds a `ConvexMesh` from an `OBB3D` into `out`. */
  static fromOBB(obb: ReadonlyOBB3D, out = new ConvexMesh()): ConvexMesh {
    return out.fromOBB(obb);
  }

  /** Builds a `ConvexMesh` from a `Frustum` into `out`. */
  static fromFrustum(
    frustum: ReadonlyFrustum,
    maxFarDistance?: number,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.fromFrustum(frustum, maxFarDistance);
  }

  /** Builds a tessellated `ConvexMesh` from a `Sphere` into `out`. */
  static fromSphere(
    sphere: ReadonlySphere,
    widthSegments = 16,
    heightSegments = 12,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.fromSphere(sphere, widthSegments, heightSegments);
  }

  /** Builds a tessellated `ConvexMesh` from a `Cylinder` into `out`. */
  static fromCylinder(
    cylinder: ReadonlyCylinder,
    radialSegments = 16,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.fromCylinder(cylinder, radialSegments);
  }

  /** Builds a tessellated `ConvexMesh` from a `Cone` into `out`. */
  static fromCone(cone: ReadonlyCone, radialSegments = 16, out = new ConvexMesh()): ConvexMesh {
    return out.fromCone(cone, radialSegments);
  }

  /** Translates `m` by `offset` into `out`. */
  static translate(
    m: ReadonlyConvexMesh,
    offset: ReadonlyVec3,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.copy(m).translate(offset);
  }

  /** Rotates `m` by quaternion `q` around optional `pivot` into `out`. */
  static rotate(
    m: ReadonlyConvexMesh,
    q: ReadonlyQuat,
    pivot?: ReadonlyVec3,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.copy(m).rotate(q, pivot);
  }

  /** Uniformly scales `m` by `factor` around optional `pivot` into `out`. */
  static scale(
    m: ReadonlyConvexMesh,
    factor: number,
    pivot?: ReadonlyVec3,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.copy(m).scale(factor, pivot);
  }

  /** Non-uniformly scales `m` by `s` around optional `pivot` into `out`. */
  static scaleBy(
    m: ReadonlyConvexMesh,
    s: ReadonlyVec3,
    pivot?: ReadonlyVec3,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.copy(m).scaleBy(s, pivot);
  }

  /** Transforms `m` by `Transform3D` `t` into `out`. */
  static transformByTransform3D(
    m: ReadonlyConvexMesh,
    t: ReadonlyTransform3D,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.copy(m).transformByTransform3D(t);
  }

  /** Transforms `m` by affine `Mat4` `mat` into `out`. */
  static transformByMat4(
    m: ReadonlyConvexMesh,
    mat: ReadonlyMat4,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.copy(m).transformByMat4(mat);
  }

  /** Returns the number of vertices in `m`. */
  static vertexCount(m: ReadonlyConvexMesh): number {
    return TriangleMesh.vertexCount(m);
  }

  /** Returns the number of triangles in `m`. */
  static triangleCount(m: ReadonlyConvexMesh): number {
    return TriangleMesh.triangleCount(m);
  }

  /** Writes the `index`-th vertex of `m` into `out`. */
  static getVertex(m: ReadonlyConvexMesh, index: number, out = new Vec3()): Vec3 {
    return TriangleMesh.getVertex(m, index, out);
  }

  /** Writes the `triangleIndex`-th triangle of `m` into `out`. */
  static getTriangle(
    m: ReadonlyConvexMesh,
    triangleIndex: number,
    out = new Triangle3D(),
  ): Triangle3D {
    return TriangleMesh.getTriangle(m, triangleIndex, out);
  }

  /** Returns all triangles of `m` as a new `Triangle3D[]` array. */
  static getTriangles(m: ReadonlyConvexMesh): Triangle3D[] {
    return TriangleMesh.getTriangles(m);
  }

  /** Writes the unit outward-CCW face normal of triangle `triangleIndex` into `out`. */
  static getFaceNormal(m: ReadonlyConvexMesh, triangleIndex: number, out = new Vec3()): Vec3 {
    return TriangleMesh.getFaceNormal(m, triangleIndex, out);
  }

  /** Writes tightly packed unit face normals into `out`. */
  static getFaceNormals(m: ReadonlyConvexMesh, out?: Float32Array): Float32Array {
    return TriangleMesh.getFaceNormals(m, out);
  }

  /** Writes tightly packed smooth unit vertex normals into `out`. */
  static getVertexNormals(m: ReadonlyConvexMesh, out?: Float32Array): Float32Array {
    return TriangleMesh.getVertexNormals(m, out);
  }

  /** Returns the index of the farthest vertex of `m` in `direction` (`-1` if empty). */
  static getSupportIndex(m: ReadonlyConvexMesh, direction: ReadonlyVec3): number {
    const pos = m.positions;
    const n = Math.floor(pos.length / 3);
    if (n === 0) {
      return -1;
    }
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    let bestIdx = 0;
    let bestDot = pos[0] * dx + pos[1] * dy + pos[2] * dz;
    for (let i = 1; i < n; i++) {
      const o = i * 3;
      const d = pos[o] * dx + pos[o + 1] * dy + pos[o + 2] * dz;
      if (d > bestDot) {
        bestDot = d;
        bestIdx = i;
      }
    }
    return bestIdx;
  }

  /** Writes the farthest vertex of `m` in `direction` into `out`. */
  static getSupport(m: ReadonlyConvexMesh, direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    const idx = ConvexMesh.getSupportIndex(m, direction);
    if (idx < 0) {
      return out.set(0, 0, 0);
    }
    const o = idx * 3;
    return out.set(m.positions[o], m.positions[o + 1], m.positions[o + 2]);
  }

  /** Returns deduplicated outward-facing unit bounding `Plane`s of `m`. */
  static getFacePlanes(m: ReadonlyConvexMesh, epsilon = ConvexMesh.EPSILON): Plane[] {
    const pos = m.positions;
    const idx = m.indices;
    const vCount = Math.floor(pos.length / 3);
    const triCount = Math.floor(idx.length / 3);
    const planes: Plane[] = [];
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const i0 = idx[base];
      const i1 = idx[base + 1];
      const i2 = idx[base + 2];
      if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
        continue;
      }
      const o0 = i0 * 3;
      const o1 = i1 * 3;
      const o2 = i2 * 3;
      const ax = pos[o0];
      const ay = pos[o0 + 1];
      const az = pos[o0 + 2];
      const abx = pos[o1] - ax;
      const aby = pos[o1 + 1] - ay;
      const abz = pos[o1 + 2] - az;
      const acx = pos[o2] - ax;
      const acy = pos[o2 + 1] - ay;
      const acz = pos[o2 + 2] - az;
      const nx = aby * acz - abz * acy;
      const ny = abz * acx - abx * acz;
      const nz = abx * acy - aby * acx;
      const len = Math.hypot(nx, ny, nz);
      if (len <= GEOM_EPS) {
        continue;
      }
      const inv = 1 / len;
      const ux = nx * inv;
      const uy = ny * inv;
      const uz = nz * inv;
      // Plane equation in KaosMath: n · p + constant = 0  =>  constant = -(n · a)
      const constant = -(ux * ax + uy * ay + uz * az);

      let duplicate = false;
      for (let j = 0; j < planes.length; j++) {
        const existing = planes[j];
        if (
          Math.abs(existing.normal.x - ux) <= epsilon &&
          Math.abs(existing.normal.y - uy) <= epsilon &&
          Math.abs(existing.normal.z - uz) <= epsilon &&
          Math.abs(existing.constant - constant) <= epsilon
        ) {
          duplicate = true;
          break;
        }
      }
      if (!duplicate) {
        planes.push(new Plane({ x: ux, y: uy, z: uz }, constant));
      }
    }
    return planes;
  }

  /** Returns `true` if `p` is inside or on the surface of `m` (fast half-space test). */
  static containsPoint(
    m: ReadonlyConvexMesh,
    p: ReadonlyVec3,
    epsilon = ConvexMesh.EPSILON,
  ): boolean {
    const pos = m.positions;
    const idx = m.indices;
    const vCount = Math.floor(pos.length / 3);
    const triCount = Math.floor(idx.length / 3);
    if (vCount === 0 || triCount === 0) {
      return false;
    }
    const px = p.x;
    const py = p.y;
    const pz = p.z;
    if (!Number.isFinite(px) || !Number.isFinite(py) || !Number.isFinite(pz)) {
      return false;
    }
    let validFaces = 0;
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const i0 = idx[base];
      const i1 = idx[base + 1];
      const i2 = idx[base + 2];
      if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
        continue;
      }
      const o0 = i0 * 3;
      const o1 = i1 * 3;
      const o2 = i2 * 3;
      const ax = pos[o0];
      const ay = pos[o0 + 1];
      const az = pos[o0 + 2];
      const abx = pos[o1] - ax;
      const aby = pos[o1 + 1] - ay;
      const abz = pos[o1 + 2] - az;
      const acx = pos[o2] - ax;
      const acy = pos[o2 + 1] - ay;
      const acz = pos[o2 + 2] - az;
      const nx = aby * acz - abz * acy;
      const ny = abz * acx - abx * acz;
      const nz = abx * acy - aby * acx;
      const len = Math.hypot(nx, ny, nz);
      if (len <= GEOM_EPS) {
        continue;
      }
      validFaces++;
      const signedDist = (nx * (px - ax) + ny * (py - ay) + nz * (pz - az)) / len;
      if (!(signedDist <= epsilon)) {
        return false;
      }
    }
    return validFaces > 0;
  }

  /** Clamps `p` to `m` into `out` (`p` unchanged if inside, otherwise closest surface point). */
  static clampPoint(m: ReadonlyConvexMesh, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (TriangleMesh.isEmpty(m)) {
      return out.set(0, 0, 0);
    }
    if (ConvexMesh.containsPoint(m, p, GEOM_EPS)) {
      return out.set(p.x, p.y, p.z);
    }
    return TriangleMesh.closestPointOnSurface(m, p, out);
  }

  /**
   * Returns the exact signed distance from `p` to the boundary of `m`
   * (negative inside, `0` on surface, positive outside).
   */
  static signedDistanceToPoint(m: ReadonlyConvexMesh, p: ReadonlyVec3): number {
    const pos = m.positions;
    const idx = m.indices;
    const vCount = Math.floor(pos.length / 3);
    const triCount = Math.floor(idx.length / 3);
    if (vCount === 0 || triCount === 0) {
      return Infinity;
    }
    const px = p.x;
    const py = p.y;
    const pz = p.z;
    let maxPlaneDist = -Infinity;
    let validFaces = 0;

    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const i0 = idx[base];
      const i1 = idx[base + 1];
      const i2 = idx[base + 2];
      if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
        continue;
      }
      const o0 = i0 * 3;
      const o1 = i1 * 3;
      const o2 = i2 * 3;
      const ax = pos[o0];
      const ay = pos[o0 + 1];
      const az = pos[o0 + 2];
      const abx = pos[o1] - ax;
      const aby = pos[o1 + 1] - ay;
      const abz = pos[o1 + 2] - az;
      const acx = pos[o2] - ax;
      const acy = pos[o2 + 1] - ay;
      const acz = pos[o2 + 2] - az;
      const nx = aby * acz - abz * acy;
      const ny = abz * acx - abx * acz;
      const nz = abx * acy - aby * acx;
      const len = Math.hypot(nx, ny, nz);
      if (len <= GEOM_EPS) {
        continue;
      }
      validFaces++;
      const d = (nx * (px - ax) + ny * (py - ay) + nz * (pz - az)) / len;
      if (d > maxPlaneDist) {
        maxPlaneDist = d;
      }
    }

    if (validFaces === 0) {
      return Infinity;
    }
    // Inside or on boundary of a convex polyhedron: exact SDF is max signed plane distance
    if (maxPlaneDist <= 0) {
      return maxPlaneDist;
    }
    // Outside: exact Euclidean distance to closest point on triangle surface
    TriangleMesh.closestPointOnSurface(m, p, scratchSignedDistClosest);
    return Math.hypot(
      px - scratchSignedDistClosest.x,
      py - scratchSignedDistClosest.y,
      pz - scratchSignedDistClosest.z,
    );
  }

  /** Returns the unsigned distance from `p` to `m` (`0` if inside or on surface). */
  static distanceToPoint(m: ReadonlyConvexMesh, p: ReadonlyVec3): number {
    return Math.max(0, ConvexMesh.signedDistanceToPoint(m, p));
  }

  /** Returns the squared Euclidean distance from `m` to `p` (`0` if inside or on surface). */
  static distanceToPointSq(m: ReadonlyConvexMesh, p: ReadonlyVec3): number {
    const pos = m.positions;
    const idx = m.indices;
    const vCount = Math.floor(pos.length / 3);
    const triCount = Math.floor(idx.length / 3);
    if (vCount === 0 || triCount === 0) {
      return Infinity;
    }
    const px = p.x;
    const py = p.y;
    const pz = p.z;
    const epsSq = GEOM_EPS * GEOM_EPS;
    let validFaces = 0;
    let inside = true;

    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const i0 = idx[base];
      const i1 = idx[base + 1];
      const i2 = idx[base + 2];
      if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
        continue;
      }
      const o0 = i0 * 3;
      const o1 = i1 * 3;
      const o2 = i2 * 3;
      const ax = pos[o0];
      const ay = pos[o0 + 1];
      const az = pos[o0 + 2];
      const abx = pos[o1] - ax;
      const aby = pos[o1 + 1] - ay;
      const abz = pos[o1 + 2] - az;
      const acx = pos[o2] - ax;
      const acy = pos[o2 + 1] - ay;
      const acz = pos[o2 + 2] - az;
      const nx = aby * acz - abz * acy;
      const ny = abz * acx - abx * acz;
      const nz = abx * acy - aby * acx;
      if (nx * nx + ny * ny + nz * nz <= epsSq) {
        continue;
      }
      validFaces++;
      if (inside && nx * (px - ax) + ny * (py - ay) + nz * (pz - az) > 0) {
        inside = false;
      }
    }

    if (validFaces === 0) {
      return Infinity;
    }
    if (inside) {
      return 0;
    }
    TriangleMesh.closestPointOnSurface(m, p, scratchSignedDistClosest);
    const dx = px - scratchSignedDistClosest.x;
    const dy = py - scratchSignedDistClosest.y;
    const dz = pz - scratchSignedDistClosest.z;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Writes the axis-aligned bounding box of `m` into `out`. */
  static getBounds(m: ReadonlyConvexMesh, out = new AABB3D()): AABB3D {
    return TriangleMesh.getBounds(m, out);
  }

  /** Returns the signed volume of `m`. */
  static signedVolume(m: ReadonlyConvexMesh): number {
    return TriangleMesh.signedVolume(m);
  }

  /** Returns the unsigned volume of `m`. */
  static volume(m: ReadonlyConvexMesh): number {
    return TriangleMesh.volume(m);
  }

  /** Returns the total surface area of `m`. */
  static surfaceArea(m: ReadonlyConvexMesh): number {
    return TriangleMesh.surfaceArea(m);
  }

  /** Writes the centroid of `m` into `out`. */
  static getCentroid(m: ReadonlyConvexMesh, out = new Vec3()): Vec3 {
    return TriangleMesh.getCentroid(m, out);
  }

  /** Returns `true` if `m` is closed and watertight. */
  static isClosed(m: ReadonlyConvexMesh): boolean {
    return TriangleMesh.isClosed(m);
  }

  /** Returns `true` if `m` is a closed, outward-CCW convex polyhedron within `epsilon`. */
  static isConvex(m: ReadonlyConvexMesh, epsilon = ConvexMesh.EPSILON): boolean {
    return TriangleMesh.isConvex(m, epsilon);
  }

  /** Returns `true` if `m` is empty. */
  static isEmpty(m: ReadonlyConvexMesh): boolean {
    return TriangleMesh.isEmpty(m);
  }

  /** Returns `true` if `a` and `b` are strictly equal. */
  static equals(a: ReadonlyConvexMesh, b: ReadonlyConvexMesh): boolean {
    return TriangleMesh.equals(a, b);
  }

  /** Returns `true` if `a` and `b` are approximately equal within `epsilon`. */
  static approxEquals(
    a: ReadonlyConvexMesh,
    b: ReadonlyConvexMesh,
    epsilon = ConvexMesh.EPSILON,
  ): boolean {
    return TriangleMesh.approxEquals(a, b, epsilon);
  }

  /** Returns `true` if all vertex coordinates are finite and all indices are in bounds. */
  static isFinite(m: ReadonlyConvexMesh): boolean {
    return TriangleMesh.isFinite(m);
  }
}
