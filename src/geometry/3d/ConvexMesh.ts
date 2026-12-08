import type { ReadonlyMat4 } from "../../matrix/Mat4.js";
import type { ReadonlyQuat } from "../../transform/Quat.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../utils.js";
import type { ReadonlyVec3, Vec3Like } from "../../vector/Vec3.js";
import { Vec3 } from "../../vector/Vec3.js";
import {
  buildBoxMesh,
  buildConeMesh,
  buildCylinderMesh,
  buildFrustumMesh,
  buildOBBMesh,
  buildSphereMesh,
  computeConvexHull3D,
} from "./_meshBuilders.js";
import type { ReadonlyBox3D } from "./Box3D.js";
import { Box3D } from "./Box3D.js";
import type { ReadonlyCone } from "./Cone.js";
import type { ReadonlyCylinder } from "./Cylinder.js";
import type { ReadonlyFrustum } from "./Frustum.js";
import type { ReadonlyMesh } from "./Mesh.js";
import { Mesh } from "./Mesh.js";
import type { ReadonlyOBB3D } from "./OBB3D.js";
import { Plane } from "./Plane.js";
import type { ReadonlySphere } from "./Sphere.js";
import type { ReadonlyTriangle3D } from "./Triangle3D.js";
import { Triangle3D } from "./Triangle3D.js";

/** A mutable 3D convex polyhedron-like object with `vertices` and outward-CCW triangle `indices`. */
export interface ConvexMeshLike {
  vertices: Vec3Like[];
  indices: number[];
}

/**
 * A read-only 3D convex polyhedron-like object with `vertices` and outward-CCW triangle `indices`.
 * Structurally assignable to `ReadonlyMesh`.
 */
export interface ReadonlyConvexMesh {
  readonly vertices: readonly ReadonlyVec3[];
  readonly indices: readonly number[];
}

const GEOM_EPS = 1e-12;
const tmpClosest = new Vec3();

function flipIndices(indices: number[]): void {
  const triCount = Math.floor(indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    const base = i * 3;
    const tmp = indices[base + 1];
    indices[base + 1] = indices[base + 2];
    indices[base + 2] = tmp;
  }
}

/**
 * 3D convex polyhedron (convex hull) defined by `vertices` and outward-facing CCW triangle `indices`
 * (right-handed, Y-up).
 *
 * Structurally assignable to `ReadonlyMesh`, while providing fast convex-only operations:
 * 3D Quickhull construction (`fromPoints` / `fromMesh`), support-point queries (`getSupport`),
 * deduplicated outward half-space planes (`getFacePlanes`), fast half-space containment & SDF,
 * and winding-preserving affine transforms.
 */
export class ConvexMesh implements ConvexMeshLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = 1e-6;

  /** Frozen empty convex mesh (`vertices = []`, `indices = []`). */
  static readonly EMPTY: ReadonlyConvexMesh = (() => {
    const m = new ConvexMesh();
    Object.freeze(m.vertices);
    Object.freeze(m.indices);
    return Object.freeze(m);
  })();

  //////// Properties

  vertices: Vec3[];
  indices: number[];

  //////// Constructor

  /**
   * Creates a new `ConvexMesh` by deep-copying `vertices` and `indices` directly (no hull recomputation).
   * Use `ConvexMesh.fromPoints()` or `ConvexMesh.fromMesh()` to compute a 3D convex hull.
   */
  constructor(vertices?: ArrayLike<ReadonlyVec3>, indices?: ArrayLike<number>) {
    this.vertices = [];
    this.indices = [];
    if (vertices) {
      for (let i = 0; i < vertices.length; i++) {
        const v = vertices[i];
        this.vertices.push(new Vec3(v.x, v.y, v.z));
      }
    }
    if (indices) {
      for (let i = 0; i < indices.length; i++) {
        this.indices.push(indices[i]);
      }
    }
  }

  //////// Public methods

  /** Replaces all vertices and indices by deep-copying `vertices` and `indices` directly. */
  set(vertices: ArrayLike<ReadonlyVec3>, indices: ArrayLike<number>): this {
    const vLen = vertices.length;
    this.vertices.length = vLen;
    for (let i = 0; i < vLen; i++) {
      const v = vertices[i];
      if (this.vertices[i]) {
        this.vertices[i].set(v.x, v.y, v.z);
      } else {
        this.vertices[i] = new Vec3(v.x, v.y, v.z);
      }
    }
    const iLen = indices.length;
    this.indices.length = iLen;
    for (let i = 0; i < iLen; i++) {
      this.indices[i] = indices[i];
    }
    return this;
  }

  /** Removes all vertices and indices (makes the convex mesh empty). */
  clear(): this {
    this.vertices.length = 0;
    this.indices.length = 0;
    return this;
  }

  /** Alias for `clear()`. Makes the convex mesh empty. */
  makeEmpty(): this {
    this.vertices.length = 0;
    this.indices.length = 0;
    return this;
  }

  /** Deep-copies `m` into this convex mesh. */
  copy(m: ReadonlyConvexMesh): this {
    return this.set(m.vertices, m.indices);
  }

  /** Returns a new deep-copied `ConvexMesh`. */
  clone(): ConvexMesh {
    return new ConvexMesh(this.vertices, this.indices);
  }

  /** Copies this convex mesh into a general `Mesh` (`out`). */
  toMesh(out = new Mesh()): Mesh {
    return out.set(this.vertices, this.indices);
  }

  /**
   * Computes the 3D convex hull of `points` using 3D Quickhull.
   * Leaves this mesh empty if `points` has fewer than 4 points or is degenerate (coplanar/collinear).
   */
  fromPoints(points: ArrayLike<ReadonlyVec3>): this {
    const raw = computeConvexHull3D(points);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Computes the 3D convex hull of `mesh`'s vertices. */
  fromMesh(mesh: ReadonlyMesh): this {
    return this.fromPoints(mesh.vertices);
  }

  /** Computes the 3D convex hull of all vertices of `triangles`. */
  fromTriangles(triangles: ArrayLike<ReadonlyTriangle3D>): this {
    const pts: ReadonlyVec3[] = [];
    for (let i = 0; i < triangles.length; i++) {
      const tri = triangles[i];
      const base = i * 3;
      pts[base] = tri.a;
      pts[base + 1] = tri.b;
      pts[base + 2] = tri.c;
    }
    return this.fromPoints(pts);
  }

  /**
   * Populates this convex mesh from flat vertex positions `[x0, y0, z0, ...]` and optional `indices`.
   * If `indices` is omitted, computes the 3D convex hull of the positions.
   */
  fromArray(
    positions: ArrayLike<number>,
    indices?: ArrayLike<number>,
    vertexCount?: number,
    offset = 0,
  ): this {
    const avail = Math.max(0, Math.floor((positions.length - offset) / 3));
    const n = vertexCount === undefined ? avail : Math.max(0, Math.min(vertexCount, avail));
    if (!indices) {
      const pts: Vec3[] = [];
      for (let i = 0; i < n; i++) {
        const idx = offset + i * 3;
        pts[i] = new Vec3(positions[idx], positions[idx + 1], positions[idx + 2]);
      }
      return this.fromPoints(pts);
    }
    this.vertices.length = n;
    for (let i = 0; i < n; i++) {
      const idx = offset + i * 3;
      if (this.vertices[i]) {
        this.vertices[i].set(positions[idx], positions[idx + 1], positions[idx + 2]);
      } else {
        this.vertices[i] = new Vec3(positions[idx], positions[idx + 1], positions[idx + 2]);
      }
    }
    this.indices.length = indices.length;
    for (let i = 0; i < indices.length; i++) {
      this.indices[i] = indices[i];
    }
    return this;
  }

  /** Writes vertex positions `[x0, y0, z0, ...]` into `out` starting at `offset`. */
  toArray(): number[];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    const target: MutableArrayLike<number> = out ?? [];
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      const idx = offset + i * 3;
      target[idx] = v.x;
      target[idx + 1] = v.y;
      target[idx + 2] = v.z;
    }
    return target;
  }

  /** Sets this convex mesh to an axis-aligned `Box3D` (8 vertices, 12 outward-CCW triangles). */
  fromBox(box: ReadonlyBox3D): this {
    const raw = buildBoxMesh(box);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this convex mesh to an oriented bounding box `OBB3D` (8 vertices, 12 outward-CCW triangles). */
  fromOBB(obb: ReadonlyOBB3D): this {
    const raw = buildOBBMesh(obb);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this convex mesh to a `Frustum` (8 vertices, 12 outward-CCW triangles). */
  fromFrustum(frustum: ReadonlyFrustum): this {
    const raw = buildFrustumMesh(frustum);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this convex mesh to a tessellated `Sphere` (closed, convex, outward-CCW). */
  fromSphere(sphere: ReadonlySphere, widthSegments = 16, heightSegments = 12): this {
    const raw = buildSphereMesh(sphere, widthSegments, heightSegments);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this convex mesh to a tessellated `Cylinder` (closed, convex, outward-CCW). */
  fromCylinder(cylinder: ReadonlyCylinder, radialSegments = 16): this {
    const raw = buildCylinderMesh(cylinder, radialSegments);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this convex mesh to a tessellated `Cone` (closed, convex, outward-CCW). */
  fromCone(cone: ReadonlyCone, radialSegments = 16): this {
    const raw = buildConeMesh(cone, radialSegments);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  //////// Geometric properties & convex queries

  /** Returns the number of vertices. */
  vertexCount(): number {
    return this.vertices.length;
  }

  /** Returns the number of triangles (`Math.floor(indices.length / 3)`). */
  triangleCount(): number {
    return Math.floor(this.indices.length / 3);
  }

  /** Writes the `triangleIndex`-th triangle into `out`. */
  getTriangle(triangleIndex: number, out = new Triangle3D()): Triangle3D {
    return Mesh.getTriangle(this, triangleIndex, out);
  }

  /** Returns all triangles as a new `Triangle3D[]` array. */
  getTriangles(): Triangle3D[] {
    return Mesh.getTriangles(this);
  }

  /** Writes the axis-aligned bounding box enclosing all vertices into `out`. */
  getBounds(out = new Box3D()): Box3D {
    return Mesh.getBounds(this, out);
  }

  /** Returns the signed volume of this convex mesh (positive for outward-CCW meshes). */
  signedVolume(): number {
    return Mesh.signedVolume(this);
  }

  /** Returns the unsigned volume of this convex mesh. */
  volume(): number {
    return Mesh.volume(this);
  }

  /** Returns the total surface area of all triangles. */
  surfaceArea(): number {
    return Mesh.surfaceArea(this);
  }

  /** Writes the volume-weighted centroid of this convex mesh into `out`. */
  getCentroid(out = new Vec3()): Vec3 {
    return Mesh.getCentroid(this, out);
  }

  /** Writes the unit outward-CCW normal of the `triangleIndex`-th triangle into `out`. */
  getFaceNormal(triangleIndex: number, out = new Vec3()): Vec3 {
    return Mesh.getFaceNormal(this, triangleIndex, out);
  }

  /** Returns an array of unit face normals, one per triangle. */
  getFaceNormals(): Vec3[] {
    return Mesh.getFaceNormals(this);
  }

  /** Returns an array of area-weighted smooth unit vertex normals, one per vertex. */
  getVertexNormals(): Vec3[] {
    return Mesh.getVertexNormals(this);
  }

  /**
   * Returns the deduplicated outward-facing unit bounding `Plane`s of this convex mesh.
   * For any point `p` inside or on the mesh, `plane.distanceToPoint(p) <= 0` for all planes.
   */
  getFacePlanes(epsilon = ConvexMesh.EPSILON): Plane[] {
    return ConvexMesh.getFacePlanes(this, epsilon);
  }

  /**
   * Returns the index of the farthest vertex in `direction` (`-1` if empty).
   */
  getSupportIndex(direction: ReadonlyVec3): number {
    return ConvexMesh.getSupportIndex(this, direction);
  }

  /**
   * Writes the farthest vertex in `direction` (the convex support point) into `out`.
   */
  getSupport(direction: ReadonlyVec3, out = new Vec3()): Vec3 {
    return ConvexMesh.getSupport(this, direction, out);
  }

  /** Returns `true` if this mesh is a closed, watertight oriented 2-manifold surface. */
  isClosed(): boolean {
    return Mesh.isClosed(this);
  }

  /** Validates that this mesh is a closed, outward-CCW convex polyhedron within `epsilon`. */
  isConvex(epsilon = ConvexMesh.EPSILON): boolean {
    return Mesh.isConvex(this, epsilon);
  }

  //////// Transforms (preserve outward-CCW winding on reflections)

  /** Translates all vertices by `offset`. */
  translate(offset: ReadonlyVec3): this {
    const ox = offset.x;
    const oy = offset.y;
    const oz = offset.z;
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      v.x += ox;
      v.y += oy;
      v.z += oz;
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
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      const rx = v.x - px;
      const ry = v.y - py;
      const rz = v.z - pz;
      const tx = 2 * (qy * rz - qz * ry);
      const ty = 2 * (qz * rx - qx * rz);
      const tz = 2 * (qx * ry - qy * rx);
      v.x = rx + qw * tx + (qy * tz - qz * ty) + px;
      v.y = ry + qw * ty + (qz * tx - qx * tz) + py;
      v.z = rz + qw * tz + (qx * ty - qy * tx) + pz;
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
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      v.x = px + (v.x - px) * factor;
      v.y = py + (v.y - py) * factor;
      v.z = pz + (v.z - pz) * factor;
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
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      v.x = px + (v.x - px) * sx;
      v.y = py + (v.y - py) * sy;
      v.z = pz + (v.z - pz) * sz;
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
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      const vx = v.x * sx;
      const vy = v.y * sy;
      const vz = v.z * sz;
      const tx = 2 * (qy * vz - qz * vy);
      const ty = 2 * (qz * vx - qx * vz);
      const tz = 2 * (qx * vy - qy * vx);
      v.x = vx + qw * tx + (qy * tz - qz * ty) + px;
      v.y = vy + qw * ty + (qz * tx - qx * tz) + py;
      v.z = vz + qw * tz + (qx * ty - qy * tx) + pz;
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
    for (let i = 0; i < this.vertices.length; i++) {
      const v = this.vertices[i];
      const x = v.x;
      const y = v.y;
      const z = v.z;
      v.x = m.m00 * x + m.m01 * y + m.m02 * z + m.m03;
      v.y = m.m10 * x + m.m11 * y + m.m12 * z + m.m13;
      v.z = m.m20 * x + m.m21 * y + m.m22 * z + m.m23;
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
    return Mesh.closestPointOnSurface(this, p, out);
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

  //////// Validation & comparison

  /** Returns `true` if the convex mesh has no vertices or fewer than 3 indices. */
  isEmpty(): boolean {
    return Mesh.isEmpty(this);
  }

  /** Returns `true` if `m` has identical vertices and indices. */
  equals(m: ReadonlyConvexMesh): boolean {
    return Mesh.equals(this, m);
  }

  /** Returns `true` if `m` has identical indices and vertices within `epsilon`. */
  approxEquals(m: ReadonlyConvexMesh, epsilon = ConvexMesh.EPSILON): boolean {
    return Mesh.approxEquals(this, m, epsilon);
  }

  /** Returns `true` if all vertex coordinates and indices are finite. */
  isFinite(): boolean {
    return Mesh.isFinite(this);
  }

  toString(): string {
    return `ConvexMesh(vertices: ${this.vertices.length}, triangles: ${this.triangleCount()})`;
  }

  //////// Static methods

  /** Creates a new `ConvexMesh` copied from `m` into `out`. */
  static from(m: ReadonlyConvexMesh, out = new ConvexMesh()): ConvexMesh {
    return out.copy(m);
  }

  /** Computes the 3D convex hull of `points` into `out`. */
  static fromPoints(points: ArrayLike<ReadonlyVec3>, out = new ConvexMesh()): ConvexMesh {
    return out.fromPoints(points);
  }

  /** Computes the 3D convex hull of `mesh`'s vertices into `out`. */
  static fromMesh(mesh: ReadonlyMesh, out = new ConvexMesh()): ConvexMesh {
    return out.fromMesh(mesh);
  }

  /** Computes the 3D convex hull of `triangles` into `out`. */
  static fromTriangles(
    triangles: ArrayLike<ReadonlyTriangle3D>,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.fromTriangles(triangles);
  }

  /** Populates `out` from flat positions `[x0, y0, z0, ...]` and optional `indices`. */
  static fromArray(
    positions: ArrayLike<number>,
    indices?: ArrayLike<number>,
    vertexCount?: number,
    offset = 0,
    out = new ConvexMesh(),
  ): ConvexMesh {
    return out.fromArray(positions, indices, vertexCount, offset);
  }

  /** Builds a `ConvexMesh` from a `Box3D` into `out`. */
  static fromBox(box: ReadonlyBox3D, out = new ConvexMesh()): ConvexMesh {
    return out.fromBox(box);
  }

  /** Builds a `ConvexMesh` from an `OBB3D` into `out`. */
  static fromOBB(obb: ReadonlyOBB3D, out = new ConvexMesh()): ConvexMesh {
    return out.fromOBB(obb);
  }

  /** Builds a `ConvexMesh` from a `Frustum` into `out`. */
  static fromFrustum(frustum: ReadonlyFrustum, out = new ConvexMesh()): ConvexMesh {
    return out.fromFrustum(frustum);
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

  /** Returns the index of the farthest vertex of `m` in `direction` (`-1` if empty). */
  static getSupportIndex(m: ReadonlyConvexMesh, direction: ReadonlyVec3): number {
    const n = m.vertices.length;
    if (n === 0) {
      return -1;
    }
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    let bestIdx = 0;
    let bestDot = m.vertices[0].x * dx + m.vertices[0].y * dy + m.vertices[0].z * dz;
    for (let i = 1; i < n; i++) {
      const v = m.vertices[i];
      const d = v.x * dx + v.y * dy + v.z * dz;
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
    const v = m.vertices[idx];
    return out.set(v.x, v.y, v.z);
  }

  /** Returns deduplicated outward-facing unit bounding `Plane`s of `m`. */
  static getFacePlanes(m: ReadonlyConvexMesh, epsilon = ConvexMesh.EPSILON): Plane[] {
    const triCount = Math.floor(m.indices.length / 3);
    const planes: Plane[] = [];
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const a = m.vertices[m.indices[base]];
      const b = m.vertices[m.indices[base + 1]];
      const c = m.vertices[m.indices[base + 2]];
      const abx = b.x - a.x;
      const aby = b.y - a.y;
      const abz = b.z - a.z;
      const acx = c.x - a.x;
      const acy = c.y - a.y;
      const acz = c.z - a.z;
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
      const constant = -(ux * a.x + uy * a.y + uz * a.z);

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
    const triCount = Math.floor(m.indices.length / 3);
    if (triCount === 0) {
      return false;
    }
    const px = p.x;
    const py = p.y;
    const pz = p.z;
    let validFaces = 0;
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const a = m.vertices[m.indices[base]];
      const b = m.vertices[m.indices[base + 1]];
      const c = m.vertices[m.indices[base + 2]];
      const abx = b.x - a.x;
      const aby = b.y - a.y;
      const abz = b.z - a.z;
      const acx = c.x - a.x;
      const acy = c.y - a.y;
      const acz = c.z - a.z;
      const nx = aby * acz - abz * acy;
      const ny = abz * acx - abx * acz;
      const nz = abx * acy - aby * acx;
      const len = Math.hypot(nx, ny, nz);
      if (len <= GEOM_EPS) {
        continue;
      }
      validFaces++;
      const signedDist = (nx * (px - a.x) + ny * (py - a.y) + nz * (pz - a.z)) / len;
      if (signedDist > epsilon) {
        return false;
      }
    }
    return validFaces > 0;
  }

  /** Clamps `p` to `m` into `out` (`p` unchanged if inside, otherwise closest surface point). */
  static clampPoint(m: ReadonlyConvexMesh, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (Mesh.isEmpty(m)) {
      return out.set(0, 0, 0);
    }
    if (ConvexMesh.containsPoint(m, p, GEOM_EPS)) {
      return out.set(p.x, p.y, p.z);
    }
    return Mesh.closestPointOnSurface(m, p, out);
  }

  /**
   * Returns the exact signed distance from `p` to the boundary of `m`
   * (negative inside, `0` on surface, positive outside).
   */
  static signedDistanceToPoint(m: ReadonlyConvexMesh, p: ReadonlyVec3): number {
    const triCount = Math.floor(m.indices.length / 3);
    if (triCount === 0) {
      return Infinity;
    }
    const px = p.x;
    const py = p.y;
    const pz = p.z;
    let maxPlaneDist = -Infinity;
    let validFaces = 0;

    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const a = m.vertices[m.indices[base]];
      const b = m.vertices[m.indices[base + 1]];
      const c = m.vertices[m.indices[base + 2]];
      const abx = b.x - a.x;
      const aby = b.y - a.y;
      const abz = b.z - a.z;
      const acx = c.x - a.x;
      const acy = c.y - a.y;
      const acz = c.z - a.z;
      const nx = aby * acz - abz * acy;
      const ny = abz * acx - abx * acz;
      const nz = abx * acy - aby * acx;
      const len = Math.hypot(nx, ny, nz);
      if (len <= GEOM_EPS) {
        continue;
      }
      validFaces++;
      const d = (nx * (px - a.x) + ny * (py - a.y) + nz * (pz - a.z)) / len;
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
    Mesh.closestPointOnSurface(m, p, tmpClosest);
    return Math.hypot(px - tmpClosest.x, py - tmpClosest.y, pz - tmpClosest.z);
  }

  /** Returns the unsigned distance from `p` to `m` (`0` if inside or on surface). */
  static distanceToPoint(m: ReadonlyConvexMesh, p: ReadonlyVec3): number {
    return Math.max(0, ConvexMesh.signedDistanceToPoint(m, p));
  }

  /** Writes the axis-aligned bounding box of `m` into `out`. */
  static getBounds(m: ReadonlyConvexMesh, out = new Box3D()): Box3D {
    return Mesh.getBounds(m, out);
  }

  /** Returns the signed volume of `m`. */
  static signedVolume(m: ReadonlyConvexMesh): number {
    return Mesh.signedVolume(m);
  }

  /** Returns the unsigned volume of `m`. */
  static volume(m: ReadonlyConvexMesh): number {
    return Mesh.volume(m);
  }

  /** Returns the total surface area of `m`. */
  static surfaceArea(m: ReadonlyConvexMesh): number {
    return Mesh.surfaceArea(m);
  }

  /** Writes the centroid of `m` into `out`. */
  static getCentroid(m: ReadonlyConvexMesh, out = new Vec3()): Vec3 {
    return Mesh.getCentroid(m, out);
  }

  /** Returns `true` if `m` is closed and watertight. */
  static isClosed(m: ReadonlyConvexMesh): boolean {
    return Mesh.isClosed(m);
  }

  /** Returns `true` if `m` is a closed, outward-CCW convex polyhedron within `epsilon`. */
  static isConvex(m: ReadonlyConvexMesh, epsilon = ConvexMesh.EPSILON): boolean {
    return Mesh.isConvex(m, epsilon);
  }

  /** Returns `true` if `m` is empty. */
  static isEmpty(m: ReadonlyConvexMesh): boolean {
    return Mesh.isEmpty(m);
  }

  /** Returns `true` if `a` and `b` are strictly equal. */
  static equals(a: ReadonlyConvexMesh, b: ReadonlyConvexMesh): boolean {
    return Mesh.equals(a, b);
  }

  /** Returns `true` if `a` and `b` are approximately equal within `epsilon`. */
  static approxEquals(
    a: ReadonlyConvexMesh,
    b: ReadonlyConvexMesh,
    epsilon = ConvexMesh.EPSILON,
  ): boolean {
    return Mesh.approxEquals(a, b, epsilon);
  }

  /** Returns `true` if all vertex coordinates and indices of `m` are finite. */
  static isFinite(m: ReadonlyConvexMesh): boolean {
    return Mesh.isFinite(m);
  }
}
