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
import type { ReadonlyOBB3D } from "./OBB3D.js";
import type { ReadonlySphere } from "./Sphere.js";
import type { ReadonlyTriangle3D } from "./Triangle3D.js";
import { Triangle3D } from "./Triangle3D.js";

/** A mutable indexed 3D triangle mesh-like object with `vertices` and triangle `indices`. */
export interface MeshLike {
  vertices: Vec3Like[];
  indices: number[];
}

/** A read-only indexed 3D triangle mesh-like object with `vertices` and triangle `indices`. */
export interface ReadonlyMesh {
  readonly vertices: readonly ReadonlyVec3[];
  readonly indices: readonly number[];
}

const GEOM_EPS = 1e-12;
const INV_FOUR_PI = 1 / (4 * Math.PI);

/**
 * Closest point on triangle (a, b, c) to point p (Ericson, Real-Time Collision Detection §5.1.5).
 * Returns squared distance and writes closest point to `out`.
 */
function closestPointOnTriangle3D(
  px: number,
  py: number,
  pz: number,
  a: ReadonlyVec3,
  b: ReadonlyVec3,
  c: ReadonlyVec3,
  out: Vec3,
): number {
  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const abz = b.z - a.z;
  const acx = c.x - a.x;
  const acy = c.y - a.y;
  const acz = c.z - a.z;
  const apx = px - a.x;
  const apy = py - a.y;
  const apz = pz - a.z;

  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) {
    out.set(a.x, a.y, a.z);
    const dx = px - a.x;
    const dy = py - a.y;
    const dz = pz - a.z;
    return dx * dx + dy * dy + dz * dz;
  }

  const bpx = px - b.x;
  const bpy = py - b.y;
  const bpz = pz - b.z;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) {
    out.set(b.x, b.y, b.z);
    const dx = px - b.x;
    const dy = py - b.y;
    const dz = pz - b.z;
    return dx * dx + dy * dy + dz * dz;
  }

  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    const cx = a.x + abx * v;
    const cy = a.y + aby * v;
    const cz = a.z + abz * v;
    out.set(cx, cy, cz);
    const dx = px - cx;
    const dy = py - cy;
    const dz = pz - cz;
    return dx * dx + dy * dy + dz * dz;
  }

  const cpx = px - c.x;
  const cpy = py - c.y;
  const cpz = pz - c.z;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) {
    out.set(c.x, c.y, c.z);
    const dx = px - c.x;
    const dy = py - c.y;
    const dz = pz - c.z;
    return dx * dx + dy * dy + dz * dz;
  }

  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    const cx = a.x + acx * w;
    const cy = a.y + acy * w;
    const cz = a.z + acz * w;
    out.set(cx, cy, cz);
    const dx = px - cx;
    const dy = py - cy;
    const dz = pz - cz;
    return dx * dx + dy * dy + dz * dz;
  }

  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / (d4 - d3 + (d5 - d6));
    const cx = b.x + (c.x - b.x) * w;
    const cy = b.y + (c.y - b.y) * w;
    const cz = b.z + (c.z - b.z) * w;
    out.set(cx, cy, cz);
    const dx = px - cx;
    const dy = py - cy;
    const dz = pz - cz;
    return dx * dx + dy * dy + dz * dz;
  }

  const denom = 1 / (va + vb + vc);
  const v = vb * denom;
  const w = vc * denom;
  const cx = a.x + abx * v + acx * w;
  const cy = a.y + aby * v + acy * w;
  const cz = a.z + abz * v + acz * w;
  out.set(cx, cy, cz);
  const dx = px - cx;
  const dy = py - cy;
  const dz = pz - cz;
  return dx * dx + dy * dy + dz * dz;
}

const tmpClosest = new Vec3();

/**
 * General 3D indexed triangle mesh defined by `vertices` and triangle `indices`
 * (right-handed, Y-up; outward front-face winding is counter-clockwise: `(b - a) × (c - a)`).
 *
 * Supports arbitrary 3D surfaces including concave, open, and multi-component meshes.
 * For guaranteed convex volumes with fast half-space and GJK/support queries, see `ConvexMesh`.
 */
export class Mesh implements MeshLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = 1e-6;

  /** Frozen empty mesh (`vertices = []`, `indices = []`). */
  static readonly EMPTY: ReadonlyMesh = (() => {
    const m = new Mesh();
    Object.freeze(m.vertices);
    Object.freeze(m.indices);
    return Object.freeze(m);
  })();

  //////// Properties

  vertices: Vec3[];
  indices: number[];

  //////// Constructor

  /**
   * Creates a new 3D indexed triangle mesh by deep-copying `vertices` and `indices`.
   * Defaults to an empty mesh (`vertices = []`, `indices = []`).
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

  /** Replaces all vertices and indices by deep-copying `vertices` and `indices`. */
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

  /** Appends a copy of vertex `v` and returns its vertex index. */
  addVertex(v: ReadonlyVec3): number {
    this.vertices.push(new Vec3(v.x, v.y, v.z));
    return this.vertices.length - 1;
  }

  /** Appends a triangle defined by vertex indices `(i0, i1, i2)`. */
  addTriangle(i0: number, i1: number, i2: number): this {
    this.indices.push(i0, i1, i2);
    return this;
  }

  /** Removes all vertices and indices (makes the mesh empty). */
  clear(): this {
    this.vertices.length = 0;
    this.indices.length = 0;
    return this;
  }

  /** Alias for `clear()`. Makes the mesh empty. */
  makeEmpty(): this {
    this.vertices.length = 0;
    this.indices.length = 0;
    return this;
  }

  /** Deep-copies `m` into this mesh. */
  copy(m: ReadonlyMesh): this {
    return this.set(m.vertices, m.indices);
  }

  /** Returns a new deep-copied `Mesh`. */
  clone(): Mesh {
    return new Mesh(this.vertices, this.indices);
  }

  /**
   * Populates this mesh from a flat numeric array of vertex positions `[x0, y0, z0, x1, y1, z1, ...]`
   * and an optional `indices` array. If `indices` is omitted, sequential triangle indices `[0, 1, 2, ...]` are generated.
   */
  fromArray(
    positions: ArrayLike<number>,
    indices?: ArrayLike<number>,
    vertexCount?: number,
    offset = 0,
  ): this {
    const avail = Math.max(0, Math.floor((positions.length - offset) / 3));
    const n = vertexCount === undefined ? avail : Math.max(0, Math.min(vertexCount, avail));
    this.vertices.length = n;
    for (let i = 0; i < n; i++) {
      const idx = offset + i * 3;
      if (this.vertices[i]) {
        this.vertices[i].set(positions[idx], positions[idx + 1], positions[idx + 2]);
      } else {
        this.vertices[i] = new Vec3(positions[idx], positions[idx + 1], positions[idx + 2]);
      }
    }
    if (indices) {
      this.indices.length = indices.length;
      for (let i = 0; i < indices.length; i++) {
        this.indices[i] = indices[i];
      }
    } else {
      const triIndices = Math.floor(n / 3) * 3;
      this.indices.length = triIndices;
      for (let i = 0; i < triIndices; i++) {
        this.indices[i] = i;
      }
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

  /** Populates this mesh from a list of `Triangle3D` objects (3 vertices per triangle). */
  fromTriangles(triangles: ArrayLike<ReadonlyTriangle3D>): this {
    const count = triangles.length;
    this.vertices.length = count * 3;
    this.indices.length = count * 3;
    for (let i = 0; i < count; i++) {
      const tri = triangles[i];
      const base = i * 3;
      if (this.vertices[base]) {
        this.vertices[base].set(tri.a.x, tri.a.y, tri.a.z);
      } else {
        this.vertices[base] = new Vec3(tri.a.x, tri.a.y, tri.a.z);
      }
      if (this.vertices[base + 1]) {
        this.vertices[base + 1].set(tri.b.x, tri.b.y, tri.b.z);
      } else {
        this.vertices[base + 1] = new Vec3(tri.b.x, tri.b.y, tri.b.z);
      }
      if (this.vertices[base + 2]) {
        this.vertices[base + 2].set(tri.c.x, tri.c.y, tri.c.z);
      } else {
        this.vertices[base + 2] = new Vec3(tri.c.x, tri.c.y, tri.c.z);
      }
      this.indices[base] = base;
      this.indices[base + 1] = base + 1;
      this.indices[base + 2] = base + 2;
    }
    return this;
  }

  /** Sets this mesh to the 3D convex hull of `points` (computed via 3D Quickhull). */
  fromConvexHull(points: ArrayLike<ReadonlyVec3>): this {
    const raw = computeConvexHull3D(points);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this mesh to an axis-aligned `Box3D` (8 vertices, 12 outward-CCW triangles). */
  fromBox(box: ReadonlyBox3D): this {
    const raw = buildBoxMesh(box);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this mesh to an oriented bounding box `OBB3D` (8 vertices, 12 outward-CCW triangles). */
  fromOBB(obb: ReadonlyOBB3D): this {
    const raw = buildOBBMesh(obb);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this mesh to a `Frustum` (8 vertices, 12 outward-CCW triangles). */
  fromFrustum(frustum: ReadonlyFrustum): this {
    const raw = buildFrustumMesh(frustum);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this mesh to a tessellated `Sphere` (closed, outward-CCW). */
  fromSphere(sphere: ReadonlySphere, widthSegments = 16, heightSegments = 12): this {
    const raw = buildSphereMesh(sphere, widthSegments, heightSegments);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this mesh to a tessellated `Cylinder` (closed, outward-CCW). */
  fromCylinder(cylinder: ReadonlyCylinder, radialSegments = 16): this {
    const raw = buildCylinderMesh(cylinder, radialSegments);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  /** Sets this mesh to a tessellated `Cone` (closed, outward-CCW). */
  fromCone(cone: ReadonlyCone, radialSegments = 16): this {
    const raw = buildConeMesh(cone, radialSegments);
    this.vertices = raw.vertices;
    this.indices = raw.indices;
    return this;
  }

  //////// Geometric properties & topology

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

  /**
   * Returns the signed volume of this mesh (positive for closed outward-CCW meshes,
   * negative for inward-CW meshes).
   */
  signedVolume(): number {
    return Mesh.signedVolume(this);
  }

  /** Returns the unsigned volume (`Math.abs(this.signedVolume())`). */
  volume(): number {
    return Math.abs(Mesh.signedVolume(this));
  }

  /** Returns the total surface area of all triangles. */
  surfaceArea(): number {
    return Mesh.surfaceArea(this);
  }

  /**
   * Writes the centroid into `out`.
   * Uses the volume-weighted centroid when the mesh has non-zero signed volume,
   * falling back to the area-weighted surface centroid, then vertex mean.
   */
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
   * Returns `true` if this mesh is a closed, watertight 2-manifold surface
   * (at least 4 triangles, every directed edge `(u -> v)` has an exact twin `(v -> u)`).
   */
  isClosed(): boolean {
    return Mesh.isClosed(this);
  }

  /**
   * Returns `true` if this mesh is an oriented 2-manifold
   * (no directed edge is used more than once, and each undirected edge is shared by at most 2 triangles).
   */
  isManifold(): boolean {
    return Mesh.isManifold(this);
  }

  /**
   * Returns `true` if this mesh is a closed, outward-CCW convex polyhedron within `epsilon`.
   */
  isConvex(epsilon = Mesh.EPSILON): boolean {
    return Mesh.isConvex(this, epsilon);
  }

  /** Reverses the winding order of every triangle in-place (swaps `i1` and `i2`). */
  flipWinding(): this {
    const triCount = Math.floor(this.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const tmp = this.indices[base + 1];
      this.indices[base + 1] = this.indices[base + 2];
      this.indices[base + 2] = tmp;
    }
    return this;
  }

  /**
   * Welds vertices within `tolerance` distance, remaps triangle indices,
   * and removes degenerate triangles whose indices collapse.
   */
  mergeVertices(tolerance = Mesh.EPSILON): this {
    const vCount = this.vertices.length;
    if (vCount === 0) {
      return this;
    }

    const tol = Math.max(0, tolerance);
    const tolSq = tol * tol;
    const newVertices: Vec3[] = [];
    const remap: number[] = [];

    if (tol === 0) {
      const map = new Map<string, number>();
      for (let i = 0; i < vCount; i++) {
        const v = this.vertices[i];
        const key = `${v.x},${v.y},${v.z}`;
        const existing = map.get(key);
        if (existing !== undefined) {
          remap[i] = existing;
        } else {
          const idx = newVertices.length;
          map.set(key, idx);
          newVertices.push(new Vec3(v.x, v.y, v.z));
          remap[i] = idx;
        }
      }
    } else {
      // Spatial hash grid with cell size = tol (check 27 neighboring cells)
      const invCell = 1 / tol;
      const grid = new Map<string, number[]>();
      for (let i = 0; i < vCount; i++) {
        const v = this.vertices[i];
        const gx = Math.floor(v.x * invCell);
        const gy = Math.floor(v.y * invCell);
        const gz = Math.floor(v.z * invCell);
        let found = -1;
        for (let dx = -1; dx <= 1 && found < 0; dx++) {
          for (let dy = -1; dy <= 1 && found < 0; dy++) {
            for (let dz = -1; dz <= 1 && found < 0; dz++) {
              const bucket = grid.get(`${gx + dx},${gy + dy},${gz + dz}`);
              if (!bucket) continue;
              for (let k = 0; k < bucket.length; k++) {
                const candidate = newVertices[bucket[k]];
                const ex = v.x - candidate.x;
                const ey = v.y - candidate.y;
                const ez = v.z - candidate.z;
                if (ex * ex + ey * ey + ez * ez <= tolSq) {
                  found = bucket[k];
                  break;
                }
              }
            }
          }
        }
        if (found >= 0) {
          remap[i] = found;
        } else {
          const idx = newVertices.length;
          newVertices.push(new Vec3(v.x, v.y, v.z));
          remap[i] = idx;
          const key = `${gx},${gy},${gz}`;
          const bucket = grid.get(key);
          if (bucket) {
            bucket.push(idx);
          } else {
            grid.set(key, [idx]);
          }
        }
      }
    }

    const newIndices: number[] = [];
    const triCount = Math.floor(this.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const a = remap[this.indices[base]];
      const b = remap[this.indices[base + 1]];
      const c = remap[this.indices[base + 2]];
      if (a !== undefined && b !== undefined && c !== undefined && a !== b && b !== c && c !== a) {
        newIndices.push(a, b, c);
      }
    }

    this.vertices = newVertices;
    this.indices = newIndices;
    return this;
  }

  //////// Transforms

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

  /** Scales all vertices uniformly by `factor` around `pivot` (defaults to origin `(0, 0, 0)`). */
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
    return this;
  }

  /** Scales all vertices non-uniformly by `(s.x, s.y, s.z)` around `pivot` (defaults to origin `(0, 0, 0)`). */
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
    return this;
  }

  /** Transforms all vertices by a 3D TRS transform `t`. */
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
    return this;
  }

  /** Transforms all vertices as 3D points by a 4x4 affine column-major matrix `m`. */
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
    return this;
  }

  //////// Spatial queries

  /**
   * Computes the generalized winding number of point `p` with respect to this mesh.
   * For a closed outward-CCW mesh, returns `≈ 1` inside and `≈ 0` outside.
   */
  windingNumber(p: ReadonlyVec3): number {
    return Mesh.windingNumber(this, p);
  }

  /**
   * Returns `true` if `p` is inside or on the surface of this mesh
   * (uses generalized winding number `>= 0.5` plus surface proximity).
   */
  containsPoint(p: ReadonlyVec3): boolean {
    return Mesh.containsPoint(this, p);
  }

  /** Writes the closest point on the triangle surface of this mesh to `p` into `out`. */
  closestPointOnSurface(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Mesh.closestPointOnSurface(this, p, out);
  }

  /**
   * Clamps `p` to this mesh into `out`.
   * Returns `p` unchanged if inside the mesh; otherwise returns the closest surface point.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return Mesh.clampPoint(this, p, out);
  }

  /** Returns the unsigned Euclidean distance from `p` to this mesh (`0` if inside or on surface). */
  distanceToPoint(p: ReadonlyVec3): number {
    return Mesh.distanceToPoint(this, p);
  }

  /**
   * Returns the signed Euclidean distance from `p` to the surface of this mesh
   * (negative inside, `0` on surface, positive outside).
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return Mesh.signedDistanceToPoint(this, p);
  }

  //////// Validation & comparison

  /** Returns `true` if the mesh has no vertices or fewer than 3 indices. */
  isEmpty(): boolean {
    return Mesh.isEmpty(this);
  }

  /** Returns `true` if `m` has identical vertices and indices. */
  equals(m: ReadonlyMesh): boolean {
    return Mesh.equals(this, m);
  }

  /** Returns `true` if `m` has identical indices and vertices within `epsilon`. */
  approxEquals(m: ReadonlyMesh, epsilon = Mesh.EPSILON): boolean {
    return Mesh.approxEquals(this, m, epsilon);
  }

  /** Returns `true` if all vertex coordinates and indices are finite numbers. */
  isFinite(): boolean {
    return Mesh.isFinite(this);
  }

  toString(): string {
    return `Mesh(vertices: ${this.vertices.length}, triangles: ${this.triangleCount()})`;
  }

  //////// Static methods

  /** Creates a new `Mesh` copied from `m` into `out`. */
  static from(m: ReadonlyMesh, out = new Mesh()): Mesh {
    return out.copy(m);
  }

  /** Populates `out` from flat positions `[x0, y0, z0, ...]` and optional `indices`. */
  static fromArray(
    positions: ArrayLike<number>,
    indices?: ArrayLike<number>,
    vertexCount?: number,
    offset = 0,
    out = new Mesh(),
  ): Mesh {
    return out.fromArray(positions, indices, vertexCount, offset);
  }

  /** Populates `out` from a list of `Triangle3D` objects. */
  static fromTriangles(triangles: ArrayLike<ReadonlyTriangle3D>, out = new Mesh()): Mesh {
    return out.fromTriangles(triangles);
  }

  /** Computes the 3D convex hull of `points` into `out`. */
  static fromConvexHull(points: ArrayLike<ReadonlyVec3>, out = new Mesh()): Mesh {
    return out.fromConvexHull(points);
  }

  /** Builds a `Mesh` from a `Box3D` into `out`. */
  static fromBox(box: ReadonlyBox3D, out = new Mesh()): Mesh {
    return out.fromBox(box);
  }

  /** Builds a `Mesh` from an `OBB3D` into `out`. */
  static fromOBB(obb: ReadonlyOBB3D, out = new Mesh()): Mesh {
    return out.fromOBB(obb);
  }

  /** Builds a `Mesh` from a `Frustum` into `out`. */
  static fromFrustum(frustum: ReadonlyFrustum, out = new Mesh()): Mesh {
    return out.fromFrustum(frustum);
  }

  /** Builds a tessellated `Mesh` from a `Sphere` into `out`. */
  static fromSphere(
    sphere: ReadonlySphere,
    widthSegments = 16,
    heightSegments = 12,
    out = new Mesh(),
  ): Mesh {
    return out.fromSphere(sphere, widthSegments, heightSegments);
  }

  /** Builds a tessellated `Mesh` from a `Cylinder` into `out`. */
  static fromCylinder(cylinder: ReadonlyCylinder, radialSegments = 16, out = new Mesh()): Mesh {
    return out.fromCylinder(cylinder, radialSegments);
  }

  /** Builds a tessellated `Mesh` from a `Cone` into `out`. */
  static fromCone(cone: ReadonlyCone, radialSegments = 16, out = new Mesh()): Mesh {
    return out.fromCone(cone, radialSegments);
  }

  /** Translates `m` by `offset` into `out`. */
  static translate(m: ReadonlyMesh, offset: ReadonlyVec3, out = new Mesh()): Mesh {
    return out.copy(m).translate(offset);
  }

  /** Rotates `m` by quaternion `q` around optional `pivot` into `out`. */
  static rotate(m: ReadonlyMesh, q: ReadonlyQuat, pivot?: ReadonlyVec3, out = new Mesh()): Mesh {
    return out.copy(m).rotate(q, pivot);
  }

  /** Uniformly scales `m` by `factor` around optional `pivot` into `out`. */
  static scale(m: ReadonlyMesh, factor: number, pivot?: ReadonlyVec3, out = new Mesh()): Mesh {
    return out.copy(m).scale(factor, pivot);
  }

  /** Non-uniformly scales `m` by `s` around optional `pivot` into `out`. */
  static scaleBy(m: ReadonlyMesh, s: ReadonlyVec3, pivot?: ReadonlyVec3, out = new Mesh()): Mesh {
    return out.copy(m).scaleBy(s, pivot);
  }

  /** Transforms `m` by `Transform3D` `t` into `out`. */
  static transformByTransform3D(m: ReadonlyMesh, t: ReadonlyTransform3D, out = new Mesh()): Mesh {
    return out.copy(m).transformByTransform3D(t);
  }

  /** Transforms `m` by affine `Mat4` `mat` into `out`. */
  static transformByMat4(m: ReadonlyMesh, mat: ReadonlyMat4, out = new Mesh()): Mesh {
    return out.copy(m).transformByMat4(mat);
  }

  /** Writes the `triangleIndex`-th triangle of `m` into `out`. */
  static getTriangle(m: ReadonlyMesh, triangleIndex: number, out = new Triangle3D()): Triangle3D {
    const base = triangleIndex * 3;
    const a = m.vertices[m.indices[base]];
    const b = m.vertices[m.indices[base + 1]];
    const c = m.vertices[m.indices[base + 2]];
    return out.set(a, b, c);
  }

  /** Returns all triangles of `m` as a new `Triangle3D[]` array. */
  static getTriangles(m: ReadonlyMesh): Triangle3D[] {
    const triCount = Math.floor(m.indices.length / 3);
    const result: Triangle3D[] = [];
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      result[i] = new Triangle3D(
        m.vertices[m.indices[base]],
        m.vertices[m.indices[base + 1]],
        m.vertices[m.indices[base + 2]],
      );
    }
    return result;
  }

  /** Writes the axis-aligned bounding box of `m` into `out`. */
  static getBounds(m: ReadonlyMesh, out = new Box3D()): Box3D {
    return out.fromPoints(m.vertices);
  }

  /** Returns the signed volume of `m`. */
  static signedVolume(m: ReadonlyMesh): number {
    const triCount = Math.floor(m.indices.length / 3);
    let vol6 = 0;
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const a = m.vertices[m.indices[base]];
      const b = m.vertices[m.indices[base + 1]];
      const c = m.vertices[m.indices[base + 2]];
      vol6 +=
        a.x * (b.y * c.z - b.z * c.y) +
        a.y * (b.z * c.x - b.x * c.z) +
        a.z * (b.x * c.y - b.y * c.x);
    }
    return vol6 / 6;
  }

  /** Returns the unsigned volume of `m`. */
  static volume(m: ReadonlyMesh): number {
    return Math.abs(Mesh.signedVolume(m));
  }

  /** Returns the total surface area of all triangles in `m`. */
  static surfaceArea(m: ReadonlyMesh): number {
    const triCount = Math.floor(m.indices.length / 3);
    let area2 = 0;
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
      area2 += Math.hypot(nx, ny, nz);
    }
    return area2 * 0.5;
  }

  /** Writes the centroid of `m` into `out`. */
  static getCentroid(m: ReadonlyMesh, out = new Vec3()): Vec3 {
    const vCount = m.vertices.length;
    if (vCount === 0) {
      return out.set(0, 0, 0);
    }

    const triCount = Math.floor(m.indices.length / 3);
    if (triCount > 0) {
      let vol6 = 0;
      let cx = 0;
      let cy = 0;
      let cz = 0;

      let area2 = 0;
      let sx = 0;
      let sy = 0;
      let sz = 0;

      for (let i = 0; i < triCount; i++) {
        const base = i * 3;
        const a = m.vertices[m.indices[base]];
        const b = m.vertices[m.indices[base + 1]];
        const c = m.vertices[m.indices[base + 2]];

        const det =
          a.x * (b.y * c.z - b.z * c.y) +
          a.y * (b.z * c.x - b.x * c.z) +
          a.z * (b.x * c.y - b.y * c.x);
        vol6 += det;
        cx += det * (a.x + b.x + c.x);
        cy += det * (a.y + b.y + c.y);
        cz += det * (a.z + b.z + c.z);

        const abx = b.x - a.x;
        const aby = b.y - a.y;
        const abz = b.z - a.z;
        const acx = c.x - a.x;
        const acy = c.y - a.y;
        const acz = c.z - a.z;
        const tArea2 = Math.hypot(
          aby * acz - abz * acy,
          abz * acx - abx * acz,
          abx * acy - aby * acx,
        );
        area2 += tArea2;
        sx += tArea2 * (a.x + b.x + c.x);
        sy += tArea2 * (a.y + b.y + c.y);
        sz += tArea2 * (a.z + b.z + c.z);
      }

      if (Math.abs(vol6) > GEOM_EPS) {
        const inv = 1 / (4 * vol6);
        return out.set(cx * inv, cy * inv, cz * inv);
      }
      if (area2 > GEOM_EPS) {
        const inv = 1 / (3 * area2);
        return out.set(sx * inv, sy * inv, sz * inv);
      }
    }

    let vx = 0;
    let vy = 0;
    let vz = 0;
    for (let i = 0; i < vCount; i++) {
      vx += m.vertices[i].x;
      vy += m.vertices[i].y;
      vz += m.vertices[i].z;
    }
    const inv = 1 / vCount;
    return out.set(vx * inv, vy * inv, vz * inv);
  }

  /** Writes the unit outward-CCW face normal of triangle `triangleIndex` into `out`. */
  static getFaceNormal(m: ReadonlyMesh, triangleIndex: number, out = new Vec3()): Vec3 {
    const base = triangleIndex * 3;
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
      return out.set(0, 0, 0);
    }
    const inv = 1 / len;
    return out.set(nx * inv, ny * inv, nz * inv);
  }

  /** Returns an array of unit face normals, one per triangle. */
  static getFaceNormals(m: ReadonlyMesh): Vec3[] {
    const triCount = Math.floor(m.indices.length / 3);
    const result: Vec3[] = [];
    for (let i = 0; i < triCount; i++) {
      result[i] = Mesh.getFaceNormal(m, i, new Vec3());
    }
    return result;
  }

  /** Returns an array of area-weighted smooth unit vertex normals, one per vertex. */
  static getVertexNormals(m: ReadonlyMesh): Vec3[] {
    const vCount = m.vertices.length;
    const normals: Vec3[] = [];
    for (let i = 0; i < vCount; i++) {
      normals[i] = new Vec3(0, 0, 0);
    }
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const i0 = m.indices[base];
      const i1 = m.indices[base + 1];
      const i2 = m.indices[base + 2];
      const a = m.vertices[i0];
      const b = m.vertices[i1];
      const c = m.vertices[i2];
      const abx = b.x - a.x;
      const aby = b.y - a.y;
      const abz = b.z - a.z;
      const acx = c.x - a.x;
      const acy = c.y - a.y;
      const acz = c.z - a.z;
      // Unnormalized cross product has magnitude 2 * triangle area
      const nx = aby * acz - abz * acy;
      const ny = abz * acx - abx * acz;
      const nz = abx * acy - aby * acx;
      normals[i0].x += nx;
      normals[i0].y += ny;
      normals[i0].z += nz;
      normals[i1].x += nx;
      normals[i1].y += ny;
      normals[i1].z += nz;
      normals[i2].x += nx;
      normals[i2].y += ny;
      normals[i2].z += nz;
    }
    for (let i = 0; i < vCount; i++) {
      const n = normals[i];
      const len = Math.hypot(n.x, n.y, n.z);
      if (len > GEOM_EPS) {
        const inv = 1 / len;
        n.x *= inv;
        n.y *= inv;
        n.z *= inv;
      }
    }
    return normals;
  }

  /** Returns `true` if `m` is a closed, watertight oriented 2-manifold surface. */
  static isClosed(m: ReadonlyMesh): boolean {
    const triCount = Math.floor(m.indices.length / 3);
    if (triCount < 4) {
      return false;
    }
    const directedCounts = new Map<string, number>();
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const a = m.indices[base];
      const b = m.indices[base + 1];
      const c = m.indices[base + 2];
      if (a === b || b === c || c === a) {
        return false;
      }
      const edges: [number, number][] = [
        [a, b],
        [b, c],
        [c, a],
      ];
      for (let e = 0; e < 3; e++) {
        const key = `${edges[e][0]},${edges[e][1]}`;
        const prev = directedCounts.get(key) ?? 0;
        if (prev >= 1) {
          return false;
        }
        directedCounts.set(key, 1);
      }
    }
    for (const key of directedCounts.keys()) {
      const comma = key.indexOf(",");
      const u = key.slice(0, comma);
      const v = key.slice(comma + 1);
      if (!directedCounts.has(`${v},${u}`)) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if `m` is an oriented 2-manifold (open or closed). */
  static isManifold(m: ReadonlyMesh): boolean {
    const triCount = Math.floor(m.indices.length / 3);
    if (triCount === 0) {
      return false;
    }
    const directedCounts = new Set<string>();
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const a = m.indices[base];
      const b = m.indices[base + 1];
      const c = m.indices[base + 2];
      if (a === b || b === c || c === a) {
        return false;
      }
      const k0 = `${a},${b}`;
      const k1 = `${b},${c}`;
      const k2 = `${c},${a}`;
      if (directedCounts.has(k0) || directedCounts.has(k1) || directedCounts.has(k2)) {
        return false;
      }
      directedCounts.add(k0);
      directedCounts.add(k1);
      directedCounts.add(k2);
    }
    return true;
  }

  /** Returns `true` if `m` is a closed, outward-CCW convex polyhedron within `epsilon`. */
  static isConvex(m: ReadonlyMesh, epsilon = Mesh.EPSILON): boolean {
    if (!Mesh.isClosed(m)) {
      return false;
    }
    if (Mesh.signedVolume(m) <= epsilon) {
      return false;
    }
    const triCount = Math.floor(m.indices.length / 3);
    const vCount = m.vertices.length;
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
      const d = ux * a.x + uy * a.y + uz * a.z;
      for (let j = 0; j < vCount; j++) {
        const v = m.vertices[j];
        if (ux * v.x + uy * v.y + uz * v.z - d > epsilon) {
          return false;
        }
      }
    }
    return true;
  }

  /** Computes the generalized winding number of `p` with respect to `m` (Van Oosterom & Strackee). */
  static windingNumber(m: ReadonlyMesh, p: ReadonlyVec3): number {
    const triCount = Math.floor(m.indices.length / 3);
    if (triCount === 0) {
      return 0;
    }
    const px = p.x;
    const py = p.y;
    const pz = p.z;
    let totalSolidAngle = 0;

    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const v0 = m.vertices[m.indices[base]];
      const v1 = m.vertices[m.indices[base + 1]];
      const v2 = m.vertices[m.indices[base + 2]];

      const ax = v0.x - px;
      const ay = v0.y - py;
      const az = v0.z - pz;
      const bx = v1.x - px;
      const by = v1.y - py;
      const bz = v1.z - pz;
      const cx = v2.x - px;
      const cy = v2.y - py;
      const cz = v2.z - pz;

      const la = Math.hypot(ax, ay, az);
      const lb = Math.hypot(bx, by, bz);
      const lc = Math.hypot(cx, cy, cz);
      if (la <= GEOM_EPS || lb <= GEOM_EPS || lc <= GEOM_EPS) {
        continue;
      }

      const det = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
      const ab = ax * bx + ay * by + az * bz;
      const bc = bx * cx + by * cy + bz * cz;
      const ca = cx * ax + cy * ay + cz * az;
      const denom = la * lb * lc + ab * lc + bc * la + ca * lb;

      totalSolidAngle += 2 * Math.atan2(det, denom);
    }

    return totalSolidAngle * INV_FOUR_PI;
  }

  /** Returns `true` if `p` is inside or on the surface of `m`. */
  static containsPoint(m: ReadonlyMesh, p: ReadonlyVec3): boolean {
    const triCount = Math.floor(m.indices.length / 3);
    if (triCount === 0) {
      return false;
    }
    // Check direct surface proximity first
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const dSq = closestPointOnTriangle3D(
        p.x,
        p.y,
        p.z,
        m.vertices[m.indices[base]],
        m.vertices[m.indices[base + 1]],
        m.vertices[m.indices[base + 2]],
        tmpClosest,
      );
      if (dSq <= GEOM_EPS) {
        return true;
      }
    }
    return Mesh.windingNumber(m, p) >= 0.5;
  }

  /** Writes the closest point on the triangle surface of `m` to `p` into `out`. */
  static closestPointOnSurface(m: ReadonlyMesh, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const triCount = Math.floor(m.indices.length / 3);
    if (triCount === 0) {
      if (m.vertices.length === 0) {
        return out.set(0, 0, 0);
      }
      let bestDistSq = Infinity;
      let bestX = m.vertices[0].x;
      let bestY = m.vertices[0].y;
      let bestZ = m.vertices[0].z;
      for (let i = 0; i < m.vertices.length; i++) {
        const v = m.vertices[i];
        const dx = p.x - v.x;
        const dy = p.y - v.y;
        const dz = p.z - v.z;
        const dSq = dx * dx + dy * dy + dz * dz;
        if (dSq < bestDistSq) {
          bestDistSq = dSq;
          bestX = v.x;
          bestY = v.y;
          bestZ = v.z;
        }
      }
      return out.set(bestX, bestY, bestZ);
    }

    let bestDistSq = Infinity;
    let bestX = 0;
    let bestY = 0;
    let bestZ = 0;
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const dSq = closestPointOnTriangle3D(
        p.x,
        p.y,
        p.z,
        m.vertices[m.indices[base]],
        m.vertices[m.indices[base + 1]],
        m.vertices[m.indices[base + 2]],
        tmpClosest,
      );
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestX = tmpClosest.x;
        bestY = tmpClosest.y;
        bestZ = tmpClosest.z;
      }
    }
    return out.set(bestX, bestY, bestZ);
  }

  /** Clamps `p` to `m` into `out` (`p` unchanged if inside, otherwise closest surface point). */
  static clampPoint(m: ReadonlyMesh, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (Mesh.isEmpty(m)) {
      return out.set(0, 0, 0);
    }
    if (Mesh.containsPoint(m, p)) {
      return out.set(p.x, p.y, p.z);
    }
    return Mesh.closestPointOnSurface(m, p, out);
  }

  /** Returns the signed distance from `p` to the surface of `m` (negative inside, positive outside). */
  static signedDistanceToPoint(m: ReadonlyMesh, p: ReadonlyVec3): number {
    if (Mesh.isEmpty(m)) {
      return Infinity;
    }
    Mesh.closestPointOnSurface(m, p, tmpClosest);
    const dist = Math.hypot(p.x - tmpClosest.x, p.y - tmpClosest.y, p.z - tmpClosest.z);
    if (dist <= GEOM_EPS) {
      return 0;
    }
    return Mesh.windingNumber(m, p) >= 0.5 ? -dist : dist;
  }

  /** Returns the unsigned distance from `p` to `m` (`0` if inside or on surface). */
  static distanceToPoint(m: ReadonlyMesh, p: ReadonlyVec3): number {
    return Math.max(0, Mesh.signedDistanceToPoint(m, p));
  }

  /** Returns `true` if `m` has no vertices or fewer than 3 indices. */
  static isEmpty(m: ReadonlyMesh): boolean {
    return m.vertices.length === 0 || m.indices.length < 3;
  }

  /** Returns `true` if `a` and `b` have identical vertices and indices. */
  static equals(a: ReadonlyMesh, b: ReadonlyMesh): boolean {
    if (a.vertices.length !== b.vertices.length || a.indices.length !== b.indices.length) {
      return false;
    }
    for (let i = 0; i < a.indices.length; i++) {
      if (a.indices[i] !== b.indices[i]) {
        return false;
      }
    }
    for (let i = 0; i < a.vertices.length; i++) {
      const va = a.vertices[i];
      const vb = b.vertices[i];
      if (va.x !== vb.x || va.y !== vb.y || va.z !== vb.z) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if `a` and `b` have identical indices and vertices within `epsilon`. */
  static approxEquals(a: ReadonlyMesh, b: ReadonlyMesh, epsilon = Mesh.EPSILON): boolean {
    if (a.vertices.length !== b.vertices.length || a.indices.length !== b.indices.length) {
      return false;
    }
    for (let i = 0; i < a.indices.length; i++) {
      if (a.indices[i] !== b.indices[i]) {
        return false;
      }
    }
    for (let i = 0; i < a.vertices.length; i++) {
      const va = a.vertices[i];
      const vb = b.vertices[i];
      if (
        Math.abs(va.x - vb.x) > epsilon ||
        Math.abs(va.y - vb.y) > epsilon ||
        Math.abs(va.z - vb.z) > epsilon
      ) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertex coordinates and indices of `m` are finite. */
  static isFinite(m: ReadonlyMesh): boolean {
    for (let i = 0; i < m.vertices.length; i++) {
      const v = m.vertices[i];
      if (!Number.isFinite(v.x) || !Number.isFinite(v.y) || !Number.isFinite(v.z)) {
        return false;
      }
    }
    for (let i = 0; i < m.indices.length; i++) {
      if (!Number.isFinite(m.indices[i])) {
        return false;
      }
    }
    return true;
  }
}
