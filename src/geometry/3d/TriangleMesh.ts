import { closestPointOnTriangle3DCoords } from "../../core/_internal.js";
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
import type { ReadonlyOBB3D } from "./OBB3D.js";
import type { ReadonlySphere } from "./Sphere.js";
import type { ReadonlyTriangle3D } from "./Triangle3D.js";
import { Triangle3D } from "./Triangle3D.js";
import { EPSILON } from "../../core/scalar.js";
import type { BVHBuildOptions } from "../../spatial/types.js";
import { BVH3D } from "../../spatial/BVH3D.js";
import { BVHClosestHit } from "../../spatial/types.js";

const scratchClosestTmp = /* @__PURE__ */ new Vec3();
const scratchSignedDistClosest = /* @__PURE__ */ new Vec3();
const scratchBvhClosest = /* @__PURE__ */ new BVHClosestHit();

/**
 * A mutable indexed 3D triangle mesh-like object backed by tightly packed TypedArrays:
 * flat vertex `positions` (`[x0, y0, z0, ...]`) and triangle `indices`.
 */
export interface TriangleMeshLike {
  positions: Float32Array;
  indices: Uint32Array;
}

/**
 * A read-only indexed 3D triangle mesh-like object backed by tightly packed TypedArrays:
 * flat vertex `positions` (`[x0, y0, z0, ...]`) and triangle `indices`.
 */
export interface ReadonlyTriangleMesh {
  readonly positions: Float32Array;
  readonly indices: Uint32Array;
  /** Optional prebuilt static BVH for accelerating spatial, closest-point, and raycast queries. */
  readonly bvh?: BVH3D | null;
}

const GEOM_EPS = 1e-12;
const SURFACE_EPS = 1e-6;
const SURFACE_EPS_SQ = SURFACE_EPS * SURFACE_EPS;
const INV_FOUR_PI = 1 / (4 * Math.PI);

/**
 * Checks that every referenced vertex has a single connected 1-ring fan/cycle
 * (rejects non-manifold pinch/bowtie vertices where multiple surfaces touch at one vertex).
 * Assumes directed edge uniqueness has already been verified.
 */
function hasManifoldVertexRings(indices: Uint32Array, triCount: number, vCount: number): boolean {
  // For each vertex v, store directed link edges (nextNeighbor -> prevNeighbor) around v's fan.
  // Because every directed mesh edge (u -> v) appears at most once, each node in v's link graph
  // has out-degree <= 1 and in-degree <= 1, so it is a union of disjoint paths and cycles.
  // v is a manifold vertex iff its link graph has exactly 1 connected component.
  const linkOut = new Map<number, Map<number, number>>();
  const linkIn = new Map<number, Set<number>>();

  const addLink = (v: number, from: number, to: number): boolean => {
    let outMap = linkOut.get(v);
    if (!outMap) {
      outMap = new Map<number, number>();
      linkOut.set(v, outMap);
    }
    if (outMap.has(from)) {
      return false;
    }
    outMap.set(from, to);

    let inSet = linkIn.get(v);
    if (!inSet) {
      inSet = new Set<number>();
      linkIn.set(v, inSet);
    }
    if (inSet.has(to)) {
      return false;
    }
    inSet.add(to);
    return true;
  };

  for (let i = 0; i < triCount; i++) {
    const base = i * 3;
    const a = indices[base];
    const b = indices[base + 1];
    const c = indices[base + 2];
    if (a >= vCount || b >= vCount || c >= vCount) {
      return false;
    }
    if (!addLink(a, b, c) || !addLink(b, c, a) || !addLink(c, a, b)) {
      return false;
    }
  }

  for (const [v, outMap] of linkOut) {
    const inSet = linkIn.get(v)!;
    const totalEdges = outMap.size;
    // Find a boundary start node (in-degree 0) if any exists; otherwise pick any node in a cycle.
    let start = -1;
    let boundaryStarts = 0;
    for (const node of outMap.keys()) {
      if (!inSet.has(node)) {
        start = node;
        boundaryStarts++;
        if (boundaryStarts > 1) {
          return false;
        }
      }
    }
    if (start < 0) {
      start = outMap.keys().next().value!;
    }
    let visitedEdges = 0;
    let curr: number | undefined = start;
    while (curr !== undefined && visitedEdges < totalEdges) {
      const next = outMap.get(curr);
      if (next === undefined) {
        break;
      }
      visitedEdges++;
      curr = next;
      if (curr === start) {
        break;
      }
    }
    if (visitedEdges !== totalEdges) {
      return false;
    }
  }

  return true;
}

/**
 * General 3D indexed triangle mesh backed by tightly sized TypedArrays:
 * `positions: Float32Array` (`[x0, y0, z0, ...]`) and `indices: Uint32Array`
 * (right-handed, Y-up; outward front-face winding is counter-clockwise: `(b - a) × (c - a)`).
 *
 * Ready for zero-copy GPU upload (`gl.bufferData` / `device.queue.writeBuffer`).
 * Supports arbitrary 3D surfaces including concave, open, and multi-component meshes.
 * For guaranteed convex volumes with fast half-space and GJK/support queries, see `ConvexMesh`.
 */
export class TriangleMesh implements TriangleMeshLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;

  /** Frozen empty mesh (`positions = Float32Array(0)`, `indices = Uint32Array(0)`). */
  static readonly EMPTY: ReadonlyTriangleMesh = /* @__PURE__ */ Object.freeze(
    /* @__PURE__ */ new TriangleMesh(),
  );

  //////// Properties

  /** Tightly packed vertex positions `[x0, y0, z0, x1, y1, z1, ...]`. */
  positions: Float32Array;

  /** Tightly packed triangle vertex indices `[i0, i1, i2, ...]`. */
  indices: Uint32Array;

  private bvhCache: BVH3D | null = null;

  //////// Constructor

  /**
   * Creates a new 3D indexed triangle mesh by copying flat `positions` (`[x0, y0, z0, ...]`)
   * and optional `indices` into tightly sized `Float32Array` / `Uint32Array` buffers.
   * If `positions` is provided without `indices`, sequential triangle indices `[0, 1, 2, ...]` are generated.
   * Defaults to an empty mesh.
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
    if (indices) {
      this.indices = Uint32Array.from(indices);
    } else {
      const iLen = Math.floor(vCount / 3) * 3;
      const idx = new Uint32Array(iLen);
      for (let i = 0; i < iLen; i++) {
        idx[i] = i;
      }
      this.indices = idx;
    }
  }

  //////// Public methods

  /**
   * Replaces all vertex positions and indices by copying from `positions` (`[x0, y0, z0, ...]`)
   * and optional `indices`. If `indices` is omitted, sequential triangle indices are generated.
   */
  set(positions: ArrayLike<number>, indices?: ArrayLike<number>): this {
    const vCount = Math.floor(positions.length / 3);
    const pLen = vCount * 3;
    if (this.positions.length !== pLen) {
      this.positions = new Float32Array(pLen);
    }
    for (let i = 0; i < pLen; i++) {
      this.positions[i] = positions[i];
    }

    if (indices) {
      const iLen = indices.length;
      if (this.indices.length !== iLen) {
        this.indices = new Uint32Array(iLen);
      }
      for (let i = 0; i < iLen; i++) {
        this.indices[i] = indices[i];
      }
    } else {
      const iLen = Math.floor(vCount / 3) * 3;
      if (this.indices.length !== iLen) {
        this.indices = new Uint32Array(iLen);
      }
      for (let i = 0; i < iLen; i++) {
        this.indices[i] = i;
      }
    }
    this.bvhCache = null;
    return this;
  }

  /**
   * Populates this mesh from an array of `Vec3`-like vertices and optional `indices`.
   * If `indices` is omitted, sequential triangle indices `[0, 1, 2, ...]` are generated.
   */
  fromVertices(vertices: ArrayLike<ReadonlyVec3>, indices?: ArrayLike<number>): this {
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

    if (indices) {
      const iLen = indices.length;
      if (this.indices.length !== iLen) {
        this.indices = new Uint32Array(iLen);
      }
      for (let i = 0; i < iLen; i++) {
        this.indices[i] = indices[i];
      }
    } else {
      const iLen = Math.floor(vCount / 3) * 3;
      if (this.indices.length !== iLen) {
        this.indices = new Uint32Array(iLen);
      }
      for (let i = 0; i < iLen; i++) {
        this.indices[i] = i;
      }
    }
    this.bvhCache = null;
    return this;
  }

  /**
   * Bulk-appends flat `positions` (`[x0, y0, z0, ...]`) and optional `indices` to this mesh,
   * automatically offsetting the appended indices by the existing vertex count.
   */
  append(positions: ArrayLike<number>, indices?: ArrayLike<number>): this {
    const addVCount = Math.floor(positions.length / 3);
    const addPLen = addVCount * 3;
    const oldVCount = Math.floor(this.positions.length / 3);
    const oldPLen = oldVCount * 3;
    const oldILen = this.indices.length;

    const addILen = indices ? indices.length : Math.floor(addVCount / 3) * 3;
    if (addPLen === 0 && addILen === 0) {
      return this;
    }

    const nextPos = new Float32Array(oldPLen + addPLen);
    nextPos.set(this.positions, 0);
    for (let i = 0; i < addPLen; i++) {
      nextPos[oldPLen + i] = positions[i];
    }

    const nextIdx = new Uint32Array(oldILen + addILen);
    nextIdx.set(this.indices, 0);
    if (indices) {
      for (let i = 0; i < addILen; i++) {
        nextIdx[oldILen + i] = indices[i] + oldVCount;
      }
    } else {
      for (let i = 0; i < addILen; i++) {
        nextIdx[oldILen + i] = oldVCount + i;
      }
    }

    this.positions = nextPos;
    this.indices = nextIdx;
    this.bvhCache = null;
    return this;
  }

  /** Bulk-appends another `TriangleMesh`'s geometry into this mesh, offsetting its indices. */
  appendTriangleMesh(mesh: ReadonlyTriangleMesh): this {
    return this.append(mesh.positions, mesh.indices);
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
      this.bvhCache = null;
    }
    return this;
  }

  /** Removes all vertices and indices (makes the mesh empty). */
  clear(): this {
    this.positions = new Float32Array(0);
    this.indices = new Uint32Array(0);
    this.bvhCache = null;
    return this;
  }

  /** Alias for `clear()`. Makes the mesh empty. */
  makeEmpty(): this {
    return this.clear();
  }

  /** Deep-copies `m` into this mesh. */
  copy(m: ReadonlyTriangleMesh): this {
    return this.set(m.positions, m.indices);
  }

  /** Returns a new deep-copied `TriangleMesh`. */
  clone(): TriangleMesh {
    return new TriangleMesh(this.positions, this.indices);
  }

  /**
   * Populates this mesh from a flat serialized buffer `[vertexCount, indexCount, ...positions, ...indices]`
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
    this.bvhCache = null;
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

  /** Populates this mesh from a list of `Triangle3D` objects (3 vertices per triangle). */
  fromTriangles(triangles: ArrayLike<ReadonlyTriangle3D>): this {
    const count = triangles.length;
    const pLen = count * 9;
    const iLen = count * 3;
    if (this.positions.length !== pLen) {
      this.positions = new Float32Array(pLen);
    }
    if (this.indices.length !== iLen) {
      this.indices = new Uint32Array(iLen);
    }
    for (let i = 0; i < count; i++) {
      const tri = triangles[i];
      const po = i * 9;
      this.positions[po] = tri.a.x;
      this.positions[po + 1] = tri.a.y;
      this.positions[po + 2] = tri.a.z;
      this.positions[po + 3] = tri.b.x;
      this.positions[po + 4] = tri.b.y;
      this.positions[po + 5] = tri.b.z;
      this.positions[po + 6] = tri.c.x;
      this.positions[po + 7] = tri.c.y;
      this.positions[po + 8] = tri.c.z;

      const io = i * 3;
      this.indices[io] = io;
      this.indices[io + 1] = io + 1;
      this.indices[io + 2] = io + 2;
    }
    this.bvhCache = null;
    return this;
  }

  /** Sets this mesh to the 3D convex hull of `points` (computed via 3D Quickhull). */
  fromConvexHull(points: ArrayLike<ReadonlyVec3>): this {
    const raw = computeConvexHull3D(points);
    this.positions = raw.positions;
    this.indices = raw.indices;
    this.bvhCache = null;
    return this;
  }

  /** Sets this mesh to the 3D convex hull of flat `positions` `[x0, y0, z0, ...]`. */
  fromConvexHullPositions(positions: ArrayLike<number>, vertexCount?: number, offset = 0): this {
    const raw = computeConvexHull3DPositions(positions, vertexCount, offset);
    this.positions = raw.positions;
    this.indices = raw.indices;
    this.bvhCache = null;
    return this;
  }

  /** Sets this mesh to an axis-aligned `AABB3D` (8 vertices, 12 outward-CCW triangles). */
  fromAABB(box: ReadonlyAABB3D): this {
    const raw = buildBoxMesh(box);
    this.positions = raw.positions;
    this.indices = raw.indices;
    this.bvhCache = null;
    return this;
  }

  /** Sets this mesh to an oriented bounding box `OBB3D` (8 vertices, 12 outward-CCW triangles). */
  fromOBB(obb: ReadonlyOBB3D): this {
    const raw = buildOBBMesh(obb);
    this.positions = raw.positions;
    this.indices = raw.indices;
    this.bvhCache = null;
    return this;
  }

  /**
   * Sets this mesh to a `Frustum` (8 vertices, 12 outward-CCW triangles).
   * For infinite-far frustums, pass a finite `maxFarDistance`.
   */
  fromFrustum(frustum: ReadonlyFrustum, maxFarDistance?: number): this {
    const raw = buildFrustumMesh(frustum, maxFarDistance);
    this.positions = raw.positions;
    this.indices = raw.indices;
    this.bvhCache = null;
    return this;
  }

  /** Sets this mesh to a tessellated `Sphere` (closed, outward-CCW). */
  fromSphere(sphere: ReadonlySphere, widthSegments = 16, heightSegments = 12): this {
    const raw = buildSphereMesh(sphere, widthSegments, heightSegments);
    this.positions = raw.positions;
    this.indices = raw.indices;
    this.bvhCache = null;
    return this;
  }

  /** Sets this mesh to a tessellated `Cylinder` (closed, outward-CCW). */
  fromCylinder(cylinder: ReadonlyCylinder, radialSegments = 16): this {
    const raw = buildCylinderMesh(cylinder, radialSegments);
    this.positions = raw.positions;
    this.indices = raw.indices;
    this.bvhCache = null;
    return this;
  }

  /** Sets this mesh to a tessellated `Cone` (closed, outward-CCW). */
  fromCone(cone: ReadonlyCone, radialSegments = 16): this {
    const raw = buildConeMesh(cone, radialSegments);
    this.positions = raw.positions;
    this.indices = raw.indices;
    this.bvhCache = null;
    return this;
  }

  //////// Geometric properties & topology

  /** Returns the number of vertices (`Math.floor(positions.length / 3)`). */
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

  /**
   * Returns the signed volume of this mesh (positive for closed outward-CCW meshes,
   * negative for inward-CW meshes).
   */
  signedVolume(): number {
    return TriangleMesh.signedVolume(this);
  }

  /** Returns the unsigned volume (`Math.abs(this.signedVolume())`). */
  volume(): number {
    return Math.abs(TriangleMesh.signedVolume(this));
  }

  /** Returns the total surface area of all triangles. */
  surfaceArea(): number {
    return TriangleMesh.surfaceArea(this);
  }

  /**
   * Writes the centroid into `out`.
   * Uses the volume-weighted centroid when the mesh has non-zero signed volume,
   * falling back to the area-weighted surface centroid, then vertex mean.
   */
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
   * Returns `true` if this mesh is a closed, watertight oriented 2-manifold surface
   * (at least 4 triangles, every directed edge `(u -> v)` has an exact twin `(v -> u)`,
   * and every vertex has a single connected 1-ring fan).
   */
  isClosed(): boolean {
    return TriangleMesh.isClosed(this);
  }

  /**
   * Returns `true` if this mesh is an oriented 2-manifold
   * (no directed edge is used more than once, and every vertex has a single connected 1-ring fan).
   */
  isManifold(): boolean {
    return TriangleMesh.isManifold(this);
  }

  /**
   * Returns `true` if this mesh is a closed, outward-CCW convex polyhedron within `epsilon`.
   */
  isConvex(epsilon = TriangleMesh.EPSILON): boolean {
    return TriangleMesh.isConvex(this, epsilon);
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
  mergeVertices(tolerance = TriangleMesh.EPSILON): this {
    const vCount = Math.floor(this.positions.length / 3);
    if (vCount === 0) {
      return this;
    }

    const pos = this.positions;
    const tol = Math.max(0, tolerance);
    const tolSq = tol * tol;
    const newCoords: number[] = [];
    const remap = new Uint32Array(vCount);
    let newVCount = 0;

    if (tol === 0) {
      const map = new Map<string, number>();
      for (let i = 0; i < vCount; i++) {
        const o = i * 3;
        const vx = pos[o];
        const vy = pos[o + 1];
        const vz = pos[o + 2];
        const key = `${vx},${vy},${vz}`;
        const existing = map.get(key);
        if (existing !== undefined) {
          remap[i] = existing;
        } else {
          const idx = newVCount++;
          map.set(key, idx);
          newCoords.push(vx, vy, vz);
          remap[i] = idx;
        }
      }
    } else {
      // Spatial hash grid with cell size = tol (check 27 neighboring cells)
      const invCell = 1 / tol;
      const grid = new Map<string, number[]>();
      for (let i = 0; i < vCount; i++) {
        const o = i * 3;
        const vx = pos[o];
        const vy = pos[o + 1];
        const vz = pos[o + 2];
        const gx = Math.floor(vx * invCell);
        const gy = Math.floor(vy * invCell);
        const gz = Math.floor(vz * invCell);
        let found = -1;
        for (let dx = -1; dx <= 1 && found < 0; dx++) {
          for (let dy = -1; dy <= 1 && found < 0; dy++) {
            for (let dz = -1; dz <= 1 && found < 0; dz++) {
              const bucket = grid.get(`${gx + dx},${gy + dy},${gz + dz}`);
              if (!bucket) continue;
              for (let k = 0; k < bucket.length; k++) {
                const co = bucket[k] * 3;
                const ex = vx - newCoords[co];
                const ey = vy - newCoords[co + 1];
                const ez = vz - newCoords[co + 2];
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
          const idx = newVCount++;
          newCoords.push(vx, vy, vz);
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

    const newIndicesArr: number[] = [];
    const triCount = Math.floor(this.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const i0 = this.indices[base];
      const i1 = this.indices[base + 1];
      const i2 = this.indices[base + 2];
      if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
        continue;
      }
      const a = remap[i0];
      const b = remap[i1];
      const c = remap[i2];
      if (a !== b && b !== c && c !== a) {
        newIndicesArr.push(a, b, c);
      }
    }

    this.positions = new Float32Array(newCoords);
    this.indices = new Uint32Array(newIndicesArr);
    this.bvhCache = null;
    return this;
  }

  //////// Optional BVH acceleration

  /** Cached static `BVH3D` acceleration structure, or `null` if not yet built / invalidated. */
  get bvh(): BVH3D | null {
    return this.bvhCache;
  }

  /** Returns `true` if this mesh currently has a cached `BVH3D` acceleration structure. */
  hasBVH(): boolean {
    return this.bvhCache !== null;
  }

  /**
   * Builds (or rebuilds) and caches a static `BVH3D` over this mesh's triangles to accelerate
   * raycasts, closest-point/distance queries, and 3D mesh intersection tests.
   *
   * Automatically invalidated when geometry is mutated via mesh methods. If you mutate
   * `positions` in place directly, call `refitBVH()` or `buildBVH()` to synchronize.
   */
  buildBVH(options?: BVHBuildOptions): BVH3D {
    this.bvhCache = BVH3D.fromTriangleMesh(this, options);
    return this.bvhCache;
  }

  /**
   * Refits the cached `BVH3D` bottom-up to the current vertex positions if topology is unchanged,
   * or builds a new `BVH3D` if none exists or the triangle count changed.
   */
  refitBVH(options?: BVHBuildOptions): BVH3D {
    if (this.bvhCache === null || this.bvhCache.primitiveCount !== this.triangleCount()) {
      return this.buildBVH(options);
    }
    this.bvhCache.refitFromTriangleMesh(this);
    return this.bvhCache;
  }

  /** Releases the cached `BVH3D` acceleration structure. */
  clearBVH(): this {
    this.bvhCache = null;
    return this;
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
    this.bvhCache = null;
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
    this.bvhCache = null;
    return this;
  }

  /**
   * Scales all vertices uniformly by `factor` around `pivot` (defaults to origin `(0, 0, 0)`).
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
      this.flipWinding();
    }
    this.bvhCache = null;
    return this;
  }

  /**
   * Scales all vertices non-uniformly by `(s.x, s.y, s.z)` around `pivot` (defaults to origin `(0, 0, 0)`).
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
      this.flipWinding();
    }
    this.bvhCache = null;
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
      this.flipWinding();
    }
    this.bvhCache = null;
    return this;
  }

  /**
   * Transforms all vertices as 3D points by a 4x4 affine column-major matrix `m`.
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
      this.flipWinding();
    }
    this.bvhCache = null;
    return this;
  }

  //////// Spatial queries

  /**
   * Computes the generalized winding number of point `p` with respect to this mesh.
   * For a closed outward-CCW mesh, returns `≈ 1` inside and `≈ 0` outside.
   */
  windingNumber(p: ReadonlyVec3): number {
    return TriangleMesh.windingNumber(this, p);
  }

  /**
   * Returns `true` if `p` is inside or on the surface of this mesh
   * (uses generalized winding number `>= 0.5` plus surface proximity).
   */
  containsPoint(p: ReadonlyVec3): boolean {
    return TriangleMesh.containsPoint(this, p);
  }

  /** Writes the closest point on the triangle surface of this mesh to `p` into `out`. */
  closestPointOnSurface(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return TriangleMesh.closestPointOnSurface(this, p, out);
  }

  /**
   * Clamps `p` to this mesh into `out`.
   * Returns `p` unchanged if inside the mesh; otherwise returns the closest surface point.
   */
  clampPoint(p: ReadonlyVec3, out = new Vec3()): Vec3 {
    return TriangleMesh.clampPoint(this, p, out);
  }

  /** Returns the unsigned Euclidean distance from `p` to this mesh (`0` if inside or on surface). */
  distanceToPoint(p: ReadonlyVec3): number {
    return TriangleMesh.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this shape to `p`. */
  distanceToPointSq(p: ReadonlyVec3): number {
    return TriangleMesh.distanceToPointSq(this, p);
  }

  /**
   * Returns the signed Euclidean distance from `p` to the surface of this mesh
   * (negative inside, `0` on surface, positive outside).
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return TriangleMesh.signedDistanceToPoint(this, p);
  }

  //////// Validation & comparison

  /** Returns `true` if the mesh has no vertices or fewer than 3 indices. */
  isEmpty(): boolean {
    return TriangleMesh.isEmpty(this);
  }

  /** Returns `true` if `m` has identical vertices and indices. */
  equals(m: ReadonlyTriangleMesh): boolean {
    return TriangleMesh.equals(this, m);
  }

  /** Returns `true` if `m` has identical indices and vertices within `epsilon`. */
  approxEquals(m: ReadonlyTriangleMesh, epsilon = TriangleMesh.EPSILON): boolean {
    return TriangleMesh.approxEquals(this, m, epsilon);
  }

  /** Returns `true` if all vertex coordinates are finite numbers and all indices are in bounds. */
  isFinite(): boolean {
    return TriangleMesh.isFinite(this);
  }

  toString(): string {
    return `TriangleMesh(vertices: ${this.vertexCount()}, triangles: ${this.triangleCount()})`;
  }

  //////// Static methods

  /** Creates a new `TriangleMesh` copied from `m` into `out`. */
  static from(m: ReadonlyTriangleMesh, out = new TriangleMesh()): TriangleMesh {
    return out.copy(m);
  }

  /** Populates `out` from an array of `Vec3`-like vertices and optional `indices`. */
  static fromVertices(
    vertices: ArrayLike<ReadonlyVec3>,
    indices?: ArrayLike<number>,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.fromVertices(vertices, indices);
  }

  /** Populates `out` from a serialized buffer `[vertexCount, indexCount, ...positions, ...indices]` starting at `offset`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new TriangleMesh()): TriangleMesh {
    return out.fromArray(array, offset);
  }

  /**
   * Writes `[vertexCount, indexCount, ...positions, ...indices]` of `m` into `out` starting at
   * `offset` so `fromArray(toArray(m))` losslessly round-trips both vertex positions and triangle
   * indices.
   */
  static toArray(m: ReadonlyTriangleMesh): number[];
  static toArray<T extends MutableArrayLike<number>>(
    m: ReadonlyTriangleMesh,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    m: ReadonlyTriangleMesh,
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

  /** Populates `out` from a list of `Triangle3D` objects. */
  static fromTriangles(
    triangles: ArrayLike<ReadonlyTriangle3D>,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.fromTriangles(triangles);
  }

  /** Computes the 3D convex hull of `points` into `out`. */
  static fromConvexHull(points: ArrayLike<ReadonlyVec3>, out = new TriangleMesh()): TriangleMesh {
    return out.fromConvexHull(points);
  }

  /** Computes the 3D convex hull of flat `positions` `[x0, y0, z0, ...]` into `out`. */
  static fromConvexHullPositions(
    positions: ArrayLike<number>,
    vertexCount?: number,
    offset = 0,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.fromConvexHullPositions(positions, vertexCount, offset);
  }

  /** Builds a `TriangleMesh` from a `AABB3D` into `out`. */
  static fromAABB(box: ReadonlyAABB3D, out = new TriangleMesh()): TriangleMesh {
    return out.fromAABB(box);
  }

  /** Builds a `TriangleMesh` from an `OBB3D` into `out`. */
  static fromOBB(obb: ReadonlyOBB3D, out = new TriangleMesh()): TriangleMesh {
    return out.fromOBB(obb);
  }

  /** Builds a `TriangleMesh` from a `Frustum` into `out`. */
  static fromFrustum(
    frustum: ReadonlyFrustum,
    maxFarDistance?: number,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.fromFrustum(frustum, maxFarDistance);
  }

  /** Builds a tessellated `TriangleMesh` from a `Sphere` into `out`. */
  static fromSphere(
    sphere: ReadonlySphere,
    widthSegments = 16,
    heightSegments = 12,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.fromSphere(sphere, widthSegments, heightSegments);
  }

  /** Builds a tessellated `TriangleMesh` from a `Cylinder` into `out`. */
  static fromCylinder(
    cylinder: ReadonlyCylinder,
    radialSegments = 16,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.fromCylinder(cylinder, radialSegments);
  }

  /** Builds a tessellated `TriangleMesh` from a `Cone` into `out`. */
  static fromCone(cone: ReadonlyCone, radialSegments = 16, out = new TriangleMesh()): TriangleMesh {
    return out.fromCone(cone, radialSegments);
  }

  /** Translates `m` by `offset` into `out`. */
  static translate(
    m: ReadonlyTriangleMesh,
    offset: ReadonlyVec3,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.copy(m).translate(offset);
  }

  /** Rotates `m` by quaternion `q` around optional `pivot` into `out`. */
  static rotate(
    m: ReadonlyTriangleMesh,
    q: ReadonlyQuat,
    pivot?: ReadonlyVec3,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.copy(m).rotate(q, pivot);
  }

  /** Uniformly scales `m` by `factor` around optional `pivot` into `out`. */
  static scale(
    m: ReadonlyTriangleMesh,
    factor: number,
    pivot?: ReadonlyVec3,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.copy(m).scale(factor, pivot);
  }

  /** Non-uniformly scales `m` by `s` around optional `pivot` into `out`. */
  static scaleBy(
    m: ReadonlyTriangleMesh,
    s: ReadonlyVec3,
    pivot?: ReadonlyVec3,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.copy(m).scaleBy(s, pivot);
  }

  /** Transforms `m` by `Transform3D` `t` into `out`. */
  static transformByTransform3D(
    m: ReadonlyTriangleMesh,
    t: ReadonlyTransform3D,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.copy(m).transformByTransform3D(t);
  }

  /** Transforms `m` by affine `Mat4` `mat` into `out`. */
  static transformByMat4(
    m: ReadonlyTriangleMesh,
    mat: ReadonlyMat4,
    out = new TriangleMesh(),
  ): TriangleMesh {
    return out.copy(m).transformByMat4(mat);
  }

  /** Returns the number of vertices in `m`. */
  static vertexCount(m: ReadonlyTriangleMesh): number {
    return Math.floor(m.positions.length / 3);
  }

  /** Returns the number of triangles in `m`. */
  static triangleCount(m: ReadonlyTriangleMesh): number {
    return Math.floor(m.indices.length / 3);
  }

  /** Writes the `index`-th vertex of `m` into `out`. */
  static getVertex(m: ReadonlyTriangleMesh, index: number, out = new Vec3()): Vec3 {
    const o = index * 3;
    if (o < 0 || o + 2 >= m.positions.length) {
      return out.set(0, 0, 0);
    }
    return out.set(m.positions[o], m.positions[o + 1], m.positions[o + 2]);
  }

  /** Writes the `triangleIndex`-th triangle of `m` into `out`. */
  static getTriangle(
    m: ReadonlyTriangleMesh,
    triangleIndex: number,
    out = new Triangle3D(),
  ): Triangle3D {
    const base = triangleIndex * 3;
    const vCount = Math.floor(m.positions.length / 3);
    if (base < 0 || base + 2 >= m.indices.length) {
      return out.zero();
    }
    const i0 = m.indices[base];
    const i1 = m.indices[base + 1];
    const i2 = m.indices[base + 2];
    if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
      return out.zero();
    }
    const pos = m.positions;
    const o0 = i0 * 3;
    const o1 = i1 * 3;
    const o2 = i2 * 3;
    out.a.set(pos[o0], pos[o0 + 1], pos[o0 + 2]);
    out.b.set(pos[o1], pos[o1 + 1], pos[o1 + 2]);
    out.c.set(pos[o2], pos[o2 + 1], pos[o2 + 2]);
    return out;
  }

  /** Returns all triangles of `m` as a new `Triangle3D[]` array. */
  static getTriangles(m: ReadonlyTriangleMesh): Triangle3D[] {
    const triCount = Math.floor(m.indices.length / 3);
    const result: Triangle3D[] = [];
    for (let i = 0; i < triCount; i++) {
      result[i] = TriangleMesh.getTriangle(m, i, new Triangle3D());
    }
    return result;
  }

  /** Writes the axis-aligned bounding box of `m` into `out`. */
  static getBounds(m: ReadonlyTriangleMesh, out = new AABB3D()): AABB3D {
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    if (len === 0) {
      return out.makeEmpty();
    }
    let minX = pos[0];
    let minY = pos[1];
    let minZ = pos[2];
    let maxX = minX;
    let maxY = minY;
    let maxZ = minZ;
    for (let i = 3; i < len; i += 3) {
      const x = pos[i];
      const y = pos[i + 1];
      const z = pos[i + 2];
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

  /** Returns the signed volume of `m` (shifted by reference vertex for numerical stability). */
  static signedVolume(m: ReadonlyTriangleMesh): number {
    const vCount = Math.floor(m.positions.length / 3);
    const triCount = Math.floor(m.indices.length / 3);
    if (vCount === 0 || triCount === 0) {
      return 0;
    }
    const pos = m.positions;
    const idx = m.indices;
    const rx = pos[0];
    const ry = pos[1];
    const rz = pos[2];
    let vol6 = 0;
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
      const ax = pos[o0] - rx;
      const ay = pos[o0 + 1] - ry;
      const az = pos[o0 + 2] - rz;
      const bx = pos[o1] - rx;
      const by = pos[o1 + 1] - ry;
      const bz = pos[o1 + 2] - rz;
      const cx = pos[o2] - rx;
      const cy = pos[o2 + 1] - ry;
      const cz = pos[o2 + 2] - rz;
      vol6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
    }
    return vol6 / 6;
  }

  /** Returns the unsigned volume of `m`. */
  static volume(m: ReadonlyTriangleMesh): number {
    return Math.abs(TriangleMesh.signedVolume(m));
  }

  /** Returns the total surface area of all triangles in `m`. */
  static surfaceArea(m: ReadonlyTriangleMesh): number {
    const vCount = Math.floor(m.positions.length / 3);
    const triCount = Math.floor(m.indices.length / 3);
    const pos = m.positions;
    const idx = m.indices;
    let area2 = 0;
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
      area2 += Math.hypot(nx, ny, nz);
    }
    return area2 * 0.5;
  }

  /** Writes the centroid of `m` into `out` (origin-shifted for numerical stability). */
  static getCentroid(m: ReadonlyTriangleMesh, out = new Vec3()): Vec3 {
    const vCount = Math.floor(m.positions.length / 3);
    if (vCount === 0) {
      return out.set(0, 0, 0);
    }

    const pos = m.positions;
    const idx = m.indices;
    const rx = pos[0];
    const ry = pos[1];
    const rz = pos[2];

    const triCount = Math.floor(idx.length / 3);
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
        const i0 = idx[base];
        const i1 = idx[base + 1];
        const i2 = idx[base + 2];
        if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
          continue;
        }
        const o0 = i0 * 3;
        const o1 = i1 * 3;
        const o2 = i2 * 3;

        const ax = pos[o0] - rx;
        const ay = pos[o0 + 1] - ry;
        const az = pos[o0 + 2] - rz;
        const bx = pos[o1] - rx;
        const by = pos[o1 + 1] - ry;
        const bz = pos[o1 + 2] - rz;
        const px = pos[o2] - rx;
        const py = pos[o2 + 1] - ry;
        const pz = pos[o2 + 2] - rz;

        const det = ax * (by * pz - bz * py) + ay * (bz * px - bx * pz) + az * (bx * py - by * px);
        vol6 += det;
        cx += det * (ax + bx + px);
        cy += det * (ay + by + py);
        cz += det * (az + bz + pz);

        const abx = bx - ax;
        const aby = by - ay;
        const abz = bz - az;
        const acx = px - ax;
        const acy = py - ay;
        const acz = pz - az;
        const tArea2 = Math.hypot(
          aby * acz - abz * acy,
          abz * acx - abx * acz,
          abx * acy - aby * acx,
        );
        area2 += tArea2;
        sx += tArea2 * (ax + bx + px);
        sy += tArea2 * (ay + by + py);
        sz += tArea2 * (az + bz + pz);
      }

      if (Math.abs(vol6) > GEOM_EPS) {
        const inv = 1 / (4 * vol6);
        return out.set(rx + cx * inv, ry + cy * inv, rz + cz * inv);
      }
      if (area2 > GEOM_EPS) {
        const inv = 1 / (3 * area2);
        return out.set(rx + sx * inv, ry + sy * inv, rz + sz * inv);
      }
    }

    let vx = 0;
    let vy = 0;
    let vz = 0;
    for (let i = 0; i < vCount; i++) {
      const o = i * 3;
      vx += pos[o] - rx;
      vy += pos[o + 1] - ry;
      vz += pos[o + 2] - rz;
    }
    const inv = 1 / vCount;
    return out.set(rx + vx * inv, ry + vy * inv, rz + vz * inv);
  }

  /** Writes the unit outward-CCW face normal of triangle `triangleIndex` into `out`. */
  static getFaceNormal(m: ReadonlyTriangleMesh, triangleIndex: number, out = new Vec3()): Vec3 {
    const base = triangleIndex * 3;
    const vCount = Math.floor(m.positions.length / 3);
    if (base < 0 || base + 2 >= m.indices.length) {
      return out.set(0, 0, 0);
    }
    const i0 = m.indices[base];
    const i1 = m.indices[base + 1];
    const i2 = m.indices[base + 2];
    if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
      return out.set(0, 0, 0);
    }
    const pos = m.positions;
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
      return out.set(0, 0, 0);
    }
    const inv = 1 / len;
    return out.set(nx * inv, ny * inv, nz * inv);
  }

  /** Writes tightly packed unit face normals (`triangleCount * 3` floats) into `out`. */
  static getFaceNormals(m: ReadonlyTriangleMesh, out?: Float32Array): Float32Array {
    const triCount = Math.floor(m.indices.length / 3);
    const vCount = Math.floor(m.positions.length / 3);
    const result = out && out.length >= triCount * 3 ? out : new Float32Array(triCount * 3);
    const pos = m.positions;
    const idx = m.indices;
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const i0 = idx[base];
      const i1 = idx[base + 1];
      const i2 = idx[base + 2];
      if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
        result[base] = 0;
        result[base + 1] = 0;
        result[base + 2] = 0;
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
      if (len > GEOM_EPS) {
        const inv = 1 / len;
        result[base] = nx * inv;
        result[base + 1] = ny * inv;
        result[base + 2] = nz * inv;
      } else {
        result[base] = 0;
        result[base + 1] = 0;
        result[base + 2] = 0;
      }
    }
    return result;
  }

  /** Writes tightly packed area-weighted smooth unit vertex normals (`vertexCount * 3` floats) into `out`. */
  static getVertexNormals(m: ReadonlyTriangleMesh, out?: Float32Array): Float32Array {
    const vCount = Math.floor(m.positions.length / 3);
    const nLen = vCount * 3;
    const normals = out && out.length >= nLen ? out : new Float32Array(nLen);
    normals.fill(0, 0, nLen);

    const pos = m.positions;
    const idx = m.indices;
    const triCount = Math.floor(idx.length / 3);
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
      // Unnormalized cross product has magnitude 2 * triangle area
      const nx = aby * acz - abz * acy;
      const ny = abz * acx - abx * acz;
      const nz = abx * acy - aby * acx;
      normals[o0] += nx;
      normals[o0 + 1] += ny;
      normals[o0 + 2] += nz;
      normals[o1] += nx;
      normals[o1 + 1] += ny;
      normals[o1 + 2] += nz;
      normals[o2] += nx;
      normals[o2 + 1] += ny;
      normals[o2 + 2] += nz;
    }
    for (let i = 0; i < nLen; i += 3) {
      const len = Math.hypot(normals[i], normals[i + 1], normals[i + 2]);
      if (len > GEOM_EPS) {
        const inv = 1 / len;
        normals[i] *= inv;
        normals[i + 1] *= inv;
        normals[i + 2] *= inv;
      }
    }
    return normals;
  }

  /** Returns `true` if `m` is a closed, watertight oriented 2-manifold surface. */
  static isClosed(m: ReadonlyTriangleMesh): boolean {
    const vCount = Math.floor(m.positions.length / 3);
    const triCount = Math.floor(m.indices.length / 3);
    if (vCount < 4 || triCount < 4) {
      return false;
    }
    const idx = m.indices;
    const directedEdges = new Set<string>();
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const a = idx[base];
      const b = idx[base + 1];
      const c = idx[base + 2];
      if (a >= vCount || b >= vCount || c >= vCount || a === b || b === c || c === a) {
        return false;
      }
      const k0 = `${a},${b}`;
      const k1 = `${b},${c}`;
      const k2 = `${c},${a}`;
      if (directedEdges.has(k0) || directedEdges.has(k1) || directedEdges.has(k2)) {
        return false;
      }
      directedEdges.add(k0);
      directedEdges.add(k1);
      directedEdges.add(k2);
    }
    for (const key of directedEdges) {
      const comma = key.indexOf(",");
      const u = key.slice(0, comma);
      const v = key.slice(comma + 1);
      if (!directedEdges.has(`${v},${u}`)) {
        return false;
      }
    }
    return hasManifoldVertexRings(idx, triCount, vCount);
  }

  /** Returns `true` if `m` is an oriented 2-manifold (open or closed). */
  static isManifold(m: ReadonlyTriangleMesh): boolean {
    const vCount = Math.floor(m.positions.length / 3);
    const triCount = Math.floor(m.indices.length / 3);
    if (vCount < 3 || triCount === 0) {
      return false;
    }
    const idx = m.indices;
    const directedEdges = new Set<string>();
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const a = idx[base];
      const b = idx[base + 1];
      const c = idx[base + 2];
      if (a >= vCount || b >= vCount || c >= vCount || a === b || b === c || c === a) {
        return false;
      }
      const k0 = `${a},${b}`;
      const k1 = `${b},${c}`;
      const k2 = `${c},${a}`;
      if (directedEdges.has(k0) || directedEdges.has(k1) || directedEdges.has(k2)) {
        return false;
      }
      directedEdges.add(k0);
      directedEdges.add(k1);
      directedEdges.add(k2);
    }
    return hasManifoldVertexRings(idx, triCount, vCount);
  }

  /** Returns `true` if `m` is a closed, outward-CCW convex polyhedron within `epsilon`. */
  static isConvex(m: ReadonlyTriangleMesh, epsilon = TriangleMesh.EPSILON): boolean {
    if (!TriangleMesh.isClosed(m)) {
      return false;
    }
    if (TriangleMesh.signedVolume(m) <= 0) {
      return false;
    }
    const pos = m.positions;
    const idx = m.indices;
    const triCount = Math.floor(idx.length / 3);
    const vCount = Math.floor(pos.length / 3);
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const o0 = idx[base] * 3;
      const o1 = idx[base + 1] * 3;
      const o2 = idx[base + 2] * 3;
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
      const d = ux * ax + uy * ay + uz * az;
      for (let j = 0; j < vCount; j++) {
        const vo = j * 3;
        if (ux * pos[vo] + uy * pos[vo + 1] + uz * pos[vo + 2] - d > epsilon) {
          return false;
        }
      }
    }
    return true;
  }

  /** Computes the generalized winding number of `p` with respect to `m` (Van Oosterom & Strackee). */
  static windingNumber(m: ReadonlyTriangleMesh, p: ReadonlyVec3): number {
    const vCount = Math.floor(m.positions.length / 3);
    const triCount = Math.floor(m.indices.length / 3);
    if (vCount === 0 || triCount === 0) {
      return 0;
    }
    const pos = m.positions;
    const idx = m.indices;
    const px = p.x;
    const py = p.y;
    const pz = p.z;
    let totalSolidAngle = 0;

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

      const ax = pos[o0] - px;
      const ay = pos[o0 + 1] - py;
      const az = pos[o0 + 2] - pz;
      const bx = pos[o1] - px;
      const by = pos[o1 + 1] - py;
      const bz = pos[o1 + 2] - pz;
      const cx = pos[o2] - px;
      const cy = pos[o2 + 1] - py;
      const cz = pos[o2 + 2] - pz;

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
  static containsPoint(m: ReadonlyTriangleMesh, p: ReadonlyVec3): boolean {
    const vCount = Math.floor(m.positions.length / 3);
    const triCount = Math.floor(m.indices.length / 3);
    if (vCount === 0 || triCount === 0) {
      return false;
    }
    const pos = m.positions;
    const idx = m.indices;
    const px = p.x;
    const py = p.y;
    const pz = p.z;

    if (m.bvh && !m.bvh.isEmpty()) {
      const hit = m.bvh.closest(
        p,
        (triIdx) => {
          const base = triIdx * 3;
          const i0 = idx[base];
          const i1 = idx[base + 1];
          const i2 = idx[base + 2];
          if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
            return Infinity;
          }
          const o0 = i0 * 3;
          const o1 = i1 * 3;
          const o2 = i2 * 3;
          return closestPointOnTriangle3DCoords(
            px,
            py,
            pz,
            pos[o0],
            pos[o0 + 1],
            pos[o0 + 2],
            pos[o1],
            pos[o1 + 1],
            pos[o1 + 2],
            pos[o2],
            pos[o2 + 1],
            pos[o2 + 2],
            scratchClosestTmp,
          );
        },
        SURFACE_EPS_SQ,
        scratchBvhClosest,
      );
      if (hit !== null) {
        return true;
      }
      return TriangleMesh.windingNumber(m, p) >= 0.5;
    }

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
      const dSq = closestPointOnTriangle3DCoords(
        px,
        py,
        pz,
        pos[o0],
        pos[o0 + 1],
        pos[o0 + 2],
        pos[o1],
        pos[o1 + 1],
        pos[o1 + 2],
        pos[o2],
        pos[o2 + 1],
        pos[o2 + 2],
        scratchClosestTmp,
      );
      if (dSq <= SURFACE_EPS_SQ) {
        return true;
      }
    }
    return TriangleMesh.windingNumber(m, p) >= 0.5;
  }

  /** Writes the closest point on the triangle surface of `m` to `p` into `out`. */
  static closestPointOnSurface(m: ReadonlyTriangleMesh, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    const vCount = Math.floor(m.positions.length / 3);
    const triCount = Math.floor(m.indices.length / 3);
    const pos = m.positions;
    const idx = m.indices;

    if (triCount === 0) {
      if (vCount === 0) {
        return out.set(0, 0, 0);
      }
      let bestDistSq = Infinity;
      let bestX = pos[0];
      let bestY = pos[1];
      let bestZ = pos[2];
      for (let i = 0; i < vCount; i++) {
        const o = i * 3;
        const dx = p.x - pos[o];
        const dy = p.y - pos[o + 1];
        const dz = p.z - pos[o + 2];
        const dSq = dx * dx + dy * dy + dz * dz;
        if (dSq < bestDistSq) {
          bestDistSq = dSq;
          bestX = pos[o];
          bestY = pos[o + 1];
          bestZ = pos[o + 2];
        }
      }
      return out.set(bestX, bestY, bestZ);
    }

    if (m.bvh && !m.bvh.isEmpty()) {
      let bestDistSq = Infinity;
      let bestX = 0;
      let bestY = 0;
      let bestZ = 0;
      m.bvh.closest(
        p,
        (triIdx) => {
          const base = triIdx * 3;
          const i0 = idx[base];
          const i1 = idx[base + 1];
          const i2 = idx[base + 2];
          if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
            return Infinity;
          }
          const o0 = i0 * 3;
          const o1 = i1 * 3;
          const o2 = i2 * 3;
          const dSq = closestPointOnTriangle3DCoords(
            p.x,
            p.y,
            p.z,
            pos[o0],
            pos[o0 + 1],
            pos[o0 + 2],
            pos[o1],
            pos[o1 + 1],
            pos[o1 + 2],
            pos[o2],
            pos[o2 + 1],
            pos[o2 + 2],
            scratchClosestTmp,
          );
          if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestX = scratchClosestTmp.x;
            bestY = scratchClosestTmp.y;
            bestZ = scratchClosestTmp.z;
          }
          return dSq;
        },
        Infinity,
        scratchBvhClosest,
      );
      return out.set(bestX, bestY, bestZ);
    }

    let bestDistSq = Infinity;
    let bestX = 0;
    let bestY = 0;
    let bestZ = 0;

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
      const dSq = closestPointOnTriangle3DCoords(
        p.x,
        p.y,
        p.z,
        pos[o0],
        pos[o0 + 1],
        pos[o0 + 2],
        pos[o1],
        pos[o1 + 1],
        pos[o1 + 2],
        pos[o2],
        pos[o2 + 1],
        pos[o2 + 2],
        scratchClosestTmp,
      );
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestX = scratchClosestTmp.x;
        bestY = scratchClosestTmp.y;
        bestZ = scratchClosestTmp.z;
      }
    }
    return out.set(bestX, bestY, bestZ);
  }

  /** Clamps `p` to `m` into `out` (`p` unchanged if inside, otherwise closest surface point). */
  static clampPoint(m: ReadonlyTriangleMesh, p: ReadonlyVec3, out = new Vec3()): Vec3 {
    if (TriangleMesh.isEmpty(m)) {
      return out.set(0, 0, 0);
    }
    if (TriangleMesh.containsPoint(m, p)) {
      return out.set(p.x, p.y, p.z);
    }
    return TriangleMesh.closestPointOnSurface(m, p, out);
  }

  /** Returns the signed distance from `p` to the surface of `m` (negative inside, positive outside). */
  static signedDistanceToPoint(m: ReadonlyTriangleMesh, p: ReadonlyVec3): number {
    if (TriangleMesh.isEmpty(m)) {
      return Infinity;
    }
    TriangleMesh.closestPointOnSurface(m, p, scratchSignedDistClosest);
    const dist = Math.hypot(
      p.x - scratchSignedDistClosest.x,
      p.y - scratchSignedDistClosest.y,
      p.z - scratchSignedDistClosest.z,
    );
    if (dist <= SURFACE_EPS) {
      return 0;
    }
    return TriangleMesh.windingNumber(m, p) >= 0.5 ? -dist : dist;
  }

  /** Returns the unsigned distance from `p` to `m` (`0` if inside or on surface). */
  static distanceToPoint(m: ReadonlyTriangleMesh, p: ReadonlyVec3): number {
    return Math.max(0, TriangleMesh.signedDistanceToPoint(m, p));
  }

  /** Returns the squared Euclidean distance from `m` to `p` (`0` if inside or on surface). */
  static distanceToPointSq(m: ReadonlyTriangleMesh, p: ReadonlyVec3): number {
    if (TriangleMesh.isEmpty(m)) {
      return Infinity;
    }
    TriangleMesh.closestPointOnSurface(m, p, scratchSignedDistClosest);
    const dx = p.x - scratchSignedDistClosest.x;
    const dy = p.y - scratchSignedDistClosest.y;
    const dz = p.z - scratchSignedDistClosest.z;
    const distSq = dx * dx + dy * dy + dz * dz;
    if (distSq <= SURFACE_EPS * SURFACE_EPS) {
      return 0;
    }
    return TriangleMesh.windingNumber(m, p) >= 0.5 ? 0 : distSq;
  }

  /** Returns `true` if `m` has no vertices or fewer than 3 indices. */
  static isEmpty(m: ReadonlyTriangleMesh): boolean {
    return m.positions.length < 3 || m.indices.length < 3;
  }

  /** Returns `true` if `a` and `b` have identical positions and indices. */
  static equals(a: ReadonlyTriangleMesh, b: ReadonlyTriangleMesh): boolean {
    if (a.positions.length !== b.positions.length || a.indices.length !== b.indices.length) {
      return false;
    }
    for (let i = 0; i < a.indices.length; i++) {
      if (a.indices[i] !== b.indices[i]) {
        return false;
      }
    }
    for (let i = 0; i < a.positions.length; i++) {
      if (a.positions[i] !== b.positions[i]) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if `a` and `b` have identical indices and positions within `epsilon`. */
  static approxEquals(
    a: ReadonlyTriangleMesh,
    b: ReadonlyTriangleMesh,
    epsilon = TriangleMesh.EPSILON,
  ): boolean {
    if (a.positions.length !== b.positions.length || a.indices.length !== b.indices.length) {
      return false;
    }
    for (let i = 0; i < a.indices.length; i++) {
      if (a.indices[i] !== b.indices[i]) {
        return false;
      }
    }
    for (let i = 0; i < a.positions.length; i++) {
      if (Math.abs(a.positions[i] - b.positions[i]) > epsilon) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertex coordinates are finite and all indices are within bounds. */
  static isFinite(m: ReadonlyTriangleMesh): boolean {
    const pos = m.positions;
    for (let i = 0; i < pos.length; i++) {
      if (!Number.isFinite(pos[i])) {
        return false;
      }
    }
    const vCount = Math.floor(pos.length / 3);
    const idx = m.indices;
    for (let i = 0; i < idx.length; i++) {
      if (idx[i] >= vCount) {
        return false;
      }
    }
    return true;
  }
}
