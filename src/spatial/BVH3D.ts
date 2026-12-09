import type { ReadonlyAABB3D } from "../geometry/3d/AABB3D.js";
import { AABB3D } from "../geometry/3d/AABB3D.js";
import type { ReadonlyFrustum } from "../geometry/3d/Frustum.js";
import type { ReadonlyPlane } from "../geometry/3d/Plane.js";
import type { ReadonlyRay3D } from "../geometry/3d/Ray3D.js";
import type { ReadonlySegment3D } from "../geometry/3d/Segment3D.js";
import type { ReadonlySphere } from "../geometry/3d/Sphere.js";
import type { ReadonlyTriangle3D } from "../geometry/3d/Triangle3D.js";
import type { ReadonlyTriangleMesh } from "../geometry/3d/TriangleMesh.js";
import type { ReadonlyVec3 } from "../linear/Vec3.js";
import type { BVHBuildOptions, BVHBuildStrategy } from "./types.js";
import { BVHClosestHit, BVHRayHit } from "./types.js";

const MAX_TREE_DEPTH = 64;
const DEFAULT_MAX_LEAF_SIZE = 4;
const DEFAULT_SAH_BINS = 12;

// Re-entrant zero-allocation traversal stacks (auto-grow if needed)
let nodeStack = new Int32Array(256);
let distStack = new Float64Array(256);
let stackPtr = 0;

function ensureStackCapacity(needed: number): void {
  if (needed <= nodeStack.length) {
    return;
  }
  let cap = nodeStack.length * 2;
  while (cap < needed) {
    cap *= 2;
  }
  const nextNodes = new Int32Array(cap);
  nextNodes.set(nodeStack);
  nodeStack = nextNodes;
  const nextDists = new Float64Array(cap);
  nextDists.set(distStack);
  distStack = nextDists;
}

function rayAABB3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  minX: number,
  minY: number,
  minZ: number,
  maxX: number,
  maxY: number,
  maxZ: number,
): number {
  let tMin = 0;
  let tMax = maxT;

  if (dx === 0) {
    if (ox < minX || ox > maxX) {
      return Infinity;
    }
  } else {
    const inv = 1 / dx;
    let t0 = (minX - ox) * inv;
    let t1 = (maxX - ox) * inv;
    if (t0 > t1) {
      const tmp = t0;
      t0 = t1;
      t1 = tmp;
    }
    if (t0 > tMin) tMin = t0;
    if (t1 < tMax) tMax = t1;
    if (tMin > tMax) {
      return Infinity;
    }
  }

  if (dy === 0) {
    if (oy < minY || oy > maxY) {
      return Infinity;
    }
  } else {
    const inv = 1 / dy;
    let t0 = (minY - oy) * inv;
    let t1 = (maxY - oy) * inv;
    if (t0 > t1) {
      const tmp = t0;
      t0 = t1;
      t1 = tmp;
    }
    if (t0 > tMin) tMin = t0;
    if (t1 < tMax) tMax = t1;
    if (tMin > tMax) {
      return Infinity;
    }
  }

  if (dz === 0) {
    if (oz < minZ || oz > maxZ) {
      return Infinity;
    }
  } else {
    const inv = 1 / dz;
    let t0 = (minZ - oz) * inv;
    let t1 = (maxZ - oz) * inv;
    if (t0 > t1) {
      const tmp = t0;
      t0 = t1;
      t1 = tmp;
    }
    if (t0 > tMin) tMin = t0;
    if (t1 < tMax) tMax = t1;
    if (tMin > tMax) {
      return Infinity;
    }
  }

  return tMin;
}

function pointAABB3DDistSq(
  px: number,
  py: number,
  pz: number,
  minX: number,
  minY: number,
  minZ: number,
  maxX: number,
  maxY: number,
  maxZ: number,
): number {
  const dx = px < minX ? minX - px : px > maxX ? px - maxX : 0;
  const dy = py < minY ? minY - py : py > maxY ? py - maxY : 0;
  const dz = pz < minZ ? minZ - pz : pz > maxZ ? pz - maxZ : 0;
  return dx * dx + dy * dy + dz * dz;
}

function halfSurfaceArea3D(
  minX: number,
  minY: number,
  minZ: number,
  maxX: number,
  maxY: number,
  maxZ: number,
): number {
  const wx = maxX > minX ? maxX - minX : 0;
  const wy = maxY > minY ? maxY - minY : 0;
  const wz = maxZ > minZ ? maxZ - minZ : 0;
  return wx * wy + wy * wz + wz * wx;
}

/**
 * Classifies an AABB against a frustum plane with outward-facing normal.
 * Returns:
 * - `-1`: completely outside the plane (rejected)
 * - `0`: intersecting the plane
 * - `1`: completely inside the plane
 */
function classifyPlaneAABB3D(
  plane: ReadonlyPlane,
  minX: number,
  minY: number,
  minZ: number,
  maxX: number,
  maxY: number,
  maxZ: number,
): -1 | 0 | 1 {
  const nx = plane.normal.x;
  const ny = plane.normal.y;
  const nz = plane.normal.z;
  const c = plane.constant;
  if (nx === 0 && ny === 0 && nz === 0) {
    return c <= 0 ? 1 : -1;
  }
  // Most-inside corner (minimum dot with outward normal)
  const nearX = nx >= 0 ? minX : maxX;
  const nearY = ny >= 0 ? minY : maxY;
  const nearZ = nz >= 0 ? minZ : maxZ;
  if (nx * nearX + ny * nearY + nz * nearZ + c > 0) {
    return -1;
  }
  // Most-outside corner (maximum dot with outward normal)
  const farX = nx >= 0 ? maxX : minX;
  const farY = ny >= 0 ? maxY : minY;
  const farZ = nz >= 0 ? maxZ : minZ;
  return nx * farX + ny * farY + nz * farZ + c <= 0 ? 1 : 0;
}

function classifyFrustumAABB3D(
  frustum: ReadonlyFrustum,
  minX: number,
  minY: number,
  minZ: number,
  maxX: number,
  maxY: number,
  maxZ: number,
): -1 | 0 | 1 {
  let allInside = true;

  const cLeft = classifyPlaneAABB3D(frustum.left, minX, minY, minZ, maxX, maxY, maxZ);
  if (cLeft < 0) return -1;
  if (cLeft === 0) allInside = false;

  const cRight = classifyPlaneAABB3D(frustum.right, minX, minY, minZ, maxX, maxY, maxZ);
  if (cRight < 0) return -1;
  if (cRight === 0) allInside = false;

  const cBottom = classifyPlaneAABB3D(frustum.bottom, minX, minY, minZ, maxX, maxY, maxZ);
  if (cBottom < 0) return -1;
  if (cBottom === 0) allInside = false;

  const cTop = classifyPlaneAABB3D(frustum.top, minX, minY, minZ, maxX, maxY, maxZ);
  if (cTop < 0) return -1;
  if (cTop === 0) allInside = false;

  const cNear = classifyPlaneAABB3D(frustum.near, minX, minY, minZ, maxX, maxY, maxZ);
  if (cNear < 0) return -1;
  if (cNear === 0) allInside = false;

  const cFar = classifyPlaneAABB3D(frustum.far, minX, minY, minZ, maxX, maxY, maxZ);
  if (cFar < 0) return -1;
  if (cFar === 0) allInside = false;

  return allInside ? 1 : 0;
}

/**
 * Static 3D Bounding Volume Hierarchy (`BVH3D`) backed by flat cache-friendly TypedArrays.
 *
 * Uses binned SAH (Surface Area Heuristic) or spatial midpoint construction and DFS pre-order
 * node layout for zero-allocation spatial queries: point/AABB/sphere/frustum/custom-bounds overlap,
 * front-to-back raycast/segmentcast, closest-primitive, and dual-tree BVH-vs-BVH overlap.
 *
 * Usable standalone or as opt-in acceleration on `TriangleMesh` (`mesh.buildBVH()`).
 */
export class BVH3D {
  // Flat node arrays (DFS pre-order: internal node's left child is `nodeIdx + 1`, right child is `_firstOrRight[nodeIdx]`).
  // For leaf nodes (`_primCount[nodeIdx] > 0`), `_firstOrRight[nodeIdx]` is the offset into `_primitiveIndices`.
  private bounds: Float64Array = new Float64Array(0);
  private firstOrRight: Int32Array = new Int32Array(0);
  private primCount: Int32Array = new Int32Array(0);
  private primitiveIndices: Uint32Array = new Uint32Array(0);
  private numNodes = 0;
  private numLeaves = 0;
  private treeMaxDepth = 0;
  private numPrimitives = 0;

  //////// Getters

  /** Number of primitives indexed by this BVH. */
  get primitiveCount(): number {
    return this.numPrimitives;
  }

  /** Total number of nodes (internal + leaf) in this BVH. */
  get nodeCount(): number {
    return this.numNodes;
  }

  /** Number of leaf nodes in this BVH. */
  get leafCount(): number {
    return this.numLeaves;
  }

  /** Maximum depth of this BVH (`0` when empty, `1` for a single root leaf). */
  get maxDepth(): number {
    return this.treeMaxDepth;
  }

  /** Returns `true` if this BVH contains no primitives. */
  isEmpty(): boolean {
    return this.numNodes === 0;
  }

  /** Clears all nodes and primitives, resetting this BVH to empty. */
  clear(): this {
    this.bounds = new Float64Array(0);
    this.firstOrRight = new Int32Array(0);
    this.primCount = new Int32Array(0);
    this.primitiveIndices = new Uint32Array(0);
    this.numNodes = 0;
    this.numLeaves = 0;
    this.treeMaxDepth = 0;
    this.numPrimitives = 0;
    return this;
  }

  /** Writes the root bounding box enclosing all indexed primitives into `out`. */
  getBounds(out = new AABB3D()): AABB3D {
    if (this.numNodes === 0) {
      return out.makeEmpty();
    }
    out.min.set(this.bounds[0], this.bounds[1], this.bounds[2]);
    out.max.set(this.bounds[3], this.bounds[4], this.bounds[5]);
    return out;
  }

  //////// Construction & Refitting

  /** Builds this BVH from an array of 3D axis-aligned bounding boxes. */
  buildFromAABBs(boxes: ArrayLike<ReadonlyAABB3D>, options?: BVHBuildOptions): this {
    const n = boxes.length;
    if (n === 0) {
      return this.clear();
    }
    const flat = new Float64Array(n * 6);
    for (let i = 0; i < n; i++) {
      const b = boxes[i];
      const o = i * 6;
      flat[o] = b.min.x;
      flat[o + 1] = b.min.y;
      flat[o + 2] = b.min.z;
      flat[o + 3] = b.max.x;
      flat[o + 4] = b.max.y;
      flat[o + 5] = b.max.z;
    }
    return this.buildFromFlatBounds(flat, n, options);
  }

  /** Builds this BVH from an array of 3D triangles. */
  buildFromTriangles(triangles: ArrayLike<ReadonlyTriangle3D>, options?: BVHBuildOptions): this {
    const n = triangles.length;
    if (n === 0) {
      return this.clear();
    }
    const flat = new Float64Array(n * 6);
    for (let i = 0; i < n; i++) {
      const t = triangles[i];
      const o = i * 6;
      flat[o] = Math.min(t.a.x, t.b.x, t.c.x);
      flat[o + 1] = Math.min(t.a.y, t.b.y, t.c.y);
      flat[o + 2] = Math.min(t.a.z, t.b.z, t.c.z);
      flat[o + 3] = Math.max(t.a.x, t.b.x, t.c.x);
      flat[o + 4] = Math.max(t.a.y, t.b.y, t.c.y);
      flat[o + 5] = Math.max(t.a.z, t.b.z, t.c.z);
    }
    return this.buildFromFlatBounds(flat, n, options);
  }

  /**
   * Builds this BVH directly from a `TriangleMesh`'s `positions` and `indices` buffers
   * (primitive indices correspond directly to triangle indices `0..triangleCount-1`).
   */
  buildFromTriangleMesh(mesh: ReadonlyTriangleMesh, options?: BVHBuildOptions): this {
    const pos = mesh.positions;
    const idx = mesh.indices;
    const vCount = Math.floor(pos.length / 3);
    const triCount = Math.floor(idx.length / 3);
    if (vCount === 0 || triCount === 0) {
      return this.clear();
    }

    const flat = new Float64Array(triCount * 6);
    for (let i = 0; i < triCount; i++) {
      const base = i * 3;
      const i0 = idx[base];
      const i1 = idx[base + 1];
      const i2 = idx[base + 2];
      const o = i * 6;
      if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
        // Mark invalid so buildFromFlatBounds skips it while preserving triangle indices
        flat[o] = 1;
        flat[o + 1] = 1;
        flat[o + 2] = 1;
        flat[o + 3] = -1;
        flat[o + 4] = -1;
        flat[o + 5] = -1;
        continue;
      }
      const o0 = i0 * 3;
      const o1 = i1 * 3;
      const o2 = i2 * 3;
      const ax = pos[o0];
      const ay = pos[o0 + 1];
      const az = pos[o0 + 2];
      const bx = pos[o1];
      const by = pos[o1 + 1];
      const bz = pos[o1 + 2];
      const cx = pos[o2];
      const cy = pos[o2 + 1];
      const cz = pos[o2 + 2];

      flat[o] = ax < bx ? (ax < cx ? ax : cx) : bx < cx ? bx : cx;
      flat[o + 1] = ay < by ? (ay < cy ? ay : cy) : by < cy ? by : cy;
      flat[o + 2] = az < bz ? (az < cz ? az : cz) : bz < cz ? bz : cz;
      flat[o + 3] = ax > bx ? (ax > cx ? ax : cx) : bx > cx ? bx : cx;
      flat[o + 4] = ay > by ? (ay > cy ? ay : cy) : by > cy ? by : cy;
      flat[o + 5] = az > bz ? (az > cz ? az : cz) : bz > cz ? bz : cz;
    }

    return this.buildFromFlatBounds(flat, triCount, options);
  }

  /**
   * Builds this BVH from tightly packed flat bounds `[minX, minY, minZ, maxX, maxY, maxZ, ...]` (stride 6).
   * Empty or non-finite boxes (`min > max`) are skipped while preserving original primitive indices.
   */
  buildFromFlatBounds(bounds: ArrayLike<number>, count?: number, options?: BVHBuildOptions): this {
    const totalCount =
      count === undefined
        ? Math.floor(bounds.length / 6)
        : Math.min(count, Math.floor(bounds.length / 6));
    if (totalCount <= 0) {
      return this.clear();
    }

    const maxLeafSize = Math.max(1, Math.floor(options?.maxLeafSize ?? DEFAULT_MAX_LEAF_SIZE));
    const strategy: BVHBuildStrategy = options?.strategy ?? "sah";
    const sahBins = Math.max(2, Math.min(64, Math.floor(options?.sahBins ?? DEFAULT_SAH_BINS)));

    const primIndicesTmp = new Uint32Array(totalCount);
    const centroids = new Float64Array(totalCount * 3);
    let validCount = 0;

    for (let i = 0; i < totalCount; i++) {
      const o = i * 6;
      const minX = bounds[o];
      const minY = bounds[o + 1];
      const minZ = bounds[o + 2];
      const maxX = bounds[o + 3];
      const maxY = bounds[o + 4];
      const maxZ = bounds[o + 5];
      if (
        minX <= maxX &&
        minY <= maxY &&
        minZ <= maxZ &&
        Number.isFinite(minX) &&
        Number.isFinite(minY) &&
        Number.isFinite(minZ) &&
        Number.isFinite(maxX) &&
        Number.isFinite(maxY) &&
        Number.isFinite(maxZ)
      ) {
        primIndicesTmp[validCount] = i;
        const co = i * 3;
        centroids[co] = (minX + maxX) * 0.5;
        centroids[co + 1] = (minY + maxY) * 0.5;
        centroids[co + 2] = (minZ + maxZ) * 0.5;
        validCount++;
      }
    }

    if (validCount === 0) {
      return this.clear();
    }

    const primIndices =
      validCount === totalCount ? primIndicesTmp : primIndicesTmp.subarray(0, validCount);
    const maxNodes = Math.max(1, validCount * 2 - 1);
    const nodeBounds = new Float64Array(maxNodes * 6);
    const nodeFirstOrRight = new Int32Array(maxNodes);
    const nodePrimCount = new Int32Array(maxNodes);

    const binCounts = new Int32Array(sahBins);
    const binMinX = new Float64Array(sahBins);
    const binMinY = new Float64Array(sahBins);
    const binMinZ = new Float64Array(sahBins);
    const binMaxX = new Float64Array(sahBins);
    const binMaxY = new Float64Array(sahBins);
    const binMaxZ = new Float64Array(sahBins);
    const rightCost = new Float64Array(sahBins);
    const rightCount = new Int32Array(sahBins);

    let allocatedNodes = 0;
    let leafCount = 0;
    let maxDepth = 0;

    const buildNode = (start: number, end: number, depth: number): number => {
      const nodeIdx = allocatedNodes++;
      if (depth > maxDepth) {
        maxDepth = depth;
      }

      let minX = Infinity;
      let minY = Infinity;
      let minZ = Infinity;
      let maxX = -Infinity;
      let maxY = -Infinity;
      let maxZ = -Infinity;
      let cMinX = Infinity;
      let cMinY = Infinity;
      let cMinZ = Infinity;
      let cMaxX = -Infinity;
      let cMaxY = -Infinity;
      let cMaxZ = -Infinity;

      for (let i = start; i < end; i++) {
        const p = primIndices[i];
        const bo = p * 6;
        const bMinX = bounds[bo];
        const bMinY = bounds[bo + 1];
        const bMinZ = bounds[bo + 2];
        const bMaxX = bounds[bo + 3];
        const bMaxY = bounds[bo + 4];
        const bMaxZ = bounds[bo + 5];
        if (bMinX < minX) minX = bMinX;
        if (bMinY < minY) minY = bMinY;
        if (bMinZ < minZ) minZ = bMinZ;
        if (bMaxX > maxX) maxX = bMaxX;
        if (bMaxY > maxY) maxY = bMaxY;
        if (bMaxZ > maxZ) maxZ = bMaxZ;

        const co = p * 3;
        const cx = centroids[co];
        const cy = centroids[co + 1];
        const cz = centroids[co + 2];
        if (cx < cMinX) cMinX = cx;
        if (cy < cMinY) cMinY = cy;
        if (cz < cMinZ) cMinZ = cz;
        if (cx > cMaxX) cMaxX = cx;
        if (cy > cMaxY) cMaxY = cy;
        if (cz > cMaxZ) cMaxZ = cz;
      }

      const nbo = nodeIdx * 6;
      nodeBounds[nbo] = minX;
      nodeBounds[nbo + 1] = minY;
      nodeBounds[nbo + 2] = minZ;
      nodeBounds[nbo + 3] = maxX;
      nodeBounds[nbo + 4] = maxY;
      nodeBounds[nbo + 5] = maxZ;

      const primCount = end - start;
      if (primCount <= maxLeafSize || depth >= MAX_TREE_DEPTH) {
        nodeFirstOrRight[nodeIdx] = start;
        nodePrimCount[nodeIdx] = primCount;
        leafCount++;
        return nodeIdx;
      }

      const extX = cMaxX - cMinX;
      const extY = cMaxY - cMinY;
      const extZ = cMaxZ - cMinZ;
      let mid = -1;

      if (extX <= 0 && extY <= 0 && extZ <= 0) {
        mid = start + (primCount >> 1);
      } else if (strategy === "midpoint") {
        let axis = 0;
        let splitPos = (cMinX + cMaxX) * 0.5;
        if (extY >= extX && extY >= extZ) {
          axis = 1;
          splitPos = (cMinY + cMaxY) * 0.5;
        } else if (extZ >= extX && extZ >= extY) {
          axis = 2;
          splitPos = (cMinZ + cMaxZ) * 0.5;
        }
        mid = partitionByAxis3D(primIndices, centroids, start, end, axis, splitPos);
        if (mid === start || mid === end) {
          mid = start + (primCount >> 1);
        }
      } else {
        // Binned SAH across X, Y, Z
        let bestAxis = -1;
        let bestSplitPos = 0;
        let bestCost = Infinity;

        for (let axis = 0; axis < 3; axis++) {
          const cMin = axis === 0 ? cMinX : axis === 1 ? cMinY : cMinZ;
          const ext = axis === 0 ? extX : axis === 1 ? extY : extZ;
          if (ext <= 0) {
            continue;
          }

          for (let b = 0; b < sahBins; b++) {
            binCounts[b] = 0;
            binMinX[b] = Infinity;
            binMinY[b] = Infinity;
            binMinZ[b] = Infinity;
            binMaxX[b] = -Infinity;
            binMaxY[b] = -Infinity;
            binMaxZ[b] = -Infinity;
          }

          const scale = sahBins / ext;
          for (let i = start; i < end; i++) {
            const p = primIndices[i];
            const c = centroids[p * 3 + axis];
            let bin = Math.floor((c - cMin) * scale);
            if (bin >= sahBins) bin = sahBins - 1;
            else if (bin < 0) bin = 0;

            binCounts[bin]++;
            const bo = p * 6;
            if (bounds[bo] < binMinX[bin]) binMinX[bin] = bounds[bo];
            if (bounds[bo + 1] < binMinY[bin]) binMinY[bin] = bounds[bo + 1];
            if (bounds[bo + 2] < binMinZ[bin]) binMinZ[bin] = bounds[bo + 2];
            if (bounds[bo + 3] > binMaxX[bin]) binMaxX[bin] = bounds[bo + 3];
            if (bounds[bo + 4] > binMaxY[bin]) binMaxY[bin] = bounds[bo + 4];
            if (bounds[bo + 5] > binMaxZ[bin]) binMaxZ[bin] = bounds[bo + 5];
          }

          let rMinX = Infinity;
          let rMinY = Infinity;
          let rMinZ = Infinity;
          let rMaxX = -Infinity;
          let rMaxY = -Infinity;
          let rMaxZ = -Infinity;
          let rCount = 0;
          for (let b = sahBins - 1; b > 0; b--) {
            if (binCounts[b] > 0) {
              if (binMinX[b] < rMinX) rMinX = binMinX[b];
              if (binMinY[b] < rMinY) rMinY = binMinY[b];
              if (binMinZ[b] < rMinZ) rMinZ = binMinZ[b];
              if (binMaxX[b] > rMaxX) rMaxX = binMaxX[b];
              if (binMaxY[b] > rMaxY) rMaxY = binMaxY[b];
              if (binMaxZ[b] > rMaxZ) rMaxZ = binMaxZ[b];
              rCount += binCounts[b];
            }
            rightCount[b] = rCount;
            rightCost[b] =
              rCount > 0 ? rCount * halfSurfaceArea3D(rMinX, rMinY, rMinZ, rMaxX, rMaxY, rMaxZ) : 0;
          }

          let lMinX = Infinity;
          let lMinY = Infinity;
          let lMinZ = Infinity;
          let lMaxX = -Infinity;
          let lMaxY = -Infinity;
          let lMaxZ = -Infinity;
          let lCount = 0;
          for (let b = 0; b < sahBins - 1; b++) {
            if (binCounts[b] > 0) {
              if (binMinX[b] < lMinX) lMinX = binMinX[b];
              if (binMinY[b] < lMinY) lMinY = binMinY[b];
              if (binMinZ[b] < lMinZ) lMinZ = binMinZ[b];
              if (binMaxX[b] > lMaxX) lMaxX = binMaxX[b];
              if (binMaxY[b] > lMaxY) lMaxY = binMaxY[b];
              if (binMaxZ[b] > lMaxZ) lMaxZ = binMaxZ[b];
              lCount += binCounts[b];
            }
            const rC = rightCount[b + 1];
            if (lCount === 0 || rC === 0) {
              continue;
            }
            const cost =
              lCount * halfSurfaceArea3D(lMinX, lMinY, lMinZ, lMaxX, lMaxY, lMaxZ) +
              rightCost[b + 1];
            if (cost < bestCost) {
              bestCost = cost;
              bestAxis = axis;
              bestSplitPos = cMin + ((b + 1) * ext) / sahBins;
            }
          }
        }

        if (bestAxis >= 0) {
          mid = partitionByAxis3D(primIndices, centroids, start, end, bestAxis, bestSplitPos);
        }
        if (mid <= start || mid >= end) {
          let fallbackAxis = 0;
          let fallbackSplit = (cMinX + cMaxX) * 0.5;
          if (extY >= extX && extY >= extZ) {
            fallbackAxis = 1;
            fallbackSplit = (cMinY + cMaxY) * 0.5;
          } else if (extZ >= extX && extZ >= extY) {
            fallbackAxis = 2;
            fallbackSplit = (cMinZ + cMaxZ) * 0.5;
          }
          mid = partitionByAxis3D(primIndices, centroids, start, end, fallbackAxis, fallbackSplit);
          if (mid <= start || mid >= end) {
            mid = start + (primCount >> 1);
          }
        }
      }

      nodePrimCount[nodeIdx] = 0;
      buildNode(start, mid, depth + 1);
      const rightIdx = buildNode(mid, end, depth + 1);
      nodeFirstOrRight[nodeIdx] = rightIdx;
      return nodeIdx;
    };

    buildNode(0, validCount, 1);

    this.bounds = nodeBounds.slice(0, allocatedNodes * 6);
    this.firstOrRight = nodeFirstOrRight.slice(0, allocatedNodes);
    this.primCount = nodePrimCount.slice(0, allocatedNodes);
    this.primitiveIndices = validCount === totalCount ? primIndices : primIndices.slice();
    this.numNodes = allocatedNodes;
    this.numLeaves = leafCount;
    this.treeMaxDepth = maxDepth;
    this.numPrimitives = validCount;
    return this;
  }

  /**
   * Refits all node bounding boxes bottom-up in `O(nodeCount)` time without changing tree topology.
   */
  refitFromAABBs(boxes: ArrayLike<ReadonlyAABB3D>): this {
    if (this.numNodes === 0) {
      return this;
    }
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    for (let n = this.numNodes - 1; n >= 0; n--) {
      const no = n * 6;
      const count = primCount[n];
      if (count > 0) {
        const first = firstOrRight[n];
        let minX = Infinity;
        let minY = Infinity;
        let minZ = Infinity;
        let maxX = -Infinity;
        let maxY = -Infinity;
        let maxZ = -Infinity;
        for (let i = 0; i < count; i++) {
          const b = boxes[primIndices[first + i]];
          if (b.min.x < minX) minX = b.min.x;
          if (b.min.y < minY) minY = b.min.y;
          if (b.min.z < minZ) minZ = b.min.z;
          if (b.max.x > maxX) maxX = b.max.x;
          if (b.max.y > maxY) maxY = b.max.y;
          if (b.max.z > maxZ) maxZ = b.max.z;
        }
        bounds[no] = minX;
        bounds[no + 1] = minY;
        bounds[no + 2] = minZ;
        bounds[no + 3] = maxX;
        bounds[no + 4] = maxY;
        bounds[no + 5] = maxZ;
      } else {
        const lo = (n + 1) * 6;
        const ro = firstOrRight[n] * 6;
        bounds[no] = bounds[lo] < bounds[ro] ? bounds[lo] : bounds[ro];
        bounds[no + 1] = bounds[lo + 1] < bounds[ro + 1] ? bounds[lo + 1] : bounds[ro + 1];
        bounds[no + 2] = bounds[lo + 2] < bounds[ro + 2] ? bounds[lo + 2] : bounds[ro + 2];
        bounds[no + 3] = bounds[lo + 3] > bounds[ro + 3] ? bounds[lo + 3] : bounds[ro + 3];
        bounds[no + 4] = bounds[lo + 4] > bounds[ro + 4] ? bounds[lo + 4] : bounds[ro + 4];
        bounds[no + 5] = bounds[lo + 5] > bounds[ro + 5] ? bounds[lo + 5] : bounds[ro + 5];
      }
    }
    return this;
  }

  /**
   * Refits all node bounding boxes bottom-up from flat bounds `[minX, minY, minZ, maxX, maxY, maxZ, ...]` (stride 6).
   */
  refitFromFlatBounds(flatBounds: ArrayLike<number>): this {
    if (this.numNodes === 0) {
      return this;
    }
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    for (let n = this.numNodes - 1; n >= 0; n--) {
      const no = n * 6;
      const count = primCount[n];
      if (count > 0) {
        const first = firstOrRight[n];
        let minX = Infinity;
        let minY = Infinity;
        let minZ = Infinity;
        let maxX = -Infinity;
        let maxY = -Infinity;
        let maxZ = -Infinity;
        for (let i = 0; i < count; i++) {
          const bo = primIndices[first + i] * 6;
          if (flatBounds[bo] < minX) minX = flatBounds[bo];
          if (flatBounds[bo + 1] < minY) minY = flatBounds[bo + 1];
          if (flatBounds[bo + 2] < minZ) minZ = flatBounds[bo + 2];
          if (flatBounds[bo + 3] > maxX) maxX = flatBounds[bo + 3];
          if (flatBounds[bo + 4] > maxY) maxY = flatBounds[bo + 4];
          if (flatBounds[bo + 5] > maxZ) maxZ = flatBounds[bo + 5];
        }
        bounds[no] = minX;
        bounds[no + 1] = minY;
        bounds[no + 2] = minZ;
        bounds[no + 3] = maxX;
        bounds[no + 4] = maxY;
        bounds[no + 5] = maxZ;
      } else {
        const lo = (n + 1) * 6;
        const ro = firstOrRight[n] * 6;
        bounds[no] = bounds[lo] < bounds[ro] ? bounds[lo] : bounds[ro];
        bounds[no + 1] = bounds[lo + 1] < bounds[ro + 1] ? bounds[lo + 1] : bounds[ro + 1];
        bounds[no + 2] = bounds[lo + 2] < bounds[ro + 2] ? bounds[lo + 2] : bounds[ro + 2];
        bounds[no + 3] = bounds[lo + 3] > bounds[ro + 3] ? bounds[lo + 3] : bounds[ro + 3];
        bounds[no + 4] = bounds[lo + 4] > bounds[ro + 4] ? bounds[lo + 4] : bounds[ro + 4];
        bounds[no + 5] = bounds[lo + 5] > bounds[ro + 5] ? bounds[lo + 5] : bounds[ro + 5];
      }
    }
    return this;
  }

  /**
   * Refits all node bounding boxes bottom-up directly from a `TriangleMesh`'s updated vertex positions
   * without changing tree topology.
   */
  refitFromTriangleMesh(mesh: ReadonlyTriangleMesh): this {
    if (this.numNodes === 0) {
      return this;
    }
    const pos = mesh.positions;
    const idx = mesh.indices;
    const vCount = Math.floor(pos.length / 3);
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    for (let n = this.numNodes - 1; n >= 0; n--) {
      const no = n * 6;
      const count = primCount[n];
      if (count > 0) {
        const first = firstOrRight[n];
        let minX = Infinity;
        let minY = Infinity;
        let minZ = Infinity;
        let maxX = -Infinity;
        let maxY = -Infinity;
        let maxZ = -Infinity;
        for (let i = 0; i < count; i++) {
          const base = primIndices[first + i] * 3;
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
          const bx = pos[o1];
          const by = pos[o1 + 1];
          const bz = pos[o1 + 2];
          const cx = pos[o2];
          const cy = pos[o2 + 1];
          const cz = pos[o2 + 2];

          if (ax < minX) minX = ax;
          if (bx < minX) minX = bx;
          if (cx < minX) minX = cx;
          if (ay < minY) minY = ay;
          if (by < minY) minY = by;
          if (cy < minY) minY = cy;
          if (az < minZ) minZ = az;
          if (bz < minZ) minZ = bz;
          if (cz < minZ) minZ = cz;

          if (ax > maxX) maxX = ax;
          if (bx > maxX) maxX = bx;
          if (cx > maxX) maxX = cx;
          if (ay > maxY) maxY = ay;
          if (by > maxY) maxY = by;
          if (cy > maxY) maxY = cy;
          if (az > maxZ) maxZ = az;
          if (bz > maxZ) maxZ = bz;
          if (cz > maxZ) maxZ = cz;
        }
        bounds[no] = minX;
        bounds[no + 1] = minY;
        bounds[no + 2] = minZ;
        bounds[no + 3] = maxX;
        bounds[no + 4] = maxY;
        bounds[no + 5] = maxZ;
      } else {
        const lo = (n + 1) * 6;
        const ro = firstOrRight[n] * 6;
        bounds[no] = bounds[lo] < bounds[ro] ? bounds[lo] : bounds[ro];
        bounds[no + 1] = bounds[lo + 1] < bounds[ro + 1] ? bounds[lo + 1] : bounds[ro + 1];
        bounds[no + 2] = bounds[lo + 2] < bounds[ro + 2] ? bounds[lo + 2] : bounds[ro + 2];
        bounds[no + 3] = bounds[lo + 3] > bounds[ro + 3] ? bounds[lo + 3] : bounds[ro + 3];
        bounds[no + 4] = bounds[lo + 4] > bounds[ro + 4] ? bounds[lo + 4] : bounds[ro + 4];
        bounds[no + 5] = bounds[lo + 5] > bounds[ro + 5] ? bounds[lo + 5] : bounds[ro + 5];
      }
    }
    return this;
  }

  //////// Spatial Queries

  /**
   * Visits every primitive whose leaf AABB contains `point`.
   * Return `false` from `visitor` to stop traversal early.
   */
  queryPoint(point: ReadonlyVec3, visitor: (primitiveIndex: number) => boolean | void): void {
    if (this.numNodes === 0) {
      return;
    }
    const px = point.x;
    const py = point.y;
    const pz = point.z;
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 1);
      nodeStack[stackPtr++] = 0;
      while (stackPtr > base) {
        const n = nodeStack[--stackPtr];
        const no = n * 6;
        if (
          px < bounds[no] ||
          px > bounds[no + 3] ||
          py < bounds[no + 1] ||
          py > bounds[no + 4] ||
          pz < bounds[no + 2] ||
          pz > bounds[no + 5]
        ) {
          continue;
        }
        const count = primCount[n];
        if (count > 0) {
          const first = firstOrRight[n];
          for (let i = 0; i < count; i++) {
            if (visitor(primIndices[first + i]) === false) {
              return;
            }
          }
        } else {
          ensureStackCapacity(stackPtr + 2);
          nodeStack[stackPtr++] = firstOrRight[n];
          nodeStack[stackPtr++] = n + 1;
        }
      }
    } finally {
      stackPtr = base;
    }
  }

  /**
   * Visits every primitive whose leaf AABB overlaps `box`.
   * Return `false` from `visitor` to stop traversal early.
   */
  queryAABB(box: ReadonlyAABB3D, visitor: (primitiveIndex: number) => boolean | void): void {
    if (
      this.numNodes === 0 ||
      box.min.x > box.max.x ||
      box.min.y > box.max.y ||
      box.min.z > box.max.z
    ) {
      return;
    }
    const qMinX = box.min.x;
    const qMinY = box.min.y;
    const qMinZ = box.min.z;
    const qMaxX = box.max.x;
    const qMaxY = box.max.y;
    const qMaxZ = box.max.z;
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 1);
      nodeStack[stackPtr++] = 0;
      while (stackPtr > base) {
        const n = nodeStack[--stackPtr];
        const no = n * 6;
        if (
          qMaxX < bounds[no] ||
          qMinX > bounds[no + 3] ||
          qMaxY < bounds[no + 1] ||
          qMinY > bounds[no + 4] ||
          qMaxZ < bounds[no + 2] ||
          qMinZ > bounds[no + 5]
        ) {
          continue;
        }
        const count = primCount[n];
        if (count > 0) {
          const first = firstOrRight[n];
          for (let i = 0; i < count; i++) {
            if (visitor(primIndices[first + i]) === false) {
              return;
            }
          }
        } else {
          ensureStackCapacity(stackPtr + 2);
          nodeStack[stackPtr++] = firstOrRight[n];
          nodeStack[stackPtr++] = n + 1;
        }
      }
    } finally {
      stackPtr = base;
    }
  }

  /**
   * Visits every primitive whose leaf AABB overlaps `sphere`.
   * Return `false` from `visitor` to stop traversal early.
   */
  querySphere(sphere: ReadonlySphere, visitor: (primitiveIndex: number) => boolean | void): void {
    if (this.numNodes === 0 || sphere.radius < 0) {
      return;
    }
    const cx = sphere.center.x;
    const cy = sphere.center.y;
    const cz = sphere.center.z;
    const rSq = sphere.radius * sphere.radius;
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 1);
      nodeStack[stackPtr++] = 0;
      while (stackPtr > base) {
        const n = nodeStack[--stackPtr];
        const no = n * 6;
        if (
          pointAABB3DDistSq(
            cx,
            cy,
            cz,
            bounds[no],
            bounds[no + 1],
            bounds[no + 2],
            bounds[no + 3],
            bounds[no + 4],
            bounds[no + 5],
          ) > rSq
        ) {
          continue;
        }
        const count = primCount[n];
        if (count > 0) {
          const first = firstOrRight[n];
          for (let i = 0; i < count; i++) {
            if (visitor(primIndices[first + i]) === false) {
              return;
            }
          }
        } else {
          ensureStackCapacity(stackPtr + 2);
          nodeStack[stackPtr++] = firstOrRight[n];
          nodeStack[stackPtr++] = n + 1;
        }
      }
    } finally {
      stackPtr = base;
    }
  }

  /**
   * Visits every primitive whose leaf AABB intersects or lies inside `frustum` (6-plane conservative culling).
   * Subtrees completely contained inside all 6 frustum planes bypass plane testing for all descendants.
   * Return `false` from `visitor` to stop traversal early.
   */
  queryFrustum(
    frustum: ReadonlyFrustum,
    visitor: (primitiveIndex: number) => boolean | void,
  ): void {
    if (this.numNodes === 0) {
      return;
    }
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    const base = stackPtr;
    try {
      // Encode `(nodeIdx << 1) | fullyInsideBit` on nodeStack (safe up to 2^30 nodes)
      ensureStackCapacity(base + 1);
      nodeStack[stackPtr++] = 0;

      while (stackPtr > base) {
        const entry = nodeStack[--stackPtr];
        const n = entry >>> 1;
        let fullyInside = (entry & 1) === 1;

        if (!fullyInside) {
          const no = n * 6;
          const cls = classifyFrustumAABB3D(
            frustum,
            bounds[no],
            bounds[no + 1],
            bounds[no + 2],
            bounds[no + 3],
            bounds[no + 4],
            bounds[no + 5],
          );
          if (cls < 0) {
            continue;
          }
          if (cls > 0) {
            fullyInside = true;
          }
        }

        const count = primCount[n];
        if (count > 0) {
          const first = firstOrRight[n];
          for (let i = 0; i < count; i++) {
            if (visitor(primIndices[first + i]) === false) {
              return;
            }
          }
        } else {
          const insideBit = fullyInside ? 1 : 0;
          ensureStackCapacity(stackPtr + 2);
          nodeStack[stackPtr++] = (firstOrRight[n] << 1) | insideBit;
          nodeStack[stackPtr++] = ((n + 1) << 1) | insideBit;
        }
      }
    } finally {
      stackPtr = base;
    }
  }

  /**
   * Generic zero-allocation volume query: descends into nodes for which `testBounds` returns `true`
   * and invokes `visitor` for each primitive in matching leaves.
   * Return `false` from `visitor` to stop traversal early.
   */
  queryBounds(
    testBounds: (
      minX: number,
      minY: number,
      minZ: number,
      maxX: number,
      maxY: number,
      maxZ: number,
    ) => boolean,
    visitor: (primitiveIndex: number) => boolean | void,
  ): void {
    if (this.numNodes === 0) {
      return;
    }
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 1);
      nodeStack[stackPtr++] = 0;
      while (stackPtr > base) {
        const n = nodeStack[--stackPtr];
        const no = n * 6;
        if (
          !testBounds(
            bounds[no],
            bounds[no + 1],
            bounds[no + 2],
            bounds[no + 3],
            bounds[no + 4],
            bounds[no + 5],
          )
        ) {
          continue;
        }
        const count = primCount[n];
        if (count > 0) {
          const first = firstOrRight[n];
          for (let i = 0; i < count; i++) {
            if (visitor(primIndices[first + i]) === false) {
              return;
            }
          }
        } else {
          ensureStackCapacity(stackPtr + 2);
          nodeStack[stackPtr++] = firstOrRight[n];
          nodeStack[stackPtr++] = n + 1;
        }
      }
    } finally {
      stackPtr = base;
    }
  }

  /**
   * Visits every primitive whose leaf AABB is intersected by `ray` for `t in [0, maxT]`
   * in front-to-back child order.
   * Return `false` from `visitor` to stop traversal early.
   */
  queryRay(
    ray: ReadonlyRay3D,
    visitor: (primitiveIndex: number) => boolean | void,
    maxT = Infinity,
  ): void {
    this.queryLinear(
      ray.origin.x,
      ray.origin.y,
      ray.origin.z,
      ray.direction.x,
      ray.direction.y,
      ray.direction.z,
      maxT,
      visitor,
    );
  }

  /**
   * Visits every primitive whose leaf AABB is intersected by `segment` in front-to-back child order.
   * Return `false` from `visitor` to stop traversal early.
   */
  querySegment(
    segment: ReadonlySegment3D,
    visitor: (primitiveIndex: number) => boolean | void,
  ): void {
    this.queryLinear(
      segment.start.x,
      segment.start.y,
      segment.start.z,
      segment.end.x - segment.start.x,
      segment.end.y - segment.start.y,
      segment.end.z - segment.start.z,
      1,
      visitor,
    );
  }

  /**
   * Finds the closest ray hit in `[0, maxT]` by invoking `intersectPrimitive(primitiveIndex, bestT)`.
   *
   * `intersectPrimitive` should return the hit parameter `t` in `[0, bestT]` on hit, or a negative
   * value / `Infinity` (any value `< 0` or `> bestT`) on miss. As closer hits are found, `bestT`
   * tightens immediately and farther BVH branches are pruned.
   *
   * Writes the winning `{ primitiveIndex, t }` into `out` and returns it, or returns `null` on miss.
   */
  raycast(
    ray: ReadonlyRay3D,
    intersectPrimitive: (primitiveIndex: number, maxT: number) => number,
    maxT = Infinity,
    out = new BVHRayHit(),
  ): BVHRayHit | null {
    return this.raycastLinear(
      ray.origin.x,
      ray.origin.y,
      ray.origin.z,
      ray.direction.x,
      ray.direction.y,
      ray.direction.z,
      maxT,
      intersectPrimitive,
      out,
    );
  }

  /**
   * Shadow-ray / visibility query: returns `true` as soon as `testPrimitive(primitiveIndex, maxT)`
   * returns `true` for any primitive intersected along `ray` within `[0, maxT]`.
   */
  raycastAny(
    ray: ReadonlyRay3D,
    testPrimitive: (primitiveIndex: number, maxT: number) => boolean,
    maxT = Infinity,
  ): boolean {
    return this.raycastAnyLinear(
      ray.origin.x,
      ray.origin.y,
      ray.origin.z,
      ray.direction.x,
      ray.direction.y,
      ray.direction.z,
      maxT,
      testPrimitive,
    );
  }

  /**
   * Finds the closest hit along `segment` (`t in [0, 1]`) using `intersectPrimitive(primitiveIndex, bestT)`.
   * Writes the winning `{ primitiveIndex, t }` into `out` and returns it, or returns `null` on miss.
   */
  segmentcast(
    segment: ReadonlySegment3D,
    intersectPrimitive: (primitiveIndex: number, maxT: number) => number,
    out = new BVHRayHit(),
  ): BVHRayHit | null {
    return this.raycastLinear(
      segment.start.x,
      segment.start.y,
      segment.start.z,
      segment.end.x - segment.start.x,
      segment.end.y - segment.start.y,
      segment.end.z - segment.start.z,
      1,
      intersectPrimitive,
      out,
    );
  }

  /**
   * Visibility query along `segment` (`t in [0, 1]`): returns `true` as soon as
   * `testPrimitive(primitiveIndex, 1)` returns `true`.
   */
  segmentcastAny(
    segment: ReadonlySegment3D,
    testPrimitive: (primitiveIndex: number, maxT: number) => boolean,
  ): boolean {
    return this.raycastAnyLinear(
      segment.start.x,
      segment.start.y,
      segment.start.z,
      segment.end.x - segment.start.x,
      segment.end.y - segment.start.y,
      segment.end.z - segment.start.z,
      1,
      testPrimitive,
    );
  }

  /**
   * Finds the closest primitive to `point` within `maxDistSq` using distance-ordered branch-and-bound traversal.
   *
   * `distanceSqToPrimitive(primitiveIndex, bestDistSq)` should return the squared Euclidean distance
   * from `point` to the primitive (or a value `> bestDistSq` if pruned).
   * Writes `{ primitiveIndex, distanceSq }` into `out` and returns it, or returns `null` if none within `maxDistSq`.
   */
  closest(
    point: ReadonlyVec3,
    distanceSqToPrimitive: (primitiveIndex: number, bestDistSq: number) => number,
    maxDistSq = Infinity,
    out = new BVHClosestHit(),
  ): BVHClosestHit | null {
    if (this.numNodes === 0 || maxDistSq < 0) {
      return null;
    }
    const px = point.x;
    const py = point.y;
    const pz = point.z;
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    const rootDistSq = pointAABB3DDistSq(
      px,
      py,
      pz,
      bounds[0],
      bounds[1],
      bounds[2],
      bounds[3],
      bounds[4],
      bounds[5],
    );
    if (rootDistSq > maxDistSq) {
      return null;
    }

    let bestDistSq = maxDistSq;
    let bestPrim = -1;

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 1);
      nodeStack[stackPtr] = 0;
      distStack[stackPtr] = rootDistSq;
      stackPtr++;

      while (stackPtr > base) {
        stackPtr--;
        const nodeDistSq = distStack[stackPtr];
        if (nodeDistSq > bestDistSq || (bestPrim >= 0 && nodeDistSq >= bestDistSq)) {
          continue;
        }
        const n = nodeStack[stackPtr];
        const count = primCount[n];
        if (count > 0) {
          const first = firstOrRight[n];
          for (let i = 0; i < count; i++) {
            const pIdx = primIndices[first + i];
            const dSq = distanceSqToPrimitive(pIdx, bestDistSq);
            if (dSq >= 0 && (dSq < bestDistSq || (bestPrim < 0 && dSq <= bestDistSq))) {
              bestDistSq = dSq;
              bestPrim = pIdx;
            }
          }
        } else {
          const left = n + 1;
          const right = firstOrRight[n];
          const lo = left * 6;
          const ro = right * 6;
          const dLeft = pointAABB3DDistSq(
            px,
            py,
            pz,
            bounds[lo],
            bounds[lo + 1],
            bounds[lo + 2],
            bounds[lo + 3],
            bounds[lo + 4],
            bounds[lo + 5],
          );
          const dRight = pointAABB3DDistSq(
            px,
            py,
            pz,
            bounds[ro],
            bounds[ro + 1],
            bounds[ro + 2],
            bounds[ro + 3],
            bounds[ro + 4],
            bounds[ro + 5],
          );
          const hitLeft = dLeft <= bestDistSq && (bestPrim < 0 || dLeft < bestDistSq);
          const hitRight = dRight <= bestDistSq && (bestPrim < 0 || dRight < bestDistSq);
          if (hitLeft && hitRight) {
            ensureStackCapacity(stackPtr + 2);
            if (dLeft <= dRight) {
              nodeStack[stackPtr] = right;
              distStack[stackPtr] = dRight;
              stackPtr++;
              nodeStack[stackPtr] = left;
              distStack[stackPtr] = dLeft;
              stackPtr++;
            } else {
              nodeStack[stackPtr] = left;
              distStack[stackPtr] = dLeft;
              stackPtr++;
              nodeStack[stackPtr] = right;
              distStack[stackPtr] = dRight;
              stackPtr++;
            }
          } else if (hitLeft) {
            ensureStackCapacity(stackPtr + 1);
            nodeStack[stackPtr] = left;
            distStack[stackPtr] = dLeft;
            stackPtr++;
          } else if (hitRight) {
            ensureStackCapacity(stackPtr + 1);
            nodeStack[stackPtr] = right;
            distStack[stackPtr] = dRight;
            stackPtr++;
          }
        }
      }
    } finally {
      stackPtr = base;
    }

    if (bestPrim < 0) {
      return null;
    }
    out.primitiveIndex = bestPrim;
    out.distanceSq = bestDistSq;
    return out;
  }

  /**
   * Dual-tree overlap query between `this` and `other`: invokes `visitor(indexA, indexB)` for every
   * primitive pair whose leaf AABBs overlap.
   * Return `false` from `visitor` to stop traversal early.
   */
  queryBVH(other: BVH3D, visitor: (indexA: number, indexB: number) => boolean | void): void {
    if (this.numNodes === 0 || other.numNodes === 0) {
      return;
    }
    const boundsA = this.bounds;
    const firstOrRightA = this.firstOrRight;
    const primCountA = this.primCount;
    const primIndicesA = this.primitiveIndices;

    const boundsB = other.bounds;
    const firstOrRightB = other.firstOrRight;
    const primCountB = other.primCount;
    const primIndicesB = other.primitiveIndices;

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 2);
      nodeStack[stackPtr++] = 0;
      nodeStack[stackPtr++] = 0;

      while (stackPtr > base) {
        const b = nodeStack[--stackPtr];
        const a = nodeStack[--stackPtr];
        const ao = a * 6;
        const bo = b * 6;
        if (
          boundsA[ao + 3] < boundsB[bo] ||
          boundsA[ao] > boundsB[bo + 3] ||
          boundsA[ao + 4] < boundsB[bo + 1] ||
          boundsA[ao + 1] > boundsB[bo + 4] ||
          boundsA[ao + 5] < boundsB[bo + 2] ||
          boundsA[ao + 2] > boundsB[bo + 5]
        ) {
          continue;
        }

        const countA = primCountA[a];
        const countB = primCountB[b];
        if (countA > 0 && countB > 0) {
          const firstA = firstOrRightA[a];
          const firstB = firstOrRightB[b];
          for (let i = 0; i < countA; i++) {
            const pA = primIndicesA[firstA + i];
            for (let j = 0; j < countB; j++) {
              if (visitor(pA, primIndicesB[firstB + j]) === false) {
                return;
              }
            }
          }
        } else if (countA > 0) {
          ensureStackCapacity(stackPtr + 4);
          nodeStack[stackPtr++] = a;
          nodeStack[stackPtr++] = firstOrRightB[b];
          nodeStack[stackPtr++] = a;
          nodeStack[stackPtr++] = b + 1;
        } else if (countB > 0) {
          ensureStackCapacity(stackPtr + 4);
          nodeStack[stackPtr++] = firstOrRightA[a];
          nodeStack[stackPtr++] = b;
          nodeStack[stackPtr++] = a + 1;
          nodeStack[stackPtr++] = b;
        } else {
          const areaA = halfSurfaceArea3D(
            boundsA[ao],
            boundsA[ao + 1],
            boundsA[ao + 2],
            boundsA[ao + 3],
            boundsA[ao + 4],
            boundsA[ao + 5],
          );
          const areaB = halfSurfaceArea3D(
            boundsB[bo],
            boundsB[bo + 1],
            boundsB[bo + 2],
            boundsB[bo + 3],
            boundsB[bo + 4],
            boundsB[bo + 5],
          );
          ensureStackCapacity(stackPtr + 4);
          if (areaA >= areaB) {
            nodeStack[stackPtr++] = firstOrRightA[a];
            nodeStack[stackPtr++] = b;
            nodeStack[stackPtr++] = a + 1;
            nodeStack[stackPtr++] = b;
          } else {
            nodeStack[stackPtr++] = a;
            nodeStack[stackPtr++] = firstOrRightB[b];
            nodeStack[stackPtr++] = a;
            nodeStack[stackPtr++] = b + 1;
          }
        }
      }
    } finally {
      stackPtr = base;
    }
  }

  /**
   * Pre-order traversal over all BVH nodes for custom queries or debug visualization.
   * Return `false` from `visitor` to prune the current node's subtree.
   *
   * Note: `nodeBounds` is reused across visitor invocations; copy it if you need to retain it.
   */
  traverse(
    visitor: (
      nodeBounds: ReadonlyAABB3D,
      isLeaf: boolean,
      depth: number,
      primitiveIndices: Uint32Array,
      first: number,
      count: number,
    ) => boolean | void,
  ): void {
    if (this.numNodes === 0) {
      return;
    }
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;
    const box = new AABB3D();

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 2);
      nodeStack[stackPtr++] = 0;
      nodeStack[stackPtr++] = 0;

      while (stackPtr > base) {
        const depth = nodeStack[--stackPtr];
        const n = nodeStack[--stackPtr];
        const no = n * 6;
        box.min.set(bounds[no], bounds[no + 1], bounds[no + 2]);
        box.max.set(bounds[no + 3], bounds[no + 4], bounds[no + 5]);
        const count = primCount[n];
        const isLeaf = count > 0;
        const cont = visitor(box, isLeaf, depth, primIndices, isLeaf ? firstOrRight[n] : 0, count);
        if (!isLeaf && cont !== false) {
          ensureStackCapacity(stackPtr + 4);
          nodeStack[stackPtr++] = firstOrRight[n];
          nodeStack[stackPtr++] = depth + 1;
          nodeStack[stackPtr++] = n + 1;
          nodeStack[stackPtr++] = depth + 1;
        }
      }
    } finally {
      stackPtr = base;
    }
  }

  toString(): string {
    return `BVH3D(primitives: ${this.numPrimitives}, nodes: ${this.numNodes}, leaves: ${this.numLeaves}, maxDepth: ${this.treeMaxDepth})`;
  }

  //////// Internal linear traversal helpers (also callable with raw coords by TriangleMesh / Intersect3D)

  /** @internal */
  queryLinear(
    ox: number,
    oy: number,
    oz: number,
    dx: number,
    dy: number,
    dz: number,
    maxT: number,
    visitor: (primitiveIndex: number) => boolean | void,
  ): void {
    if (this.numNodes === 0 || maxT < 0) {
      return;
    }
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    const rootT = rayAABB3D(
      ox,
      oy,
      oz,
      dx,
      dy,
      dz,
      maxT,
      bounds[0],
      bounds[1],
      bounds[2],
      bounds[3],
      bounds[4],
      bounds[5],
    );
    if (rootT > maxT) {
      return;
    }

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 1);
      nodeStack[stackPtr++] = 0;

      while (stackPtr > base) {
        const n = nodeStack[--stackPtr];
        const count = primCount[n];
        if (count > 0) {
          const first = firstOrRight[n];
          for (let i = 0; i < count; i++) {
            if (visitor(primIndices[first + i]) === false) {
              return;
            }
          }
        } else {
          const left = n + 1;
          const right = firstOrRight[n];
          const lo = left * 6;
          const ro = right * 6;
          const tLeft = rayAABB3D(
            ox,
            oy,
            oz,
            dx,
            dy,
            dz,
            maxT,
            bounds[lo],
            bounds[lo + 1],
            bounds[lo + 2],
            bounds[lo + 3],
            bounds[lo + 4],
            bounds[lo + 5],
          );
          const tRight = rayAABB3D(
            ox,
            oy,
            oz,
            dx,
            dy,
            dz,
            maxT,
            bounds[ro],
            bounds[ro + 1],
            bounds[ro + 2],
            bounds[ro + 3],
            bounds[ro + 4],
            bounds[ro + 5],
          );
          const hitLeft = tLeft <= maxT;
          const hitRight = tRight <= maxT;
          if (hitLeft && hitRight) {
            ensureStackCapacity(stackPtr + 2);
            if (tLeft <= tRight) {
              nodeStack[stackPtr++] = right;
              nodeStack[stackPtr++] = left;
            } else {
              nodeStack[stackPtr++] = left;
              nodeStack[stackPtr++] = right;
            }
          } else if (hitLeft) {
            ensureStackCapacity(stackPtr + 1);
            nodeStack[stackPtr++] = left;
          } else if (hitRight) {
            ensureStackCapacity(stackPtr + 1);
            nodeStack[stackPtr++] = right;
          }
        }
      }
    } finally {
      stackPtr = base;
    }
  }

  /** @internal */
  raycastLinear(
    ox: number,
    oy: number,
    oz: number,
    dx: number,
    dy: number,
    dz: number,
    maxT: number,
    intersectPrimitive: (primitiveIndex: number, maxT: number) => number,
    out: BVHRayHit,
  ): BVHRayHit | null {
    if (this.numNodes === 0 || maxT < 0) {
      return null;
    }
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    const rootT = rayAABB3D(
      ox,
      oy,
      oz,
      dx,
      dy,
      dz,
      maxT,
      bounds[0],
      bounds[1],
      bounds[2],
      bounds[3],
      bounds[4],
      bounds[5],
    );
    if (rootT > maxT) {
      return null;
    }

    let bestT = maxT;
    let bestPrim = -1;

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 1);
      nodeStack[stackPtr] = 0;
      distStack[stackPtr] = rootT;
      stackPtr++;

      while (stackPtr > base) {
        stackPtr--;
        const nodeT = distStack[stackPtr];
        if (nodeT > bestT) {
          continue;
        }
        const n = nodeStack[stackPtr];
        const count = primCount[n];
        if (count > 0) {
          const first = firstOrRight[n];
          for (let i = 0; i < count; i++) {
            const pIdx = primIndices[first + i];
            const t = intersectPrimitive(pIdx, bestT);
            if (t >= 0 && (t < bestT || (bestPrim < 0 && t <= bestT))) {
              bestT = t;
              bestPrim = pIdx;
            }
          }
        } else {
          const left = n + 1;
          const right = firstOrRight[n];
          const lo = left * 6;
          const ro = right * 6;
          const tLeft = rayAABB3D(
            ox,
            oy,
            oz,
            dx,
            dy,
            dz,
            bestT,
            bounds[lo],
            bounds[lo + 1],
            bounds[lo + 2],
            bounds[lo + 3],
            bounds[lo + 4],
            bounds[lo + 5],
          );
          const tRight = rayAABB3D(
            ox,
            oy,
            oz,
            dx,
            dy,
            dz,
            bestT,
            bounds[ro],
            bounds[ro + 1],
            bounds[ro + 2],
            bounds[ro + 3],
            bounds[ro + 4],
            bounds[ro + 5],
          );
          const hitLeft = tLeft <= bestT;
          const hitRight = tRight <= bestT;
          if (hitLeft && hitRight) {
            ensureStackCapacity(stackPtr + 2);
            if (tLeft <= tRight) {
              nodeStack[stackPtr] = right;
              distStack[stackPtr] = tRight;
              stackPtr++;
              nodeStack[stackPtr] = left;
              distStack[stackPtr] = tLeft;
              stackPtr++;
            } else {
              nodeStack[stackPtr] = left;
              distStack[stackPtr] = tLeft;
              stackPtr++;
              nodeStack[stackPtr] = right;
              distStack[stackPtr] = tRight;
              stackPtr++;
            }
          } else if (hitLeft) {
            ensureStackCapacity(stackPtr + 1);
            nodeStack[stackPtr] = left;
            distStack[stackPtr] = tLeft;
            stackPtr++;
          } else if (hitRight) {
            ensureStackCapacity(stackPtr + 1);
            nodeStack[stackPtr] = right;
            distStack[stackPtr] = tRight;
            stackPtr++;
          }
        }
      }
    } finally {
      stackPtr = base;
    }

    if (bestPrim < 0) {
      return null;
    }
    out.primitiveIndex = bestPrim;
    out.t = bestT;
    return out;
  }

  private raycastAnyLinear(
    ox: number,
    oy: number,
    oz: number,
    dx: number,
    dy: number,
    dz: number,
    maxT: number,
    testPrimitive: (primitiveIndex: number, maxT: number) => boolean,
  ): boolean {
    if (this.numNodes === 0 || maxT < 0) {
      return false;
    }
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    if (
      rayAABB3D(
        ox,
        oy,
        oz,
        dx,
        dy,
        dz,
        maxT,
        bounds[0],
        bounds[1],
        bounds[2],
        bounds[3],
        bounds[4],
        bounds[5],
      ) > maxT
    ) {
      return false;
    }

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 1);
      nodeStack[stackPtr++] = 0;

      while (stackPtr > base) {
        const n = nodeStack[--stackPtr];
        const count = primCount[n];
        if (count > 0) {
          const first = firstOrRight[n];
          for (let i = 0; i < count; i++) {
            if (testPrimitive(primIndices[first + i], maxT)) {
              return true;
            }
          }
        } else {
          const left = n + 1;
          const right = firstOrRight[n];
          const lo = left * 6;
          const ro = right * 6;
          const tLeft = rayAABB3D(
            ox,
            oy,
            oz,
            dx,
            dy,
            dz,
            maxT,
            bounds[lo],
            bounds[lo + 1],
            bounds[lo + 2],
            bounds[lo + 3],
            bounds[lo + 4],
            bounds[lo + 5],
          );
          const tRight = rayAABB3D(
            ox,
            oy,
            oz,
            dx,
            dy,
            dz,
            maxT,
            bounds[ro],
            bounds[ro + 1],
            bounds[ro + 2],
            bounds[ro + 3],
            bounds[ro + 4],
            bounds[ro + 5],
          );
          const hitLeft = tLeft <= maxT;
          const hitRight = tRight <= maxT;
          if (hitLeft && hitRight) {
            ensureStackCapacity(stackPtr + 2);
            if (tLeft <= tRight) {
              nodeStack[stackPtr++] = right;
              nodeStack[stackPtr++] = left;
            } else {
              nodeStack[stackPtr++] = left;
              nodeStack[stackPtr++] = right;
            }
          } else if (hitLeft) {
            ensureStackCapacity(stackPtr + 1);
            nodeStack[stackPtr++] = left;
          } else if (hitRight) {
            ensureStackCapacity(stackPtr + 1);
            nodeStack[stackPtr++] = right;
          }
        }
      }
    } finally {
      stackPtr = base;
    }
    return false;
  }

  //////// Static Constructors

  /** Builds a new `BVH3D` from an array of 3D axis-aligned bounding boxes. */
  static fromAABBs(boxes: ArrayLike<ReadonlyAABB3D>, options?: BVHBuildOptions): BVH3D {
    return new BVH3D().buildFromAABBs(boxes, options);
  }

  /** Builds a new `BVH3D` from an array of 3D triangles. */
  static fromTriangles(triangles: ArrayLike<ReadonlyTriangle3D>, options?: BVHBuildOptions): BVH3D {
    return new BVH3D().buildFromTriangles(triangles, options);
  }

  /** Builds a new `BVH3D` directly from a `TriangleMesh`. */
  static fromTriangleMesh(mesh: ReadonlyTriangleMesh, options?: BVHBuildOptions): BVH3D {
    return new BVH3D().buildFromTriangleMesh(mesh, options);
  }

  /** Builds a new `BVH3D` from tightly packed flat bounds `[minX, minY, minZ, maxX, maxY, maxZ, ...]` (stride 6). */
  static fromFlatBounds(
    bounds: ArrayLike<number>,
    count?: number,
    options?: BVHBuildOptions,
  ): BVH3D {
    return new BVH3D().buildFromFlatBounds(bounds, count, options);
  }
}

function partitionByAxis3D(
  primIndices: Uint32Array,
  centroids: Float64Array,
  start: number,
  end: number,
  axis: number,
  splitPos: number,
): number {
  let i = start;
  let j = end - 1;
  while (i <= j) {
    if (centroids[primIndices[i] * 3 + axis] < splitPos) {
      i++;
    } else {
      const tmp = primIndices[i];
      primIndices[i] = primIndices[j];
      primIndices[j] = tmp;
      j--;
    }
  }
  return i;
}
