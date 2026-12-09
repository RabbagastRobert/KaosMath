import type { ReadonlyAABB2D } from "../geometry/2d/AABB2D.js";
import { AABB2D } from "../geometry/2d/AABB2D.js";
import type { ReadonlyCircle } from "../geometry/2d/Circle.js";
import type { ReadonlyRay2D } from "../geometry/2d/Ray2D.js";
import type { ReadonlySegment2D } from "../geometry/2d/Segment2D.js";
import type { ReadonlyTriangle2D } from "../geometry/2d/Triangle2D.js";
import type { ReadonlyVec2 } from "../linear/Vec2.js";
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

function rayAABB2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  minX: number,
  minY: number,
  maxX: number,
  maxY: number,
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

  return tMin;
}

function pointAABB2DDistSq(
  px: number,
  py: number,
  minX: number,
  minY: number,
  maxX: number,
  maxY: number,
): number {
  const dx = px < minX ? minX - px : px > maxX ? px - maxX : 0;
  const dy = py < minY ? minY - py : py > maxY ? py - maxY : 0;
  return dx * dx + dy * dy;
}

function halfPerimeter2D(minX: number, minY: number, maxX: number, maxY: number): number {
  const wx = maxX - minX;
  const wy = maxY - minY;
  return (wx > 0 ? wx : 0) + (wy > 0 ? wy : 0);
}

/**
 * Static 2D Bounding Volume Hierarchy (`BVH2D`) backed by flat cache-friendly TypedArrays.
 *
 * Uses binned SAH (Surface Area / Perimeter Heuristic) or spatial midpoint construction
 * and DFS pre-order node layout for zero-allocation spatial queries:
 * point/AABB/circle/custom-bounds overlap, front-to-back raycast/segmentcast, closest-primitive,
 * and dual-tree BVH-vs-BVH overlap.
 */
export class BVH2D {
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
  getBounds(out = new AABB2D()): AABB2D {
    if (this.numNodes === 0) {
      return out.makeEmpty();
    }
    out.min.set(this.bounds[0], this.bounds[1]);
    out.max.set(this.bounds[2], this.bounds[3]);
    return out;
  }

  //////// Construction & Refitting

  /** Builds this BVH from an array of 2D axis-aligned bounding boxes. */
  buildFromAABBs(boxes: ArrayLike<ReadonlyAABB2D>, options?: BVHBuildOptions): this {
    const n = boxes.length;
    if (n === 0) {
      return this.clear();
    }
    const flat = new Float64Array(n * 4);
    for (let i = 0; i < n; i++) {
      const b = boxes[i];
      const o = i * 4;
      flat[o] = b.min.x;
      flat[o + 1] = b.min.y;
      flat[o + 2] = b.max.x;
      flat[o + 3] = b.max.y;
    }
    return this.buildFromFlatBounds(flat, n, options);
  }

  /** Builds this BVH from an array of 2D line segments. */
  buildFromSegments(segments: ArrayLike<ReadonlySegment2D>, options?: BVHBuildOptions): this {
    const n = segments.length;
    if (n === 0) {
      return this.clear();
    }
    const flat = new Float64Array(n * 4);
    for (let i = 0; i < n; i++) {
      const s = segments[i];
      const o = i * 4;
      const sx = s.start.x;
      const sy = s.start.y;
      const ex = s.end.x;
      const ey = s.end.y;
      flat[o] = sx < ex ? sx : ex;
      flat[o + 1] = sy < ey ? sy : ey;
      flat[o + 2] = sx > ex ? sx : ex;
      flat[o + 3] = sy > ey ? sy : ey;
    }
    return this.buildFromFlatBounds(flat, n, options);
  }

  /** Builds this BVH from an array of 2D triangles. */
  buildFromTriangles(triangles: ArrayLike<ReadonlyTriangle2D>, options?: BVHBuildOptions): this {
    const n = triangles.length;
    if (n === 0) {
      return this.clear();
    }
    const flat = new Float64Array(n * 4);
    for (let i = 0; i < n; i++) {
      const t = triangles[i];
      const o = i * 4;
      flat[o] = Math.min(t.a.x, t.b.x, t.c.x);
      flat[o + 1] = Math.min(t.a.y, t.b.y, t.c.y);
      flat[o + 2] = Math.max(t.a.x, t.b.x, t.c.x);
      flat[o + 3] = Math.max(t.a.y, t.b.y, t.c.y);
    }
    return this.buildFromFlatBounds(flat, n, options);
  }

  /**
   * Builds this BVH from tightly packed flat bounds `[minX, minY, maxX, maxY, ...]` (stride 4).
   * Empty or non-finite boxes (`minX > maxX || minY > maxY`) are skipped while preserving
   * original primitive indices for all valid boxes.
   */
  buildFromFlatBounds(bounds: ArrayLike<number>, count?: number, options?: BVHBuildOptions): this {
    const totalCount =
      count === undefined
        ? Math.floor(bounds.length / 4)
        : Math.min(count, Math.floor(bounds.length / 4));
    if (totalCount <= 0) {
      return this.clear();
    }

    const maxLeafSize = Math.max(1, Math.floor(options?.maxLeafSize ?? DEFAULT_MAX_LEAF_SIZE));
    const strategy: BVHBuildStrategy = options?.strategy ?? "sah";
    const sahBins = Math.max(2, Math.min(64, Math.floor(options?.sahBins ?? DEFAULT_SAH_BINS)));

    // Filter valid finite non-empty primitives while keeping original indices
    const primIndicesTmp = new Uint32Array(totalCount);
    const centroids = new Float64Array(totalCount * 2);
    let validCount = 0;

    for (let i = 0; i < totalCount; i++) {
      const o = i * 4;
      const minX = bounds[o];
      const minY = bounds[o + 1];
      const maxX = bounds[o + 2];
      const maxY = bounds[o + 3];
      if (
        minX <= maxX &&
        minY <= maxY &&
        Number.isFinite(minX) &&
        Number.isFinite(minY) &&
        Number.isFinite(maxX) &&
        Number.isFinite(maxY)
      ) {
        primIndicesTmp[validCount] = i;
        centroids[i * 2] = (minX + maxX) * 0.5;
        centroids[i * 2 + 1] = (minY + maxY) * 0.5;
        validCount++;
      }
    }

    if (validCount === 0) {
      return this.clear();
    }

    const primIndices =
      validCount === totalCount ? primIndicesTmp : primIndicesTmp.subarray(0, validCount);
    const maxNodes = Math.max(1, validCount * 2 - 1);
    const nodeBounds = new Float64Array(maxNodes * 4);
    const nodeFirstOrRight = new Int32Array(maxNodes);
    const nodePrimCount = new Int32Array(maxNodes);

    // Scratch arrays for binned SAH
    const binCounts = new Int32Array(sahBins);
    const binMinX = new Float64Array(sahBins);
    const binMinY = new Float64Array(sahBins);
    const binMaxX = new Float64Array(sahBins);
    const binMaxY = new Float64Array(sahBins);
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

      // Compute node AABB and centroid AABB
      let minX = Infinity;
      let minY = Infinity;
      let maxX = -Infinity;
      let maxY = -Infinity;
      let cMinX = Infinity;
      let cMinY = Infinity;
      let cMaxX = -Infinity;
      let cMaxY = -Infinity;

      for (let i = start; i < end; i++) {
        const p = primIndices[i];
        const bo = p * 4;
        const bMinX = bounds[bo];
        const bMinY = bounds[bo + 1];
        const bMaxX = bounds[bo + 2];
        const bMaxY = bounds[bo + 3];
        if (bMinX < minX) minX = bMinX;
        if (bMinY < minY) minY = bMinY;
        if (bMaxX > maxX) maxX = bMaxX;
        if (bMaxY > maxY) maxY = bMaxY;

        const cx = centroids[p * 2];
        const cy = centroids[p * 2 + 1];
        if (cx < cMinX) cMinX = cx;
        if (cy < cMinY) cMinY = cy;
        if (cx > cMaxX) cMaxX = cx;
        if (cy > cMaxY) cMaxY = cy;
      }

      const nbo = nodeIdx * 4;
      nodeBounds[nbo] = minX;
      nodeBounds[nbo + 1] = minY;
      nodeBounds[nbo + 2] = maxX;
      nodeBounds[nbo + 3] = maxY;

      const primCount = end - start;
      if (primCount <= maxLeafSize || depth >= MAX_TREE_DEPTH) {
        nodeFirstOrRight[nodeIdx] = start;
        nodePrimCount[nodeIdx] = primCount;
        leafCount++;
        return nodeIdx;
      }

      const extX = cMaxX - cMinX;
      const extY = cMaxY - cMinY;
      let mid = -1;

      if (extX <= 0 && extY <= 0) {
        // All centroids coincide: split evenly to keep leaf sizes bounded
        mid = start + (primCount >> 1);
      } else if (strategy === "midpoint") {
        const axis = extX >= extY ? 0 : 1;
        const splitPos = axis === 0 ? (cMinX + cMaxX) * 0.5 : (cMinY + cMaxY) * 0.5;
        mid = partitionByAxis(primIndices, centroids, start, end, axis, splitPos);
        if (mid === start || mid === end) {
          mid = start + (primCount >> 1);
        }
      } else {
        // Binned SAH across both axes
        let bestAxis = -1;
        let bestSplitPos = 0;
        let bestCost = Infinity;

        for (let axis = 0; axis < 2; axis++) {
          const cMin = axis === 0 ? cMinX : cMinY;
          const ext = axis === 0 ? extX : extY;
          if (ext <= 0) {
            continue;
          }

          for (let b = 0; b < sahBins; b++) {
            binCounts[b] = 0;
            binMinX[b] = Infinity;
            binMinY[b] = Infinity;
            binMaxX[b] = -Infinity;
            binMaxY[b] = -Infinity;
          }

          const scale = sahBins / ext;
          for (let i = start; i < end; i++) {
            const p = primIndices[i];
            const c = centroids[p * 2 + axis];
            let bin = Math.floor((c - cMin) * scale);
            if (bin >= sahBins) bin = sahBins - 1;
            else if (bin < 0) bin = 0;

            binCounts[bin]++;
            const bo = p * 4;
            if (bounds[bo] < binMinX[bin]) binMinX[bin] = bounds[bo];
            if (bounds[bo + 1] < binMinY[bin]) binMinY[bin] = bounds[bo + 1];
            if (bounds[bo + 2] > binMaxX[bin]) binMaxX[bin] = bounds[bo + 2];
            if (bounds[bo + 3] > binMaxY[bin]) binMaxY[bin] = bounds[bo + 3];
          }

          // Right-to-left suffix sweep
          let rMinX = Infinity;
          let rMinY = Infinity;
          let rMaxX = -Infinity;
          let rMaxY = -Infinity;
          let rCount = 0;
          for (let b = sahBins - 1; b > 0; b--) {
            if (binCounts[b] > 0) {
              if (binMinX[b] < rMinX) rMinX = binMinX[b];
              if (binMinY[b] < rMinY) rMinY = binMinY[b];
              if (binMaxX[b] > rMaxX) rMaxX = binMaxX[b];
              if (binMaxY[b] > rMaxY) rMaxY = binMaxY[b];
              rCount += binCounts[b];
            }
            rightCount[b] = rCount;
            rightCost[b] = rCount > 0 ? rCount * halfPerimeter2D(rMinX, rMinY, rMaxX, rMaxY) : 0;
          }

          // Left-to-right prefix sweep evaluating split planes 1..sahBins-1
          let lMinX = Infinity;
          let lMinY = Infinity;
          let lMaxX = -Infinity;
          let lMaxY = -Infinity;
          let lCount = 0;
          for (let b = 0; b < sahBins - 1; b++) {
            if (binCounts[b] > 0) {
              if (binMinX[b] < lMinX) lMinX = binMinX[b];
              if (binMinY[b] < lMinY) lMinY = binMinY[b];
              if (binMaxX[b] > lMaxX) lMaxX = binMaxX[b];
              if (binMaxY[b] > lMaxY) lMaxY = binMaxY[b];
              lCount += binCounts[b];
            }
            const rC = rightCount[b + 1];
            if (lCount === 0 || rC === 0) {
              continue;
            }
            const cost = lCount * halfPerimeter2D(lMinX, lMinY, lMaxX, lMaxY) + rightCost[b + 1];
            if (cost < bestCost) {
              bestCost = cost;
              bestAxis = axis;
              bestSplitPos = cMin + ((b + 1) * ext) / sahBins;
            }
          }
        }

        if (bestAxis >= 0) {
          mid = partitionByAxis(primIndices, centroids, start, end, bestAxis, bestSplitPos);
        }
        if (mid <= start || mid >= end) {
          const fallbackAxis = extX >= extY ? 0 : 1;
          const fallbackSplit = fallbackAxis === 0 ? (cMinX + cMaxX) * 0.5 : (cMinY + cMaxY) * 0.5;
          mid = partitionByAxis(primIndices, centroids, start, end, fallbackAxis, fallbackSplit);
          if (mid <= start || mid >= end) {
            mid = start + (primCount >> 1);
          }
        }
      }

      // Internal node: left child is nodeIdx + 1, right child stored in nodeFirstOrRight[nodeIdx]
      nodePrimCount[nodeIdx] = 0;
      buildNode(start, mid, depth + 1);
      const rightIdx = buildNode(mid, end, depth + 1);
      nodeFirstOrRight[nodeIdx] = rightIdx;
      return nodeIdx;
    };

    buildNode(0, validCount, 1);

    // Compact node arrays to exact allocated size
    this.bounds = nodeBounds.slice(0, allocatedNodes * 4);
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
   * Useful when primitives move slightly while keeping the same primitive count and indices.
   */
  refitFromAABBs(boxes: ArrayLike<ReadonlyAABB2D>): this {
    if (this.numNodes === 0) {
      return this;
    }
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    for (let n = this.numNodes - 1; n >= 0; n--) {
      const no = n * 4;
      const count = primCount[n];
      if (count > 0) {
        const first = firstOrRight[n];
        let minX = Infinity;
        let minY = Infinity;
        let maxX = -Infinity;
        let maxY = -Infinity;
        for (let i = 0; i < count; i++) {
          const b = boxes[primIndices[first + i]];
          if (b.min.x < minX) minX = b.min.x;
          if (b.min.y < minY) minY = b.min.y;
          if (b.max.x > maxX) maxX = b.max.x;
          if (b.max.y > maxY) maxY = b.max.y;
        }
        bounds[no] = minX;
        bounds[no + 1] = minY;
        bounds[no + 2] = maxX;
        bounds[no + 3] = maxY;
      } else {
        const lo = (n + 1) * 4;
        const ro = firstOrRight[n] * 4;
        bounds[no] = bounds[lo] < bounds[ro] ? bounds[lo] : bounds[ro];
        bounds[no + 1] = bounds[lo + 1] < bounds[ro + 1] ? bounds[lo + 1] : bounds[ro + 1];
        bounds[no + 2] = bounds[lo + 2] > bounds[ro + 2] ? bounds[lo + 2] : bounds[ro + 2];
        bounds[no + 3] = bounds[lo + 3] > bounds[ro + 3] ? bounds[lo + 3] : bounds[ro + 3];
      }
    }
    return this;
  }

  /**
   * Refits all node bounding boxes bottom-up from flat bounds `[minX, minY, maxX, maxY, ...]` (stride 4).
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
      const no = n * 4;
      const count = primCount[n];
      if (count > 0) {
        const first = firstOrRight[n];
        let minX = Infinity;
        let minY = Infinity;
        let maxX = -Infinity;
        let maxY = -Infinity;
        for (let i = 0; i < count; i++) {
          const bo = primIndices[first + i] * 4;
          const bMinX = flatBounds[bo];
          const bMinY = flatBounds[bo + 1];
          const bMaxX = flatBounds[bo + 2];
          const bMaxY = flatBounds[bo + 3];
          if (bMinX < minX) minX = bMinX;
          if (bMinY < minY) minY = bMinY;
          if (bMaxX > maxX) maxX = bMaxX;
          if (bMaxY > maxY) maxY = bMaxY;
        }
        bounds[no] = minX;
        bounds[no + 1] = minY;
        bounds[no + 2] = maxX;
        bounds[no + 3] = maxY;
      } else {
        const lo = (n + 1) * 4;
        const ro = firstOrRight[n] * 4;
        bounds[no] = bounds[lo] < bounds[ro] ? bounds[lo] : bounds[ro];
        bounds[no + 1] = bounds[lo + 1] < bounds[ro + 1] ? bounds[lo + 1] : bounds[ro + 1];
        bounds[no + 2] = bounds[lo + 2] > bounds[ro + 2] ? bounds[lo + 2] : bounds[ro + 2];
        bounds[no + 3] = bounds[lo + 3] > bounds[ro + 3] ? bounds[lo + 3] : bounds[ro + 3];
      }
    }
    return this;
  }

  //////// Spatial Queries

  /**
   * Visits every primitive whose leaf AABB contains `point`.
   * Return `false` from `visitor` to stop traversal early.
   */
  queryPoint(point: ReadonlyVec2, visitor: (primitiveIndex: number) => boolean | void): void {
    if (this.numNodes === 0) {
      return;
    }
    const px = point.x;
    const py = point.y;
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
        const no = n * 4;
        if (px < bounds[no] || px > bounds[no + 2] || py < bounds[no + 1] || py > bounds[no + 3]) {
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
  queryAABB(box: ReadonlyAABB2D, visitor: (primitiveIndex: number) => boolean | void): void {
    if (this.numNodes === 0 || box.min.x > box.max.x || box.min.y > box.max.y) {
      return;
    }
    const qMinX = box.min.x;
    const qMinY = box.min.y;
    const qMaxX = box.max.x;
    const qMaxY = box.max.y;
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
        const no = n * 4;
        if (
          qMaxX < bounds[no] ||
          qMinX > bounds[no + 2] ||
          qMaxY < bounds[no + 1] ||
          qMinY > bounds[no + 3]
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
   * Visits every primitive whose leaf AABB overlaps `circle`.
   * Return `false` from `visitor` to stop traversal early.
   */
  queryCircle(circle: ReadonlyCircle, visitor: (primitiveIndex: number) => boolean | void): void {
    if (this.numNodes === 0 || circle.radius < 0) {
      return;
    }
    const cx = circle.center.x;
    const cy = circle.center.y;
    const rSq = circle.radius * circle.radius;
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
        const no = n * 4;
        if (
          pointAABB2DDistSq(cx, cy, bounds[no], bounds[no + 1], bounds[no + 2], bounds[no + 3]) >
          rSq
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
   * Generic zero-allocation volume query: descends into nodes for which `testBounds` returns `true`
   * and invokes `visitor` for each primitive in matching leaves.
   * Return `false` from `visitor` to stop traversal early.
   */
  queryBounds(
    testBounds: (minX: number, minY: number, maxX: number, maxY: number) => boolean,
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
        const no = n * 4;
        if (!testBounds(bounds[no], bounds[no + 1], bounds[no + 2], bounds[no + 3])) {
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
    ray: ReadonlyRay2D,
    visitor: (primitiveIndex: number) => boolean | void,
    maxT = Infinity,
  ): void {
    this.queryLinear(ray.origin.x, ray.origin.y, ray.direction.x, ray.direction.y, maxT, visitor);
  }

  /**
   * Visits every primitive whose leaf AABB is intersected by `segment` in front-to-back child order.
   * Return `false` from `visitor` to stop traversal early.
   */
  querySegment(
    segment: ReadonlySegment2D,
    visitor: (primitiveIndex: number) => boolean | void,
  ): void {
    this.queryLinear(
      segment.start.x,
      segment.start.y,
      segment.end.x - segment.start.x,
      segment.end.y - segment.start.y,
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
    ray: ReadonlyRay2D,
    intersectPrimitive: (primitiveIndex: number, maxT: number) => number,
    maxT = Infinity,
    out = new BVHRayHit(),
  ): BVHRayHit | null {
    return this.raycastLinear(
      ray.origin.x,
      ray.origin.y,
      ray.direction.x,
      ray.direction.y,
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
    ray: ReadonlyRay2D,
    testPrimitive: (primitiveIndex: number, maxT: number) => boolean,
    maxT = Infinity,
  ): boolean {
    return this.raycastAnyLinear(
      ray.origin.x,
      ray.origin.y,
      ray.direction.x,
      ray.direction.y,
      maxT,
      testPrimitive,
    );
  }

  /**
   * Finds the closest hit along `segment` (`t in [0, 1]`) using `intersectPrimitive(primitiveIndex, bestT)`.
   * Writes the winning `{ primitiveIndex, t }` into `out` and returns it, or returns `null` on miss.
   */
  segmentcast(
    segment: ReadonlySegment2D,
    intersectPrimitive: (primitiveIndex: number, maxT: number) => number,
    out = new BVHRayHit(),
  ): BVHRayHit | null {
    return this.raycastLinear(
      segment.start.x,
      segment.start.y,
      segment.end.x - segment.start.x,
      segment.end.y - segment.start.y,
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
    segment: ReadonlySegment2D,
    testPrimitive: (primitiveIndex: number, maxT: number) => boolean,
  ): boolean {
    return this.raycastAnyLinear(
      segment.start.x,
      segment.start.y,
      segment.end.x - segment.start.x,
      segment.end.y - segment.start.y,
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
    point: ReadonlyVec2,
    distanceSqToPrimitive: (primitiveIndex: number, bestDistSq: number) => number,
    maxDistSq = Infinity,
    out = new BVHClosestHit(),
  ): BVHClosestHit | null {
    if (this.numNodes === 0 || maxDistSq < 0) {
      return null;
    }
    const px = point.x;
    const py = point.y;
    const bounds = this.bounds;
    const firstOrRight = this.firstOrRight;
    const primCount = this.primCount;
    const primIndices = this.primitiveIndices;

    const rootDistSq = pointAABB2DDistSq(px, py, bounds[0], bounds[1], bounds[2], bounds[3]);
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
          const lo = left * 4;
          const ro = right * 4;
          const dLeft = pointAABB2DDistSq(
            px,
            py,
            bounds[lo],
            bounds[lo + 1],
            bounds[lo + 2],
            bounds[lo + 3],
          );
          const dRight = pointAABB2DDistSq(
            px,
            py,
            bounds[ro],
            bounds[ro + 1],
            bounds[ro + 2],
            bounds[ro + 3],
          );
          const hitLeft = dLeft <= bestDistSq && (bestPrim < 0 || dLeft < bestDistSq);
          const hitRight = dRight <= bestDistSq && (bestPrim < 0 || dRight < bestDistSq);
          if (hitLeft && hitRight) {
            ensureStackCapacity(stackPtr + 2);
            // Push farther child first so closer child is popped next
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
  queryBVH(other: BVH2D, visitor: (indexA: number, indexB: number) => boolean | void): void {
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
        const ao = a * 4;
        const bo = b * 4;
        if (
          boundsA[ao + 2] < boundsB[bo] ||
          boundsA[ao] > boundsB[bo + 2] ||
          boundsA[ao + 3] < boundsB[bo + 1] ||
          boundsA[ao + 1] > boundsB[bo + 3]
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
          // Descend B
          ensureStackCapacity(stackPtr + 4);
          nodeStack[stackPtr++] = a;
          nodeStack[stackPtr++] = firstOrRightB[b];
          nodeStack[stackPtr++] = a;
          nodeStack[stackPtr++] = b + 1;
        } else if (countB > 0) {
          // Descend A
          ensureStackCapacity(stackPtr + 4);
          nodeStack[stackPtr++] = firstOrRightA[a];
          nodeStack[stackPtr++] = b;
          nodeStack[stackPtr++] = a + 1;
          nodeStack[stackPtr++] = b;
        } else {
          // Descend the node with larger perimeter
          const perimA = boundsA[ao + 2] - boundsA[ao] + (boundsA[ao + 3] - boundsA[ao + 1]);
          const perimB = boundsB[bo + 2] - boundsB[bo] + (boundsB[bo + 3] - boundsB[bo + 1]);
          ensureStackCapacity(stackPtr + 4);
          if (perimA >= perimB) {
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
      nodeBounds: ReadonlyAABB2D,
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
    const box = new AABB2D();

    const base = stackPtr;
    try {
      ensureStackCapacity(base + 2);
      nodeStack[stackPtr++] = 0;
      nodeStack[stackPtr++] = 0; // depth

      while (stackPtr > base) {
        const depth = nodeStack[--stackPtr];
        const n = nodeStack[--stackPtr];
        const no = n * 4;
        box.min.set(bounds[no], bounds[no + 1]);
        box.max.set(bounds[no + 2], bounds[no + 3]);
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
    return `BVH2D(primitives: ${this.numPrimitives}, nodes: ${this.numNodes}, leaves: ${this.numLeaves}, maxDepth: ${this.treeMaxDepth})`;
  }

  //////// Internal linear traversal helpers

  private queryLinear(
    ox: number,
    oy: number,
    dx: number,
    dy: number,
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

    const rootT = rayAABB2D(ox, oy, dx, dy, maxT, bounds[0], bounds[1], bounds[2], bounds[3]);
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
          const lo = left * 4;
          const ro = right * 4;
          const tLeft = rayAABB2D(
            ox,
            oy,
            dx,
            dy,
            maxT,
            bounds[lo],
            bounds[lo + 1],
            bounds[lo + 2],
            bounds[lo + 3],
          );
          const tRight = rayAABB2D(
            ox,
            oy,
            dx,
            dy,
            maxT,
            bounds[ro],
            bounds[ro + 1],
            bounds[ro + 2],
            bounds[ro + 3],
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

  private raycastLinear(
    ox: number,
    oy: number,
    dx: number,
    dy: number,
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

    const rootT = rayAABB2D(ox, oy, dx, dy, maxT, bounds[0], bounds[1], bounds[2], bounds[3]);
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
          const lo = left * 4;
          const ro = right * 4;
          const tLeft = rayAABB2D(
            ox,
            oy,
            dx,
            dy,
            bestT,
            bounds[lo],
            bounds[lo + 1],
            bounds[lo + 2],
            bounds[lo + 3],
          );
          const tRight = rayAABB2D(
            ox,
            oy,
            dx,
            dy,
            bestT,
            bounds[ro],
            bounds[ro + 1],
            bounds[ro + 2],
            bounds[ro + 3],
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
    dx: number,
    dy: number,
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

    if (rayAABB2D(ox, oy, dx, dy, maxT, bounds[0], bounds[1], bounds[2], bounds[3]) > maxT) {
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
          const lo = left * 4;
          const ro = right * 4;
          const tLeft = rayAABB2D(
            ox,
            oy,
            dx,
            dy,
            maxT,
            bounds[lo],
            bounds[lo + 1],
            bounds[lo + 2],
            bounds[lo + 3],
          );
          const tRight = rayAABB2D(
            ox,
            oy,
            dx,
            dy,
            maxT,
            bounds[ro],
            bounds[ro + 1],
            bounds[ro + 2],
            bounds[ro + 3],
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

  /** Builds a new `BVH2D` from an array of 2D axis-aligned bounding boxes. */
  static fromAABBs(boxes: ArrayLike<ReadonlyAABB2D>, options?: BVHBuildOptions): BVH2D {
    return new BVH2D().buildFromAABBs(boxes, options);
  }

  /** Builds a new `BVH2D` from an array of 2D line segments. */
  static fromSegments(segments: ArrayLike<ReadonlySegment2D>, options?: BVHBuildOptions): BVH2D {
    return new BVH2D().buildFromSegments(segments, options);
  }

  /** Builds a new `BVH2D` from an array of 2D triangles. */
  static fromTriangles(triangles: ArrayLike<ReadonlyTriangle2D>, options?: BVHBuildOptions): BVH2D {
    return new BVH2D().buildFromTriangles(triangles, options);
  }

  /** Builds a new `BVH2D` from tightly packed flat bounds `[minX, minY, maxX, maxY, ...]` (stride 4). */
  static fromFlatBounds(
    bounds: ArrayLike<number>,
    count?: number,
    options?: BVHBuildOptions,
  ): BVH2D {
    return new BVH2D().buildFromFlatBounds(bounds, count, options);
  }
}

function partitionByAxis(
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
    if (centroids[primIndices[i] * 2 + axis] < splitPos) {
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
