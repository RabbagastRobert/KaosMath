/** Splitting strategy used when building a static BVH. */
export type BVHBuildStrategy = "sah" | "midpoint";

/** Configuration options for static `BVH2D` / `BVH3D` construction. */
export interface BVHBuildOptions {
  /** Maximum number of primitives stored in a leaf node (clamped to `>= 1`, default `4`). */
  maxLeafSize?: number;
  /** Partitioning heuristic: `"sah"` (default, binned perimeter/surface-area) or `"midpoint"` (faster build). */
  strategy?: BVHBuildStrategy;
  /** Number of histogram bins used for `"sah"` partitioning (clamped to `[2, 64]`, default `12`). */
  sahBins?: number;
}

/** Read-only view of a BVH raycast / segmentcast result. */
export interface ReadonlyBVHRayHit {
  /** Original index of the closest hit primitive (`-1` if uninitialized). */
  readonly primitiveIndex: number;
  /** Ray or segment parameter `t` at the closest hit (`Infinity` if uninitialized). */
  readonly t: number;
}

/** Reusable zero-allocation result struct for `BVH2D` / `BVH3D` `raycast` and `segmentcast`. */
export class BVHRayHit implements ReadonlyBVHRayHit {
  primitiveIndex = -1;
  t = Infinity;

  /** Resets fields to their uninitialized miss state (`primitiveIndex = -1`, `t = Infinity`). */
  reset(): this {
    this.primitiveIndex = -1;
    this.t = Infinity;
    return this;
  }

  /** Copies fields from `other`. */
  copy(other: ReadonlyBVHRayHit): this {
    this.primitiveIndex = other.primitiveIndex;
    this.t = other.t;
    return this;
  }

  /** Returns a new `BVHRayHit` with identical fields. */
  clone(): BVHRayHit {
    return new BVHRayHit().copy(this);
  }
}

/** Read-only view of a BVH closest-primitive query result. */
export interface ReadonlyBVHClosestHit {
  /** Original index of the closest primitive (`-1` if uninitialized). */
  readonly primitiveIndex: number;
  /** Squared Euclidean distance to the closest primitive (`Infinity` if uninitialized). */
  readonly distanceSq: number;
}

/** Reusable zero-allocation result struct for `BVH2D` / `BVH3D` `closest` queries. */
export class BVHClosestHit implements ReadonlyBVHClosestHit {
  primitiveIndex = -1;
  distanceSq = Infinity;

  /** Resets fields to their uninitialized miss state (`primitiveIndex = -1`, `distanceSq = Infinity`). */
  reset(): this {
    this.primitiveIndex = -1;
    this.distanceSq = Infinity;
    return this;
  }

  /** Copies fields from `other`. */
  copy(other: ReadonlyBVHClosestHit): this {
    this.primitiveIndex = other.primitiveIndex;
    this.distanceSq = other.distanceSq;
    return this;
  }

  /** Returns a new `BVHClosestHit` with identical fields. */
  clone(): BVHClosestHit {
    return new BVHClosestHit().copy(this);
  }
}
