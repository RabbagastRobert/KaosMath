import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyFrustum } from "../../geometry/3d/Frustum.js";
import { Frustum } from "../../geometry/3d/Frustum.js";
import type { ReadonlyPlane } from "../../geometry/3d/Plane.js";
import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { gjkIntersects3DRaw, pointCloudSupport3D } from "./gjk.js";

const scratchDir = /* @__PURE__ */ new Vec3();
const scratchPt = /* @__PURE__ */ new Vec3();
const scratchCorners: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];

function planeRejectsSupport<T>(
  pl: ReadonlyPlane,
  shape: T,
  supportFn: (shape: T, dir: ReadonlyVec3, out: Vec3) => Vec3,
): boolean {
  if (pl.normal.x === 0 && pl.normal.y === 0 && pl.normal.z === 0) {
    return false;
  }
  scratchDir.set(-pl.normal.x, -pl.normal.y, -pl.normal.z);
  supportFn(shape, scratchDir, scratchPt);
  return (
    pl.normal.x * scratchPt.x +
      pl.normal.y * scratchPt.y +
      pl.normal.z * scratchPt.z +
      pl.constant >
    0
  );
}

/**
 * Exact frustum-vs-convex-shape overlap test:
 * 1. Fast 6-plane conservative reject (outward normals).
 * 2. Exact GJK against the frustum's 8 corners (dynamically capping infinite-far frustums
 *    strictly past `bounds` along the frustum forward direction).
 */
export function exactFrustumIntersectsSupport<T>(
  f: ReadonlyFrustum,
  bounds: ReadonlyAABB3D,
  shape: T,
  supportFn: (shape: T, dir: ReadonlyVec3, out: Vec3) => Vec3,
): boolean {
  if (
    planeRejectsSupport(f.left, shape, supportFn) ||
    planeRejectsSupport(f.right, shape, supportFn) ||
    planeRejectsSupport(f.bottom, shape, supportFn) ||
    planeRejectsSupport(f.top, shape, supportFn) ||
    planeRejectsSupport(f.near, shape, supportFn) ||
    planeRejectsSupport(f.far, shape, supportFn)
  ) {
    return false;
  }

  let corners: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] | null;
  if (!Frustum.hasInfiniteFar(f)) {
    corners = Frustum.getCorners(f, undefined, scratchCorners);
  } else {
    const nn = f.near.normal;
    const nLen = Math.hypot(nn.x, nn.y, nn.z);
    if (nLen === 0) {
      return false;
    }
    const fx = nn.x >= 0 ? bounds.min.x : bounds.max.x;
    const fy = nn.y >= 0 ? bounds.min.y : bounds.max.y;
    const fz = nn.z >= 0 ? bounds.min.z : bounds.max.z;
    const depth = -(nn.x * fx + nn.y * fy + nn.z * fz + f.near.constant) / nLen;
    if (!(depth >= 0)) {
      return false;
    }
    corners = Frustum.getCorners(f, depth + 1, scratchCorners);
  }

  if (!corners) {
    return true;
  }

  return gjkIntersects3DRaw(corners, pointCloudSupport3D, shape, supportFn);
}
