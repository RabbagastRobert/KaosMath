import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyFrustum } from "../../geometry/3d/Frustum.js";
import { Frustum } from "../../geometry/3d/Frustum.js";
import { Vec3 } from "../../linear/Vec3.js";
import { gjkIntersects3D } from "./gjk.js";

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

/**
 * Exact frustum-vs-convex-shape overlap test:
 * 1. Fast 6-plane conservative reject (outward normals).
 * 2. Exact GJK against the frustum's 8 corners (dynamically capping infinite-far frustums
 *    strictly past `bounds` along the frustum forward direction).
 */
export function exactFrustumIntersectsSupport(
  f: ReadonlyFrustum,
  bounds: ReadonlyAABB3D,
  supportFn: (dir: Vec3, out: Vec3) => Vec3,
): boolean {
  const planes = [f.left, f.right, f.bottom, f.top, f.near, f.far];
  for (let i = 0; i < 6; i++) {
    const pl = planes[i];
    if (pl.normal.x === 0 && pl.normal.y === 0 && pl.normal.z === 0) {
      continue;
    }
    scratchDir.set(-pl.normal.x, -pl.normal.y, -pl.normal.z);
    supportFn(scratchDir, scratchPt);
    const d =
      pl.normal.x * scratchPt.x +
      pl.normal.y * scratchPt.y +
      pl.normal.z * scratchPt.z +
      pl.constant;
    if (d > 0) {
      return false;
    }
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

  const cArr = corners;
  return gjkIntersects3D(
    (dir, out) => {
      let best = cArr[0];
      let bestDot = best.x * dir.x + best.y * dir.y + best.z * dir.z;
      for (let i = 1; i < 8; i++) {
        const v = cArr[i];
        const d = v.x * dir.x + v.y * dir.y + v.z * dir.z;
        if (d > bestDot) {
          bestDot = d;
          best = v;
        }
      }
      return out.copy(best);
    },
    (dir, out) => supportFn(dir as Vec3, out),
  );
}
