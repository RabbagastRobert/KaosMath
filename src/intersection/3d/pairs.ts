import type { ReadonlyBezier3D } from "../../curves/Bezier3D.js";
import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyCapsule3D } from "../../geometry/3d/Capsule3D.js";
import type { ReadonlyCone } from "../../geometry/3d/Cone.js";
import type { ReadonlyConvexMesh } from "../../geometry/3d/ConvexMesh.js";
import type { ReadonlyCylinder } from "../../geometry/3d/Cylinder.js";
import type { ReadonlyFrustum } from "../../geometry/3d/Frustum.js";
import type { ReadonlyLine3D } from "../../geometry/3d/Line3D.js";
import type { ReadonlyOBB3D } from "../../geometry/3d/OBB3D.js";
import type { ReadonlyOrientedCapsule3D } from "../../geometry/3d/OrientedCapsule3D.js";
import type { ReadonlyPlane } from "../../geometry/3d/Plane.js";
import type { ReadonlyRay3D } from "../../geometry/3d/Ray3D.js";
import type { ReadonlySegment3D } from "../../geometry/3d/Segment3D.js";
import type { ReadonlyTriangle3D } from "../../geometry/3d/Triangle3D.js";
import type { ReadonlyTriangleMesh } from "../../geometry/3d/TriangleMesh.js";
import { AABB3D } from "../../geometry/3d/AABB3D.js";
import { Capsule3D } from "../../geometry/3d/Capsule3D.js";
import { Cone } from "../../geometry/3d/Cone.js";
import { ConvexMesh } from "../../geometry/3d/ConvexMesh.js";
import { Cylinder } from "../../geometry/3d/Cylinder.js";
import { Frustum } from "../../geometry/3d/Frustum.js";
import { OBB3D } from "../../geometry/3d/OBB3D.js";
import { OrientedCapsule3D } from "../../geometry/3d/OrientedCapsule3D.js";
import { Triangle3D } from "../../geometry/3d/Triangle3D.js";
import { TriangleMesh } from "../../geometry/3d/TriangleMesh.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  BEZIER_FLATNESS_SQ,
  BEZIER_MAX_DEPTH,
  EPSILON,
  bezier3DFlatnessSq,
  discardVec3,
  splitBezier3DHalf,
} from "./_helpers.js";
import { convexMeshContainsPoint, segmentIntersectsConvexMesh } from "./convexMesh.js";
import { exactFrustumIntersectsSupport } from "./_frustumExact.js";
import { gjkIntersects3D } from "./gjk.js";
import { aabbIntersectsAABB } from "./primitives.js";
import { coneContainsPoint, rayIntersectCone } from "./shapes.js";
import { segmentIntersectsTriangleMesh, triangleMeshContainsPoint } from "./triangleMesh.js";

const scratchDir3D = /* @__PURE__ */ new Vec3();
const scratchPt3D = /* @__PURE__ */ new Vec3();
const scratchBounds3D = /* @__PURE__ */ new AABB3D();
const scratchBoundsB3D = /* @__PURE__ */ new AABB3D();
const scratchRay3D = {
  origin: /* @__PURE__ */ new Vec3(),
  direction: /* @__PURE__ */ new Vec3(),
};
const scratchHit3D = /* @__PURE__ */ new Vec3();
const scratchCornersA: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];
const scratchCornersB: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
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
 * Exact clipping interval `[tMin, tMax]` of a parametric line `origin + t * dir` against frustum `f`
 * (outward normals `n · p + d <= 0`), starting from `[tStart, tEnd]`.
 */
function clipLinearToFrustum(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  f: ReadonlyFrustum,
  tStart: number,
  tEnd: number,
): [number, number] | null {
  let tMin = tStart;
  let tMax = tEnd;
  const planes = [f.left, f.right, f.bottom, f.top, f.near, f.far];
  for (let i = 0; i < 6; i++) {
    const pl = planes[i];
    const nx = pl.normal.x;
    const ny = pl.normal.y;
    const nz = pl.normal.z;
    if (nx === 0 && ny === 0 && nz === 0) {
      continue;
    }
    // Outward normal: inside iff nx*(ox + t*dx) + ny*(oy + t*dy) + nz*(oz + t*dz) + c <= 0
    // => denom * t <= -num
    const denom = nx * dx + ny * dy + nz * dz;
    const num = nx * ox + ny * oy + nz * oz + pl.constant;
    if (Math.abs(denom) <= EPSILON) {
      if (num > EPSILON) {
        return null;
      }
    } else {
      const t = -num / denom;
      if (denom > 0) {
        // Exiting half-space as t increases: t <= -num/denom
        if (t < tMax) tMax = t;
      } else {
        // Entering half-space as t increases: t >= -num/denom
        if (t > tMin) tMin = t;
      }
      if (tMin > tMax + EPSILON) {
        return null;
      }
    }
  }
  if (tMin > tMax) {
    const mid = (tMin + tMax) * 0.5;
    tMin = mid;
    tMax = mid;
  }
  return [tMin, tMax];
}

//////// Missing Cone pairs (10) + segmentIntersectCone

/** Returns `true` if `cone` intersects box `c`. */
export function coneIntersectsAABB(cone: ReadonlyCone, c: ReadonlyAABB3D): boolean {
  if (Cone.isEmpty(cone) || c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cone.getSupport(cone, dir, out),
    (dir, out) => AABB3D.getSupport(c, dir, out),
  );
}

/** Returns `true` if `cone` intersects `obb`. */
export function coneIntersectsOBB(cone: ReadonlyCone, obb: ReadonlyOBB3D): boolean {
  if (
    Cone.isEmpty(cone) ||
    obb.halfExtents.x < 0 ||
    obb.halfExtents.y < 0 ||
    obb.halfExtents.z < 0
  ) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cone.getSupport(cone, dir, out),
    (dir, out) => OBB3D.getSupport(obb, dir, out),
  );
}

/** Returns `true` if `cone` intersects `cap`. */
export function coneIntersectsCapsule(cone: ReadonlyCone, cap: ReadonlyCapsule3D): boolean {
  if (Cone.isEmpty(cone) || cap.radius < 0) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cone.getSupport(cone, dir, out),
    (dir, out) => Capsule3D.getSupport(cap, dir, out),
  );
}

/** Returns `true` if `cone` intersects `cap`. */
export function coneIntersectsOrientedCapsule(
  cone: ReadonlyCone,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (Cone.isEmpty(cone) || OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cone.getSupport(cone, dir, out),
    (dir, out) => OrientedCapsule3D.getSupport(cap, dir, out),
  );
}

/** Returns `true` if `cone` intersects `cyl`. */
export function coneIntersectsCylinder(cone: ReadonlyCone, cyl: ReadonlyCylinder): boolean {
  if (Cone.isEmpty(cone) || cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cone.getSupport(cone, dir, out),
    (dir, out) => Cylinder.getSupport(cyl, dir, out),
  );
}

/** Returns `true` if `a` intersects `b`. */
export function coneIntersectsCone(a: ReadonlyCone, b: ReadonlyCone): boolean {
  if (Cone.isEmpty(a) || Cone.isEmpty(b)) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cone.getSupport(a, dir, out),
    (dir, out) => Cone.getSupport(b, dir, out),
  );
}

/** Returns `true` if `cone` intersects plane `p`. */
export function coneIntersectsPlane(cone: ReadonlyCone, p: ReadonlyPlane): boolean {
  if (Cone.isEmpty(cone)) {
    return false;
  }
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (nLen === 0) {
    return false;
  }
  Cone.getSupport(cone, p.normal, scratchPt3D);
  const maxD =
    p.normal.x * scratchPt3D.x +
    p.normal.y * scratchPt3D.y +
    p.normal.z * scratchPt3D.z +
    p.constant;
  if (maxD < -EPSILON * nLen) {
    return false;
  }
  scratchDir3D.set(-p.normal.x, -p.normal.y, -p.normal.z);
  Cone.getSupport(cone, scratchDir3D, scratchPt3D);
  const minD =
    p.normal.x * scratchPt3D.x +
    p.normal.y * scratchPt3D.y +
    p.normal.z * scratchPt3D.z +
    p.constant;
  return minD <= EPSILON * nLen;
}

/** Returns `true` if `cone` intersects frustum `f` (exact GJK with 6-plane fast reject). */
export function coneIntersectsFrustum(cone: ReadonlyCone, f: ReadonlyFrustum): boolean {
  if (Cone.isEmpty(cone)) {
    return false;
  }
  Cone.getBounds(cone, scratchBounds3D);
  return exactFrustumIntersectsSupport(f, scratchBounds3D, (dir, out) =>
    Cone.getSupport(cone, dir, out),
  );
}

/** Returns `true` if `cone` intersects triangle `t`. */
export function coneIntersectsTriangle(cone: ReadonlyCone, t: ReadonlyTriangle3D): boolean {
  if (Cone.isEmpty(cone)) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cone.getSupport(cone, dir, out),
    (dir, out) => Triangle3D.getSupport(t, dir, out),
  );
}

/** Computes the first hit point of segment `seg` against `cone` into `out`, or `null` if no hit. */
export function segmentIntersectCone(
  seg: ReadonlySegment3D,
  cone: ReadonlyCone,
  out = new Vec3(),
): Vec3 | null {
  if (Cone.isEmpty(cone)) {
    return null;
  }
  if (coneContainsPoint(cone, seg.start)) {
    return out.set(seg.start.x, seg.start.y, seg.start.z);
  }
  const dx = seg.end.x - seg.start.x;
  const dy = seg.end.y - seg.start.y;
  const dz = seg.end.z - seg.start.z;
  const lenSq = dx * dx + dy * dy + dz * dz;
  if (lenSq <= EPSILON * EPSILON) {
    return null;
  }
  const len = Math.sqrt(lenSq);
  scratchRay3D.origin.set(seg.start.x, seg.start.y, seg.start.z);
  scratchRay3D.direction.set(dx / len, dy / len, dz / len);
  const hit = rayIntersectCone(scratchRay3D, cone, scratchHit3D);
  if (!hit) {
    return null;
  }
  const hx = hit.x - seg.start.x;
  const hy = hit.y - seg.start.y;
  const hz = hit.z - seg.start.z;
  if (hx * hx + hy * hy + hz * hz > lenSq + 1e-9 * lenSq + 1e-12) {
    return null;
  }
  return out.set(hit.x, hit.y, hit.z);
}

/** Returns `true` if `cone` intersects segment `seg`. */
export function coneIntersectsSegment(cone: ReadonlyCone, seg: ReadonlySegment3D): boolean {
  return segmentIntersectCone(seg, cone, discardVec3) !== null;
}

/** Returns `true` if segment `seg` intersects `cone`. */
export function segmentIntersectsCone(seg: ReadonlySegment3D, cone: ReadonlyCone): boolean {
  return segmentIntersectCone(seg, cone, discardVec3) !== null;
}

//////// Missing Cylinder pairs (6)

/** Returns `true` if `cyl` intersects `obb`. */
export function cylinderIntersectsOBB(cyl: ReadonlyCylinder, obb: ReadonlyOBB3D): boolean {
  if (
    cyl.radius < 0 ||
    cyl.height < 0 ||
    obb.halfExtents.x < 0 ||
    obb.halfExtents.y < 0 ||
    obb.halfExtents.z < 0
  ) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cylinder.getSupport(cyl, dir, out),
    (dir, out) => OBB3D.getSupport(obb, dir, out),
  );
}

/** Returns `true` if `cyl` intersects `cap`. */
export function cylinderIntersectsCapsule(cyl: ReadonlyCylinder, cap: ReadonlyCapsule3D): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || cap.radius < 0) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cylinder.getSupport(cyl, dir, out),
    (dir, out) => Capsule3D.getSupport(cap, dir, out),
  );
}

/** Returns `true` if `cyl` intersects `cap`. */
export function cylinderIntersectsOrientedCapsule(
  cyl: ReadonlyCylinder,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cylinder.getSupport(cyl, dir, out),
    (dir, out) => OrientedCapsule3D.getSupport(cap, dir, out),
  );
}

/** Returns `true` if `cyl` intersects `cone`. */
export function cylinderIntersectsCone(cyl: ReadonlyCylinder, cone: ReadonlyCone): boolean {
  return coneIntersectsCylinder(cone, cyl);
}

/** Returns `true` if `cyl` intersects frustum `f` (exact GJK with 6-plane fast reject). */
export function cylinderIntersectsFrustum(cyl: ReadonlyCylinder, f: ReadonlyFrustum): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  Cylinder.getBounds(cyl, scratchBounds3D);
  return exactFrustumIntersectsSupport(f, scratchBounds3D, (dir, out) =>
    Cylinder.getSupport(cyl, dir, out),
  );
}

/** Returns `true` if `cyl` intersects triangle `t`. */
export function cylinderIntersectsTriangle(cyl: ReadonlyCylinder, t: ReadonlyTriangle3D): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => Cylinder.getSupport(cyl, dir, out),
    (dir, out) => Triangle3D.getSupport(t, dir, out),
  );
}

//////// Missing Frustum pairs (8) + linear point-returning queries

/** Returns `true` if frustum `f` intersects `cyl` (exact GJK with 6-plane fast reject). */
export function frustumIntersectsCylinder(f: ReadonlyFrustum, cyl: ReadonlyCylinder): boolean {
  return cylinderIntersectsFrustum(cyl, f);
}

/** Returns `true` if frustum `f` intersects `cone` (exact GJK with 6-plane fast reject). */
export function frustumIntersectsCone(f: ReadonlyFrustum, cone: ReadonlyCone): boolean {
  return coneIntersectsFrustum(cone, f);
}

/** Returns `true` if frustum `f` intersects triangle `t` (exact GJK with 6-plane fast reject). */
export function frustumIntersectsTriangle(f: ReadonlyFrustum, t: ReadonlyTriangle3D): boolean {
  Triangle3D.getBounds(t, scratchBounds3D);
  return exactFrustumIntersectsSupport(f, scratchBounds3D, (dir, out) =>
    Triangle3D.getSupport(t, dir, out),
  );
}

/** Returns `true` if frustum `f` intersects plane `p`. */
export function frustumIntersectsPlane(f: ReadonlyFrustum, p: ReadonlyPlane): boolean {
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (nLen === 0) {
    return false;
  }
  const infiniteFar = Frustum.hasInfiniteFar(f);
  const corners = Frustum.getCorners(f, infiniteFar ? 1000 : undefined, scratchCornersA);
  if (!corners) {
    return false;
  }
  let hasPos = false;
  let hasNeg = false;
  const tol = EPSILON * nLen;
  for (let i = 0; i < 8; i++) {
    const c = corners[i];
    const d = p.normal.x * c.x + p.normal.y * c.y + p.normal.z * c.z + p.constant;
    if (d >= -tol) hasPos = true;
    if (d <= tol) hasNeg = true;
    if (hasPos && hasNeg) return true;
  }
  if (!infiniteFar) {
    return false;
  }
  // For infinite far frustum, check if any of the 4 side rays (near[i] -> far[i]) crosses the plane
  for (let i = 0; i < 4; i++) {
    const nPt = corners[i];
    const fPt = corners[i + 4];
    const rx = fPt.x - nPt.x;
    const ry = fPt.y - nPt.y;
    const rz = fPt.z - nPt.z;
    const d0 = p.normal.x * nPt.x + p.normal.y * nPt.y + p.normal.z * nPt.z + p.constant;
    const denom = p.normal.x * rx + p.normal.y * ry + p.normal.z * rz;
    if (Math.abs(denom) > EPSILON * nLen && -d0 / denom >= 0) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if frustum `a` intersects frustum `b` (exact GJK). */
export function frustumIntersectsFrustum(a: ReadonlyFrustum, b: ReadonlyFrustum): boolean {
  const cA = Frustum.getCorners(a, Frustum.hasInfiniteFar(a) ? 1e6 : undefined, scratchCornersA);
  const cB = Frustum.getCorners(b, Frustum.hasInfiniteFar(b) ? 1e6 : undefined, scratchCornersB);
  if (!cA || !cB) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => {
      let best = cA[0];
      let bestDot = best.x * dir.x + best.y * dir.y + best.z * dir.z;
      for (let i = 1; i < 8; i++) {
        const v = cA[i];
        const d = v.x * dir.x + v.y * dir.y + v.z * dir.z;
        if (d > bestDot) {
          bestDot = d;
          best = v;
        }
      }
      return out.copy(best);
    },
    (dir, out) => {
      let best = cB[0];
      let bestDot = best.x * dir.x + best.y * dir.y + best.z * dir.z;
      for (let i = 1; i < 8; i++) {
        const v = cB[i];
        const d = v.x * dir.x + v.y * dir.y + v.z * dir.z;
        if (d > bestDot) {
          bestDot = d;
          best = v;
        }
      }
      return out.copy(best);
    },
  );
}

/** Computes the first hit point of segment `seg` against frustum `f` into `out`, or `null` if no hit. */
export function segmentIntersectFrustum(
  seg: ReadonlySegment3D,
  f: ReadonlyFrustum,
  out = new Vec3(),
): Vec3 | null {
  const dx = seg.end.x - seg.start.x;
  const dy = seg.end.y - seg.start.y;
  const dz = seg.end.z - seg.start.z;
  const interval = clipLinearToFrustum(seg.start.x, seg.start.y, seg.start.z, dx, dy, dz, f, 0, 1);
  if (!interval) {
    return null;
  }
  const t = interval[0];
  return out.set(seg.start.x + dx * t, seg.start.y + dy * t, seg.start.z + dz * t);
}

/** Returns `true` if frustum `f` intersects segment `seg`. */
export function frustumIntersectsSegment(f: ReadonlyFrustum, seg: ReadonlySegment3D): boolean {
  return segmentIntersectFrustum(seg, f, discardVec3) !== null;
}

/** Computes the first hit point of `ray` against frustum `f` into `out`, or `null` if no hit. */
export function rayIntersectFrustum(
  ray: ReadonlyRay3D,
  f: ReadonlyFrustum,
  out = new Vec3(),
): Vec3 | null {
  const interval = clipLinearToFrustum(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    f,
    0,
    Infinity,
  );
  if (!interval) {
    return null;
  }
  const t = interval[0];
  return out.set(
    ray.origin.x + ray.direction.x * t,
    ray.origin.y + ray.direction.y * t,
    ray.origin.z + ray.direction.z * t,
  );
}

/** Returns `true` if frustum `f` intersects `ray`. */
export function frustumIntersectsRay(f: ReadonlyFrustum, ray: ReadonlyRay3D): boolean {
  return rayIntersectFrustum(ray, f, discardVec3) !== null;
}

/** Computes an intersection point of infinite line `l` against frustum `f` into `out`, or `null` if disjoint. */
export function lineIntersectFrustum(
  l: ReadonlyLine3D,
  f: ReadonlyFrustum,
  out = new Vec3(),
): Vec3 | null {
  const interval = clipLinearToFrustum(
    l.origin.x,
    l.origin.y,
    l.origin.z,
    l.direction.x,
    l.direction.y,
    l.direction.z,
    f,
    -Infinity,
    Infinity,
  );
  if (!interval) {
    return null;
  }
  const t = Number.isFinite(interval[0])
    ? interval[0]
    : Number.isFinite(interval[1])
      ? interval[1]
      : 0;
  return out.set(
    l.origin.x + l.direction.x * t,
    l.origin.y + l.direction.y * t,
    l.origin.z + l.direction.z * t,
  );
}

/** Returns `true` if frustum `f` intersects infinite line `l`. */
export function frustumIntersectsLine(f: ReadonlyFrustum, l: ReadonlyLine3D): boolean {
  return lineIntersectFrustum(l, f, discardVec3) !== null;
}

//////// Missing 3D Linear Pairs: Segment↔Segment, Segment↔Ray, Ray↔Ray

function linearLinearIntersect3D(
  p1x: number,
  p1y: number,
  p1z: number,
  d1x: number,
  d1y: number,
  d1z: number,
  t1Min: number,
  t1Max: number,
  p2x: number,
  p2y: number,
  p2z: number,
  d2x: number,
  d2y: number,
  d2z: number,
  t2Min: number,
  t2Max: number,
  out: Vec3,
): Vec3 | null {
  const rx = p1x - p2x;
  const ry = p1y - p2y;
  const rz = p1z - p2z;
  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const b = d1x * d2x + d1y * d2y + d1z * d2z;
  const c = d1x * rx + d1y * ry + d1z * rz;
  const f = d2x * rx + d2y * ry + d2z * rz;

  const clamp1 = (v: number): number => (v < t1Min ? t1Min : v > t1Max ? t1Max : v);
  const clamp2 = (v: number): number => (v < t2Min ? t2Min : v > t2Max ? t2Max : v);

  let s: number;
  let t: number;

  if (a <= EPSILON && e <= EPSILON) {
    s = t1Min;
    t = t2Min;
  } else if (a <= EPSILON) {
    s = t1Min;
    t = clamp2(f / e);
  } else if (e <= EPSILON) {
    t = t2Min;
    s = clamp1(-c / a);
  } else {
    const denom = a * e - b * b;
    if (Math.abs(denom) <= EPSILON * a * e) {
      // Parallel: check collinearity and overlap of intervals
      // Project p2 + t2*d2 onto line 1: s(t2) = (-c + b*t2) / a
      let sA: number;
      let sB: number;
      if (b >= 0) {
        sA = Number.isFinite(t2Min) ? (-c + b * t2Min) / a : -Infinity;
        sB = Number.isFinite(t2Max) ? (-c + b * t2Max) / a : Infinity;
      } else {
        sA = Number.isFinite(t2Max) ? (-c + b * t2Max) / a : -Infinity;
        sB = Number.isFinite(t2Min) ? (-c + b * t2Min) / a : Infinity;
      }
      const lo = Math.max(t1Min, sA);
      const hi = Math.min(t1Max, sB);
      if (lo > hi + EPSILON) {
        return null;
      }
      s = Number.isFinite(lo) ? lo : Number.isFinite(hi) ? hi : 0;
      t = clamp2((b * s + f) / e);
    } else {
      s = clamp1((b * f - c * e) / denom);
      t = (b * s + f) / e;
      if (t < t2Min) {
        t = t2Min;
        s = clamp1((b * t - c) / a);
      } else if (t > t2Max) {
        t = t2Max;
        s = clamp1((b * t - c) / a);
      }
    }
  }

  const c1x = p1x + d1x * s;
  const c1y = p1y + d1y * s;
  const c1z = p1z + d1z * s;
  const c2x = p2x + d2x * t;
  const c2y = p2y + d2y * t;
  const c2z = p2z + d2z * t;
  const ex = c1x - c2x;
  const ey = c1y - c2y;
  const ez = c1z - c2z;
  const distSq = ex * ex + ey * ey + ez * ez;
  const scale = Math.max(1, Math.hypot(c1x, c1y, c1z), Math.hypot(c2x, c2y, c2z));
  const tol = 1e-6 * scale;
  if (distSq > tol * tol) {
    return null;
  }
  return out.set((c1x + c2x) * 0.5, (c1y + c2y) * 0.5, (c1z + c2z) * 0.5);
}

/** Computes the intersection point of 3D segments `a` and `b` into `out`, or `null` if skew/disjoint. */
export function segmentIntersectSegment(
  a: ReadonlySegment3D,
  b: ReadonlySegment3D,
  out = new Vec3(),
): Vec3 | null {
  return linearLinearIntersect3D(
    a.start.x,
    a.start.y,
    a.start.z,
    a.end.x - a.start.x,
    a.end.y - a.start.y,
    a.end.z - a.start.z,
    0,
    1,
    b.start.x,
    b.start.y,
    b.start.z,
    b.end.x - b.start.x,
    b.end.y - b.start.y,
    b.end.z - b.start.z,
    0,
    1,
    out,
  );
}

/** Returns `true` if 3D segments `a` and `b` intersect. */
export function segmentIntersectsSegment(a: ReadonlySegment3D, b: ReadonlySegment3D): boolean {
  return segmentIntersectSegment(a, b, discardVec3) !== null;
}

/** Computes the intersection point of 3D segment `seg` and `ray` into `out`, or `null` if skew/disjoint. */
export function segmentIntersectRay(
  seg: ReadonlySegment3D,
  ray: ReadonlyRay3D,
  out = new Vec3(),
): Vec3 | null {
  return linearLinearIntersect3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    0,
    1,
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    0,
    Infinity,
    out,
  );
}

/** Returns `true` if 3D segment `seg` and `ray` intersect. */
export function segmentIntersectsRay(seg: ReadonlySegment3D, ray: ReadonlyRay3D): boolean {
  return segmentIntersectRay(seg, ray, discardVec3) !== null;
}

/** Computes the intersection point of 3D rays `a` and `b` into `out`, or `null` if skew/disjoint. */
export function rayIntersectRay(a: ReadonlyRay3D, b: ReadonlyRay3D, out = new Vec3()): Vec3 | null {
  return linearLinearIntersect3D(
    a.origin.x,
    a.origin.y,
    a.origin.z,
    a.direction.x,
    a.direction.y,
    a.direction.z,
    0,
    Infinity,
    b.origin.x,
    b.origin.y,
    b.origin.z,
    b.direction.x,
    b.direction.y,
    b.direction.z,
    0,
    Infinity,
    out,
  );
}

/** Returns `true` if 3D rays `a` and `b` intersect. */
export function rayIntersectsRay(a: ReadonlyRay3D, b: ReadonlyRay3D): boolean {
  return rayIntersectRay(a, b, discardVec3) !== null;
}

//////// Missing Curve Pairs: Bezier ↔ ConvexMesh, Bezier ↔ TriangleMesh

function bezierIntersectsConvexMeshRec(
  b: ReadonlyBezier3D,
  m: ReadonlyConvexMesh,
  meshBounds: ReadonlyAABB3D,
  depth: number,
): boolean {
  scratchBoundsB3D.min.set(
    Math.min(b.p0.x, b.p1.x, b.p2.x, b.p3.x),
    Math.min(b.p0.y, b.p1.y, b.p2.y, b.p3.y),
    Math.min(b.p0.z, b.p1.z, b.p2.z, b.p3.z),
  );
  scratchBoundsB3D.max.set(
    Math.max(b.p0.x, b.p1.x, b.p2.x, b.p3.x),
    Math.max(b.p0.y, b.p1.y, b.p2.y, b.p3.y),
    Math.max(b.p0.z, b.p1.z, b.p2.z, b.p3.z),
  );
  if (!aabbIntersectsAABB(scratchBoundsB3D, meshBounds)) {
    return false;
  }
  if (convexMeshContainsPoint(m, b.p0) || convexMeshContainsPoint(m, b.p3)) {
    return true;
  }
  if (depth >= BEZIER_MAX_DEPTH || bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ) {
    return segmentIntersectsConvexMesh({ start: b.p0, end: b.p3 }, m);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsConvexMeshRec(left, m, meshBounds, depth + 1) ||
    bezierIntersectsConvexMeshRec(right, m, meshBounds, depth + 1)
  );
}

/** Returns `true` if cubic Bézier curve `b` intersects `ConvexMesh` `m`. */
export function bezierIntersectsConvexMesh(b: ReadonlyBezier3D, m: ReadonlyConvexMesh): boolean {
  if (ConvexMesh.isEmpty(m)) {
    return false;
  }
  ConvexMesh.getBounds(m, scratchBounds3D);
  return bezierIntersectsConvexMeshRec(b, m, scratchBounds3D, 0);
}

function bezierIntersectsTriangleMeshRec(
  b: ReadonlyBezier3D,
  m: ReadonlyTriangleMesh,
  meshBounds: ReadonlyAABB3D,
  depth: number,
): boolean {
  scratchBoundsB3D.min.set(
    Math.min(b.p0.x, b.p1.x, b.p2.x, b.p3.x),
    Math.min(b.p0.y, b.p1.y, b.p2.y, b.p3.y),
    Math.min(b.p0.z, b.p1.z, b.p2.z, b.p3.z),
  );
  scratchBoundsB3D.max.set(
    Math.max(b.p0.x, b.p1.x, b.p2.x, b.p3.x),
    Math.max(b.p0.y, b.p1.y, b.p2.y, b.p3.y),
    Math.max(b.p0.z, b.p1.z, b.p2.z, b.p3.z),
  );
  if (!aabbIntersectsAABB(scratchBoundsB3D, meshBounds)) {
    return false;
  }
  if (triangleMeshContainsPoint(m, b.p0) || triangleMeshContainsPoint(m, b.p3)) {
    return true;
  }
  if (depth >= BEZIER_MAX_DEPTH || bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ) {
    return segmentIntersectsTriangleMesh({ start: b.p0, end: b.p3 }, m);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsTriangleMeshRec(left, m, meshBounds, depth + 1) ||
    bezierIntersectsTriangleMeshRec(right, m, meshBounds, depth + 1)
  );
}

/** Returns `true` if cubic Bézier curve `b` intersects `TriangleMesh` `m`. */
export function bezierIntersectsTriangleMesh(
  b: ReadonlyBezier3D,
  m: ReadonlyTriangleMesh,
): boolean {
  if (TriangleMesh.isEmpty(m)) {
    return false;
  }
  TriangleMesh.getBounds(m, scratchBounds3D);
  return bezierIntersectsTriangleMeshRec(b, m, scratchBounds3D, 0);
}
