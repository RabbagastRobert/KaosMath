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
import type { ReadonlySphere } from "../../geometry/3d/Sphere.js";
import type { ReadonlyTriangle3D } from "../../geometry/3d/Triangle3D.js";
import type { ReadonlyTriangleMesh } from "../../geometry/3d/TriangleMesh.js";
import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { AABB3D } from "../../geometry/3d/AABB3D.js";
import { Capsule3D } from "../../geometry/3d/Capsule3D.js";
import { Cone } from "../../geometry/3d/Cone.js";
import { ConvexMesh } from "../../geometry/3d/ConvexMesh.js";
import { Cylinder } from "../../geometry/3d/Cylinder.js";
import { OBB3D } from "../../geometry/3d/OBB3D.js";
import { Triangle3D } from "../../geometry/3d/Triangle3D.js";
import { TriangleMesh } from "../../geometry/3d/TriangleMesh.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  GJK_EPS,
  discardVec3,
  getFrustumCornersForBounds,
  linearIntersectConvexMesh3D,
  obbAllCornersContain,
  orientedCapsule3DToCapsule,
} from "./_helpers.js";
import { gjkIntersects3DRaw, pointCloudSupport3D } from "./gjk.js";
import { aabbIntersectsAABB } from "./primitives.js";
import {
  aabbContainsTriangleMesh,
  capsuleContainsTriangleMesh,
  coneContainsTriangleMesh,
  cylinderContainsTriangleMesh,
  frustumContainsTriangleMesh,
  obbContainsTriangleMesh,
  orientedCapsuleContainsTriangleMesh,
  sphereContainsTriangleMesh,
} from "./triangleMesh.js";

const scratchBoxA = /* @__PURE__ */ new AABB3D();
const scratchBoxB = /* @__PURE__ */ new AABB3D();
const scratchCorner = /* @__PURE__ */ new Vec3();
const scratchFrustumCorners: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];

/** Returns `true` if `p` is inside or on the boundary of convex mesh `m`. */
export function convexMeshContainsPoint(m: ReadonlyConvexMesh, p: ReadonlyVec3): boolean {
  return ConvexMesh.containsPoint(m, p);
}

/** Returns `true` if sphere `s` is completely contained within convex mesh `m`. */
export function convexMeshContainsSphere(m: ReadonlyConvexMesh, s: ReadonlySphere): boolean {
  if (TriangleMesh.isEmpty(m) || s.radius < 0) {
    return false;
  }
  return ConvexMesh.signedDistanceToPoint(m, s.center) <= -s.radius + GJK_EPS;
}

/** Returns `true` if axis-aligned box `c` is completely contained within convex mesh `m`. */
export function convexMeshContainsAABB(m: ReadonlyConvexMesh, c: ReadonlyAABB3D): boolean {
  if (TriangleMesh.isEmpty(m) || c.min.x > c.max.x || c.min.y > c.max.y || c.min.z > c.max.z) {
    return false;
  }
  for (let i = 0; i < 8; i++) {
    scratchCorner.set(
      i & 1 ? c.max.x : c.min.x,
      i & 2 ? c.max.y : c.min.y,
      i & 4 ? c.max.z : c.min.z,
    );
    if (!ConvexMesh.containsPoint(m, scratchCorner)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if `obb` is completely contained within convex mesh `m`. */
export function convexMeshContainsOBB(m: ReadonlyConvexMesh, obb: ReadonlyOBB3D): boolean {
  if (
    TriangleMesh.isEmpty(m) ||
    obb.halfExtents.x < 0 ||
    obb.halfExtents.y < 0 ||
    obb.halfExtents.z < 0
  ) {
    return false;
  }
  return obbAllCornersContain(obb, m, ConvexMesh.containsPoint);
}

/** Returns `true` if triangle `tri` is completely contained within convex mesh `m`. */
export function convexMeshContainsTriangle(
  m: ReadonlyConvexMesh,
  tri: ReadonlyTriangle3D,
): boolean {
  if (TriangleMesh.isEmpty(m)) {
    return false;
  }
  return (
    ConvexMesh.containsPoint(m, tri.a) &&
    ConvexMesh.containsPoint(m, tri.b) &&
    ConvexMesh.containsPoint(m, tri.c)
  );
}

/** Returns `true` if segment `seg` is completely contained within convex mesh `m`. */
export function convexMeshContainsSegment(m: ReadonlyConvexMesh, seg: ReadonlySegment3D): boolean {
  if (TriangleMesh.isEmpty(m)) {
    return false;
  }
  return ConvexMesh.containsPoint(m, seg.start) && ConvexMesh.containsPoint(m, seg.end);
}

/** Returns `true` if convex mesh `b` is completely contained within convex mesh `a`. */
export function convexMeshContainsConvexMesh(
  a: ReadonlyConvexMesh,
  b: ReadonlyConvexMesh,
): boolean {
  if (TriangleMesh.isEmpty(a) || TriangleMesh.isEmpty(b)) {
    return false;
  }
  const pos = b.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const pt = { x: 0, y: 0, z: 0 };
  for (let i = 0; i < len; i += 3) {
    pt.x = pos[i];
    pt.y = pos[i + 1];
    pt.z = pos[i + 2];
    if (!ConvexMesh.containsPoint(a, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if mesh `b` is completely contained within convex mesh `a`. */
export function convexMeshContainsTriangleMesh(
  a: ReadonlyConvexMesh,
  b: ReadonlyTriangleMesh,
): boolean {
  if (TriangleMesh.isEmpty(a) || TriangleMesh.isEmpty(b)) {
    return false;
  }
  const pos = b.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const pt = { x: 0, y: 0, z: 0 };
  for (let i = 0; i < len; i += 3) {
    pt.x = pos[i];
    pt.y = pos[i + 1];
    pt.z = pos[i + 2];
    if (!ConvexMesh.containsPoint(a, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if convex mesh `m` is completely contained within box `c`. */
export function aabbContainsConvexMesh(c: ReadonlyAABB3D, m: ReadonlyConvexMesh): boolean {
  return aabbContainsTriangleMesh(c, m);
}

/** Returns `true` if convex mesh `m` is completely contained within sphere `s`. */
export function sphereContainsConvexMesh(s: ReadonlySphere, m: ReadonlyConvexMesh): boolean {
  return sphereContainsTriangleMesh(s, m);
}

/** Returns `true` if convex mesh `m` is completely contained within `obb`. */
export function obbContainsConvexMesh(obb: ReadonlyOBB3D, m: ReadonlyConvexMesh): boolean {
  return obbContainsTriangleMesh(obb, m);
}

/** Returns `true` if convex mesh `m` is completely contained within frustum `f`. */
export function frustumContainsConvexMesh(f: ReadonlyFrustum, m: ReadonlyConvexMesh): boolean {
  return frustumContainsTriangleMesh(f, m);
}

/** Returns `true` if convex mesh `m` is completely contained within capsule `cap`. */
export function capsuleContainsConvexMesh(cap: ReadonlyCapsule3D, m: ReadonlyConvexMesh): boolean {
  return capsuleContainsTriangleMesh(cap, m);
}

/** Returns `true` if convex mesh `m` is completely contained within oriented capsule `cap`. */
export function orientedCapsuleContainsConvexMesh(
  cap: ReadonlyOrientedCapsule3D,
  m: ReadonlyConvexMesh,
): boolean {
  return orientedCapsuleContainsTriangleMesh(cap, m);
}

/** Returns `true` if convex mesh `m` is completely contained within cylinder `cyl`. */
export function cylinderContainsConvexMesh(cyl: ReadonlyCylinder, m: ReadonlyConvexMesh): boolean {
  return cylinderContainsTriangleMesh(cyl, m);
}

/** Returns `true` if convex mesh `m` is completely contained within cone `cone`. */
export function coneContainsConvexMesh(cone: ReadonlyCone, m: ReadonlyConvexMesh): boolean {
  return coneContainsTriangleMesh(cone, m);
}

/** Returns `true` if convex meshes `a` and `b` intersect or touch (broadphase AABB + 3D GJK). */
export function convexMeshIntersectsConvexMesh(
  a: ReadonlyConvexMesh,
  b: ReadonlyConvexMesh,
): boolean {
  if (TriangleMesh.isEmpty(a) || TriangleMesh.isEmpty(b)) {
    return false;
  }
  const boxA = TriangleMesh.getBounds(a, scratchBoxA);
  const boxB = TriangleMesh.getBounds(b, scratchBoxB);
  if (!aabbIntersectsAABB(boxA, boxB)) {
    return false;
  }
  return gjkIntersects3DRaw(a, ConvexMesh.getSupport, b, ConvexMesh.getSupport);
}

/** Returns `true` if convex mesh `m` and sphere `s` intersect or touch. */
export function convexMeshIntersectsSphere(m: ReadonlyConvexMesh, s: ReadonlySphere): boolean {
  if (TriangleMesh.isEmpty(m) || s.radius < 0) {
    return false;
  }
  return ConvexMesh.distanceToPoint(m, s.center) <= s.radius + GJK_EPS;
}

/** Returns `true` if convex mesh `m` and box `c` intersect or touch (broadphase AABB + 3D GJK). */
export function convexMeshIntersectsAABB(m: ReadonlyConvexMesh, c: ReadonlyAABB3D): boolean {
  if (TriangleMesh.isEmpty(m) || c.min.x > c.max.x || c.min.y > c.max.y || c.min.z > c.max.z) {
    return false;
  }
  const boxA = TriangleMesh.getBounds(m, scratchBoxA);
  if (!aabbIntersectsAABB(boxA, c)) {
    return false;
  }
  return gjkIntersects3DRaw(m, ConvexMesh.getSupport, c, AABB3D.getSupport);
}

/** Returns `true` if convex mesh `m` and `obb` intersect or touch (3D GJK). */
export function convexMeshIntersectsOBB(m: ReadonlyConvexMesh, obb: ReadonlyOBB3D): boolean {
  if (
    TriangleMesh.isEmpty(m) ||
    obb.halfExtents.x < 0 ||
    obb.halfExtents.y < 0 ||
    obb.halfExtents.z < 0
  ) {
    return false;
  }
  const boxA = TriangleMesh.getBounds(m, scratchBoxA);
  const boxB = OBB3D.getBounds(obb, scratchBoxB);
  if (!aabbIntersectsAABB(boxA, boxB)) {
    return false;
  }
  return gjkIntersects3DRaw(m, ConvexMesh.getSupport, obb, OBB3D.getSupport);
}

/** Returns `true` if convex mesh `m` intersects or touches plane `p`. */
export function convexMeshIntersectsPlane(m: ReadonlyConvexMesh, p: ReadonlyPlane): boolean {
  if (TriangleMesh.isEmpty(m) || (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0)) {
    return false;
  }
  const pos = m.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  const epsScaled = GJK_EPS * nLen;
  let hasPos = false;
  let hasNeg = false;
  for (let i = 0; i < len; i += 3) {
    const d = p.normal.x * pos[i] + p.normal.y * pos[i + 1] + p.normal.z * pos[i + 2] + p.constant;
    if (Math.abs(d) <= epsScaled) {
      return true;
    }
    if (d > 0) {
      hasPos = true;
    } else {
      hasNeg = true;
    }
    if (hasPos && hasNeg) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if convex mesh `m` and triangle `tri` intersect or touch (3D GJK). */
export function convexMeshIntersectsTriangle(
  m: ReadonlyConvexMesh,
  tri: ReadonlyTriangle3D,
): boolean {
  if (TriangleMesh.isEmpty(m)) {
    return false;
  }
  return gjkIntersects3DRaw(m, ConvexMesh.getSupport, tri, Triangle3D.getSupport);
}

/** Returns `true` if convex mesh `m` and segment `seg` intersect or touch. */
export function convexMeshIntersectsSegment(
  m: ReadonlyConvexMesh,
  seg: ReadonlySegment3D,
): boolean {
  return segmentIntersectConvexMesh(seg, m, discardVec3) !== null;
}

/** Returns `true` if convex mesh `m` and capsule `cap` intersect or touch (3D GJK). */
export function convexMeshIntersectsCapsule(
  m: ReadonlyConvexMesh,
  cap: ReadonlyCapsule3D,
): boolean {
  if (TriangleMesh.isEmpty(m) || cap.radius < 0) {
    return false;
  }
  return gjkIntersects3DRaw(m, ConvexMesh.getSupport, cap, Capsule3D.getSupport);
}

/** Returns `true` if convex mesh `m` and oriented capsule `cap` intersect or touch (3D GJK). */
export function convexMeshIntersectsOrientedCapsule(
  m: ReadonlyConvexMesh,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (TriangleMesh.isEmpty(m) || cap.radius < 0 || cap.halfHeight < 0) {
    return false;
  }
  return convexMeshIntersectsCapsule(m, orientedCapsule3DToCapsule(cap));
}

/** Returns `true` if convex mesh `m` and cylinder `cyl` intersect or touch (3D GJK). */
export function convexMeshIntersectsCylinder(
  m: ReadonlyConvexMesh,
  cyl: ReadonlyCylinder,
): boolean {
  if (TriangleMesh.isEmpty(m) || cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  return gjkIntersects3DRaw(m, ConvexMesh.getSupport, cyl, Cylinder.getSupport);
}

/** Returns `true` if convex mesh `m` and cone `cone` intersect or touch (3D GJK). */
export function convexMeshIntersectsCone(m: ReadonlyConvexMesh, cone: ReadonlyCone): boolean {
  if (TriangleMesh.isEmpty(m) || cone.radius < 0 || cone.height < 0) {
    return false;
  }
  return gjkIntersects3DRaw(m, ConvexMesh.getSupport, cone, Cone.getSupport);
}

/**
 * Returns `true` if convex mesh `m` and frustum `f` intersect or touch.
 *
 * Performs exact 3D GJK overlap testing (unlike the 6-plane conservative `frustumIntersects*`
 * helpers for primitive shapes).
 */
export function convexMeshIntersectsFrustum(m: ReadonlyConvexMesh, f: ReadonlyFrustum): boolean {
  if (TriangleMesh.isEmpty(m)) {
    return false;
  }
  const corners = getFrustumCornersForBounds(
    f,
    TriangleMesh.getBounds(m, scratchBoxA),
    scratchFrustumCorners,
  );
  if (corners === null) {
    return false;
  }
  return gjkIntersects3DRaw(m, ConvexMesh.getSupport, corners, pointCloudSupport3D);
}

/** Returns `true` if `ray` intersects convex mesh `m`. */
export function rayIntersectsConvexMesh(ray: ReadonlyRay3D, m: ReadonlyConvexMesh): boolean {
  return rayIntersectConvexMesh(ray, m, discardVec3) !== null;
}

/** Returns `true` if segment `seg` intersects convex mesh `m`. */
export function segmentIntersectsConvexMesh(
  seg: ReadonlySegment3D,
  m: ReadonlyConvexMesh,
): boolean {
  return segmentIntersectConvexMesh(seg, m, discardVec3) !== null;
}

/** Returns `true` if infinite line `l` intersects convex mesh `m`. */
export function lineIntersectsConvexMesh(l: ReadonlyLine3D, m: ReadonlyConvexMesh): boolean {
  return lineIntersectConvexMesh(l, m, discardVec3) !== null;
}

/**
 * Computes the closest intersection point along `ray` against convex mesh `m` into `out`,
 * or `null` if disjoint (uses half-space clipping).
 */
export function rayIntersectConvexMesh(
  ray: ReadonlyRay3D,
  m: ReadonlyConvexMesh,
  out = new Vec3(),
): Vec3 | null {
  if (TriangleMesh.isEmpty(m)) {
    return null;
  }
  return linearIntersectConvexMesh3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    m,
    0,
    Infinity,
    out,
  );
}

/**
 * Computes the first intersection point along segment `seg` against convex mesh `m` into `out`,
 * or `null` if disjoint (uses half-space clipping).
 */
export function segmentIntersectConvexMesh(
  seg: ReadonlySegment3D,
  m: ReadonlyConvexMesh,
  out = new Vec3(),
): Vec3 | null {
  if (TriangleMesh.isEmpty(m)) {
    return null;
  }
  return linearIntersectConvexMesh3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    m,
    0,
    1,
    out,
  );
}

/**
 * Computes the first intersection point along `l.direction` of infinite line `l` against
 * convex mesh `m` into `out`, or `null` if disjoint (uses half-space clipping).
 */
export function lineIntersectConvexMesh(
  l: ReadonlyLine3D,
  m: ReadonlyConvexMesh,
  out = new Vec3(),
): Vec3 | null {
  if (TriangleMesh.isEmpty(m)) {
    return null;
  }
  return linearIntersectConvexMesh3D(
    l.origin.x,
    l.origin.y,
    l.origin.z,
    l.direction.x,
    l.direction.y,
    l.direction.z,
    m,
    -Infinity,
    Infinity,
    out,
  );
}
