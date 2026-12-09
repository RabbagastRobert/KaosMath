import type { ReadonlyBezier3D } from "../../curves/Bezier3D.js";
import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyCapsule3D } from "../../geometry/3d/Capsule3D.js";
import type { ReadonlyCone } from "../../geometry/3d/Cone.js";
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
import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { OBB3D } from "../../geometry/3d/OBB3D.js";
import { OrientedCapsule3D } from "../../geometry/3d/OrientedCapsule3D.js";
import { Plane } from "../../geometry/3d/Plane.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  convexContainsBezier3D,
  discardVec3,
  obb3DLocalBox,
  obb3DPlaneProjectedRadius,
  obb3DWorldToLocalDir,
  obbAllCornersContain,
  orientedCapsule3DToCapsule,
  planeCheckOBBContain,
  planeCheckOBBIntersect,
  segmentToBoxDistanceSq3D,
} from "./_helpers.js";
import { bezierIntersectsAABB } from "./bezier.js";
import { lineIntersectAABB } from "./line.js";
import {
  aabbContainsPoint,
  cylinderContainsPoint,
  rayIntersectAABB,
  segmentIntersectAABB,
  segmentIntersectsAABB,
  sphereContainsPoint,
  triangleIntersectsAABB,
} from "./primitives.js";
import { capsuleContainsPoint, coneContainsPoint } from "./shapes.js";

/** Returns `true` if `obb` contains `p` (inclusive of surface, `false` if empty). */
export function obbContainsPoint(obb: ReadonlyOBB3D, p: ReadonlyVec3): boolean {
  return OBB3D.containsPoint(obb, p);
}

/** Returns `true` if `a` fully contains `b` (`false` if either is empty). */
export function obbContainsOBB(a: ReadonlyOBB3D, b: ReadonlyOBB3D): boolean {
  if (OBB3D.isEmpty(a) || OBB3D.isEmpty(b)) {
    return false;
  }
  return obbAllCornersContain(b, a, OBB3D.containsPoint);
}

/** Returns `true` if `obb` fully contains box `c` (`false` if either is empty). */
export function obbContainsAABB(obb: ReadonlyOBB3D, c: ReadonlyAABB3D): boolean {
  if (OBB3D.isEmpty(obb) || c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  return (
    OBB3D.containsPoint(obb, { x: c.min.x, y: c.min.y, z: c.min.z }) &&
    OBB3D.containsPoint(obb, { x: c.max.x, y: c.min.y, z: c.min.z }) &&
    OBB3D.containsPoint(obb, { x: c.min.x, y: c.max.y, z: c.min.z }) &&
    OBB3D.containsPoint(obb, { x: c.max.x, y: c.max.y, z: c.min.z }) &&
    OBB3D.containsPoint(obb, { x: c.min.x, y: c.min.y, z: c.max.z }) &&
    OBB3D.containsPoint(obb, { x: c.max.x, y: c.min.y, z: c.max.z }) &&
    OBB3D.containsPoint(obb, { x: c.min.x, y: c.max.y, z: c.max.z }) &&
    OBB3D.containsPoint(obb, { x: c.max.x, y: c.max.y, z: c.max.z })
  );
}

/** Returns `true` if `obb` fully contains sphere `s` (`false` if `obb` is empty or `s.radius < 0`). */
export function obbContainsSphere(obb: ReadonlyOBB3D, s: ReadonlySphere): boolean {
  if (OBB3D.isEmpty(obb) || s.radius < 0) {
    return false;
  }
  const local = OBB3D.worldToLocal(obb, s.center);
  return (
    Math.abs(local.x) + s.radius <= obb.halfExtents.x &&
    Math.abs(local.y) + s.radius <= obb.halfExtents.y &&
    Math.abs(local.z) + s.radius <= obb.halfExtents.z
  );
}

/** Returns `true` if `obb` fully contains segment `seg`. */
export function obbContainsSegment(obb: ReadonlyOBB3D, seg: ReadonlySegment3D): boolean {
  return OBB3D.containsPoint(obb, seg.start) && OBB3D.containsPoint(obb, seg.end);
}

/** Returns `true` if `obb` fully contains triangle `t`. */
export function obbContainsTriangle(obb: ReadonlyOBB3D, t: ReadonlyTriangle3D): boolean {
  return (
    OBB3D.containsPoint(obb, t.a) && OBB3D.containsPoint(obb, t.b) && OBB3D.containsPoint(obb, t.c)
  );
}

/** Returns `true` if `obb` fully contains capsule `cap`. */
export function obbContainsCapsule(obb: ReadonlyOBB3D, cap: ReadonlyCapsule3D): boolean {
  if (OBB3D.isEmpty(obb) || cap.radius < 0) {
    return false;
  }
  return (
    obbContainsSphere(obb, { center: cap.start, radius: cap.radius }) &&
    obbContainsSphere(obb, { center: cap.end, radius: cap.radius })
  );
}

/** Returns `true` if `obb` fully contains oriented capsule `cap`. */
export function obbContainsOrientedCapsule(
  obb: ReadonlyOBB3D,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (OBB3D.isEmpty(obb) || OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return obbContainsCapsule(obb, orientedCapsule3DToCapsule(cap));
}

/** Returns `true` if `obb` fully contains Bézier curve `b`. */
export function obbContainsBezier(obb: ReadonlyOBB3D, b: ReadonlyBezier3D): boolean {
  if (OBB3D.isEmpty(obb)) {
    return false;
  }
  return convexContainsBezier3D(b, (p) => OBB3D.containsPoint(obb, p));
}

/** Returns `true` if box `c` fully contains `obb`. */
export function aabbContainsOBB(c: ReadonlyAABB3D, obb: ReadonlyOBB3D): boolean {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z || OBB3D.isEmpty(obb)) {
    return false;
  }
  return obbAllCornersContain(obb, c, aabbContainsPoint);
}

/** Returns `true` if sphere `s` fully contains `obb`. */
export function sphereContainsOBB(s: ReadonlySphere, obb: ReadonlyOBB3D): boolean {
  if (s.radius < 0 || OBB3D.isEmpty(obb)) {
    return false;
  }
  return obbAllCornersContain(obb, s, sphereContainsPoint);
}

/** Returns `true` if cylinder `cyl` fully contains `obb`. */
export function cylinderContainsOBB(cyl: ReadonlyCylinder, obb: ReadonlyOBB3D): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || OBB3D.isEmpty(obb)) {
    return false;
  }
  return obbAllCornersContain(obb, cyl, cylinderContainsPoint);
}

/** Returns `true` if capsule `cap` fully contains `obb`. */
export function capsuleContainsOBB(cap: ReadonlyCapsule3D, obb: ReadonlyOBB3D): boolean {
  if (cap.radius < 0 || OBB3D.isEmpty(obb)) {
    return false;
  }
  return obbAllCornersContain(obb, cap, capsuleContainsPoint);
}

/** Returns `true` if cone `cone` fully contains `obb`. */
export function coneContainsOBB(cone: ReadonlyCone, obb: ReadonlyOBB3D): boolean {
  if (cone.radius < 0 || cone.height < 0 || OBB3D.isEmpty(obb)) {
    return false;
  }
  return obbAllCornersContain(obb, cone, coneContainsPoint);
}

/** Returns `true` if frustum `f` (outward normals) completely contains `obb`. */
export function frustumContainsOBB(f: ReadonlyFrustum, obb: ReadonlyOBB3D): boolean {
  if (!(
    obb.halfExtents.x >= 0 &&
    obb.halfExtents.y >= 0 &&
    obb.halfExtents.z >= 0 &&
    Number.isFinite(obb.center.x) &&
    Number.isFinite(obb.center.y) &&
    Number.isFinite(obb.center.z)
  )) {
    return false;
  }
  return (
    planeCheckOBBContain(f.left, obb) &&
    planeCheckOBBContain(f.right, obb) &&
    planeCheckOBBContain(f.bottom, obb) &&
    planeCheckOBBContain(f.top, obb) &&
    planeCheckOBBContain(f.near, obb) &&
    planeCheckOBBContain(f.far, obb)
  );
}

/** Returns `true` if `a` and `b` intersect. */
export function obbIntersectsOBB(a: ReadonlyOBB3D, b: ReadonlyOBB3D): boolean {
  return OBB3D.intersects(a, b);
}

/** Returns `true` if `obb` intersects box `c`. */
export function obbIntersectsAABB(obb: ReadonlyOBB3D, c: ReadonlyAABB3D): boolean {
  if (OBB3D.isEmpty(obb) || c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  return OBB3D.intersects(obb, {
    center: {
      x: (c.min.x + c.max.x) * 0.5,
      y: (c.min.y + c.max.y) * 0.5,
      z: (c.min.z + c.max.z) * 0.5,
    },
    halfExtents: {
      x: (c.max.x - c.min.x) * 0.5,
      y: (c.max.y - c.min.y) * 0.5,
      z: (c.max.z - c.min.z) * 0.5,
    },
    rotation: { x: 0, y: 0, z: 0, w: 1 },
  });
}

/** Returns `true` if `obb` intersects sphere `s`. */
export function obbIntersectsSphere(obb: ReadonlyOBB3D, s: ReadonlySphere): boolean {
  if (OBB3D.isEmpty(obb) || s.radius < 0) {
    return false;
  }
  return OBB3D.distanceToPoint(obb, s.center) <= s.radius;
}

/** Returns `true` if `obb` intersects plane `p`. */
export function obbIntersectsPlane(obb: ReadonlyOBB3D, p: ReadonlyPlane): boolean {
  if (OBB3D.isEmpty(obb) || (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0)) {
    return false;
  }
  const r = obb3DPlaneProjectedRadius(obb, p.normal);
  return Math.abs(Plane.distanceToPoint(p, obb.center)) <= r;
}

/** Returns `true` if `obb` intersects line segment `seg`. */
export function obbIntersectsSegment(obb: ReadonlyOBB3D, seg: ReadonlySegment3D): boolean {
  if (OBB3D.isEmpty(obb)) {
    return false;
  }
  const localSeg: ReadonlySegment3D = {
    start: OBB3D.worldToLocal(obb, seg.start),
    end: OBB3D.worldToLocal(obb, seg.end),
  };
  return segmentIntersectsAABB(localSeg, obb3DLocalBox(obb));
}

/** Returns `true` if `obb` intersects triangle `t`. */
export function obbIntersectsTriangle(obb: ReadonlyOBB3D, t: ReadonlyTriangle3D): boolean {
  if (OBB3D.isEmpty(obb)) {
    return false;
  }
  const localTri: ReadonlyTriangle3D = {
    a: OBB3D.worldToLocal(obb, t.a),
    b: OBB3D.worldToLocal(obb, t.b),
    c: OBB3D.worldToLocal(obb, t.c),
  };
  return triangleIntersectsAABB(localTri, obb3DLocalBox(obb));
}

/** Returns `true` if `obb` intersects capsule `cap`. */
export function obbIntersectsCapsule(obb: ReadonlyOBB3D, cap: ReadonlyCapsule3D): boolean {
  if (OBB3D.isEmpty(obb) || cap.radius < 0) {
    return false;
  }
  const localSeg: ReadonlySegment3D = {
    start: OBB3D.worldToLocal(obb, cap.start),
    end: OBB3D.worldToLocal(obb, cap.end),
  };
  return segmentToBoxDistanceSq3D(localSeg, obb3DLocalBox(obb)) <= cap.radius * cap.radius;
}

/** Returns `true` if `obb` intersects oriented capsule `cap`. */
export function obbIntersectsOrientedCapsule(
  obb: ReadonlyOBB3D,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (OBB3D.isEmpty(obb) || OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return obbIntersectsCapsule(obb, orientedCapsule3DToCapsule(cap));
}

/**
 * Returns `true` if frustum `f` (outward normals) intersects `obb`.
 *
 * Uses fast 6-plane conservative culling (zero false negatives; may report rare false positives
 * for OBBs outside frustum edges/corners).
 */
export function frustumIntersectsOBB(f: ReadonlyFrustum, obb: ReadonlyOBB3D): boolean {
  if (!(
    obb.halfExtents.x >= 0 &&
    obb.halfExtents.y >= 0 &&
    obb.halfExtents.z >= 0 &&
    Number.isFinite(obb.center.x) &&
    Number.isFinite(obb.center.y) &&
    Number.isFinite(obb.center.z)
  )) {
    return false;
  }
  return (
    planeCheckOBBIntersect(f.left, obb) &&
    planeCheckOBBIntersect(f.right, obb) &&
    planeCheckOBBIntersect(f.bottom, obb) &&
    planeCheckOBBIntersect(f.top, obb) &&
    planeCheckOBBIntersect(f.near, obb) &&
    planeCheckOBBIntersect(f.far, obb)
  );
}

/** Returns `true` if `obb` intersects Bézier curve `b`. */
export function obbIntersectsBezier(obb: ReadonlyOBB3D, b: ReadonlyBezier3D): boolean {
  if (OBB3D.isEmpty(obb)) {
    return false;
  }
  const localBezier: ReadonlyBezier3D = {
    p0: OBB3D.worldToLocal(obb, b.p0),
    p1: OBB3D.worldToLocal(obb, b.p1),
    p2: OBB3D.worldToLocal(obb, b.p2),
    p3: OBB3D.worldToLocal(obb, b.p3),
  };
  return bezierIntersectsAABB(localBezier, obb3DLocalBox(obb));
}

/** Returns `true` if `ray` intersects `obb`. */
export function rayIntersectsOBB(ray: ReadonlyRay3D, obb: ReadonlyOBB3D): boolean {
  return rayIntersectOBB(ray, obb, discardVec3) !== null;
}

/** Returns `true` if infinite line `l` intersects `obb`. */
export function lineIntersectsOBB(l: ReadonlyLine3D, obb: ReadonlyOBB3D): boolean {
  return lineIntersectOBB(l, obb, discardVec3) !== null;
}

/**
 * Computes the closest intersection point of `ray` against `obb` into `out`,
 * or `null` if disjoint.
 */
export function rayIntersectOBB(
  ray: ReadonlyRay3D,
  obb: ReadonlyOBB3D,
  out = new Vec3(),
): Vec3 | null {
  if (OBB3D.isEmpty(obb)) {
    return null;
  }
  const localRay: ReadonlyRay3D = {
    origin: OBB3D.worldToLocal(obb, ray.origin),
    direction: obb3DWorldToLocalDir(obb, ray.direction),
  };
  const hit = rayIntersectAABB(localRay, obb3DLocalBox(obb), out);
  if (hit === null) {
    return null;
  }
  return OBB3D.localToWorld(obb, hit, out);
}

/**
 * Computes the closest intersection point along segment `seg` against `obb` into `out`,
 * or `null` if disjoint.
 */
export function segmentIntersectOBB(
  seg: ReadonlySegment3D,
  obb: ReadonlyOBB3D,
  out = new Vec3(),
): Vec3 | null {
  if (OBB3D.isEmpty(obb)) {
    return null;
  }
  const localSeg: ReadonlySegment3D = {
    start: OBB3D.worldToLocal(obb, seg.start),
    end: OBB3D.worldToLocal(obb, seg.end),
  };
  const hit = segmentIntersectAABB(localSeg, obb3DLocalBox(obb), out);
  if (hit === null) {
    return null;
  }
  return OBB3D.localToWorld(obb, hit, out);
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against `obb` into `out`, or `null` if disjoint.
 */
export function lineIntersectOBB(
  l: ReadonlyLine3D,
  obb: ReadonlyOBB3D,
  out = new Vec3(),
): Vec3 | null {
  if (OBB3D.isEmpty(obb)) {
    return null;
  }
  const localLine: ReadonlyLine3D = {
    origin: OBB3D.worldToLocal(obb, l.origin),
    direction: obb3DWorldToLocalDir(obb, l.direction),
  };
  const hit = lineIntersectAABB(localLine, obb3DLocalBox(obb), out);
  if (hit === null) {
    return null;
  }
  return OBB3D.localToWorld(obb, hit, out);
}
