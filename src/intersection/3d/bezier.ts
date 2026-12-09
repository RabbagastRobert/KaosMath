import type { ReadonlyBezier3D } from "../../curves/Bezier3D.js";
import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyCapsule3D } from "../../geometry/3d/Capsule3D.js";
import type { ReadonlyCone } from "../../geometry/3d/Cone.js";
import type { ReadonlyCylinder } from "../../geometry/3d/Cylinder.js";
import type { ReadonlyFrustum } from "../../geometry/3d/Frustum.js";
import type { ReadonlyLine3D } from "../../geometry/3d/Line3D.js";
import type { ReadonlyPlane } from "../../geometry/3d/Plane.js";
import type { ReadonlyRay3D } from "../../geometry/3d/Ray3D.js";
import type { ReadonlySegment3D } from "../../geometry/3d/Segment3D.js";
import type { ReadonlySphere } from "../../geometry/3d/Sphere.js";
import type { ReadonlyTriangle3D } from "../../geometry/3d/Triangle3D.js";
import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { Bezier3D } from "../../curves/Bezier3D.js";
import { AABB3D } from "../../geometry/3d/AABB3D.js";
import { Plane } from "../../geometry/3d/Plane.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  bezierIntersectsBezier3DRec,
  bezierIntersectsBox3DRec,
  bezierIntersectsCapsule3DRec,
  bezierIntersectsCone3DRec,
  bezierIntersectsCylinder3DRec,
  bezierIntersectsSphere3DRec,
  bezierIntersectsTriangle3DRec,
  convexContainsBezier3D,
  discardVec3,
  frustumIntersectsBezier3DRec,
  linearIntersectBezier3D,
  solveCubicInUnitInterval3D,
} from "./_helpers.js";
import { aabbContainsAABB, cylinderContainsPoint, sphereContainsPoint } from "./primitives.js";
import { capsuleContainsPoint, coneContainsPoint, frustumContainsPoint } from "./shapes.js";

const scratchBezierBounds = /* @__PURE__ */ new AABB3D();

/** Returns `true` if `p` lies on Bézier curve `b` within `epsilon`. */
export function bezierContainsPoint(
  b: ReadonlyBezier3D,
  p: ReadonlyVec3,
  epsilon = Bezier3D.EPSILON,
): boolean {
  if (epsilon < 0) {
    return false;
  }
  return Bezier3D.distanceToPointSq(b, p) <= epsilon * epsilon;
}

/** Returns `true` if box `c` completely contains Bézier curve `b`. */
export function aabbContainsBezier(c: ReadonlyAABB3D, b: ReadonlyBezier3D): boolean {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  const bounds = Bezier3D.getBounds(b, scratchBezierBounds);
  return aabbContainsAABB(c, bounds);
}

/** Returns `true` if sphere `s` completely contains Bézier curve `b`. */
export function sphereContainsBezier(s: ReadonlySphere, b: ReadonlyBezier3D): boolean {
  if (s.radius < 0) {
    return false;
  }
  return convexContainsBezier3D(b, (p) => sphereContainsPoint(s, p));
}

/** Returns `true` if cylinder `cyl` completely contains Bézier curve `b`. */
export function cylinderContainsBezier(cyl: ReadonlyCylinder, b: ReadonlyBezier3D): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  return convexContainsBezier3D(b, (p) => cylinderContainsPoint(cyl, p));
}

/** Returns `true` if capsule `cap` completely contains Bézier curve `b`. */
export function capsuleContainsBezier(cap: ReadonlyCapsule3D, b: ReadonlyBezier3D): boolean {
  if (cap.radius < 0) {
    return false;
  }
  return convexContainsBezier3D(b, (p) => capsuleContainsPoint(cap, p));
}

/** Returns `true` if cone `cone` completely contains Bézier curve `b`. */
export function coneContainsBezier(cone: ReadonlyCone, b: ReadonlyBezier3D): boolean {
  if (cone.radius < 0 || cone.height < 0) {
    return false;
  }
  return convexContainsBezier3D(b, (p) => coneContainsPoint(cone, p));
}

/** Returns `true` if frustum `f` (outward normals) completely contains Bézier curve `b`. */
export function frustumContainsBezier(f: ReadonlyFrustum, b: ReadonlyBezier3D): boolean {
  return convexContainsBezier3D(b, (p) => frustumContainsPoint(f, p));
}

/** Returns `true` if plane `p` intersects Bézier curve `b`. */
export function planeIntersectsBezier(p: ReadonlyPlane, b: ReadonlyBezier3D): boolean {
  return planeIntersectBezier(p, b, discardVec3) !== null;
}

/**
 * Computes the first intersection point (minimum curve parameter `t in [0, 1]`) of plane `p`
 * against Bézier curve `b` into `out`, or `null` if disjoint.
 */
export function planeIntersectBezier(
  p: ReadonlyPlane,
  b: ReadonlyBezier3D,
  out = new Vec3(),
): Vec3 | null {
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return null;
  }
  const d0 = Plane.signedDistanceToPoint(p, b.p0);
  const d1 = Plane.signedDistanceToPoint(p, b.p1);
  const d2 = Plane.signedDistanceToPoint(p, b.p2);
  const d3 = Plane.signedDistanceToPoint(p, b.p3);

  if (
    Math.abs(d0) <= 1e-9 &&
    Math.abs(d1) <= 1e-9 &&
    Math.abs(d2) <= 1e-9 &&
    Math.abs(d3) <= 1e-9
  ) {
    return out.set(b.p0.x, b.p0.y, b.p0.z);
  }

  const roots = solveCubicInUnitInterval3D(
    -d0 + 3 * d1 - 3 * d2 + d3,
    3 * d0 - 6 * d1 + 3 * d2,
    -3 * d0 + 3 * d1,
    d0,
  );
  if (roots.length === 0) {
    return null;
  }
  let bestT = roots[0];
  for (let i = 1; i < roots.length; i++) {
    if (roots[i] < bestT) {
      bestT = roots[i];
    }
  }
  return Bezier3D.at(b, bestT, out);
}

/** Returns `true` if Bézier curve `b` intersects sphere `s`. */
export function bezierIntersectsSphere(b: ReadonlyBezier3D, s: ReadonlySphere): boolean {
  if (s.radius < 0) {
    return false;
  }
  return bezierIntersectsSphere3DRec(b, s, 0);
}

/** Returns `true` if Bézier curve `b` intersects box `c`. */
export function bezierIntersectsAABB(b: ReadonlyBezier3D, c: ReadonlyAABB3D): boolean {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  return bezierIntersectsBox3DRec(b, c, 0);
}

/** Returns `true` if Bézier curve `b` intersects capsule `cap`. */
export function bezierIntersectsCapsule(b: ReadonlyBezier3D, cap: ReadonlyCapsule3D): boolean {
  if (cap.radius < 0) {
    return false;
  }
  return bezierIntersectsCapsule3DRec(b, cap, 0);
}

/** Returns `true` if Bézier curve `b` intersects cylinder `cyl`. */
export function bezierIntersectsCylinder(b: ReadonlyBezier3D, cyl: ReadonlyCylinder): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  return bezierIntersectsCylinder3DRec(b, cyl, 0);
}

/** Returns `true` if Bézier curve `b` intersects cone `cone`. */
export function bezierIntersectsCone(b: ReadonlyBezier3D, cone: ReadonlyCone): boolean {
  if (cone.radius < 0 || cone.height < 0) {
    return false;
  }
  return bezierIntersectsCone3DRec(b, cone, 0);
}

/** Returns `true` if Bézier curve `b` intersects triangle `t`. */
export function bezierIntersectsTriangle(b: ReadonlyBezier3D, t: ReadonlyTriangle3D): boolean {
  return bezierIntersectsTriangle3DRec(b, t, 0);
}

/** Returns `true` if frustum `f` (outward normals) intersects Bézier curve `b`. */
export function frustumIntersectsBezier(f: ReadonlyFrustum, b: ReadonlyBezier3D): boolean {
  return frustumIntersectsBezier3DRec(f, b, 0);
}

/** Returns `true` if 3D Bézier curves `a` and `b` come within `epsilon` of each other. */
export function bezierIntersectsBezier(
  a: ReadonlyBezier3D,
  b: ReadonlyBezier3D,
  epsilon = Bezier3D.EPSILON,
): boolean {
  if (epsilon < 0) {
    return false;
  }
  return bezierIntersectsBezier3DRec(a, b, epsilon, epsilon * epsilon, 0);
}

/** Returns `true` if `ray` comes within `epsilon` of Bézier curve `b`. */
export function rayIntersectsBezier(
  ray: ReadonlyRay3D,
  b: ReadonlyBezier3D,
  epsilon = Bezier3D.EPSILON,
): boolean {
  return rayIntersectBezier(ray, b, epsilon, discardVec3) !== null;
}

/** Returns `true` if segment `seg` comes within `epsilon` of Bézier curve `b`. */
export function segmentIntersectsBezier(
  seg: ReadonlySegment3D,
  b: ReadonlyBezier3D,
  epsilon = Bezier3D.EPSILON,
): boolean {
  return segmentIntersectBezier(seg, b, epsilon, discardVec3) !== null;
}

/** Returns `true` if infinite line `l` comes within `epsilon` of Bézier curve `b`. */
export function lineIntersectsBezier(
  l: ReadonlyLine3D,
  b: ReadonlyBezier3D,
  epsilon = Bezier3D.EPSILON,
): boolean {
  return lineIntersectBezier(l, b, epsilon, discardVec3) !== null;
}

/**
 * Computes the closest intersection point along `ray` against Bézier curve `b` (within `epsilon`)
 * into `out`, or `null` if disjoint.
 */
export function rayIntersectBezier(
  ray: ReadonlyRay3D,
  b: ReadonlyBezier3D,
  epsilon = Bezier3D.EPSILON,
  out = new Vec3(),
): Vec3 | null {
  return linearIntersectBezier3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    b,
    0,
    Infinity,
    epsilon,
    out,
  );
}

/**
 * Computes the closest intersection point along segment `seg` against Bézier curve `b` (within `epsilon`)
 * into `out`, or `null` if disjoint.
 */
export function segmentIntersectBezier(
  seg: ReadonlySegment3D,
  b: ReadonlyBezier3D,
  epsilon = Bezier3D.EPSILON,
  out = new Vec3(),
): Vec3 | null {
  return linearIntersectBezier3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    b,
    0,
    1,
    epsilon,
    out,
  );
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against Bézier curve `b` (within `epsilon`) into `out`, or `null` if disjoint.
 */
export function lineIntersectBezier(
  l: ReadonlyLine3D,
  b: ReadonlyBezier3D,
  epsilon = Bezier3D.EPSILON,
  out = new Vec3(),
): Vec3 | null {
  return linearIntersectBezier3D(
    l.origin.x,
    l.origin.y,
    l.origin.z,
    l.direction.x,
    l.direction.y,
    l.direction.z,
    b,
    -Infinity,
    Infinity,
    epsilon,
    out,
  );
}
