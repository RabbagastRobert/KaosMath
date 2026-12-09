import type { ReadonlyBezier3D } from "../../curves/Bezier3D.js";
import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyCapsule3D } from "../../geometry/3d/Capsule3D.js";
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
import { Capsule3D } from "../../geometry/3d/Capsule3D.js";
import { OBB3D } from "../../geometry/3d/OBB3D.js";
import { OrientedCapsule3D } from "../../geometry/3d/OrientedCapsule3D.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  convexContainsBezier3D,
  obbAllCornersContain,
  orientedCapsule3DToCapsule,
  segmentToBoxDistanceSq3D,
} from "./_helpers.js";
import { bezierIntersectsCapsule } from "./bezier.js";
import { lineIntersectCapsule, lineIntersectsCapsule } from "./line.js";
import {
  aabbContainsCapsule,
  capsuleContainsSphere,
  capsuleIntersectsCapsule,
  capsuleIntersectsPlane,
  capsuleIntersectsSegment,
  capsuleIntersectsSphere,
  capsuleIntersectsTriangle,
  frustumContainsSphere,
  frustumIntersectsCapsule,
  rayIntersectCapsule,
  rayIntersectsCapsule,
  sphereContainsCapsule,
} from "./shapes.js";

const scratchOrientedCapB = /* @__PURE__ */ new Capsule3D();

/** Returns `true` if `cap` contains `p` (inclusive of surface, `false` if empty). */
export function orientedCapsuleContainsPoint(
  cap: ReadonlyOrientedCapsule3D,
  p: ReadonlyVec3,
): boolean {
  return OrientedCapsule3D.containsPoint(cap, p);
}

/** Returns `true` if `cap` completely contains sphere `s`. */
export function orientedCapsuleContainsSphere(
  cap: ReadonlyOrientedCapsule3D,
  s: ReadonlySphere,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap) || s.radius < 0) {
    return false;
  }
  return capsuleContainsSphere(orientedCapsule3DToCapsule(cap), s);
}

/** Returns `true` if `cap` completely contains box `c`. */
export function orientedCapsuleContainsAABB(
  cap: ReadonlyOrientedCapsule3D,
  c: ReadonlyAABB3D,
): boolean {
  if (
    OrientedCapsule3D.isEmpty(cap) ||
    c.max.x < c.min.x ||
    c.max.y < c.min.y ||
    c.max.z < c.min.z
  ) {
    return false;
  }
  return (
    OrientedCapsule3D.containsPoint(cap, { x: c.min.x, y: c.min.y, z: c.min.z }) &&
    OrientedCapsule3D.containsPoint(cap, { x: c.max.x, y: c.min.y, z: c.min.z }) &&
    OrientedCapsule3D.containsPoint(cap, { x: c.min.x, y: c.max.y, z: c.min.z }) &&
    OrientedCapsule3D.containsPoint(cap, { x: c.max.x, y: c.max.y, z: c.min.z }) &&
    OrientedCapsule3D.containsPoint(cap, { x: c.min.x, y: c.min.y, z: c.max.z }) &&
    OrientedCapsule3D.containsPoint(cap, { x: c.max.x, y: c.min.y, z: c.max.z }) &&
    OrientedCapsule3D.containsPoint(cap, { x: c.min.x, y: c.max.y, z: c.max.z }) &&
    OrientedCapsule3D.containsPoint(cap, { x: c.max.x, y: c.max.y, z: c.max.z })
  );
}

/** Returns `true` if `cap` completely contains `obb`. */
export function orientedCapsuleContainsOBB(
  cap: ReadonlyOrientedCapsule3D,
  obb: ReadonlyOBB3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap) || OBB3D.isEmpty(obb)) {
    return false;
  }
  return obbAllCornersContain(obb, cap, OrientedCapsule3D.containsPoint);
}

/** Returns `true` if `cap` completely contains segment `seg`. */
export function orientedCapsuleContainsSegment(
  cap: ReadonlyOrientedCapsule3D,
  seg: ReadonlySegment3D,
): boolean {
  return (
    OrientedCapsule3D.containsPoint(cap, seg.start) && OrientedCapsule3D.containsPoint(cap, seg.end)
  );
}

/** Returns `true` if `cap` completely contains triangle `t`. */
export function orientedCapsuleContainsTriangle(
  cap: ReadonlyOrientedCapsule3D,
  t: ReadonlyTriangle3D,
): boolean {
  return (
    OrientedCapsule3D.containsPoint(cap, t.a) &&
    OrientedCapsule3D.containsPoint(cap, t.b) &&
    OrientedCapsule3D.containsPoint(cap, t.c)
  );
}

/** Returns `true` if `a` completely contains capsule `b`. */
export function orientedCapsuleContainsCapsule(
  a: ReadonlyOrientedCapsule3D,
  b: ReadonlyCapsule3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(a) || b.radius < 0) {
    return false;
  }
  const capA = orientedCapsule3DToCapsule(a);
  return (
    capsuleContainsSphere(capA, { center: b.start, radius: b.radius }) &&
    capsuleContainsSphere(capA, { center: b.end, radius: b.radius })
  );
}

/** Returns `true` if `a` completely contains oriented capsule `b`. */
export function orientedCapsuleContainsOrientedCapsule(
  a: ReadonlyOrientedCapsule3D,
  b: ReadonlyOrientedCapsule3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(a) || OrientedCapsule3D.isEmpty(b)) {
    return false;
  }
  return orientedCapsuleContainsCapsule(a, orientedCapsule3DToCapsule(b, scratchOrientedCapB));
}

/** Returns `true` if `cap` completely contains Bézier curve `b`. */
export function orientedCapsuleContainsBezier(
  cap: ReadonlyOrientedCapsule3D,
  b: ReadonlyBezier3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return convexContainsBezier3D(b, (p) => OrientedCapsule3D.containsPoint(cap, p));
}

/** Returns `true` if sphere `s` completely contains oriented capsule `cap`. */
export function sphereContainsOrientedCapsule(
  s: ReadonlySphere,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (s.radius < 0 || OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return sphereContainsCapsule(s, orientedCapsule3DToCapsule(cap));
}

/** Returns `true` if box `c` completely contains oriented capsule `cap`. */
export function aabbContainsOrientedCapsule(
  c: ReadonlyAABB3D,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (
    c.max.x < c.min.x ||
    c.max.y < c.min.y ||
    c.max.z < c.min.z ||
    OrientedCapsule3D.isEmpty(cap)
  ) {
    return false;
  }
  return aabbContainsCapsule(c, orientedCapsule3DToCapsule(cap));
}

/** Returns `true` if capsule `a` completely contains oriented capsule `b`. */
export function capsuleContainsOrientedCapsule(
  a: ReadonlyCapsule3D,
  b: ReadonlyOrientedCapsule3D,
): boolean {
  if (a.radius < 0 || OrientedCapsule3D.isEmpty(b)) {
    return false;
  }
  const capB = orientedCapsule3DToCapsule(b);
  return (
    capsuleContainsSphere(a, { center: capB.start, radius: capB.radius }) &&
    capsuleContainsSphere(a, { center: capB.end, radius: capB.radius })
  );
}

/** Returns `true` if frustum `f` (outward normals) completely contains oriented capsule `cap`. */
export function frustumContainsOrientedCapsule(
  f: ReadonlyFrustum,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  const c = orientedCapsule3DToCapsule(cap);
  return (
    frustumContainsSphere(f, { center: c.start, radius: c.radius }) &&
    frustumContainsSphere(f, { center: c.end, radius: c.radius })
  );
}

/** Returns `true` if `a` and `b` intersect. */
export function orientedCapsuleIntersectsOrientedCapsule(
  a: ReadonlyOrientedCapsule3D,
  b: ReadonlyOrientedCapsule3D,
): boolean {
  return OrientedCapsule3D.intersects(a, b);
}

/** Returns `true` if `oc` intersects capsule `cap`. */
export function orientedCapsuleIntersectsCapsule(
  oc: ReadonlyOrientedCapsule3D,
  cap: ReadonlyCapsule3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(oc) || cap.radius < 0) {
    return false;
  }
  return capsuleIntersectsCapsule(orientedCapsule3DToCapsule(oc), cap);
}

/** Returns `true` if `cap` intersects sphere `s`. */
export function orientedCapsuleIntersectsSphere(
  cap: ReadonlyOrientedCapsule3D,
  s: ReadonlySphere,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap) || s.radius < 0) {
    return false;
  }
  return capsuleIntersectsSphere(orientedCapsule3DToCapsule(cap), s);
}

/** Returns `true` if `cap` intersects plane `p`. */
export function orientedCapsuleIntersectsPlane(
  cap: ReadonlyOrientedCapsule3D,
  p: ReadonlyPlane,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return capsuleIntersectsPlane(orientedCapsule3DToCapsule(cap), p);
}

/** Returns `true` if `cap` intersects line segment `seg`. */
export function orientedCapsuleIntersectsSegment(
  cap: ReadonlyOrientedCapsule3D,
  seg: ReadonlySegment3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return capsuleIntersectsSegment(orientedCapsule3DToCapsule(cap), seg);
}

/** Returns `true` if `cap` intersects box `c`. */
export function orientedCapsuleIntersectsAABB(
  cap: ReadonlyOrientedCapsule3D,
  c: ReadonlyAABB3D,
): boolean {
  if (
    OrientedCapsule3D.isEmpty(cap) ||
    c.max.x < c.min.x ||
    c.max.y < c.min.y ||
    c.max.z < c.min.z
  ) {
    return false;
  }
  const seg = orientedCapsule3DToCapsule(cap);
  return segmentToBoxDistanceSq3D({ start: seg.start, end: seg.end }, c) <= cap.radius * cap.radius;
}

/** Returns `true` if `cap` intersects triangle `tri` (`false` if capsule is empty). */
export function orientedCapsuleIntersectsTriangle(
  cap: ReadonlyOrientedCapsule3D,
  tri: ReadonlyTriangle3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return capsuleIntersectsTriangle(orientedCapsule3DToCapsule(cap), tri);
}

/** Returns `true` if `cap` intersects Bézier curve `b`. */
export function orientedCapsuleIntersectsBezier(
  cap: ReadonlyOrientedCapsule3D,
  b: ReadonlyBezier3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return bezierIntersectsCapsule(b, orientedCapsule3DToCapsule(cap));
}

/**
 * Returns `true` if frustum `f` (outward normals) intersects oriented capsule `cap`.
 *
 * Uses fast 6-plane conservative culling (zero false negatives; may report rare false positives
 * for capsules outside frustum edges/corners).
 */
export function frustumIntersectsOrientedCapsule(
  f: ReadonlyFrustum,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return frustumIntersectsCapsule(f, orientedCapsule3DToCapsule(cap));
}

/** Returns `true` if `ray` intersects oriented capsule `cap`. */
export function rayIntersectsOrientedCapsule(
  ray: ReadonlyRay3D,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return rayIntersectsCapsule(ray, orientedCapsule3DToCapsule(cap));
}

/** Returns `true` if infinite line `l` intersects oriented capsule `cap`. */
export function lineIntersectsOrientedCapsule(
  l: ReadonlyLine3D,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return lineIntersectsCapsule(l, orientedCapsule3DToCapsule(cap));
}

/**
 * Computes the closest intersection point of `ray` against oriented capsule `cap` into `out`,
 * or `null` if disjoint.
 */
export function rayIntersectOrientedCapsule(
  ray: ReadonlyRay3D,
  cap: ReadonlyOrientedCapsule3D,
  out = new Vec3(),
): Vec3 | null {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return null;
  }
  return rayIntersectCapsule(ray, orientedCapsule3DToCapsule(cap), out);
}

/**
 * Computes the closest intersection point along segment `seg` against oriented capsule `cap` into `out`,
 * or `null` if disjoint.
 */
export function segmentIntersectOrientedCapsule(
  seg: ReadonlySegment3D,
  cap: ReadonlyOrientedCapsule3D,
  out = new Vec3(),
): Vec3 | null {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return null;
  }
  if (OrientedCapsule3D.containsPoint(cap, seg.start)) {
    return out.set(seg.start.x, seg.start.y, seg.start.z);
  }
  const dx = seg.end.x - seg.start.x;
  const dy = seg.end.y - seg.start.y;
  const dz = seg.end.z - seg.start.z;
  const len = Math.hypot(dx, dy, dz);
  if (len === 0) {
    return null;
  }
  const invLen = 1 / len;
  const tmp = new Vec3();
  const hit = rayIntersectCapsule(
    { origin: seg.start, direction: { x: dx * invLen, y: dy * invLen, z: dz * invLen } },
    orientedCapsule3DToCapsule(cap),
    tmp,
  );
  if (hit === null) {
    return null;
  }
  const distAlong =
    (hit.x - seg.start.x) * (dx * invLen) +
    (hit.y - seg.start.y) * (dy * invLen) +
    (hit.z - seg.start.z) * (dz * invLen);
  if (distAlong <= len * (1 + 1e-9)) {
    return out.copy(hit);
  }
  return null;
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against oriented capsule `cap` into `out`, or `null` if disjoint.
 */
export function lineIntersectOrientedCapsule(
  l: ReadonlyLine3D,
  cap: ReadonlyOrientedCapsule3D,
  out = new Vec3(),
): Vec3 | null {
  if (OrientedCapsule3D.isEmpty(cap)) {
    return null;
  }
  return lineIntersectCapsule(l, orientedCapsule3DToCapsule(cap), out);
}
