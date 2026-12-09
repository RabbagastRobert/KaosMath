import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyCapsule3D } from "../../geometry/3d/Capsule3D.js";
import type { ReadonlyCone } from "../../geometry/3d/Cone.js";
import type { ReadonlyFrustum } from "../../geometry/3d/Frustum.js";
import type { ReadonlyPlane } from "../../geometry/3d/Plane.js";
import type { ReadonlyRay3D } from "../../geometry/3d/Ray3D.js";
import type { ReadonlySegment3D } from "../../geometry/3d/Segment3D.js";
import type { ReadonlySphere } from "../../geometry/3d/Sphere.js";
import type { ReadonlyTriangle3D } from "../../geometry/3d/Triangle3D.js";
import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { AABB3D } from "../../geometry/3d/AABB3D.js";
import { Capsule3D } from "../../geometry/3d/Capsule3D.js";
import { Cone } from "../../geometry/3d/Cone.js";
import { Plane } from "../../geometry/3d/Plane.js";
import { Ray3D } from "../../geometry/3d/Ray3D.js";
import { Sphere } from "../../geometry/3d/Sphere.js";
import { Triangle3D } from "../../geometry/3d/Triangle3D.js";
import { Vec3 } from "../../linear/Vec3.js";
import { exactFrustumIntersectsSupport } from "./_frustumExact.js";
import {
  EPSILON,
  discardVec3,
  planeCheckBoxContain,
  planeCheckSphereMargin,
  segmentToSegmentDistanceSq3D,
} from "./_helpers.js";
import { gjkIntersects3DRaw } from "./gjk.js";
import { aabbContainsAABB } from "./primitives.js";

const scratchFrustumBounds = /* @__PURE__ */ new AABB3D();
const scratchCapsuleBounds = /* @__PURE__ */ new AABB3D();
const scratchRay = /* @__PURE__ */ new Ray3D();
const scratchHit = /* @__PURE__ */ new Vec3();

/** Returns `true` if `cap` contains `p`. */
export function capsuleContainsPoint(cap: ReadonlyCapsule3D, p: ReadonlyVec3): boolean {
  if (cap.radius < 0) {
    return false;
  }
  return Capsule3D.signedDistanceToPoint(cap, p) <= 0;
}

/** Returns `true` if `cap` completely contains sphere `s`. */
export function capsuleContainsSphere(cap: ReadonlyCapsule3D, s: ReadonlySphere): boolean {
  if (cap.radius < 0 || s.radius < 0 || s.radius > cap.radius) {
    return false;
  }
  return Capsule3D.signedDistanceToPoint(cap, s.center) <= -s.radius;
}

/** Returns `true` if `s` completely contains `cap`. */
export function sphereContainsCapsule(s: ReadonlySphere, cap: ReadonlyCapsule3D): boolean {
  if (s.radius < 0 || cap.radius < 0 || cap.radius > s.radius) {
    return false;
  }
  const maxDist = s.radius - cap.radius;
  const maxDistSq = maxDist * maxDist;
  const dsx = cap.start.x - s.center.x;
  const dsy = cap.start.y - s.center.y;
  const dsz = cap.start.z - s.center.z;
  const dex = cap.end.x - s.center.x;
  const dey = cap.end.y - s.center.y;
  const dez = cap.end.z - s.center.z;
  return (
    dsx * dsx + dsy * dsy + dsz * dsz <= maxDistSq && dex * dex + dey * dey + dez * dez <= maxDistSq
  );
}

/** Returns `true` if `c` completely contains `cap`. */
export function aabbContainsCapsule(c: ReadonlyAABB3D, cap: ReadonlyCapsule3D): boolean {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z || cap.radius < 0) {
    return false;
  }
  return aabbContainsAABB(c, Capsule3D.getBounds(cap, scratchCapsuleBounds));
}

/** Returns `true` if `cone` contains `p`. */
export function coneContainsPoint(cone: ReadonlyCone, p: ReadonlyVec3): boolean {
  if (cone.height < 0 || cone.radius < 0) {
    return false;
  }
  return Cone.signedDistanceToPoint(cone, p) <= 0;
}

/** Returns `true` if `cone` completely contains sphere `s`. */
export function coneContainsSphere(cone: ReadonlyCone, s: ReadonlySphere): boolean {
  if (cone.height < 0 || cone.radius < 0 || s.radius < 0) {
    return false;
  }
  return Cone.signedDistanceToPoint(cone, s.center) <= -s.radius;
}

/** Returns `true` if frustum `f` (outward normals) contains `p`. */
export function frustumContainsPoint(f: ReadonlyFrustum, p: ReadonlyVec3): boolean {
  return (
    Plane.signedDistanceToPoint(f.left, p) <= 0 &&
    Plane.signedDistanceToPoint(f.right, p) <= 0 &&
    Plane.signedDistanceToPoint(f.bottom, p) <= 0 &&
    Plane.signedDistanceToPoint(f.top, p) <= 0 &&
    Plane.signedDistanceToPoint(f.near, p) <= 0 &&
    Plane.signedDistanceToPoint(f.far, p) <= 0
  );
}

/** Returns `true` if frustum `f` (outward normals) completely contains sphere `s`. */
export function frustumContainsSphere(f: ReadonlyFrustum, s: ReadonlySphere): boolean {
  if (!(
    s.radius >= 0 &&
    Number.isFinite(s.center.x) &&
    Number.isFinite(s.center.y) &&
    Number.isFinite(s.center.z)
  )) {
    return false;
  }
  const negR = -s.radius;
  return (
    planeCheckSphereMargin(f.left, s.center, negR) &&
    planeCheckSphereMargin(f.right, s.center, negR) &&
    planeCheckSphereMargin(f.bottom, s.center, negR) &&
    planeCheckSphereMargin(f.top, s.center, negR) &&
    planeCheckSphereMargin(f.near, s.center, negR) &&
    planeCheckSphereMargin(f.far, s.center, negR)
  );
}

/** Returns `true` if frustum `f` (outward normals) completely contains box `c`. */
export function frustumContainsAABB(f: ReadonlyFrustum, c: ReadonlyAABB3D): boolean {
  if (!(
    c.min.x <= c.max.x &&
    c.min.y <= c.max.y &&
    c.min.z <= c.max.z &&
    Number.isFinite(c.min.x) &&
    Number.isFinite(c.min.y) &&
    Number.isFinite(c.min.z) &&
    Number.isFinite(c.max.x) &&
    Number.isFinite(c.max.y) &&
    Number.isFinite(c.max.z)
  )) {
    return false;
  }
  return (
    planeCheckBoxContain(f.left, c) &&
    planeCheckBoxContain(f.right, c) &&
    planeCheckBoxContain(f.bottom, c) &&
    planeCheckBoxContain(f.top, c) &&
    planeCheckBoxContain(f.near, c) &&
    planeCheckBoxContain(f.far, c)
  );
}

/** Returns `true` if `cap` intersects sphere `s`. */
export function capsuleIntersectsSphere(cap: ReadonlyCapsule3D, s: ReadonlySphere): boolean {
  if (cap.radius < 0 || s.radius < 0) {
    return false;
  }
  const abx = cap.end.x - cap.start.x;
  const aby = cap.end.y - cap.start.y;
  const abz = cap.end.z - cap.start.z;
  const apx = s.center.x - cap.start.x;
  const apy = s.center.y - cap.start.y;
  const apz = s.center.z - cap.start.z;
  const lenSq = abx * abx + aby * aby + abz * abz;
  let t = 0;
  if (lenSq > 0) {
    t = (apx * abx + apy * aby + apz * abz) / lenSq;
    if (t < 0) t = 0;
    else if (t > 1) t = 1;
  }
  const dx = apx - abx * t;
  const dy = apy - aby * t;
  const dz = apz - abz * t;
  const rSum = cap.radius + s.radius;
  return dx * dx + dy * dy + dz * dz <= rSum * rSum;
}

/** Returns `true` if capsules `a` and `b` intersect. */
export function capsuleIntersectsCapsule(a: ReadonlyCapsule3D, b: ReadonlyCapsule3D): boolean {
  if (a.radius < 0 || b.radius < 0) {
    return false;
  }
  const rSum = a.radius + b.radius;
  const distSq = segmentToSegmentDistanceSq3D(
    a.start.x,
    a.start.y,
    a.start.z,
    a.end.x,
    a.end.y,
    a.end.z,
    b.start.x,
    b.start.y,
    b.start.z,
    b.end.x,
    b.end.y,
    b.end.z,
  );
  return distSq <= rSum * rSum;
}

/** Returns `true` if `cap` intersects plane `p`. */
export function capsuleIntersectsPlane(cap: ReadonlyCapsule3D, p: ReadonlyPlane): boolean {
  if (!(cap.radius >= 0)) {
    return false;
  }
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (!(nLen > 0)) {
    return false;
  }
  const dStart = Plane.signedDistanceToPoint(p, cap.start);
  const dEnd = Plane.signedDistanceToPoint(p, cap.end);
  if (!Number.isFinite(dStart) || !Number.isFinite(dEnd)) {
    return false;
  }
  if (dStart * dEnd <= 0) {
    return true;
  }
  return Math.min(Math.abs(dStart), Math.abs(dEnd)) <= cap.radius * nLen;
}

/** Returns `true` if `cap` intersects line segment `seg`. */
export function capsuleIntersectsSegment(cap: ReadonlyCapsule3D, seg: ReadonlySegment3D): boolean {
  if (cap.radius < 0) {
    return false;
  }
  const distSq = segmentToSegmentDistanceSq3D(
    cap.start.x,
    cap.start.y,
    cap.start.z,
    cap.end.x,
    cap.end.y,
    cap.end.z,
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x,
    seg.end.y,
    seg.end.z,
  );
  return distSq <= cap.radius * cap.radius;
}

/** Returns `true` if `cap` intersects axis-aligned box `c` (`false` if either is empty). */
export function capsuleIntersectsAABB(cap: ReadonlyCapsule3D, c: ReadonlyAABB3D): boolean {
  if (!(cap.radius >= 0 && c.min.x <= c.max.x && c.min.y <= c.max.y && c.min.z <= c.max.z)) {
    return false;
  }
  return gjkIntersects3DRaw(cap, Capsule3D.getSupport, c, AABB3D.getSupport);
}

/** Returns `true` if `cap` intersects triangle `tri` (`false` if capsule is empty). */
export function capsuleIntersectsTriangle(
  cap: ReadonlyCapsule3D,
  tri: ReadonlyTriangle3D,
): boolean {
  if (!(cap.radius >= 0)) {
    return false;
  }
  return gjkIntersects3DRaw(cap, Capsule3D.getSupport, tri, Triangle3D.getSupport);
}

/**
 * Computes the closest intersection point along segment `seg` against capsule `cap` into `out`,
 * or `null` if disjoint (leaves `out` untouched on miss).
 */
export function segmentIntersectCapsule(
  seg: ReadonlySegment3D,
  cap: ReadonlyCapsule3D,
  out = new Vec3(),
): Vec3 | null {
  if (!(cap.radius >= 0)) {
    return null;
  }
  if (capsuleContainsPoint(cap, seg.start)) {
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
  const ux = dx * invLen;
  const uy = dy * invLen;
  const uz = dz * invLen;
  scratchRay.origin.set(seg.start.x, seg.start.y, seg.start.z);
  scratchRay.direction.set(ux, uy, uz);
  const hit = rayIntersectCapsule(scratchRay, cap, scratchHit);
  if (hit === null) {
    return null;
  }
  const distAlong =
    (hit.x - seg.start.x) * ux + (hit.y - seg.start.y) * uy + (hit.z - seg.start.z) * uz;
  if (distAlong <= len * (1 + 1e-9)) {
    return out.copy(hit);
  }
  return null;
}

/** Returns `true` if `cone` intersects sphere `s`. */
export function coneIntersectsSphere(cone: ReadonlyCone, s: ReadonlySphere): boolean {
  if (cone.height < 0 || cone.radius < 0 || s.radius < 0) {
    return false;
  }
  return Cone.distanceToPoint(cone, s.center) <= s.radius;
}

/**
 * Returns `true` if frustum `f` (outward normals) intersects sphere `s`.
 * Uses 6-plane fast reject followed by exact GJK overlap testing.
 */
export function frustumIntersectsSphere(f: ReadonlyFrustum, s: ReadonlySphere): boolean {
  if (!(
    s.radius >= 0 &&
    Number.isFinite(s.center.x) &&
    Number.isFinite(s.center.y) &&
    Number.isFinite(s.center.z)
  )) {
    return false;
  }
  Sphere.getBounds(s, scratchFrustumBounds);
  return exactFrustumIntersectsSupport(f, scratchFrustumBounds, s, Sphere.getSupport);
}

/**
 * Returns `true` if frustum `f` (outward normals) intersects box `c`.
 * Uses 6-plane fast reject followed by exact GJK overlap testing.
 */
export function frustumIntersectsAABB(f: ReadonlyFrustum, c: ReadonlyAABB3D): boolean {
  if (!(
    c.min.x <= c.max.x &&
    c.min.y <= c.max.y &&
    c.min.z <= c.max.z &&
    Number.isFinite(c.min.x) &&
    Number.isFinite(c.min.y) &&
    Number.isFinite(c.min.z) &&
    Number.isFinite(c.max.x) &&
    Number.isFinite(c.max.y) &&
    Number.isFinite(c.max.z)
  )) {
    return false;
  }
  return exactFrustumIntersectsSupport(f, c, c, AABB3D.getSupport);
}

/**
 * Returns `true` if frustum `f` (outward normals) intersects `cap`.
 * Uses 6-plane fast reject followed by exact GJK overlap testing.
 */
export function frustumIntersectsCapsule(f: ReadonlyFrustum, cap: ReadonlyCapsule3D): boolean {
  if (!(
    cap.radius >= 0 &&
    Number.isFinite(cap.start.x) &&
    Number.isFinite(cap.start.y) &&
    Number.isFinite(cap.start.z) &&
    Number.isFinite(cap.end.x) &&
    Number.isFinite(cap.end.y) &&
    Number.isFinite(cap.end.z)
  )) {
    return false;
  }
  Capsule3D.getBounds(cap, scratchFrustumBounds);
  return exactFrustumIntersectsSupport(f, scratchFrustumBounds, cap, Capsule3D.getSupport);
}

/** Returns `true` if `ray` intersects `cap`. */
export function rayIntersectsCapsule(ray: ReadonlyRay3D, cap: ReadonlyCapsule3D): boolean {
  return rayIntersectCapsule(ray, cap, discardVec3) !== null;
}

/** Returns `true` if `ray` intersects `cone`. */
export function rayIntersectsCone(ray: ReadonlyRay3D, cone: ReadonlyCone): boolean {
  return rayIntersectCone(ray, cone, discardVec3) !== null;
}

/** Computes the closest intersection point of `ray` with `cap` into `out`, or `null` if disjoint. */
export function rayIntersectCapsule(
  ray: ReadonlyRay3D,
  cap: ReadonlyCapsule3D,
  out = new Vec3(),
): Vec3 | null {
  if (cap.radius < 0) {
    return null;
  }
  if (capsuleContainsPoint(cap, ray.origin)) {
    return out.set(ray.origin.x, ray.origin.y, ray.origin.z);
  }

  const r = cap.radius;
  const rSq = r * r;
  const dx = ray.direction.x;
  const dy = ray.direction.y;
  const dz = ray.direction.z;
  const dLenSq = dx * dx + dy * dy + dz * dz;
  if (dLenSq === 0) {
    return null;
  }

  let bestT = Infinity;

  // Test both endcap spheres
  const checkSphere = (cx: number, cy: number, cz: number): void => {
    const ox = ray.origin.x - cx;
    const oy = ray.origin.y - cy;
    const oz = ray.origin.z - cz;
    const b = ox * dx + oy * dy + oz * dz;
    const c = ox * ox + oy * oy + oz * oz - rSq;
    const disc = b * b - dLenSq * c;
    if (disc < 0) {
      return;
    }
    const sqrtDisc = Math.sqrt(disc);
    const t0 = (-b - sqrtDisc) / dLenSq;
    const t1 = (-b + sqrtDisc) / dLenSq;
    const t = t0 >= 0 ? t0 : t1 >= 0 ? t1 : Infinity;
    if (t < bestT) {
      bestT = t;
    }
  };

  checkSphere(cap.start.x, cap.start.y, cap.start.z);
  checkSphere(cap.end.x, cap.end.y, cap.end.z);

  // Test finite cylindrical body
  const bax = cap.end.x - cap.start.x;
  const bay = cap.end.y - cap.start.y;
  const baz = cap.end.z - cap.start.z;
  const baba = bax * bax + bay * bay + baz * baz;
  if (baba > 0) {
    const oax = ray.origin.x - cap.start.x;
    const oay = ray.origin.y - cap.start.y;
    const oaz = ray.origin.z - cap.start.z;

    const bard = bax * dx + bay * dy + baz * dz;
    const baoa = bax * oax + bay * oay + baz * oaz;
    const rdoa = dx * oax + dy * oay + dz * oaz;
    const oaoa = oax * oax + oay * oay + oaz * oaz;

    const a = baba * dLenSq - bard * bard;
    const b = baba * rdoa - baoa * bard;
    const c = baba * oaoa - baoa * baoa - rSq * baba;
    const disc = b * b - a * c;
    if (a > EPSILON && disc >= 0) {
      const sqrtDisc = Math.sqrt(disc);
      const t = (-b - sqrtDisc) / a;
      if (t >= 0 && t < bestT) {
        const y = baoa + t * bard;
        if (y >= 0 && y <= baba) {
          bestT = t;
        }
      }
    }
  }

  if (bestT === Infinity) {
    return null;
  }
  return out.set(ray.origin.x + dx * bestT, ray.origin.y + dy * bestT, ray.origin.z + dz * bestT);
}

/** Computes the closest intersection point of `ray` with `cone` into `out`, or `null` if disjoint. */
export function rayIntersectCone(
  ray: ReadonlyRay3D,
  cone: ReadonlyCone,
  out = new Vec3(),
): Vec3 | null {
  if (cone.height < 0 || cone.radius < 0) {
    return null;
  }
  if (coneContainsPoint(cone, ray.origin)) {
    return out.set(ray.origin.x, ray.origin.y, ray.origin.z);
  }

  const dx = ray.direction.x;
  const dy = ray.direction.y;
  const dz = ray.direction.z;
  const dd = dx * dx + dy * dy + dz * dz;
  if (dd === 0) {
    return null;
  }

  const dirLen = Math.hypot(cone.direction.x, cone.direction.y, cone.direction.z);
  const vx = dirLen > 0 ? cone.direction.x / dirLen : 0;
  const vy = dirLen > 0 ? cone.direction.y / dirLen : -1;
  const vz = dirLen > 0 ? cone.direction.z / dirLen : 0;

  const H = cone.height;
  const R = cone.radius;
  const slantSq = H * H + R * R;
  let bestT = Infinity;

  if (slantSq > 0 && H > 0) {
    const cosSq = (H * H) / slantSq;
    const cox = ray.origin.x - cone.apex.x;
    const coy = ray.origin.y - cone.apex.y;
    const coz = ray.origin.z - cone.apex.z;

    const dv = dx * vx + dy * vy + dz * vz;
    const cov = cox * vx + coy * vy + coz * vz;
    const dco = dx * cox + dy * coy + dz * coz;
    const coco = cox * cox + coy * coy + coz * coz;

    const a = dv * dv - cosSq * dd;
    const b = 2 * (dv * cov - cosSq * dco);
    const c = cov * cov - cosSq * coco;

    const tryRoot = (t: number): void => {
      if (t >= 0 && t < bestT) {
        const h = cov + t * dv;
        if (h >= -EPSILON && h <= H + EPSILON) {
          bestT = t;
        }
      }
    };

    if (Math.abs(a) <= EPSILON) {
      if (Math.abs(b) > EPSILON) {
        tryRoot(-c / b);
      }
    } else {
      const disc = b * b - 4 * a * c;
      if (disc >= 0) {
        const sqrtDisc = Math.sqrt(disc);
        tryRoot((-b - sqrtDisc) / (2 * a));
        tryRoot((-b + sqrtDisc) / (2 * a));
      }
    }
  }

  // Test base cap disk
  const bx = cone.apex.x + vx * H;
  const by = cone.apex.y + vy * H;
  const bz = cone.apex.z + vz * H;
  const denom = dx * vx + dy * vy + dz * vz;
  if (Math.abs(denom) > EPSILON) {
    const tBase =
      ((bx - ray.origin.x) * vx + (by - ray.origin.y) * vy + (bz - ray.origin.z) * vz) / denom;
    if (tBase >= 0 && tBase < bestT) {
      const hx = ray.origin.x + dx * tBase - bx;
      const hy = ray.origin.y + dy * tBase - by;
      const hz = ray.origin.z + dz * tBase - bz;
      if (hx * hx + hy * hy + hz * hz <= R * R + EPSILON) {
        bestT = tBase;
      }
    }
  }

  if (bestT === Infinity) {
    return null;
  }
  return out.set(ray.origin.x + dx * bestT, ray.origin.y + dy * bestT, ray.origin.z + dz * bestT);
}
