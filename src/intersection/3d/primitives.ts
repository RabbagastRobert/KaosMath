import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyCylinder } from "../../geometry/3d/Cylinder.js";
import type { ReadonlyPlane } from "../../geometry/3d/Plane.js";
import type { ReadonlyRay3D } from "../../geometry/3d/Ray3D.js";
import type { ReadonlySegment3D } from "../../geometry/3d/Segment3D.js";
import type { ReadonlySphere } from "../../geometry/3d/Sphere.js";
import type { ReadonlyTriangle3D } from "../../geometry/3d/Triangle3D.js";
import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { Cylinder } from "../../geometry/3d/Cylinder.js";
import { Segment3D } from "../../geometry/3d/Segment3D.js";
import { Triangle3D } from "../../geometry/3d/Triangle3D.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  EPSILON,
  discardVec3,
  rayCuboidInterval,
  rayCylinderInterval,
  rayTriangleParam,
  satAxisTest,
} from "./_helpers.js";
import { gjkIntersects3DRaw } from "./gjk.js";

const scratchTriClosest = /* @__PURE__ */ new Vec3();

/** Returns `true` if `p` is inside or on the boundary of sphere `s` (`false` if empty). */
export function sphereContainsPoint(s: ReadonlySphere, p: ReadonlyVec3): boolean {
  if (s.radius < 0) {
    return false;
  }
  const dx = p.x - s.center.x;
  const dy = p.y - s.center.y;
  const dz = p.z - s.center.z;
  return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
}

/** Returns `true` if sphere `b` is completely contained within sphere `a` (`false` if either is empty). */
export function sphereContainsSphere(a: ReadonlySphere, b: ReadonlySphere): boolean {
  if (a.radius < 0 || b.radius < 0 || b.radius > a.radius) {
    return false;
  }
  const diff = a.radius - b.radius;
  const dx = b.center.x - a.center.x;
  const dy = b.center.y - a.center.y;
  const dz = b.center.z - a.center.z;
  return dx * dx + dy * dy + dz * dz <= diff * diff;
}

/** Returns `true` if box `c` is completely contained within sphere `s` (`false` if either is empty). */
export function sphereContainsAABB(s: ReadonlySphere, c: ReadonlyAABB3D): boolean {
  if (s.radius < 0 || c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  const dx = Math.max(Math.abs(c.min.x - s.center.x), Math.abs(c.max.x - s.center.x));
  const dy = Math.max(Math.abs(c.min.y - s.center.y), Math.abs(c.max.y - s.center.y));
  const dz = Math.max(Math.abs(c.min.z - s.center.z), Math.abs(c.max.z - s.center.z));
  return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
}

/** Returns `true` if cylinder `cyl` is completely contained within sphere `s` (`false` if either is empty). */
export function sphereContainsCylinder(s: ReadonlySphere, cyl: ReadonlyCylinder): boolean {
  if (s.radius < 0 || cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  const rXZ = Math.hypot(cyl.center.x - s.center.x, cyl.center.z - s.center.z) + cyl.radius;
  const dy = Math.abs(cyl.center.y - s.center.y) + cyl.height * 0.5;
  return rXZ * rXZ + dy * dy <= s.radius * s.radius;
}

/** Returns `true` if line segment `seg` is completely contained within sphere `s` (`false` if empty). */
export function sphereContainsSegment(s: ReadonlySphere, seg: ReadonlySegment3D): boolean {
  return sphereContainsPoint(s, seg.start) && sphereContainsPoint(s, seg.end);
}

/** Returns `true` if triangle `t` is completely contained within sphere `s` (`false` if empty). */
export function sphereContainsTriangle(s: ReadonlySphere, t: ReadonlyTriangle3D): boolean {
  return sphereContainsPoint(s, t.a) && sphereContainsPoint(s, t.b) && sphereContainsPoint(s, t.c);
}

/** Returns `true` if `p` is inside or on the boundary of box `c` (`false` if empty). */
export function aabbContainsPoint(c: ReadonlyAABB3D, p: ReadonlyVec3): boolean {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  return (
    p.x >= c.min.x &&
    p.x <= c.max.x &&
    p.y >= c.min.y &&
    p.y <= c.max.y &&
    p.z >= c.min.z &&
    p.z <= c.max.z
  );
}

/** Returns `true` if box `b` is completely contained within box `a` (`false` if either is empty). */
export function aabbContainsAABB(a: ReadonlyAABB3D, b: ReadonlyAABB3D): boolean {
  if (
    a.max.x < a.min.x ||
    a.max.y < a.min.y ||
    a.max.z < a.min.z ||
    b.max.x < b.min.x ||
    b.max.y < b.min.y ||
    b.max.z < b.min.z
  ) {
    return false;
  }
  return (
    b.min.x >= a.min.x &&
    b.max.x <= a.max.x &&
    b.min.y >= a.min.y &&
    b.max.y <= a.max.y &&
    b.min.z >= a.min.z &&
    b.max.z <= a.max.z
  );
}

/** Returns `true` if sphere `s` is completely contained within box `c` (`false` if either is empty). */
export function aabbContainsSphere(c: ReadonlyAABB3D, s: ReadonlySphere): boolean {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z || s.radius < 0) {
    return false;
  }
  return (
    s.center.x - s.radius >= c.min.x &&
    s.center.x + s.radius <= c.max.x &&
    s.center.y - s.radius >= c.min.y &&
    s.center.y + s.radius <= c.max.y &&
    s.center.z - s.radius >= c.min.z &&
    s.center.z + s.radius <= c.max.z
  );
}

/** Returns `true` if cylinder `cyl` is completely contained within box `c` (`false` if either is empty). */
export function aabbContainsCylinder(c: ReadonlyAABB3D, cyl: ReadonlyCylinder): boolean {
  if (
    c.max.x < c.min.x ||
    c.max.y < c.min.y ||
    c.max.z < c.min.z ||
    cyl.radius < 0 ||
    cyl.height < 0
  ) {
    return false;
  }
  const hh = cyl.height * 0.5;
  return (
    cyl.center.x - cyl.radius >= c.min.x &&
    cyl.center.x + cyl.radius <= c.max.x &&
    cyl.center.y - hh >= c.min.y &&
    cyl.center.y + hh <= c.max.y &&
    cyl.center.z - cyl.radius >= c.min.z &&
    cyl.center.z + cyl.radius <= c.max.z
  );
}

/** Returns `true` if line segment `seg` is completely contained within box `c` (`false` if empty). */
export function aabbContainsSegment(c: ReadonlyAABB3D, seg: ReadonlySegment3D): boolean {
  return aabbContainsPoint(c, seg.start) && aabbContainsPoint(c, seg.end);
}

/** Returns `true` if triangle `t` is completely contained within box `c` (`false` if empty). */
export function aabbContainsTriangle(c: ReadonlyAABB3D, t: ReadonlyTriangle3D): boolean {
  return aabbContainsPoint(c, t.a) && aabbContainsPoint(c, t.b) && aabbContainsPoint(c, t.c);
}

/** Returns `true` if `p` is inside or on the boundary of cylinder `cyl` (`false` if empty). */
export function cylinderContainsPoint(cyl: ReadonlyCylinder, p: ReadonlyVec3): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  if (Math.abs(p.y - cyl.center.y) > cyl.height * 0.5) {
    return false;
  }
  const dx = p.x - cyl.center.x;
  const dz = p.z - cyl.center.z;
  return dx * dx + dz * dz <= cyl.radius * cyl.radius;
}

/** Returns `true` if cylinder `b` is completely contained within cylinder `a` (`false` if either is empty). */
export function cylinderContainsCylinder(a: ReadonlyCylinder, b: ReadonlyCylinder): boolean {
  if (a.radius < 0 || a.height < 0 || b.radius < 0 || b.height < 0 || b.radius > a.radius) {
    return false;
  }
  const aMinY = a.center.y - a.height * 0.5;
  const aMaxY = a.center.y + a.height * 0.5;
  const bMinY = b.center.y - b.height * 0.5;
  const bMaxY = b.center.y + b.height * 0.5;
  if (bMinY < aMinY || bMaxY > aMaxY) {
    return false;
  }
  const diff = a.radius - b.radius;
  const dx = b.center.x - a.center.x;
  const dz = b.center.z - a.center.z;
  return dx * dx + dz * dz <= diff * diff;
}

/** Returns `true` if sphere `s` is completely contained within cylinder `cyl` (`false` if either is empty). */
export function cylinderContainsSphere(cyl: ReadonlyCylinder, s: ReadonlySphere): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || s.radius < 0 || s.radius > cyl.radius) {
    return false;
  }
  if (Math.abs(s.center.y - cyl.center.y) + s.radius > cyl.height * 0.5) {
    return false;
  }
  const diff = cyl.radius - s.radius;
  const dx = s.center.x - cyl.center.x;
  const dz = s.center.z - cyl.center.z;
  return dx * dx + dz * dz <= diff * diff;
}

/** Returns `true` if box `c` is completely contained within cylinder `cyl` (`false` if either is empty). */
export function cylinderContainsAABB(cyl: ReadonlyCylinder, c: ReadonlyAABB3D): boolean {
  if (
    cyl.radius < 0 ||
    cyl.height < 0 ||
    c.max.x < c.min.x ||
    c.max.y < c.min.y ||
    c.max.z < c.min.z
  ) {
    return false;
  }
  const hh = cyl.height * 0.5;
  if (c.min.y < cyl.center.y - hh || c.max.y > cyl.center.y + hh) {
    return false;
  }
  const dx = Math.max(Math.abs(c.min.x - cyl.center.x), Math.abs(c.max.x - cyl.center.x));
  const dz = Math.max(Math.abs(c.min.z - cyl.center.z), Math.abs(c.max.z - cyl.center.z));
  return dx * dx + dz * dz <= cyl.radius * cyl.radius;
}

/** Returns `true` if line segment `seg` is completely contained within cylinder `cyl` (`false` if empty). */
export function cylinderContainsSegment(cyl: ReadonlyCylinder, seg: ReadonlySegment3D): boolean {
  return cylinderContainsPoint(cyl, seg.start) && cylinderContainsPoint(cyl, seg.end);
}

/** Returns `true` if triangle `t` is completely contained within cylinder `cyl` (`false` if empty). */
export function cylinderContainsTriangle(cyl: ReadonlyCylinder, t: ReadonlyTriangle3D): boolean {
  return (
    cylinderContainsPoint(cyl, t.a) &&
    cylinderContainsPoint(cyl, t.b) &&
    cylinderContainsPoint(cyl, t.c)
  );
}

/** Returns `true` if spheres `a` and `b` overlap or touch (`false` if either is empty). */
export function sphereIntersectsSphere(a: ReadonlySphere, b: ReadonlySphere): boolean {
  if (a.radius < 0 || b.radius < 0) {
    return false;
  }
  const rSum = a.radius + b.radius;
  const dx = b.center.x - a.center.x;
  const dy = b.center.y - a.center.y;
  const dz = b.center.z - a.center.z;
  return dx * dx + dy * dy + dz * dz <= rSum * rSum;
}

/** Returns `true` if sphere `s` and box `c` overlap or touch (`false` if either is empty). */
export function sphereIntersectsAABB(s: ReadonlySphere, c: ReadonlyAABB3D): boolean {
  if (s.radius < 0 || c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  const clampedX = Math.max(c.min.x, Math.min(c.max.x, s.center.x));
  const clampedY = Math.max(c.min.y, Math.min(c.max.y, s.center.y));
  const clampedZ = Math.max(c.min.z, Math.min(c.max.z, s.center.z));
  const dx = s.center.x - clampedX;
  const dy = s.center.y - clampedY;
  const dz = s.center.z - clampedZ;
  return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
}

/** Returns `true` if boxes `a` and `b` overlap or touch (`false` if either is empty). */
export function aabbIntersectsAABB(a: ReadonlyAABB3D, b: ReadonlyAABB3D): boolean {
  if (
    a.max.x < a.min.x ||
    a.max.y < a.min.y ||
    a.max.z < a.min.z ||
    b.max.x < b.min.x ||
    b.max.y < b.min.y ||
    b.max.z < b.min.z
  ) {
    return false;
  }
  return (
    b.max.x >= a.min.x &&
    b.min.x <= a.max.x &&
    b.max.y >= a.min.y &&
    b.min.y <= a.max.y &&
    b.max.z >= a.min.z &&
    b.min.z <= a.max.z
  );
}

/** Returns `true` if cylinders `a` and `b` overlap or touch (`false` if either is empty). */
export function cylinderIntersectsCylinder(a: ReadonlyCylinder, b: ReadonlyCylinder): boolean {
  if (a.radius < 0 || a.height < 0 || b.radius < 0 || b.height < 0) {
    return false;
  }
  if (Math.abs(a.center.y - b.center.y) > (a.height + b.height) * 0.5) {
    return false;
  }
  const rSum = a.radius + b.radius;
  const dx = b.center.x - a.center.x;
  const dz = b.center.z - a.center.z;
  return dx * dx + dz * dz <= rSum * rSum;
}

/** Returns `true` if cylinder `cyl` and sphere `s` overlap or touch (`false` if either is empty). */
export function cylinderIntersectsSphere(cyl: ReadonlyCylinder, s: ReadonlySphere): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || s.radius < 0) {
    return false;
  }
  const closest = Cylinder.clampPoint(cyl, s.center);
  const dx = s.center.x - closest.x;
  const dy = s.center.y - closest.y;
  const dz = s.center.z - closest.z;
  return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
}

/** Returns `true` if cylinder `cyl` and box `c` overlap or touch (`false` if either is empty). */
export function cylinderIntersectsAABB(cyl: ReadonlyCylinder, c: ReadonlyAABB3D): boolean {
  if (
    cyl.radius < 0 ||
    cyl.height < 0 ||
    c.max.x < c.min.x ||
    c.max.y < c.min.y ||
    c.max.z < c.min.z
  ) {
    return false;
  }
  const hh = cyl.height * 0.5;
  if (c.max.y < cyl.center.y - hh || c.min.y > cyl.center.y + hh) {
    return false;
  }
  const clampedX = Math.max(c.min.x, Math.min(c.max.x, cyl.center.x));
  const clampedZ = Math.max(c.min.z, Math.min(c.max.z, cyl.center.z));
  const dx = cyl.center.x - clampedX;
  const dz = cyl.center.z - clampedZ;
  return dx * dx + dz * dz <= cyl.radius * cyl.radius;
}

/** Returns `true` if plane `p` intersects or touches sphere `s` (`false` if sphere is empty). */
export function planeIntersectsSphere(p: ReadonlyPlane, s: ReadonlySphere): boolean {
  if (s.radius < 0) {
    return false;
  }
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (nLen === 0) {
    return false;
  }
  const dist = Math.abs(
    p.normal.x * s.center.x + p.normal.y * s.center.y + p.normal.z * s.center.z + p.constant,
  );
  return dist <= s.radius * nLen;
}

/** Returns `true` if plane `p` intersects or touches box `c` (`false` if box is empty). */
export function planeIntersectsAABB(p: ReadonlyPlane, c: ReadonlyAABB3D): boolean {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return false;
  }
  const cx = (c.min.x + c.max.x) * 0.5;
  const cy = (c.min.y + c.max.y) * 0.5;
  const cz = (c.min.z + c.max.z) * 0.5;
  const hx = (c.max.x - c.min.x) * 0.5;
  const hy = (c.max.y - c.min.y) * 0.5;
  const hz = (c.max.z - c.min.z) * 0.5;
  const r = hx * Math.abs(p.normal.x) + hy * Math.abs(p.normal.y) + hz * Math.abs(p.normal.z);
  const dist = Math.abs(p.normal.x * cx + p.normal.y * cy + p.normal.z * cz + p.constant);
  return dist <= r;
}

/** Returns `true` if plane `p` intersects or touches cylinder `cyl` (`false` if cylinder is empty). */
export function planeIntersectsCylinder(p: ReadonlyPlane, cyl: ReadonlyCylinder): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return false;
  }
  const r =
    cyl.radius * Math.hypot(p.normal.x, p.normal.z) + cyl.height * 0.5 * Math.abs(p.normal.y);
  const dist = Math.abs(
    p.normal.x * cyl.center.x + p.normal.y * cyl.center.y + p.normal.z * cyl.center.z + p.constant,
  );
  return dist <= r;
}

/** Returns `true` if plane `p` intersects or touches line segment `seg`. */
export function planeIntersectsSegment(p: ReadonlyPlane, seg: ReadonlySegment3D): boolean {
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return false;
  }
  const d0 =
    p.normal.x * seg.start.x + p.normal.y * seg.start.y + p.normal.z * seg.start.z + p.constant;
  const d1 = p.normal.x * seg.end.x + p.normal.y * seg.end.y + p.normal.z * seg.end.z + p.constant;
  return (d0 <= 0 && d1 >= 0) || (d0 >= 0 && d1 <= 0);
}

/** Returns `true` if plane `p` intersects or touches triangle `t`. */
export function planeIntersectsTriangle(p: ReadonlyPlane, t: ReadonlyTriangle3D): boolean {
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return false;
  }
  const da = p.normal.x * t.a.x + p.normal.y * t.a.y + p.normal.z * t.a.z + p.constant;
  const db = p.normal.x * t.b.x + p.normal.y * t.b.y + p.normal.z * t.b.z + p.constant;
  const dc = p.normal.x * t.c.x + p.normal.y * t.c.y + p.normal.z * t.c.z + p.constant;
  if (!Number.isFinite(da) || !Number.isFinite(db) || !Number.isFinite(dc)) {
    return false;
  }
  return !((da > 0 && db > 0 && dc > 0) || (da < 0 && db < 0 && dc < 0));
}

/** Returns `true` if planes `a` and `b` intersect (not parallel, or parallel and coincident). */
export function planeIntersectsPlane(a: ReadonlyPlane, b: ReadonlyPlane): boolean {
  const aLen = Math.hypot(a.normal.x, a.normal.y, a.normal.z);
  const bLen = Math.hypot(b.normal.x, b.normal.y, b.normal.z);
  if (aLen === 0 || bLen === 0) {
    return false;
  }
  const cx = a.normal.y * b.normal.z - a.normal.z * b.normal.y;
  const cy = a.normal.z * b.normal.x - a.normal.x * b.normal.z;
  const cz = a.normal.x * b.normal.y - a.normal.y * b.normal.x;
  if (Math.hypot(cx, cy, cz) > EPSILON * aLen * bLen) {
    return true;
  }
  // Parallel: check coincidence
  const dot = a.normal.x * b.normal.x + a.normal.y * b.normal.y + a.normal.z * b.normal.z;
  const sign = dot >= 0 ? 1 : -1;
  return Math.abs(a.constant / aLen - (sign * b.constant) / bLen) <= EPSILON;
}

/** Returns `true` if line segment `seg` intersects or is inside sphere `s` (`false` if empty). */
export function segmentIntersectsSphere(seg: ReadonlySegment3D, s: ReadonlySphere): boolean {
  if (s.radius < 0) {
    return false;
  }
  return Segment3D.distanceToPointSq(seg, s.center) <= s.radius * s.radius;
}

/** Returns `true` if line segment `seg` intersects or is inside box `c` (`false` if empty). */
export function segmentIntersectsAABB(seg: ReadonlySegment3D, c: ReadonlyAABB3D): boolean {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  const interval = rayCuboidInterval(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    c,
  );
  return interval !== null && interval[1] >= 0 && interval[0] <= 1;
}

/** Returns `true` if line segment `seg` intersects or is inside cylinder `cyl` (`false` if empty). */
export function segmentIntersectsCylinder(seg: ReadonlySegment3D, cyl: ReadonlyCylinder): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  const interval = rayCylinderInterval(
    seg.start.x - cyl.center.x,
    seg.start.y - cyl.center.y,
    seg.start.z - cyl.center.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    cyl.radius,
    cyl.height * 0.5,
  );
  return interval !== null && interval[1] >= 0 && interval[0] <= 1;
}

/** Returns `true` if line segment `seg` intersects triangle `t`. */
export function segmentIntersectsTriangle(
  seg: ReadonlySegment3D,
  t: ReadonlyTriangle3D,
  backfaceCulling = false,
): boolean {
  const param = rayTriangleParam(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    t,
    backfaceCulling,
  );
  return param >= 0 && param <= 1;
}

/** Returns `true` if triangle `t` and sphere `s` overlap or touch (`false` if sphere is empty). */
export function triangleIntersectsSphere(t: ReadonlyTriangle3D, s: ReadonlySphere): boolean {
  if (s.radius < 0) {
    return false;
  }
  const closest = Triangle3D.closestPointToPoint(t, s.center, scratchTriClosest);
  const dx = s.center.x - closest.x;
  const dy = s.center.y - closest.y;
  const dz = s.center.z - closest.z;
  return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
}

/** Returns `true` if triangles `a` and `b` overlap or touch (3D GJK). */
export function triangleIntersectsTriangle(a: ReadonlyTriangle3D, b: ReadonlyTriangle3D): boolean {
  return gjkIntersects3DRaw(a, Triangle3D.getSupport, b, Triangle3D.getSupport);
}

/**
 * Returns `true` if triangle `t` and box `c` overlap or touch (`false` if box is empty).
 * Uses the 13-axis Separating Axis Theorem (Akenine-Möller).
 */
export function triangleIntersectsAABB(t: ReadonlyTriangle3D, c: ReadonlyAABB3D): boolean {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return false;
  }
  const cx = (c.min.x + c.max.x) * 0.5;
  const cy = (c.min.y + c.max.y) * 0.5;
  const cz = (c.min.z + c.max.z) * 0.5;
  const hx = (c.max.x - c.min.x) * 0.5;
  const hy = (c.max.y - c.min.y) * 0.5;
  const hz = (c.max.z - c.min.z) * 0.5;

  const v0x = t.a.x - cx;
  const v0y = t.a.y - cy;
  const v0z = t.a.z - cz;
  const v1x = t.b.x - cx;
  const v1y = t.b.y - cy;
  const v1z = t.b.z - cz;
  const v2x = t.c.x - cx;
  const v2y = t.c.y - cy;
  const v2z = t.c.z - cz;

  // 3 AABB face normals
  if (Math.min(v0x, v1x, v2x) > hx || Math.max(v0x, v1x, v2x) < -hx) return false;
  if (Math.min(v0y, v1y, v2y) > hy || Math.max(v0y, v1y, v2y) < -hy) return false;
  if (Math.min(v0z, v1z, v2z) > hz || Math.max(v0z, v1z, v2z) < -hz) return false;

  const f0x = v1x - v0x;
  const f0y = v1y - v0y;
  const f0z = v1z - v0z;
  const f1x = v2x - v1x;
  const f1y = v2y - v1y;
  const f1z = v2z - v1z;
  const f2x = v0x - v2x;
  const f2y = v0y - v2y;
  const f2z = v0z - v2z;

  // 9 edge x AABB-axis cross products
  if (!satAxisTest(0, -f0z, f0y, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz))
    return false;
  if (!satAxisTest(0, -f1z, f1y, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz))
    return false;
  if (!satAxisTest(0, -f2z, f2y, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz))
    return false;

  if (!satAxisTest(f0z, 0, -f0x, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz))
    return false;
  if (!satAxisTest(f1z, 0, -f1x, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz))
    return false;
  if (!satAxisTest(f2z, 0, -f2x, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz))
    return false;

  if (!satAxisTest(-f0y, f0x, 0, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz))
    return false;
  if (!satAxisTest(-f1y, f1x, 0, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz))
    return false;
  if (!satAxisTest(-f2y, f2x, 0, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz))
    return false;

  // Triangle face normal
  const nx = f0y * f1z - f0z * f1y;
  const ny = f0z * f1x - f0x * f1z;
  const nz = f0x * f1y - f0y * f1x;
  return satAxisTest(nx, ny, nz, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z, hx, hy, hz);
}

/** Returns `true` if ray `ray` intersects plane `p`. */
export function rayIntersectsPlane(ray: ReadonlyRay3D, p: ReadonlyPlane): boolean {
  const denom =
    p.normal.x * ray.direction.x + p.normal.y * ray.direction.y + p.normal.z * ray.direction.z;
  const dist =
    p.normal.x * ray.origin.x + p.normal.y * ray.origin.y + p.normal.z * ray.origin.z + p.constant;
  if (Math.abs(denom) <= EPSILON) {
    return Math.abs(dist) <= EPSILON && (p.normal.x !== 0 || p.normal.y !== 0 || p.normal.z !== 0);
  }
  return -dist / denom >= 0;
}

/** Returns `true` if ray `ray` intersects sphere `s` (`false` if empty). */
export function rayIntersectsSphere(ray: ReadonlyRay3D, s: ReadonlySphere): boolean {
  return rayIntersectSphere(ray, s, discardVec3) !== null;
}

/** Returns `true` if ray `ray` intersects box `c` (`false` if empty). */
export function rayIntersectsAABB(ray: ReadonlyRay3D, c: ReadonlyAABB3D): boolean {
  return rayIntersectAABB(ray, c, discardVec3) !== null;
}

/** Returns `true` if ray `ray` intersects cylinder `cyl` (`false` if empty). */
export function rayIntersectsCylinder(ray: ReadonlyRay3D, cyl: ReadonlyCylinder): boolean {
  return rayIntersectCylinder(ray, cyl, discardVec3) !== null;
}

/** Returns `true` if ray `ray` intersects triangle `t`. */
export function rayIntersectsTriangle(
  ray: ReadonlyRay3D,
  t: ReadonlyTriangle3D,
  backfaceCulling = false,
): boolean {
  return (
    rayTriangleParam(
      ray.origin.x,
      ray.origin.y,
      ray.origin.z,
      ray.direction.x,
      ray.direction.y,
      ray.direction.z,
      t,
      backfaceCulling,
    ) >= 0
  );
}

/** Computes the hit point of `ray` against plane `p` into `out`, or `null` if no hit. */
export function rayIntersectPlane(
  ray: ReadonlyRay3D,
  p: ReadonlyPlane,
  out = new Vec3(),
): Vec3 | null {
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return null;
  }
  const denom =
    p.normal.x * ray.direction.x + p.normal.y * ray.direction.y + p.normal.z * ray.direction.z;
  const dist =
    p.normal.x * ray.origin.x + p.normal.y * ray.origin.y + p.normal.z * ray.origin.z + p.constant;
  if (Math.abs(denom) <= EPSILON) {
    return Math.abs(dist) <= EPSILON ? out.set(ray.origin.x, ray.origin.y, ray.origin.z) : null;
  }
  const t = -dist / denom;
  if (t < 0) {
    return null;
  }
  return out.set(
    ray.origin.x + ray.direction.x * t,
    ray.origin.y + ray.direction.y * t,
    ray.origin.z + ray.direction.z * t,
  );
}

/**
 * Computes the nearest forward hit point of `ray` against sphere `s` into `out`, or `null` if no hit.
 * If `ray.origin` is inside `s`, returns `ray.origin` (`t = 0`).
 */
export function rayIntersectSphere(
  ray: ReadonlyRay3D,
  s: ReadonlySphere,
  out = new Vec3(),
): Vec3 | null {
  if (s.radius < 0) {
    return null;
  }
  const ocx = ray.origin.x - s.center.x;
  const ocy = ray.origin.y - s.center.y;
  const ocz = ray.origin.z - s.center.z;
  const dx = ray.direction.x;
  const dy = ray.direction.y;
  const dz = ray.direction.z;
  const a = dx * dx + dy * dy + dz * dz;
  const b = ocx * dx + ocy * dy + ocz * dz;
  const k = ocx * ocx + ocy * ocy + ocz * ocz - s.radius * s.radius;

  if (a === 0) {
    return k <= 0 ? out.set(ray.origin.x, ray.origin.y, ray.origin.z) : null;
  }

  const disc = b * b - a * k;
  if (disc < 0) {
    return null;
  }
  const sqrtDisc = Math.sqrt(disc);
  const t0 = (-b - sqrtDisc) / a;
  const t1 = (-b + sqrtDisc) / a;
  if (t1 < 0) {
    return null;
  }
  const t = t0 >= 0 ? t0 : 0;
  return out.set(ray.origin.x + dx * t, ray.origin.y + dy * t, ray.origin.z + dz * t);
}

/**
 * Computes the nearest forward hit point of `ray` against box `c` into `out`, or `null` if no hit.
 * If `ray.origin` is inside `c`, returns `ray.origin` (`t = 0`).
 */
export function rayIntersectAABB(
  ray: ReadonlyRay3D,
  c: ReadonlyAABB3D,
  out = new Vec3(),
): Vec3 | null {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return null;
  }
  const dx = ray.direction.x;
  const dy = ray.direction.y;
  const dz = ray.direction.z;
  if (dx === 0 && dy === 0 && dz === 0) {
    return aabbContainsPoint(c, ray.origin)
      ? out.set(ray.origin.x, ray.origin.y, ray.origin.z)
      : null;
  }
  const interval = rayCuboidInterval(ray.origin.x, ray.origin.y, ray.origin.z, dx, dy, dz, c);
  if (interval === null || interval[1] < 0) {
    return null;
  }
  const t = interval[0] >= 0 ? interval[0] : 0;
  return out.set(ray.origin.x + dx * t, ray.origin.y + dy * t, ray.origin.z + dz * t);
}

/**
 * Computes the nearest forward hit point of `ray` against cylinder `cyl` into `out`, or `null` if no hit.
 * If `ray.origin` is inside `cyl`, returns `ray.origin` (`t = 0`).
 */
export function rayIntersectCylinder(
  ray: ReadonlyRay3D,
  cyl: ReadonlyCylinder,
  out = new Vec3(),
): Vec3 | null {
  if (cyl.radius < 0 || cyl.height < 0) {
    return null;
  }
  const dx = ray.direction.x;
  const dy = ray.direction.y;
  const dz = ray.direction.z;
  if (dx === 0 && dy === 0 && dz === 0) {
    return cylinderContainsPoint(cyl, ray.origin)
      ? out.set(ray.origin.x, ray.origin.y, ray.origin.z)
      : null;
  }
  const interval = rayCylinderInterval(
    ray.origin.x - cyl.center.x,
    ray.origin.y - cyl.center.y,
    ray.origin.z - cyl.center.z,
    dx,
    dy,
    dz,
    cyl.radius,
    cyl.height * 0.5,
  );
  if (interval === null || interval[1] < 0) {
    return null;
  }
  const t = interval[0] >= 0 ? interval[0] : 0;
  return out.set(ray.origin.x + dx * t, ray.origin.y + dy * t, ray.origin.z + dz * t);
}

/** Computes the hit point of `ray` against triangle `t` into `out`, or `null` if no hit. */
export function rayIntersectTriangle(
  ray: ReadonlyRay3D,
  t: ReadonlyTriangle3D,
  backfaceCulling = false,
  out = new Vec3(),
): Vec3 | null {
  const param = rayTriangleParam(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    t,
    backfaceCulling,
  );
  if (param < 0) {
    return null;
  }
  return out.set(
    ray.origin.x + ray.direction.x * param,
    ray.origin.y + ray.direction.y * param,
    ray.origin.z + ray.direction.z * param,
  );
}

/** Computes the intersection point of line segment `seg` and plane `p` into `out`, or `null` if disjoint. */
export function segmentIntersectPlane(
  seg: ReadonlySegment3D,
  p: ReadonlyPlane,
  out = new Vec3(),
): Vec3 | null {
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return null;
  }
  const dx = seg.end.x - seg.start.x;
  const dy = seg.end.y - seg.start.y;
  const dz = seg.end.z - seg.start.z;
  const denom = p.normal.x * dx + p.normal.y * dy + p.normal.z * dz;
  const dist =
    p.normal.x * seg.start.x + p.normal.y * seg.start.y + p.normal.z * seg.start.z + p.constant;

  if (Math.abs(denom) <= EPSILON) {
    return Math.abs(dist) <= EPSILON ? out.set(seg.start.x, seg.start.y, seg.start.z) : null;
  }
  const t = -dist / denom;
  if (t < 0 || t > 1) {
    return null;
  }
  return out.set(seg.start.x + dx * t, seg.start.y + dy * t, seg.start.z + dz * t);
}

/**
 * Computes the first intersection point of line segment `seg` with sphere `s` into `out`, or `null` if disjoint.
 * If `seg.start` is inside `s`, returns `seg.start` (`t = 0`).
 */
export function segmentIntersectSphere(
  seg: ReadonlySegment3D,
  s: ReadonlySphere,
  out = new Vec3(),
): Vec3 | null {
  if (s.radius < 0) {
    return null;
  }
  const ocx = seg.start.x - s.center.x;
  const ocy = seg.start.y - s.center.y;
  const ocz = seg.start.z - s.center.z;
  const dx = seg.end.x - seg.start.x;
  const dy = seg.end.y - seg.start.y;
  const dz = seg.end.z - seg.start.z;
  const a = dx * dx + dy * dy + dz * dz;
  const b = ocx * dx + ocy * dy + ocz * dz;
  const k = ocx * ocx + ocy * ocy + ocz * ocz - s.radius * s.radius;

  if (a === 0) {
    return k <= 0 ? out.set(seg.start.x, seg.start.y, seg.start.z) : null;
  }

  const disc = b * b - a * k;
  if (disc < 0) {
    return null;
  }
  const sqrtDisc = Math.sqrt(disc);
  const t0 = (-b - sqrtDisc) / a;
  const t1 = (-b + sqrtDisc) / a;
  if (t1 < 0 || t0 > 1) {
    return null;
  }
  const t = t0 >= 0 ? t0 : 0;
  return out.set(seg.start.x + dx * t, seg.start.y + dy * t, seg.start.z + dz * t);
}

/**
 * Computes the first intersection point of line segment `seg` with box `c` into `out`, or `null` if disjoint.
 * If `seg.start` is inside `c`, returns `seg.start` (`t = 0`).
 */
export function segmentIntersectAABB(
  seg: ReadonlySegment3D,
  c: ReadonlyAABB3D,
  out = new Vec3(),
): Vec3 | null {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return null;
  }
  const dx = seg.end.x - seg.start.x;
  const dy = seg.end.y - seg.start.y;
  const dz = seg.end.z - seg.start.z;
  if (dx === 0 && dy === 0 && dz === 0) {
    return aabbContainsPoint(c, seg.start) ? out.set(seg.start.x, seg.start.y, seg.start.z) : null;
  }
  const interval = rayCuboidInterval(seg.start.x, seg.start.y, seg.start.z, dx, dy, dz, c);
  if (interval === null || interval[1] < 0 || interval[0] > 1) {
    return null;
  }
  const t = interval[0] >= 0 ? interval[0] : 0;
  return out.set(seg.start.x + dx * t, seg.start.y + dy * t, seg.start.z + dz * t);
}

/**
 * Computes the first intersection point of line segment `seg` with cylinder `cyl` into `out`, or `null` if disjoint.
 * If `seg.start` is inside `cyl`, returns `seg.start` (`t = 0`).
 */
export function segmentIntersectCylinder(
  seg: ReadonlySegment3D,
  cyl: ReadonlyCylinder,
  out = new Vec3(),
): Vec3 | null {
  if (cyl.radius < 0 || cyl.height < 0) {
    return null;
  }
  const dx = seg.end.x - seg.start.x;
  const dy = seg.end.y - seg.start.y;
  const dz = seg.end.z - seg.start.z;
  if (dx === 0 && dy === 0 && dz === 0) {
    return cylinderContainsPoint(cyl, seg.start)
      ? out.set(seg.start.x, seg.start.y, seg.start.z)
      : null;
  }
  const interval = rayCylinderInterval(
    seg.start.x - cyl.center.x,
    seg.start.y - cyl.center.y,
    seg.start.z - cyl.center.z,
    dx,
    dy,
    dz,
    cyl.radius,
    cyl.height * 0.5,
  );
  if (interval === null || interval[1] < 0 || interval[0] > 1) {
    return null;
  }
  const t = interval[0] >= 0 ? interval[0] : 0;
  return out.set(seg.start.x + dx * t, seg.start.y + dy * t, seg.start.z + dz * t);
}

/** Computes the intersection point of line segment `seg` with triangle `t` into `out`, or `null` if disjoint. */
export function segmentIntersectTriangle(
  seg: ReadonlySegment3D,
  t: ReadonlyTriangle3D,
  backfaceCulling = false,
  out = new Vec3(),
): Vec3 | null {
  const dx = seg.end.x - seg.start.x;
  const dy = seg.end.y - seg.start.y;
  const dz = seg.end.z - seg.start.z;
  const param = rayTriangleParam(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    dx,
    dy,
    dz,
    t,
    backfaceCulling,
  );
  if (param < 0 || param > 1) {
    return null;
  }
  return out.set(seg.start.x + dx * param, seg.start.y + dy * param, seg.start.z + dz * param);
}
