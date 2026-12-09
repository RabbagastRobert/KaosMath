import type { ReadonlyBezier3D } from "../../curves/Bezier3D.js";
import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyCapsule3D } from "../../geometry/3d/Capsule3D.js";
import type { ReadonlyCone } from "../../geometry/3d/Cone.js";
import type { ReadonlyConvexMesh } from "../../geometry/3d/ConvexMesh.js";
import type { ReadonlyCylinder } from "../../geometry/3d/Cylinder.js";
import type { ReadonlyFrustum } from "../../geometry/3d/Frustum.js";
import type { ReadonlyOBB3D } from "../../geometry/3d/OBB3D.js";
import type { ReadonlyOrientedCapsule3D } from "../../geometry/3d/OrientedCapsule3D.js";
import type { ReadonlyPlane } from "../../geometry/3d/Plane.js";
import type { ReadonlySegment3D } from "../../geometry/3d/Segment3D.js";
import type { ReadonlySphere } from "../../geometry/3d/Sphere.js";
import type { ReadonlyTriangle3D } from "../../geometry/3d/Triangle3D.js";
import type { ReadonlyTriangleMesh } from "../../geometry/3d/TriangleMesh.js";
import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { closestPointOnTriangle3DCoords } from "../../core/_internal.js";
import { Bezier3D } from "../../curves/Bezier3D.js";
import { ConvexMesh } from "../../geometry/3d/ConvexMesh.js";
import { Frustum } from "../../geometry/3d/Frustum.js";
import { Plane } from "../../geometry/3d/Plane.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  aabbContainsPoint,
  aabbIntersectsAABB,
  cylinderContainsPoint,
  cylinderIntersectsAABB,
  segmentIntersectsAABB,
  segmentIntersectsCylinder,
  segmentIntersectsSphere,
  segmentIntersectsTriangle,
  sphereContainsPoint,
  sphereIntersectsAABB,
  triangleIntersectsAABB,
} from "./primitives.js";
import {
  capsuleContainsPoint,
  capsuleIntersectsSegment,
  coneContainsPoint,
  coneIntersectsSphere,
  frustumContainsPoint,
  frustumIntersectsAABB,
  rayIntersectCone,
} from "./shapes.js";

export const EPSILON = 1e-12;
export const BEZIER_FLATNESS_SQ = 1e-10;
export const BEZIER_MAX_DEPTH = 14;
export const GOLDEN_RATIO_CONJ = 0.3819660112501051; // (3 - sqrt(5)) / 2

/** Write-only discard sink for boolean `*Intersects*` wrappers (never read, never returned). */
export const discardVec3 = /* @__PURE__ */ new Vec3();

/** Tests all 8 corners of `obb` against `containsPoint(shape, corner)` without allocating a corner array. */
export function obbAllCornersContain<T>(
  obb: ReadonlyOBB3D,
  shape: T,
  containsPoint: (shape: T, p: ReadonlyVec3) => boolean,
): boolean {
  const qx = obb.rotation.x;
  const qy = obb.rotation.y;
  const qz = obb.rotation.z;
  const qw = obb.rotation.w;
  const x2 = qx + qx;
  const y2 = qy + qy;
  const z2 = qz + qz;
  const xx = qx * x2;
  const xy = qx * y2;
  const xz = qx * z2;
  const yy = qy * y2;
  const yz = qy * z2;
  const zz = qz * z2;
  const wx = qw * x2;
  const wy = qw * y2;
  const wz = qw * z2;

  const hx = obb.halfExtents.x;
  const hy = obb.halfExtents.y;
  const hz = obb.halfExtents.z;

  const ex0 = (1 - (yy + zz)) * hx;
  const ey0 = (xy + wz) * hx;
  const ez0 = (xz - wy) * hx;

  const ex1 = (xy - wz) * hy;
  const ey1 = (1 - (xx + zz)) * hy;
  const ez1 = (yz + wx) * hy;

  const ex2 = (xz + wy) * hz;
  const ey2 = (yz - wx) * hz;
  const ez2 = (1 - (xx + yy)) * hz;

  const cx = obb.center.x;
  const cy = obb.center.y;
  const cz = obb.center.z;
  const corner = { x: 0, y: 0, z: 0 };

  for (let i = 0; i < 8; i++) {
    const sx = i & 1 ? 1 : -1;
    const sy = i & 2 ? 1 : -1;
    const sz = i & 4 ? 1 : -1;
    corner.x = cx + sx * ex0 + sy * ex1 + sz * ex2;
    corner.y = cy + sx * ey0 + sy * ey1 + sz * ey2;
    corner.z = cz + sx * ez0 + sy * ez1 + sz * ez2;
    if (!containsPoint(shape, corner)) {
      return false;
    }
  }
  return true;
}

export function orientedCapsule3DToCapsule(cap: ReadonlyOrientedCapsule3D): ReadonlyCapsule3D {
  const qx = cap.rotation.x;
  const qy = cap.rotation.y;
  const qz = cap.rotation.z;
  const qw = cap.rotation.w;
  const ux = 2 * (qx * qy - qw * qz) * cap.halfHeight;
  const uy = (1 - 2 * (qx * qx + qz * qz)) * cap.halfHeight;
  const uz = 2 * (qy * qz + qw * qx) * cap.halfHeight;
  return {
    start: { x: cap.center.x - ux, y: cap.center.y - uy, z: cap.center.z - uz },
    end: { x: cap.center.x + ux, y: cap.center.y + uy, z: cap.center.z + uz },
    radius: cap.radius,
  };
}

export function obb3DLocalBox(obb: ReadonlyOBB3D): ReadonlyAABB3D {
  return {
    min: { x: -obb.halfExtents.x, y: -obb.halfExtents.y, z: -obb.halfExtents.z },
    max: { x: obb.halfExtents.x, y: obb.halfExtents.y, z: obb.halfExtents.z },
  };
}

export function obb3DWorldToLocalDir(obb: ReadonlyOBB3D, d: ReadonlyVec3, out = new Vec3()): Vec3 {
  const qx = obb.rotation.x;
  const qy = obb.rotation.y;
  const qz = obb.rotation.z;
  const qw = obb.rotation.w;
  const x2 = qx + qx;
  const y2 = qy + qy;
  const z2 = qz + qz;
  const xx = qx * x2;
  const xy = qx * y2;
  const xz = qx * z2;
  const yy = qy * y2;
  const yz = qy * z2;
  const zz = qz * z2;
  const wx = qw * x2;
  const wy = qw * y2;
  const wz = qw * z2;
  const dx = d.x;
  const dy = d.y;
  const dz = d.z;
  return out.set(
    dx * (1 - (yy + zz)) + dy * (xy + wz) + dz * (xz - wy),
    dx * (xy - wz) + dy * (1 - (xx + zz)) + dz * (yz + wx),
    dx * (xz + wy) + dy * (yz - wx) + dz * (1 - (xx + yy)),
  );
}

export function obb3DPlaneProjectedRadius(obb: ReadonlyOBB3D, n: ReadonlyVec3): number {
  const qx = obb.rotation.x;
  const qy = obb.rotation.y;
  const qz = obb.rotation.z;
  const qw = obb.rotation.w;
  const x2 = qx + qx;
  const y2 = qy + qy;
  const z2 = qz + qz;
  const xx = qx * x2;
  const xy = qx * y2;
  const xz = qx * z2;
  const yy = qy * y2;
  const yz = qy * z2;
  const zz = qz * z2;
  const wx = qw * x2;
  const wy = qw * y2;
  const wz = qw * z2;

  const u0x = 1 - (yy + zz);
  const u0y = xy + wz;
  const u0z = xz - wy;
  const u1x = xy - wz;
  const u1y = 1 - (xx + zz);
  const u1z = yz + wx;
  const u2x = xz + wy;
  const u2y = yz - wx;
  const u2z = 1 - (xx + yy);

  return (
    Math.abs(n.x * u0x + n.y * u0y + n.z * u0z) * obb.halfExtents.x +
    Math.abs(n.x * u1x + n.y * u1y + n.z * u1z) * obb.halfExtents.y +
    Math.abs(n.x * u2x + n.y * u2y + n.z * u2z) * obb.halfExtents.z
  );
}

export function pointToBoxDistanceSq3D(
  px: number,
  py: number,
  pz: number,
  c: ReadonlyAABB3D,
): number {
  const cx = Math.max(c.min.x, Math.min(px, c.max.x));
  const cy = Math.max(c.min.y, Math.min(py, c.max.y));
  const cz = Math.max(c.min.z, Math.min(pz, c.max.z));
  const dx = px - cx;
  const dy = py - cy;
  const dz = pz - cz;
  return dx * dx + dy * dy + dz * dz;
}

/**
 * Computes the squared minimum distance between a 3D segment and an AABB.
 * Uses golden-section search on the convex unimodal function `distSq(seg(t), box)` for `t in [0, 1]`.
 */
export function segmentToBoxDistanceSq3D(seg: ReadonlySegment3D, c: ReadonlyAABB3D): number {
  if (segmentIntersectsAABB(seg, c)) {
    return 0;
  }
  const ax = seg.start.x;
  const ay = seg.start.y;
  const az = seg.start.z;
  const dx = seg.end.x - ax;
  const dy = seg.end.y - ay;
  const dz = seg.end.z - az;
  const evalDistSq = (t: number): number =>
    pointToBoxDistanceSq3D(ax + dx * t, ay + dy * t, az + dz * t, c);

  let lo = 0;
  let hi = 1;
  let m1 = lo + GOLDEN_RATIO_CONJ * (hi - lo);
  let m2 = hi - GOLDEN_RATIO_CONJ * (hi - lo);
  let f1 = evalDistSq(m1);
  let f2 = evalDistSq(m2);

  for (let i = 0; i < 40; i++) {
    if (f1 < f2) {
      hi = m2;
      m2 = m1;
      f2 = f1;
      m1 = lo + GOLDEN_RATIO_CONJ * (hi - lo);
      f1 = evalDistSq(m1);
    } else {
      lo = m1;
      m1 = m2;
      f1 = f2;
      m2 = hi - GOLDEN_RATIO_CONJ * (hi - lo);
      f2 = evalDistSq(m2);
    }
  }
  return Math.min(evalDistSq(0), evalDistSq(1), f1, f2);
}

export function solveCubicInUnitInterval3D(a: number, b: number, c: number, d: number): number[] {
  const roots: number[] = [];
  const tryPush = (t: number): void => {
    if (t >= -1e-9 && t <= 1 + 1e-9) {
      let r = Math.max(0, Math.min(1, t));
      const f = ((a * r + b) * r + c) * r + d;
      const df = (3 * a * r + 2 * b) * r + c;
      if (Math.abs(df) > 1e-14) {
        const next = r - f / df;
        if (next >= -1e-9 && next <= 1 + 1e-9) {
          r = Math.max(0, Math.min(1, next));
        }
      }
      roots.push(r);
    }
  };

  if (Math.abs(a) <= EPSILON) {
    if (Math.abs(b) <= EPSILON) {
      if (Math.abs(c) > EPSILON) {
        tryPush(-d / c);
      }
      return roots;
    }
    const disc = c * c - 4 * b * d;
    if (disc >= -EPSILON) {
      const s = Math.sqrt(Math.max(0, disc));
      tryPush((-c - s) / (2 * b));
      if (s > 0) {
        tryPush((-c + s) / (2 * b));
      }
    }
    return roots;
  }

  const invA = 1 / a;
  const b1 = b * invA;
  const c1 = c * invA;
  const d1 = d * invA;
  const b1Over3 = b1 / 3;
  const p = c1 - b1 * b1Over3;
  const q = (2 * b1 * b1 * b1) / 27 - (b1 * c1) / 3 + d1;
  const halfQ = q * 0.5;
  const thirdP = p / 3;
  const disc = halfQ * halfQ + thirdP * thirdP * thirdP;

  if (disc > EPSILON) {
    const sqrtD = Math.sqrt(disc);
    const u = Math.cbrt(-halfQ + sqrtD);
    const v = Math.cbrt(-halfQ - sqrtD);
    tryPush(u + v - b1Over3);
  } else if (disc >= -EPSILON) {
    const u = Math.cbrt(-halfQ);
    tryPush(2 * u - b1Over3);
    tryPush(-u - b1Over3);
  } else {
    const r = Math.sqrt(-thirdP);
    const phi = Math.acos(Math.max(-1, Math.min(1, -halfQ / (r * r * r))));
    const twoR = 2 * r;
    tryPush(twoR * Math.cos(phi / 3) - b1Over3);
    tryPush(twoR * Math.cos((phi + 2 * Math.PI) / 3) - b1Over3);
    tryPush(twoR * Math.cos((phi + 4 * Math.PI) / 3) - b1Over3);
  }

  return roots;
}

export function splitBezier3DHalf(b: ReadonlyBezier3D): [ReadonlyBezier3D, ReadonlyBezier3D] {
  const m01x = (b.p0.x + b.p1.x) * 0.5;
  const m01y = (b.p0.y + b.p1.y) * 0.5;
  const m01z = (b.p0.z + b.p1.z) * 0.5;
  const m12x = (b.p1.x + b.p2.x) * 0.5;
  const m12y = (b.p1.y + b.p2.y) * 0.5;
  const m12z = (b.p1.z + b.p2.z) * 0.5;
  const m23x = (b.p2.x + b.p3.x) * 0.5;
  const m23y = (b.p2.y + b.p3.y) * 0.5;
  const m23z = (b.p2.z + b.p3.z) * 0.5;
  const m012x = (m01x + m12x) * 0.5;
  const m012y = (m01y + m12y) * 0.5;
  const m012z = (m01z + m12z) * 0.5;
  const m123x = (m12x + m23x) * 0.5;
  const m123y = (m12y + m23y) * 0.5;
  const m123z = (m12z + m23z) * 0.5;
  const mid = {
    x: (m012x + m123x) * 0.5,
    y: (m012y + m123y) * 0.5,
    z: (m012z + m123z) * 0.5,
  };
  return [
    {
      p0: b.p0,
      p1: { x: m01x, y: m01y, z: m01z },
      p2: { x: m012x, y: m012y, z: m012z },
      p3: mid,
    },
    {
      p0: mid,
      p1: { x: m123x, y: m123y, z: m123z },
      p2: { x: m23x, y: m23y, z: m23z },
      p3: b.p3,
    },
  ];
}

export function bezier3DFlatnessSq(b: ReadonlyBezier3D): number {
  const ux = 3 * b.p1.x - 2 * b.p0.x - b.p3.x;
  const uy = 3 * b.p1.y - 2 * b.p0.y - b.p3.y;
  const uz = 3 * b.p1.z - 2 * b.p0.z - b.p3.z;
  const vx = 3 * b.p2.x - 2 * b.p3.x - b.p0.x;
  const vy = 3 * b.p2.y - 2 * b.p3.y - b.p0.y;
  const vz = 3 * b.p2.z - 2 * b.p3.z - b.p0.z;
  return (
    (Math.max(ux * ux, vx * vx) + Math.max(uy * uy, vy * vy) + Math.max(uz * uz, vz * vz)) / 16
  );
}

export function bezier3DControlBox(b: ReadonlyBezier3D): ReadonlyAABB3D {
  return {
    min: {
      x: Math.min(b.p0.x, b.p1.x, b.p2.x, b.p3.x),
      y: Math.min(b.p0.y, b.p1.y, b.p2.y, b.p3.y),
      z: Math.min(b.p0.z, b.p1.z, b.p2.z, b.p3.z),
    },
    max: {
      x: Math.max(b.p0.x, b.p1.x, b.p2.x, b.p3.x),
      y: Math.max(b.p0.y, b.p1.y, b.p2.y, b.p3.y),
      z: Math.max(b.p0.z, b.p1.z, b.p2.z, b.p3.z),
    },
  };
}

export function convexContainsBezier3D(
  b: ReadonlyBezier3D,
  containsPoint: (p: ReadonlyVec3) => boolean,
  depth = 0,
): boolean {
  if (!containsPoint(b.p0) || !containsPoint(b.p3)) {
    return false;
  }
  if (containsPoint(b.p1) && containsPoint(b.p2)) {
    return true;
  }
  if (depth >= BEZIER_MAX_DEPTH) {
    return containsPoint(Bezier3D.at(b, 0.5));
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    convexContainsBezier3D(left, containsPoint, depth + 1) &&
    convexContainsBezier3D(right, containsPoint, depth + 1)
  );
}

export function bezierIntersectsBox3DRec(
  b: ReadonlyBezier3D,
  c: ReadonlyAABB3D,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  if (!aabbIntersectsAABB(cb, c)) {
    return false;
  }
  if (aabbContainsPoint(c, b.p0) || aabbContainsPoint(c, b.p3)) {
    return true;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return segmentIntersectsAABB({ start: b.p0, end: b.p3 }, c);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsBox3DRec(left, c, depth + 1) || bezierIntersectsBox3DRec(right, c, depth + 1)
  );
}

export function bezierIntersectsSphere3DRec(
  b: ReadonlyBezier3D,
  s: ReadonlySphere,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  if (!sphereIntersectsAABB(s, cb)) {
    return false;
  }
  if (sphereContainsPoint(s, b.p0) || sphereContainsPoint(s, b.p3)) {
    return true;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return segmentIntersectsSphere({ start: b.p0, end: b.p3 }, s);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsSphere3DRec(left, s, depth + 1) ||
    bezierIntersectsSphere3DRec(right, s, depth + 1)
  );
}

export function bezierIntersectsCapsule3DRec(
  b: ReadonlyBezier3D,
  cap: ReadonlyCapsule3D,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  const capBox: ReadonlyAABB3D = {
    min: {
      x: Math.min(cap.start.x, cap.end.x) - cap.radius,
      y: Math.min(cap.start.y, cap.end.y) - cap.radius,
      z: Math.min(cap.start.z, cap.end.z) - cap.radius,
    },
    max: {
      x: Math.max(cap.start.x, cap.end.x) + cap.radius,
      y: Math.max(cap.start.y, cap.end.y) + cap.radius,
      z: Math.max(cap.start.z, cap.end.z) + cap.radius,
    },
  };
  if (!aabbIntersectsAABB(cb, capBox)) {
    return false;
  }
  if (capsuleContainsPoint(cap, b.p0) || capsuleContainsPoint(cap, b.p3)) {
    return true;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return capsuleIntersectsSegment(cap, { start: b.p0, end: b.p3 });
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsCapsule3DRec(left, cap, depth + 1) ||
    bezierIntersectsCapsule3DRec(right, cap, depth + 1)
  );
}

export function bezierIntersectsCylinder3DRec(
  b: ReadonlyBezier3D,
  cyl: ReadonlyCylinder,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  if (!cylinderIntersectsAABB(cyl, cb)) {
    return false;
  }
  if (cylinderContainsPoint(cyl, b.p0) || cylinderContainsPoint(cyl, b.p3)) {
    return true;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return segmentIntersectsCylinder({ start: b.p0, end: b.p3 }, cyl);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsCylinder3DRec(left, cyl, depth + 1) ||
    bezierIntersectsCylinder3DRec(right, cyl, depth + 1)
  );
}

export function bezierIntersectsCone3DRec(
  b: ReadonlyBezier3D,
  cone: ReadonlyCone,
  depth: number,
): boolean {
  if (coneContainsPoint(cone, b.p0) || coneContainsPoint(cone, b.p3)) {
    return true;
  }
  const cb = bezier3DControlBox(b);
  const bx = (cb.min.x + cb.max.x) * 0.5;
  const by = (cb.min.y + cb.max.y) * 0.5;
  const bz = (cb.min.z + cb.max.z) * 0.5;
  const br = Math.hypot(cb.max.x - bx, cb.max.y - by, cb.max.z - bz);
  if (!coneIntersectsSphere(cone, { center: { x: bx, y: by, z: bz }, radius: br })) {
    return false;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    const dx = b.p3.x - b.p0.x;
    const dy = b.p3.y - b.p0.y;
    const dz = b.p3.z - b.p0.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    if (lenSq <= EPSILON) {
      return coneContainsPoint(cone, b.p0);
    }
    const hit = rayIntersectCone({ origin: b.p0, direction: { x: dx, y: dy, z: dz } }, cone);
    if (hit === null) {
      return false;
    }
    const u = ((hit.x - b.p0.x) * dx + (hit.y - b.p0.y) * dy + (hit.z - b.p0.z) * dz) / lenSq;
    return u >= -1e-9 && u <= 1 + 1e-9;
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsCone3DRec(left, cone, depth + 1) ||
    bezierIntersectsCone3DRec(right, cone, depth + 1)
  );
}

export function bezierIntersectsTriangle3DRec(
  b: ReadonlyBezier3D,
  t: ReadonlyTriangle3D,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  if (!triangleIntersectsAABB(t, cb)) {
    return false;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return segmentIntersectsTriangle({ start: b.p0, end: b.p3 }, t);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsTriangle3DRec(left, t, depth + 1) ||
    bezierIntersectsTriangle3DRec(right, t, depth + 1)
  );
}

export function frustumIntersectsBezier3DRec(
  f: ReadonlyFrustum,
  b: ReadonlyBezier3D,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  if (!frustumIntersectsAABB(f, cb)) {
    return false;
  }
  if (frustumContainsPoint(f, b.p0) || frustumContainsPoint(f, b.p3)) {
    return true;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    // Clip chord against all 6 frustum planes
    const ax = b.p0.x;
    const ay = b.p0.y;
    const az = b.p0.z;
    const dx = b.p3.x - ax;
    const dy = b.p3.y - ay;
    const dz = b.p3.z - az;
    let tMin = 0;
    let tMax = 1;
    for (let i = 0; i < 6; i++) {
      const p =
        i === 0
          ? f.left
          : i === 1
            ? f.right
            : i === 2
              ? f.bottom
              : i === 3
                ? f.top
                : i === 4
                  ? f.near
                  : f.far;
      const d0 = p.normal.x * ax + p.normal.y * ay + p.normal.z * az + p.constant;
      const dd = p.normal.x * dx + p.normal.y * dy + p.normal.z * dz;
      if (Math.abs(dd) <= EPSILON) {
        if (d0 > 0) {
          return false;
        }
      } else {
        const t = -d0 / dd;
        if (dd > 0) {
          if (t < tMax) tMax = t;
        } else {
          if (t > tMin) tMin = t;
        }
        if (tMin > tMax) {
          return false;
        }
      }
    }
    return true;
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    frustumIntersectsBezier3DRec(f, left, depth + 1) ||
    frustumIntersectsBezier3DRec(f, right, depth + 1)
  );
}

export function bezierIntersectsBezier3DRec(
  a: ReadonlyBezier3D,
  b: ReadonlyBezier3D,
  eps: number,
  epsSq: number,
  depth: number,
): boolean {
  const ac = bezier3DControlBox(a);
  const bc = bezier3DControlBox(b);
  if (
    ac.max.x < bc.min.x - eps ||
    bc.max.x < ac.min.x - eps ||
    ac.max.y < bc.min.y - eps ||
    bc.max.y < ac.min.y - eps ||
    ac.max.z < bc.min.z - eps ||
    bc.max.z < ac.min.z - eps
  ) {
    return false;
  }
  const aFlat = bezier3DFlatnessSq(a) <= BEZIER_FLATNESS_SQ;
  const bFlat = bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ;
  if ((aFlat && bFlat) || depth >= BEZIER_MAX_DEPTH) {
    const distSq = segmentToSegmentDistanceSq3D(
      a.p0.x,
      a.p0.y,
      a.p0.z,
      a.p3.x,
      a.p3.y,
      a.p3.z,
      b.p0.x,
      b.p0.y,
      b.p0.z,
      b.p3.x,
      b.p3.y,
      b.p3.z,
    );
    return distSq <= epsSq;
  }
  const aDiagSq =
    (ac.max.x - ac.min.x) * (ac.max.x - ac.min.x) +
    (ac.max.y - ac.min.y) * (ac.max.y - ac.min.y) +
    (ac.max.z - ac.min.z) * (ac.max.z - ac.min.z);
  const bDiagSq =
    (bc.max.x - bc.min.x) * (bc.max.x - bc.min.x) +
    (bc.max.y - bc.min.y) * (bc.max.y - bc.min.y) +
    (bc.max.z - bc.min.z) * (bc.max.z - bc.min.z);
  if (!aFlat && (bFlat || aDiagSq >= bDiagSq)) {
    const [aL, aR] = splitBezier3DHalf(a);
    return (
      bezierIntersectsBezier3DRec(aL, b, eps, epsSq, depth + 1) ||
      bezierIntersectsBezier3DRec(aR, b, eps, epsSq, depth + 1)
    );
  }
  const [bL, bR] = splitBezier3DHalf(b);
  return (
    bezierIntersectsBezier3DRec(a, bL, eps, epsSq, depth + 1) ||
    bezierIntersectsBezier3DRec(a, bR, eps, epsSq, depth + 1)
  );
}

export function linearIntersectBezier3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  b: ReadonlyBezier3D,
  minU: number,
  maxU: number,
  epsilon: number,
  out: Vec3,
): Vec3 | null {
  if (epsilon < 0) {
    return null;
  }
  const lenSq = dx * dx + dy * dy + dz * dz;
  const epsSq = epsilon * epsilon;
  if (lenSq <= EPSILON) {
    return Bezier3D.distanceToPointSq(b, { x: ox, y: oy, z: oz }) <= epsSq
      ? out.set(ox, oy, oz)
      : null;
  }

  let bestU = Infinity;
  let bestX = 0;
  let bestY = 0;
  let bestZ = 0;

  const visit = (cur: ReadonlyBezier3D, depth: number): void => {
    const cb = bezier3DControlBox(cur);
    const expanded: ReadonlyAABB3D = {
      min: { x: cb.min.x - epsilon, y: cb.min.y - epsilon, z: cb.min.z - epsilon },
      max: { x: cb.max.x + epsilon, y: cb.max.y + epsilon, z: cb.max.z + epsilon },
    };

    // Slab test of linear primitive against expanded control box
    let tMin = minU;
    let tMax = maxU;
    const axes: [number, number, number, number][] = [
      [ox, dx, expanded.min.x, expanded.max.x],
      [oy, dy, expanded.min.y, expanded.max.y],
      [oz, dz, expanded.min.z, expanded.max.z],
    ];
    for (let i = 0; i < 3; i++) {
      const [o, d, mn, mx] = axes[i];
      if (Math.abs(d) <= EPSILON) {
        if (o < mn || o > mx) {
          return;
        }
      } else {
        const inv = 1 / d;
        let t1 = (mn - o) * inv;
        let t2 = (mx - o) * inv;
        if (t1 > t2) {
          const tmp = t1;
          t1 = t2;
          t2 = tmp;
        }
        if (t1 > tMin) tMin = t1;
        if (t2 < tMax) tMax = t2;
        if (tMin > tMax) {
          return;
        }
      }
    }
    if (tMin > bestU) {
      return;
    }

    if (bezier3DFlatnessSq(cur) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
      // Closest approach between linear (o + u*d, u in [minU, maxU]) and chord (p0 + s*(p3 - p0), s in [0, 1])
      const sx = cur.p3.x - cur.p0.x;
      const sy = cur.p3.y - cur.p0.y;
      const sz = cur.p3.z - cur.p0.z;
      const rx = ox - cur.p0.x;
      const ry = oy - cur.p0.y;
      const rz = oz - cur.p0.z;
      const a = lenSq;
      const e = sx * sx + sy * sy + sz * sz;
      const f = sx * rx + sy * ry + sz * rz;
      const c = dx * rx + dy * ry + dz * rz;
      const bDot = dx * sx + dy * sy + dz * sz;
      const denom = a * e - bDot * bDot;

      let u: number;
      let s: number;
      if (e <= EPSILON) {
        s = 0;
        u = Math.max(minU, Math.min(maxU, -c / a));
      } else if (Math.abs(denom) <= EPSILON) {
        // Parallel: check chord endpoints projected onto linear primitive
        const u0 = -c / a;
        const u1 = (bDot - c) / a;
        const uLo = Math.min(u0, u1);
        const uHi = Math.max(u0, u1);
        if (uHi < minU) {
          u = minU;
        } else if (uLo > maxU) {
          u = maxU;
        } else {
          u = Math.max(uLo, minU);
        }
        s = Math.max(0, Math.min(1, (bDot * u + f) / e));
      } else {
        u = Math.max(minU, Math.min(maxU, (bDot * f - c * e) / denom));
        s = (bDot * u + f) / e;
        if (s < 0) {
          s = 0;
          u = Math.max(minU, Math.min(maxU, -c / a));
        } else if (s > 1) {
          s = 1;
          u = Math.max(minU, Math.min(maxU, (bDot - c) / a));
        }
      }

      const px = ox + dx * u;
      const py = oy + dy * u;
      const pz = oz + dz * u;
      const qx = cur.p0.x + sx * s;
      const qy = cur.p0.y + sy * s;
      const qz = cur.p0.z + sz * s;
      const dSq = (px - qx) * (px - qx) + (py - qy) * (py - qy) + (pz - qz) * (pz - qz);
      if (dSq <= epsSq && u < bestU) {
        bestU = u;
        bestX = (px + qx) * 0.5;
        bestY = (py + qy) * 0.5;
        bestZ = (pz + qz) * 0.5;
      }
      return;
    }

    const [left, right] = splitBezier3DHalf(cur);
    visit(left, depth + 1);
    visit(right, depth + 1);
  };

  visit(b, 0);
  if (bestU === Infinity) {
    return null;
  }
  return out.set(bestX, bestY, bestZ);
}

/**
 * Computes the squared distance between 3D line segments `[p1, q1]` and `[p2, q2]`
 * (Ericson, Real-Time Collision Detection §5.1.9).
 */
export function segmentToSegmentDistanceSq3D(
  p1x: number,
  p1y: number,
  p1z: number,
  q1x: number,
  q1y: number,
  q1z: number,
  p2x: number,
  p2y: number,
  p2z: number,
  q2x: number,
  q2y: number,
  q2z: number,
): number {
  const d1x = q1x - p1x;
  const d1y = q1y - p1y;
  const d1z = q1z - p1z;
  const d2x = q2x - p2x;
  const d2y = q2y - p2y;
  const d2z = q2z - p2z;
  const rx = p1x - p2x;
  const ry = p1y - p2y;
  const rz = p1z - p2z;

  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const f = d2x * rx + d2y * ry + d2z * rz;

  let s: number;
  let t: number;

  if (a <= EPSILON && e <= EPSILON) {
    return rx * rx + ry * ry + rz * rz;
  }
  if (a <= EPSILON) {
    s = 0;
    t = Math.max(0, Math.min(1, f / e));
  } else {
    const c = d1x * rx + d1y * ry + d1z * rz;
    if (e <= EPSILON) {
      t = 0;
      s = Math.max(0, Math.min(1, -c / a));
    } else {
      const b = d1x * d2x + d1y * d2y + d1z * d2z;
      const denom = a * e - b * b;
      if (denom !== 0) {
        s = Math.max(0, Math.min(1, (b * f - c * e) / denom));
      } else {
        s = 0;
      }
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = Math.max(0, Math.min(1, -c / a));
      } else if (t > 1) {
        t = 1;
        s = Math.max(0, Math.min(1, (b - c) / a));
      }
    }
  }

  const cx = p1x + d1x * s - (p2x + d2x * t);
  const cy = p1y + d1y * s - (p2y + d2y * t);
  const cz = p1z + d1z * s - (p2z + d2z * t);
  return cx * cx + cy * cy + cz * cz;
}

export function satAxisTest(
  ax: number,
  ay: number,
  az: number,
  v0x: number,
  v0y: number,
  v0z: number,
  v1x: number,
  v1y: number,
  v1z: number,
  v2x: number,
  v2y: number,
  v2z: number,
  hx: number,
  hy: number,
  hz: number,
): boolean {
  const p0 = ax * v0x + ay * v0y + az * v0z;
  const p1 = ax * v1x + ay * v1y + az * v1z;
  const p2 = ax * v2x + ay * v2y + az * v2z;
  const r = hx * Math.abs(ax) + hy * Math.abs(ay) + hz * Math.abs(az);
  return Math.max(-Math.max(p0, p1, p2), Math.min(p0, p1, p2)) <= r;
}

export function rayCylinderInterval(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  r: number,
  hh: number,
): [number, number] | null {
  const a = dx * dx + dz * dz;
  const b = ox * dx + oz * dz;
  const c = ox * ox + oz * oz - r * r;

  let tCylMin = -Infinity;
  let tCylMax = Infinity;

  if (a === 0) {
    if (c > 0) return null;
  } else {
    const disc = b * b - a * c;
    if (disc < 0) return null;
    const sqrtDisc = Math.sqrt(disc);
    tCylMin = (-b - sqrtDisc) / a;
    tCylMax = (-b + sqrtDisc) / a;
  }

  let tYMin = -Infinity;
  let tYMax = Infinity;

  if (dy === 0) {
    if (oy < -hh || oy > hh) return null;
  } else {
    const invDy = 1 / dy;
    const t1 = (-hh - oy) * invDy;
    const t2 = (hh - oy) * invDy;
    if (t1 < t2) {
      tYMin = t1;
      tYMax = t2;
    } else {
      tYMin = t2;
      tYMax = t1;
    }
  }

  const tMin = tCylMin > tYMin ? tCylMin : tYMin;
  const tMax = tCylMax < tYMax ? tCylMax : tYMax;
  if (tMin > tMax) {
    return null;
  }
  return [tMin, tMax];
}

export function rayCuboidInterval(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  c: ReadonlyAABB3D,
): [number, number] | null {
  let tMin = -Infinity;
  let tMax = Infinity;

  if (dx === 0) {
    if (ox < c.min.x || ox > c.max.x) return null;
  } else {
    const invD = 1 / dx;
    let t1 = (c.min.x - ox) * invD;
    let t2 = (c.max.x - ox) * invD;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
    }
    if (t1 > tMin) tMin = t1;
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (dy === 0) {
    if (oy < c.min.y || oy > c.max.y) return null;
  } else {
    const invD = 1 / dy;
    let t1 = (c.min.y - oy) * invD;
    let t2 = (c.max.y - oy) * invD;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
    }
    if (t1 > tMin) tMin = t1;
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (dz === 0) {
    if (oz < c.min.z || oz > c.max.z) return null;
  } else {
    const invD = 1 / dz;
    let t1 = (c.min.z - oz) * invD;
    let t2 = (c.max.z - oz) * invD;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
    }
    if (t1 > tMin) tMin = t1;
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  return [tMin, tMax];
}

export function rayTriangleParam(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  tri: ReadonlyTriangle3D,
  backfaceCulling: boolean,
): number {
  const e1x = tri.b.x - tri.a.x;
  const e1y = tri.b.y - tri.a.y;
  const e1z = tri.b.z - tri.a.z;
  const e2x = tri.c.x - tri.a.x;
  const e2y = tri.c.y - tri.a.y;
  const e2z = tri.c.z - tri.a.z;

  const px = dy * e2z - dz * e2y;
  const py = dz * e2x - dx * e2z;
  const pz = dx * e2y - dy * e2x;

  const det = e1x * px + e1y * py + e1z * pz;
  if (backfaceCulling) {
    if (det <= EPSILON) return -1;
  } else {
    if (Math.abs(det) <= EPSILON) return -1;
  }

  const invDet = 1 / det;
  const tx = ox - tri.a.x;
  const ty = oy - tri.a.y;
  const tz = oz - tri.a.z;

  const u = (tx * px + ty * py + tz * pz) * invDet;
  if (u < -EPSILON || u > 1 + EPSILON) {
    return -1;
  }

  const qx = ty * e1z - tz * e1y;
  const qy = tz * e1x - tx * e1z;
  const qz = tx * e1y - ty * e1x;

  const v = (dx * qx + dy * qy + dz * qz) * invDet;
  if (v < -EPSILON || u + v > 1 + EPSILON) {
    return -1;
  }

  const t = (e2x * qx + e2y * qy + e2z * qz) * invDet;
  return t >= -EPSILON ? (t < 0 ? 0 : t) : -1;
}

export function lineTriangleParam(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  tri: ReadonlyTriangle3D,
  backfaceCulling: boolean,
): number | null {
  const e1x = tri.b.x - tri.a.x;
  const e1y = tri.b.y - tri.a.y;
  const e1z = tri.b.z - tri.a.z;
  const e2x = tri.c.x - tri.a.x;
  const e2y = tri.c.y - tri.a.y;
  const e2z = tri.c.z - tri.a.z;

  const px = dy * e2z - dz * e2y;
  const py = dz * e2x - dx * e2z;
  const pz = dx * e2y - dy * e2x;

  const det = e1x * px + e1y * py + e1z * pz;
  if (backfaceCulling) {
    if (det <= EPSILON) return null;
  } else {
    if (Math.abs(det) <= EPSILON) return null;
  }

  const invDet = 1 / det;
  const tx = ox - tri.a.x;
  const ty = oy - tri.a.y;
  const tz = oz - tri.a.z;

  const u = (tx * px + ty * py + tz * pz) * invDet;
  if (u < -EPSILON || u > 1 + EPSILON) {
    return null;
  }

  const qx = ty * e1z - tz * e1y;
  const qy = tz * e1x - tx * e1z;
  const qz = tx * e1y - ty * e1x;

  const v = (dx * qx + dy * qy + dz * qz) * invDet;
  if (v < -EPSILON || u + v > 1 + EPSILON) {
    return null;
  }

  return (e2x * qx + e2y * qy + e2z * qz) * invDet;
}

export function lineIntersectLinear3D(
  p1x: number,
  p1y: number,
  p1z: number,
  d1x: number,
  d1y: number,
  d1z: number,
  p2x: number,
  p2y: number,
  p2z: number,
  d2x: number,
  d2y: number,
  d2z: number,
  tMin2: number,
  tMax2: number,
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

  if (a <= EPSILON && e <= EPSILON) {
    return rx * rx + ry * ry + rz * rz <= EPSILON ? out.set(p1x, p1y, p1z) : null;
  }

  if (a <= EPSILON) {
    const t = Math.max(tMin2, Math.min(tMax2, f / e));
    const dx = p1x - (p2x + d2x * t);
    const dy = p1y - (p2y + d2y * t);
    const dz = p1z - (p2z + d2z * t);
    return dx * dx + dy * dy + dz * dz <= EPSILON ? out.set(p1x, p1y, p1z) : null;
  }

  if (e <= EPSILON) {
    const s = -c / a;
    const dx = p1x + d1x * s - p2x;
    const dy = p1y + d1y * s - p2y;
    const dz = p1z + d1z * s - p2z;
    return dx * dx + dy * dy + dz * dz <= EPSILON ? out.set(p2x, p2y, p2z) : null;
  }

  const denom = a * e - b * b;
  if (denom <= EPSILON * a * e) {
    // Parallel lines: check collinearity (distance from p2 to line 1)
    const s2 = -c / a;
    const dx = p1x + d1x * s2 - p2x;
    const dy = p1y + d1y * s2 - p2y;
    const dz = p1z + d1z * s2 - p2z;
    if (dx * dx + dy * dy + dz * dz > EPSILON) {
      return null;
    }
    if (tMin2 === -Infinity && tMax2 === Infinity) {
      return out.set(p1x, p1y, p1z);
    }
    if (tMax2 === Infinity) {
      return out.set(p2x + d2x * tMin2, p2y + d2y * tMin2, p2z + d2z * tMin2);
    }
    // Segment collinear with line: return endpoint with smaller parameter along line 1
    const sStart = ((p2x - p1x) * d1x + (p2y - p1y) * d1y + (p2z - p1z) * d1z) / a;
    const sEnd = ((p2x + d2x - p1x) * d1x + (p2y + d2y - p1y) * d1y + (p2z + d2z - p1z) * d1z) / a;
    return sStart <= sEnd ? out.set(p2x, p2y, p2z) : out.set(p2x + d2x, p2y + d2y, p2z + d2z);
  }

  const s = (b * f - c * e) / denom;
  const t = (a * f - b * c) / denom;
  if (t < tMin2 - EPSILON || t > tMax2 + EPSILON) {
    return null;
  }
  const tc = Math.max(tMin2, Math.min(tMax2, t));
  const c1x = p1x + d1x * s;
  const c1y = p1y + d1y * s;
  const c1z = p1z + d1z * s;
  const c2x = p2x + d2x * tc;
  const c2y = p2y + d2y * tc;
  const c2z = p2z + d2z * tc;
  const dx = c1x - c2x;
  const dy = c1y - c2y;
  const dz = c1z - c2z;
  if (dx * dx + dy * dy + dz * dz > EPSILON) {
    return null;
  }
  return out.set((c1x + c2x) * 0.5, (c1y + c2y) * 0.5, (c1z + c2z) * 0.5);
}

//////// 3D GJK & TriangleMesh linear-query helpers

type SupportFn3D = (dx: number, dy: number, dz: number, out: Vec3) => void;

export const GJK_EPS = 1e-9;
export const GJK_MAX_ITER = 64;

/**
 * Helper for frustum plane distance checks: handles both unnormalized planes and
 * infinite far planes (`normal = (0,0,0), constant = -Infinity`).
 */
export function planeCheckSphereMargin(p: ReadonlyPlane, c: ReadonlyVec3, margin: number): boolean {
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (nLen === 0) {
    return p.constant <= margin;
  }
  return Plane.signedDistanceToPoint(p, c) <= margin * nLen;
}

export function planeCheckBoxContain(p: ReadonlyPlane, c: ReadonlyAABB3D): boolean {
  const nx = p.normal.x;
  const ny = p.normal.y;
  const nz = p.normal.z;
  if (nx === 0 && ny === 0 && nz === 0) {
    return p.constant <= 0;
  }
  const px = nx >= 0 ? c.max.x : c.min.x;
  const py = ny >= 0 ? c.max.y : c.min.y;
  const pz = nz >= 0 ? c.max.z : c.min.z;
  return nx * px + ny * py + nz * pz + p.constant <= 0;
}

export function planeCheckBoxIntersect(p: ReadonlyPlane, c: ReadonlyAABB3D): boolean {
  const nx = p.normal.x;
  const ny = p.normal.y;
  const nz = p.normal.z;
  if (nx === 0 && ny === 0 && nz === 0) {
    return p.constant <= 0;
  }
  const px = nx >= 0 ? c.min.x : c.max.x;
  const py = ny >= 0 ? c.min.y : c.max.y;
  const pz = nz >= 0 ? c.min.z : c.max.z;
  return nx * px + ny * py + nz * pz + p.constant <= 0;
}

export function planeCheckCapsuleIntersect(p: ReadonlyPlane, cap: ReadonlyCapsule3D): boolean {
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (nLen === 0) {
    return p.constant <= cap.radius;
  }
  const rScaled = cap.radius * nLen;
  const dStart = Plane.signedDistanceToPoint(p, cap.start);
  const dEnd = Plane.signedDistanceToPoint(p, cap.end);
  return dStart <= rScaled || dEnd <= rScaled;
}

export function planeCheckOBBContain(p: ReadonlyPlane, obb: ReadonlyOBB3D): boolean {
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return p.constant <= 0;
  }
  const r = obb3DPlaneProjectedRadius(obb, p.normal);
  return Plane.signedDistanceToPoint(p, obb.center) + r <= 0;
}

export function planeCheckOBBIntersect(p: ReadonlyPlane, obb: ReadonlyOBB3D): boolean {
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return p.constant <= 0;
  }
  const r = obb3DPlaneProjectedRadius(obb, p.normal);
  return Plane.signedDistanceToPoint(p, obb.center) <= r;
}

/**
 * Returns one referenced vertex index per connected triangle component of `m`
 * using union-find over `m.indices` so multi-component enclosure tests are exact.
 */
export function getMeshComponentRepresentatives(m: ReadonlyTriangleMesh): number[] {
  const vCount = Math.floor(m.positions.length / 3);
  const triCount = Math.floor(m.indices.length / 3);
  if (vCount === 0 || triCount === 0) {
    return [];
  }
  const parent = new Int32Array(vCount);
  parent.fill(-1);

  const find = (x: number): number => {
    let r = x;
    while (parent[r] !== r) {
      r = parent[r];
    }
    let cur = x;
    while (cur !== r) {
      const next = parent[cur];
      parent[cur] = r;
      cur = next;
    }
    return r;
  };

  const union = (a: number, b: number): void => {
    const ra = find(a);
    const rb = find(b);
    if (ra !== rb) {
      parent[rb] = ra;
    }
  };

  const idx = m.indices;
  for (let i = 0; i < triCount; i++) {
    const base = i * 3;
    const i0 = idx[base];
    const i1 = idx[base + 1];
    const i2 = idx[base + 2];
    if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
      continue;
    }
    if (parent[i0] === -1) parent[i0] = i0;
    if (parent[i1] === -1) parent[i1] = i1;
    if (parent[i2] === -1) parent[i2] = i2;
    union(i0, i1);
    union(i0, i2);
  }

  const reps: number[] = [];
  for (let i = 0; i < vCount; i++) {
    if (parent[i] === i) {
      reps.push(i);
    }
  }
  return reps;
}

/**
 * Computes exact finite frustum corners covering `bounds` when `f` has an infinite far plane.
 * Returns `null` if `bounds` lies strictly behind the near plane.
 */
export function getFrustumCornersForBounds(
  f: ReadonlyFrustum,
  bounds: ReadonlyAABB3D,
): [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] | null {
  if (!Frustum.hasInfiniteFar(f)) {
    return Frustum.getCorners(f);
  }
  // Find maximum depth of bounds past the near plane (recall outward near normal => inside has distance < 0)
  const nn = f.near.normal;
  const nLen = Math.hypot(nn.x, nn.y, nn.z);
  if (nLen === 0) {
    return null;
  }
  const fx = nn.x >= 0 ? bounds.min.x : bounds.max.x;
  const fy = nn.y >= 0 ? bounds.min.y : bounds.max.y;
  const fz = nn.z >= 0 ? bounds.min.z : bounds.max.z;
  const farthestDepth = -(nn.x * fx + nn.y * fy + nn.z * fz + f.near.constant) / nLen;
  if (!(farthestDepth >= 0)) {
    return null;
  }
  return Frustum.getCorners(f, farthestDepth + 1);
}

/**
 * Exact squared distance from the origin to segment `(a, b)`, writing the unit direction
 * from the closest point toward the origin into `dir`.
 * Returns `true` if the origin lies on segment `(a, b)` within scale-relative tolerance.
 */
export function gjkUpdateSegment(
  a: Vec3,
  b: Vec3,
  dir: Vec3,
): { contains: boolean; keepB: boolean } {
  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const abz = b.z - a.z;
  const abLenSq = abx * abx + aby * aby + abz * abz;
  const dot = -(a.x * abx + a.y * aby + a.z * abz);

  if (dot > 0 && abLenSq > 0) {
    const t = Math.min(1, dot / abLenSq);
    const px = a.x + abx * t;
    const py = a.y + aby * t;
    const pz = a.z + abz * t;
    const distSq = px * px + py * py + pz * pz;
    const refSq = Math.max(
      a.x * a.x + a.y * a.y + a.z * a.z,
      b.x * b.x + b.y * b.y + b.z * b.z,
      abLenSq,
      1e-30,
    );
    if (distSq <= GJK_EPS * GJK_EPS * refSq) {
      return { contains: true, keepB: true };
    }
    const invLen = 1 / Math.sqrt(distSq);
    dir.set(-px * invLen, -py * invLen, -pz * invLen);
    return { contains: false, keepB: true };
  }

  const aLenSq = a.x * a.x + a.y * a.y + a.z * a.z;
  if (aLenSq <= GJK_EPS * GJK_EPS * Math.max(abLenSq, 1e-30)) {
    return { contains: true, keepB: false };
  }
  const invLen = 1 / Math.sqrt(aLenSq);
  dir.set(-a.x * invLen, -a.y * invLen, -a.z * invLen);
  return { contains: false, keepB: false };
}

export function gjkSimplexOriginDistSq(simplex: readonly Vec3[], count: number): number {
  const s0 = simplex[0];
  if (count === 1) {
    return s0.x * s0.x + s0.y * s0.y + s0.z * s0.z;
  }
  const s1 = simplex[1];
  if (count === 2) {
    const abx = s1.x - s0.x;
    const aby = s1.y - s0.y;
    const abz = s1.z - s0.z;
    const lenSq = abx * abx + aby * aby + abz * abz;
    let t = 0;
    if (lenSq > 0) {
      t = -(s0.x * abx + s0.y * aby + s0.z * abz) / lenSq;
      if (t < 0) t = 0;
      else if (t > 1) t = 1;
    }
    const px = s0.x + abx * t;
    const py = s0.y + aby * t;
    const pz = s0.z + abz * t;
    return px * px + py * py + pz * pz;
  }
  const s2 = simplex[2];
  const tmp = { x: 0, y: 0, z: 0 };
  return closestPointOnTriangle3DCoords(
    0,
    0,
    0,
    s0.x,
    s0.y,
    s0.z,
    s1.x,
    s1.y,
    s1.z,
    s2.x,
    s2.y,
    s2.z,
    tmp,
  );
}

export function gjkHandleTriangle(
  simplex: [Vec3, Vec3, Vec3, Vec3],
  dir: Vec3,
): { contains: boolean; count: number } {
  const a = simplex[0];
  const b = simplex[1];
  const c = simplex[2];
  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const abz = b.z - a.z;
  const acx = c.x - a.x;
  const acy = c.y - a.y;
  const acz = c.z - a.z;
  const aox = -a.x;
  const aoy = -a.y;
  const aoz = -a.z;

  const abLenSq = abx * abx + aby * aby + abz * abz;
  const acLenSq = acx * acx + acy * acy + acz * acz;
  const abcx = aby * acz - abz * acy;
  const abcy = abz * acx - abx * acz;
  const abcz = abx * acy - aby * acx;
  const abcLenSq = abcx * abcx + abcy * abcy + abcz * abcz;

  // Guard degenerate / collinear triangle: never blindly return true; reduce to closest edge.
  if (abcLenSq <= 1e-24 * abLenSq * acLenSq || abcLenSq === 0) {
    const tmp = { x: 0, y: 0, z: 0 };
    const dSq = closestPointOnTriangle3DCoords(
      0,
      0,
      0,
      a.x,
      a.y,
      a.z,
      b.x,
      b.y,
      b.z,
      c.x,
      c.y,
      c.z,
      tmp,
    );
    const refSq = Math.max(
      a.x * a.x + a.y * a.y + a.z * a.z,
      b.x * b.x + b.y * b.y + b.z * b.z,
      c.x * c.x + c.y * c.y + c.z * c.z,
      1e-30,
    );
    if (dSq <= GJK_EPS * GJK_EPS * refSq) {
      return { contains: true, count: 3 };
    }
    // Keep the edge containing the closest point (either AB or AC)
    const dAB = gjkSimplexOriginDistSq([a, b], 2);
    const dAC = gjkSimplexOriginDistSq([a, c], 2);
    if (dAC < dAB) {
      simplex[1].copy(c);
    }
    const seg = gjkUpdateSegment(simplex[0], simplex[1], dir);
    return { contains: seg.contains, count: seg.keepB ? 2 : 1 };
  }

  // Check region outside edge AC: (abc × ac) · ao > 0
  const acPerpX = abcy * acz - abcz * acy;
  const acPerpY = abcz * acx - abcx * acz;
  const acPerpZ = abcx * acy - abcy * acx;
  if (acPerpX * aox + acPerpY * aoy + acPerpZ * aoz > 0) {
    if (acx * aox + acy * aoy + acz * aoz > 0) {
      simplex[1].copy(c);
      const seg = gjkUpdateSegment(simplex[0], simplex[1], dir);
      return { contains: seg.contains, count: seg.keepB ? 2 : 1 };
    }
    if (abx * aox + aby * aoy + abz * aoz > 0) {
      const seg = gjkUpdateSegment(simplex[0], simplex[1], dir);
      return { contains: seg.contains, count: seg.keepB ? 2 : 1 };
    }
    const aLen = Math.hypot(aox, aoy, aoz);
    if (aLen <= GJK_EPS * Math.sqrt(Math.max(abLenSq, acLenSq, 1e-30))) {
      return { contains: true, count: 1 };
    }
    const inv = 1 / aLen;
    dir.set(aox * inv, aoy * inv, aoz * inv);
    return { contains: false, count: 1 };
  }

  // Check region outside edge AB: (ab × abc) · ao > 0
  const abPerpX = aby * abcz - abz * abcy;
  const abPerpY = abz * abcx - abx * abcz;
  const abPerpZ = abx * abcy - aby * abcx;
  if (abPerpX * aox + abPerpY * aoy + abPerpZ * aoz > 0) {
    if (abx * aox + aby * aoy + abz * aoz > 0) {
      const seg = gjkUpdateSegment(simplex[0], simplex[1], dir);
      return { contains: seg.contains, count: seg.keepB ? 2 : 1 };
    }
    const aLen = Math.hypot(aox, aoy, aoz);
    if (aLen <= GJK_EPS * Math.sqrt(Math.max(abLenSq, acLenSq, 1e-30))) {
      return { contains: true, count: 1 };
    }
    const inv = 1 / aLen;
    dir.set(aox * inv, aoy * inv, aoz * inv);
    return { contains: false, count: 1 };
  }

  // Inside triangle prism: signed Euclidean distance from plane (abc) to origin
  const abcLen = Math.sqrt(abcLenSq);
  const invAbc = 1 / abcLen;
  const nx = abcx * invAbc;
  const ny = abcy * invAbc;
  const nz = abcz * invAbc;
  const signedDist = nx * aox + ny * aoy + nz * aoz;
  const scale = Math.sqrt(Math.max(abLenSq, acLenSq, a.x * a.x + a.y * a.y + a.z * a.z, 1e-30));
  if (Math.abs(signedDist) <= GJK_EPS * scale) {
    return { contains: true, count: 3 };
  }
  if (signedDist > 0) {
    dir.set(nx, ny, nz);
  } else {
    const bx = b.x;
    const by = b.y;
    const bz = b.z;
    b.copy(c);
    c.set(bx, by, bz);
    dir.set(-nx, -ny, -nz);
  }
  return { contains: false, count: 3 };
}

export function gjkIntersects3D(
  supportA: SupportFn3D,
  supportB: SupportFn3D,
  initDx = 1,
  initDy = 0,
  initDz = 0,
): boolean {
  // Local scratch objects: reentrant, Worker-safe, and zero per-iteration heap allocations
  const dir = new Vec3();
  const supA = new Vec3();
  const supB = new Vec3();
  const simplex: [Vec3, Vec3, Vec3, Vec3] = [new Vec3(), new Vec3(), new Vec3(), new Vec3()];

  const initLen = Math.hypot(initDx, initDy, initDz);
  if (initLen > 0 && Number.isFinite(initLen)) {
    const inv = 1 / initLen;
    dir.set(initDx * inv, initDy * inv, initDz * inv);
  } else {
    dir.set(1, 0, 0);
  }

  supportA(dir.x, dir.y, dir.z, supA);
  supportB(-dir.x, -dir.y, -dir.z, supB);
  const f0x = supA.x - supB.x;
  const f0y = supA.y - supB.y;
  const f0z = supA.z - supB.z;
  if (!Number.isFinite(f0x) || !Number.isFinite(f0y) || !Number.isFinite(f0z)) {
    return false;
  }
  const f0Len = Math.hypot(f0x, f0y, f0z);
  const supScale = Math.max(
    Math.hypot(supA.x, supA.y, supA.z),
    Math.hypot(supB.x, supB.y, supB.z),
    f0Len,
    1e-15,
  );
  if (f0Len <= GJK_EPS * supScale) {
    return true;
  }

  simplex[0].set(f0x, f0y, f0z);
  let count = 1;
  dir.set(-f0x / f0Len, -f0y / f0Len, -f0z / f0Len);

  for (let iter = 0; iter < GJK_MAX_ITER; iter++) {
    supportA(dir.x, dir.y, dir.z, supA);
    supportB(-dir.x, -dir.y, -dir.z, supB);
    const ax = supA.x - supB.x;
    const ay = supA.y - supB.y;
    const az = supA.z - supB.z;
    if (!Number.isFinite(ax) || !Number.isFinite(ay) || !Number.isFinite(az)) {
      return false;
    }

    let maxNorm = Math.max(
      Math.hypot(ax, ay, az),
      Math.hypot(supA.x, supA.y, supA.z),
      Math.hypot(supB.x, supB.y, supB.z),
      1e-15,
    );
    let maxExistingProj = -Infinity;
    for (let i = 0; i < count; i++) {
      const s = simplex[i];
      const sn = Math.hypot(s.x, s.y, s.z);
      if (sn > maxNorm) maxNorm = sn;
      const p = s.x * dir.x + s.y * dir.y + s.z * dir.z;
      if (p > maxExistingProj) maxExistingProj = p;
    }

    const proj = ax * dir.x + ay * dir.y + az * dir.z;
    const tol = GJK_EPS * maxNorm;
    if (proj < -tol) {
      return false;
    }

    // Converged: new support point made no progress past existing simplex along unit `dir`.
    // Exact check: origin intersects iff distance from origin to current simplex <= tol.
    if (proj - maxExistingProj <= 1e-12 * maxNorm) {
      return gjkSimplexOriginDistSq(simplex, count) <= tol * tol;
    }

    // Prepend new support point into fixed 4-slot simplex (shift right)
    if (count === 3) {
      simplex[3].copy(simplex[2]);
      simplex[2].copy(simplex[1]);
      simplex[1].copy(simplex[0]);
      simplex[0].set(ax, ay, az);
      count = 4;
    } else if (count === 2) {
      simplex[2].copy(simplex[1]);
      simplex[1].copy(simplex[0]);
      simplex[0].set(ax, ay, az);
      count = 3;
    } else {
      simplex[1].copy(simplex[0]);
      simplex[0].set(ax, ay, az);
      count = 2;
    }

    if (count === 2) {
      const seg = gjkUpdateSegment(simplex[0], simplex[1], dir);
      if (seg.contains) {
        return true;
      }
      count = seg.keepB ? 2 : 1;
    } else if (count === 3) {
      const tri = gjkHandleTriangle(simplex, dir);
      if (tri.contains) {
        return true;
      }
      count = tri.count;
    } else {
      // Tetrahedron [a, b, c, d]: verify positive orientation so face normals point strictly outward
      const a = simplex[0];
      const b = simplex[1];
      const c = simplex[2];
      const d = simplex[3];

      const bcx = c.x - b.x;
      const bcy = c.y - b.y;
      const bcz = c.z - b.z;
      const bdx = d.x - b.x;
      const bdy = d.y - b.y;
      const bdz = d.z - b.z;
      const bcdx = bcy * bdz - bcz * bdy;
      const bcdy = bcz * bdx - bcx * bdz;
      const bcdz = bcx * bdy - bcy * bdx;
      const vol = (a.x - b.x) * bcdx + (a.y - b.y) * bcdy + (a.z - b.z) * bcdz;

      if (Math.abs(vol) <= 1e-18 * maxNorm * maxNorm * maxNorm) {
        // Coplanar / degenerate tetrahedron: find closest of the 3 new faces to origin
        const tmp = { x: 0, y: 0, z: 0 };
        const d0 = closestPointOnTriangle3DCoords(
          0,
          0,
          0,
          a.x,
          a.y,
          a.z,
          b.x,
          b.y,
          b.z,
          c.x,
          c.y,
          c.z,
          tmp,
        );
        const d1 = closestPointOnTriangle3DCoords(
          0,
          0,
          0,
          a.x,
          a.y,
          a.z,
          c.x,
          c.y,
          c.z,
          d.x,
          d.y,
          d.z,
          tmp,
        );
        const d2 = closestPointOnTriangle3DCoords(
          0,
          0,
          0,
          a.x,
          a.y,
          a.z,
          d.x,
          d.y,
          d.z,
          b.x,
          b.y,
          b.z,
          tmp,
        );
        const minD = Math.min(d0, d1, d2);
        if (minD <= tol * tol) {
          return true;
        }
        if (d1 <= d0 && d1 <= d2) {
          simplex[1].copy(c);
          simplex[2].copy(d);
        } else if (d2 <= d0 && d2 <= d1) {
          const bx = b.x;
          const by = b.y;
          const bz = b.z;
          simplex[1].copy(d);
          simplex[2].set(bx, by, bz);
        }
        const tri = gjkHandleTriangle(simplex, dir);
        if (tri.contains) {
          return true;
        }
        count = tri.count;
        continue;
      }

      if (vol < 0) {
        // Swap c and d so all three face normals (abc, acd, adb) point strictly outward
        const cx = c.x;
        const cy = c.y;
        const cz = c.z;
        c.copy(d);
        d.set(cx, cy, cz);
      }

      const abx = b.x - a.x;
      const aby = b.y - a.y;
      const abz = b.z - a.z;
      const acx = c.x - a.x;
      const acy = c.y - a.y;
      const acz = c.z - a.z;
      const adx = d.x - a.x;
      const ady = d.y - a.y;
      const adz = d.z - a.z;
      const aox = -a.x;
      const aoy = -a.y;
      const aoz = -a.z;

      const abcx = aby * acz - abz * acy;
      const abcy = abz * acx - abx * acz;
      const abcz = abx * acy - aby * acx;
      if (abcx * aox + abcy * aoy + abcz * aoz > 0) {
        const tri = gjkHandleTriangle(simplex, dir);
        if (tri.contains) {
          return true;
        }
        count = tri.count;
        continue;
      }

      const acdx = acy * adz - acz * ady;
      const acdy = acz * adx - acx * adz;
      const acdz = acx * ady - acy * adx;
      if (acdx * aox + acdy * aoy + acdz * aoz > 0) {
        simplex[1].copy(c);
        simplex[2].copy(d);
        const tri = gjkHandleTriangle(simplex, dir);
        if (tri.contains) {
          return true;
        }
        count = tri.count;
        continue;
      }

      const adbx = ady * abz - adz * aby;
      const adby = adz * abx - adx * abz;
      const adbz = adx * aby - ady * abx;
      if (adbx * aox + adby * aoy + adbz * aoz > 0) {
        const bx = b.x;
        const by = b.y;
        const bz = b.z;
        simplex[1].copy(d);
        simplex[2].set(bx, by, bz);
        const tri = gjkHandleTriangle(simplex, dir);
        if (tri.contains) {
          return true;
        }
        count = tri.count;
        continue;
      }

      return true;
    }
  }

  return false;
}

export function makeConvexMeshSupport(m: ReadonlyConvexMesh): SupportFn3D {
  const pos = m.positions;
  const n = Math.floor(pos.length / 3);
  return (dx: number, dy: number, dz: number, out: Vec3) => {
    if (n === 0) {
      out.set(0, 0, 0);
      return;
    }
    let bestOffset = 0;
    let bestDot = pos[0] * dx + pos[1] * dy + pos[2] * dz;
    for (let i = 1; i < n; i++) {
      const o = i * 3;
      const d = pos[o] * dx + pos[o + 1] * dy + pos[o + 2] * dz;
      if (d > bestDot) {
        bestDot = d;
        bestOffset = o;
      }
    }
    out.set(pos[bestOffset], pos[bestOffset + 1], pos[bestOffset + 2]);
  };
}

export function makeBoxSupport(box: ReadonlyAABB3D): SupportFn3D {
  return (dx: number, dy: number, dz: number, out: Vec3) => {
    out.set(
      dx >= 0 ? box.max.x : box.min.x,
      dy >= 0 ? box.max.y : box.min.y,
      dz >= 0 ? box.max.z : box.min.z,
    );
  };
}

export function makeOBBSupport(obb: ReadonlyOBB3D): SupportFn3D {
  const qx = obb.rotation.x;
  const qy = obb.rotation.y;
  const qz = obb.rotation.z;
  const qw = obb.rotation.w;
  const x2 = qx + qx;
  const y2 = qy + qy;
  const z2 = qz + qz;
  const xx = qx * x2;
  const xy = qx * y2;
  const xz = qx * z2;
  const yy = qy * y2;
  const yz = qy * z2;
  const zz = qz * z2;
  const wx = qw * x2;
  const wy = qw * y2;
  const wz = qw * z2;
  const u0x = 1 - (yy + zz);
  const u0y = xy + wz;
  const u0z = xz - wy;
  const u1x = xy - wz;
  const u1y = 1 - (xx + zz);
  const u1z = yz + wx;
  const u2x = xz + wy;
  const u2y = yz - wx;
  const u2z = 1 - (xx + yy);
  const hx = obb.halfExtents.x;
  const hy = obb.halfExtents.y;
  const hz = obb.halfExtents.z;
  const cx = obb.center.x;
  const cy = obb.center.y;
  const cz = obb.center.z;

  return (dx: number, dy: number, dz: number, out: Vec3) => {
    const s0 = dx * u0x + dy * u0y + dz * u0z >= 0 ? hx : -hx;
    const s1 = dx * u1x + dy * u1y + dz * u1z >= 0 ? hy : -hy;
    const s2 = dx * u2x + dy * u2y + dz * u2z >= 0 ? hz : -hz;
    out.set(
      cx + u0x * s0 + u1x * s1 + u2x * s2,
      cy + u0y * s0 + u1y * s1 + u2y * s2,
      cz + u0z * s0 + u1z * s1 + u2z * s2,
    );
  };
}

export function makeCapsuleSupport(cap: ReadonlyCapsule3D): SupportFn3D {
  return (dx: number, dy: number, dz: number, out: Vec3) => {
    const dStart = cap.start.x * dx + cap.start.y * dy + cap.start.z * dz;
    const dEnd = cap.end.x * dx + cap.end.y * dy + cap.end.z * dz;
    const bx = dEnd > dStart ? cap.end.x : cap.start.x;
    const by = dEnd > dStart ? cap.end.y : cap.start.y;
    const bz = dEnd > dStart ? cap.end.z : cap.start.z;
    const len = Math.hypot(dx, dy, dz);
    if (len > EPSILON) {
      const inv = cap.radius / len;
      out.set(bx + dx * inv, by + dy * inv, bz + dz * inv);
    } else {
      out.set(bx, by, bz);
    }
  };
}

export function makeCylinderSupport(cyl: ReadonlyCylinder): SupportFn3D {
  const halfH = cyl.height * 0.5;
  return (dx: number, dy: number, dz: number, out: Vec3) => {
    const y = cyl.center.y + (dy >= 0 ? halfH : -halfH);
    const rLen = Math.hypot(dx, dz);
    if (rLen > EPSILON) {
      const inv = cyl.radius / rLen;
      out.set(cyl.center.x + dx * inv, y, cyl.center.z + dz * inv);
    } else {
      out.set(cyl.center.x, y, cyl.center.z);
    }
  };
}

export function makeConeSupport(cone: ReadonlyCone): SupportFn3D {
  const dLen = Math.hypot(cone.direction.x, cone.direction.y, cone.direction.z);
  const ax = dLen > EPSILON ? cone.direction.x / dLen : 0;
  const ay = dLen > EPSILON ? cone.direction.y / dLen : -1;
  const az = dLen > EPSILON ? cone.direction.z / dLen : 0;
  const baseX = cone.apex.x + ax * cone.height;
  const baseY = cone.apex.y + ay * cone.height;
  const baseZ = cone.apex.z + az * cone.height;

  return (dx: number, dy: number, dz: number, out: Vec3) => {
    const apexDot = cone.apex.x * dx + cone.apex.y * dy + cone.apex.z * dz;
    // Project dir onto base disk plane perpendicular to axis
    const dDotA = dx * ax + dy * ay + dz * az;
    const rx = dx - ax * dDotA;
    const ry = dy - ay * dDotA;
    const rz = dz - az * dDotA;
    const rLen = Math.hypot(rx, ry, rz);
    let bx = baseX;
    let by = baseY;
    let bz = baseZ;
    if (rLen > EPSILON) {
      const inv = cone.radius / rLen;
      bx += rx * inv;
      by += ry * inv;
      bz += rz * inv;
    }
    const baseDot = bx * dx + by * dy + bz * dz;
    if (apexDot >= baseDot) {
      out.set(cone.apex.x, cone.apex.y, cone.apex.z);
    } else {
      out.set(bx, by, bz);
    }
  };
}

export function makeTriangleSupport(tri: ReadonlyTriangle3D): SupportFn3D {
  return (dx: number, dy: number, dz: number, out: Vec3) => {
    const da = tri.a.x * dx + tri.a.y * dy + tri.a.z * dz;
    const db = tri.b.x * dx + tri.b.y * dy + tri.b.z * dz;
    const dc = tri.c.x * dx + tri.c.y * dy + tri.c.z * dz;
    if (da >= db && da >= dc) {
      out.set(tri.a.x, tri.a.y, tri.a.z);
    } else if (db >= dc) {
      out.set(tri.b.x, tri.b.y, tri.b.z);
    } else {
      out.set(tri.c.x, tri.c.y, tri.c.z);
    }
  };
}

export function makePointCloudSupport(pts: readonly ReadonlyVec3[]): SupportFn3D {
  return (dx: number, dy: number, dz: number, out: Vec3) => {
    let bestIdx = 0;
    let bestDot = pts[0].x * dx + pts[0].y * dy + pts[0].z * dz;
    for (let i = 1; i < pts.length; i++) {
      const p = pts[i];
      const d = p.x * dx + p.y * dy + p.z * dz;
      if (d > bestDot) {
        bestDot = d;
        bestIdx = i;
      }
    }
    const v = pts[bestIdx];
    out.set(v.x, v.y, v.z);
  };
}

/**
 * Clips parametric line `P(t) = O + t * D` for `t in [tMin, tMax]` against all outward face
 * half-spaces of convex mesh `m`. Writes the entry hit point into `out`, or returns `null`.
 */
export function linearIntersectConvexMesh3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  m: ReadonlyConvexMesh,
  tMin: number,
  tMax: number,
  out: Vec3,
): Vec3 | null {
  const vCount = Math.floor(m.positions.length / 3);
  const triCount = Math.floor(m.indices.length / 3);
  if (vCount === 0 || triCount === 0) {
    return null;
  }

  if (dx === 0 && dy === 0 && dz === 0) {
    return ConvexMesh.containsPoint(m, { x: ox, y: oy, z: oz }, GJK_EPS)
      ? out.set(ox, oy, oz)
      : null;
  }

  const pos = m.positions;
  const idx = m.indices;
  let tEnter = -Infinity;
  let tExit = Infinity;
  let validFaces = 0;

  for (let i = 0; i < triCount; i++) {
    const base = i * 3;
    const i0 = idx[base];
    const i1 = idx[base + 1];
    const i2 = idx[base + 2];
    if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
      continue;
    }
    const o0 = i0 * 3;
    const o1 = i1 * 3;
    const o2 = i2 * 3;
    const ax = pos[o0];
    const ay = pos[o0 + 1];
    const az = pos[o0 + 2];
    const abx = pos[o1] - ax;
    const aby = pos[o1 + 1] - ay;
    const abz = pos[o1 + 2] - az;
    const acx = pos[o2] - ax;
    const acy = pos[o2 + 1] - ay;
    const acz = pos[o2 + 2] - az;
    const nx = aby * acz - abz * acy;
    const ny = abz * acx - abx * acz;
    const nz = abx * acy - aby * acx;
    const len = Math.hypot(nx, ny, nz);
    if (len <= EPSILON) {
      continue;
    }
    validFaces++;
    const inv = 1 / len;
    const ux = nx * inv;
    const uy = ny * inv;
    const uz = nz * inv;

    // Signed distance of origin O to plane: num = n · (O - a)
    // Plane inequality: n · (O + t*D - a) <= 0  =>  t * (n · D) <= -(n · (O - a))
    const num = ux * (ox - ax) + uy * (oy - ay) + uz * (oz - az);
    const denom = ux * dx + uy * dy + uz * dz;

    if (Math.abs(denom) <= EPSILON) {
      if (num > GJK_EPS) {
        return null;
      }
    } else {
      const t = -num / denom;
      if (denom < 0) {
        // Entering half-space
        if (t > tEnter) {
          tEnter = t;
        }
      } else {
        // Exiting half-space
        if (t < tExit) {
          tExit = t;
        }
      }
      if (tEnter > tExit + GJK_EPS) {
        return null;
      }
    }
  }

  if (validFaces === 0 || tExit < tMin || tEnter > tMax) {
    return null;
  }
  const hitT = Math.max(tMin, Math.min(tMax, Math.min(tEnter, tExit)));
  if (!Number.isFinite(hitT)) {
    return null;
  }
  return out.set(ox + dx * hitT, oy + dy * hitT, oz + dz * hitT);
}

/**
 * Intersects parametric line `P(t) = O + t * D` for `t in [tMin, tMax]` against all triangles
 * of `m` using double-sided Möller–Trumbore. Writes the closest hit point into `out`, or returns `null`.
 */
export function linearIntersectMesh3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  m: ReadonlyTriangleMesh,
  tMin: number,
  tMax: number,
  out: Vec3,
): Vec3 | null {
  const vCount = Math.floor(m.positions.length / 3);
  const triCount = Math.floor(m.indices.length / 3);
  if (vCount === 0 || triCount === 0) {
    return null;
  }

  const pos = m.positions;
  const idx = m.indices;
  let bestT = Infinity;
  let hit = false;

  for (let i = 0; i < triCount; i++) {
    const base = i * 3;
    const i0 = idx[base];
    const i1 = idx[base + 1];
    const i2 = idx[base + 2];
    if (i0 >= vCount || i1 >= vCount || i2 >= vCount) {
      continue;
    }
    const o0 = i0 * 3;
    const o1 = i1 * 3;
    const o2 = i2 * 3;
    const ax = pos[o0];
    const ay = pos[o0 + 1];
    const az = pos[o0 + 2];

    const e1x = pos[o1] - ax;
    const e1y = pos[o1 + 1] - ay;
    const e1z = pos[o1 + 2] - az;
    const e2x = pos[o2] - ax;
    const e2y = pos[o2 + 1] - ay;
    const e2z = pos[o2 + 2] - az;

    const px = dy * e2z - dz * e2y;
    const py = dz * e2x - dx * e2z;
    const pz = dx * e2y - dy * e2x;
    const det = e1x * px + e1y * py + e1z * pz;
    if (Math.abs(det) <= EPSILON) {
      continue;
    }

    const invDet = 1 / det;
    const tx = ox - ax;
    const ty = oy - ay;
    const tz = oz - az;
    const u = (tx * px + ty * py + tz * pz) * invDet;
    if (u < -GJK_EPS || u > 1 + GJK_EPS) {
      continue;
    }

    const qx = ty * e1z - tz * e1y;
    const qy = tz * e1x - tx * e1z;
    const qz = tx * e1y - ty * e1x;
    const v = (dx * qx + dy * qy + dz * qz) * invDet;
    if (v < -GJK_EPS || u + v > 1 + GJK_EPS) {
      continue;
    }

    const t = (e2x * qx + e2y * qy + e2z * qz) * invDet;
    if (t >= tMin - GJK_EPS && t <= tMax + GJK_EPS && t < bestT) {
      bestT = t;
      hit = true;
    }
  }

  if (!hit) {
    return null;
  }
  const clampedT = Math.max(tMin, Math.min(tMax, bestT));
  return out.set(ox + dx * clampedT, oy + dy * clampedT, oz + dz * clampedT);
}
