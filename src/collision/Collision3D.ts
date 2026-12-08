import { closestPointOnTriangle3DCoords } from "../_internal.js";
import type { ReadonlyBezier3D } from "../geometry/3d/Bezier3D.js";
import { Bezier3D } from "../geometry/3d/Bezier3D.js";
import type { ReadonlyBox3D } from "../geometry/3d/Box3D.js";
import type { ReadonlyCapsule3D } from "../geometry/3d/Capsule3D.js";
import { Capsule3D } from "../geometry/3d/Capsule3D.js";
import type { ReadonlyCone } from "../geometry/3d/Cone.js";
import { Cone } from "../geometry/3d/Cone.js";
import type { ReadonlyConvexMesh } from "../geometry/3d/ConvexMesh.js";
import { ConvexMesh } from "../geometry/3d/ConvexMesh.js";
import type { ReadonlyCylinder } from "../geometry/3d/Cylinder.js";
import { Cylinder } from "../geometry/3d/Cylinder.js";
import type { ReadonlyFrustum } from "../geometry/3d/Frustum.js";
import { Frustum } from "../geometry/3d/Frustum.js";
import type { ReadonlyLine3D } from "../geometry/3d/Line3D.js";
import { Line3D } from "../geometry/3d/Line3D.js";
import type { ReadonlyMesh } from "../geometry/3d/Mesh.js";
import { Mesh } from "../geometry/3d/Mesh.js";
import type { ReadonlyOBB3D } from "../geometry/3d/OBB3D.js";
import { OBB3D } from "../geometry/3d/OBB3D.js";
import type { ReadonlyOrientedCapsule3D } from "../geometry/3d/OrientedCapsule3D.js";
import { OrientedCapsule3D } from "../geometry/3d/OrientedCapsule3D.js";
import type { ReadonlyPlane } from "../geometry/3d/Plane.js";
import { Plane } from "../geometry/3d/Plane.js";
import type { ReadonlyRay3D } from "../geometry/3d/Ray3D.js";
import type { ReadonlySegment3D } from "../geometry/3d/Segment3D.js";
import { Segment3D } from "../geometry/3d/Segment3D.js";
import type { ReadonlySphere } from "../geometry/3d/Sphere.js";
import type { ReadonlyTriangle3D } from "../geometry/3d/Triangle3D.js";
import { Triangle3D } from "../geometry/3d/Triangle3D.js";
import type { ReadonlyVec3 } from "../vector/Vec3.js";
import { Vec3 } from "../vector/Vec3.js";

const EPSILON = 1e-12;
const BEZIER_FLATNESS_SQ = 1e-10;
const BEZIER_MAX_DEPTH = 14;
const GOLDEN_RATIO_CONJ = 0.3819660112501051; // (3 - sqrt(5)) / 2

/** Write-only discard sink for boolean `*Intersects*` wrappers (never read, never returned). */
const discardVec3 = new Vec3();

/** Tests all 8 corners of `obb` against `containsPoint(shape, corner)` without allocating a corner array. */
function obbAllCornersContain<T>(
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

function orientedCapsule3DToCapsule(cap: ReadonlyOrientedCapsule3D): ReadonlyCapsule3D {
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

function obb3DLocalBox(obb: ReadonlyOBB3D): ReadonlyBox3D {
  return {
    min: { x: -obb.halfExtents.x, y: -obb.halfExtents.y, z: -obb.halfExtents.z },
    max: { x: obb.halfExtents.x, y: obb.halfExtents.y, z: obb.halfExtents.z },
  };
}

function obb3DWorldToLocalDir(obb: ReadonlyOBB3D, d: ReadonlyVec3, out = new Vec3()): Vec3 {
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

function obb3DPlaneProjectedRadius(obb: ReadonlyOBB3D, n: ReadonlyVec3): number {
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

function pointToBoxDistanceSq3D(px: number, py: number, pz: number, c: ReadonlyBox3D): number {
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
function segmentToBoxDistanceSq3D(seg: ReadonlySegment3D, c: ReadonlyBox3D): number {
  if (Collision3D.segmentIntersectsBox(seg, c)) {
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

function solveCubicInUnitInterval3D(a: number, b: number, c: number, d: number): number[] {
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

function splitBezier3DHalf(b: ReadonlyBezier3D): [ReadonlyBezier3D, ReadonlyBezier3D] {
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

function bezier3DFlatnessSq(b: ReadonlyBezier3D): number {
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

function bezier3DControlBox(b: ReadonlyBezier3D): ReadonlyBox3D {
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

function convexContainsBezier3D(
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

function bezierIntersectsBox3DRec(b: ReadonlyBezier3D, c: ReadonlyBox3D, depth: number): boolean {
  const cb = bezier3DControlBox(b);
  if (!Collision3D.boxIntersectsBox(cb, c)) {
    return false;
  }
  if (Collision3D.boxContainsPoint(c, b.p0) || Collision3D.boxContainsPoint(c, b.p3)) {
    return true;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return Collision3D.segmentIntersectsBox({ start: b.p0, end: b.p3 }, c);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsBox3DRec(left, c, depth + 1) || bezierIntersectsBox3DRec(right, c, depth + 1)
  );
}

function bezierIntersectsSphere3DRec(
  b: ReadonlyBezier3D,
  s: ReadonlySphere,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  if (!Collision3D.sphereIntersectsBox(s, cb)) {
    return false;
  }
  if (Collision3D.sphereContainsPoint(s, b.p0) || Collision3D.sphereContainsPoint(s, b.p3)) {
    return true;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return Collision3D.segmentIntersectsSphere({ start: b.p0, end: b.p3 }, s);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsSphere3DRec(left, s, depth + 1) ||
    bezierIntersectsSphere3DRec(right, s, depth + 1)
  );
}

function bezierIntersectsCapsule3DRec(
  b: ReadonlyBezier3D,
  cap: ReadonlyCapsule3D,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  const capBox: ReadonlyBox3D = {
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
  if (!Collision3D.boxIntersectsBox(cb, capBox)) {
    return false;
  }
  if (Collision3D.capsuleContainsPoint(cap, b.p0) || Collision3D.capsuleContainsPoint(cap, b.p3)) {
    return true;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return Collision3D.capsuleIntersectsSegment(cap, { start: b.p0, end: b.p3 });
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsCapsule3DRec(left, cap, depth + 1) ||
    bezierIntersectsCapsule3DRec(right, cap, depth + 1)
  );
}

function bezierIntersectsCylinder3DRec(
  b: ReadonlyBezier3D,
  cyl: ReadonlyCylinder,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  if (!Collision3D.cylinderIntersectsBox(cyl, cb)) {
    return false;
  }
  if (
    Collision3D.cylinderContainsPoint(cyl, b.p0) ||
    Collision3D.cylinderContainsPoint(cyl, b.p3)
  ) {
    return true;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return Collision3D.segmentIntersectsCylinder({ start: b.p0, end: b.p3 }, cyl);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsCylinder3DRec(left, cyl, depth + 1) ||
    bezierIntersectsCylinder3DRec(right, cyl, depth + 1)
  );
}

function bezierIntersectsCone3DRec(
  b: ReadonlyBezier3D,
  cone: ReadonlyCone,
  depth: number,
): boolean {
  if (Collision3D.coneContainsPoint(cone, b.p0) || Collision3D.coneContainsPoint(cone, b.p3)) {
    return true;
  }
  const cb = bezier3DControlBox(b);
  const bx = (cb.min.x + cb.max.x) * 0.5;
  const by = (cb.min.y + cb.max.y) * 0.5;
  const bz = (cb.min.z + cb.max.z) * 0.5;
  const br = Math.hypot(cb.max.x - bx, cb.max.y - by, cb.max.z - bz);
  if (!Collision3D.coneIntersectsSphere(cone, { center: { x: bx, y: by, z: bz }, radius: br })) {
    return false;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    const dx = b.p3.x - b.p0.x;
    const dy = b.p3.y - b.p0.y;
    const dz = b.p3.z - b.p0.z;
    const lenSq = dx * dx + dy * dy + dz * dz;
    if (lenSq <= EPSILON) {
      return Collision3D.coneContainsPoint(cone, b.p0);
    }
    const hit = Collision3D.rayIntersectCone(
      { origin: b.p0, direction: { x: dx, y: dy, z: dz } },
      cone,
    );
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

function bezierIntersectsTriangle3DRec(
  b: ReadonlyBezier3D,
  t: ReadonlyTriangle3D,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  if (!Collision3D.triangleIntersectsBox(t, cb)) {
    return false;
  }
  if (bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return Collision3D.segmentIntersectsTriangle({ start: b.p0, end: b.p3 }, t);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsTriangle3DRec(left, t, depth + 1) ||
    bezierIntersectsTriangle3DRec(right, t, depth + 1)
  );
}

function frustumIntersectsBezier3DRec(
  f: ReadonlyFrustum,
  b: ReadonlyBezier3D,
  depth: number,
): boolean {
  const cb = bezier3DControlBox(b);
  if (!Collision3D.frustumIntersectsBox(f, cb)) {
    return false;
  }
  if (Collision3D.frustumContainsPoint(f, b.p0) || Collision3D.frustumContainsPoint(f, b.p3)) {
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

function bezierIntersectsBezier3DRec(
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

function linearIntersectBezier3D(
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
    const expanded: ReadonlyBox3D = {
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
function segmentToSegmentDistanceSq3D(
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

function satAxisTest(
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

function rayCylinderInterval(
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

function rayCuboidInterval(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  c: ReadonlyBox3D,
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

function rayTriangleParam(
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

function lineTriangleParam(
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

function lineIntersectLinear3D(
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

//////// 3D GJK & Mesh linear-query helpers

type SupportFn3D = (dx: number, dy: number, dz: number, out: Vec3) => void;

const GJK_EPS = 1e-9;
const GJK_MAX_ITER = 64;

/**
 * Helper for frustum plane distance checks: handles both unnormalized planes and
 * infinite far planes (`normal = (0,0,0), constant = -Infinity`).
 */
function planeCheckSphereMargin(p: ReadonlyPlane, c: ReadonlyVec3, margin: number): boolean {
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (nLen === 0) {
    return p.constant <= margin;
  }
  return Plane.signedDistanceToPoint(p, c) <= margin * nLen;
}

function planeCheckBoxContain(p: ReadonlyPlane, c: ReadonlyBox3D): boolean {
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

function planeCheckBoxIntersect(p: ReadonlyPlane, c: ReadonlyBox3D): boolean {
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

function planeCheckCapsuleIntersect(p: ReadonlyPlane, cap: ReadonlyCapsule3D): boolean {
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (nLen === 0) {
    return p.constant <= cap.radius;
  }
  const rScaled = cap.radius * nLen;
  const dStart = Plane.signedDistanceToPoint(p, cap.start);
  const dEnd = Plane.signedDistanceToPoint(p, cap.end);
  return dStart <= rScaled || dEnd <= rScaled;
}

function planeCheckOBBContain(p: ReadonlyPlane, obb: ReadonlyOBB3D): boolean {
  if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
    return p.constant <= 0;
  }
  const r = obb3DPlaneProjectedRadius(obb, p.normal);
  return Plane.signedDistanceToPoint(p, obb.center) + r <= 0;
}

function planeCheckOBBIntersect(p: ReadonlyPlane, obb: ReadonlyOBB3D): boolean {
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
function getMeshComponentRepresentatives(m: ReadonlyMesh): number[] {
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
function getFrustumCornersForBounds(
  f: ReadonlyFrustum,
  bounds: ReadonlyBox3D,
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
  return Frustum.getCorners(f, undefined, farthestDepth + 1);
}

/**
 * Exact squared distance from the origin to segment `(a, b)`, writing the unit direction
 * from the closest point toward the origin into `dir`.
 * Returns `true` if the origin lies on segment `(a, b)` within scale-relative tolerance.
 */
function gjkUpdateSegment(a: Vec3, b: Vec3, dir: Vec3): { contains: boolean; keepB: boolean } {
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

function gjkSimplexOriginDistSq(simplex: readonly Vec3[], count: number): number {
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

function gjkHandleTriangle(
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

function gjkIntersects3D(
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

function makeConvexMeshSupport(m: ReadonlyConvexMesh): SupportFn3D {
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

function makeBoxSupport(box: ReadonlyBox3D): SupportFn3D {
  return (dx: number, dy: number, dz: number, out: Vec3) => {
    out.set(
      dx >= 0 ? box.max.x : box.min.x,
      dy >= 0 ? box.max.y : box.min.y,
      dz >= 0 ? box.max.z : box.min.z,
    );
  };
}

function makeOBBSupport(obb: ReadonlyOBB3D): SupportFn3D {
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

function makeCapsuleSupport(cap: ReadonlyCapsule3D): SupportFn3D {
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

function makeCylinderSupport(cyl: ReadonlyCylinder): SupportFn3D {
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

function makeConeSupport(cone: ReadonlyCone): SupportFn3D {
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

function makeTriangleSupport(tri: ReadonlyTriangle3D): SupportFn3D {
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

function makePointCloudSupport(pts: readonly ReadonlyVec3[]): SupportFn3D {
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
function linearIntersectConvexMesh3D(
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
function linearIntersectMesh3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  m: ReadonlyMesh,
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

/**
 * 3D collision detection utilities for containment, intersection, and hit-point queries.
 *
 * All queries treat boundaries inclusively (touching shapes return `true`) and
 * return `false` / `null` whenever any participating shape is empty.
 */
export class Collision3D {
  private constructor() {}

  //////// Containment

  /** Returns `true` if `p` is inside or on the boundary of sphere `s` (`false` if empty). */
  static sphereContainsPoint(s: ReadonlySphere, p: ReadonlyVec3): boolean {
    if (s.radius < 0) {
      return false;
    }
    const dx = p.x - s.center.x;
    const dy = p.y - s.center.y;
    const dz = p.z - s.center.z;
    return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
  }

  /** Returns `true` if sphere `b` is completely contained within sphere `a` (`false` if either is empty). */
  static sphereContainsSphere(a: ReadonlySphere, b: ReadonlySphere): boolean {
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
  static sphereContainsBox(s: ReadonlySphere, c: ReadonlyBox3D): boolean {
    if (s.radius < 0 || c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return false;
    }
    const dx = Math.max(Math.abs(c.min.x - s.center.x), Math.abs(c.max.x - s.center.x));
    const dy = Math.max(Math.abs(c.min.y - s.center.y), Math.abs(c.max.y - s.center.y));
    const dz = Math.max(Math.abs(c.min.z - s.center.z), Math.abs(c.max.z - s.center.z));
    return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
  }

  /** Returns `true` if cylinder `cyl` is completely contained within sphere `s` (`false` if either is empty). */
  static sphereContainsCylinder(s: ReadonlySphere, cyl: ReadonlyCylinder): boolean {
    if (s.radius < 0 || cyl.radius < 0 || cyl.height < 0) {
      return false;
    }
    const rXZ = Math.hypot(cyl.center.x - s.center.x, cyl.center.z - s.center.z) + cyl.radius;
    const dy = Math.abs(cyl.center.y - s.center.y) + cyl.height * 0.5;
    return rXZ * rXZ + dy * dy <= s.radius * s.radius;
  }

  /** Returns `true` if line segment `seg` is completely contained within sphere `s` (`false` if empty). */
  static sphereContainsSegment(s: ReadonlySphere, seg: ReadonlySegment3D): boolean {
    return (
      Collision3D.sphereContainsPoint(s, seg.start) && Collision3D.sphereContainsPoint(s, seg.end)
    );
  }

  /** Returns `true` if triangle `t` is completely contained within sphere `s` (`false` if empty). */
  static sphereContainsTriangle(s: ReadonlySphere, t: ReadonlyTriangle3D): boolean {
    return (
      Collision3D.sphereContainsPoint(s, t.a) &&
      Collision3D.sphereContainsPoint(s, t.b) &&
      Collision3D.sphereContainsPoint(s, t.c)
    );
  }

  /** Returns `true` if `p` is inside or on the boundary of box `c` (`false` if empty). */
  static boxContainsPoint(c: ReadonlyBox3D, p: ReadonlyVec3): boolean {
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
  static boxContainsBox(a: ReadonlyBox3D, b: ReadonlyBox3D): boolean {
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
  static boxContainsSphere(c: ReadonlyBox3D, s: ReadonlySphere): boolean {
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
  static boxContainsCylinder(c: ReadonlyBox3D, cyl: ReadonlyCylinder): boolean {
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
  static boxContainsSegment(c: ReadonlyBox3D, seg: ReadonlySegment3D): boolean {
    return Collision3D.boxContainsPoint(c, seg.start) && Collision3D.boxContainsPoint(c, seg.end);
  }

  /** Returns `true` if triangle `t` is completely contained within box `c` (`false` if empty). */
  static boxContainsTriangle(c: ReadonlyBox3D, t: ReadonlyTriangle3D): boolean {
    return (
      Collision3D.boxContainsPoint(c, t.a) &&
      Collision3D.boxContainsPoint(c, t.b) &&
      Collision3D.boxContainsPoint(c, t.c)
    );
  }

  /** Returns `true` if `p` is inside or on the boundary of cylinder `cyl` (`false` if empty). */
  static cylinderContainsPoint(cyl: ReadonlyCylinder, p: ReadonlyVec3): boolean {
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
  static cylinderContainsCylinder(a: ReadonlyCylinder, b: ReadonlyCylinder): boolean {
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
  static cylinderContainsSphere(cyl: ReadonlyCylinder, s: ReadonlySphere): boolean {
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
  static cylinderContainsBox(cyl: ReadonlyCylinder, c: ReadonlyBox3D): boolean {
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
  static cylinderContainsSegment(cyl: ReadonlyCylinder, seg: ReadonlySegment3D): boolean {
    return (
      Collision3D.cylinderContainsPoint(cyl, seg.start) &&
      Collision3D.cylinderContainsPoint(cyl, seg.end)
    );
  }

  /** Returns `true` if triangle `t` is completely contained within cylinder `cyl` (`false` if empty). */
  static cylinderContainsTriangle(cyl: ReadonlyCylinder, t: ReadonlyTriangle3D): boolean {
    return (
      Collision3D.cylinderContainsPoint(cyl, t.a) &&
      Collision3D.cylinderContainsPoint(cyl, t.b) &&
      Collision3D.cylinderContainsPoint(cyl, t.c)
    );
  }

  //////// Intersection (boolean)

  /** Returns `true` if spheres `a` and `b` overlap or touch (`false` if either is empty). */
  static sphereIntersectsSphere(a: ReadonlySphere, b: ReadonlySphere): boolean {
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
  static sphereIntersectsBox(s: ReadonlySphere, c: ReadonlyBox3D): boolean {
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
  static boxIntersectsBox(a: ReadonlyBox3D, b: ReadonlyBox3D): boolean {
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
  static cylinderIntersectsCylinder(a: ReadonlyCylinder, b: ReadonlyCylinder): boolean {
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
  static cylinderIntersectsSphere(cyl: ReadonlyCylinder, s: ReadonlySphere): boolean {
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
  static cylinderIntersectsBox(cyl: ReadonlyCylinder, c: ReadonlyBox3D): boolean {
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
  static planeIntersectsSphere(p: ReadonlyPlane, s: ReadonlySphere): boolean {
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
  static planeIntersectsBox(p: ReadonlyPlane, c: ReadonlyBox3D): boolean {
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
  static planeIntersectsCylinder(p: ReadonlyPlane, cyl: ReadonlyCylinder): boolean {
    if (cyl.radius < 0 || cyl.height < 0) {
      return false;
    }
    if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
      return false;
    }
    const r =
      cyl.radius * Math.hypot(p.normal.x, p.normal.z) + cyl.height * 0.5 * Math.abs(p.normal.y);
    const dist = Math.abs(
      p.normal.x * cyl.center.x +
        p.normal.y * cyl.center.y +
        p.normal.z * cyl.center.z +
        p.constant,
    );
    return dist <= r;
  }

  /** Returns `true` if plane `p` intersects or touches line segment `seg`. */
  static planeIntersectsSegment(p: ReadonlyPlane, seg: ReadonlySegment3D): boolean {
    if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
      return false;
    }
    const d0 =
      p.normal.x * seg.start.x + p.normal.y * seg.start.y + p.normal.z * seg.start.z + p.constant;
    const d1 =
      p.normal.x * seg.end.x + p.normal.y * seg.end.y + p.normal.z * seg.end.z + p.constant;
    return (d0 <= 0 && d1 >= 0) || (d0 >= 0 && d1 <= 0);
  }

  /** Returns `true` if plane `p` intersects or touches triangle `t`. */
  static planeIntersectsTriangle(p: ReadonlyPlane, t: ReadonlyTriangle3D): boolean {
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
  static planeIntersectsPlane(a: ReadonlyPlane, b: ReadonlyPlane): boolean {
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
  static segmentIntersectsSphere(seg: ReadonlySegment3D, s: ReadonlySphere): boolean {
    if (s.radius < 0) {
      return false;
    }
    return Segment3D.distanceToPointSq(seg, s.center) <= s.radius * s.radius;
  }

  /** Returns `true` if line segment `seg` intersects or is inside box `c` (`false` if empty). */
  static segmentIntersectsBox(seg: ReadonlySegment3D, c: ReadonlyBox3D): boolean {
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
  static segmentIntersectsCylinder(seg: ReadonlySegment3D, cyl: ReadonlyCylinder): boolean {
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
  static segmentIntersectsTriangle(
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
  static triangleIntersectsSphere(t: ReadonlyTriangle3D, s: ReadonlySphere): boolean {
    if (s.radius < 0) {
      return false;
    }
    const closest = Triangle3D.closestPointToPoint(t, s.center);
    const dx = s.center.x - closest.x;
    const dy = s.center.y - closest.y;
    const dz = s.center.z - closest.z;
    return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
  }

  /** Returns `true` if triangles `a` and `b` overlap or touch (3D GJK). */
  static triangleIntersectsTriangle(a: ReadonlyTriangle3D, b: ReadonlyTriangle3D): boolean {
    return gjkIntersects3D(makeTriangleSupport(a), makeTriangleSupport(b));
  }

  /**
   * Returns `true` if triangle `t` and box `c` overlap or touch (`false` if box is empty).
   * Uses the 13-axis Separating Axis Theorem (Akenine-Möller).
   */
  static triangleIntersectsBox(t: ReadonlyTriangle3D, c: ReadonlyBox3D): boolean {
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
  static rayIntersectsPlane(ray: ReadonlyRay3D, p: ReadonlyPlane): boolean {
    const denom =
      p.normal.x * ray.direction.x + p.normal.y * ray.direction.y + p.normal.z * ray.direction.z;
    const dist =
      p.normal.x * ray.origin.x +
      p.normal.y * ray.origin.y +
      p.normal.z * ray.origin.z +
      p.constant;
    if (Math.abs(denom) <= EPSILON) {
      return (
        Math.abs(dist) <= EPSILON && (p.normal.x !== 0 || p.normal.y !== 0 || p.normal.z !== 0)
      );
    }
    return -dist / denom >= 0;
  }

  /** Returns `true` if ray `ray` intersects sphere `s` (`false` if empty). */
  static rayIntersectsSphere(ray: ReadonlyRay3D, s: ReadonlySphere): boolean {
    return Collision3D.rayIntersectSphere(ray, s, discardVec3) !== null;
  }

  /** Returns `true` if ray `ray` intersects box `c` (`false` if empty). */
  static rayIntersectsBox(ray: ReadonlyRay3D, c: ReadonlyBox3D): boolean {
    return Collision3D.rayIntersectBox(ray, c, discardVec3) !== null;
  }

  /** Returns `true` if ray `ray` intersects cylinder `cyl` (`false` if empty). */
  static rayIntersectsCylinder(ray: ReadonlyRay3D, cyl: ReadonlyCylinder): boolean {
    return Collision3D.rayIntersectCylinder(ray, cyl, discardVec3) !== null;
  }

  /** Returns `true` if ray `ray` intersects triangle `t`. */
  static rayIntersectsTriangle(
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

  //////// Hit-point queries

  /** Computes the hit point of `ray` against plane `p` into `out`, or `null` if no hit. */
  static rayIntersectPlane(ray: ReadonlyRay3D, p: ReadonlyPlane, out = new Vec3()): Vec3 | null {
    if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
      return null;
    }
    const denom =
      p.normal.x * ray.direction.x + p.normal.y * ray.direction.y + p.normal.z * ray.direction.z;
    const dist =
      p.normal.x * ray.origin.x +
      p.normal.y * ray.origin.y +
      p.normal.z * ray.origin.z +
      p.constant;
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
   * If `ray.origin` is inside `s`, returns the exit point on the surface.
   */
  static rayIntersectSphere(ray: ReadonlyRay3D, s: ReadonlySphere, out = new Vec3()): Vec3 | null {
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
    const t = t0 >= 0 ? t0 : t1;
    return out.set(ray.origin.x + dx * t, ray.origin.y + dy * t, ray.origin.z + dz * t);
  }

  /**
   * Computes the nearest forward hit point of `ray` against box `c` into `out`, or `null` if no hit.
   * If `ray.origin` is inside `c`, returns the exit point on the surface.
   */
  static rayIntersectBox(ray: ReadonlyRay3D, c: ReadonlyBox3D, out = new Vec3()): Vec3 | null {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return null;
    }
    const dx = ray.direction.x;
    const dy = ray.direction.y;
    const dz = ray.direction.z;
    if (dx === 0 && dy === 0 && dz === 0) {
      return Collision3D.boxContainsPoint(c, ray.origin)
        ? out.set(ray.origin.x, ray.origin.y, ray.origin.z)
        : null;
    }
    const interval = rayCuboidInterval(ray.origin.x, ray.origin.y, ray.origin.z, dx, dy, dz, c);
    if (interval === null || interval[1] < 0) {
      return null;
    }
    const t = interval[0] >= 0 ? interval[0] : interval[1];
    return out.set(ray.origin.x + dx * t, ray.origin.y + dy * t, ray.origin.z + dz * t);
  }

  /**
   * Computes the nearest forward hit point of `ray` against cylinder `cyl` into `out`, or `null` if no hit.
   * If `ray.origin` is inside `cyl`, returns the exit point on the surface.
   */
  static rayIntersectCylinder(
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
      return Collision3D.cylinderContainsPoint(cyl, ray.origin)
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
    const t = interval[0] >= 0 ? interval[0] : interval[1];
    return out.set(ray.origin.x + dx * t, ray.origin.y + dy * t, ray.origin.z + dz * t);
  }

  /** Computes the hit point of `ray` against triangle `t` into `out`, or `null` if no hit. */
  static rayIntersectTriangle(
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
  static segmentIntersectPlane(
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
   * If `seg` starts inside `s`, returns the exit point if it exits `s`, or `seg.start` if fully enclosed.
   */
  static segmentIntersectSphere(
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
    const t = t0 >= 0 ? t0 : t1 <= 1 ? t1 : 0;
    return out.set(seg.start.x + dx * t, seg.start.y + dy * t, seg.start.z + dz * t);
  }

  /**
   * Computes the first intersection point of line segment `seg` with box `c` into `out`, or `null` if disjoint.
   * If `seg` starts inside `c`, returns the exit point if it exits `c`, or `seg.start` if fully enclosed.
   */
  static segmentIntersectBox(
    seg: ReadonlySegment3D,
    c: ReadonlyBox3D,
    out = new Vec3(),
  ): Vec3 | null {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return null;
    }
    const dx = seg.end.x - seg.start.x;
    const dy = seg.end.y - seg.start.y;
    const dz = seg.end.z - seg.start.z;
    if (dx === 0 && dy === 0 && dz === 0) {
      return Collision3D.boxContainsPoint(c, seg.start)
        ? out.set(seg.start.x, seg.start.y, seg.start.z)
        : null;
    }
    const interval = rayCuboidInterval(seg.start.x, seg.start.y, seg.start.z, dx, dy, dz, c);
    if (interval === null || interval[1] < 0 || interval[0] > 1) {
      return null;
    }
    const t = interval[0] >= 0 ? interval[0] : interval[1] <= 1 ? interval[1] : 0;
    return out.set(seg.start.x + dx * t, seg.start.y + dy * t, seg.start.z + dz * t);
  }

  /**
   * Computes the first intersection point of line segment `seg` with cylinder `cyl` into `out`, or `null` if disjoint.
   * If `seg` starts inside `cyl`, returns the exit point if it exits `cyl`, or `seg.start` if fully enclosed.
   */
  static segmentIntersectCylinder(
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
      return Collision3D.cylinderContainsPoint(cyl, seg.start)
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
    const t = interval[0] >= 0 ? interval[0] : interval[1] <= 1 ? interval[1] : 0;
    return out.set(seg.start.x + dx * t, seg.start.y + dy * t, seg.start.z + dz * t);
  }

  /** Computes the intersection point of line segment `seg` with triangle `t` into `out`, or `null` if disjoint. */
  static segmentIntersectTriangle(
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

  //////// Capsule3D, Cone, and Frustum queries

  /** Returns `true` if `cap` contains `p`. */
  static capsuleContainsPoint(cap: ReadonlyCapsule3D, p: ReadonlyVec3): boolean {
    if (cap.radius < 0) {
      return false;
    }
    return Capsule3D.signedDistanceToPoint(cap, p) <= 0;
  }

  /** Returns `true` if `cap` completely contains sphere `s`. */
  static capsuleContainsSphere(cap: ReadonlyCapsule3D, s: ReadonlySphere): boolean {
    if (cap.radius < 0 || s.radius < 0 || s.radius > cap.radius) {
      return false;
    }
    return Capsule3D.signedDistanceToPoint(cap, s.center) <= -s.radius;
  }

  /** Returns `true` if `s` completely contains `cap`. */
  static sphereContainsCapsule(s: ReadonlySphere, cap: ReadonlyCapsule3D): boolean {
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
      dsx * dsx + dsy * dsy + dsz * dsz <= maxDistSq &&
      dex * dex + dey * dey + dez * dez <= maxDistSq
    );
  }

  /** Returns `true` if `c` completely contains `cap`. */
  static boxContainsCapsule(c: ReadonlyBox3D, cap: ReadonlyCapsule3D): boolean {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z || cap.radius < 0) {
      return false;
    }
    const bounds = Capsule3D.getBounds(cap);
    return Collision3D.boxContainsBox(c, bounds);
  }

  /** Returns `true` if `cone` contains `p`. */
  static coneContainsPoint(cone: ReadonlyCone, p: ReadonlyVec3): boolean {
    if (cone.height < 0 || cone.radius < 0) {
      return false;
    }
    return Cone.signedDistanceToPoint(cone, p) <= 0;
  }

  /** Returns `true` if `cone` completely contains sphere `s`. */
  static coneContainsSphere(cone: ReadonlyCone, s: ReadonlySphere): boolean {
    if (cone.height < 0 || cone.radius < 0 || s.radius < 0) {
      return false;
    }
    return Cone.signedDistanceToPoint(cone, s.center) <= -s.radius;
  }

  /** Returns `true` if frustum `f` (outward normals) contains `p`. */
  static frustumContainsPoint(f: ReadonlyFrustum, p: ReadonlyVec3): boolean {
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
  static frustumContainsSphere(f: ReadonlyFrustum, s: ReadonlySphere): boolean {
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
  static frustumContainsBox(f: ReadonlyFrustum, c: ReadonlyBox3D): boolean {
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
  static capsuleIntersectsSphere(cap: ReadonlyCapsule3D, s: ReadonlySphere): boolean {
    if (cap.radius < 0 || s.radius < 0) {
      return false;
    }
    return (
      Segment3D.distanceToPoint({ start: cap.start, end: cap.end }, s.center) <=
      cap.radius + s.radius
    );
  }

  /** Returns `true` if capsules `a` and `b` intersect. */
  static capsuleIntersectsCapsule(a: ReadonlyCapsule3D, b: ReadonlyCapsule3D): boolean {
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
  static capsuleIntersectsPlane(cap: ReadonlyCapsule3D, p: ReadonlyPlane): boolean {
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
  static capsuleIntersectsSegment(cap: ReadonlyCapsule3D, seg: ReadonlySegment3D): boolean {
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
  static capsuleIntersectsBox(cap: ReadonlyCapsule3D, c: ReadonlyBox3D): boolean {
    if (!(cap.radius >= 0 && c.min.x <= c.max.x && c.min.y <= c.max.y && c.min.z <= c.max.z)) {
      return false;
    }
    return gjkIntersects3D(makeCapsuleSupport(cap), makeBoxSupport(c));
  }

  /** Returns `true` if `cap` intersects triangle `tri` (`false` if capsule is empty). */
  static capsuleIntersectsTriangle(cap: ReadonlyCapsule3D, tri: ReadonlyTriangle3D): boolean {
    if (!(cap.radius >= 0)) {
      return false;
    }
    return gjkIntersects3D(makeCapsuleSupport(cap), makeTriangleSupport(tri));
  }

  /**
   * Computes the closest intersection point along segment `seg` against capsule `cap` into `out`,
   * or `null` if disjoint (leaves `out` untouched on miss).
   */
  static segmentIntersectCapsule(
    seg: ReadonlySegment3D,
    cap: ReadonlyCapsule3D,
    out = new Vec3(),
  ): Vec3 | null {
    if (!(cap.radius >= 0)) {
      return null;
    }
    if (Collision3D.capsuleContainsPoint(cap, seg.start)) {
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
    const tmp = new Vec3();
    const hit = Collision3D.rayIntersectCapsule(
      { origin: seg.start, direction: { x: ux, y: uy, z: uz } },
      cap,
      tmp,
    );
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
  static coneIntersectsSphere(cone: ReadonlyCone, s: ReadonlySphere): boolean {
    if (cone.height < 0 || cone.radius < 0 || s.radius < 0) {
      return false;
    }
    return Cone.distanceToPoint(cone, s.center) <= s.radius;
  }

  /** Returns `true` if frustum `f` (outward normals) intersects sphere `s`. */
  static frustumIntersectsSphere(f: ReadonlyFrustum, s: ReadonlySphere): boolean {
    if (!(
      s.radius >= 0 &&
      Number.isFinite(s.center.x) &&
      Number.isFinite(s.center.y) &&
      Number.isFinite(s.center.z)
    )) {
      return false;
    }
    const r = s.radius;
    return (
      planeCheckSphereMargin(f.left, s.center, r) &&
      planeCheckSphereMargin(f.right, s.center, r) &&
      planeCheckSphereMargin(f.bottom, s.center, r) &&
      planeCheckSphereMargin(f.top, s.center, r) &&
      planeCheckSphereMargin(f.near, s.center, r) &&
      planeCheckSphereMargin(f.far, s.center, r)
    );
  }

  /** Returns `true` if frustum `f` (outward normals) intersects box `c`. */
  static frustumIntersectsBox(f: ReadonlyFrustum, c: ReadonlyBox3D): boolean {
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
      planeCheckBoxIntersect(f.left, c) &&
      planeCheckBoxIntersect(f.right, c) &&
      planeCheckBoxIntersect(f.bottom, c) &&
      planeCheckBoxIntersect(f.top, c) &&
      planeCheckBoxIntersect(f.near, c) &&
      planeCheckBoxIntersect(f.far, c)
    );
  }

  /** Returns `true` if frustum `f` (outward normals) intersects `cap`. */
  static frustumIntersectsCapsule(f: ReadonlyFrustum, cap: ReadonlyCapsule3D): boolean {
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
    return (
      planeCheckCapsuleIntersect(f.left, cap) &&
      planeCheckCapsuleIntersect(f.right, cap) &&
      planeCheckCapsuleIntersect(f.bottom, cap) &&
      planeCheckCapsuleIntersect(f.top, cap) &&
      planeCheckCapsuleIntersect(f.near, cap) &&
      planeCheckCapsuleIntersect(f.far, cap)
    );
  }

  /** Returns `true` if `ray` intersects `cap`. */
  static rayIntersectsCapsule(ray: ReadonlyRay3D, cap: ReadonlyCapsule3D): boolean {
    return Collision3D.rayIntersectCapsule(ray, cap, discardVec3) !== null;
  }

  /** Returns `true` if `ray` intersects `cone`. */
  static rayIntersectsCone(ray: ReadonlyRay3D, cone: ReadonlyCone): boolean {
    return Collision3D.rayIntersectCone(ray, cone, discardVec3) !== null;
  }

  /** Computes the closest intersection point of `ray` with `cap` into `out`, or `null` if disjoint. */
  static rayIntersectCapsule(
    ray: ReadonlyRay3D,
    cap: ReadonlyCapsule3D,
    out = new Vec3(),
  ): Vec3 | null {
    if (cap.radius < 0) {
      return null;
    }
    if (Collision3D.capsuleContainsPoint(cap, ray.origin)) {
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
  static rayIntersectCone(ray: ReadonlyRay3D, cone: ReadonlyCone, out = new Vec3()): Vec3 | null {
    if (cone.height < 0 || cone.radius < 0) {
      return null;
    }
    if (Collision3D.coneContainsPoint(cone, ray.origin)) {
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

  //////// Infinite Line3D queries

  /** Returns `true` if infinite line `l` intersects plane `p`. */
  static lineIntersectsPlane(l: ReadonlyLine3D, p: ReadonlyPlane): boolean {
    if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
      return false;
    }
    const denom =
      p.normal.x * l.direction.x + p.normal.y * l.direction.y + p.normal.z * l.direction.z;
    if (Math.abs(denom) > EPSILON) {
      return true;
    }
    const dist =
      p.normal.x * l.origin.x + p.normal.y * l.origin.y + p.normal.z * l.origin.z + p.constant;
    return Math.abs(dist) <= EPSILON;
  }

  /** Returns `true` if infinite line `l` intersects sphere `s` (`false` if empty). */
  static lineIntersectsSphere(l: ReadonlyLine3D, s: ReadonlySphere): boolean {
    if (s.radius < 0) {
      return false;
    }
    return Line3D.distanceToPointSq(l, s.center) <= s.radius * s.radius;
  }

  /** Returns `true` if infinite line `l` intersects box `c` (`false` if empty). */
  static lineIntersectsBox(l: ReadonlyLine3D, c: ReadonlyBox3D): boolean {
    return Collision3D.lineIntersectBox(l, c, discardVec3) !== null;
  }

  /** Returns `true` if infinite line `l` intersects cylinder `cyl` (`false` if empty). */
  static lineIntersectsCylinder(l: ReadonlyLine3D, cyl: ReadonlyCylinder): boolean {
    return Collision3D.lineIntersectCylinder(l, cyl, discardVec3) !== null;
  }

  /** Returns `true` if infinite line `l` intersects triangle `t`. */
  static lineIntersectsTriangle(
    l: ReadonlyLine3D,
    t: ReadonlyTriangle3D,
    backfaceCulling = false,
  ): boolean {
    return (
      lineTriangleParam(
        l.origin.x,
        l.origin.y,
        l.origin.z,
        l.direction.x,
        l.direction.y,
        l.direction.z,
        t,
        backfaceCulling,
      ) !== null
    );
  }

  /** Returns `true` if infinite line `l` intersects capsule `cap` (`false` if empty). */
  static lineIntersectsCapsule(l: ReadonlyLine3D, cap: ReadonlyCapsule3D): boolean {
    return Collision3D.lineIntersectCapsule(l, cap, discardVec3) !== null;
  }

  /** Returns `true` if infinite line `l` intersects cone `cone` (`false` if empty). */
  static lineIntersectsCone(l: ReadonlyLine3D, cone: ReadonlyCone): boolean {
    return Collision3D.lineIntersectCone(l, cone, discardVec3) !== null;
  }

  /** Returns `true` if infinite 3D lines `a` and `b` intersect (coplanar non-parallel, or coincident). */
  static lineIntersectsLine(a: ReadonlyLine3D, b: ReadonlyLine3D): boolean {
    return Collision3D.lineIntersectLine(a, b, discardVec3) !== null;
  }

  /** Returns `true` if infinite line `l` intersects line segment `seg`. */
  static lineIntersectsSegment(l: ReadonlyLine3D, seg: ReadonlySegment3D): boolean {
    return Collision3D.lineIntersectSegment(l, seg, discardVec3) !== null;
  }

  /** Returns `true` if infinite line `l` intersects ray `ray`. */
  static lineIntersectsRay(l: ReadonlyLine3D, ray: ReadonlyRay3D): boolean {
    return Collision3D.lineIntersectRay(l, ray, discardVec3) !== null;
  }

  /**
   * Computes the intersection point of infinite line `l` against plane `p` into `out`, or `null` if parallel and disjoint.
   * If `l` lies in `p`, writes `l.origin`.
   */
  static lineIntersectPlane(l: ReadonlyLine3D, p: ReadonlyPlane, out = new Vec3()): Vec3 | null {
    if (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0) {
      return null;
    }
    const denom =
      p.normal.x * l.direction.x + p.normal.y * l.direction.y + p.normal.z * l.direction.z;
    const dist =
      p.normal.x * l.origin.x + p.normal.y * l.origin.y + p.normal.z * l.origin.z + p.constant;
    if (Math.abs(denom) <= EPSILON) {
      return Math.abs(dist) <= EPSILON ? out.set(l.origin.x, l.origin.y, l.origin.z) : null;
    }
    const t = -dist / denom;
    return out.set(
      l.origin.x + l.direction.x * t,
      l.origin.y + l.direction.y * t,
      l.origin.z + l.direction.z * t,
    );
  }

  /**
   * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
   * against sphere `s` into `out`, or `null` if disjoint.
   */
  static lineIntersectSphere(l: ReadonlyLine3D, s: ReadonlySphere, out = new Vec3()): Vec3 | null {
    if (s.radius < 0) {
      return null;
    }
    const ocx = l.origin.x - s.center.x;
    const ocy = l.origin.y - s.center.y;
    const ocz = l.origin.z - s.center.z;
    const dx = l.direction.x;
    const dy = l.direction.y;
    const dz = l.direction.z;
    const a = dx * dx + dy * dy + dz * dz;
    const b = ocx * dx + ocy * dy + ocz * dz;
    const k = ocx * ocx + ocy * ocy + ocz * ocz - s.radius * s.radius;

    if (a === 0) {
      return k <= 0 ? out.set(l.origin.x, l.origin.y, l.origin.z) : null;
    }

    const disc = b * b - a * k;
    if (disc < 0) {
      return null;
    }
    const t = (-b - Math.sqrt(disc)) / a;
    return out.set(l.origin.x + dx * t, l.origin.y + dy * t, l.origin.z + dz * t);
  }

  /**
   * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
   * against box `c` into `out`, or `null` if disjoint.
   */
  static lineIntersectBox(l: ReadonlyLine3D, c: ReadonlyBox3D, out = new Vec3()): Vec3 | null {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return null;
    }
    const dx = l.direction.x;
    const dy = l.direction.y;
    const dz = l.direction.z;
    if (dx === 0 && dy === 0 && dz === 0) {
      return Collision3D.boxContainsPoint(c, l.origin)
        ? out.set(l.origin.x, l.origin.y, l.origin.z)
        : null;
    }
    const interval = rayCuboidInterval(l.origin.x, l.origin.y, l.origin.z, dx, dy, dz, c);
    if (interval === null) {
      return null;
    }
    const t = interval[0];
    return out.set(l.origin.x + dx * t, l.origin.y + dy * t, l.origin.z + dz * t);
  }

  /**
   * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
   * against cylinder `cyl` into `out`, or `null` if disjoint.
   */
  static lineIntersectCylinder(
    l: ReadonlyLine3D,
    cyl: ReadonlyCylinder,
    out = new Vec3(),
  ): Vec3 | null {
    if (cyl.radius < 0 || cyl.height < 0) {
      return null;
    }
    const dx = l.direction.x;
    const dy = l.direction.y;
    const dz = l.direction.z;
    if (dx === 0 && dy === 0 && dz === 0) {
      return Collision3D.cylinderContainsPoint(cyl, l.origin)
        ? out.set(l.origin.x, l.origin.y, l.origin.z)
        : null;
    }
    const interval = rayCylinderInterval(
      l.origin.x - cyl.center.x,
      l.origin.y - cyl.center.y,
      l.origin.z - cyl.center.z,
      dx,
      dy,
      dz,
      cyl.radius,
      cyl.height * 0.5,
    );
    if (interval === null) {
      return null;
    }
    const t = interval[0];
    return out.set(l.origin.x + dx * t, l.origin.y + dy * t, l.origin.z + dz * t);
  }

  /** Computes the intersection point of infinite line `l` against triangle `t` into `out`, or `null` if disjoint. */
  static lineIntersectTriangle(
    l: ReadonlyLine3D,
    t: ReadonlyTriangle3D,
    backfaceCulling = false,
    out = new Vec3(),
  ): Vec3 | null {
    const param = lineTriangleParam(
      l.origin.x,
      l.origin.y,
      l.origin.z,
      l.direction.x,
      l.direction.y,
      l.direction.z,
      t,
      backfaceCulling,
    );
    if (param === null) {
      return null;
    }
    return out.set(
      l.origin.x + l.direction.x * param,
      l.origin.y + l.direction.y * param,
      l.origin.z + l.direction.z * param,
    );
  }

  /**
   * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
   * against capsule `cap` into `out`, or `null` if disjoint.
   */
  static lineIntersectCapsule(
    l: ReadonlyLine3D,
    cap: ReadonlyCapsule3D,
    out = new Vec3(),
  ): Vec3 | null {
    if (cap.radius < 0) {
      return null;
    }
    const r = cap.radius;
    const rSq = r * r;
    const dx = l.direction.x;
    const dy = l.direction.y;
    const dz = l.direction.z;
    const dLenSq = dx * dx + dy * dy + dz * dz;
    if (dLenSq === 0) {
      return Collision3D.capsuleContainsPoint(cap, l.origin)
        ? out.set(l.origin.x, l.origin.y, l.origin.z)
        : null;
    }

    let bestT = Infinity;

    const checkSphere = (cx: number, cy: number, cz: number): void => {
      const ox = l.origin.x - cx;
      const oy = l.origin.y - cy;
      const oz = l.origin.z - cz;
      const b = ox * dx + oy * dy + oz * dz;
      const c = ox * ox + oy * oy + oz * oz - rSq;
      const disc = b * b - dLenSq * c;
      if (disc < 0) {
        return;
      }
      const t = (-b - Math.sqrt(disc)) / dLenSq;
      if (t < bestT) {
        bestT = t;
      }
    };

    checkSphere(cap.start.x, cap.start.y, cap.start.z);
    checkSphere(cap.end.x, cap.end.y, cap.end.z);

    const bax = cap.end.x - cap.start.x;
    const bay = cap.end.y - cap.start.y;
    const baz = cap.end.z - cap.start.z;
    const baba = bax * bax + bay * bay + baz * baz;
    if (baba > 0) {
      const oax = l.origin.x - cap.start.x;
      const oay = l.origin.y - cap.start.y;
      const oaz = l.origin.z - cap.start.z;

      const bard = bax * dx + bay * dy + baz * dz;
      const baoa = bax * oax + bay * oay + baz * oaz;
      const rdoa = dx * oax + dy * oay + dz * oaz;
      const oaoa = oax * oax + oay * oay + oaz * oaz;

      const a = baba * dLenSq - bard * bard;
      const b = baba * rdoa - baoa * bard;
      const c = baba * oaoa - baoa * baoa - rSq * baba;
      const disc = b * b - a * c;
      if (a > EPSILON && disc >= 0) {
        const t = (-b - Math.sqrt(disc)) / a;
        if (t < bestT) {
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
    return out.set(l.origin.x + dx * bestT, l.origin.y + dy * bestT, l.origin.z + dz * bestT);
  }

  /**
   * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
   * against cone `cone` into `out`, or `null` if disjoint.
   */
  static lineIntersectCone(l: ReadonlyLine3D, cone: ReadonlyCone, out = new Vec3()): Vec3 | null {
    if (cone.height < 0 || cone.radius < 0) {
      return null;
    }
    const dx = l.direction.x;
    const dy = l.direction.y;
    const dz = l.direction.z;
    const dd = dx * dx + dy * dy + dz * dz;
    if (dd === 0) {
      return Collision3D.coneContainsPoint(cone, l.origin)
        ? out.set(l.origin.x, l.origin.y, l.origin.z)
        : null;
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
      const cox = l.origin.x - cone.apex.x;
      const coy = l.origin.y - cone.apex.y;
      const coz = l.origin.z - cone.apex.z;

      const dv = dx * vx + dy * vy + dz * vz;
      const cov = cox * vx + coy * vy + coz * vz;
      const dco = dx * cox + dy * coy + dz * coz;
      const coco = cox * cox + coy * coy + coz * coz;

      const a = dv * dv - cosSq * dd;
      const b = 2 * (dv * cov - cosSq * dco);
      const c = cov * cov - cosSq * coco;

      const tryRoot = (t: number): void => {
        if (t < bestT) {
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

    const bx = cone.apex.x + vx * H;
    const by = cone.apex.y + vy * H;
    const bz = cone.apex.z + vz * H;
    const denom = dx * vx + dy * vy + dz * vz;
    if (Math.abs(denom) > EPSILON) {
      const tBase =
        ((bx - l.origin.x) * vx + (by - l.origin.y) * vy + (bz - l.origin.z) * vz) / denom;
      if (tBase < bestT) {
        const hx = l.origin.x + dx * tBase - bx;
        const hy = l.origin.y + dy * tBase - by;
        const hz = l.origin.z + dz * tBase - bz;
        if (hx * hx + hy * hy + hz * hz <= R * R + EPSILON) {
          bestT = tBase;
        }
      }
    }

    if (bestT === Infinity) {
      return null;
    }
    return out.set(l.origin.x + dx * bestT, l.origin.y + dy * bestT, l.origin.z + dz * bestT);
  }

  /**
   * Computes the intersection point of infinite 3D lines `a` and `b` into `out`, or `null` if skew or parallel and disjoint.
   * For coincident lines, writes `a.origin`.
   */
  static lineIntersectLine(a: ReadonlyLine3D, b: ReadonlyLine3D, out = new Vec3()): Vec3 | null {
    return lineIntersectLinear3D(
      a.origin.x,
      a.origin.y,
      a.origin.z,
      a.direction.x,
      a.direction.y,
      a.direction.z,
      b.origin.x,
      b.origin.y,
      b.origin.z,
      b.direction.x,
      b.direction.y,
      b.direction.z,
      -Infinity,
      Infinity,
      out,
    );
  }

  /**
   * Computes the intersection point of infinite line `l` with line segment `seg` into `out`, or `null` if disjoint.
   */
  static lineIntersectSegment(
    l: ReadonlyLine3D,
    seg: ReadonlySegment3D,
    out = new Vec3(),
  ): Vec3 | null {
    return lineIntersectLinear3D(
      l.origin.x,
      l.origin.y,
      l.origin.z,
      l.direction.x,
      l.direction.y,
      l.direction.z,
      seg.start.x,
      seg.start.y,
      seg.start.z,
      seg.end.x - seg.start.x,
      seg.end.y - seg.start.y,
      seg.end.z - seg.start.z,
      0,
      1,
      out,
    );
  }

  /**
   * Computes the intersection point of infinite line `l` with ray `ray` into `out`, or `null` if disjoint.
   */
  static lineIntersectRay(l: ReadonlyLine3D, ray: ReadonlyRay3D, out = new Vec3()): Vec3 | null {
    return lineIntersectLinear3D(
      l.origin.x,
      l.origin.y,
      l.origin.z,
      l.direction.x,
      l.direction.y,
      l.direction.z,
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

  //////// OBB3D containment

  /** Returns `true` if `obb` contains `p` (inclusive of surface, `false` if empty). */
  static obbContainsPoint(obb: ReadonlyOBB3D, p: ReadonlyVec3): boolean {
    return OBB3D.containsPoint(obb, p);
  }

  /** Returns `true` if `a` fully contains `b` (`false` if either is empty). */
  static obbContainsOBB(a: ReadonlyOBB3D, b: ReadonlyOBB3D): boolean {
    if (OBB3D.isEmpty(a) || OBB3D.isEmpty(b)) {
      return false;
    }
    return obbAllCornersContain(b, a, OBB3D.containsPoint);
  }

  /** Returns `true` if `obb` fully contains box `c` (`false` if either is empty). */
  static obbContainsBox(obb: ReadonlyOBB3D, c: ReadonlyBox3D): boolean {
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
  static obbContainsSphere(obb: ReadonlyOBB3D, s: ReadonlySphere): boolean {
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
  static obbContainsSegment(obb: ReadonlyOBB3D, seg: ReadonlySegment3D): boolean {
    return OBB3D.containsPoint(obb, seg.start) && OBB3D.containsPoint(obb, seg.end);
  }

  /** Returns `true` if `obb` fully contains triangle `t`. */
  static obbContainsTriangle(obb: ReadonlyOBB3D, t: ReadonlyTriangle3D): boolean {
    return (
      OBB3D.containsPoint(obb, t.a) &&
      OBB3D.containsPoint(obb, t.b) &&
      OBB3D.containsPoint(obb, t.c)
    );
  }

  /** Returns `true` if `obb` fully contains capsule `cap`. */
  static obbContainsCapsule(obb: ReadonlyOBB3D, cap: ReadonlyCapsule3D): boolean {
    if (OBB3D.isEmpty(obb) || cap.radius < 0) {
      return false;
    }
    return (
      Collision3D.obbContainsSphere(obb, { center: cap.start, radius: cap.radius }) &&
      Collision3D.obbContainsSphere(obb, { center: cap.end, radius: cap.radius })
    );
  }

  /** Returns `true` if `obb` fully contains oriented capsule `cap`. */
  static obbContainsOrientedCapsule(obb: ReadonlyOBB3D, cap: ReadonlyOrientedCapsule3D): boolean {
    if (OBB3D.isEmpty(obb) || OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.obbContainsCapsule(obb, orientedCapsule3DToCapsule(cap));
  }

  /** Returns `true` if `obb` fully contains Bézier curve `b`. */
  static obbContainsBezier(obb: ReadonlyOBB3D, b: ReadonlyBezier3D): boolean {
    if (OBB3D.isEmpty(obb)) {
      return false;
    }
    return convexContainsBezier3D(b, (p) => OBB3D.containsPoint(obb, p));
  }

  /** Returns `true` if box `c` fully contains `obb`. */
  static boxContainsOBB(c: ReadonlyBox3D, obb: ReadonlyOBB3D): boolean {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z || OBB3D.isEmpty(obb)) {
      return false;
    }
    return obbAllCornersContain(obb, c, Collision3D.boxContainsPoint);
  }

  /** Returns `true` if sphere `s` fully contains `obb`. */
  static sphereContainsOBB(s: ReadonlySphere, obb: ReadonlyOBB3D): boolean {
    if (s.radius < 0 || OBB3D.isEmpty(obb)) {
      return false;
    }
    return obbAllCornersContain(obb, s, Collision3D.sphereContainsPoint);
  }

  /** Returns `true` if cylinder `cyl` fully contains `obb`. */
  static cylinderContainsOBB(cyl: ReadonlyCylinder, obb: ReadonlyOBB3D): boolean {
    if (cyl.radius < 0 || cyl.height < 0 || OBB3D.isEmpty(obb)) {
      return false;
    }
    return obbAllCornersContain(obb, cyl, Collision3D.cylinderContainsPoint);
  }

  /** Returns `true` if capsule `cap` fully contains `obb`. */
  static capsuleContainsOBB(cap: ReadonlyCapsule3D, obb: ReadonlyOBB3D): boolean {
    if (cap.radius < 0 || OBB3D.isEmpty(obb)) {
      return false;
    }
    return obbAllCornersContain(obb, cap, Collision3D.capsuleContainsPoint);
  }

  /** Returns `true` if cone `cone` fully contains `obb`. */
  static coneContainsOBB(cone: ReadonlyCone, obb: ReadonlyOBB3D): boolean {
    if (cone.radius < 0 || cone.height < 0 || OBB3D.isEmpty(obb)) {
      return false;
    }
    return obbAllCornersContain(obb, cone, Collision3D.coneContainsPoint);
  }

  /** Returns `true` if frustum `f` (outward normals) completely contains `obb`. */
  static frustumContainsOBB(f: ReadonlyFrustum, obb: ReadonlyOBB3D): boolean {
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

  //////// OBB3D intersections

  /** Returns `true` if `a` and `b` intersect. */
  static obbIntersectsOBB(a: ReadonlyOBB3D, b: ReadonlyOBB3D): boolean {
    return OBB3D.intersects(a, b);
  }

  /** Returns `true` if `obb` intersects box `c`. */
  static obbIntersectsBox(obb: ReadonlyOBB3D, c: ReadonlyBox3D): boolean {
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
  static obbIntersectsSphere(obb: ReadonlyOBB3D, s: ReadonlySphere): boolean {
    if (OBB3D.isEmpty(obb) || s.radius < 0) {
      return false;
    }
    return OBB3D.distanceToPoint(obb, s.center) <= s.radius;
  }

  /** Returns `true` if `obb` intersects plane `p`. */
  static obbIntersectsPlane(obb: ReadonlyOBB3D, p: ReadonlyPlane): boolean {
    if (OBB3D.isEmpty(obb) || (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0)) {
      return false;
    }
    const r = obb3DPlaneProjectedRadius(obb, p.normal);
    return Math.abs(Plane.distanceToPoint(p, obb.center)) <= r;
  }

  /** Returns `true` if `obb` intersects line segment `seg`. */
  static obbIntersectsSegment(obb: ReadonlyOBB3D, seg: ReadonlySegment3D): boolean {
    if (OBB3D.isEmpty(obb)) {
      return false;
    }
    const localSeg: ReadonlySegment3D = {
      start: OBB3D.worldToLocal(obb, seg.start),
      end: OBB3D.worldToLocal(obb, seg.end),
    };
    return Collision3D.segmentIntersectsBox(localSeg, obb3DLocalBox(obb));
  }

  /** Returns `true` if `obb` intersects triangle `t`. */
  static obbIntersectsTriangle(obb: ReadonlyOBB3D, t: ReadonlyTriangle3D): boolean {
    if (OBB3D.isEmpty(obb)) {
      return false;
    }
    const localTri: ReadonlyTriangle3D = {
      a: OBB3D.worldToLocal(obb, t.a),
      b: OBB3D.worldToLocal(obb, t.b),
      c: OBB3D.worldToLocal(obb, t.c),
    };
    return Collision3D.triangleIntersectsBox(localTri, obb3DLocalBox(obb));
  }

  /** Returns `true` if `obb` intersects capsule `cap`. */
  static obbIntersectsCapsule(obb: ReadonlyOBB3D, cap: ReadonlyCapsule3D): boolean {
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
  static obbIntersectsOrientedCapsule(obb: ReadonlyOBB3D, cap: ReadonlyOrientedCapsule3D): boolean {
    if (OBB3D.isEmpty(obb) || OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.obbIntersectsCapsule(obb, orientedCapsule3DToCapsule(cap));
  }

  /** Returns `true` if frustum `f` (outward normals) intersects `obb`. */
  static frustumIntersectsOBB(f: ReadonlyFrustum, obb: ReadonlyOBB3D): boolean {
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
  static obbIntersectsBezier(obb: ReadonlyOBB3D, b: ReadonlyBezier3D): boolean {
    if (OBB3D.isEmpty(obb)) {
      return false;
    }
    const localBezier: ReadonlyBezier3D = {
      p0: OBB3D.worldToLocal(obb, b.p0),
      p1: OBB3D.worldToLocal(obb, b.p1),
      p2: OBB3D.worldToLocal(obb, b.p2),
      p3: OBB3D.worldToLocal(obb, b.p3),
    };
    return Collision3D.bezierIntersectsBox(localBezier, obb3DLocalBox(obb));
  }

  /** Returns `true` if `ray` intersects `obb`. */
  static rayIntersectsOBB(ray: ReadonlyRay3D, obb: ReadonlyOBB3D): boolean {
    return Collision3D.rayIntersectOBB(ray, obb, discardVec3) !== null;
  }

  /** Returns `true` if infinite line `l` intersects `obb`. */
  static lineIntersectsOBB(l: ReadonlyLine3D, obb: ReadonlyOBB3D): boolean {
    return Collision3D.lineIntersectOBB(l, obb, discardVec3) !== null;
  }

  /**
   * Computes the closest intersection point of `ray` against `obb` into `out`,
   * or `null` if disjoint.
   */
  static rayIntersectOBB(ray: ReadonlyRay3D, obb: ReadonlyOBB3D, out = new Vec3()): Vec3 | null {
    if (OBB3D.isEmpty(obb)) {
      return null;
    }
    const localRay: ReadonlyRay3D = {
      origin: OBB3D.worldToLocal(obb, ray.origin),
      direction: obb3DWorldToLocalDir(obb, ray.direction),
    };
    const hit = Collision3D.rayIntersectBox(localRay, obb3DLocalBox(obb), out);
    if (hit === null) {
      return null;
    }
    return OBB3D.localToWorld(obb, hit, out);
  }

  /**
   * Computes the closest intersection point along segment `seg` against `obb` into `out`,
   * or `null` if disjoint.
   */
  static segmentIntersectOBB(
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
    const hit = Collision3D.segmentIntersectBox(localSeg, obb3DLocalBox(obb), out);
    if (hit === null) {
      return null;
    }
    return OBB3D.localToWorld(obb, hit, out);
  }

  /**
   * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
   * against `obb` into `out`, or `null` if disjoint.
   */
  static lineIntersectOBB(l: ReadonlyLine3D, obb: ReadonlyOBB3D, out = new Vec3()): Vec3 | null {
    if (OBB3D.isEmpty(obb)) {
      return null;
    }
    const localLine: ReadonlyLine3D = {
      origin: OBB3D.worldToLocal(obb, l.origin),
      direction: obb3DWorldToLocalDir(obb, l.direction),
    };
    const hit = Collision3D.lineIntersectBox(localLine, obb3DLocalBox(obb), out);
    if (hit === null) {
      return null;
    }
    return OBB3D.localToWorld(obb, hit, out);
  }

  //////// OrientedCapsule3D containment

  /** Returns `true` if `cap` contains `p` (inclusive of surface, `false` if empty). */
  static orientedCapsuleContainsPoint(cap: ReadonlyOrientedCapsule3D, p: ReadonlyVec3): boolean {
    return OrientedCapsule3D.containsPoint(cap, p);
  }

  /** Returns `true` if `cap` completely contains sphere `s`. */
  static orientedCapsuleContainsSphere(cap: ReadonlyOrientedCapsule3D, s: ReadonlySphere): boolean {
    if (OrientedCapsule3D.isEmpty(cap) || s.radius < 0) {
      return false;
    }
    return Collision3D.capsuleContainsSphere(orientedCapsule3DToCapsule(cap), s);
  }

  /** Returns `true` if `cap` completely contains box `c`. */
  static orientedCapsuleContainsBox(cap: ReadonlyOrientedCapsule3D, c: ReadonlyBox3D): boolean {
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
  static orientedCapsuleContainsOBB(cap: ReadonlyOrientedCapsule3D, obb: ReadonlyOBB3D): boolean {
    if (OrientedCapsule3D.isEmpty(cap) || OBB3D.isEmpty(obb)) {
      return false;
    }
    return obbAllCornersContain(obb, cap, OrientedCapsule3D.containsPoint);
  }

  /** Returns `true` if `cap` completely contains segment `seg`. */
  static orientedCapsuleContainsSegment(
    cap: ReadonlyOrientedCapsule3D,
    seg: ReadonlySegment3D,
  ): boolean {
    return (
      OrientedCapsule3D.containsPoint(cap, seg.start) &&
      OrientedCapsule3D.containsPoint(cap, seg.end)
    );
  }

  /** Returns `true` if `cap` completely contains triangle `t`. */
  static orientedCapsuleContainsTriangle(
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
  static orientedCapsuleContainsCapsule(
    a: ReadonlyOrientedCapsule3D,
    b: ReadonlyCapsule3D,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(a) || b.radius < 0) {
      return false;
    }
    const capA = orientedCapsule3DToCapsule(a);
    return (
      Collision3D.capsuleContainsSphere(capA, { center: b.start, radius: b.radius }) &&
      Collision3D.capsuleContainsSphere(capA, { center: b.end, radius: b.radius })
    );
  }

  /** Returns `true` if `a` completely contains oriented capsule `b`. */
  static orientedCapsuleContainsOrientedCapsule(
    a: ReadonlyOrientedCapsule3D,
    b: ReadonlyOrientedCapsule3D,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(a) || OrientedCapsule3D.isEmpty(b)) {
      return false;
    }
    return Collision3D.orientedCapsuleContainsCapsule(a, orientedCapsule3DToCapsule(b));
  }

  /** Returns `true` if `cap` completely contains Bézier curve `b`. */
  static orientedCapsuleContainsBezier(
    cap: ReadonlyOrientedCapsule3D,
    b: ReadonlyBezier3D,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return convexContainsBezier3D(b, (p) => OrientedCapsule3D.containsPoint(cap, p));
  }

  /** Returns `true` if sphere `s` completely contains oriented capsule `cap`. */
  static sphereContainsOrientedCapsule(s: ReadonlySphere, cap: ReadonlyOrientedCapsule3D): boolean {
    if (s.radius < 0 || OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.sphereContainsCapsule(s, orientedCapsule3DToCapsule(cap));
  }

  /** Returns `true` if box `c` completely contains oriented capsule `cap`. */
  static boxContainsOrientedCapsule(c: ReadonlyBox3D, cap: ReadonlyOrientedCapsule3D): boolean {
    if (
      c.max.x < c.min.x ||
      c.max.y < c.min.y ||
      c.max.z < c.min.z ||
      OrientedCapsule3D.isEmpty(cap)
    ) {
      return false;
    }
    return Collision3D.boxContainsCapsule(c, orientedCapsule3DToCapsule(cap));
  }

  /** Returns `true` if capsule `a` completely contains oriented capsule `b`. */
  static capsuleContainsOrientedCapsule(
    a: ReadonlyCapsule3D,
    b: ReadonlyOrientedCapsule3D,
  ): boolean {
    if (a.radius < 0 || OrientedCapsule3D.isEmpty(b)) {
      return false;
    }
    const capB = orientedCapsule3DToCapsule(b);
    return (
      Collision3D.capsuleContainsSphere(a, { center: capB.start, radius: capB.radius }) &&
      Collision3D.capsuleContainsSphere(a, { center: capB.end, radius: capB.radius })
    );
  }

  /** Returns `true` if frustum `f` (outward normals) completely contains oriented capsule `cap`. */
  static frustumContainsOrientedCapsule(
    f: ReadonlyFrustum,
    cap: ReadonlyOrientedCapsule3D,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    const c = orientedCapsule3DToCapsule(cap);
    return (
      Collision3D.frustumContainsSphere(f, { center: c.start, radius: c.radius }) &&
      Collision3D.frustumContainsSphere(f, { center: c.end, radius: c.radius })
    );
  }

  //////// OrientedCapsule3D intersections

  /** Returns `true` if `a` and `b` intersect. */
  static orientedCapsuleIntersectsOrientedCapsule(
    a: ReadonlyOrientedCapsule3D,
    b: ReadonlyOrientedCapsule3D,
  ): boolean {
    return OrientedCapsule3D.intersects(a, b);
  }

  /** Returns `true` if `oc` intersects capsule `cap`. */
  static orientedCapsuleIntersectsCapsule(
    oc: ReadonlyOrientedCapsule3D,
    cap: ReadonlyCapsule3D,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(oc) || cap.radius < 0) {
      return false;
    }
    return Collision3D.capsuleIntersectsCapsule(orientedCapsule3DToCapsule(oc), cap);
  }

  /** Returns `true` if `cap` intersects sphere `s`. */
  static orientedCapsuleIntersectsSphere(
    cap: ReadonlyOrientedCapsule3D,
    s: ReadonlySphere,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(cap) || s.radius < 0) {
      return false;
    }
    return Collision3D.capsuleIntersectsSphere(orientedCapsule3DToCapsule(cap), s);
  }

  /** Returns `true` if `cap` intersects plane `p`. */
  static orientedCapsuleIntersectsPlane(cap: ReadonlyOrientedCapsule3D, p: ReadonlyPlane): boolean {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.capsuleIntersectsPlane(orientedCapsule3DToCapsule(cap), p);
  }

  /** Returns `true` if `cap` intersects line segment `seg`. */
  static orientedCapsuleIntersectsSegment(
    cap: ReadonlyOrientedCapsule3D,
    seg: ReadonlySegment3D,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.capsuleIntersectsSegment(orientedCapsule3DToCapsule(cap), seg);
  }

  /** Returns `true` if `cap` intersects box `c`. */
  static orientedCapsuleIntersectsBox(cap: ReadonlyOrientedCapsule3D, c: ReadonlyBox3D): boolean {
    if (
      OrientedCapsule3D.isEmpty(cap) ||
      c.max.x < c.min.x ||
      c.max.y < c.min.y ||
      c.max.z < c.min.z
    ) {
      return false;
    }
    const seg = orientedCapsule3DToCapsule(cap);
    return (
      segmentToBoxDistanceSq3D({ start: seg.start, end: seg.end }, c) <= cap.radius * cap.radius
    );
  }

  /** Returns `true` if `cap` intersects triangle `tri` (`false` if capsule is empty). */
  static orientedCapsuleIntersectsTriangle(
    cap: ReadonlyOrientedCapsule3D,
    tri: ReadonlyTriangle3D,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.capsuleIntersectsTriangle(orientedCapsule3DToCapsule(cap), tri);
  }

  /** Returns `true` if `cap` intersects Bézier curve `b`. */
  static orientedCapsuleIntersectsBezier(
    cap: ReadonlyOrientedCapsule3D,
    b: ReadonlyBezier3D,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.bezierIntersectsCapsule(b, orientedCapsule3DToCapsule(cap));
  }

  /** Returns `true` if frustum `f` (outward normals) intersects oriented capsule `cap`. */
  static frustumIntersectsOrientedCapsule(
    f: ReadonlyFrustum,
    cap: ReadonlyOrientedCapsule3D,
  ): boolean {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.frustumIntersectsCapsule(f, orientedCapsule3DToCapsule(cap));
  }

  /** Returns `true` if `ray` intersects oriented capsule `cap`. */
  static rayIntersectsOrientedCapsule(ray: ReadonlyRay3D, cap: ReadonlyOrientedCapsule3D): boolean {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.rayIntersectsCapsule(ray, orientedCapsule3DToCapsule(cap));
  }

  /** Returns `true` if infinite line `l` intersects oriented capsule `cap`. */
  static lineIntersectsOrientedCapsule(l: ReadonlyLine3D, cap: ReadonlyOrientedCapsule3D): boolean {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return false;
    }
    return Collision3D.lineIntersectsCapsule(l, orientedCapsule3DToCapsule(cap));
  }

  /**
   * Computes the closest intersection point of `ray` against oriented capsule `cap` into `out`,
   * or `null` if disjoint.
   */
  static rayIntersectOrientedCapsule(
    ray: ReadonlyRay3D,
    cap: ReadonlyOrientedCapsule3D,
    out = new Vec3(),
  ): Vec3 | null {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return null;
    }
    return Collision3D.rayIntersectCapsule(ray, orientedCapsule3DToCapsule(cap), out);
  }

  /**
   * Computes the closest intersection point along segment `seg` against oriented capsule `cap` into `out`,
   * or `null` if disjoint.
   */
  static segmentIntersectOrientedCapsule(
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
    const hit = Collision3D.rayIntersectCapsule(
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
  static lineIntersectOrientedCapsule(
    l: ReadonlyLine3D,
    cap: ReadonlyOrientedCapsule3D,
    out = new Vec3(),
  ): Vec3 | null {
    if (OrientedCapsule3D.isEmpty(cap)) {
      return null;
    }
    return Collision3D.lineIntersectCapsule(l, orientedCapsule3DToCapsule(cap), out);
  }

  //////// Bezier3D containment

  /** Returns `true` if `p` lies on Bézier curve `b` within `epsilon`. */
  static bezierContainsPoint(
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
  static boxContainsBezier(c: ReadonlyBox3D, b: ReadonlyBezier3D): boolean {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return false;
    }
    const bounds = Bezier3D.getBounds(b);
    return Collision3D.boxContainsBox(c, bounds);
  }

  /** Returns `true` if sphere `s` completely contains Bézier curve `b`. */
  static sphereContainsBezier(s: ReadonlySphere, b: ReadonlyBezier3D): boolean {
    if (s.radius < 0) {
      return false;
    }
    return convexContainsBezier3D(b, (p) => Collision3D.sphereContainsPoint(s, p));
  }

  /** Returns `true` if cylinder `cyl` completely contains Bézier curve `b`. */
  static cylinderContainsBezier(cyl: ReadonlyCylinder, b: ReadonlyBezier3D): boolean {
    if (cyl.radius < 0 || cyl.height < 0) {
      return false;
    }
    return convexContainsBezier3D(b, (p) => Collision3D.cylinderContainsPoint(cyl, p));
  }

  /** Returns `true` if capsule `cap` completely contains Bézier curve `b`. */
  static capsuleContainsBezier(cap: ReadonlyCapsule3D, b: ReadonlyBezier3D): boolean {
    if (cap.radius < 0) {
      return false;
    }
    return convexContainsBezier3D(b, (p) => Collision3D.capsuleContainsPoint(cap, p));
  }

  /** Returns `true` if cone `cone` completely contains Bézier curve `b`. */
  static coneContainsBezier(cone: ReadonlyCone, b: ReadonlyBezier3D): boolean {
    if (cone.radius < 0 || cone.height < 0) {
      return false;
    }
    return convexContainsBezier3D(b, (p) => Collision3D.coneContainsPoint(cone, p));
  }

  /** Returns `true` if frustum `f` (outward normals) completely contains Bézier curve `b`. */
  static frustumContainsBezier(f: ReadonlyFrustum, b: ReadonlyBezier3D): boolean {
    return convexContainsBezier3D(b, (p) => Collision3D.frustumContainsPoint(f, p));
  }

  //////// Bezier3D intersections

  /** Returns `true` if plane `p` intersects Bézier curve `b`. */
  static planeIntersectsBezier(p: ReadonlyPlane, b: ReadonlyBezier3D): boolean {
    return Collision3D.planeIntersectBezier(p, b, discardVec3) !== null;
  }

  /**
   * Computes the first intersection point (minimum curve parameter `t in [0, 1]`) of plane `p`
   * against Bézier curve `b` into `out`, or `null` if disjoint.
   */
  static planeIntersectBezier(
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
  static bezierIntersectsSphere(b: ReadonlyBezier3D, s: ReadonlySphere): boolean {
    if (s.radius < 0) {
      return false;
    }
    return bezierIntersectsSphere3DRec(b, s, 0);
  }

  /** Returns `true` if Bézier curve `b` intersects box `c`. */
  static bezierIntersectsBox(b: ReadonlyBezier3D, c: ReadonlyBox3D): boolean {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return false;
    }
    return bezierIntersectsBox3DRec(b, c, 0);
  }

  /** Returns `true` if Bézier curve `b` intersects capsule `cap`. */
  static bezierIntersectsCapsule(b: ReadonlyBezier3D, cap: ReadonlyCapsule3D): boolean {
    if (cap.radius < 0) {
      return false;
    }
    return bezierIntersectsCapsule3DRec(b, cap, 0);
  }

  /** Returns `true` if Bézier curve `b` intersects cylinder `cyl`. */
  static bezierIntersectsCylinder(b: ReadonlyBezier3D, cyl: ReadonlyCylinder): boolean {
    if (cyl.radius < 0 || cyl.height < 0) {
      return false;
    }
    return bezierIntersectsCylinder3DRec(b, cyl, 0);
  }

  /** Returns `true` if Bézier curve `b` intersects cone `cone`. */
  static bezierIntersectsCone(b: ReadonlyBezier3D, cone: ReadonlyCone): boolean {
    if (cone.radius < 0 || cone.height < 0) {
      return false;
    }
    return bezierIntersectsCone3DRec(b, cone, 0);
  }

  /** Returns `true` if Bézier curve `b` intersects triangle `t`. */
  static bezierIntersectsTriangle(b: ReadonlyBezier3D, t: ReadonlyTriangle3D): boolean {
    return bezierIntersectsTriangle3DRec(b, t, 0);
  }

  /** Returns `true` if frustum `f` (outward normals) intersects Bézier curve `b`. */
  static frustumIntersectsBezier(f: ReadonlyFrustum, b: ReadonlyBezier3D): boolean {
    return frustumIntersectsBezier3DRec(f, b, 0);
  }

  /** Returns `true` if 3D Bézier curves `a` and `b` come within `epsilon` of each other. */
  static bezierIntersectsBezier(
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
  static rayIntersectsBezier(
    ray: ReadonlyRay3D,
    b: ReadonlyBezier3D,
    epsilon = Bezier3D.EPSILON,
  ): boolean {
    return Collision3D.rayIntersectBezier(ray, b, epsilon, discardVec3) !== null;
  }

  /** Returns `true` if segment `seg` comes within `epsilon` of Bézier curve `b`. */
  static segmentIntersectsBezier(
    seg: ReadonlySegment3D,
    b: ReadonlyBezier3D,
    epsilon = Bezier3D.EPSILON,
  ): boolean {
    return Collision3D.segmentIntersectBezier(seg, b, epsilon, discardVec3) !== null;
  }

  /** Returns `true` if infinite line `l` comes within `epsilon` of Bézier curve `b`. */
  static lineIntersectsBezier(
    l: ReadonlyLine3D,
    b: ReadonlyBezier3D,
    epsilon = Bezier3D.EPSILON,
  ): boolean {
    return Collision3D.lineIntersectBezier(l, b, epsilon, discardVec3) !== null;
  }

  /**
   * Computes the closest intersection point along `ray` against Bézier curve `b` (within `epsilon`)
   * into `out`, or `null` if disjoint.
   */
  static rayIntersectBezier(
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
  static segmentIntersectBezier(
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
  static lineIntersectBezier(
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

  //////// ConvexMesh containment

  /** Returns `true` if `p` is inside or on the boundary of convex mesh `m`. */
  static convexMeshContainsPoint(m: ReadonlyConvexMesh, p: ReadonlyVec3): boolean {
    return ConvexMesh.containsPoint(m, p);
  }

  /** Returns `true` if sphere `s` is completely contained within convex mesh `m`. */
  static convexMeshContainsSphere(m: ReadonlyConvexMesh, s: ReadonlySphere): boolean {
    if (Mesh.isEmpty(m) || s.radius < 0) {
      return false;
    }
    return ConvexMesh.signedDistanceToPoint(m, s.center) <= -s.radius + GJK_EPS;
  }

  /** Returns `true` if axis-aligned box `c` is completely contained within convex mesh `m`. */
  static convexMeshContainsBox(m: ReadonlyConvexMesh, c: ReadonlyBox3D): boolean {
    if (Mesh.isEmpty(m) || c.min.x > c.max.x || c.min.y > c.max.y || c.min.z > c.max.z) {
      return false;
    }
    const xs = [c.min.x, c.max.x];
    const ys = [c.min.y, c.max.y];
    const zs = [c.min.z, c.max.z];
    for (let ix = 0; ix < 2; ix++) {
      for (let iy = 0; iy < 2; iy++) {
        for (let iz = 0; iz < 2; iz++) {
          if (!ConvexMesh.containsPoint(m, { x: xs[ix], y: ys[iy], z: zs[iz] })) {
            return false;
          }
        }
      }
    }
    return true;
  }

  /** Returns `true` if `obb` is completely contained within convex mesh `m`. */
  static convexMeshContainsOBB(m: ReadonlyConvexMesh, obb: ReadonlyOBB3D): boolean {
    if (
      Mesh.isEmpty(m) ||
      obb.halfExtents.x < 0 ||
      obb.halfExtents.y < 0 ||
      obb.halfExtents.z < 0
    ) {
      return false;
    }
    return obbAllCornersContain(obb, m, ConvexMesh.containsPoint);
  }

  /** Returns `true` if triangle `tri` is completely contained within convex mesh `m`. */
  static convexMeshContainsTriangle(m: ReadonlyConvexMesh, tri: ReadonlyTriangle3D): boolean {
    if (Mesh.isEmpty(m)) {
      return false;
    }
    return (
      ConvexMesh.containsPoint(m, tri.a) &&
      ConvexMesh.containsPoint(m, tri.b) &&
      ConvexMesh.containsPoint(m, tri.c)
    );
  }

  /** Returns `true` if segment `seg` is completely contained within convex mesh `m`. */
  static convexMeshContainsSegment(m: ReadonlyConvexMesh, seg: ReadonlySegment3D): boolean {
    if (Mesh.isEmpty(m)) {
      return false;
    }
    return ConvexMesh.containsPoint(m, seg.start) && ConvexMesh.containsPoint(m, seg.end);
  }

  /** Returns `true` if convex mesh `b` is completely contained within convex mesh `a`. */
  static convexMeshContainsConvexMesh(a: ReadonlyConvexMesh, b: ReadonlyConvexMesh): boolean {
    if (Mesh.isEmpty(a) || Mesh.isEmpty(b)) {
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
  static convexMeshContainsMesh(a: ReadonlyConvexMesh, b: ReadonlyMesh): boolean {
    if (Mesh.isEmpty(a) || Mesh.isEmpty(b)) {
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
  static boxContainsConvexMesh(c: ReadonlyBox3D, m: ReadonlyConvexMesh): boolean {
    return Collision3D.boxContainsMesh(c, m);
  }

  /** Returns `true` if convex mesh `m` is completely contained within sphere `s`. */
  static sphereContainsConvexMesh(s: ReadonlySphere, m: ReadonlyConvexMesh): boolean {
    return Collision3D.sphereContainsMesh(s, m);
  }

  /** Returns `true` if convex mesh `m` is completely contained within `obb`. */
  static obbContainsConvexMesh(obb: ReadonlyOBB3D, m: ReadonlyConvexMesh): boolean {
    return Collision3D.obbContainsMesh(obb, m);
  }

  /** Returns `true` if convex mesh `m` is completely contained within frustum `f`. */
  static frustumContainsConvexMesh(f: ReadonlyFrustum, m: ReadonlyConvexMesh): boolean {
    return Collision3D.frustumContainsMesh(f, m);
  }

  /** Returns `true` if convex mesh `m` is completely contained within capsule `cap`. */
  static capsuleContainsConvexMesh(cap: ReadonlyCapsule3D, m: ReadonlyConvexMesh): boolean {
    return Collision3D.capsuleContainsMesh(cap, m);
  }

  /** Returns `true` if convex mesh `m` is completely contained within oriented capsule `cap`. */
  static orientedCapsuleContainsConvexMesh(
    cap: ReadonlyOrientedCapsule3D,
    m: ReadonlyConvexMesh,
  ): boolean {
    return Collision3D.orientedCapsuleContainsMesh(cap, m);
  }

  /** Returns `true` if convex mesh `m` is completely contained within cylinder `cyl`. */
  static cylinderContainsConvexMesh(cyl: ReadonlyCylinder, m: ReadonlyConvexMesh): boolean {
    return Collision3D.cylinderContainsMesh(cyl, m);
  }

  /** Returns `true` if convex mesh `m` is completely contained within cone `cone`. */
  static coneContainsConvexMesh(cone: ReadonlyCone, m: ReadonlyConvexMesh): boolean {
    return Collision3D.coneContainsMesh(cone, m);
  }

  //////// ConvexMesh intersections & hit-point queries

  /** Returns `true` if convex meshes `a` and `b` intersect or touch (broadphase AABB + 3D GJK). */
  static convexMeshIntersectsConvexMesh(a: ReadonlyConvexMesh, b: ReadonlyConvexMesh): boolean {
    if (Mesh.isEmpty(a) || Mesh.isEmpty(b)) {
      return false;
    }
    const boxA = Mesh.getBounds(a);
    const boxB = Mesh.getBounds(b);
    if (!Collision3D.boxIntersectsBox(boxA, boxB)) {
      return false;
    }
    return gjkIntersects3D(makeConvexMeshSupport(a), makeConvexMeshSupport(b));
  }

  /** Returns `true` if convex mesh `m` and sphere `s` intersect or touch. */
  static convexMeshIntersectsSphere(m: ReadonlyConvexMesh, s: ReadonlySphere): boolean {
    if (Mesh.isEmpty(m) || s.radius < 0) {
      return false;
    }
    return ConvexMesh.distanceToPoint(m, s.center) <= s.radius + GJK_EPS;
  }

  /** Returns `true` if convex mesh `m` and box `c` intersect or touch (broadphase AABB + 3D GJK). */
  static convexMeshIntersectsBox(m: ReadonlyConvexMesh, c: ReadonlyBox3D): boolean {
    if (Mesh.isEmpty(m) || c.min.x > c.max.x || c.min.y > c.max.y || c.min.z > c.max.z) {
      return false;
    }
    const boxA = Mesh.getBounds(m);
    if (!Collision3D.boxIntersectsBox(boxA, c)) {
      return false;
    }
    return gjkIntersects3D(makeConvexMeshSupport(m), makeBoxSupport(c));
  }

  /** Returns `true` if convex mesh `m` and `obb` intersect or touch (3D GJK). */
  static convexMeshIntersectsOBB(m: ReadonlyConvexMesh, obb: ReadonlyOBB3D): boolean {
    if (
      Mesh.isEmpty(m) ||
      obb.halfExtents.x < 0 ||
      obb.halfExtents.y < 0 ||
      obb.halfExtents.z < 0
    ) {
      return false;
    }
    const boxA = Mesh.getBounds(m);
    const boxB = OBB3D.getBounds(obb);
    if (!Collision3D.boxIntersectsBox(boxA, boxB)) {
      return false;
    }
    return gjkIntersects3D(makeConvexMeshSupport(m), makeOBBSupport(obb));
  }

  /** Returns `true` if convex mesh `m` intersects or touches plane `p`. */
  static convexMeshIntersectsPlane(m: ReadonlyConvexMesh, p: ReadonlyPlane): boolean {
    if (Mesh.isEmpty(m) || (p.normal.x === 0 && p.normal.y === 0 && p.normal.z === 0)) {
      return false;
    }
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
    const epsScaled = GJK_EPS * nLen;
    let hasPos = false;
    let hasNeg = false;
    for (let i = 0; i < len; i += 3) {
      const d =
        p.normal.x * pos[i] + p.normal.y * pos[i + 1] + p.normal.z * pos[i + 2] + p.constant;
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
  static convexMeshIntersectsTriangle(m: ReadonlyConvexMesh, tri: ReadonlyTriangle3D): boolean {
    if (Mesh.isEmpty(m)) {
      return false;
    }
    return gjkIntersects3D(makeConvexMeshSupport(m), makeTriangleSupport(tri));
  }

  /** Returns `true` if convex mesh `m` and segment `seg` intersect or touch. */
  static convexMeshIntersectsSegment(m: ReadonlyConvexMesh, seg: ReadonlySegment3D): boolean {
    return Collision3D.segmentIntersectConvexMesh(seg, m, discardVec3) !== null;
  }

  /** Returns `true` if convex mesh `m` and capsule `cap` intersect or touch (3D GJK). */
  static convexMeshIntersectsCapsule(m: ReadonlyConvexMesh, cap: ReadonlyCapsule3D): boolean {
    if (Mesh.isEmpty(m) || cap.radius < 0) {
      return false;
    }
    return gjkIntersects3D(makeConvexMeshSupport(m), makeCapsuleSupport(cap));
  }

  /** Returns `true` if convex mesh `m` and oriented capsule `cap` intersect or touch (3D GJK). */
  static convexMeshIntersectsOrientedCapsule(
    m: ReadonlyConvexMesh,
    cap: ReadonlyOrientedCapsule3D,
  ): boolean {
    if (Mesh.isEmpty(m) || cap.radius < 0 || cap.halfHeight < 0) {
      return false;
    }
    return Collision3D.convexMeshIntersectsCapsule(m, orientedCapsule3DToCapsule(cap));
  }

  /** Returns `true` if convex mesh `m` and cylinder `cyl` intersect or touch (3D GJK). */
  static convexMeshIntersectsCylinder(m: ReadonlyConvexMesh, cyl: ReadonlyCylinder): boolean {
    if (Mesh.isEmpty(m) || cyl.radius < 0 || cyl.height < 0) {
      return false;
    }
    return gjkIntersects3D(makeConvexMeshSupport(m), makeCylinderSupport(cyl));
  }

  /** Returns `true` if convex mesh `m` and cone `cone` intersect or touch (3D GJK). */
  static convexMeshIntersectsCone(m: ReadonlyConvexMesh, cone: ReadonlyCone): boolean {
    if (Mesh.isEmpty(m) || cone.radius < 0 || cone.height < 0) {
      return false;
    }
    return gjkIntersects3D(makeConvexMeshSupport(m), makeConeSupport(cone));
  }

  /** Returns `true` if convex mesh `m` and frustum `f` intersect or touch (3D GJK). */
  static convexMeshIntersectsFrustum(m: ReadonlyConvexMesh, f: ReadonlyFrustum): boolean {
    if (Mesh.isEmpty(m)) {
      return false;
    }
    const corners = getFrustumCornersForBounds(f, Mesh.getBounds(m));
    if (corners === null) {
      return false;
    }
    return gjkIntersects3D(makeConvexMeshSupport(m), makePointCloudSupport(corners));
  }

  /** Returns `true` if `ray` intersects convex mesh `m`. */
  static rayIntersectsConvexMesh(ray: ReadonlyRay3D, m: ReadonlyConvexMesh): boolean {
    return Collision3D.rayIntersectConvexMesh(ray, m, discardVec3) !== null;
  }

  /** Returns `true` if segment `seg` intersects convex mesh `m`. */
  static segmentIntersectsConvexMesh(seg: ReadonlySegment3D, m: ReadonlyConvexMesh): boolean {
    return Collision3D.segmentIntersectConvexMesh(seg, m, discardVec3) !== null;
  }

  /** Returns `true` if infinite line `l` intersects convex mesh `m`. */
  static lineIntersectsConvexMesh(l: ReadonlyLine3D, m: ReadonlyConvexMesh): boolean {
    return Collision3D.lineIntersectConvexMesh(l, m, discardVec3) !== null;
  }

  /**
   * Computes the closest intersection point along `ray` against convex mesh `m` into `out`,
   * or `null` if disjoint (uses half-space clipping).
   */
  static rayIntersectConvexMesh(
    ray: ReadonlyRay3D,
    m: ReadonlyConvexMesh,
    out = new Vec3(),
  ): Vec3 | null {
    if (Mesh.isEmpty(m)) {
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
  static segmentIntersectConvexMesh(
    seg: ReadonlySegment3D,
    m: ReadonlyConvexMesh,
    out = new Vec3(),
  ): Vec3 | null {
    if (Mesh.isEmpty(m)) {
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
  static lineIntersectConvexMesh(
    l: ReadonlyLine3D,
    m: ReadonlyConvexMesh,
    out = new Vec3(),
  ): Vec3 | null {
    if (Mesh.isEmpty(m)) {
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

  //////// Mesh containment

  /** Returns `true` if `p` is inside or on the surface of mesh `m`. */
  static meshContainsPoint(m: ReadonlyMesh, p: ReadonlyVec3): boolean {
    return Mesh.containsPoint(m, p);
  }

  /** Returns `true` if all vertices of mesh `m` are inside box `c`. */
  static boxContainsMesh(c: ReadonlyBox3D, m: ReadonlyMesh): boolean {
    if (Mesh.isEmpty(m) || c.min.x > c.max.x || c.min.y > c.max.y || c.min.z > c.max.z) {
      return false;
    }
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    const pt = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < len; i += 3) {
      pt.x = pos[i];
      pt.y = pos[i + 1];
      pt.z = pos[i + 2];
      if (!Collision3D.boxContainsPoint(c, pt)) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertices of mesh `m` are inside sphere `s`. */
  static sphereContainsMesh(s: ReadonlySphere, m: ReadonlyMesh): boolean {
    if (Mesh.isEmpty(m) || s.radius < 0) {
      return false;
    }
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    const pt = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < len; i += 3) {
      pt.x = pos[i];
      pt.y = pos[i + 1];
      pt.z = pos[i + 2];
      if (!Collision3D.sphereContainsPoint(s, pt)) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertices of mesh `m` are inside `obb`. */
  static obbContainsMesh(obb: ReadonlyOBB3D, m: ReadonlyMesh): boolean {
    if (
      Mesh.isEmpty(m) ||
      obb.halfExtents.x < 0 ||
      obb.halfExtents.y < 0 ||
      obb.halfExtents.z < 0
    ) {
      return false;
    }
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    const pt = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < len; i += 3) {
      pt.x = pos[i];
      pt.y = pos[i + 1];
      pt.z = pos[i + 2];
      if (!Collision3D.obbContainsPoint(obb, pt)) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertices of mesh `m` are inside frustum `f`. */
  static frustumContainsMesh(f: ReadonlyFrustum, m: ReadonlyMesh): boolean {
    if (Mesh.isEmpty(m)) {
      return false;
    }
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    const pt = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < len; i += 3) {
      pt.x = pos[i];
      pt.y = pos[i + 1];
      pt.z = pos[i + 2];
      if (!Collision3D.frustumContainsPoint(f, pt)) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertices of mesh `m` are inside capsule `cap`. */
  static capsuleContainsMesh(cap: ReadonlyCapsule3D, m: ReadonlyMesh): boolean {
    if (Mesh.isEmpty(m) || cap.radius < 0) {
      return false;
    }
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    const pt = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < len; i += 3) {
      pt.x = pos[i];
      pt.y = pos[i + 1];
      pt.z = pos[i + 2];
      if (!Collision3D.capsuleContainsPoint(cap, pt)) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertices of mesh `m` are inside oriented capsule `cap`. */
  static orientedCapsuleContainsMesh(cap: ReadonlyOrientedCapsule3D, m: ReadonlyMesh): boolean {
    if (Mesh.isEmpty(m) || cap.radius < 0 || cap.halfHeight < 0) {
      return false;
    }
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    const pt = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < len; i += 3) {
      pt.x = pos[i];
      pt.y = pos[i + 1];
      pt.z = pos[i + 2];
      if (!Collision3D.orientedCapsuleContainsPoint(cap, pt)) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertices of mesh `m` are inside cylinder `cyl`. */
  static cylinderContainsMesh(cyl: ReadonlyCylinder, m: ReadonlyMesh): boolean {
    if (Mesh.isEmpty(m) || cyl.radius < 0 || cyl.height < 0) {
      return false;
    }
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    const pt = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < len; i += 3) {
      pt.x = pos[i];
      pt.y = pos[i + 1];
      pt.z = pos[i + 2];
      if (!Collision3D.cylinderContainsPoint(cyl, pt)) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if all vertices of mesh `m` are inside cone `cone`. */
  static coneContainsMesh(cone: ReadonlyCone, m: ReadonlyMesh): boolean {
    if (Mesh.isEmpty(m) || cone.radius < 0 || cone.height < 0) {
      return false;
    }
    const pos = m.positions;
    const len = Math.floor(pos.length / 3) * 3;
    const pt = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < len; i += 3) {
      pt.x = pos[i];
      pt.y = pos[i + 1];
      pt.z = pos[i + 2];
      if (!Collision3D.coneContainsPoint(cone, pt)) {
        return false;
      }
    }
    return true;
  }

  //////// Mesh intersections & hit-point queries

  /** Returns `true` if mesh `m` and sphere `s` intersect or touch. */
  static meshIntersectsSphere(m: ReadonlyMesh, s: ReadonlySphere): boolean {
    if (Mesh.isEmpty(m) || s.radius < 0) {
      return false;
    }
    const boxA = Mesh.getBounds(m);
    if (!Collision3D.sphereIntersectsBox(s, boxA)) {
      return false;
    }
    return Mesh.distanceToPoint(m, s.center) <= s.radius + GJK_EPS;
  }

  /** Returns `true` if mesh `m` and axis-aligned box `c` intersect or touch. */
  static meshIntersectsBox(m: ReadonlyMesh, c: ReadonlyBox3D): boolean {
    if (Mesh.isEmpty(m) || c.min.x > c.max.x || c.min.y > c.max.y || c.min.z > c.max.z) {
      return false;
    }
    const boxA = Mesh.getBounds(m);
    if (!Collision3D.boxIntersectsBox(boxA, c)) {
      return false;
    }
    const tri = new Triangle3D();
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      Mesh.getTriangle(m, i, tri);
      if (Collision3D.triangleIntersectsBox(tri, c)) {
        return true;
      }
    }
    return Mesh.containsPoint(m, c.min);
  }

  /** Returns `true` if mesh `m` and `obb` intersect or touch. */
  static meshIntersectsOBB(m: ReadonlyMesh, obb: ReadonlyOBB3D): boolean {
    if (
      Mesh.isEmpty(m) ||
      obb.halfExtents.x < 0 ||
      obb.halfExtents.y < 0 ||
      obb.halfExtents.z < 0
    ) {
      return false;
    }
    const boxA = Mesh.getBounds(m);
    const boxB = OBB3D.getBounds(obb);
    if (!Collision3D.boxIntersectsBox(boxA, boxB)) {
      return false;
    }
    const tri = new Triangle3D();
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      Mesh.getTriangle(m, i, tri);
      if (Collision3D.obbIntersectsTriangle(obb, tri)) {
        return true;
      }
    }
    return Mesh.containsPoint(m, obb.center);
  }

  /** Returns `true` if any triangle of mesh `m` intersects or touches plane `p`. */
  static meshIntersectsPlane(m: ReadonlyMesh, p: ReadonlyPlane): boolean {
    if (Mesh.isEmpty(m)) {
      return false;
    }
    const tri = new Triangle3D();
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      Mesh.getTriangle(m, i, tri);
      if (Collision3D.planeIntersectsTriangle(p, tri)) {
        return true;
      }
    }
    return false;
  }

  /** Returns `true` if mesh `m` and triangle `tri` intersect or touch. */
  static meshIntersectsTriangle(m: ReadonlyMesh, tri: ReadonlyTriangle3D): boolean {
    if (Mesh.isEmpty(m)) {
      return false;
    }
    const meshTriLocal = new Triangle3D();
    const meshTriSup = makeTriangleSupport(meshTriLocal);
    const targetSup = makeTriangleSupport(tri);
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      Mesh.getTriangle(m, i, meshTriLocal);
      if (gjkIntersects3D(meshTriSup, targetSup)) {
        return true;
      }
    }
    return Mesh.containsPoint(m, tri.a);
  }

  /** Returns `true` if mesh `m` and segment `seg` intersect or touch. */
  static meshIntersectsSegment(m: ReadonlyMesh, seg: ReadonlySegment3D): boolean {
    if (Mesh.isEmpty(m)) {
      return false;
    }
    if (Collision3D.segmentIntersectMesh(seg, m, discardVec3) !== null) {
      return true;
    }
    return Mesh.containsPoint(m, seg.start);
  }

  /** Returns `true` if mesh `m` and capsule `cap` intersect or touch. */
  static meshIntersectsCapsule(m: ReadonlyMesh, cap: ReadonlyCapsule3D): boolean {
    if (Mesh.isEmpty(m) || cap.radius < 0) {
      return false;
    }
    const capSup = makeCapsuleSupport(cap);
    const meshTriLocal = new Triangle3D();
    const meshTriSup = makeTriangleSupport(meshTriLocal);
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      Mesh.getTriangle(m, i, meshTriLocal);
      if (gjkIntersects3D(meshTriSup, capSup)) {
        return true;
      }
    }
    return Mesh.containsPoint(m, cap.start);
  }

  /** Returns `true` if mesh `m` and oriented capsule `cap` intersect or touch. */
  static meshIntersectsOrientedCapsule(m: ReadonlyMesh, cap: ReadonlyOrientedCapsule3D): boolean {
    if (Mesh.isEmpty(m) || cap.radius < 0 || cap.halfHeight < 0) {
      return false;
    }
    return Collision3D.meshIntersectsCapsule(m, orientedCapsule3DToCapsule(cap));
  }

  /** Returns `true` if mesh `m` and cylinder `cyl` intersect or touch. */
  static meshIntersectsCylinder(m: ReadonlyMesh, cyl: ReadonlyCylinder): boolean {
    if (Mesh.isEmpty(m) || cyl.radius < 0 || cyl.height < 0) {
      return false;
    }
    const cylSup = makeCylinderSupport(cyl);
    const meshTriLocal = new Triangle3D();
    const meshTriSup = makeTriangleSupport(meshTriLocal);
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      Mesh.getTriangle(m, i, meshTriLocal);
      if (gjkIntersects3D(meshTriSup, cylSup)) {
        return true;
      }
    }
    return Mesh.containsPoint(m, cyl.center);
  }

  /** Returns `true` if mesh `m` and cone `cone` intersect or touch. */
  static meshIntersectsCone(m: ReadonlyMesh, cone: ReadonlyCone): boolean {
    if (Mesh.isEmpty(m) || cone.radius < 0 || cone.height < 0) {
      return false;
    }
    const coneSup = makeConeSupport(cone);
    const meshTriLocal = new Triangle3D();
    const meshTriSup = makeTriangleSupport(meshTriLocal);
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      Mesh.getTriangle(m, i, meshTriLocal);
      if (gjkIntersects3D(meshTriSup, coneSup)) {
        return true;
      }
    }
    return Mesh.containsPoint(m, cone.apex);
  }

  /** Returns `true` if mesh `m` and frustum `f` intersect or touch. */
  static meshIntersectsFrustum(m: ReadonlyMesh, f: ReadonlyFrustum): boolean {
    if (Mesh.isEmpty(m)) {
      return false;
    }
    const corners = getFrustumCornersForBounds(f, Mesh.getBounds(m));
    if (corners === null) {
      return false;
    }
    const frustumSup = makePointCloudSupport(corners);
    const meshTriLocal = new Triangle3D();
    const meshTriSup = makeTriangleSupport(meshTriLocal);
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      Mesh.getTriangle(m, i, meshTriLocal);
      if (gjkIntersects3D(meshTriSup, frustumSup)) {
        return true;
      }
    }
    return Mesh.containsPoint(m, corners[0]);
  }

  /** Returns `true` if general mesh `m` and convex mesh `cm` intersect or touch. */
  static meshIntersectsConvexMesh(m: ReadonlyMesh, cm: ReadonlyConvexMesh): boolean {
    if (Mesh.isEmpty(m) || Mesh.isEmpty(cm)) {
      return false;
    }
    const boxA = Mesh.getBounds(m);
    const boxB = Mesh.getBounds(cm);
    if (!Collision3D.boxIntersectsBox(boxA, boxB)) {
      return false;
    }
    const cmSup = makeConvexMeshSupport(cm);
    const meshTriLocal = new Triangle3D();
    const meshTriSup = makeTriangleSupport(meshTriLocal);
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      Mesh.getTriangle(m, i, meshTriLocal);
      if (gjkIntersects3D(meshTriSup, cmSup)) {
        return true;
      }
    }
    // Check full enclosure in both directions (cm inside m, or any component of m inside cm)
    const pt = new Vec3();
    Mesh.getVertex(cm, cm.indices[0], pt);
    if (Mesh.containsPoint(m, pt)) {
      return true;
    }
    const repsM = getMeshComponentRepresentatives(m);
    for (let i = 0; i < repsM.length; i++) {
      Mesh.getVertex(m, repsM[i], pt);
      if (ConvexMesh.containsPoint(cm, pt)) {
        return true;
      }
    }
    return false;
  }

  /** Returns `true` if general meshes `a` and `b` intersect or touch. */
  static meshIntersectsMesh(a: ReadonlyMesh, b: ReadonlyMesh): boolean {
    if (Mesh.isEmpty(a) || Mesh.isEmpty(b)) {
      return false;
    }
    const boxA = Mesh.getBounds(a);
    const boxB = Mesh.getBounds(b);
    if (!Collision3D.boxIntersectsBox(boxA, boxB)) {
      return false;
    }
    const triA = new Triangle3D();
    const triB = new Triangle3D();
    const supA = makeTriangleSupport(triA);
    const supB = makeTriangleSupport(triB);
    const triCountA = Math.floor(a.indices.length / 3);
    const triCountB = Math.floor(b.indices.length / 3);
    for (let i = 0; i < triCountA; i++) {
      Mesh.getTriangle(a, i, triA);
      for (let j = 0; j < triCountB; j++) {
        Mesh.getTriangle(b, j, triB);
        if (gjkIntersects3D(supA, supB)) {
          return true;
        }
      }
    }
    // Check enclosure per connected component in both directions
    const pt = new Vec3();
    const repsB = getMeshComponentRepresentatives(b);
    for (let i = 0; i < repsB.length; i++) {
      Mesh.getVertex(b, repsB[i], pt);
      if (Mesh.containsPoint(a, pt)) {
        return true;
      }
    }
    const repsA = getMeshComponentRepresentatives(a);
    for (let i = 0; i < repsA.length; i++) {
      Mesh.getVertex(a, repsA[i], pt);
      if (Mesh.containsPoint(b, pt)) {
        return true;
      }
    }
    return false;
  }

  /** Returns `true` if `ray` intersects any triangle of mesh `m`. */
  static rayIntersectsMesh(ray: ReadonlyRay3D, m: ReadonlyMesh): boolean {
    return Collision3D.rayIntersectMesh(ray, m, discardVec3) !== null;
  }

  /** Returns `true` if segment `seg` intersects or lies inside mesh `m`. */
  static segmentIntersectsMesh(seg: ReadonlySegment3D, m: ReadonlyMesh): boolean {
    return Collision3D.meshIntersectsSegment(m, seg);
  }

  /** Returns `true` if infinite line `l` intersects any triangle of mesh `m`. */
  static lineIntersectsMesh(l: ReadonlyLine3D, m: ReadonlyMesh): boolean {
    return Collision3D.lineIntersectMesh(l, m, discardVec3) !== null;
  }

  /**
   * Computes the closest intersection point along `ray` against mesh `m` into `out`,
   * or `null` if disjoint.
   */
  static rayIntersectMesh(ray: ReadonlyRay3D, m: ReadonlyMesh, out = new Vec3()): Vec3 | null {
    if (Mesh.isEmpty(m)) {
      return null;
    }
    const box = Mesh.getBounds(m);
    if (!Collision3D.rayIntersectsBox(ray, box)) {
      return null;
    }
    return linearIntersectMesh3D(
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
   * Computes the closest intersection point along segment `seg` against mesh `m` into `out`,
   * or `null` if disjoint.
   */
  static segmentIntersectMesh(
    seg: ReadonlySegment3D,
    m: ReadonlyMesh,
    out = new Vec3(),
  ): Vec3 | null {
    if (Mesh.isEmpty(m)) {
      return null;
    }
    const box = Mesh.getBounds(m);
    if (!Collision3D.segmentIntersectsBox(seg, box)) {
      return null;
    }
    return linearIntersectMesh3D(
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
   * mesh `m` into `out`, or `null` if disjoint.
   */
  static lineIntersectMesh(l: ReadonlyLine3D, m: ReadonlyMesh, out = new Vec3()): Vec3 | null {
    if (Mesh.isEmpty(m)) {
      return null;
    }
    const box = Mesh.getBounds(m);
    if (!Collision3D.lineIntersectsBox(l, box)) {
      return null;
    }
    return linearIntersectMesh3D(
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
}
