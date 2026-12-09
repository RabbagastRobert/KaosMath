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
import type { ReadonlyOrientedCylinder } from "../../geometry/3d/OrientedCylinder.js";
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
import { Frustum } from "../../geometry/3d/Frustum.js";
import { OBB3D } from "../../geometry/3d/OBB3D.js";
import { OrientedCapsule3D } from "../../geometry/3d/OrientedCapsule3D.js";
import { OrientedCylinder } from "../../geometry/3d/OrientedCylinder.js";
import { Triangle3D } from "../../geometry/3d/Triangle3D.js";
import { TriangleMesh } from "../../geometry/3d/TriangleMesh.js";
import { Quat } from "../../linear/Quat.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  EPSILON,
  discardVec3,
  rayCylinderInterval,
  splitBezier3DHalf,
  bezier3DFlatnessSq,
  BEZIER_FLATNESS_SQ,
  BEZIER_MAX_DEPTH,
} from "./_helpers.js";
import { gjkIntersects3D } from "./gjk.js";
import { obbContainsPoint } from "./obb.js";
import { aabbContainsAABB, aabbIntersectsAABB } from "./primitives.js";

const scratchLocalOrig = /* @__PURE__ */ new Vec3();
const scratchLocalDir = /* @__PURE__ */ new Vec3();
const scratchAxis = /* @__PURE__ */ new Vec3();
const scratchInvQ = /* @__PURE__ */ new Quat();
const scratchUnitQ = /* @__PURE__ */ new Quat();
const scratchBoundsA = /* @__PURE__ */ new AABB3D();
const scratchBoundsB = /* @__PURE__ */ new AABB3D();
const scratchPt = /* @__PURE__ */ new Vec3();
const scratchTri = /* @__PURE__ */ new Triangle3D();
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

function getNormalizedQuat(q: ReadonlyOrientedCylinder["rotation"], out: Quat): Quat {
  const len = Math.hypot(q.x, q.y, q.z, q.w);
  if (len > 0) {
    const inv = 1 / len;
    return out.set(q.x * inv, q.y * inv, q.z * inv, q.w * inv);
  }
  return out.identity();
}

function linearOrientedCylinderInterval(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  cyl: ReadonlyOrientedCylinder,
): [number, number] | null {
  if (cyl.radius < 0 || cyl.height < 0) {
    return null;
  }
  getNormalizedQuat(cyl.rotation, scratchUnitQ);
  scratchInvQ.set(-scratchUnitQ.x, -scratchUnitQ.y, -scratchUnitQ.z, scratchUnitQ.w);

  scratchLocalOrig.set(ox - cyl.center.x, oy - cyl.center.y, oz - cyl.center.z);
  Quat.transformVec3(scratchInvQ, scratchLocalOrig, scratchLocalOrig);
  scratchLocalDir.set(dx, dy, dz);
  Quat.transformVec3(scratchInvQ, scratchLocalDir, scratchLocalDir);

  return rayCylinderInterval(
    scratchLocalOrig.x,
    scratchLocalOrig.y,
    scratchLocalOrig.z,
    scratchLocalDir.x,
    scratchLocalDir.y,
    scratchLocalDir.z,
    cyl.radius,
    cyl.height * 0.5,
  );
}

//////// Containment

/** Returns `true` if `p` is inside or on the boundary of `cyl` (`false` if empty). */
export function orientedCylinderContainsPoint(
  cyl: ReadonlyOrientedCylinder,
  p: ReadonlyVec3,
): boolean {
  return OrientedCylinder.containsPoint(cyl, p);
}

/** Returns `true` if sphere `s` is completely contained within `cyl`. */
export function orientedCylinderContainsSphere(
  cyl: ReadonlyOrientedCylinder,
  s: ReadonlySphere,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || s.radius < 0) {
    return false;
  }
  if (s.radius > cyl.radius || s.radius * 2 > cyl.height) {
    return false;
  }
  OrientedCylinder.getAxis(cyl, scratchAxis);
  const dx = s.center.x - cyl.center.x;
  const dy = s.center.y - cyl.center.y;
  const dz = s.center.z - cyl.center.z;
  const y = dx * scratchAxis.x + dy * scratchAxis.y + dz * scratchAxis.z;
  if (Math.abs(y) + s.radius > cyl.height * 0.5) {
    return false;
  }
  const rx = dx - y * scratchAxis.x;
  const ry = dy - y * scratchAxis.y;
  const rz = dz - y * scratchAxis.z;
  const maxR = cyl.radius - s.radius;
  return rx * rx + ry * ry + rz * rz <= maxR * maxR;
}

/** Returns `true` if box `c` is completely contained within `cyl`. */
export function orientedCylinderContainsAABB(
  cyl: ReadonlyOrientedCylinder,
  c: ReadonlyAABB3D,
): boolean {
  if (
    cyl.radius < 0 ||
    cyl.height < 0 ||
    c.max.x < c.min.x ||
    c.max.y < c.min.y ||
    c.max.z < c.min.z
  ) {
    return false;
  }
  const xs = [c.min.x, c.max.x];
  const ys = [c.min.y, c.max.y];
  const zs = [c.min.z, c.max.z];
  for (let ix = 0; ix < 2; ix++) {
    for (let iy = 0; iy < 2; iy++) {
      for (let iz = 0; iz < 2; iz++) {
        scratchPt.set(xs[ix], ys[iy], zs[iz]);
        if (!OrientedCylinder.containsPoint(cyl, scratchPt)) {
          return false;
        }
      }
    }
  }
  return true;
}

/** Returns `true` if segment `seg` is completely contained within `cyl`. */
export function orientedCylinderContainsSegment(
  cyl: ReadonlyOrientedCylinder,
  seg: ReadonlySegment3D,
): boolean {
  return (
    OrientedCylinder.containsPoint(cyl, seg.start) && OrientedCylinder.containsPoint(cyl, seg.end)
  );
}

/** Returns `true` if triangle `t` is completely contained within `cyl`. */
export function orientedCylinderContainsTriangle(
  cyl: ReadonlyOrientedCylinder,
  t: ReadonlyTriangle3D,
): boolean {
  return (
    OrientedCylinder.containsPoint(cyl, t.a) &&
    OrientedCylinder.containsPoint(cyl, t.b) &&
    OrientedCylinder.containsPoint(cyl, t.c)
  );
}

/** Returns `true` if `cyl` is completely contained within sphere `s`. */
export function sphereContainsOrientedCylinder(
  s: ReadonlySphere,
  cyl: ReadonlyOrientedCylinder,
): boolean {
  if (s.radius < 0 || cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  OrientedCylinder.getAxis(cyl, scratchAxis);
  const dx = cyl.center.x - s.center.x;
  const dy = cyl.center.y - s.center.y;
  const dz = cyl.center.z - s.center.z;
  const axial =
    Math.abs(dx * scratchAxis.x + dy * scratchAxis.y + dz * scratchAxis.z) + cyl.height * 0.5;
  const rx = dx - (dx * scratchAxis.x + dy * scratchAxis.y + dz * scratchAxis.z) * scratchAxis.x;
  const ry = dy - (dx * scratchAxis.x + dy * scratchAxis.y + dz * scratchAxis.z) * scratchAxis.y;
  const rz = dz - (dx * scratchAxis.x + dy * scratchAxis.y + dz * scratchAxis.z) * scratchAxis.z;
  const radial = Math.hypot(rx, ry, rz) + cyl.radius;
  return axial * axial + radial * radial <= s.radius * s.radius;
}

/** Returns `true` if `cyl` is completely contained within box `c`. */
export function aabbContainsOrientedCylinder(
  c: ReadonlyAABB3D,
  cyl: ReadonlyOrientedCylinder,
): boolean {
  if (
    cyl.radius < 0 ||
    cyl.height < 0 ||
    c.max.x < c.min.x ||
    c.max.y < c.min.y ||
    c.max.z < c.min.z
  ) {
    return false;
  }
  OrientedCylinder.getBounds(cyl, scratchBoundsA);
  return aabbContainsAABB(c, scratchBoundsA);
}

/** Returns `true` if `cyl` is completely contained within `obb`. */
export function obbContainsOrientedCylinder(
  obb: ReadonlyOBB3D,
  cyl: ReadonlyOrientedCylinder,
): boolean {
  if (
    cyl.radius < 0 ||
    cyl.height < 0 ||
    obb.halfExtents.x < 0 ||
    obb.halfExtents.y < 0 ||
    obb.halfExtents.z < 0
  ) {
    return false;
  }
  // Check extreme support along all 6 +/- OBB face normals
  const q = obb.rotation;
  const qLen = Math.hypot(q.x, q.y, q.z, q.w);
  const invQ = qLen > 0 ? 1 / qLen : 1;
  const qx = qLen > 0 ? q.x * invQ : 0;
  const qy = qLen > 0 ? q.y * invQ : 0;
  const qz = qLen > 0 ? q.z * invQ : 0;
  const qw = qLen > 0 ? q.w * invQ : 1;

  const axes: [number, number, number][] = [
    [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy + qw * qz), 2 * (qx * qz - qw * qy)],
    [2 * (qx * qy - qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz + qw * qx)],
    [2 * (qx * qz + qw * qy), 2 * (qy * qz - qw * qx), 1 - 2 * (qx * qx + qy * qy)],
  ];
  for (let i = 0; i < 3; i++) {
    const [ax, ay, az] = axes[i];
    scratchLocalDir.set(ax, ay, az);
    OrientedCylinder.getSupport(cyl, scratchLocalDir, scratchPt);
    if (!obbContainsPoint(obb, scratchPt)) return false;
    scratchLocalDir.set(-ax, -ay, -az);
    OrientedCylinder.getSupport(cyl, scratchLocalDir, scratchPt);
    if (!obbContainsPoint(obb, scratchPt)) return false;
  }
  return true;
}

/** Returns `true` if `cyl` is completely contained within frustum `f` (outward normals). */
export function frustumContainsOrientedCylinder(
  f: ReadonlyFrustum,
  cyl: ReadonlyOrientedCylinder,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  const planes = [f.left, f.right, f.bottom, f.top, f.near, f.far];
  for (let i = 0; i < 6; i++) {
    const pl = planes[i];
    if (pl.normal.x === 0 && pl.normal.y === 0 && pl.normal.z === 0) {
      continue;
    }
    // Farthest point of cylinder in outward normal direction must still be inside (<= 0)
    OrientedCylinder.getSupport(cyl, pl.normal, scratchPt);
    const d =
      pl.normal.x * scratchPt.x +
      pl.normal.y * scratchPt.y +
      pl.normal.z * scratchPt.z +
      pl.constant;
    if (d > 0) {
      return false;
    }
  }
  return true;
}

//////// Shape-vs-shape intersections

/** Returns `true` if `cyl` intersects sphere `s`. */
export function orientedCylinderIntersectsSphere(
  cyl: ReadonlyOrientedCylinder,
  s: ReadonlySphere,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || s.radius < 0) {
    return false;
  }
  return OrientedCylinder.distanceToPointSq(cyl, s.center) <= s.radius * s.radius;
}

/** Returns `true` if `cyl` intersects box `c`. */
export function orientedCylinderIntersectsAABB(
  cyl: ReadonlyOrientedCylinder,
  c: ReadonlyAABB3D,
): boolean {
  if (
    cyl.radius < 0 ||
    cyl.height < 0 ||
    c.max.x < c.min.x ||
    c.max.y < c.min.y ||
    c.max.z < c.min.z
  ) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => OrientedCylinder.getSupport(cyl, dir, out),
    (dir, out) => AABB3D.getSupport(c, dir, out),
  );
}

/** Returns `true` if `cyl` intersects `obb`. */
export function orientedCylinderIntersectsOBB(
  cyl: ReadonlyOrientedCylinder,
  obb: ReadonlyOBB3D,
): boolean {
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
    (dir, out) => OrientedCylinder.getSupport(cyl, dir, out),
    (dir, out) => OBB3D.getSupport(obb, dir, out),
  );
}

/** Returns `true` if `cyl` intersects `cap`. */
export function orientedCylinderIntersectsCapsule(
  cyl: ReadonlyOrientedCylinder,
  cap: ReadonlyCapsule3D,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || cap.radius < 0) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => OrientedCylinder.getSupport(cyl, dir, out),
    (dir, out) => Capsule3D.getSupport(cap, dir, out),
  );
}

/** Returns `true` if `cyl` intersects `cap`. */
export function orientedCylinderIntersectsOrientedCapsule(
  cyl: ReadonlyOrientedCylinder,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || OrientedCapsule3D.isEmpty(cap)) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => OrientedCylinder.getSupport(cyl, dir, out),
    (dir, out) => OrientedCapsule3D.getSupport(cap, dir, out),
  );
}

/** Returns `true` if `oc` intersects axis-aligned `cyl`. */
export function orientedCylinderIntersectsCylinder(
  oc: ReadonlyOrientedCylinder,
  cyl: ReadonlyCylinder,
): boolean {
  if (oc.radius < 0 || oc.height < 0 || cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => OrientedCylinder.getSupport(oc, dir, out),
    (dir, out) => Cylinder.getSupport(cyl, dir, out),
  );
}

/** Returns `true` if `a` intersects `b`. */
export function orientedCylinderIntersectsOrientedCylinder(
  a: ReadonlyOrientedCylinder,
  b: ReadonlyOrientedCylinder,
): boolean {
  if (a.radius < 0 || a.height < 0 || b.radius < 0 || b.height < 0) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => OrientedCylinder.getSupport(a, dir, out),
    (dir, out) => OrientedCylinder.getSupport(b, dir, out),
  );
}

/** Returns `true` if `cyl` intersects `cone`. */
export function orientedCylinderIntersectsCone(
  cyl: ReadonlyOrientedCylinder,
  cone: ReadonlyCone,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || Cone.isEmpty(cone)) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => OrientedCylinder.getSupport(cyl, dir, out),
    (dir, out) => Cone.getSupport(cone, dir, out),
  );
}

/** Returns `true` if `cyl` intersects plane `p`. */
export function orientedCylinderIntersectsPlane(
  cyl: ReadonlyOrientedCylinder,
  p: ReadonlyPlane,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (nLen === 0) {
    return false;
  }
  OrientedCylinder.getSupport(cyl, p.normal, scratchPt);
  const maxD =
    p.normal.x * scratchPt.x + p.normal.y * scratchPt.y + p.normal.z * scratchPt.z + p.constant;
  if (maxD < -EPSILON * nLen) {
    return false;
  }
  scratchLocalDir.set(-p.normal.x, -p.normal.y, -p.normal.z);
  OrientedCylinder.getSupport(cyl, scratchLocalDir, scratchPt);
  const minD =
    p.normal.x * scratchPt.x + p.normal.y * scratchPt.y + p.normal.z * scratchPt.z + p.constant;
  return minD <= EPSILON * nLen;
}

/** Returns `true` if `cyl` intersects frustum `f` (exact GJK with 6-plane fast reject). */
export function orientedCylinderIntersectsFrustum(
  cyl: ReadonlyOrientedCylinder,
  f: ReadonlyFrustum,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  // 6-plane fast reject (outward normals: if farthest point in -normal is still > 0, completely outside)
  const planes = [f.left, f.right, f.bottom, f.top, f.near, f.far];
  for (let i = 0; i < 6; i++) {
    const pl = planes[i];
    if (pl.normal.x === 0 && pl.normal.y === 0 && pl.normal.z === 0) {
      continue;
    }
    scratchLocalDir.set(-pl.normal.x, -pl.normal.y, -pl.normal.z);
    OrientedCylinder.getSupport(cyl, scratchLocalDir, scratchPt);
    const d =
      pl.normal.x * scratchPt.x +
      pl.normal.y * scratchPt.y +
      pl.normal.z * scratchPt.z +
      pl.constant;
    if (d > 0) {
      return false;
    }
  }
  // Exact GJK against frustum corners
  OrientedCylinder.getBounds(cyl, scratchBoundsA);
  let corners: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] | null;
  if (!Frustum.hasInfiniteFar(f)) {
    corners = Frustum.getCorners(f, undefined, scratchFrustumCorners);
  } else {
    const nn = f.near.normal;
    const nLen = Math.hypot(nn.x, nn.y, nn.z);
    if (nLen === 0) return false;
    const fx = nn.x >= 0 ? scratchBoundsA.min.x : scratchBoundsA.max.x;
    const fy = nn.y >= 0 ? scratchBoundsA.min.y : scratchBoundsA.max.y;
    const fz = nn.z >= 0 ? scratchBoundsA.min.z : scratchBoundsA.max.z;
    const depth = -(nn.x * fx + nn.y * fy + nn.z * fz + f.near.constant) / nLen;
    if (!(depth >= 0)) return false;
    corners = Frustum.getCorners(f, depth + 1, scratchFrustumCorners);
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
    (dir, out) => OrientedCylinder.getSupport(cyl, dir, out),
  );
}

/** Returns `true` if frustum `f` intersects `cyl` (exact GJK with 6-plane fast reject). */
export function frustumIntersectsOrientedCylinder(
  f: ReadonlyFrustum,
  cyl: ReadonlyOrientedCylinder,
): boolean {
  return orientedCylinderIntersectsFrustum(cyl, f);
}

/** Returns `true` if `cyl` intersects triangle `t`. */
export function orientedCylinderIntersectsTriangle(
  cyl: ReadonlyOrientedCylinder,
  t: ReadonlyTriangle3D,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => OrientedCylinder.getSupport(cyl, dir, out),
    (dir, out) => Triangle3D.getSupport(t, dir, out),
  );
}

/** Returns `true` if `cyl` intersects segment `seg`. */
export function orientedCylinderIntersectsSegment(
  cyl: ReadonlyOrientedCylinder,
  seg: ReadonlySegment3D,
): boolean {
  return segmentIntersectOrientedCylinder(seg, cyl, discardVec3) !== null;
}

/** Returns `true` if `cyl` intersects ray `ray`. */
export function orientedCylinderIntersectsRay(
  cyl: ReadonlyOrientedCylinder,
  ray: ReadonlyRay3D,
): boolean {
  return rayIntersectOrientedCylinder(ray, cyl, discardVec3) !== null;
}

/** Returns `true` if `cyl` intersects infinite line `l`. */
export function orientedCylinderIntersectsLine(
  cyl: ReadonlyOrientedCylinder,
  l: ReadonlyLine3D,
): boolean {
  return lineIntersectOrientedCylinder(l, cyl, discardVec3) !== null;
}

/** Returns `true` if `ray` intersects `cyl`. */
export function rayIntersectsOrientedCylinder(
  ray: ReadonlyRay3D,
  cyl: ReadonlyOrientedCylinder,
): boolean {
  return rayIntersectOrientedCylinder(ray, cyl, discardVec3) !== null;
}

/** Returns `true` if `seg` intersects `cyl`. */
export function segmentIntersectsOrientedCylinder(
  seg: ReadonlySegment3D,
  cyl: ReadonlyOrientedCylinder,
): boolean {
  return segmentIntersectOrientedCylinder(seg, cyl, discardVec3) !== null;
}

/** Returns `true` if `l` intersects `cyl`. */
export function lineIntersectsOrientedCylinder(
  l: ReadonlyLine3D,
  cyl: ReadonlyOrientedCylinder,
): boolean {
  return lineIntersectOrientedCylinder(l, cyl, discardVec3) !== null;
}

/** Computes the first hit point of `ray` against `cyl` into `out`, or `null` if no hit. */
export function rayIntersectOrientedCylinder(
  ray: ReadonlyRay3D,
  cyl: ReadonlyOrientedCylinder,
  out = new Vec3(),
): Vec3 | null {
  if (cyl.radius < 0 || cyl.height < 0) {
    return null;
  }
  if (OrientedCylinder.containsPoint(cyl, ray.origin)) {
    return out.set(ray.origin.x, ray.origin.y, ray.origin.z);
  }
  const interval = linearOrientedCylinderInterval(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    cyl,
  );
  if (!interval || interval[1] < 0) {
    return null;
  }
  const t = interval[0] >= 0 ? interval[0] : 0;
  return out.set(
    ray.origin.x + ray.direction.x * t,
    ray.origin.y + ray.direction.y * t,
    ray.origin.z + ray.direction.z * t,
  );
}

/** Computes the first hit point of segment `seg` against `cyl` into `out`, or `null` if no hit. */
export function segmentIntersectOrientedCylinder(
  seg: ReadonlySegment3D,
  cyl: ReadonlyOrientedCylinder,
  out = new Vec3(),
): Vec3 | null {
  if (cyl.radius < 0 || cyl.height < 0) {
    return null;
  }
  if (OrientedCylinder.containsPoint(cyl, seg.start)) {
    return out.set(seg.start.x, seg.start.y, seg.start.z);
  }
  const dx = seg.end.x - seg.start.x;
  const dy = seg.end.y - seg.start.y;
  const dz = seg.end.z - seg.start.z;
  const interval = linearOrientedCylinderInterval(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    dx,
    dy,
    dz,
    cyl,
  );
  if (!interval || interval[1] < 0 || interval[0] > 1) {
    return null;
  }
  const t = interval[0] >= 0 ? interval[0] : 0;
  return out.set(seg.start.x + dx * t, seg.start.y + dy * t, seg.start.z + dz * t);
}

/** Computes the first hit point of infinite line `l` against `cyl` into `out`, or `null` if no hit. */
export function lineIntersectOrientedCylinder(
  l: ReadonlyLine3D,
  cyl: ReadonlyOrientedCylinder,
  out = new Vec3(),
): Vec3 | null {
  if (cyl.radius < 0 || cyl.height < 0) {
    return null;
  }
  const interval = linearOrientedCylinderInterval(
    l.origin.x,
    l.origin.y,
    l.origin.z,
    l.direction.x,
    l.direction.y,
    l.direction.z,
    cyl,
  );
  if (!interval) {
    return null;
  }
  const t = interval[0];
  return out.set(
    l.origin.x + l.direction.x * t,
    l.origin.y + l.direction.y * t,
    l.origin.z + l.direction.z * t,
  );
}

function bezierIntersectsOrientedCylinderRec(
  b: ReadonlyBezier3D,
  cyl: ReadonlyOrientedCylinder,
  cylBounds: ReadonlyAABB3D,
  depth: number,
): boolean {
  const minX = Math.min(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
  const minY = Math.min(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
  const minZ = Math.min(b.p0.z, b.p1.z, b.p2.z, b.p3.z);
  const maxX = Math.max(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
  const maxY = Math.max(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
  const maxZ = Math.max(b.p0.z, b.p1.z, b.p2.z, b.p3.z);
  scratchBoundsB.min.set(minX, minY, minZ);
  scratchBoundsB.max.set(maxX, maxY, maxZ);
  if (!aabbIntersectsAABB(scratchBoundsB, cylBounds)) {
    return false;
  }
  if (OrientedCylinder.containsPoint(cyl, b.p0) || OrientedCylinder.containsPoint(cyl, b.p3)) {
    return true;
  }
  if (depth >= BEZIER_MAX_DEPTH || bezier3DFlatnessSq(b) <= BEZIER_FLATNESS_SQ) {
    return segmentIntersectsOrientedCylinder({ start: b.p0, end: b.p3 }, cyl);
  }
  const [left, right] = splitBezier3DHalf(b);
  return (
    bezierIntersectsOrientedCylinderRec(left, cyl, cylBounds, depth + 1) ||
    bezierIntersectsOrientedCylinderRec(right, cyl, cylBounds, depth + 1)
  );
}

/** Returns `true` if `cyl` intersects cubic Bézier curve `b`. */
export function orientedCylinderIntersectsBezier(
  cyl: ReadonlyOrientedCylinder,
  b: ReadonlyBezier3D,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  OrientedCylinder.getBounds(cyl, scratchBoundsA);
  return bezierIntersectsOrientedCylinderRec(b, cyl, scratchBoundsA, 0);
}

/** Returns `true` if `cyl` intersects `ConvexMesh` `m`. */
export function orientedCylinderIntersectsConvexMesh(
  cyl: ReadonlyOrientedCylinder,
  m: ReadonlyConvexMesh,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || ConvexMesh.isEmpty(m)) {
    return false;
  }
  return gjkIntersects3D(
    (dir, out) => OrientedCylinder.getSupport(cyl, dir, out),
    (dir, out) => ConvexMesh.getSupport(m, dir, out),
  );
}

/** Returns `true` if `cyl` intersects `TriangleMesh` `m`. */
export function orientedCylinderIntersectsTriangleMesh(
  cyl: ReadonlyOrientedCylinder,
  m: ReadonlyTriangleMesh,
): boolean {
  if (cyl.radius < 0 || cyl.height < 0 || TriangleMesh.isEmpty(m)) {
    return false;
  }
  OrientedCylinder.getBounds(cyl, scratchBoundsA);
  TriangleMesh.getBounds(m, scratchBoundsB);
  if (!aabbIntersectsAABB(scratchBoundsA, scratchBoundsB)) {
    return false;
  }
  if (TriangleMesh.containsPoint(m, cyl.center)) {
    return true;
  }
  const triCount = TriangleMesh.triangleCount(m);
  for (let i = 0; i < triCount; i++) {
    TriangleMesh.getTriangle(m, i, scratchTri);
    if (orientedCylinderIntersectsTriangle(cyl, scratchTri)) {
      return true;
    }
  }
  return false;
}
