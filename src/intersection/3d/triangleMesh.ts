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
  getMeshComponentRepresentatives,
  linearIntersectMesh3D,
  orientedCapsule3DToCapsule,
} from "./_helpers.js";
import { gjkIntersects3DRaw, pointCloudSupport3D } from "./gjk.js";
import { lineIntersectsAABB } from "./line.js";
import { obbContainsPoint, obbIntersectsTriangle } from "./obb.js";
import { orientedCapsuleContainsPoint } from "./orientedCapsule.js";
import {
  aabbContainsPoint,
  aabbIntersectsAABB,
  cylinderContainsPoint,
  planeIntersectsTriangle,
  rayIntersectsAABB,
  segmentIntersectsAABB,
  sphereContainsPoint,
  sphereIntersectsAABB,
  triangleIntersectsAABB,
} from "./primitives.js";
import { capsuleContainsPoint, coneContainsPoint, frustumContainsPoint } from "./shapes.js";

const scratchBoxA = /* @__PURE__ */ new AABB3D();
const scratchBoxB = /* @__PURE__ */ new AABB3D();
const scratchTriA = /* @__PURE__ */ new Triangle3D();
const scratchTriB = /* @__PURE__ */ new Triangle3D();
const scratchPt = /* @__PURE__ */ new Vec3();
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

/** Returns `true` if `p` is inside or on the surface of mesh `m`. */
export function triangleMeshContainsPoint(m: ReadonlyTriangleMesh, p: ReadonlyVec3): boolean {
  return TriangleMesh.containsPoint(m, p);
}

/** Returns `true` if all vertices of mesh `m` are inside box `c`. */
export function aabbContainsTriangleMesh(c: ReadonlyAABB3D, m: ReadonlyTriangleMesh): boolean {
  if (TriangleMesh.isEmpty(m) || c.min.x > c.max.x || c.min.y > c.max.y || c.min.z > c.max.z) {
    return false;
  }
  const pos = m.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const pt = { x: 0, y: 0, z: 0 };
  for (let i = 0; i < len; i += 3) {
    pt.x = pos[i];
    pt.y = pos[i + 1];
    pt.z = pos[i + 2];
    if (!aabbContainsPoint(c, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if all vertices of mesh `m` are inside sphere `s`. */
export function sphereContainsTriangleMesh(s: ReadonlySphere, m: ReadonlyTriangleMesh): boolean {
  if (TriangleMesh.isEmpty(m) || s.radius < 0) {
    return false;
  }
  const pos = m.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const pt = { x: 0, y: 0, z: 0 };
  for (let i = 0; i < len; i += 3) {
    pt.x = pos[i];
    pt.y = pos[i + 1];
    pt.z = pos[i + 2];
    if (!sphereContainsPoint(s, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if all vertices of mesh `m` are inside `obb`. */
export function obbContainsTriangleMesh(obb: ReadonlyOBB3D, m: ReadonlyTriangleMesh): boolean {
  if (
    TriangleMesh.isEmpty(m) ||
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
    if (!obbContainsPoint(obb, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if all vertices of mesh `m` are inside frustum `f`. */
export function frustumContainsTriangleMesh(f: ReadonlyFrustum, m: ReadonlyTriangleMesh): boolean {
  if (TriangleMesh.isEmpty(m)) {
    return false;
  }
  const pos = m.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const pt = { x: 0, y: 0, z: 0 };
  for (let i = 0; i < len; i += 3) {
    pt.x = pos[i];
    pt.y = pos[i + 1];
    pt.z = pos[i + 2];
    if (!frustumContainsPoint(f, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if all vertices of mesh `m` are inside capsule `cap`. */
export function capsuleContainsTriangleMesh(
  cap: ReadonlyCapsule3D,
  m: ReadonlyTriangleMesh,
): boolean {
  if (TriangleMesh.isEmpty(m) || cap.radius < 0) {
    return false;
  }
  const pos = m.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const pt = { x: 0, y: 0, z: 0 };
  for (let i = 0; i < len; i += 3) {
    pt.x = pos[i];
    pt.y = pos[i + 1];
    pt.z = pos[i + 2];
    if (!capsuleContainsPoint(cap, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if all vertices of mesh `m` are inside oriented capsule `cap`. */
export function orientedCapsuleContainsTriangleMesh(
  cap: ReadonlyOrientedCapsule3D,
  m: ReadonlyTriangleMesh,
): boolean {
  if (TriangleMesh.isEmpty(m) || cap.radius < 0 || cap.halfHeight < 0) {
    return false;
  }
  const pos = m.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const pt = { x: 0, y: 0, z: 0 };
  for (let i = 0; i < len; i += 3) {
    pt.x = pos[i];
    pt.y = pos[i + 1];
    pt.z = pos[i + 2];
    if (!orientedCapsuleContainsPoint(cap, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if all vertices of mesh `m` are inside cylinder `cyl`. */
export function cylinderContainsTriangleMesh(
  cyl: ReadonlyCylinder,
  m: ReadonlyTriangleMesh,
): boolean {
  if (TriangleMesh.isEmpty(m) || cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  const pos = m.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const pt = { x: 0, y: 0, z: 0 };
  for (let i = 0; i < len; i += 3) {
    pt.x = pos[i];
    pt.y = pos[i + 1];
    pt.z = pos[i + 2];
    if (!cylinderContainsPoint(cyl, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if all vertices of mesh `m` are inside cone `cone`. */
export function coneContainsTriangleMesh(cone: ReadonlyCone, m: ReadonlyTriangleMesh): boolean {
  if (TriangleMesh.isEmpty(m) || cone.radius < 0 || cone.height < 0) {
    return false;
  }
  const pos = m.positions;
  const len = Math.floor(pos.length / 3) * 3;
  const pt = { x: 0, y: 0, z: 0 };
  for (let i = 0; i < len; i += 3) {
    pt.x = pos[i];
    pt.y = pos[i + 1];
    pt.z = pos[i + 2];
    if (!coneContainsPoint(cone, pt)) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if mesh `m` and sphere `s` intersect or touch. */
export function triangleMeshIntersectsSphere(m: ReadonlyTriangleMesh, s: ReadonlySphere): boolean {
  if (TriangleMesh.isEmpty(m) || s.radius < 0) {
    return false;
  }
  const boxA = TriangleMesh.getBounds(m, scratchBoxA);
  if (!sphereIntersectsAABB(s, boxA)) {
    return false;
  }
  return TriangleMesh.distanceToPoint(m, s.center) <= s.radius + GJK_EPS;
}

/** Returns `true` if mesh `m` and axis-aligned box `c` intersect or touch. */
export function triangleMeshIntersectsAABB(m: ReadonlyTriangleMesh, c: ReadonlyAABB3D): boolean {
  if (TriangleMesh.isEmpty(m) || c.min.x > c.max.x || c.min.y > c.max.y || c.min.z > c.max.z) {
    return false;
  }
  const boxA = TriangleMesh.getBounds(m, scratchBoxA);
  if (!aabbIntersectsAABB(boxA, c)) {
    return false;
  }
  if (m.bvh && !m.bvh.isEmpty()) {
    let hit = false;
    m.bvh.queryAABB(c, (i) => {
      TriangleMesh.getTriangle(m, i, scratchTriA);
      if (triangleIntersectsAABB(scratchTriA, c)) {
        hit = true;
        return false;
      }
      return true;
    });
    if (hit) {
      return true;
    }
    return TriangleMesh.containsPoint(m, c.min);
  }
  const triCount = Math.floor(m.indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    TriangleMesh.getTriangle(m, i, scratchTriA);
    if (triangleIntersectsAABB(scratchTriA, c)) {
      return true;
    }
  }
  return TriangleMesh.containsPoint(m, c.min);
}

/** Returns `true` if mesh `m` and `obb` intersect or touch. */
export function triangleMeshIntersectsOBB(m: ReadonlyTriangleMesh, obb: ReadonlyOBB3D): boolean {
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
  if (m.bvh && !m.bvh.isEmpty()) {
    let hit = false;
    m.bvh.queryAABB(boxB, (i) => {
      TriangleMesh.getTriangle(m, i, scratchTriA);
      if (obbIntersectsTriangle(obb, scratchTriA)) {
        hit = true;
        return false;
      }
      return true;
    });
    if (hit) {
      return true;
    }
    return TriangleMesh.containsPoint(m, obb.center);
  }
  const triCount = Math.floor(m.indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    TriangleMesh.getTriangle(m, i, scratchTriA);
    if (obbIntersectsTriangle(obb, scratchTriA)) {
      return true;
    }
  }
  return TriangleMesh.containsPoint(m, obb.center);
}

/** Returns `true` if any triangle of mesh `m` intersects or touches plane `p`. */
export function triangleMeshIntersectsPlane(m: ReadonlyTriangleMesh, p: ReadonlyPlane): boolean {
  if (TriangleMesh.isEmpty(m)) {
    return false;
  }
  if (m.bvh && !m.bvh.isEmpty()) {
    const nx = p.normal.x;
    const ny = p.normal.y;
    const nz = p.normal.z;
    const c = p.constant;
    let hit = false;
    m.bvh.queryBounds(
      (minX, minY, minZ, maxX, maxY, maxZ) => {
        const pMinX = nx >= 0 ? minX : maxX;
        const pMinY = ny >= 0 ? minY : maxY;
        const pMinZ = nz >= 0 ? minZ : maxZ;
        const pMaxX = nx >= 0 ? maxX : minX;
        const pMaxY = ny >= 0 ? maxY : minY;
        const pMaxZ = nz >= 0 ? maxZ : minZ;
        const dMin = nx * pMinX + ny * pMinY + nz * pMinZ + c;
        const dMax = nx * pMaxX + ny * pMaxY + nz * pMaxZ + c;
        return dMin <= GJK_EPS && dMax >= -GJK_EPS;
      },
      (i) => {
        TriangleMesh.getTriangle(m, i, scratchTriA);
        if (planeIntersectsTriangle(p, scratchTriA)) {
          hit = true;
          return false;
        }
        return true;
      },
    );
    return hit;
  }
  const triCount = Math.floor(m.indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    TriangleMesh.getTriangle(m, i, scratchTriA);
    if (planeIntersectsTriangle(p, scratchTriA)) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if mesh `m` and triangle `tri` intersect or touch. */
export function triangleMeshIntersectsTriangle(
  m: ReadonlyTriangleMesh,
  tri: ReadonlyTriangle3D,
): boolean {
  if (TriangleMesh.isEmpty(m)) {
    return false;
  }
  if (m.bvh && !m.bvh.isEmpty()) {
    const triBox = Triangle3D.getBounds(tri, scratchBoxB);
    let hit = false;
    m.bvh.queryAABB(triBox, (i) => {
      TriangleMesh.getTriangle(m, i, scratchTriA);
      if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, tri, Triangle3D.getSupport)) {
        hit = true;
        return false;
      }
      return true;
    });
    if (hit) {
      return true;
    }
    return TriangleMesh.containsPoint(m, tri.a);
  }
  const triCount = Math.floor(m.indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    TriangleMesh.getTriangle(m, i, scratchTriA);
    if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, tri, Triangle3D.getSupport)) {
      return true;
    }
  }
  return TriangleMesh.containsPoint(m, tri.a);
}

/** Returns `true` if mesh `m` and segment `seg` intersect or touch. */
export function triangleMeshIntersectsSegment(
  m: ReadonlyTriangleMesh,
  seg: ReadonlySegment3D,
): boolean {
  if (TriangleMesh.isEmpty(m)) {
    return false;
  }
  if (segmentIntersectTriangleMesh(seg, m, discardVec3) !== null) {
    return true;
  }
  return TriangleMesh.containsPoint(m, seg.start);
}

/** Returns `true` if mesh `m` and capsule `cap` intersect or touch. */
export function triangleMeshIntersectsCapsule(
  m: ReadonlyTriangleMesh,
  cap: ReadonlyCapsule3D,
): boolean {
  if (TriangleMesh.isEmpty(m) || cap.radius < 0) {
    return false;
  }
  if (m.bvh && !m.bvh.isEmpty()) {
    const capBox = Capsule3D.getBounds(cap, scratchBoxB);
    let hit = false;
    m.bvh.queryAABB(capBox, (i) => {
      TriangleMesh.getTriangle(m, i, scratchTriA);
      if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, cap, Capsule3D.getSupport)) {
        hit = true;
        return false;
      }
      return true;
    });
    if (hit) {
      return true;
    }
    return TriangleMesh.containsPoint(m, cap.start);
  }
  const triCount = Math.floor(m.indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    TriangleMesh.getTriangle(m, i, scratchTriA);
    if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, cap, Capsule3D.getSupport)) {
      return true;
    }
  }
  return TriangleMesh.containsPoint(m, cap.start);
}

/** Returns `true` if mesh `m` and oriented capsule `cap` intersect or touch. */
export function triangleMeshIntersectsOrientedCapsule(
  m: ReadonlyTriangleMesh,
  cap: ReadonlyOrientedCapsule3D,
): boolean {
  if (TriangleMesh.isEmpty(m) || cap.radius < 0 || cap.halfHeight < 0) {
    return false;
  }
  return triangleMeshIntersectsCapsule(m, orientedCapsule3DToCapsule(cap));
}

/** Returns `true` if mesh `m` and cylinder `cyl` intersect or touch. */
export function triangleMeshIntersectsCylinder(
  m: ReadonlyTriangleMesh,
  cyl: ReadonlyCylinder,
): boolean {
  if (TriangleMesh.isEmpty(m) || cyl.radius < 0 || cyl.height < 0) {
    return false;
  }
  if (m.bvh && !m.bvh.isEmpty()) {
    const cylBox = Cylinder.getBounds(cyl, scratchBoxB);
    let hit = false;
    m.bvh.queryAABB(cylBox, (i) => {
      TriangleMesh.getTriangle(m, i, scratchTriA);
      if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, cyl, Cylinder.getSupport)) {
        hit = true;
        return false;
      }
      return true;
    });
    if (hit) {
      return true;
    }
    return TriangleMesh.containsPoint(m, cyl.center);
  }
  const triCount = Math.floor(m.indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    TriangleMesh.getTriangle(m, i, scratchTriA);
    if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, cyl, Cylinder.getSupport)) {
      return true;
    }
  }
  return TriangleMesh.containsPoint(m, cyl.center);
}

/** Returns `true` if mesh `m` and cone `cone` intersect or touch. */
export function triangleMeshIntersectsCone(m: ReadonlyTriangleMesh, cone: ReadonlyCone): boolean {
  if (TriangleMesh.isEmpty(m) || cone.radius < 0 || cone.height < 0) {
    return false;
  }
  if (m.bvh && !m.bvh.isEmpty()) {
    const coneBox = Cone.getBounds(cone, scratchBoxB);
    let hit = false;
    m.bvh.queryAABB(coneBox, (i) => {
      TriangleMesh.getTriangle(m, i, scratchTriA);
      if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, cone, Cone.getSupport)) {
        hit = true;
        return false;
      }
      return true;
    });
    if (hit) {
      return true;
    }
    return TriangleMesh.containsPoint(m, cone.apex);
  }
  const triCount = Math.floor(m.indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    TriangleMesh.getTriangle(m, i, scratchTriA);
    if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, cone, Cone.getSupport)) {
      return true;
    }
  }
  return TriangleMesh.containsPoint(m, cone.apex);
}

/** Returns `true` if mesh `m` and frustum `f` intersect or touch. */
export function triangleMeshIntersectsFrustum(
  m: ReadonlyTriangleMesh,
  f: ReadonlyFrustum,
): boolean {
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
  if (m.bvh && !m.bvh.isEmpty()) {
    let hit = false;
    m.bvh.queryFrustum(f, (i) => {
      TriangleMesh.getTriangle(m, i, scratchTriA);
      if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, corners, pointCloudSupport3D)) {
        hit = true;
        return false;
      }
      return true;
    });
    if (hit) {
      return true;
    }
    return TriangleMesh.containsPoint(m, corners[0]);
  }
  const triCount = Math.floor(m.indices.length / 3);
  for (let i = 0; i < triCount; i++) {
    TriangleMesh.getTriangle(m, i, scratchTriA);
    if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, corners, pointCloudSupport3D)) {
      return true;
    }
  }
  return TriangleMesh.containsPoint(m, corners[0]);
}

/** Returns `true` if general mesh `m` and convex mesh `cm` intersect or touch. */
export function triangleMeshIntersectsConvexMesh(
  m: ReadonlyTriangleMesh,
  cm: ReadonlyConvexMesh,
): boolean {
  if (TriangleMesh.isEmpty(m) || TriangleMesh.isEmpty(cm)) {
    return false;
  }
  const boxA = TriangleMesh.getBounds(m, scratchBoxA);
  const boxB = TriangleMesh.getBounds(cm, scratchBoxB);
  if (!aabbIntersectsAABB(boxA, boxB)) {
    return false;
  }
  if (m.bvh && !m.bvh.isEmpty()) {
    let hit = false;
    m.bvh.queryAABB(boxB, (i) => {
      TriangleMesh.getTriangle(m, i, scratchTriA);
      if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, cm, ConvexMesh.getSupport)) {
        hit = true;
        return false;
      }
      return true;
    });
    if (hit) {
      return true;
    }
  } else {
    const triCount = Math.floor(m.indices.length / 3);
    for (let i = 0; i < triCount; i++) {
      TriangleMesh.getTriangle(m, i, scratchTriA);
      if (gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, cm, ConvexMesh.getSupport)) {
        return true;
      }
    }
  }
  // Check full enclosure in both directions (cm inside m, or any component of m inside cm)
  TriangleMesh.getVertex(cm, cm.indices[0], scratchPt);
  if (TriangleMesh.containsPoint(m, scratchPt)) {
    return true;
  }
  const repsM = getMeshComponentRepresentatives(m);
  for (let i = 0; i < repsM.length; i++) {
    TriangleMesh.getVertex(m, repsM[i], scratchPt);
    if (ConvexMesh.containsPoint(cm, scratchPt)) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if general meshes `a` and `b` intersect or touch. */
export function triangleMeshIntersectsTriangleMesh(
  a: ReadonlyTriangleMesh,
  b: ReadonlyTriangleMesh,
): boolean {
  if (TriangleMesh.isEmpty(a) || TriangleMesh.isEmpty(b)) {
    return false;
  }
  const boxA = TriangleMesh.getBounds(a, scratchBoxA);
  const boxB = TriangleMesh.getBounds(b, scratchBoxB);
  if (!aabbIntersectsAABB(boxA, boxB)) {
    return false;
  }
  const hasBvhA = Boolean(a.bvh && !a.bvh.isEmpty());
  const hasBvhB = Boolean(b.bvh && !b.bvh.isEmpty());
  if (hasBvhA && hasBvhB) {
    let hit = false;
    a.bvh!.queryBVH(b.bvh!, (i, j) => {
      TriangleMesh.getTriangle(a, i, scratchTriA);
      TriangleMesh.getTriangle(b, j, scratchTriB);
      if (
        gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, scratchTriB, Triangle3D.getSupport)
      ) {
        hit = true;
        return false;
      }
      return true;
    });
    if (hit) {
      return true;
    }
  } else if (hasBvhA) {
    const triCountB = Math.floor(b.indices.length / 3);
    let hit = false;
    for (let j = 0; j < triCountB; j++) {
      TriangleMesh.getTriangle(b, j, scratchTriB);
      Triangle3D.getBounds(scratchTriB, scratchBoxB);
      a.bvh!.queryAABB(scratchBoxB, (i) => {
        TriangleMesh.getTriangle(a, i, scratchTriA);
        if (
          gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, scratchTriB, Triangle3D.getSupport)
        ) {
          hit = true;
          return false;
        }
        return true;
      });
      if (hit) {
        return true;
      }
    }
  } else if (hasBvhB) {
    const triCountA = Math.floor(a.indices.length / 3);
    let hit = false;
    for (let i = 0; i < triCountA; i++) {
      TriangleMesh.getTriangle(a, i, scratchTriA);
      Triangle3D.getBounds(scratchTriA, scratchBoxA);
      b.bvh!.queryAABB(scratchBoxA, (j) => {
        TriangleMesh.getTriangle(b, j, scratchTriB);
        if (
          gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, scratchTriB, Triangle3D.getSupport)
        ) {
          hit = true;
          return false;
        }
        return true;
      });
      if (hit) {
        return true;
      }
    }
  } else {
    const triCountA = Math.floor(a.indices.length / 3);
    const triCountB = Math.floor(b.indices.length / 3);
    for (let i = 0; i < triCountA; i++) {
      TriangleMesh.getTriangle(a, i, scratchTriA);
      for (let j = 0; j < triCountB; j++) {
        TriangleMesh.getTriangle(b, j, scratchTriB);
        if (
          gjkIntersects3DRaw(scratchTriA, Triangle3D.getSupport, scratchTriB, Triangle3D.getSupport)
        ) {
          return true;
        }
      }
    }
  }
  // Check enclosure per connected component in both directions
  const repsB = getMeshComponentRepresentatives(b);
  for (let i = 0; i < repsB.length; i++) {
    TriangleMesh.getVertex(b, repsB[i], scratchPt);
    if (TriangleMesh.containsPoint(a, scratchPt)) {
      return true;
    }
  }
  const repsA = getMeshComponentRepresentatives(a);
  for (let i = 0; i < repsA.length; i++) {
    TriangleMesh.getVertex(a, repsA[i], scratchPt);
    if (TriangleMesh.containsPoint(b, scratchPt)) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if `ray` intersects any triangle of mesh `m`. */
export function rayIntersectsTriangleMesh(ray: ReadonlyRay3D, m: ReadonlyTriangleMesh): boolean {
  return rayIntersectTriangleMesh(ray, m, discardVec3) !== null;
}

/** Returns `true` if segment `seg` intersects or lies inside mesh `m`. */
export function segmentIntersectsTriangleMesh(
  seg: ReadonlySegment3D,
  m: ReadonlyTriangleMesh,
): boolean {
  return triangleMeshIntersectsSegment(m, seg);
}

/** Returns `true` if infinite line `l` intersects any triangle of mesh `m`. */
export function lineIntersectsTriangleMesh(l: ReadonlyLine3D, m: ReadonlyTriangleMesh): boolean {
  return lineIntersectTriangleMesh(l, m, discardVec3) !== null;
}

/**
 * Computes the closest surface intersection point along `ray` against the triangles of mesh `m`
 * into `out`, or `null` if disjoint.
 *
 * Treats `TriangleMesh` as a triangle surface (open or closed) rather than a solid volume,
 * avoiding false `t = 0` hits on open/non-watertight meshes.
 */
export function rayIntersectTriangleMesh(
  ray: ReadonlyRay3D,
  m: ReadonlyTriangleMesh,
  out = new Vec3(),
): Vec3 | null {
  if (TriangleMesh.isEmpty(m)) {
    return null;
  }
  const box = TriangleMesh.getBounds(m, scratchBoxA);
  if (!rayIntersectsAABB(ray, box)) {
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
 * Computes the closest surface intersection point along segment `seg` against the triangles of
 * mesh `m` into `out`, or `null` if disjoint.
 *
 * Treats `TriangleMesh` as a triangle surface (open or closed) rather than a solid volume,
 * avoiding false `t = 0` hits on open/non-watertight meshes.
 */
export function segmentIntersectTriangleMesh(
  seg: ReadonlySegment3D,
  m: ReadonlyTriangleMesh,
  out = new Vec3(),
): Vec3 | null {
  if (TriangleMesh.isEmpty(m)) {
    return null;
  }
  const box = TriangleMesh.getBounds(m, scratchBoxA);
  if (!segmentIntersectsAABB(seg, box)) {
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
export function lineIntersectTriangleMesh(
  l: ReadonlyLine3D,
  m: ReadonlyTriangleMesh,
  out = new Vec3(),
): Vec3 | null {
  if (TriangleMesh.isEmpty(m)) {
    return null;
  }
  const box = TriangleMesh.getBounds(m, scratchBoxA);
  if (!lineIntersectsAABB(l, box)) {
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
