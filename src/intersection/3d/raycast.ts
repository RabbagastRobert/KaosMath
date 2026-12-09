import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyCapsule3D } from "../../geometry/3d/Capsule3D.js";
import type { ReadonlyCone } from "../../geometry/3d/Cone.js";
import type { ReadonlyConvexMesh } from "../../geometry/3d/ConvexMesh.js";
import type { ReadonlyCylinder } from "../../geometry/3d/Cylinder.js";
import type { ReadonlyFrustum } from "../../geometry/3d/Frustum.js";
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
import { Cone } from "../../geometry/3d/Cone.js";
import { ConvexMesh } from "../../geometry/3d/ConvexMesh.js";
import { OrientedCapsule3D } from "../../geometry/3d/OrientedCapsule3D.js";
import { OrientedCylinder } from "../../geometry/3d/OrientedCylinder.js";
import { Triangle3D } from "../../geometry/3d/Triangle3D.js";
import { TriangleMesh } from "../../geometry/3d/TriangleMesh.js";
import { Quat } from "../../linear/Quat.js";
import { Vec3 } from "../../linear/Vec3.js";
import { BVHRayHit } from "../../spatial/types.js";
import { EPSILON, orientedCapsule3DToCapsule, rayCylinderInterval } from "./_helpers.js";
import { obbContainsPoint } from "./obb.js";
import { aabbContainsPoint, cylinderContainsPoint, sphereContainsPoint } from "./primitives.js";
import {
  capsuleContainsPoint,
  coneContainsPoint,
  frustumContainsPoint,
  rayIntersectCapsule,
  rayIntersectCone,
} from "./shapes.js";

/** Read-only view of a 3D raycast / segmentcast hit result. */
export interface ReadonlyRayHit3D {
  readonly t: number;
  readonly point: ReadonlyVec3;
  readonly normal: ReadonlyVec3;
  readonly frontFace: boolean;
  readonly triangleIndex: number;
  readonly u: number;
  readonly v: number;
}

/**
 * Reusable zero-allocation hit result struct for 3D `raycast*` and `segmentcast*` queries.
 *
 * - `t`: ray parameter (`ray.origin + ray.direction * t`) or normalized segment parameter (`[0, 1]`).
 * - `point`: world-space hit point.
 * - `normal`: unit surface normal oriented to oppose the incoming ray (`dot(dir, normal) <= 0`).
 *   For inside-solid `t = 0` hits, `normal = -normalize(dir)` (or `(0, 0, 0)` if degenerate).
 * - `frontFace`: `true` for front/outside hits, `false` for backfaces or inside-solid `t = 0` hits.
 * - `triangleIndex`: hit triangle index for `TriangleMesh` / `ConvexMesh`, `-1` otherwise.
 * - `u`, `v`: barycentric coordinates for `Triangle3D` / `TriangleMesh` / `ConvexMesh`, `0` otherwise.
 */
export class RayHit3D implements ReadonlyRayHit3D {
  t = 0;
  readonly point = new Vec3();
  readonly normal = new Vec3();
  frontFace = true;
  triangleIndex = -1;
  u = 0;
  v = 0;

  /** Resets all fields to default values. */
  reset(): this {
    this.t = 0;
    this.point.set(0, 0, 0);
    this.normal.set(0, 0, 0);
    this.frontFace = true;
    this.triangleIndex = -1;
    this.u = 0;
    this.v = 0;
    return this;
  }

  /** Copies all fields from `other`. */
  copy(other: ReadonlyRayHit3D): this {
    this.t = other.t;
    this.point.copy(other.point);
    this.normal.copy(other.normal);
    this.frontFace = other.frontFace;
    this.triangleIndex = other.triangleIndex;
    this.u = other.u;
    this.v = other.v;
    return this;
  }

  /** Returns a new `RayHit3D` with identical values. */
  clone(): RayHit3D {
    return new RayHit3D().copy(this);
  }
}

const scratchVec3 = /* @__PURE__ */ new Vec3();
const scratchLocalOrig = /* @__PURE__ */ new Vec3();
const scratchLocalDir = /* @__PURE__ */ new Vec3();
const scratchUnitQ = /* @__PURE__ */ new Quat();
const scratchInvQ = /* @__PURE__ */ new Quat();
const scratchBounds = /* @__PURE__ */ new AABB3D();
const scratchTri = /* @__PURE__ */ new Triangle3D();
const scratchHit = /* @__PURE__ */ new RayHit3D();
const scratchBvhRayHit = /* @__PURE__ */ new BVHRayHit();
const scratchRay3D = {
  origin: /* @__PURE__ */ new Vec3(),
  direction: /* @__PURE__ */ new Vec3(),
};

function getNormalizedQuat(q: ReadonlyOBB3D["rotation"], out: Quat): Quat {
  const len = Math.hypot(q.x, q.y, q.z, q.w);
  if (len > 0) {
    const inv = 1 / len;
    return out.set(q.x * inv, q.y * inv, q.z * inv, q.w * inv);
  }
  return out.identity();
}

function setInsideHit3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  out: RayHit3D,
): RayHit3D {
  out.t = 0;
  out.point.set(ox, oy, oz);
  out.frontFace = false;
  out.triangleIndex = -1;
  out.u = 0;
  out.v = 0;
  const len = Math.hypot(dx, dy, dz);
  if (len > EPSILON) {
    out.normal.set(-dx / len + 0, -dy / len + 0, -dz / len + 0);
  } else {
    out.normal.set(0, 0, 0);
  }
  return out;
}

function setOrientedNormal3D(
  nx: number,
  ny: number,
  nz: number,
  dx: number,
  dy: number,
  dz: number,
  out: RayHit3D,
): void {
  const len = Math.hypot(nx, ny, nz);
  if (len <= EPSILON) {
    const dLen = Math.hypot(dx, dy, dz);
    if (dLen > EPSILON) {
      out.normal.set(-dx / dLen, -dy / dLen, -dz / dLen);
    } else {
      out.normal.set(0, 0, 0);
    }
    out.frontFace = true;
    return;
  }
  const ux = nx / len;
  const uy = ny / len;
  const uz = nz / len;
  if (dx * ux + dy * uy + dz * uz <= 0) {
    out.normal.set(ux + 0, uy + 0, uz + 0);
    out.frontFace = true;
  } else {
    out.normal.set(-ux + 0, -uy + 0, -uz + 0);
    out.frontFace = false;
  }
}

function linearCastPlane3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  p: ReadonlyPlane,
  out: RayHit3D,
): RayHit3D | null {
  const nLen = Math.hypot(p.normal.x, p.normal.y, p.normal.z);
  if (nLen <= EPSILON) return null;
  const denom = p.normal.x * dx + p.normal.y * dy + p.normal.z * dz;
  const dist = p.normal.x * ox + p.normal.y * oy + p.normal.z * oz + p.constant;
  if (Math.abs(denom) <= EPSILON * nLen) {
    if (Math.abs(dist) <= EPSILON * nLen) {
      out.t = 0;
      out.point.set(ox, oy, oz);
      out.triangleIndex = -1;
      out.u = 0;
      out.v = 0;
      setOrientedNormal3D(p.normal.x, p.normal.y, p.normal.z, dx, dy, dz, out);
      return out;
    }
    return null;
  }
  const t = -dist / denom;
  if (t < 0 || t > maxT) return null;
  out.t = t;
  out.point.set(ox + dx * t, oy + dy * t, oz + dz * t);
  out.triangleIndex = -1;
  out.u = 0;
  out.v = 0;
  setOrientedNormal3D(p.normal.x, p.normal.y, p.normal.z, dx, dy, dz, out);
  return out;
}

function linearCastSphere3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  s: ReadonlySphere,
  out: RayHit3D,
): RayHit3D | null {
  if (s.radius < 0) return null;
  if (sphereContainsPoint(s, scratchVec3.set(ox, oy, oz))) {
    return setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  const a = dx * dx + dy * dy + dz * dz;
  if (a <= EPSILON * EPSILON) return null;
  const ocx = ox - s.center.x;
  const ocy = oy - s.center.y;
  const ocz = oz - s.center.z;
  const b = ocx * dx + ocy * dy + ocz * dz;
  const c = ocx * ocx + ocy * ocy + ocz * ocz - s.radius * s.radius;
  const disc = b * b - a * c;
  if (disc < 0) return null;
  const t = (-b - Math.sqrt(disc)) / a;
  if (t < 0 || t > maxT) return null;
  const hx = ox + dx * t;
  const hy = oy + dy * t;
  const hz = oz + dz * t;
  out.t = t;
  out.point.set(hx, hy, hz);
  out.triangleIndex = -1;
  out.u = 0;
  out.v = 0;
  setOrientedNormal3D(hx - s.center.x, hy - s.center.y, hz - s.center.z, dx, dy, dz, out);
  return out;
}

function linearCastAABB3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  box: ReadonlyAABB3D,
  out: RayHit3D,
): RayHit3D | null {
  if (box.max.x < box.min.x || box.max.y < box.min.y || box.max.z < box.min.z) return null;
  if (aabbContainsPoint(box, scratchVec3.set(ox, oy, oz))) {
    return setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  let tMin = 0;
  let tMax = maxT;
  let nx = 0;
  let ny = 0;
  let nz = 0;

  if (Math.abs(dx) <= EPSILON) {
    if (ox < box.min.x || ox > box.max.x) return null;
  } else {
    const inv = 1 / dx;
    let t1 = (box.min.x - ox) * inv;
    let t2 = (box.max.x - ox) * inv;
    let s = -1;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
      s = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      nx = s;
      ny = 0;
      nz = 0;
    }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (Math.abs(dy) <= EPSILON) {
    if (oy < box.min.y || oy > box.max.y) return null;
  } else {
    const inv = 1 / dy;
    let t1 = (box.min.y - oy) * inv;
    let t2 = (box.max.y - oy) * inv;
    let s = -1;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
      s = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      nx = 0;
      ny = s;
      nz = 0;
    }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (Math.abs(dz) <= EPSILON) {
    if (oz < box.min.z || oz > box.max.z) return null;
  } else {
    const inv = 1 / dz;
    let t1 = (box.min.z - oz) * inv;
    let t2 = (box.max.z - oz) * inv;
    let s = -1;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
      s = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      nx = 0;
      ny = 0;
      nz = s;
    }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  out.t = tMin;
  out.point.set(ox + dx * tMin, oy + dy * tMin, oz + dz * tMin);
  out.normal.set(nx, ny, nz);
  out.frontFace = true;
  out.triangleIndex = -1;
  out.u = 0;
  out.v = 0;
  return out;
}

function linearCastOBB3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  obb: ReadonlyOBB3D,
  out: RayHit3D,
): RayHit3D | null {
  if (obb.halfExtents.x < 0 || obb.halfExtents.y < 0 || obb.halfExtents.z < 0) return null;
  if (obbContainsPoint(obb, scratchVec3.set(ox, oy, oz))) {
    return setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  getNormalizedQuat(obb.rotation, scratchUnitQ);
  scratchInvQ.set(-scratchUnitQ.x, -scratchUnitQ.y, -scratchUnitQ.z, scratchUnitQ.w);

  scratchLocalOrig.set(ox - obb.center.x, oy - obb.center.y, oz - obb.center.z);
  Quat.transformVec3(scratchInvQ, scratchLocalOrig, scratchLocalOrig);
  scratchLocalDir.set(dx, dy, dz);
  Quat.transformVec3(scratchInvQ, scratchLocalDir, scratchLocalDir);

  scratchBounds.min.set(-obb.halfExtents.x, -obb.halfExtents.y, -obb.halfExtents.z);
  scratchBounds.max.set(obb.halfExtents.x, obb.halfExtents.y, obb.halfExtents.z);
  const hit = linearCastAABB3D(
    scratchLocalOrig.x,
    scratchLocalOrig.y,
    scratchLocalOrig.z,
    scratchLocalDir.x,
    scratchLocalDir.y,
    scratchLocalDir.z,
    maxT,
    scratchBounds,
    out,
  );
  if (!hit) return null;
  out.point.set(ox + dx * out.t, oy + dy * out.t, oz + dz * out.t);
  Quat.transformVec3(scratchUnitQ, out.normal, out.normal);
  return out;
}

function linearCastCapsule3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  cap: ReadonlyCapsule3D,
  out: RayHit3D,
): RayHit3D | null {
  if (cap.radius < 0) return null;
  if (capsuleContainsPoint(cap, scratchVec3.set(ox, oy, oz))) {
    return setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  const dLenSq = dx * dx + dy * dy + dz * dz;
  if (dLenSq <= EPSILON * EPSILON) return null;
  const dLen = Math.sqrt(dLenSq);
  scratchRay3D.origin.set(ox, oy, oz);
  scratchRay3D.direction.set(dx / dLen, dy / dLen, dz / dLen);
  const hitPt = rayIntersectCapsule(scratchRay3D, cap, scratchVec3);
  if (!hitPt) return null;
  const t = ((hitPt.x - ox) * dx + (hitPt.y - oy) * dy + (hitPt.z - oz) * dz) / dLenSq;
  if (t < -EPSILON || t > maxT + EPSILON) return null;
  const clampedT = Math.max(0, Math.min(maxT, t));

  const sx = cap.end.x - cap.start.x;
  const sy = cap.end.y - cap.start.y;
  const sz = cap.end.z - cap.start.z;
  const sLenSq = sx * sx + sy * sy + sz * sz;
  let u = 0;
  if (sLenSq > EPSILON * EPSILON) {
    u =
      ((hitPt.x - cap.start.x) * sx + (hitPt.y - cap.start.y) * sy + (hitPt.z - cap.start.z) * sz) /
      sLenSq;
    if (u < 0) u = 0;
    else if (u > 1) u = 1;
  }
  const cx = cap.start.x + sx * u;
  const cy = cap.start.y + sy * u;
  const cz = cap.start.z + sz * u;

  out.t = clampedT;
  out.point.set(hitPt.x, hitPt.y, hitPt.z);
  out.triangleIndex = -1;
  out.u = 0;
  out.v = 0;
  setOrientedNormal3D(hitPt.x - cx, hitPt.y - cy, hitPt.z - cz, dx, dy, dz, out);
  return out;
}

function linearCastCylinder3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  cyl: ReadonlyCylinder,
  out: RayHit3D,
): RayHit3D | null {
  if (cyl.radius < 0 || cyl.height < 0) return null;
  if (cylinderContainsPoint(cyl, scratchVec3.set(ox, oy, oz))) {
    return setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  const hh = cyl.height * 0.5;
  const interval = rayCylinderInterval(
    ox - cyl.center.x,
    oy - cyl.center.y,
    oz - cyl.center.z,
    dx,
    dy,
    dz,
    cyl.radius,
    hh,
  );
  if (!interval || interval[1] < 0 || interval[0] > maxT) return null;
  const t = interval[0] >= 0 ? interval[0] : 0;
  const hx = ox + dx * t;
  const hy = oy + dy * t;
  const hz = oz + dz * t;
  const rx = hx - cyl.center.x;
  const ry = hy - cyl.center.y;
  const rz = hz - cyl.center.z;

  const capTol = 1e-6 * Math.max(1, hh);
  let nx: number;
  let ny: number;
  let nz: number;
  if (ry >= hh - capTol && dy < 0) {
    nx = 0;
    ny = 1;
    nz = 0;
  } else if (ry <= -hh + capTol && dy > 0) {
    nx = 0;
    ny = -1;
    nz = 0;
  } else {
    nx = rx;
    ny = 0;
    nz = rz;
  }

  out.t = t;
  out.point.set(hx, hy, hz);
  out.triangleIndex = -1;
  out.u = 0;
  out.v = 0;
  setOrientedNormal3D(nx, ny, nz, dx, dy, dz, out);
  return out;
}

function linearCastOrientedCylinder3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  cyl: ReadonlyOrientedCylinder,
  out: RayHit3D,
): RayHit3D | null {
  if (cyl.radius < 0 || cyl.height < 0) return null;
  if (OrientedCylinder.containsPoint(cyl, scratchVec3.set(ox, oy, oz))) {
    return setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  getNormalizedQuat(cyl.rotation, scratchUnitQ);
  scratchInvQ.set(-scratchUnitQ.x, -scratchUnitQ.y, -scratchUnitQ.z, scratchUnitQ.w);

  scratchLocalOrig.set(ox - cyl.center.x, oy - cyl.center.y, oz - cyl.center.z);
  Quat.transformVec3(scratchInvQ, scratchLocalOrig, scratchLocalOrig);
  scratchLocalDir.set(dx, dy, dz);
  Quat.transformVec3(scratchInvQ, scratchLocalDir, scratchLocalDir);

  const localCyl = {
    center: { x: 0, y: 0, z: 0 },
    radius: cyl.radius,
    height: cyl.height,
  };
  const hit = linearCastCylinder3D(
    scratchLocalOrig.x,
    scratchLocalOrig.y,
    scratchLocalOrig.z,
    scratchLocalDir.x,
    scratchLocalDir.y,
    scratchLocalDir.z,
    maxT,
    localCyl,
    out,
  );
  if (!hit) return null;
  out.point.set(ox + dx * out.t, oy + dy * out.t, oz + dz * out.t);
  Quat.transformVec3(scratchUnitQ, out.normal, out.normal);
  return out;
}

function linearCastCone3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  cone: ReadonlyCone,
  out: RayHit3D,
): RayHit3D | null {
  if (Cone.isEmpty(cone)) return null;
  if (coneContainsPoint(cone, scratchVec3.set(ox, oy, oz))) {
    return setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  const dLenSq = dx * dx + dy * dy + dz * dz;
  if (dLenSq <= EPSILON * EPSILON) return null;
  const dLen = Math.sqrt(dLenSq);
  scratchRay3D.origin.set(ox, oy, oz);
  scratchRay3D.direction.set(dx / dLen, dy / dLen, dz / dLen);
  const hitPt = rayIntersectCone(scratchRay3D, cone, scratchVec3);
  if (!hitPt) return null;
  const t = ((hitPt.x - ox) * dx + (hitPt.y - oy) * dy + (hitPt.z - oz) * dz) / dLenSq;
  if (t < -EPSILON || t > maxT + EPSILON) return null;
  const clampedT = Math.max(0, Math.min(maxT, t));

  const aLen = Math.hypot(cone.direction.x, cone.direction.y, cone.direction.z);
  const ax = aLen > 0 ? cone.direction.x / aLen : 0;
  const ay = aLen > 0 ? cone.direction.y / aLen : -1;
  const az = aLen > 0 ? cone.direction.z / aLen : 0;

  const vx = hitPt.x - cone.apex.x;
  const vy = hitPt.y - cone.apex.y;
  const vz = hitPt.z - cone.apex.z;
  const y = vx * ax + vy * ay + vz * az;
  const capTol = 1e-6 * Math.max(1, cone.height);

  let nx: number;
  let ny: number;
  let nz: number;
  if (y >= cone.height - capTol && dx * ax + dy * ay + dz * az < 0) {
    // Base cap
    nx = ax;
    ny = ay;
    nz = az;
  } else {
    const rx = vx - y * ax;
    const ry = vy - y * ay;
    const rz = vz - y * az;
    const rLen = Math.hypot(rx, ry, rz);
    if (rLen > EPSILON) {
      const invR = 1 / rLen;
      nx = cone.height * rx * invR - cone.radius * ax;
      ny = cone.height * ry * invR - cone.radius * ay;
      nz = cone.height * rz * invR - cone.radius * az;
    } else {
      // Apex hit
      nx = -ax;
      ny = -ay;
      nz = -az;
    }
  }

  out.t = clampedT;
  out.point.set(hitPt.x, hitPt.y, hitPt.z);
  out.triangleIndex = -1;
  out.u = 0;
  out.v = 0;
  setOrientedNormal3D(nx, ny, nz, dx, dy, dz, out);
  return out;
}

function linearCastFrustum3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  f: ReadonlyFrustum,
  out: RayHit3D,
): RayHit3D | null {
  if (frustumContainsPoint(f, scratchVec3.set(ox, oy, oz))) {
    return setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  let tMin = 0;
  let tMax = maxT;
  let hitPlaneIdx = -1;
  const planes = [f.left, f.right, f.bottom, f.top, f.near, f.far];

  for (let i = 0; i < 6; i++) {
    const pl = planes[i];
    const nx = pl.normal.x;
    const ny = pl.normal.y;
    const nz = pl.normal.z;
    if (nx === 0 && ny === 0 && nz === 0) continue;
    const denom = nx * dx + ny * dy + nz * dz;
    const num = nx * ox + ny * oy + nz * oz + pl.constant;
    if (Math.abs(denom) <= EPSILON) {
      if (num > EPSILON) return null;
    } else {
      const t = -num / denom;
      if (denom > 0) {
        if (t < tMax) tMax = t;
      } else {
        if (t > tMin) {
          tMin = t;
          hitPlaneIdx = i;
        }
      }
      if (tMin > tMax + EPSILON) return null;
    }
  }

  out.t = tMin;
  out.point.set(ox + dx * tMin, oy + dy * tMin, oz + dz * tMin);
  out.triangleIndex = -1;
  out.u = 0;
  out.v = 0;
  if (hitPlaneIdx >= 0) {
    const pl = planes[hitPlaneIdx];
    setOrientedNormal3D(pl.normal.x, pl.normal.y, pl.normal.z, dx, dy, dz, out);
  } else {
    setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  return out;
}

function linearCastTriangle3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  tri: ReadonlyTriangle3D,
  backfaceCulling: boolean,
  out: RayHit3D,
): RayHit3D | null {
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
  } else if (Math.abs(det) <= EPSILON) {
    return null;
  }

  const invDet = 1 / det;
  const tx = ox - tri.a.x;
  const ty = oy - tri.a.y;
  const tz = oz - tri.a.z;
  const u = (tx * px + ty * py + tz * pz) * invDet;
  if (u < -EPSILON || u > 1 + EPSILON) return null;

  const qx = ty * e1z - tz * e1y;
  const qy = tz * e1x - tx * e1z;
  const qz = tx * e1y - ty * e1x;
  const v = (dx * qx + dy * qy + dz * qz) * invDet;
  if (v < -EPSILON || u + v > 1 + EPSILON) return null;

  const t = (e2x * qx + e2y * qy + e2z * qz) * invDet;
  if (t < 0 || t > maxT) return null;

  const nx = e1y * e2z - e1z * e2y;
  const ny = e1z * e2x - e1x * e2z;
  const nz = e1x * e2y - e1y * e2x;

  out.t = t;
  out.point.set(ox + dx * t, oy + dy * t, oz + dz * t);
  out.triangleIndex = -1;
  out.u = Math.max(0, Math.min(1, u));
  out.v = Math.max(0, Math.min(1, v));
  setOrientedNormal3D(nx, ny, nz, dx, dy, dz, out);
  return out;
}

function linearCastTriangleMesh3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  mesh: ReadonlyTriangleMesh,
  backfaceCulling: boolean,
  out: RayHit3D,
): RayHit3D | null {
  if (TriangleMesh.isEmpty(mesh)) return null;
  TriangleMesh.getBounds(mesh, scratchBounds);
  if (!linearCastAABB3D(ox, oy, oz, dx, dy, dz, maxT, scratchBounds, scratchHit)) {
    return null;
  }

  const count = TriangleMesh.triangleCount(mesh);
  let bestT = maxT;
  let bestIdx = -1;

  if (mesh.bvh && !mesh.bvh.isEmpty()) {
    mesh.bvh.raycastLinear(
      ox,
      oy,
      oz,
      dx,
      dy,
      dz,
      maxT,
      (triIdx, curBestT) => {
        TriangleMesh.getTriangle(mesh, triIdx, scratchTri);
        const hit = linearCastTriangle3D(
          ox,
          oy,
          oz,
          dx,
          dy,
          dz,
          curBestT,
          scratchTri,
          backfaceCulling,
          scratchHit,
        );
        if (hit && hit.t <= bestT && (bestIdx < 0 || hit.t < bestT)) {
          bestT = hit.t;
          bestIdx = triIdx;
          out.copy(hit);
          out.triangleIndex = triIdx;
          return hit.t;
        }
        return -1;
      },
      scratchBvhRayHit,
    );
    return bestIdx >= 0 ? out : null;
  }

  for (let i = 0; i < count; i++) {
    TriangleMesh.getTriangle(mesh, i, scratchTri);
    const hit = linearCastTriangle3D(
      ox,
      oy,
      oz,
      dx,
      dy,
      dz,
      bestT,
      scratchTri,
      backfaceCulling,
      scratchHit,
    );
    if (hit && hit.t <= bestT) {
      bestT = hit.t;
      bestIdx = i;
      out.copy(hit);
      out.triangleIndex = i;
    }
  }
  return bestIdx >= 0 ? out : null;
}

function linearCastConvexMesh3D(
  ox: number,
  oy: number,
  oz: number,
  dx: number,
  dy: number,
  dz: number,
  maxT: number,
  mesh: ReadonlyConvexMesh,
  out: RayHit3D,
): RayHit3D | null {
  if (ConvexMesh.isEmpty(mesh)) return null;
  if (ConvexMesh.containsPoint(mesh, scratchVec3.set(ox, oy, oz))) {
    return setInsideHit3D(ox, oy, oz, dx, dy, dz, out);
  }
  ConvexMesh.getBounds(mesh, scratchBounds);
  if (!linearCastAABB3D(ox, oy, oz, dx, dy, dz, maxT, scratchBounds, scratchHit)) {
    return null;
  }

  const count = ConvexMesh.triangleCount(mesh);
  let bestT = maxT;
  let bestIdx = -1;

  for (let i = 0; i < count; i++) {
    ConvexMesh.getTriangle(mesh, i, scratchTri);
    const hit = linearCastTriangle3D(ox, oy, oz, dx, dy, dz, bestT, scratchTri, false, scratchHit);
    if (hit && hit.t <= bestT) {
      bestT = hit.t;
      bestIdx = i;
      out.copy(hit);
      out.triangleIndex = i;
      out.frontFace = true;
    }
  }
  return bestIdx >= 0 ? out : null;
}

//////// Public 3D raycast* APIs

/** Raycasts `ray` against `Plane` `p`, writing hit info into `out` or returning `null`. */
export function raycastPlane(
  ray: ReadonlyRay3D,
  p: ReadonlyPlane,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastPlane3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    p,
    out,
  );
}

/** Raycasts `ray` against `Sphere` `s`, writing hit info into `out` or returning `null`. */
export function raycastSphere(
  ray: ReadonlyRay3D,
  s: ReadonlySphere,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastSphere3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    s,
    out,
  );
}

/** Raycasts `ray` against `AABB3D` `box`, writing hit info into `out` or returning `null`. */
export function raycastAABB(
  ray: ReadonlyRay3D,
  box: ReadonlyAABB3D,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastAABB3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    box,
    out,
  );
}

/** Raycasts `ray` against `OBB3D` `obb`, writing hit info into `out` or returning `null`. */
export function raycastOBB(
  ray: ReadonlyRay3D,
  obb: ReadonlyOBB3D,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastOBB3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    obb,
    out,
  );
}

/** Raycasts `ray` against `Capsule3D` `cap`, writing hit info into `out` or returning `null`. */
export function raycastCapsule(
  ray: ReadonlyRay3D,
  cap: ReadonlyCapsule3D,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastCapsule3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    cap,
    out,
  );
}

/** Raycasts `ray` against `OrientedCapsule3D` `cap`, writing hit info into `out` or returning `null`. */
export function raycastOrientedCapsule(
  ray: ReadonlyRay3D,
  cap: ReadonlyOrientedCapsule3D,
  out = new RayHit3D(),
): RayHit3D | null {
  if (OrientedCapsule3D.isEmpty(cap)) return null;
  return linearCastCapsule3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    orientedCapsule3DToCapsule(cap),
    out,
  );
}

/** Raycasts `ray` against `Cylinder` `cyl`, writing hit info into `out` or returning `null`. */
export function raycastCylinder(
  ray: ReadonlyRay3D,
  cyl: ReadonlyCylinder,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastCylinder3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    cyl,
    out,
  );
}

/** Raycasts `ray` against `OrientedCylinder` `cyl`, writing hit info into `out` or returning `null`. */
export function raycastOrientedCylinder(
  ray: ReadonlyRay3D,
  cyl: ReadonlyOrientedCylinder,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastOrientedCylinder3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    cyl,
    out,
  );
}

/** Raycasts `ray` against `Cone` `cone`, writing hit info into `out` or returning `null`. */
export function raycastCone(
  ray: ReadonlyRay3D,
  cone: ReadonlyCone,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastCone3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    cone,
    out,
  );
}

/** Raycasts `ray` against `Frustum` `f`, writing hit info into `out` or returning `null`. */
export function raycastFrustum(
  ray: ReadonlyRay3D,
  f: ReadonlyFrustum,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastFrustum3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    f,
    out,
  );
}

/** Raycasts `ray` against `Triangle3D` `tri`, writing hit info (including `u`, `v`) into `out` or returning `null`. */
export function raycastTriangle(
  ray: ReadonlyRay3D,
  tri: ReadonlyTriangle3D,
  backfaceCulling = false,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastTriangle3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    tri,
    backfaceCulling,
    out,
  );
}

/** Raycasts `ray` against `ConvexMesh` `mesh`, writing hit info (including `triangleIndex`, `u`, `v`) into `out` or returning `null`. */
export function raycastConvexMesh(
  ray: ReadonlyRay3D,
  mesh: ReadonlyConvexMesh,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastConvexMesh3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    mesh,
    out,
  );
}

/** Raycasts `ray` against `TriangleMesh` `mesh`, writing hit info (including `triangleIndex`, `u`, `v`) into `out` or returning `null`. */
export function raycastTriangleMesh(
  ray: ReadonlyRay3D,
  mesh: ReadonlyTriangleMesh,
  backfaceCulling = false,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastTriangleMesh3D(
    ray.origin.x,
    ray.origin.y,
    ray.origin.z,
    ray.direction.x,
    ray.direction.y,
    ray.direction.z,
    Infinity,
    mesh,
    backfaceCulling,
    out,
  );
}

//////// Public 3D segmentcast* APIs

/** Casts segment `seg` against `Plane` `p`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastPlane(
  seg: ReadonlySegment3D,
  p: ReadonlyPlane,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastPlane3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    p,
    out,
  );
}

/** Casts segment `seg` against `Sphere` `s`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastSphere(
  seg: ReadonlySegment3D,
  s: ReadonlySphere,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastSphere3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    s,
    out,
  );
}

/** Casts segment `seg` against `AABB3D` `box`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastAABB(
  seg: ReadonlySegment3D,
  box: ReadonlyAABB3D,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastAABB3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    box,
    out,
  );
}

/** Casts segment `seg` against `OBB3D` `obb`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastOBB(
  seg: ReadonlySegment3D,
  obb: ReadonlyOBB3D,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastOBB3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    obb,
    out,
  );
}

/** Casts segment `seg` against `Capsule3D` `cap`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastCapsule(
  seg: ReadonlySegment3D,
  cap: ReadonlyCapsule3D,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastCapsule3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    cap,
    out,
  );
}

/** Casts segment `seg` against `OrientedCapsule3D` `cap`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastOrientedCapsule(
  seg: ReadonlySegment3D,
  cap: ReadonlyOrientedCapsule3D,
  out = new RayHit3D(),
): RayHit3D | null {
  if (OrientedCapsule3D.isEmpty(cap)) return null;
  return linearCastCapsule3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    orientedCapsule3DToCapsule(cap),
    out,
  );
}

/** Casts segment `seg` against `Cylinder` `cyl`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastCylinder(
  seg: ReadonlySegment3D,
  cyl: ReadonlyCylinder,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastCylinder3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    cyl,
    out,
  );
}

/** Casts segment `seg` against `OrientedCylinder` `cyl`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastOrientedCylinder(
  seg: ReadonlySegment3D,
  cyl: ReadonlyOrientedCylinder,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastOrientedCylinder3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    cyl,
    out,
  );
}

/** Casts segment `seg` against `Cone` `cone`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastCone(
  seg: ReadonlySegment3D,
  cone: ReadonlyCone,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastCone3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    cone,
    out,
  );
}

/** Casts segment `seg` against `Frustum` `f`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastFrustum(
  seg: ReadonlySegment3D,
  f: ReadonlyFrustum,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastFrustum3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    f,
    out,
  );
}

/** Casts segment `seg` against `Triangle3D` `tri`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastTriangle(
  seg: ReadonlySegment3D,
  tri: ReadonlyTriangle3D,
  backfaceCulling = false,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastTriangle3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    tri,
    backfaceCulling,
    out,
  );
}

/** Casts segment `seg` against `ConvexMesh` `mesh`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastConvexMesh(
  seg: ReadonlySegment3D,
  mesh: ReadonlyConvexMesh,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastConvexMesh3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    mesh,
    out,
  );
}

/** Casts segment `seg` against `TriangleMesh` `mesh`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastTriangleMesh(
  seg: ReadonlySegment3D,
  mesh: ReadonlyTriangleMesh,
  backfaceCulling = false,
  out = new RayHit3D(),
): RayHit3D | null {
  return linearCastTriangleMesh3D(
    seg.start.x,
    seg.start.y,
    seg.start.z,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    seg.end.z - seg.start.z,
    1,
    mesh,
    backfaceCulling,
    out,
  );
}
