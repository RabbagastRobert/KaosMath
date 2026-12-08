import type { ReadonlyCapsule3D } from "../geometry/3d/Capsule3D.js";
import { Capsule3D } from "../geometry/3d/Capsule3D.js";
import type { ReadonlyCone } from "../geometry/3d/Cone.js";
import { Cone } from "../geometry/3d/Cone.js";
import type { ReadonlyBox3D } from "../geometry/3d/Box3D.js";
import type { ReadonlyCylinder } from "../geometry/3d/Cylinder.js";
import { Cylinder } from "../geometry/3d/Cylinder.js";
import type { ReadonlyFrustum } from "../geometry/3d/Frustum.js";
import type { ReadonlyLine3D } from "../geometry/3d/Line3D.js";
import { Line3D } from "../geometry/3d/Line3D.js";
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
    return Collision3D.rayIntersectSphere(ray, s) !== null;
  }

  /** Returns `true` if ray `ray` intersects box `c` (`false` if empty). */
  static rayIntersectsBox(ray: ReadonlyRay3D, c: ReadonlyBox3D): boolean {
    return Collision3D.rayIntersectBox(ray, c) !== null;
  }

  /** Returns `true` if ray `ray` intersects cylinder `cyl` (`false` if empty). */
  static rayIntersectsCylinder(ray: ReadonlyRay3D, cyl: ReadonlyCylinder): boolean {
    return Collision3D.rayIntersectCylinder(ray, cyl) !== null;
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
      Plane.distanceToPoint(f.left, p) <= 0 &&
      Plane.distanceToPoint(f.right, p) <= 0 &&
      Plane.distanceToPoint(f.bottom, p) <= 0 &&
      Plane.distanceToPoint(f.top, p) <= 0 &&
      Plane.distanceToPoint(f.near, p) <= 0 &&
      Plane.distanceToPoint(f.far, p) <= 0
    );
  }

  /** Returns `true` if frustum `f` (outward normals) completely contains sphere `s`. */
  static frustumContainsSphere(f: ReadonlyFrustum, s: ReadonlySphere): boolean {
    if (s.radius < 0) {
      return false;
    }
    const negR = -s.radius;
    return (
      Plane.distanceToPoint(f.left, s.center) <= negR &&
      Plane.distanceToPoint(f.right, s.center) <= negR &&
      Plane.distanceToPoint(f.bottom, s.center) <= negR &&
      Plane.distanceToPoint(f.top, s.center) <= negR &&
      Plane.distanceToPoint(f.near, s.center) <= negR &&
      Plane.distanceToPoint(f.far, s.center) <= negR
    );
  }

  /** Returns `true` if frustum `f` (outward normals) completely contains box `c`. */
  static frustumContainsBox(f: ReadonlyFrustum, c: ReadonlyBox3D): boolean {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return false;
    }
    const planes = [f.left, f.right, f.bottom, f.top, f.near, f.far];
    for (let i = 0; i < 6; i++) {
      const p = planes[i];
      const px = p.normal.x >= 0 ? c.max.x : c.min.x;
      const py = p.normal.y >= 0 ? c.max.y : c.min.y;
      const pz = p.normal.z >= 0 ? c.max.z : c.min.z;
      if (p.normal.x * px + p.normal.y * py + p.normal.z * pz + p.constant > 0) {
        return false;
      }
    }
    return true;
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
    if (cap.radius < 0) {
      return false;
    }
    const dStart = Plane.distanceToPoint(p, cap.start);
    const dEnd = Plane.distanceToPoint(p, cap.end);
    if (dStart * dEnd <= 0) {
      return true;
    }
    return Math.min(Math.abs(dStart), Math.abs(dEnd)) <= cap.radius;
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

  /** Returns `true` if `cone` intersects sphere `s`. */
  static coneIntersectsSphere(cone: ReadonlyCone, s: ReadonlySphere): boolean {
    if (cone.height < 0 || cone.radius < 0 || s.radius < 0) {
      return false;
    }
    return Cone.distanceToPoint(cone, s.center) <= s.radius;
  }

  /** Returns `true` if frustum `f` (outward normals) intersects sphere `s`. */
  static frustumIntersectsSphere(f: ReadonlyFrustum, s: ReadonlySphere): boolean {
    if (s.radius < 0) {
      return false;
    }
    const r = s.radius;
    return (
      Plane.distanceToPoint(f.left, s.center) <= r &&
      Plane.distanceToPoint(f.right, s.center) <= r &&
      Plane.distanceToPoint(f.bottom, s.center) <= r &&
      Plane.distanceToPoint(f.top, s.center) <= r &&
      Plane.distanceToPoint(f.near, s.center) <= r &&
      Plane.distanceToPoint(f.far, s.center) <= r
    );
  }

  /** Returns `true` if frustum `f` (outward normals) intersects box `c`. */
  static frustumIntersectsBox(f: ReadonlyFrustum, c: ReadonlyBox3D): boolean {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return false;
    }
    const planes = [f.left, f.right, f.bottom, f.top, f.near, f.far];
    for (let i = 0; i < 6; i++) {
      const p = planes[i];
      const nx = p.normal.x >= 0 ? c.min.x : c.max.x;
      const ny = p.normal.y >= 0 ? c.min.y : c.max.y;
      const nz = p.normal.z >= 0 ? c.min.z : c.max.z;
      if (p.normal.x * nx + p.normal.y * ny + p.normal.z * nz + p.constant > 0) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if frustum `f` (outward normals) intersects `cap`. */
  static frustumIntersectsCapsule(f: ReadonlyFrustum, cap: ReadonlyCapsule3D): boolean {
    if (cap.radius < 0) {
      return false;
    }
    const r = cap.radius;
    const planes = [f.left, f.right, f.bottom, f.top, f.near, f.far];
    for (let i = 0; i < 6; i++) {
      const p = planes[i];
      const dStart = Plane.distanceToPoint(p, cap.start);
      const dEnd = Plane.distanceToPoint(p, cap.end);
      if (dStart > r && dEnd > r) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if `ray` intersects `cap`. */
  static rayIntersectsCapsule(ray: ReadonlyRay3D, cap: ReadonlyCapsule3D): boolean {
    return Collision3D.rayIntersectCapsule(ray, cap) !== null;
  }

  /** Returns `true` if `ray` intersects `cone`. */
  static rayIntersectsCone(ray: ReadonlyRay3D, cone: ReadonlyCone): boolean {
    return Collision3D.rayIntersectCone(ray, cone) !== null;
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
    return Collision3D.lineIntersectBox(l, c) !== null;
  }

  /** Returns `true` if infinite line `l` intersects cylinder `cyl` (`false` if empty). */
  static lineIntersectsCylinder(l: ReadonlyLine3D, cyl: ReadonlyCylinder): boolean {
    return Collision3D.lineIntersectCylinder(l, cyl) !== null;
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
    return Collision3D.lineIntersectCapsule(l, cap) !== null;
  }

  /** Returns `true` if infinite line `l` intersects cone `cone` (`false` if empty). */
  static lineIntersectsCone(l: ReadonlyLine3D, cone: ReadonlyCone): boolean {
    return Collision3D.lineIntersectCone(l, cone) !== null;
  }

  /** Returns `true` if infinite 3D lines `a` and `b` intersect (coplanar non-parallel, or coincident). */
  static lineIntersectsLine(a: ReadonlyLine3D, b: ReadonlyLine3D): boolean {
    return Collision3D.lineIntersectLine(a, b) !== null;
  }

  /** Returns `true` if infinite line `l` intersects line segment `seg`. */
  static lineIntersectsSegment(l: ReadonlyLine3D, seg: ReadonlySegment3D): boolean {
    return Collision3D.lineIntersectSegment(l, seg) !== null;
  }

  /** Returns `true` if infinite line `l` intersects ray `ray`. */
  static lineIntersectsRay(l: ReadonlyLine3D, ray: ReadonlyRay3D): boolean {
    return Collision3D.lineIntersectRay(l, ray) !== null;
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
}
