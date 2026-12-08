import type { ReadonlyAABB3D } from "../../geometry/3d/AABB3D.js";
import type { ReadonlyCapsule3D } from "../../geometry/3d/Capsule3D.js";
import type { ReadonlyCone } from "../../geometry/3d/Cone.js";
import type { ReadonlyCylinder } from "../../geometry/3d/Cylinder.js";
import type { ReadonlyLine3D } from "../../geometry/3d/Line3D.js";
import type { ReadonlyPlane } from "../../geometry/3d/Plane.js";
import type { ReadonlyRay3D } from "../../geometry/3d/Ray3D.js";
import type { ReadonlySegment3D } from "../../geometry/3d/Segment3D.js";
import type { ReadonlySphere } from "../../geometry/3d/Sphere.js";
import type { ReadonlyTriangle3D } from "../../geometry/3d/Triangle3D.js";
import { Line3D } from "../../geometry/3d/Line3D.js";
import { Vec3 } from "../../linear/Vec3.js";
import {
  EPSILON,
  discardVec3,
  lineIntersectLinear3D,
  lineTriangleParam,
  rayCuboidInterval,
  rayCylinderInterval,
} from "./_helpers.js";
import { aabbContainsPoint, cylinderContainsPoint } from "./primitives.js";
import { capsuleContainsPoint, coneContainsPoint } from "./shapes.js";

/** Returns `true` if infinite line `l` intersects plane `p`. */
export function lineIntersectsPlane(l: ReadonlyLine3D, p: ReadonlyPlane): boolean {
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
export function lineIntersectsSphere(l: ReadonlyLine3D, s: ReadonlySphere): boolean {
  if (s.radius < 0) {
    return false;
  }
  return Line3D.distanceToPointSq(l, s.center) <= s.radius * s.radius;
}

/** Returns `true` if infinite line `l` intersects box `c` (`false` if empty). */
export function lineIntersectsAABB(l: ReadonlyLine3D, c: ReadonlyAABB3D): boolean {
  return lineIntersectAABB(l, c, discardVec3) !== null;
}

/** Returns `true` if infinite line `l` intersects cylinder `cyl` (`false` if empty). */
export function lineIntersectsCylinder(l: ReadonlyLine3D, cyl: ReadonlyCylinder): boolean {
  return lineIntersectCylinder(l, cyl, discardVec3) !== null;
}

/** Returns `true` if infinite line `l` intersects triangle `t`. */
export function lineIntersectsTriangle(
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
export function lineIntersectsCapsule(l: ReadonlyLine3D, cap: ReadonlyCapsule3D): boolean {
  return lineIntersectCapsule(l, cap, discardVec3) !== null;
}

/** Returns `true` if infinite line `l` intersects cone `cone` (`false` if empty). */
export function lineIntersectsCone(l: ReadonlyLine3D, cone: ReadonlyCone): boolean {
  return lineIntersectCone(l, cone, discardVec3) !== null;
}

/** Returns `true` if infinite 3D lines `a` and `b` intersect (coplanar non-parallel, or coincident). */
export function lineIntersectsLine(a: ReadonlyLine3D, b: ReadonlyLine3D): boolean {
  return lineIntersectLine(a, b, discardVec3) !== null;
}

/** Returns `true` if infinite line `l` intersects line segment `seg`. */
export function lineIntersectsSegment(l: ReadonlyLine3D, seg: ReadonlySegment3D): boolean {
  return lineIntersectSegment(l, seg, discardVec3) !== null;
}

/** Returns `true` if infinite line `l` intersects ray `ray`. */
export function lineIntersectsRay(l: ReadonlyLine3D, ray: ReadonlyRay3D): boolean {
  return lineIntersectRay(l, ray, discardVec3) !== null;
}

/**
 * Computes the intersection point of infinite line `l` against plane `p` into `out`, or `null` if parallel and disjoint.
 * If `l` lies in `p`, writes `l.origin`.
 */
export function lineIntersectPlane(
  l: ReadonlyLine3D,
  p: ReadonlyPlane,
  out = new Vec3(),
): Vec3 | null {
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
export function lineIntersectSphere(
  l: ReadonlyLine3D,
  s: ReadonlySphere,
  out = new Vec3(),
): Vec3 | null {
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
export function lineIntersectAABB(
  l: ReadonlyLine3D,
  c: ReadonlyAABB3D,
  out = new Vec3(),
): Vec3 | null {
  if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
    return null;
  }
  const dx = l.direction.x;
  const dy = l.direction.y;
  const dz = l.direction.z;
  if (dx === 0 && dy === 0 && dz === 0) {
    return aabbContainsPoint(c, l.origin) ? out.set(l.origin.x, l.origin.y, l.origin.z) : null;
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
export function lineIntersectCylinder(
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
    return cylinderContainsPoint(cyl, l.origin)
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
export function lineIntersectTriangle(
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
export function lineIntersectCapsule(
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
    return capsuleContainsPoint(cap, l.origin) ? out.set(l.origin.x, l.origin.y, l.origin.z) : null;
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
export function lineIntersectCone(
  l: ReadonlyLine3D,
  cone: ReadonlyCone,
  out = new Vec3(),
): Vec3 | null {
  if (cone.height < 0 || cone.radius < 0) {
    return null;
  }
  const dx = l.direction.x;
  const dy = l.direction.y;
  const dz = l.direction.z;
  const dd = dx * dx + dy * dy + dz * dz;
  if (dd === 0) {
    return coneContainsPoint(cone, l.origin) ? out.set(l.origin.x, l.origin.y, l.origin.z) : null;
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
export function lineIntersectLine(
  a: ReadonlyLine3D,
  b: ReadonlyLine3D,
  out = new Vec3(),
): Vec3 | null {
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
export function lineIntersectSegment(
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
export function lineIntersectRay(
  l: ReadonlyLine3D,
  ray: ReadonlyRay3D,
  out = new Vec3(),
): Vec3 | null {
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
