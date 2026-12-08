import type { ReadonlyAABB2D } from "../../geometry/2d/AABB2D.js";
import type { ReadonlyCircle } from "../../geometry/2d/Circle.js";
import type { ReadonlyRay2D } from "../../geometry/2d/Ray2D.js";
import type { ReadonlySegment2D } from "../../geometry/2d/Segment2D.js";
import type { ReadonlyTriangle2D } from "../../geometry/2d/Triangle2D.js";
import type { ReadonlyVec2 } from "../../linear/Vec2.js";
import { Segment2D } from "../../geometry/2d/Segment2D.js";
import { Triangle2D } from "../../geometry/2d/Triangle2D.js";
import { Vec2 } from "../../linear/Vec2.js";
import {
  EPSILON,
  discardVec2,
  pointOnSegment2D,
  pointToSegmentDistSq2D,
  rayIntersectSegmentParam,
  segmentIntersect2D,
} from "./_helpers.js";

/** Returns `true` if `p` is inside or on the boundary of circle `c` (`false` if empty). */
export function circleContainsPoint(c: ReadonlyCircle, p: ReadonlyVec2): boolean {
  if (c.radius < 0) {
    return false;
  }
  const dx = p.x - c.center.x;
  const dy = p.y - c.center.y;
  return dx * dx + dy * dy <= c.radius * c.radius;
}

/** Returns `true` if circle `b` is completely contained within circle `a` (`false` if either is empty). */
export function circleContainsCircle(a: ReadonlyCircle, b: ReadonlyCircle): boolean {
  if (a.radius < 0 || b.radius < 0 || b.radius > a.radius) {
    return false;
  }
  const diff = a.radius - b.radius;
  const dx = b.center.x - a.center.x;
  const dy = b.center.y - a.center.y;
  return dx * dx + dy * dy <= diff * diff;
}

/** Returns `true` if box `r` is completely contained within circle `c` (`false` if either is empty). */
export function circleContainsAABB(c: ReadonlyCircle, r: ReadonlyAABB2D): boolean {
  if (c.radius < 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  const dx = Math.max(Math.abs(r.min.x - c.center.x), Math.abs(r.max.x - c.center.x));
  const dy = Math.max(Math.abs(r.min.y - c.center.y), Math.abs(r.max.y - c.center.y));
  return dx * dx + dy * dy <= c.radius * c.radius;
}

/** Returns `true` if line segment `s` is completely contained within circle `c` (`false` if empty). */
export function circleContainsSegment(c: ReadonlyCircle, s: ReadonlySegment2D): boolean {
  return circleContainsPoint(c, s.start) && circleContainsPoint(c, s.end);
}

/** Returns `true` if triangle `t` is completely contained within circle `c` (`false` if empty). */
export function circleContainsTriangle(c: ReadonlyCircle, t: ReadonlyTriangle2D): boolean {
  return circleContainsPoint(c, t.a) && circleContainsPoint(c, t.b) && circleContainsPoint(c, t.c);
}

/** Returns `true` if `p` is inside or on the boundary of box `r` (`false` if empty). */
export function aabbContainsPoint(r: ReadonlyAABB2D, p: ReadonlyVec2): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  return p.x >= r.min.x && p.x <= r.max.x && p.y >= r.min.y && p.y <= r.max.y;
}

/** Returns `true` if box `b` is completely contained within box `a` (`false` if either is empty). */
export function aabbContainsAABB(a: ReadonlyAABB2D, b: ReadonlyAABB2D): boolean {
  if (a.max.x < a.min.x || a.max.y < a.min.y || b.max.x < b.min.x || b.max.y < b.min.y) {
    return false;
  }
  return b.min.x >= a.min.x && b.max.x <= a.max.x && b.min.y >= a.min.y && b.max.y <= a.max.y;
}

/** Returns `true` if circle `c` is completely contained within box `r` (`false` if either is empty). */
export function aabbContainsCircle(r: ReadonlyAABB2D, c: ReadonlyCircle): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y || c.radius < 0) {
    return false;
  }
  return (
    c.center.x - c.radius >= r.min.x &&
    c.center.x + c.radius <= r.max.x &&
    c.center.y - c.radius >= r.min.y &&
    c.center.y + c.radius <= r.max.y
  );
}

/** Returns `true` if line segment `s` is completely contained within box `r` (`false` if empty). */
export function aabbContainsSegment(r: ReadonlyAABB2D, s: ReadonlySegment2D): boolean {
  return aabbContainsPoint(r, s.start) && aabbContainsPoint(r, s.end);
}

/** Returns `true` if triangle `t` is completely contained within box `r` (`false` if empty). */
export function aabbContainsTriangle(r: ReadonlyAABB2D, t: ReadonlyTriangle2D): boolean {
  return aabbContainsPoint(r, t.a) && aabbContainsPoint(r, t.b) && aabbContainsPoint(r, t.c);
}

/** Returns `true` if `p` is inside or on the boundary of triangle `t` (independent of winding order). */
export function triangleContainsPoint(t: ReadonlyTriangle2D, p: ReadonlyVec2): boolean {
  const abx = t.b.x - t.a.x;
  const aby = t.b.y - t.a.y;
  const bcx = t.c.x - t.b.x;
  const bcy = t.c.y - t.b.y;
  const cax = t.a.x - t.c.x;
  const cay = t.a.y - t.c.y;

  const d1 = abx * (p.y - t.a.y) - aby * (p.x - t.a.x);
  const d2 = bcx * (p.y - t.b.y) - bcy * (p.x - t.b.x);
  const d3 = cax * (p.y - t.c.y) - cay * (p.x - t.c.x);
  if (!Number.isFinite(d1) || !Number.isFinite(d2) || !Number.isFinite(d3)) {
    return false;
  }

  const area2 = Math.abs(abx * (t.c.y - t.a.y) - aby * (t.c.x - t.a.x));
  const perimSq = abx * abx + aby * aby + bcx * bcx + bcy * bcy + cax * cax + cay * cay;
  if (area2 <= EPSILON * perimSq) {
    // Degenerate (collinear or collapsed) triangle: check if p lies on any edge
    return (
      pointOnSegment2D(p.x, p.y, t.a.x, t.a.y, t.b.x, t.b.y) ||
      pointOnSegment2D(p.x, p.y, t.b.x, t.b.y, t.c.x, t.c.y) ||
      pointOnSegment2D(p.x, p.y, t.c.x, t.c.y, t.a.x, t.a.y)
    );
  }

  const hasNeg = d1 < 0 || d2 < 0 || d3 < 0;
  const hasPos = d1 > 0 || d2 > 0 || d3 > 0;
  return !(hasNeg && hasPos);
}

/** Returns `true` if line segment `s` is completely contained within triangle `t`. */
export function triangleContainsSegment(t: ReadonlyTriangle2D, s: ReadonlySegment2D): boolean {
  return triangleContainsPoint(t, s.start) && triangleContainsPoint(t, s.end);
}

/** Returns `true` if triangle `b` is completely contained within triangle `a`. */
export function triangleContainsTriangle(a: ReadonlyTriangle2D, b: ReadonlyTriangle2D): boolean {
  return (
    triangleContainsPoint(a, b.a) && triangleContainsPoint(a, b.b) && triangleContainsPoint(a, b.c)
  );
}

/** Returns `true` if circle `c` is completely contained within triangle `t` (`false` if circle is empty). */
export function triangleContainsCircle(t: ReadonlyTriangle2D, c: ReadonlyCircle): boolean {
  if (c.radius < 0) {
    return false;
  }
  if (!triangleContainsPoint(t, c.center)) {
    return false;
  }
  const rSq = c.radius * c.radius;
  const d0 = pointToSegmentDistSq2D(c.center.x, c.center.y, t.a.x, t.a.y, t.b.x, t.b.y);
  if (d0 < rSq) return false;
  const d1 = pointToSegmentDistSq2D(c.center.x, c.center.y, t.b.x, t.b.y, t.c.x, t.c.y);
  if (d1 < rSq) return false;
  const d2 = pointToSegmentDistSq2D(c.center.x, c.center.y, t.c.x, t.c.y, t.a.x, t.a.y);
  return d2 >= rSq;
}

/** Returns `true` if box `r` is completely contained within triangle `t` (`false` if rect is empty). */
export function triangleContainsAABB(t: ReadonlyTriangle2D, r: ReadonlyAABB2D): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  return (
    triangleContainsPoint(t, { x: r.min.x, y: r.min.y }) &&
    triangleContainsPoint(t, { x: r.max.x, y: r.min.y }) &&
    triangleContainsPoint(t, { x: r.max.x, y: r.max.y }) &&
    triangleContainsPoint(t, { x: r.min.x, y: r.max.y })
  );
}

/** Returns `true` if circles `a` and `b` overlap or touch (`false` if either is empty). */
export function circleIntersectsCircle(a: ReadonlyCircle, b: ReadonlyCircle): boolean {
  if (a.radius < 0 || b.radius < 0) {
    return false;
  }
  const rSum = a.radius + b.radius;
  const dx = b.center.x - a.center.x;
  const dy = b.center.y - a.center.y;
  return dx * dx + dy * dy <= rSum * rSum;
}

/** Returns `true` if circle `c` and box `r` overlap or touch (`false` if either is empty). */
export function circleIntersectsAABB(c: ReadonlyCircle, r: ReadonlyAABB2D): boolean {
  if (c.radius < 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  const clampedX = Math.max(r.min.x, Math.min(r.max.x, c.center.x));
  const clampedY = Math.max(r.min.y, Math.min(r.max.y, c.center.y));
  const dx = c.center.x - clampedX;
  const dy = c.center.y - clampedY;
  return dx * dx + dy * dy <= c.radius * c.radius;
}

/** Returns `true` if boxes `a` and `b` overlap or touch (`false` if either is empty). */
export function aabbIntersectsAABB(a: ReadonlyAABB2D, b: ReadonlyAABB2D): boolean {
  if (a.max.x < a.min.x || a.max.y < a.min.y || b.max.x < b.min.x || b.max.y < b.min.y) {
    return false;
  }
  return b.max.x >= a.min.x && b.min.x <= a.max.x && b.max.y >= a.min.y && b.min.y <= a.max.y;
}

/** Returns `true` if line segments `a` and `b` intersect or overlap. */
export function segmentIntersectsSegment(a: ReadonlySegment2D, b: ReadonlySegment2D): boolean {
  return (
    segmentIntersect2D(
      a.start.x,
      a.start.y,
      a.end.x,
      a.end.y,
      b.start.x,
      b.start.y,
      b.end.x,
      b.end.y,
    ) !== null
  );
}

/** Returns `true` if line segment `s` intersects or is inside circle `c` (`false` if empty). */
export function segmentIntersectsCircle(s: ReadonlySegment2D, c: ReadonlyCircle): boolean {
  if (c.radius < 0) {
    return false;
  }
  return Segment2D.distanceToPointSq(s, c.center) <= c.radius * c.radius;
}

/** Returns `true` if line segment `s` intersects or is inside box `r` (`false` if empty). */
export function segmentIntersectsAABB(s: ReadonlySegment2D, r: ReadonlyAABB2D): boolean {
  if (!(
    r.min.x <= r.max.x &&
    r.min.y <= r.max.y &&
    Number.isFinite(s.start.x) &&
    Number.isFinite(s.start.y) &&
    Number.isFinite(s.end.x) &&
    Number.isFinite(s.end.y)
  )) {
    return false;
  }
  const dx = s.end.x - s.start.x;
  const dy = s.end.y - s.start.y;
  let tMin = 0;
  let tMax = 1;

  if (dx === 0) {
    if (!(s.start.x >= r.min.x && s.start.x <= r.max.x)) return false;
  } else {
    const invD = 1 / dx;
    let t1 = (r.min.x - s.start.x) * invD;
    let t2 = (r.max.x - s.start.x) * invD;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
    }
    if (t1 > tMin) tMin = t1;
    if (t2 < tMax) tMax = t2;
    if (!(tMin <= tMax)) return false;
  }

  if (dy === 0) {
    if (!(s.start.y >= r.min.y && s.start.y <= r.max.y)) return false;
  } else {
    const invD = 1 / dy;
    let t1 = (r.min.y - s.start.y) * invD;
    let t2 = (r.max.y - s.start.y) * invD;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
    }
    if (t1 > tMin) tMin = t1;
    if (t2 < tMax) tMax = t2;
    if (!(tMin <= tMax)) return false;
  }

  return true;
}

/** Returns `true` if line segment `s` intersects or is inside triangle `t`. */
export function segmentIntersectsTriangle(s: ReadonlySegment2D, t: ReadonlyTriangle2D): boolean {
  if (triangleContainsPoint(t, s.start) || triangleContainsPoint(t, s.end)) {
    return true;
  }
  return (
    segmentIntersect2D(s.start.x, s.start.y, s.end.x, s.end.y, t.a.x, t.a.y, t.b.x, t.b.y) !==
      null ||
    segmentIntersect2D(s.start.x, s.start.y, s.end.x, s.end.y, t.b.x, t.b.y, t.c.x, t.c.y) !==
      null ||
    segmentIntersect2D(s.start.x, s.start.y, s.end.x, s.end.y, t.c.x, t.c.y, t.a.x, t.a.y) !== null
  );
}

/** Returns `true` if triangle `t` and circle `c` overlap or touch (`false` if circle is empty). */
export function triangleIntersectsCircle(t: ReadonlyTriangle2D, c: ReadonlyCircle): boolean {
  if (c.radius < 0) {
    return false;
  }
  const closest = Triangle2D.closestPointToPoint(t, c.center);
  const dx = c.center.x - closest.x;
  const dy = c.center.y - closest.y;
  return dx * dx + dy * dy <= c.radius * c.radius;
}

/** Returns `true` if triangle `t` and box `r` overlap or touch (`false` if rect is empty). */
export function triangleIntersectsAABB(t: ReadonlyTriangle2D, r: ReadonlyAABB2D): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  if (aabbContainsPoint(r, t.a) || aabbContainsPoint(r, t.b) || aabbContainsPoint(r, t.c)) {
    return true;
  }
  if (
    triangleContainsPoint(t, { x: r.min.x, y: r.min.y }) ||
    triangleContainsPoint(t, { x: r.max.x, y: r.min.y }) ||
    triangleContainsPoint(t, { x: r.max.x, y: r.max.y }) ||
    triangleContainsPoint(t, { x: r.min.x, y: r.max.y })
  ) {
    return true;
  }
  return (
    segmentIntersectsAABB({ start: t.a, end: t.b }, r) ||
    segmentIntersectsAABB({ start: t.b, end: t.c }, r) ||
    segmentIntersectsAABB({ start: t.c, end: t.a }, r)
  );
}

/** Returns `true` if triangles `a` and `b` overlap or touch. */
export function triangleIntersectsTriangle(a: ReadonlyTriangle2D, b: ReadonlyTriangle2D): boolean {
  if (
    triangleContainsPoint(a, b.a) ||
    triangleContainsPoint(a, b.b) ||
    triangleContainsPoint(a, b.c) ||
    triangleContainsPoint(b, a.a) ||
    triangleContainsPoint(b, a.b) ||
    triangleContainsPoint(b, a.c)
  ) {
    return true;
  }
  const aEdges: readonly [ReadonlyVec2, ReadonlyVec2][] = [
    [a.a, a.b],
    [a.b, a.c],
    [a.c, a.a],
  ];
  const bEdges: readonly [ReadonlyVec2, ReadonlyVec2][] = [
    [b.a, b.b],
    [b.b, b.c],
    [b.c, b.a],
  ];
  for (let i = 0; i < 3; i++) {
    const [p0, p1] = aEdges[i];
    for (let j = 0; j < 3; j++) {
      const [q0, q1] = bEdges[j];
      if (segmentIntersect2D(p0.x, p0.y, p1.x, p1.y, q0.x, q0.y, q1.x, q1.y) !== null) {
        return true;
      }
    }
  }
  return false;
}

/** Returns `true` if ray `ray` intersects circle `c` (`false` if empty). */
export function rayIntersectsCircle(ray: ReadonlyRay2D, c: ReadonlyCircle): boolean {
  return rayIntersectCircle(ray, c, discardVec2) !== null;
}

/** Returns `true` if ray `ray` intersects box `r` (`false` if empty). */
export function rayIntersectsAABB(ray: ReadonlyRay2D, r: ReadonlyAABB2D): boolean {
  return rayIntersectAABB(ray, r, discardVec2) !== null;
}

/** Returns `true` if ray `ray` intersects line segment `s`. */
export function rayIntersectsSegment(ray: ReadonlyRay2D, s: ReadonlySegment2D): boolean {
  return (
    rayIntersectSegmentParam(
      ray.origin.x,
      ray.origin.y,
      ray.direction.x,
      ray.direction.y,
      s.start.x,
      s.start.y,
      s.end.x,
      s.end.y,
    ) >= 0
  );
}

/** Returns `true` if ray `ray` intersects triangle `t`. */
export function rayIntersectsTriangle(ray: ReadonlyRay2D, t: ReadonlyTriangle2D): boolean {
  return rayIntersectTriangle(ray, t, discardVec2) !== null;
}

/** Returns `true` if rays `a` and `b` intersect. */
export function rayIntersectsRay(a: ReadonlyRay2D, b: ReadonlyRay2D): boolean {
  return rayIntersectRay(a, b, discardVec2) !== null;
}

/**
 * Computes the intersection point of line segments `a` and `b` into `out`, or `null` if disjoint.
 * For collinear overlapping segments, writes the overlap endpoint closest to `a.start`.
 */
export function segmentIntersectSegment(
  a: ReadonlySegment2D,
  b: ReadonlySegment2D,
  out = new Vec2(),
): Vec2 | null {
  return segmentIntersect2D(
    a.start.x,
    a.start.y,
    a.end.x,
    a.end.y,
    b.start.x,
    b.start.y,
    b.end.x,
    b.end.y,
    out,
  );
}

/**
 * Computes the nearest forward hit point of `ray` against circle `c` into `out`, or `null` if no hit.
 * If `ray.origin` is inside `c`, returns `ray.origin` (`t = 0`).
 */
export function rayIntersectCircle(
  ray: ReadonlyRay2D,
  c: ReadonlyCircle,
  out = new Vec2(),
): Vec2 | null {
  if (c.radius < 0) {
    return null;
  }
  const ocx = ray.origin.x - c.center.x;
  const ocy = ray.origin.y - c.center.y;
  const dx = ray.direction.x;
  const dy = ray.direction.y;
  const a = dx * dx + dy * dy;
  const b = ocx * dx + ocy * dy;
  const k = ocx * ocx + ocy * ocy - c.radius * c.radius;

  if (a === 0) {
    return k <= 0 ? out.set(ray.origin.x, ray.origin.y) : null;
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
  return out.set(ray.origin.x + dx * t, ray.origin.y + dy * t);
}

/**
 * Computes the nearest forward hit point of `ray` against box `r` into `out`, or `null` if no hit.
 * If `ray.origin` is inside `r`, returns `ray.origin` (`t = 0`).
 */
export function rayIntersectAABB(
  ray: ReadonlyRay2D,
  r: ReadonlyAABB2D,
  out = new Vec2(),
): Vec2 | null {
  if (r.max.x < r.min.x || r.max.y < r.min.y) {
    return null;
  }
  const ox = ray.origin.x;
  const oy = ray.origin.y;
  const dx = ray.direction.x;
  const dy = ray.direction.y;

  if (dx === 0 && dy === 0) {
    return aabbContainsPoint(r, ray.origin) ? out.set(ox, oy) : null;
  }

  let tMin = -Infinity;
  let tMax = Infinity;

  if (dx === 0) {
    if (ox < r.min.x || ox > r.max.x) return null;
  } else {
    const invD = 1 / dx;
    let t1 = (r.min.x - ox) * invD;
    let t2 = (r.max.x - ox) * invD;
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
    if (oy < r.min.y || oy > r.max.y) return null;
  } else {
    const invD = 1 / dy;
    let t1 = (r.min.y - oy) * invD;
    let t2 = (r.max.y - oy) * invD;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
    }
    if (t1 > tMin) tMin = t1;
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (tMax < 0) {
    return null;
  }
  const t = tMin >= 0 ? tMin : 0;
  return out.set(ox + dx * t, oy + dy * t);
}

/** Computes the hit point of `ray` against line segment `s` into `out`, or `null` if no hit. */
export function rayIntersectSegment(
  ray: ReadonlyRay2D,
  s: ReadonlySegment2D,
  out = new Vec2(),
): Vec2 | null {
  const t = rayIntersectSegmentParam(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    s.start.x,
    s.start.y,
    s.end.x,
    s.end.y,
  );
  if (t < 0) {
    return null;
  }
  return out.set(ray.origin.x + ray.direction.x * t, ray.origin.y + ray.direction.y * t);
}

/**
 * Computes the nearest forward hit point of `ray` against triangle `t` into `out`, or `null` if no hit.
 * If `ray.origin` is inside `t`, returns `ray.origin` (`t = 0`).
 */
export function rayIntersectTriangle(
  ray: ReadonlyRay2D,
  t: ReadonlyTriangle2D,
  out = new Vec2(),
): Vec2 | null {
  const ox = ray.origin.x;
  const oy = ray.origin.y;
  const dx = ray.direction.x;
  const dy = ray.direction.y;

  if (triangleContainsPoint(t, ray.origin)) {
    return out.set(ox, oy);
  }
  if (dx === 0 && dy === 0) {
    return null;
  }

  let bestT = Infinity;
  const t0 = rayIntersectSegmentParam(ox, oy, dx, dy, t.a.x, t.a.y, t.b.x, t.b.y);
  if (t0 >= 0 && t0 < bestT) bestT = t0;
  const t1 = rayIntersectSegmentParam(ox, oy, dx, dy, t.b.x, t.b.y, t.c.x, t.c.y);
  if (t1 >= 0 && t1 < bestT) bestT = t1;
  const t2 = rayIntersectSegmentParam(ox, oy, dx, dy, t.c.x, t.c.y, t.a.x, t.a.y);
  if (t2 >= 0 && t2 < bestT) bestT = t2;

  if (bestT === Infinity) {
    return null;
  }
  return out.set(ox + dx * bestT, oy + dy * bestT);
}

/** Computes the intersection point of rays `a` and `b` into `out`, or `null` if disjoint. */
export function rayIntersectRay(a: ReadonlyRay2D, b: ReadonlyRay2D, out = new Vec2()): Vec2 | null {
  const rx = a.direction.x;
  const ry = a.direction.y;
  const sx = b.direction.x;
  const sy = b.direction.y;
  const rxs = rx * sy - ry * sx;
  const qpx = b.origin.x - a.origin.x;
  const qpy = b.origin.y - a.origin.y;

  if (Math.abs(rxs) <= EPSILON) {
    const qpxr = qpx * ry - qpy * rx;
    if (Math.abs(qpxr) > EPSILON) {
      return null;
    }
    const rLenSq = rx * rx + ry * ry;
    const sLenSq = sx * sx + sy * sy;
    if (rLenSq === 0 && sLenSq === 0) {
      return qpx === 0 && qpy === 0 ? out.set(a.origin.x, a.origin.y) : null;
    }
    if (rLenSq > 0) {
      const tB = (qpx * rx + qpy * ry) / rLenSq;
      const sameDir = rx * sx + ry * sy >= 0;
      if (tB >= 0) {
        return out.set(b.origin.x, b.origin.y);
      }
      return sameDir ? out.set(a.origin.x, a.origin.y) : null;
    }
    const uA = (-qpx * sx - qpy * sy) / sLenSq;
    return uA >= 0 ? out.set(a.origin.x, a.origin.y) : null;
  }

  const t = (qpx * sy - qpy * sx) / rxs;
  const u = (qpx * ry - qpy * rx) / rxs;
  if (t >= -EPSILON && u >= -EPSILON) {
    const tc = t < 0 ? 0 : t;
    return out.set(a.origin.x + rx * tc, a.origin.y + ry * tc);
  }
  return null;
}
