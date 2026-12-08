import type { ReadonlyAABB2D } from "../../geometry/2d/AABB2D.js";
import type { ReadonlyCapsule2D } from "../../geometry/2d/Capsule2D.js";
import type { ReadonlyCircle } from "../../geometry/2d/Circle.js";
import type { ReadonlyEllipse } from "../../geometry/2d/Ellipse.js";
import type { ReadonlyLine2D } from "../../geometry/2d/Line2D.js";
import type { ReadonlyPolygon } from "../../geometry/2d/Polygon.js";
import type { ReadonlyRay2D } from "../../geometry/2d/Ray2D.js";
import type { ReadonlySegment2D } from "../../geometry/2d/Segment2D.js";
import type { ReadonlyTriangle2D } from "../../geometry/2d/Triangle2D.js";
import { Line2D } from "../../geometry/2d/Line2D.js";
import { Vec2 } from "../../linear/Vec2.js";
import { EPSILON, discardVec2, lineIntersectSegmentParam, pointOnSegment2D } from "./_helpers.js";
import { aabbContainsPoint, triangleContainsPoint } from "./primitives.js";
import { capsuleContainsPoint, polygonContainsPoint } from "./shapes.js";

/** Returns `true` if infinite lines `a` and `b` intersect (not parallel, or parallel and coincident). */
export function lineIntersectsLine(a: ReadonlyLine2D, b: ReadonlyLine2D): boolean {
  return lineIntersectLine(a, b, discardVec2) !== null;
}

/** Returns `true` if infinite line `l` intersects line segment `s`. */
export function lineIntersectsSegment(l: ReadonlyLine2D, s: ReadonlySegment2D): boolean {
  return (
    lineIntersectSegmentParam(
      l.origin.x,
      l.origin.y,
      l.direction.x,
      l.direction.y,
      s.start.x,
      s.start.y,
      s.end.x,
      s.end.y,
    ) !== null
  );
}

/** Returns `true` if infinite line `l` intersects ray `ray`. */
export function lineIntersectsRay(l: ReadonlyLine2D, ray: ReadonlyRay2D): boolean {
  return lineIntersectRay(l, ray, discardVec2) !== null;
}

/** Returns `true` if infinite line `l` intersects circle `c` (`false` if empty). */
export function lineIntersectsCircle(l: ReadonlyLine2D, c: ReadonlyCircle): boolean {
  if (c.radius < 0) {
    return false;
  }
  return Line2D.distanceToPointSq(l, c.center) <= c.radius * c.radius;
}

/** Returns `true` if infinite line `l` intersects box `r` (`false` if empty). */
export function lineIntersectsAABB(l: ReadonlyLine2D, r: ReadonlyAABB2D): boolean {
  return lineIntersectAABB(l, r, discardVec2) !== null;
}

/** Returns `true` if infinite line `l` intersects triangle `t`. */
export function lineIntersectsTriangle(l: ReadonlyLine2D, t: ReadonlyTriangle2D): boolean {
  return lineIntersectTriangle(l, t, discardVec2) !== null;
}

/** Returns `true` if infinite line `l` intersects capsule `cap` (`false` if empty). */
export function lineIntersectsCapsule(l: ReadonlyLine2D, cap: ReadonlyCapsule2D): boolean {
  return lineIntersectCapsule(l, cap, discardVec2) !== null;
}

/** Returns `true` if infinite line `l` intersects ellipse `e` (`false` if empty). */
export function lineIntersectsEllipse(l: ReadonlyLine2D, e: ReadonlyEllipse): boolean {
  return lineIntersectEllipse(l, e, discardVec2) !== null;
}

/** Returns `true` if infinite line `l` intersects polygon `poly`. */
export function lineIntersectsPolygon(l: ReadonlyLine2D, poly: ReadonlyPolygon): boolean {
  return lineIntersectPolygon(l, poly, discardVec2) !== null;
}

/**
 * Computes the intersection point of infinite lines `a` and `b` into `out`, or `null` if parallel and distinct.
 * For coincident lines, writes `a.origin`.
 */
export function lineIntersectLine(
  a: ReadonlyLine2D,
  b: ReadonlyLine2D,
  out = new Vec2(),
): Vec2 | null {
  const rx = a.direction.x;
  const ry = a.direction.y;
  const sx = b.direction.x;
  const sy = b.direction.y;
  const rxs = rx * sy - ry * sx;
  const qpx = b.origin.x - a.origin.x;
  const qpy = b.origin.y - a.origin.y;

  if (Math.abs(rxs) <= EPSILON) {
    const rLenSq = rx * rx + ry * ry;
    const sLenSq = sx * sx + sy * sy;
    if (rLenSq === 0 && sLenSq === 0) {
      return qpx === 0 && qpy === 0 ? out.set(a.origin.x, a.origin.y) : null;
    }
    if (rLenSq > 0) {
      const qpxr = qpx * ry - qpy * rx;
      if (Math.abs(qpxr) > EPSILON) {
        return null;
      }
      return sLenSq === 0 ? out.set(b.origin.x, b.origin.y) : out.set(a.origin.x, a.origin.y);
    }
    const qpxs = qpx * sy - qpy * sx;
    return Math.abs(qpxs) <= EPSILON ? out.set(a.origin.x, a.origin.y) : null;
  }

  const t = (qpx * sy - qpy * sx) / rxs;
  return out.set(a.origin.x + rx * t, a.origin.y + ry * t);
}

/**
 * Computes the intersection point of infinite line `l` with line segment `s` into `out`, or `null` if disjoint.
 * For a collinear segment, writes the endpoint with minimum parameter along `l.direction`.
 */
export function lineIntersectSegment(
  l: ReadonlyLine2D,
  s: ReadonlySegment2D,
  out = new Vec2(),
): Vec2 | null {
  const t = lineIntersectSegmentParam(
    l.origin.x,
    l.origin.y,
    l.direction.x,
    l.direction.y,
    s.start.x,
    s.start.y,
    s.end.x,
    s.end.y,
  );
  if (t === null) {
    return null;
  }
  return out.set(l.origin.x + l.direction.x * t, l.origin.y + l.direction.y * t);
}

/**
 * Computes the intersection point of infinite line `l` with ray `ray` into `out`, or `null` if disjoint.
 * For a collinear ray, writes `ray.origin`.
 */
export function lineIntersectRay(
  l: ReadonlyLine2D,
  ray: ReadonlyRay2D,
  out = new Vec2(),
): Vec2 | null {
  const rx = l.direction.x;
  const ry = l.direction.y;
  const sx = ray.direction.x;
  const sy = ray.direction.y;
  const rxs = rx * sy - ry * sx;
  const qpx = ray.origin.x - l.origin.x;
  const qpy = ray.origin.y - l.origin.y;

  if (Math.abs(rxs) <= EPSILON) {
    const rLenSq = rx * rx + ry * ry;
    const sLenSq = sx * sx + sy * sy;
    if (rLenSq === 0 && sLenSq === 0) {
      return qpx === 0 && qpy === 0 ? out.set(l.origin.x, l.origin.y) : null;
    }
    if (rLenSq > 0) {
      const qpxr = qpx * ry - qpy * rx;
      return Math.abs(qpxr) <= EPSILON ? out.set(ray.origin.x, ray.origin.y) : null;
    }
    const qpxs = qpx * sy - qpy * sx;
    if (Math.abs(qpxs) > EPSILON) {
      return null;
    }
    const uA = (-qpx * sx - qpy * sy) / sLenSq;
    return uA >= 0 ? out.set(l.origin.x, l.origin.y) : null;
  }

  const t = (qpx * sy - qpy * sx) / rxs;
  const u = (qpx * ry - qpy * rx) / rxs;
  if (u >= -EPSILON) {
    return out.set(l.origin.x + rx * t, l.origin.y + ry * t);
  }
  return null;
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against circle `c` into `out`, or `null` if disjoint.
 */
export function lineIntersectCircle(
  l: ReadonlyLine2D,
  c: ReadonlyCircle,
  out = new Vec2(),
): Vec2 | null {
  if (c.radius < 0) {
    return null;
  }
  const ocx = l.origin.x - c.center.x;
  const ocy = l.origin.y - c.center.y;
  const dx = l.direction.x;
  const dy = l.direction.y;
  const a = dx * dx + dy * dy;
  const b = ocx * dx + ocy * dy;
  const k = ocx * ocx + ocy * ocy - c.radius * c.radius;

  if (a === 0) {
    return k <= 0 ? out.set(l.origin.x, l.origin.y) : null;
  }

  const disc = b * b - a * k;
  if (disc < 0) {
    return null;
  }
  const t = (-b - Math.sqrt(disc)) / a;
  return out.set(l.origin.x + dx * t, l.origin.y + dy * t);
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against box `r` into `out`, or `null` if disjoint.
 */
export function lineIntersectAABB(
  l: ReadonlyLine2D,
  r: ReadonlyAABB2D,
  out = new Vec2(),
): Vec2 | null {
  if (r.max.x < r.min.x || r.max.y < r.min.y) {
    return null;
  }
  const ox = l.origin.x;
  const oy = l.origin.y;
  const dx = l.direction.x;
  const dy = l.direction.y;

  if (dx === 0 && dy === 0) {
    return aabbContainsPoint(r, l.origin) ? out.set(ox, oy) : null;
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

  return out.set(ox + dx * tMin, oy + dy * tMin);
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against triangle `t` into `out`, or `null` if disjoint.
 */
export function lineIntersectTriangle(
  l: ReadonlyLine2D,
  t: ReadonlyTriangle2D,
  out = new Vec2(),
): Vec2 | null {
  const ox = l.origin.x;
  const oy = l.origin.y;
  const dx = l.direction.x;
  const dy = l.direction.y;

  if (dx === 0 && dy === 0) {
    return triangleContainsPoint(t, l.origin) ? out.set(ox, oy) : null;
  }

  let bestT = Infinity;
  const t0 = lineIntersectSegmentParam(ox, oy, dx, dy, t.a.x, t.a.y, t.b.x, t.b.y);
  if (t0 !== null && t0 < bestT) bestT = t0;
  const t1 = lineIntersectSegmentParam(ox, oy, dx, dy, t.b.x, t.b.y, t.c.x, t.c.y);
  if (t1 !== null && t1 < bestT) bestT = t1;
  const t2 = lineIntersectSegmentParam(ox, oy, dx, dy, t.c.x, t.c.y, t.a.x, t.a.y);
  if (t2 !== null && t2 < bestT) bestT = t2;

  if (bestT === Infinity) {
    return null;
  }
  return out.set(ox + dx * bestT, oy + dy * bestT);
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against capsule `cap` into `out`, or `null` if disjoint.
 */
export function lineIntersectCapsule(
  l: ReadonlyLine2D,
  cap: ReadonlyCapsule2D,
  out = new Vec2(),
): Vec2 | null {
  if (cap.radius < 0) {
    return null;
  }
  const r = cap.radius;
  const rdx = l.direction.x;
  const rdy = l.direction.y;
  const dLenSq = rdx * rdx + rdy * rdy;
  if (dLenSq === 0) {
    return capsuleContainsPoint(cap, l.origin) ? out.set(l.origin.x, l.origin.y) : null;
  }

  let bestT = Infinity;

  const checkCircle = (cx: number, cy: number): void => {
    const ox = l.origin.x - cx;
    const oy = l.origin.y - cy;
    const b = ox * rdx + oy * rdy;
    const c = ox * ox + oy * oy - r * r;
    const disc = b * b - dLenSq * c;
    if (disc < 0) {
      return;
    }
    const t = (-b - Math.sqrt(disc)) / dLenSq;
    if (t < bestT) {
      bestT = t;
    }
  };

  checkCircle(cap.start.x, cap.start.y);
  checkCircle(cap.end.x, cap.end.y);

  const sx = cap.end.x - cap.start.x;
  const sy = cap.end.y - cap.start.y;
  const sLen = Math.hypot(sx, sy);
  if (sLen > 0) {
    const nx = (-sy / sLen) * r;
    const ny = (sx / sLen) * r;
    const tPos = lineIntersectSegmentParam(
      l.origin.x,
      l.origin.y,
      rdx,
      rdy,
      cap.start.x + nx,
      cap.start.y + ny,
      cap.end.x + nx,
      cap.end.y + ny,
    );
    if (tPos !== null && tPos < bestT) {
      bestT = tPos;
    }
    const tNeg = lineIntersectSegmentParam(
      l.origin.x,
      l.origin.y,
      rdx,
      rdy,
      cap.start.x - nx,
      cap.start.y - ny,
      cap.end.x - nx,
      cap.end.y - ny,
    );
    if (tNeg !== null && tNeg < bestT) {
      bestT = tNeg;
    }
  }

  if (bestT === Infinity) {
    return null;
  }
  return out.set(l.origin.x + rdx * bestT, l.origin.y + rdy * bestT);
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against ellipse `e` into `out`, or `null` if disjoint.
 */
export function lineIntersectEllipse(
  l: ReadonlyLine2D,
  e: ReadonlyEllipse,
  out = new Vec2(),
): Vec2 | null {
  if (e.radiusX < 0 || e.radiusY < 0) {
    return null;
  }
  const c = Math.cos(e.rotation);
  const s = Math.sin(e.rotation);
  const dx = l.origin.x - e.center.x;
  const dy = l.origin.y - e.center.y;
  const lox = dx * c + dy * s;
  const loy = -dx * s + dy * c;
  const ldx = l.direction.x * c + l.direction.y * s;
  const ldy = -l.direction.x * s + l.direction.y * c;

  if (e.radiusX === 0 && e.radiusY === 0) {
    const dLenSq = ldx * ldx + ldy * ldy;
    if (dLenSq === 0) {
      return Math.abs(lox) <= EPSILON && Math.abs(loy) <= EPSILON
        ? out.set(e.center.x, e.center.y)
        : null;
    }
    const cross = lox * ldy - loy * ldx;
    if (Math.abs(cross) > EPSILON * Math.sqrt(dLenSq)) {
      return null;
    }
    return out.set(e.center.x, e.center.y);
  }

  if (e.radiusX === 0 || e.radiusY === 0) {
    const t = lineIntersectSegmentParam(
      lox,
      loy,
      ldx,
      ldy,
      -e.radiusX,
      -e.radiusY,
      e.radiusX,
      e.radiusY,
    );
    if (t === null) {
      return null;
    }
    return out.set(l.origin.x + l.direction.x * t, l.origin.y + l.direction.y * t);
  }

  const uox = lox / e.radiusX;
  const uoy = loy / e.radiusY;
  const udx = ldx / e.radiusX;
  const udy = ldy / e.radiusY;

  const a = udx * udx + udy * udy;
  const k = uox * uox + uoy * uoy - 1;
  if (a === 0) {
    return k <= 0 ? out.set(l.origin.x, l.origin.y) : null;
  }
  const b = uox * udx + uoy * udy;
  const disc = b * b - a * k;
  if (disc < 0) {
    return null;
  }
  const t = (-b - Math.sqrt(disc)) / a;
  return out.set(l.origin.x + l.direction.x * t, l.origin.y + l.direction.y * t);
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against polygon `poly` into `out`, or `null` if disjoint.
 */
export function lineIntersectPolygon(
  l: ReadonlyLine2D,
  poly: ReadonlyPolygon,
  out = new Vec2(),
): Vec2 | null {
  const verts = poly.vertices;
  const n = verts.length;
  if (n === 0) {
    return null;
  }
  const dx = l.direction.x;
  const dy = l.direction.y;
  if (dx === 0 && dy === 0) {
    if (n >= 3) {
      return polygonContainsPoint(poly, l.origin) ? out.set(l.origin.x, l.origin.y) : null;
    }
    if (n === 1) {
      return Math.abs(l.origin.x - verts[0].x) <= EPSILON &&
        Math.abs(l.origin.y - verts[0].y) <= EPSILON
        ? out.set(l.origin.x, l.origin.y)
        : null;
    }
    return pointOnSegment2D(l.origin.x, l.origin.y, verts[0].x, verts[0].y, verts[1].x, verts[1].y)
      ? out.set(l.origin.x, l.origin.y)
      : null;
  }
  if (n === 1) {
    const vx = verts[0].x - l.origin.x;
    const vy = verts[0].y - l.origin.y;
    const cross = vx * dy - vy * dx;
    return Math.abs(cross) <= EPSILON * Math.hypot(dx, dy) ? out.set(verts[0].x, verts[0].y) : null;
  }
  let bestT = Infinity;
  const edgeCount = n === 2 ? 1 : n;
  for (let i = 0; i < edgeCount; i++) {
    const a = verts[i];
    const b = verts[(i + 1) % n];
    const t = lineIntersectSegmentParam(l.origin.x, l.origin.y, dx, dy, a.x, a.y, b.x, b.y);
    if (t !== null && t < bestT) {
      bestT = t;
    }
  }
  if (bestT === Infinity) {
    return null;
  }
  return out.set(l.origin.x + dx * bestT, l.origin.y + dy * bestT);
}
