import type { ReadonlyCapsule2D } from "../geometry/2d/Capsule2D.js";
import { Capsule2D } from "../geometry/2d/Capsule2D.js";
import type { ReadonlyCircle } from "../geometry/2d/Circle.js";
import type { ReadonlyEllipse } from "../geometry/2d/Ellipse.js";
import { Ellipse } from "../geometry/2d/Ellipse.js";
import type { ReadonlyLine2D } from "../geometry/2d/Line2D.js";
import { Line2D } from "../geometry/2d/Line2D.js";
import type { ReadonlyPolygon } from "../geometry/2d/Polygon.js";
import { Polygon } from "../geometry/2d/Polygon.js";
import type { ReadonlyRay2D } from "../geometry/2d/Ray2D.js";
import type { ReadonlySegment2D } from "../geometry/2d/Segment2D.js";
import { Segment2D } from "../geometry/2d/Segment2D.js";
import type { ReadonlyBox2D } from "../geometry/2d/Box2D.js";
import { Box2D } from "../geometry/2d/Box2D.js";
import type { ReadonlyTriangle2D } from "../geometry/2d/Triangle2D.js";
import { Triangle2D } from "../geometry/2d/Triangle2D.js";
import type { ReadonlyVec2 } from "../vector/Vec2.js";
import { Vec2 } from "../vector/Vec2.js";

const EPSILON = 1e-12;

function segmentToSegmentDistanceSq2D(
  ax: number,
  ay: number,
  bx: number,
  by: number,
  cx: number,
  cy: number,
  dx: number,
  dy: number,
): number {
  if (segmentIntersect2D(ax, ay, bx, by, cx, cy, dx, dy) !== null) {
    return 0;
  }
  const d1 = Segment2D.distanceToPoint(
    { start: { x: ax, y: ay }, end: { x: bx, y: by } },
    { x: cx, y: cy },
  );
  const d2 = Segment2D.distanceToPoint(
    { start: { x: ax, y: ay }, end: { x: bx, y: by } },
    { x: dx, y: dy },
  );
  const d3 = Segment2D.distanceToPoint(
    { start: { x: cx, y: cy }, end: { x: dx, y: dy } },
    { x: ax, y: ay },
  );
  const d4 = Segment2D.distanceToPoint(
    { start: { x: cx, y: cy }, end: { x: dx, y: dy } },
    { x: bx, y: by },
  );
  const m = Math.min(d1, d2, d3, d4);
  return m * m;
}

function pointOnSegment2D(
  px: number,
  py: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
): boolean {
  const minX = ax < bx ? ax : bx;
  const maxX = ax > bx ? ax : bx;
  const minY = ay < by ? ay : by;
  const maxY = ay > by ? ay : by;
  if (px < minX - EPSILON || px > maxX + EPSILON || py < minY - EPSILON || py > maxY + EPSILON) {
    return false;
  }
  const cross = (bx - ax) * (py - ay) - (by - ay) * (px - ax);
  return Math.abs(cross) <= EPSILON;
}

function segmentIntersect2D(
  ax: number,
  ay: number,
  bx: number,
  by: number,
  cx: number,
  cy: number,
  dx: number,
  dy: number,
  out?: Vec2,
): Vec2 | null {
  const rX = bx - ax;
  const rY = by - ay;
  const sX = dx - cx;
  const sY = dy - cy;
  const rxs = rX * sY - rY * sX;
  const qpx = cx - ax;
  const qpy = cy - ay;
  const qpxr = qpx * rY - qpy * rX;

  if (Math.abs(rxs) <= EPSILON) {
    if (Math.abs(qpxr) > EPSILON) {
      return null; // Parallel and non-collinear
    }
    // Collinear: project onto segment A
    const rLenSq = rX * rX + rY * rY;
    if (rLenSq === 0) {
      // Segment A is a point
      if (pointOnSegment2D(ax, ay, cx, cy, dx, dy)) {
        return (out ?? new Vec2()).set(ax, ay);
      }
      return null;
    }
    const t0 = (qpx * rX + qpy * rY) / rLenSq;
    const t1 = ((dx - ax) * rX + (dy - ay) * rY) / rLenSq;
    const tMin = Math.max(0, Math.min(t0, t1));
    const tMax = Math.min(1, Math.max(t0, t1));
    if (tMin <= tMax) {
      return (out ?? new Vec2()).set(ax + rX * tMin, ay + rY * tMin);
    }
    return null;
  }

  const t = (qpx * sY - qpy * sX) / rxs;
  const u = qpxr / rxs;
  if (t >= -EPSILON && t <= 1 + EPSILON && u >= -EPSILON && u <= 1 + EPSILON) {
    const tc = Math.max(0, Math.min(1, t));
    return (out ?? new Vec2()).set(ax + rX * tc, ay + rY * tc);
  }
  return null;
}

function rayIntersectSegmentParam(
  ox: number,
  oy: number,
  rx: number,
  ry: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
): number {
  const sx = bx - ax;
  const sy = by - ay;
  const rxs = rx * sy - ry * sx;
  const qpx = ax - ox;
  const qpy = ay - oy;

  if (Math.abs(rxs) <= EPSILON) {
    const qpxr = qpx * ry - qpy * rx;
    if (Math.abs(qpxr) > EPSILON) {
      return -1;
    }
    const rLenSq = rx * rx + ry * ry;
    if (rLenSq === 0) {
      return pointOnSegment2D(ox, oy, ax, ay, bx, by) ? 0 : -1;
    }
    const t0 = (qpx * rx + qpy * ry) / rLenSq;
    const t1 = ((bx - ox) * rx + (by - oy) * ry) / rLenSq;
    const tMin = Math.min(t0, t1);
    const tMax = Math.max(t0, t1);
    if (tMax < 0) {
      return -1;
    }
    return tMin >= 0 ? tMin : 0;
  }

  const t = (qpx * sy - qpy * sx) / rxs;
  const u = (qpx * ry - qpy * rx) / rxs;
  if (t >= -EPSILON && u >= -EPSILON && u <= 1 + EPSILON) {
    return t < 0 ? 0 : t;
  }
  return -1;
}

function lineIntersectSegmentParam(
  ox: number,
  oy: number,
  rx: number,
  ry: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
): number | null {
  const sx = bx - ax;
  const sy = by - ay;
  const rxs = rx * sy - ry * sx;
  const qpx = ax - ox;
  const qpy = ay - oy;

  if (Math.abs(rxs) <= EPSILON) {
    const qpxr = qpx * ry - qpy * rx;
    if (Math.abs(qpxr) > EPSILON) {
      return null;
    }
    const rLenSq = rx * rx + ry * ry;
    if (rLenSq === 0) {
      return pointOnSegment2D(ox, oy, ax, ay, bx, by) ? 0 : null;
    }
    const t0 = (qpx * rx + qpy * ry) / rLenSq;
    const t1 = ((bx - ox) * rx + (by - oy) * ry) / rLenSq;
    return Math.min(t0, t1);
  }

  const t = (qpx * sy - qpy * sx) / rxs;
  const u = (qpx * ry - qpy * rx) / rxs;
  if (u >= -EPSILON && u <= 1 + EPSILON) {
    return t;
  }
  return null;
}

/**
 * 2D collision detection utilities for containment, intersection, and hit-point queries.
 *
 * All queries treat boundaries inclusively (touching shapes return `true`) and
 * return `false` / `null` whenever any participating shape is empty.
 */
export class Collision2D {
  private constructor() {}

  //////// Containment

  /** Returns `true` if `p` is inside or on the boundary of circle `c` (`false` if empty). */
  static circleContainsPoint(c: ReadonlyCircle, p: ReadonlyVec2): boolean {
    if (c.radius < 0) {
      return false;
    }
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    return dx * dx + dy * dy <= c.radius * c.radius;
  }

  /** Returns `true` if circle `b` is completely contained within circle `a` (`false` if either is empty). */
  static circleContainsCircle(a: ReadonlyCircle, b: ReadonlyCircle): boolean {
    if (a.radius < 0 || b.radius < 0 || b.radius > a.radius) {
      return false;
    }
    const diff = a.radius - b.radius;
    const dx = b.center.x - a.center.x;
    const dy = b.center.y - a.center.y;
    return dx * dx + dy * dy <= diff * diff;
  }

  /** Returns `true` if box `r` is completely contained within circle `c` (`false` if either is empty). */
  static circleContainsBox(c: ReadonlyCircle, r: ReadonlyBox2D): boolean {
    if (c.radius < 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    const dx = Math.max(Math.abs(r.min.x - c.center.x), Math.abs(r.max.x - c.center.x));
    const dy = Math.max(Math.abs(r.min.y - c.center.y), Math.abs(r.max.y - c.center.y));
    return dx * dx + dy * dy <= c.radius * c.radius;
  }

  /** Returns `true` if line segment `s` is completely contained within circle `c` (`false` if empty). */
  static circleContainsSegment(c: ReadonlyCircle, s: ReadonlySegment2D): boolean {
    return Collision2D.circleContainsPoint(c, s.start) && Collision2D.circleContainsPoint(c, s.end);
  }

  /** Returns `true` if triangle `t` is completely contained within circle `c` (`false` if empty). */
  static circleContainsTriangle(c: ReadonlyCircle, t: ReadonlyTriangle2D): boolean {
    return (
      Collision2D.circleContainsPoint(c, t.a) &&
      Collision2D.circleContainsPoint(c, t.b) &&
      Collision2D.circleContainsPoint(c, t.c)
    );
  }

  /** Returns `true` if `p` is inside or on the boundary of box `r` (`false` if empty). */
  static boxContainsPoint(r: ReadonlyBox2D, p: ReadonlyVec2): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    return p.x >= r.min.x && p.x <= r.max.x && p.y >= r.min.y && p.y <= r.max.y;
  }

  /** Returns `true` if box `b` is completely contained within box `a` (`false` if either is empty). */
  static boxContainsBox(a: ReadonlyBox2D, b: ReadonlyBox2D): boolean {
    if (a.max.x < a.min.x || a.max.y < a.min.y || b.max.x < b.min.x || b.max.y < b.min.y) {
      return false;
    }
    return b.min.x >= a.min.x && b.max.x <= a.max.x && b.min.y >= a.min.y && b.max.y <= a.max.y;
  }

  /** Returns `true` if circle `c` is completely contained within box `r` (`false` if either is empty). */
  static boxContainsCircle(r: ReadonlyBox2D, c: ReadonlyCircle): boolean {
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
  static boxContainsSegment(r: ReadonlyBox2D, s: ReadonlySegment2D): boolean {
    return Collision2D.boxContainsPoint(r, s.start) && Collision2D.boxContainsPoint(r, s.end);
  }

  /** Returns `true` if triangle `t` is completely contained within box `r` (`false` if empty). */
  static boxContainsTriangle(r: ReadonlyBox2D, t: ReadonlyTriangle2D): boolean {
    return (
      Collision2D.boxContainsPoint(r, t.a) &&
      Collision2D.boxContainsPoint(r, t.b) &&
      Collision2D.boxContainsPoint(r, t.c)
    );
  }

  /** Returns `true` if `p` is inside or on the boundary of triangle `t` (independent of winding order). */
  static triangleContainsPoint(t: ReadonlyTriangle2D, p: ReadonlyVec2): boolean {
    const abx = t.b.x - t.a.x;
    const aby = t.b.y - t.a.y;
    const bcx = t.c.x - t.b.x;
    const bcy = t.c.y - t.b.y;
    const cax = t.a.x - t.c.x;
    const cay = t.a.y - t.c.y;

    const d1 = abx * (p.y - t.a.y) - aby * (p.x - t.a.x);
    const d2 = bcx * (p.y - t.b.y) - bcy * (p.x - t.b.x);
    const d3 = cax * (p.y - t.c.y) - cay * (p.x - t.c.x);

    const hasNeg = d1 < 0 || d2 < 0 || d3 < 0;
    const hasPos = d1 > 0 || d2 > 0 || d3 > 0;
    if (hasNeg && hasPos) {
      return false;
    }
    if (d1 === 0 && d2 === 0 && d3 === 0) {
      // Degenerate (collinear) triangle: check if p lies on any edge
      return (
        pointOnSegment2D(p.x, p.y, t.a.x, t.a.y, t.b.x, t.b.y) ||
        pointOnSegment2D(p.x, p.y, t.b.x, t.b.y, t.c.x, t.c.y) ||
        pointOnSegment2D(p.x, p.y, t.c.x, t.c.y, t.a.x, t.a.y)
      );
    }
    return true;
  }

  /** Returns `true` if line segment `s` is completely contained within triangle `t`. */
  static triangleContainsSegment(t: ReadonlyTriangle2D, s: ReadonlySegment2D): boolean {
    return (
      Collision2D.triangleContainsPoint(t, s.start) && Collision2D.triangleContainsPoint(t, s.end)
    );
  }

  /** Returns `true` if triangle `b` is completely contained within triangle `a`. */
  static triangleContainsTriangle(a: ReadonlyTriangle2D, b: ReadonlyTriangle2D): boolean {
    return (
      Collision2D.triangleContainsPoint(a, b.a) &&
      Collision2D.triangleContainsPoint(a, b.b) &&
      Collision2D.triangleContainsPoint(a, b.c)
    );
  }

  /** Returns `true` if circle `c` is completely contained within triangle `t` (`false` if circle is empty). */
  static triangleContainsCircle(t: ReadonlyTriangle2D, c: ReadonlyCircle): boolean {
    if (c.radius < 0) {
      return false;
    }
    if (!Collision2D.triangleContainsPoint(t, c.center)) {
      return false;
    }
    const rSq = c.radius * c.radius;
    const d0 = Segment2D.distanceToPointSq({ start: t.a, end: t.b }, c.center);
    if (d0 < rSq) return false;
    const d1 = Segment2D.distanceToPointSq({ start: t.b, end: t.c }, c.center);
    if (d1 < rSq) return false;
    const d2 = Segment2D.distanceToPointSq({ start: t.c, end: t.a }, c.center);
    return d2 >= rSq;
  }

  /** Returns `true` if box `r` is completely contained within triangle `t` (`false` if rect is empty). */
  static triangleContainsBox(t: ReadonlyTriangle2D, r: ReadonlyBox2D): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    return (
      Collision2D.triangleContainsPoint(t, { x: r.min.x, y: r.min.y }) &&
      Collision2D.triangleContainsPoint(t, { x: r.max.x, y: r.min.y }) &&
      Collision2D.triangleContainsPoint(t, { x: r.max.x, y: r.max.y }) &&
      Collision2D.triangleContainsPoint(t, { x: r.min.x, y: r.max.y })
    );
  }

  //////// Intersection (boolean)

  /** Returns `true` if circles `a` and `b` overlap or touch (`false` if either is empty). */
  static circleIntersectsCircle(a: ReadonlyCircle, b: ReadonlyCircle): boolean {
    if (a.radius < 0 || b.radius < 0) {
      return false;
    }
    const rSum = a.radius + b.radius;
    const dx = b.center.x - a.center.x;
    const dy = b.center.y - a.center.y;
    return dx * dx + dy * dy <= rSum * rSum;
  }

  /** Returns `true` if circle `c` and box `r` overlap or touch (`false` if either is empty). */
  static circleIntersectsBox(c: ReadonlyCircle, r: ReadonlyBox2D): boolean {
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
  static boxIntersectsBox(a: ReadonlyBox2D, b: ReadonlyBox2D): boolean {
    if (a.max.x < a.min.x || a.max.y < a.min.y || b.max.x < b.min.x || b.max.y < b.min.y) {
      return false;
    }
    return b.max.x >= a.min.x && b.min.x <= a.max.x && b.max.y >= a.min.y && b.min.y <= a.max.y;
  }

  /** Returns `true` if line segments `a` and `b` intersect or overlap. */
  static segmentIntersectsSegment(a: ReadonlySegment2D, b: ReadonlySegment2D): boolean {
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
  static segmentIntersectsCircle(s: ReadonlySegment2D, c: ReadonlyCircle): boolean {
    if (c.radius < 0) {
      return false;
    }
    return Segment2D.distanceToPointSq(s, c.center) <= c.radius * c.radius;
  }

  /** Returns `true` if line segment `s` intersects or is inside box `r` (`false` if empty). */
  static segmentIntersectsBox(s: ReadonlySegment2D, r: ReadonlyBox2D): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    const dx = s.end.x - s.start.x;
    const dy = s.end.y - s.start.y;
    let tMin = 0;
    let tMax = 1;

    if (dx === 0) {
      if (s.start.x < r.min.x || s.start.x > r.max.x) return false;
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
      if (tMin > tMax) return false;
    }

    if (dy === 0) {
      if (s.start.y < r.min.y || s.start.y > r.max.y) return false;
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
      if (tMin > tMax) return false;
    }

    return true;
  }

  /** Returns `true` if line segment `s` intersects or is inside triangle `t`. */
  static segmentIntersectsTriangle(s: ReadonlySegment2D, t: ReadonlyTriangle2D): boolean {
    if (
      Collision2D.triangleContainsPoint(t, s.start) ||
      Collision2D.triangleContainsPoint(t, s.end)
    ) {
      return true;
    }
    return (
      segmentIntersect2D(s.start.x, s.start.y, s.end.x, s.end.y, t.a.x, t.a.y, t.b.x, t.b.y) !==
        null ||
      segmentIntersect2D(s.start.x, s.start.y, s.end.x, s.end.y, t.b.x, t.b.y, t.c.x, t.c.y) !==
        null ||
      segmentIntersect2D(s.start.x, s.start.y, s.end.x, s.end.y, t.c.x, t.c.y, t.a.x, t.a.y) !==
        null
    );
  }

  /** Returns `true` if triangle `t` and circle `c` overlap or touch (`false` if circle is empty). */
  static triangleIntersectsCircle(t: ReadonlyTriangle2D, c: ReadonlyCircle): boolean {
    if (c.radius < 0) {
      return false;
    }
    const closest = Triangle2D.closestPointToPoint(t, c.center);
    const dx = c.center.x - closest.x;
    const dy = c.center.y - closest.y;
    return dx * dx + dy * dy <= c.radius * c.radius;
  }

  /** Returns `true` if triangle `t` and box `r` overlap or touch (`false` if rect is empty). */
  static triangleIntersectsBox(t: ReadonlyTriangle2D, r: ReadonlyBox2D): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    if (
      Collision2D.boxContainsPoint(r, t.a) ||
      Collision2D.boxContainsPoint(r, t.b) ||
      Collision2D.boxContainsPoint(r, t.c)
    ) {
      return true;
    }
    if (
      Collision2D.triangleContainsPoint(t, { x: r.min.x, y: r.min.y }) ||
      Collision2D.triangleContainsPoint(t, { x: r.max.x, y: r.min.y }) ||
      Collision2D.triangleContainsPoint(t, { x: r.max.x, y: r.max.y }) ||
      Collision2D.triangleContainsPoint(t, { x: r.min.x, y: r.max.y })
    ) {
      return true;
    }
    return (
      Collision2D.segmentIntersectsBox({ start: t.a, end: t.b }, r) ||
      Collision2D.segmentIntersectsBox({ start: t.b, end: t.c }, r) ||
      Collision2D.segmentIntersectsBox({ start: t.c, end: t.a }, r)
    );
  }

  /** Returns `true` if triangles `a` and `b` overlap or touch. */
  static triangleIntersectsTriangle(a: ReadonlyTriangle2D, b: ReadonlyTriangle2D): boolean {
    if (
      Collision2D.triangleContainsPoint(a, b.a) ||
      Collision2D.triangleContainsPoint(a, b.b) ||
      Collision2D.triangleContainsPoint(a, b.c) ||
      Collision2D.triangleContainsPoint(b, a.a) ||
      Collision2D.triangleContainsPoint(b, a.b) ||
      Collision2D.triangleContainsPoint(b, a.c)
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
  static rayIntersectsCircle(ray: ReadonlyRay2D, c: ReadonlyCircle): boolean {
    return Collision2D.rayIntersectCircle(ray, c) !== null;
  }

  /** Returns `true` if ray `ray` intersects box `r` (`false` if empty). */
  static rayIntersectsBox(ray: ReadonlyRay2D, r: ReadonlyBox2D): boolean {
    return Collision2D.rayIntersectBox(ray, r) !== null;
  }

  /** Returns `true` if ray `ray` intersects line segment `s`. */
  static rayIntersectsSegment(ray: ReadonlyRay2D, s: ReadonlySegment2D): boolean {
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
  static rayIntersectsTriangle(ray: ReadonlyRay2D, t: ReadonlyTriangle2D): boolean {
    return Collision2D.rayIntersectTriangle(ray, t) !== null;
  }

  /** Returns `true` if rays `a` and `b` intersect. */
  static rayIntersectsRay(a: ReadonlyRay2D, b: ReadonlyRay2D): boolean {
    return Collision2D.rayIntersectRay(a, b) !== null;
  }

  //////// Hit-point queries

  /**
   * Computes the intersection point of line segments `a` and `b` into `out`, or `null` if disjoint.
   * For collinear overlapping segments, writes the overlap endpoint closest to `a.start`.
   */
  static segmentIntersectSegment(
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
   * If `ray.origin` is inside `c`, returns the exit point on the perimeter.
   */
  static rayIntersectCircle(ray: ReadonlyRay2D, c: ReadonlyCircle, out = new Vec2()): Vec2 | null {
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
    const t = t0 >= 0 ? t0 : t1;
    return out.set(ray.origin.x + dx * t, ray.origin.y + dy * t);
  }

  /**
   * Computes the nearest forward hit point of `ray` against box `r` into `out`, or `null` if no hit.
   * If `ray.origin` is inside `r`, returns the exit point on the boundary.
   */
  static rayIntersectBox(ray: ReadonlyRay2D, r: ReadonlyBox2D, out = new Vec2()): Vec2 | null {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return null;
    }
    const ox = ray.origin.x;
    const oy = ray.origin.y;
    const dx = ray.direction.x;
    const dy = ray.direction.y;

    if (dx === 0 && dy === 0) {
      return Collision2D.boxContainsPoint(r, ray.origin) ? out.set(ox, oy) : null;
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
    const t = tMin >= 0 ? tMin : tMax;
    return out.set(ox + dx * t, oy + dy * t);
  }

  /** Computes the hit point of `ray` against line segment `s` into `out`, or `null` if no hit. */
  static rayIntersectSegment(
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
   * If `ray.origin` is inside `t`, returns the nearest exit point on an edge (or `origin` if direction is zero).
   */
  static rayIntersectTriangle(
    ray: ReadonlyRay2D,
    t: ReadonlyTriangle2D,
    out = new Vec2(),
  ): Vec2 | null {
    const ox = ray.origin.x;
    const oy = ray.origin.y;
    const dx = ray.direction.x;
    const dy = ray.direction.y;

    if (dx === 0 && dy === 0) {
      return Collision2D.triangleContainsPoint(t, ray.origin) ? out.set(ox, oy) : null;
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
  static rayIntersectRay(a: ReadonlyRay2D, b: ReadonlyRay2D, out = new Vec2()): Vec2 | null {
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

  //////// Capsule2D, Ellipse, and Polygon queries

  /** Returns `true` if `cap` contains `p`. */
  static capsuleContainsPoint(cap: ReadonlyCapsule2D, p: ReadonlyVec2): boolean {
    if (cap.radius < 0) {
      return false;
    }
    return Capsule2D.signedDistanceToPoint(cap, p) <= 0;
  }

  /** Returns `true` if `cap` completely contains circle `c`. */
  static capsuleContainsCircle(cap: ReadonlyCapsule2D, c: ReadonlyCircle): boolean {
    if (cap.radius < 0 || c.radius < 0 || c.radius > cap.radius) {
      return false;
    }
    return Capsule2D.signedDistanceToPoint(cap, c.center) <= -c.radius;
  }

  /** Returns `true` if `c` completely contains `cap`. */
  static circleContainsCapsule(c: ReadonlyCircle, cap: ReadonlyCapsule2D): boolean {
    if (c.radius < 0 || cap.radius < 0 || cap.radius > c.radius) {
      return false;
    }
    const maxDist = c.radius - cap.radius;
    const maxDistSq = maxDist * maxDist;
    const dsx = cap.start.x - c.center.x;
    const dsy = cap.start.y - c.center.y;
    const dex = cap.end.x - c.center.x;
    const dey = cap.end.y - c.center.y;
    return dsx * dsx + dsy * dsy <= maxDistSq && dex * dex + dey * dey <= maxDistSq;
  }

  /** Returns `true` if `r` completely contains `cap`. */
  static boxContainsCapsule(r: ReadonlyBox2D, cap: ReadonlyCapsule2D): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y || cap.radius < 0) {
      return false;
    }
    const bounds = Capsule2D.getBounds(cap, new Box2D());
    return Collision2D.boxContainsBox(r, bounds);
  }

  /** Returns `true` if `e` contains `p`. */
  static ellipseContainsPoint(e: ReadonlyEllipse, p: ReadonlyVec2): boolean {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return false;
    }
    const dx = p.x - e.center.x;
    const dy = p.y - e.center.y;
    const c = Math.cos(e.rotation);
    const s = Math.sin(e.rotation);
    const lx = dx * c + dy * s;
    const ly = -dx * s + dy * c;
    if (e.radiusX === 0 && e.radiusY === 0) {
      return lx === 0 && ly === 0;
    }
    if (e.radiusX === 0) {
      return Math.abs(lx) <= EPSILON && Math.abs(ly) <= e.radiusY;
    }
    if (e.radiusY === 0) {
      return Math.abs(ly) <= EPSILON && Math.abs(lx) <= e.radiusX;
    }
    const nx = lx / e.radiusX;
    const ny = ly / e.radiusY;
    return nx * nx + ny * ny <= 1;
  }

  /** Returns `true` if `r` completely contains `e`. */
  static boxContainsEllipse(r: ReadonlyBox2D, e: ReadonlyEllipse): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y || e.radiusX < 0 || e.radiusY < 0) {
      return false;
    }
    const bounds = Ellipse.getBounds(e, new Box2D());
    return Collision2D.boxContainsBox(r, bounds);
  }

  /** Returns `true` if `poly` contains `p`. */
  static polygonContainsPoint(poly: ReadonlyPolygon, p: ReadonlyVec2): boolean {
    if (poly.vertices.length < 3) {
      return false;
    }
    return Polygon.signedDistanceToPoint(poly, p) <= 0;
  }

  /** Returns `true` if `poly` completely contains circle `c`. */
  static polygonContainsCircle(poly: ReadonlyPolygon, c: ReadonlyCircle): boolean {
    if (poly.vertices.length < 3 || c.radius < 0) {
      return false;
    }
    return Polygon.signedDistanceToPoint(poly, c.center) <= -c.radius;
  }

  /** Returns `true` if `r` completely contains `poly`. */
  static boxContainsPolygon(r: ReadonlyBox2D, poly: ReadonlyPolygon): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y || poly.vertices.length === 0) {
      return false;
    }
    for (let i = 0; i < poly.vertices.length; i++) {
      if (!Collision2D.boxContainsPoint(r, poly.vertices[i])) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if `c` completely contains `poly`. */
  static circleContainsPolygon(c: ReadonlyCircle, poly: ReadonlyPolygon): boolean {
    if (c.radius < 0 || poly.vertices.length === 0) {
      return false;
    }
    for (let i = 0; i < poly.vertices.length; i++) {
      if (!Collision2D.circleContainsPoint(c, poly.vertices[i])) {
        return false;
      }
    }
    return true;
  }

  /** Returns `true` if `cap` intersects circle `c`. */
  static capsuleIntersectsCircle(cap: ReadonlyCapsule2D, c: ReadonlyCircle): boolean {
    if (cap.radius < 0 || c.radius < 0) {
      return false;
    }
    const d = Segment2D.distanceToPoint({ start: cap.start, end: cap.end }, c.center);
    return d <= cap.radius + c.radius;
  }

  /** Returns `true` if capsules `a` and `b` intersect. */
  static capsuleIntersectsCapsule(a: ReadonlyCapsule2D, b: ReadonlyCapsule2D): boolean {
    if (a.radius < 0 || b.radius < 0) {
      return false;
    }
    const rSum = a.radius + b.radius;
    const distSq = segmentToSegmentDistanceSq2D(
      a.start.x,
      a.start.y,
      a.end.x,
      a.end.y,
      b.start.x,
      b.start.y,
      b.end.x,
      b.end.y,
    );
    return distSq <= rSum * rSum;
  }

  /** Returns `true` if `cap` intersects line segment `s`. */
  static capsuleIntersectsSegment(cap: ReadonlyCapsule2D, s: ReadonlySegment2D): boolean {
    if (cap.radius < 0) {
      return false;
    }
    const distSq = segmentToSegmentDistanceSq2D(
      cap.start.x,
      cap.start.y,
      cap.end.x,
      cap.end.y,
      s.start.x,
      s.start.y,
      s.end.x,
      s.end.y,
    );
    return distSq <= cap.radius * cap.radius;
  }

  /** Returns `true` if `cap` intersects `Box2D` `r`. */
  static capsuleIntersectsBox(cap: ReadonlyCapsule2D, r: ReadonlyBox2D): boolean {
    if (cap.radius < 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    const seg = { start: cap.start, end: cap.end };
    if (Collision2D.segmentIntersectsBox(seg, r)) {
      return true;
    }
    const rSq = cap.radius * cap.radius;
    const edges: [number, number, number, number][] = [
      [r.min.x, r.min.y, r.max.x, r.min.y],
      [r.max.x, r.min.y, r.max.x, r.max.y],
      [r.max.x, r.max.y, r.min.x, r.max.y],
      [r.min.x, r.max.y, r.min.x, r.min.y],
    ];
    for (let i = 0; i < 4; i++) {
      const [cx, cy, dx, dy] = edges[i];
      if (
        segmentToSegmentDistanceSq2D(
          cap.start.x,
          cap.start.y,
          cap.end.x,
          cap.end.y,
          cx,
          cy,
          dx,
          dy,
        ) <= rSq
      ) {
        return true;
      }
    }
    return false;
  }

  /** Returns `true` if `e` intersects circle `c`. */
  static ellipseIntersectsCircle(e: ReadonlyEllipse, c: ReadonlyCircle): boolean {
    if (e.radiusX < 0 || e.radiusY < 0 || c.radius < 0) {
      return false;
    }
    return Ellipse.distanceToPoint(e, c.center) <= c.radius;
  }

  /** Returns `true` if `e` intersects line segment `s`. */
  static ellipseIntersectsSegment(e: ReadonlyEllipse, s: ReadonlySegment2D): boolean {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return false;
    }
    const c = Math.cos(e.rotation);
    const sinR = Math.sin(e.rotation);
    const dsx = s.start.x - e.center.x;
    const dsy = s.start.y - e.center.y;
    const dex = s.end.x - e.center.x;
    const dey = s.end.y - e.center.y;

    const lsx = dsx * c + dsy * sinR;
    const lsy = -dsx * sinR + dsy * c;
    const lex = dex * c + dey * sinR;
    const ley = -dex * sinR + dey * c;

    if (e.radiusX === 0 || e.radiusY === 0) {
      return (
        segmentToSegmentDistanceSq2D(
          lsx,
          lsy,
          lex,
          ley,
          -e.radiusX,
          -e.radiusY,
          e.radiusX,
          e.radiusY,
        ) <= EPSILON
      );
    }

    const usx = lsx / e.radiusX;
    const usy = lsy / e.radiusY;
    const uex = lex / e.radiusX;
    const uey = ley / e.radiusY;
    const d = Segment2D.distanceToPoint(
      { start: { x: usx, y: usy }, end: { x: uex, y: uey } },
      { x: 0, y: 0 },
    );
    return d <= 1;
  }

  /** Returns `true` if `e` intersects `Box2D` `r`. */
  static ellipseIntersectsBox(e: ReadonlyEllipse, r: ReadonlyBox2D): boolean {
    if (e.radiusX < 0 || e.radiusY < 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    if (Collision2D.boxContainsPoint(r, e.center)) {
      return true;
    }
    if (Collision2D.ellipseContainsPoint(e, r.min)) {
      return true;
    }
    const edges: ReadonlySegment2D[] = [
      { start: { x: r.min.x, y: r.min.y }, end: { x: r.max.x, y: r.min.y } },
      { start: { x: r.max.x, y: r.min.y }, end: { x: r.max.x, y: r.max.y } },
      { start: { x: r.max.x, y: r.max.y }, end: { x: r.min.x, y: r.max.y } },
      { start: { x: r.min.x, y: r.max.y }, end: { x: r.min.x, y: r.min.y } },
    ];
    for (let i = 0; i < 4; i++) {
      if (Collision2D.ellipseIntersectsSegment(e, edges[i])) {
        return true;
      }
    }
    return false;
  }

  /** Returns `true` if `poly` intersects line segment `s`. */
  static polygonIntersectsSegment(poly: ReadonlyPolygon, s: ReadonlySegment2D): boolean {
    const verts = poly.vertices;
    const n = verts.length;
    if (n === 0) {
      return false;
    }
    if (
      n >= 3 &&
      (Collision2D.polygonContainsPoint(poly, s.start) ||
        Collision2D.polygonContainsPoint(poly, s.end))
    ) {
      return true;
    }
    const edgeCount = n === 2 ? 1 : n;
    for (let i = 0; i < edgeCount; i++) {
      const a = verts[i];
      const b = verts[(i + 1) % n];
      if (segmentIntersect2D(s.start.x, s.start.y, s.end.x, s.end.y, a.x, a.y, b.x, b.y) !== null) {
        return true;
      }
    }
    return false;
  }

  /** Returns `true` if `poly` intersects circle `c`. */
  static polygonIntersectsCircle(poly: ReadonlyPolygon, c: ReadonlyCircle): boolean {
    if (poly.vertices.length === 0 || c.radius < 0) {
      return false;
    }
    return Polygon.distanceToPoint(poly, c.center) <= c.radius;
  }

  /** Returns `true` if `poly` intersects `Box2D` `r`. */
  static polygonIntersectsBox(poly: ReadonlyPolygon, r: ReadonlyBox2D): boolean {
    const verts = poly.vertices;
    const n = verts.length;
    if (n === 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    for (let i = 0; i < n; i++) {
      if (Collision2D.boxContainsPoint(r, verts[i])) {
        return true;
      }
    }
    if (n >= 3 && Collision2D.polygonContainsPoint(poly, r.min)) {
      return true;
    }
    const edgeCount = n === 2 ? 1 : n;
    for (let i = 0; i < edgeCount; i++) {
      if (Collision2D.segmentIntersectsBox({ start: verts[i], end: verts[(i + 1) % n] }, r)) {
        return true;
      }
    }
    return false;
  }

  /** Returns `true` if polygons `a` and `b` intersect (supports convex and simple concave polygons). */
  static polygonIntersectsPolygon(a: ReadonlyPolygon, b: ReadonlyPolygon): boolean {
    const va = a.vertices;
    const vb = b.vertices;
    const na = va.length;
    const nb = vb.length;
    if (na === 0 || nb === 0) {
      return false;
    }
    if (nb >= 3) {
      for (let i = 0; i < na; i++) {
        if (Collision2D.polygonContainsPoint(b, va[i])) {
          return true;
        }
      }
    }
    if (na >= 3) {
      for (let i = 0; i < nb; i++) {
        if (Collision2D.polygonContainsPoint(a, vb[i])) {
          return true;
        }
      }
    }
    const edgesA = na === 2 ? 1 : na;
    const edgesB = nb === 2 ? 1 : nb;
    for (let i = 0; i < edgesA; i++) {
      const a0 = va[i];
      const a1 = va[(i + 1) % na];
      for (let j = 0; j < edgesB; j++) {
        const b0 = vb[j];
        const b1 = vb[(j + 1) % nb];
        if (segmentIntersect2D(a0.x, a0.y, a1.x, a1.y, b0.x, b0.y, b1.x, b1.y) !== null) {
          return true;
        }
      }
    }
    return false;
  }

  /** Returns `true` if `ray` intersects `cap`. */
  static rayIntersectsCapsule(ray: ReadonlyRay2D, cap: ReadonlyCapsule2D): boolean {
    return Collision2D.rayIntersectCapsule(ray, cap) !== null;
  }

  /** Returns `true` if `ray` intersects `e`. */
  static rayIntersectsEllipse(ray: ReadonlyRay2D, e: ReadonlyEllipse): boolean {
    return Collision2D.rayIntersectEllipse(ray, e) !== null;
  }

  /** Returns `true` if `ray` intersects `poly`. */
  static rayIntersectsPolygon(ray: ReadonlyRay2D, poly: ReadonlyPolygon): boolean {
    return Collision2D.rayIntersectPolygon(ray, poly) !== null;
  }

  /** Computes the closest intersection point of `ray` with `cap` into `out`, or `null` if disjoint. */
  static rayIntersectCapsule(
    ray: ReadonlyRay2D,
    cap: ReadonlyCapsule2D,
    out = new Vec2(),
  ): Vec2 | null {
    if (cap.radius < 0) {
      return null;
    }
    if (Collision2D.capsuleContainsPoint(cap, ray.origin)) {
      return out.set(ray.origin.x, ray.origin.y);
    }

    const r = cap.radius;
    const rdx = ray.direction.x;
    const rdy = ray.direction.y;
    const dLenSq = rdx * rdx + rdy * rdy;
    if (dLenSq === 0) {
      return null;
    }

    let bestT = Infinity;

    // Test both endcap circles
    const checkCircle = (cx: number, cy: number): void => {
      const ox = ray.origin.x - cx;
      const oy = ray.origin.y - cy;
      const b = ox * rdx + oy * rdy;
      const c = ox * ox + oy * oy - r * r;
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

    checkCircle(cap.start.x, cap.start.y);
    checkCircle(cap.end.x, cap.end.y);

    // Test both parallel side segments offset by ±r along the segment normal
    const sx = cap.end.x - cap.start.x;
    const sy = cap.end.y - cap.start.y;
    const sLen = Math.hypot(sx, sy);
    if (sLen > 0) {
      const nx = (-sy / sLen) * r;
      const ny = (sx / sLen) * r;
      const tPos = rayIntersectSegmentParam(
        ray.origin.x,
        ray.origin.y,
        rdx,
        rdy,
        cap.start.x + nx,
        cap.start.y + ny,
        cap.end.x + nx,
        cap.end.y + ny,
      );
      if (tPos >= 0 && tPos < bestT) {
        bestT = tPos;
      }
      const tNeg = rayIntersectSegmentParam(
        ray.origin.x,
        ray.origin.y,
        rdx,
        rdy,
        cap.start.x - nx,
        cap.start.y - ny,
        cap.end.x - nx,
        cap.end.y - ny,
      );
      if (tNeg >= 0 && tNeg < bestT) {
        bestT = tNeg;
      }
    }

    if (bestT === Infinity) {
      return null;
    }
    return out.set(ray.origin.x + rdx * bestT, ray.origin.y + rdy * bestT);
  }

  /** Computes the closest intersection point of `ray` with `e` into `out`, or `null` if disjoint. */
  static rayIntersectEllipse(
    ray: ReadonlyRay2D,
    e: ReadonlyEllipse,
    out = new Vec2(),
  ): Vec2 | null {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return null;
    }
    if (Collision2D.ellipseContainsPoint(e, ray.origin)) {
      return out.set(ray.origin.x, ray.origin.y);
    }
    if (e.radiusX === 0 && e.radiusY === 0) {
      return null;
    }

    const c = Math.cos(e.rotation);
    const s = Math.sin(e.rotation);
    const dx = ray.origin.x - e.center.x;
    const dy = ray.origin.y - e.center.y;
    const lox = dx * c + dy * s;
    const loy = -dx * s + dy * c;
    const ldx = ray.direction.x * c + ray.direction.y * s;
    const ldy = -ray.direction.x * s + ray.direction.y * c;

    if (e.radiusX === 0 || e.radiusY === 0) {
      const t = rayIntersectSegmentParam(
        lox,
        loy,
        ldx,
        ldy,
        -e.radiusX,
        -e.radiusY,
        e.radiusX,
        e.radiusY,
      );
      if (t < 0) {
        return null;
      }
      return out.set(ray.origin.x + ray.direction.x * t, ray.origin.y + ray.direction.y * t);
    }

    const uox = lox / e.radiusX;
    const uoy = loy / e.radiusY;
    const udx = ldx / e.radiusX;
    const udy = ldy / e.radiusY;

    const a = udx * udx + udy * udy;
    if (a === 0) {
      return null;
    }
    const b = uox * udx + uoy * udy;
    const k = uox * uox + uoy * uoy - 1;
    const disc = b * b - a * k;
    if (disc < 0) {
      return null;
    }
    const sqrtDisc = Math.sqrt(disc);
    const t0 = (-b - sqrtDisc) / a;
    const t1 = (-b + sqrtDisc) / a;
    const t = t0 >= 0 ? t0 : t1 >= 0 ? t1 : -1;
    if (t < 0) {
      return null;
    }
    return out.set(ray.origin.x + ray.direction.x * t, ray.origin.y + ray.direction.y * t);
  }

  /** Computes the closest intersection point of `ray` with `poly` into `out`, or `null` if disjoint. */
  static rayIntersectPolygon(
    ray: ReadonlyRay2D,
    poly: ReadonlyPolygon,
    out = new Vec2(),
  ): Vec2 | null {
    const verts = poly.vertices;
    const n = verts.length;
    if (n === 0) {
      return null;
    }
    if (n >= 3 && Collision2D.polygonContainsPoint(poly, ray.origin)) {
      return out.set(ray.origin.x, ray.origin.y);
    }
    let bestT = Infinity;
    const edgeCount = n === 2 ? 1 : n;
    for (let i = 0; i < edgeCount; i++) {
      const a = verts[i];
      const b = verts[(i + 1) % n];
      const t = rayIntersectSegmentParam(
        ray.origin.x,
        ray.origin.y,
        ray.direction.x,
        ray.direction.y,
        a.x,
        a.y,
        b.x,
        b.y,
      );
      if (t >= 0 && t < bestT) {
        bestT = t;
      }
    }
    if (bestT === Infinity) {
      return null;
    }
    return out.set(ray.origin.x + ray.direction.x * bestT, ray.origin.y + ray.direction.y * bestT);
  }

  //////// Infinite Line2D queries

  /** Returns `true` if infinite lines `a` and `b` intersect (not parallel, or parallel and coincident). */
  static lineIntersectsLine(a: ReadonlyLine2D, b: ReadonlyLine2D): boolean {
    return Collision2D.lineIntersectLine(a, b) !== null;
  }

  /** Returns `true` if infinite line `l` intersects line segment `s`. */
  static lineIntersectsSegment(l: ReadonlyLine2D, s: ReadonlySegment2D): boolean {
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
  static lineIntersectsRay(l: ReadonlyLine2D, ray: ReadonlyRay2D): boolean {
    return Collision2D.lineIntersectRay(l, ray) !== null;
  }

  /** Returns `true` if infinite line `l` intersects circle `c` (`false` if empty). */
  static lineIntersectsCircle(l: ReadonlyLine2D, c: ReadonlyCircle): boolean {
    if (c.radius < 0) {
      return false;
    }
    return Line2D.distanceToPointSq(l, c.center) <= c.radius * c.radius;
  }

  /** Returns `true` if infinite line `l` intersects box `r` (`false` if empty). */
  static lineIntersectsBox(l: ReadonlyLine2D, r: ReadonlyBox2D): boolean {
    return Collision2D.lineIntersectBox(l, r) !== null;
  }

  /** Returns `true` if infinite line `l` intersects triangle `t`. */
  static lineIntersectsTriangle(l: ReadonlyLine2D, t: ReadonlyTriangle2D): boolean {
    return Collision2D.lineIntersectTriangle(l, t) !== null;
  }

  /** Returns `true` if infinite line `l` intersects capsule `cap` (`false` if empty). */
  static lineIntersectsCapsule(l: ReadonlyLine2D, cap: ReadonlyCapsule2D): boolean {
    return Collision2D.lineIntersectCapsule(l, cap) !== null;
  }

  /** Returns `true` if infinite line `l` intersects ellipse `e` (`false` if empty). */
  static lineIntersectsEllipse(l: ReadonlyLine2D, e: ReadonlyEllipse): boolean {
    return Collision2D.lineIntersectEllipse(l, e) !== null;
  }

  /** Returns `true` if infinite line `l` intersects polygon `poly`. */
  static lineIntersectsPolygon(l: ReadonlyLine2D, poly: ReadonlyPolygon): boolean {
    return Collision2D.lineIntersectPolygon(l, poly) !== null;
  }

  /**
   * Computes the intersection point of infinite lines `a` and `b` into `out`, or `null` if parallel and distinct.
   * For coincident lines, writes `a.origin`.
   */
  static lineIntersectLine(a: ReadonlyLine2D, b: ReadonlyLine2D, out = new Vec2()): Vec2 | null {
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
  static lineIntersectSegment(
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
  static lineIntersectRay(l: ReadonlyLine2D, ray: ReadonlyRay2D, out = new Vec2()): Vec2 | null {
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
  static lineIntersectCircle(l: ReadonlyLine2D, c: ReadonlyCircle, out = new Vec2()): Vec2 | null {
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
  static lineIntersectBox(l: ReadonlyLine2D, r: ReadonlyBox2D, out = new Vec2()): Vec2 | null {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return null;
    }
    const ox = l.origin.x;
    const oy = l.origin.y;
    const dx = l.direction.x;
    const dy = l.direction.y;

    if (dx === 0 && dy === 0) {
      return Collision2D.boxContainsPoint(r, l.origin) ? out.set(ox, oy) : null;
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
  static lineIntersectTriangle(
    l: ReadonlyLine2D,
    t: ReadonlyTriangle2D,
    out = new Vec2(),
  ): Vec2 | null {
    const ox = l.origin.x;
    const oy = l.origin.y;
    const dx = l.direction.x;
    const dy = l.direction.y;

    if (dx === 0 && dy === 0) {
      return Collision2D.triangleContainsPoint(t, l.origin) ? out.set(ox, oy) : null;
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
  static lineIntersectCapsule(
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
      return Collision2D.capsuleContainsPoint(cap, l.origin)
        ? out.set(l.origin.x, l.origin.y)
        : null;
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
  static lineIntersectEllipse(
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
  static lineIntersectPolygon(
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
        return Collision2D.polygonContainsPoint(poly, l.origin)
          ? out.set(l.origin.x, l.origin.y)
          : null;
      }
      if (n === 1) {
        return Math.abs(l.origin.x - verts[0].x) <= EPSILON &&
          Math.abs(l.origin.y - verts[0].y) <= EPSILON
          ? out.set(l.origin.x, l.origin.y)
          : null;
      }
      return pointOnSegment2D(
        l.origin.x,
        l.origin.y,
        verts[0].x,
        verts[0].y,
        verts[1].x,
        verts[1].y,
      )
        ? out.set(l.origin.x, l.origin.y)
        : null;
    }
    if (n === 1) {
      const vx = verts[0].x - l.origin.x;
      const vy = verts[0].y - l.origin.y;
      const cross = vx * dy - vy * dx;
      return Math.abs(cross) <= EPSILON * Math.hypot(dx, dy)
        ? out.set(verts[0].x, verts[0].y)
        : null;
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
}
