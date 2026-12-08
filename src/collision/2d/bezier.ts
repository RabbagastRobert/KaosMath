import type { ReadonlyBezier2D } from "../../curves/Bezier2D.js";
import type { ReadonlyAABB2D } from "../../geometry/2d/AABB2D.js";
import type { ReadonlyCapsule2D } from "../../geometry/2d/Capsule2D.js";
import type { ReadonlyCircle } from "../../geometry/2d/Circle.js";
import type { ReadonlyEllipse } from "../../geometry/2d/Ellipse.js";
import type { ReadonlyLine2D } from "../../geometry/2d/Line2D.js";
import type { ReadonlyPolygon } from "../../geometry/2d/Polygon.js";
import type { ReadonlyRay2D } from "../../geometry/2d/Ray2D.js";
import type { ReadonlySegment2D } from "../../geometry/2d/Segment2D.js";
import type { ReadonlyTriangle2D } from "../../geometry/2d/Triangle2D.js";
import type { ReadonlyVec2 } from "../../linear/Vec2.js";
import { Bezier2D } from "../../curves/Bezier2D.js";
import { Vec2 } from "../../linear/Vec2.js";
import {
  EPSILON,
  bezierIntersectsBezier2DRec,
  bezierIntersectsCapsule2DRec,
  bezierIntersectsCircle2DRec,
  convexContainsBezier2D,
  discardVec2,
  linearIntersectBezier2D,
  solveCubicInUnitInterval,
} from "./_helpers.js";
import {
  aabbContainsAABB,
  aabbContainsPoint,
  aabbIntersectsAABB,
  circleContainsPoint,
  triangleContainsPoint,
} from "./primitives.js";
import { capsuleContainsPoint, ellipseContainsPoint, polygonContainsPoint } from "./shapes.js";

/** Returns `true` if `p` lies on Bézier curve `b` within `epsilon`. */
export function bezierContainsPoint(
  b: ReadonlyBezier2D,
  p: ReadonlyVec2,
  epsilon = Bezier2D.EPSILON,
): boolean {
  if (epsilon < 0) {
    return false;
  }
  return Bezier2D.distanceToPointSq(b, p) <= epsilon * epsilon;
}

/** Returns `true` if `AABB2D` `r` fully contains Bézier curve `b`. */
export function aabbContainsBezier(r: ReadonlyAABB2D, b: ReadonlyBezier2D): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  const bounds = Bezier2D.getBounds(b);
  return aabbContainsAABB(r, bounds);
}

/** Returns `true` if circle `c` fully contains Bézier curve `b`. */
export function circleContainsBezier(c: ReadonlyCircle, b: ReadonlyBezier2D): boolean {
  if (c.radius < 0) {
    return false;
  }
  return convexContainsBezier2D(b, (p) => circleContainsPoint(c, p));
}

/** Returns `true` if triangle `t` fully contains Bézier curve `b`. */
export function triangleContainsBezier(t: ReadonlyTriangle2D, b: ReadonlyBezier2D): boolean {
  return convexContainsBezier2D(b, (p) => triangleContainsPoint(t, p));
}

/** Returns `true` if capsule `cap` fully contains Bézier curve `b`. */
export function capsuleContainsBezier(cap: ReadonlyCapsule2D, b: ReadonlyBezier2D): boolean {
  if (cap.radius < 0) {
    return false;
  }
  return convexContainsBezier2D(b, (p) => capsuleContainsPoint(cap, p));
}

/** Returns `true` if ellipse `e` fully contains Bézier curve `b`. */
export function ellipseContainsBezier(e: ReadonlyEllipse, b: ReadonlyBezier2D): boolean {
  if (e.radiusX < 0 || e.radiusY < 0) {
    return false;
  }
  return convexContainsBezier2D(b, (p) => ellipseContainsPoint(e, p));
}

/** Returns `true` if polygon `poly` fully contains Bézier curve `b` (supports concave polygons). */
export function polygonContainsBezier(poly: ReadonlyPolygon, b: ReadonlyBezier2D): boolean {
  const verts = poly.vertices;
  const n = verts.length;
  if (n < 3) {
    return false;
  }
  if (!polygonContainsPoint(poly, b.p0) || !polygonContainsPoint(poly, b.p3)) {
    return false;
  }
  // Sample midpoint as well to catch curves whose endpoints lie on boundary and arc outward
  if (!polygonContainsPoint(poly, Bezier2D.at(b, 0.5))) {
    return false;
  }
  // Check if the curve crosses outside any polygon edge
  const tmp = new Vec2();
  for (let i = 0; i < n; i++) {
    const a = verts[i];
    const next = verts[(i + 1) % n];
    const dx = next.x - a.x;
    const dy = next.y - a.y;
    const lenSq = dx * dx + dy * dy;
    if (lenSq <= EPSILON) {
      continue;
    }
    const invLen = 1 / Math.sqrt(lenSq);
    const nx = -dy * invLen;
    const ny = dx * invLen;
    const d0 = (b.p0.x - a.x) * nx + (b.p0.y - a.y) * ny;
    const d1 = (b.p1.x - a.x) * nx + (b.p1.y - a.y) * ny;
    const d2 = (b.p2.x - a.x) * nx + (b.p2.y - a.y) * ny;
    const d3 = (b.p3.x - a.x) * nx + (b.p3.y - a.y) * ny;
    const roots = solveCubicInUnitInterval(
      -d0 + 3 * d1 - 3 * d2 + d3,
      3 * d0 - 6 * d1 + 3 * d2,
      -3 * d0 + 3 * d1,
      d0,
    );
    for (let j = 0; j < roots.length; j++) {
      const t = roots[j];
      Bezier2D.at(b, t, tmp);
      const u = ((tmp.x - a.x) * dx + (tmp.y - a.y) * dy) / lenSq;
      if (u >= -1e-9 && u <= 1 + 1e-9) {
        // Verify curve stays inside on both sides of the edge contact
        const tPrev = Math.max(0, t - 1e-4);
        const tNext = Math.min(1, t + 1e-4);
        if (
          !polygonContainsPoint(poly, Bezier2D.at(b, tPrev, tmp)) ||
          !polygonContainsPoint(poly, Bezier2D.at(b, tNext, tmp))
        ) {
          return false;
        }
      }
    }
  }
  return true;
}

/** Returns `true` if Bézier curves `a` and `b` intersect. */
export function bezierIntersectsBezier(a: ReadonlyBezier2D, b: ReadonlyBezier2D): boolean {
  return bezierIntersectsBezier2DRec(a, b, 0);
}

/** Returns `true` if Bézier curve `b` intersects line segment `s`. */
export function bezierIntersectsSegment(b: ReadonlyBezier2D, s: ReadonlySegment2D): boolean {
  return segmentIntersectBezier(s, b, discardVec2) !== null;
}

/** Returns `true` if Bézier curve `b` intersects circle `c`. */
export function bezierIntersectsCircle(b: ReadonlyBezier2D, c: ReadonlyCircle): boolean {
  if (c.radius < 0) {
    return false;
  }
  return bezierIntersectsCircle2DRec(b, c, 0);
}

/** Returns `true` if Bézier curve `b` intersects `AABB2D` `r`. */
export function bezierIntersectsAABB(b: ReadonlyBezier2D, r: ReadonlyAABB2D): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  const bounds = Bezier2D.getBounds(b);
  if (!aabbIntersectsAABB(bounds, r)) {
    return false;
  }
  if (aabbContainsPoint(r, b.p0) || aabbContainsPoint(r, b.p3)) {
    return true;
  }
  const bl = r.min;
  const br = { x: r.max.x, y: r.min.y };
  const tr = r.max;
  const tl = { x: r.min.x, y: r.max.y };
  return (
    bezierIntersectsSegment(b, { start: bl, end: br }) ||
    bezierIntersectsSegment(b, { start: br, end: tr }) ||
    bezierIntersectsSegment(b, { start: tr, end: tl }) ||
    bezierIntersectsSegment(b, { start: tl, end: bl })
  );
}

/** Returns `true` if Bézier curve `b` intersects triangle `t`. */
export function bezierIntersectsTriangle(b: ReadonlyBezier2D, t: ReadonlyTriangle2D): boolean {
  if (triangleContainsPoint(t, b.p0) || triangleContainsPoint(t, b.p3)) {
    return true;
  }
  return (
    bezierIntersectsSegment(b, { start: t.a, end: t.b }) ||
    bezierIntersectsSegment(b, { start: t.b, end: t.c }) ||
    bezierIntersectsSegment(b, { start: t.c, end: t.a })
  );
}

/** Returns `true` if Bézier curve `b` intersects capsule `cap`. */
export function bezierIntersectsCapsule(b: ReadonlyBezier2D, cap: ReadonlyCapsule2D): boolean {
  if (cap.radius < 0) {
    return false;
  }
  return bezierIntersectsCapsule2DRec(b, cap, 0);
}

/** Returns `true` if Bézier curve `b` intersects ellipse `e`. */
export function bezierIntersectsEllipse(b: ReadonlyBezier2D, e: ReadonlyEllipse): boolean {
  if (e.radiusX < 0 || e.radiusY < 0) {
    return false;
  }
  if (e.radiusX === 0 && e.radiusY === 0) {
    return bezierContainsPoint(b, e.center);
  }
  const cos = Math.cos(e.rotation);
  const sin = Math.sin(e.rotation);
  if (e.radiusX === 0 || e.radiusY === 0) {
    const seg: ReadonlySegment2D =
      e.radiusX === 0
        ? {
            start: { x: e.center.x + sin * e.radiusY, y: e.center.y - cos * e.radiusY },
            end: { x: e.center.x - sin * e.radiusY, y: e.center.y + cos * e.radiusY },
          }
        : {
            start: { x: e.center.x - cos * e.radiusX, y: e.center.y - sin * e.radiusX },
            end: { x: e.center.x + cos * e.radiusX, y: e.center.y + sin * e.radiusX },
          };
    return bezierIntersectsSegment(b, seg);
  }
  const toUnit = (p: ReadonlyVec2): Vec2 => {
    const dx = p.x - e.center.x;
    const dy = p.y - e.center.y;
    return new Vec2((dx * cos + dy * sin) / e.radiusX, (-dx * sin + dy * cos) / e.radiusY);
  };
  const unitBezier: ReadonlyBezier2D = {
    p0: toUnit(b.p0),
    p1: toUnit(b.p1),
    p2: toUnit(b.p2),
    p3: toUnit(b.p3),
  };
  return bezierIntersectsCircle(unitBezier, { center: { x: 0, y: 0 }, radius: 1 });
}

/** Returns `true` if Bézier curve `b` intersects polygon `poly`. */
export function bezierIntersectsPolygon(b: ReadonlyBezier2D, poly: ReadonlyPolygon): boolean {
  const verts = poly.vertices;
  const n = verts.length;
  if (n === 0) {
    return false;
  }
  if (n === 1) {
    return bezierContainsPoint(b, verts[0]);
  }
  if (n >= 3 && (polygonContainsPoint(poly, b.p0) || polygonContainsPoint(poly, b.p3))) {
    return true;
  }
  const edgeCount = n === 2 ? 1 : n;
  for (let i = 0; i < edgeCount; i++) {
    if (bezierIntersectsSegment(b, { start: verts[i], end: verts[(i + 1) % n] })) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if `ray` intersects Bézier curve `b`. */
export function rayIntersectsBezier(ray: ReadonlyRay2D, b: ReadonlyBezier2D): boolean {
  return rayIntersectBezier(ray, b, discardVec2) !== null;
}

/** Returns `true` if infinite line `l` intersects Bézier curve `b`. */
export function lineIntersectsBezier(l: ReadonlyLine2D, b: ReadonlyBezier2D): boolean {
  return lineIntersectBezier(l, b, discardVec2) !== null;
}

/**
 * Computes the closest intersection point along segment `s` against Bézier curve `b` into `out`,
 * or `null` if disjoint.
 */
export function segmentIntersectBezier(
  s: ReadonlySegment2D,
  b: ReadonlyBezier2D,
  out = new Vec2(),
): Vec2 | null {
  return linearIntersectBezier2D(
    s.start.x,
    s.start.y,
    s.end.x - s.start.x,
    s.end.y - s.start.y,
    b,
    0,
    1,
    out,
  );
}

/**
 * Computes the closest intersection point along `ray` against Bézier curve `b` into `out`,
 * or `null` if disjoint.
 */
export function rayIntersectBezier(
  ray: ReadonlyRay2D,
  b: ReadonlyBezier2D,
  out = new Vec2(),
): Vec2 | null {
  return linearIntersectBezier2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    b,
    0,
    Infinity,
    out,
  );
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against Bézier curve `b` into `out`, or `null` if disjoint.
 */
export function lineIntersectBezier(
  l: ReadonlyLine2D,
  b: ReadonlyBezier2D,
  out = new Vec2(),
): Vec2 | null {
  return linearIntersectBezier2D(
    l.origin.x,
    l.origin.y,
    l.direction.x,
    l.direction.y,
    b,
    -Infinity,
    Infinity,
    out,
  );
}
