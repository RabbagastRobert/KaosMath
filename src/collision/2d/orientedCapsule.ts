import type { ReadonlyBezier2D } from "../../curves/Bezier2D.js";
import type { ReadonlyAABB2D } from "../../geometry/2d/AABB2D.js";
import type { ReadonlyCapsule2D } from "../../geometry/2d/Capsule2D.js";
import type { ReadonlyCircle } from "../../geometry/2d/Circle.js";
import type { ReadonlyLine2D } from "../../geometry/2d/Line2D.js";
import type { ReadonlyOBB2D } from "../../geometry/2d/OBB2D.js";
import type { ReadonlyOrientedCapsule2D } from "../../geometry/2d/OrientedCapsule2D.js";
import type { ReadonlyPolygon } from "../../geometry/2d/Polygon.js";
import type { ReadonlyRay2D } from "../../geometry/2d/Ray2D.js";
import type { ReadonlySegment2D } from "../../geometry/2d/Segment2D.js";
import type { ReadonlyTriangle2D } from "../../geometry/2d/Triangle2D.js";
import type { ReadonlyVec2 } from "../../linear/Vec2.js";
import { OBB2D } from "../../geometry/2d/OBB2D.js";
import { OrientedCapsule2D } from "../../geometry/2d/OrientedCapsule2D.js";
import { Segment2D } from "../../geometry/2d/Segment2D.js";
import { Vec2 } from "../../linear/Vec2.js";
import {
  convexContainsBezier2D,
  obb2DCorners,
  orientedCapsule2DToCapsule,
  segmentToSegmentDistanceSq2D,
} from "./_helpers.js";
import { bezierIntersectsCapsule } from "./bezier.js";
import { lineIntersectCapsule, lineIntersectsCapsule } from "./line.js";
import { segmentIntersectsTriangle } from "./primitives.js";
import {
  aabbContainsCapsule,
  capsuleContainsCircle,
  capsuleIntersectsAABB,
  capsuleIntersectsCapsule,
  capsuleIntersectsCircle,
  capsuleIntersectsSegment,
  circleContainsCapsule,
  polygonIntersectsSegment,
  rayIntersectCapsule,
  rayIntersectsCapsule,
} from "./shapes.js";

/** Returns `true` if `cap` contains `p` (inclusive of boundary, `false` if empty). */
export function orientedCapsuleContainsPoint(
  cap: ReadonlyOrientedCapsule2D,
  p: ReadonlyVec2,
): boolean {
  return OrientedCapsule2D.containsPoint(cap, p);
}

/** Returns `true` if `cap` fully contains circle `c`. */
export function orientedCapsuleContainsCircle(
  cap: ReadonlyOrientedCapsule2D,
  c: ReadonlyCircle,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap) || c.radius < 0) {
    return false;
  }
  return capsuleContainsCircle(orientedCapsule2DToCapsule(cap), c);
}

/** Returns `true` if `cap` fully contains `AABB2D` `r`. */
export function orientedCapsuleContainsAABB(
  cap: ReadonlyOrientedCapsule2D,
  r: ReadonlyAABB2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap) || r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  return (
    OrientedCapsule2D.containsPoint(cap, r.min) &&
    OrientedCapsule2D.containsPoint(cap, { x: r.max.x, y: r.min.y }) &&
    OrientedCapsule2D.containsPoint(cap, r.max) &&
    OrientedCapsule2D.containsPoint(cap, { x: r.min.x, y: r.max.y })
  );
}

/** Returns `true` if `cap` fully contains `obb`. */
export function orientedCapsuleContainsOBB(
  cap: ReadonlyOrientedCapsule2D,
  obb: ReadonlyOBB2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap) || OBB2D.isEmpty(obb)) {
    return false;
  }
  const corners = obb2DCorners(obb);
  return (
    OrientedCapsule2D.containsPoint(cap, corners[0]) &&
    OrientedCapsule2D.containsPoint(cap, corners[1]) &&
    OrientedCapsule2D.containsPoint(cap, corners[2]) &&
    OrientedCapsule2D.containsPoint(cap, corners[3])
  );
}

/** Returns `true` if `cap` fully contains segment `s`. */
export function orientedCapsuleContainsSegment(
  cap: ReadonlyOrientedCapsule2D,
  s: ReadonlySegment2D,
): boolean {
  return (
    OrientedCapsule2D.containsPoint(cap, s.start) && OrientedCapsule2D.containsPoint(cap, s.end)
  );
}

/** Returns `true` if `cap` fully contains triangle `t`. */
export function orientedCapsuleContainsTriangle(
  cap: ReadonlyOrientedCapsule2D,
  t: ReadonlyTriangle2D,
): boolean {
  return (
    OrientedCapsule2D.containsPoint(cap, t.a) &&
    OrientedCapsule2D.containsPoint(cap, t.b) &&
    OrientedCapsule2D.containsPoint(cap, t.c)
  );
}

/** Returns `true` if `a` fully contains capsule `b`. */
export function orientedCapsuleContainsCapsule(
  a: ReadonlyOrientedCapsule2D,
  b: ReadonlyCapsule2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(a) || b.radius < 0) {
    return false;
  }
  const capA = orientedCapsule2DToCapsule(a);
  return (
    capsuleContainsCircle(capA, { center: b.start, radius: b.radius }) &&
    capsuleContainsCircle(capA, { center: b.end, radius: b.radius })
  );
}

/** Returns `true` if `a` fully contains oriented capsule `b`. */
export function orientedCapsuleContainsOrientedCapsule(
  a: ReadonlyOrientedCapsule2D,
  b: ReadonlyOrientedCapsule2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(a) || OrientedCapsule2D.isEmpty(b)) {
    return false;
  }
  return orientedCapsuleContainsCapsule(a, orientedCapsule2DToCapsule(b));
}

/** Returns `true` if `cap` fully contains polygon `poly`. */
export function orientedCapsuleContainsPolygon(
  cap: ReadonlyOrientedCapsule2D,
  poly: ReadonlyPolygon,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap) || poly.vertices.length === 0) {
    return false;
  }
  for (let i = 0; i < poly.vertices.length; i++) {
    if (!OrientedCapsule2D.containsPoint(cap, poly.vertices[i])) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if `cap` fully contains Bézier curve `b`. */
export function orientedCapsuleContainsBezier(
  cap: ReadonlyOrientedCapsule2D,
  b: ReadonlyBezier2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return convexContainsBezier2D(b, (p) => OrientedCapsule2D.containsPoint(cap, p));
}

/** Returns `true` if circle `c` fully contains oriented capsule `cap`. */
export function circleContainsOrientedCapsule(
  c: ReadonlyCircle,
  cap: ReadonlyOrientedCapsule2D,
): boolean {
  if (c.radius < 0 || OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return circleContainsCapsule(c, orientedCapsule2DToCapsule(cap));
}

/** Returns `true` if `AABB2D` `r` fully contains oriented capsule `cap`. */
export function aabbContainsOrientedCapsule(
  r: ReadonlyAABB2D,
  cap: ReadonlyOrientedCapsule2D,
): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y || OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return aabbContainsCapsule(r, orientedCapsule2DToCapsule(cap));
}

/** Returns `true` if capsule `a` fully contains oriented capsule `b`. */
export function capsuleContainsOrientedCapsule(
  a: ReadonlyCapsule2D,
  b: ReadonlyOrientedCapsule2D,
): boolean {
  if (a.radius < 0 || OrientedCapsule2D.isEmpty(b)) {
    return false;
  }
  const capB = orientedCapsule2DToCapsule(b);
  return (
    capsuleContainsCircle(a, { center: capB.start, radius: capB.radius }) &&
    capsuleContainsCircle(a, { center: capB.end, radius: capB.radius })
  );
}

/** Returns `true` if `a` and `b` intersect. */
export function orientedCapsuleIntersectsOrientedCapsule(
  a: ReadonlyOrientedCapsule2D,
  b: ReadonlyOrientedCapsule2D,
): boolean {
  return OrientedCapsule2D.intersects(a, b);
}

/** Returns `true` if `oc` intersects capsule `cap`. */
export function orientedCapsuleIntersectsCapsule(
  oc: ReadonlyOrientedCapsule2D,
  cap: ReadonlyCapsule2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(oc) || cap.radius < 0) {
    return false;
  }
  return capsuleIntersectsCapsule(orientedCapsule2DToCapsule(oc), cap);
}

/** Returns `true` if `cap` intersects circle `c`. */
export function orientedCapsuleIntersectsCircle(
  cap: ReadonlyOrientedCapsule2D,
  c: ReadonlyCircle,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap) || c.radius < 0) {
    return false;
  }
  return capsuleIntersectsCircle(orientedCapsule2DToCapsule(cap), c);
}

/** Returns `true` if `cap` intersects line segment `s`. */
export function orientedCapsuleIntersectsSegment(
  cap: ReadonlyOrientedCapsule2D,
  s: ReadonlySegment2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return capsuleIntersectsSegment(orientedCapsule2DToCapsule(cap), s);
}

/** Returns `true` if `cap` intersects `AABB2D` `r`. */
export function orientedCapsuleIntersectsAABB(
  cap: ReadonlyOrientedCapsule2D,
  r: ReadonlyAABB2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap) || r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  return capsuleIntersectsAABB(orientedCapsule2DToCapsule(cap), r);
}

/** Returns `true` if `cap` intersects triangle `t`. */
export function orientedCapsuleIntersectsTriangle(
  cap: ReadonlyOrientedCapsule2D,
  t: ReadonlyTriangle2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  const c = orientedCapsule2DToCapsule(cap);
  if (segmentIntersectsTriangle({ start: c.start, end: c.end }, t)) {
    return true;
  }
  const rSq = cap.radius * cap.radius;
  return (
    segmentToSegmentDistanceSq2D(
      c.start.x,
      c.start.y,
      c.end.x,
      c.end.y,
      t.a.x,
      t.a.y,
      t.b.x,
      t.b.y,
    ) <= rSq ||
    segmentToSegmentDistanceSq2D(
      c.start.x,
      c.start.y,
      c.end.x,
      c.end.y,
      t.b.x,
      t.b.y,
      t.c.x,
      t.c.y,
    ) <= rSq ||
    segmentToSegmentDistanceSq2D(
      c.start.x,
      c.start.y,
      c.end.x,
      c.end.y,
      t.c.x,
      t.c.y,
      t.a.x,
      t.a.y,
    ) <= rSq
  );
}

/** Returns `true` if `cap` intersects polygon `poly`. */
export function orientedCapsuleIntersectsPolygon(
  cap: ReadonlyOrientedCapsule2D,
  poly: ReadonlyPolygon,
): boolean {
  const verts = poly.vertices;
  const n = verts.length;
  if (OrientedCapsule2D.isEmpty(cap) || n === 0) {
    return false;
  }
  const c = orientedCapsule2DToCapsule(cap);
  if (polygonIntersectsSegment(poly, { start: c.start, end: c.end })) {
    return true;
  }
  const rSq = cap.radius * cap.radius;
  if (n === 1) {
    const d = Segment2D.distanceToPoint({ start: c.start, end: c.end }, verts[0]);
    return d * d <= rSq;
  }
  const edgeCount = n === 2 ? 1 : n;
  for (let i = 0; i < edgeCount; i++) {
    const a = verts[i];
    const b = verts[(i + 1) % n];
    if (
      segmentToSegmentDistanceSq2D(c.start.x, c.start.y, c.end.x, c.end.y, a.x, a.y, b.x, b.y) <=
      rSq
    ) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if `cap` intersects Bézier curve `b`. */
export function orientedCapsuleIntersectsBezier(
  cap: ReadonlyOrientedCapsule2D,
  b: ReadonlyBezier2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return bezierIntersectsCapsule(b, orientedCapsule2DToCapsule(cap));
}

/** Returns `true` if `ray` intersects oriented capsule `cap`. */
export function rayIntersectsOrientedCapsule(
  ray: ReadonlyRay2D,
  cap: ReadonlyOrientedCapsule2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return rayIntersectsCapsule(ray, orientedCapsule2DToCapsule(cap));
}

/** Returns `true` if infinite line `l` intersects oriented capsule `cap`. */
export function lineIntersectsOrientedCapsule(
  l: ReadonlyLine2D,
  cap: ReadonlyOrientedCapsule2D,
): boolean {
  if (OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return lineIntersectsCapsule(l, orientedCapsule2DToCapsule(cap));
}

/**
 * Computes the closest intersection point of `ray` against oriented capsule `cap` into `out`,
 * or `null` if disjoint.
 */
export function rayIntersectOrientedCapsule(
  ray: ReadonlyRay2D,
  cap: ReadonlyOrientedCapsule2D,
  out = new Vec2(),
): Vec2 | null {
  if (OrientedCapsule2D.isEmpty(cap)) {
    return null;
  }
  return rayIntersectCapsule(ray, orientedCapsule2DToCapsule(cap), out);
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against oriented capsule `cap` into `out`, or `null` if disjoint.
 */
export function lineIntersectOrientedCapsule(
  l: ReadonlyLine2D,
  cap: ReadonlyOrientedCapsule2D,
  out = new Vec2(),
): Vec2 | null {
  if (OrientedCapsule2D.isEmpty(cap)) {
    return null;
  }
  return lineIntersectCapsule(l, orientedCapsule2DToCapsule(cap), out);
}
