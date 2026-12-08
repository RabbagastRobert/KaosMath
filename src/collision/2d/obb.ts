import type { ReadonlyBezier2D } from "../../curves/Bezier2D.js";
import type { ReadonlyAABB2D } from "../../geometry/2d/AABB2D.js";
import type { ReadonlyCapsule2D } from "../../geometry/2d/Capsule2D.js";
import type { ReadonlyCircle } from "../../geometry/2d/Circle.js";
import type { ReadonlyEllipse } from "../../geometry/2d/Ellipse.js";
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
import { Vec2 } from "../../linear/Vec2.js";
import {
  convexContainsBezier2D,
  discardVec2,
  obb2DCorners,
  obb2DLocalBox,
  orientedCapsule2DToCapsule,
} from "./_helpers.js";
import { bezierIntersectsAABB } from "./bezier.js";
import { lineIntersectAABB } from "./line.js";
import {
  aabbContainsPoint,
  circleContainsPoint,
  rayIntersectAABB,
  segmentIntersectsAABB,
  triangleContainsPoint,
  triangleIntersectsAABB,
} from "./primitives.js";
import {
  capsuleContainsPoint,
  capsuleIntersectsAABB,
  ellipseContainsPoint,
  polygonIntersectsAABB,
  polygonIntersectsCircle,
} from "./shapes.js";

/** Returns `true` if `obb` contains `p` (inclusive of boundary, `false` if empty). */
export function obbContainsPoint(obb: ReadonlyOBB2D, p: ReadonlyVec2): boolean {
  return OBB2D.containsPoint(obb, p);
}

/** Returns `true` if `a` fully contains `b` (`false` if either is empty). */
export function obbContainsOBB(a: ReadonlyOBB2D, b: ReadonlyOBB2D): boolean {
  if (OBB2D.isEmpty(a) || OBB2D.isEmpty(b)) {
    return false;
  }
  const corners = obb2DCorners(b);
  return (
    OBB2D.containsPoint(a, corners[0]) &&
    OBB2D.containsPoint(a, corners[1]) &&
    OBB2D.containsPoint(a, corners[2]) &&
    OBB2D.containsPoint(a, corners[3])
  );
}

/** Returns `true` if `obb` fully contains `AABB2D` `r` (`false` if either is empty). */
export function obbContainsAABB(obb: ReadonlyOBB2D, r: ReadonlyAABB2D): boolean {
  if (OBB2D.isEmpty(obb) || r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  return (
    OBB2D.containsPoint(obb, r.min) &&
    OBB2D.containsPoint(obb, { x: r.max.x, y: r.min.y }) &&
    OBB2D.containsPoint(obb, r.max) &&
    OBB2D.containsPoint(obb, { x: r.min.x, y: r.max.y })
  );
}

/** Returns `true` if `obb` fully contains circle `c` (`false` if `obb` is empty or `c.radius < 0`). */
export function obbContainsCircle(obb: ReadonlyOBB2D, c: ReadonlyCircle): boolean {
  if (OBB2D.isEmpty(obb) || c.radius < 0) {
    return false;
  }
  const local = OBB2D.worldToLocal(obb, c.center);
  return (
    Math.abs(local.x) + c.radius <= obb.halfExtents.x &&
    Math.abs(local.y) + c.radius <= obb.halfExtents.y
  );
}

/** Returns `true` if `obb` fully contains segment `s` (`false` if empty). */
export function obbContainsSegment(obb: ReadonlyOBB2D, s: ReadonlySegment2D): boolean {
  return OBB2D.containsPoint(obb, s.start) && OBB2D.containsPoint(obb, s.end);
}

/** Returns `true` if `obb` fully contains triangle `t` (`false` if empty). */
export function obbContainsTriangle(obb: ReadonlyOBB2D, t: ReadonlyTriangle2D): boolean {
  return (
    OBB2D.containsPoint(obb, t.a) && OBB2D.containsPoint(obb, t.b) && OBB2D.containsPoint(obb, t.c)
  );
}

/** Returns `true` if `obb` fully contains capsule `cap`. */
export function obbContainsCapsule(obb: ReadonlyOBB2D, cap: ReadonlyCapsule2D): boolean {
  if (OBB2D.isEmpty(obb) || cap.radius < 0) {
    return false;
  }
  return (
    obbContainsCircle(obb, { center: cap.start, radius: cap.radius }) &&
    obbContainsCircle(obb, { center: cap.end, radius: cap.radius })
  );
}

/** Returns `true` if `obb` fully contains oriented capsule `cap`. */
export function obbContainsOrientedCapsule(
  obb: ReadonlyOBB2D,
  cap: ReadonlyOrientedCapsule2D,
): boolean {
  if (OBB2D.isEmpty(obb) || OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return obbContainsCapsule(obb, orientedCapsule2DToCapsule(cap));
}

/** Returns `true` if `obb` fully contains polygon `poly`. */
export function obbContainsPolygon(obb: ReadonlyOBB2D, poly: ReadonlyPolygon): boolean {
  if (OBB2D.isEmpty(obb) || poly.vertices.length === 0) {
    return false;
  }
  for (let i = 0; i < poly.vertices.length; i++) {
    if (!OBB2D.containsPoint(obb, poly.vertices[i])) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if `obb` fully contains Bézier curve `b`. */
export function obbContainsBezier(obb: ReadonlyOBB2D, b: ReadonlyBezier2D): boolean {
  if (OBB2D.isEmpty(obb)) {
    return false;
  }
  return convexContainsBezier2D(b, (p) => OBB2D.containsPoint(obb, p));
}

/** Returns `true` if `AABB2D` `r` fully contains `obb`. */
export function aabbContainsOBB(r: ReadonlyAABB2D, obb: ReadonlyOBB2D): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y || OBB2D.isEmpty(obb)) {
    return false;
  }
  const corners = obb2DCorners(obb);
  return (
    aabbContainsPoint(r, corners[0]) &&
    aabbContainsPoint(r, corners[1]) &&
    aabbContainsPoint(r, corners[2]) &&
    aabbContainsPoint(r, corners[3])
  );
}

/** Returns `true` if circle `c` fully contains `obb`. */
export function circleContainsOBB(c: ReadonlyCircle, obb: ReadonlyOBB2D): boolean {
  if (c.radius < 0 || OBB2D.isEmpty(obb)) {
    return false;
  }
  const corners = obb2DCorners(obb);
  return (
    circleContainsPoint(c, corners[0]) &&
    circleContainsPoint(c, corners[1]) &&
    circleContainsPoint(c, corners[2]) &&
    circleContainsPoint(c, corners[3])
  );
}

/** Returns `true` if triangle `t` fully contains `obb`. */
export function triangleContainsOBB(t: ReadonlyTriangle2D, obb: ReadonlyOBB2D): boolean {
  if (OBB2D.isEmpty(obb)) {
    return false;
  }
  const corners = obb2DCorners(obb);
  return (
    triangleContainsPoint(t, corners[0]) &&
    triangleContainsPoint(t, corners[1]) &&
    triangleContainsPoint(t, corners[2]) &&
    triangleContainsPoint(t, corners[3])
  );
}

/** Returns `true` if capsule `cap` fully contains `obb`. */
export function capsuleContainsOBB(cap: ReadonlyCapsule2D, obb: ReadonlyOBB2D): boolean {
  if (cap.radius < 0 || OBB2D.isEmpty(obb)) {
    return false;
  }
  const corners = obb2DCorners(obb);
  return (
    capsuleContainsPoint(cap, corners[0]) &&
    capsuleContainsPoint(cap, corners[1]) &&
    capsuleContainsPoint(cap, corners[2]) &&
    capsuleContainsPoint(cap, corners[3])
  );
}

/** Returns `true` if ellipse `e` fully contains `obb`. */
export function ellipseContainsOBB(e: ReadonlyEllipse, obb: ReadonlyOBB2D): boolean {
  if (e.radiusX < 0 || e.radiusY < 0 || OBB2D.isEmpty(obb)) {
    return false;
  }
  const corners = obb2DCorners(obb);
  return (
    ellipseContainsPoint(e, corners[0]) &&
    ellipseContainsPoint(e, corners[1]) &&
    ellipseContainsPoint(e, corners[2]) &&
    ellipseContainsPoint(e, corners[3])
  );
}

/** Returns `true` if `a` and `b` intersect. */
export function obbIntersectsOBB(a: ReadonlyOBB2D, b: ReadonlyOBB2D): boolean {
  return OBB2D.intersects(a, b);
}

/** Returns `true` if `obb` intersects `AABB2D` `r`. */
export function obbIntersectsAABB(obb: ReadonlyOBB2D, r: ReadonlyAABB2D): boolean {
  if (OBB2D.isEmpty(obb) || r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  return OBB2D.intersects(obb, {
    center: { x: (r.min.x + r.max.x) * 0.5, y: (r.min.y + r.max.y) * 0.5 },
    halfExtents: { x: (r.max.x - r.min.x) * 0.5, y: (r.max.y - r.min.y) * 0.5 },
    rotation: 0,
  });
}

/** Returns `true` if `obb` intersects circle `c`. */
export function obbIntersectsCircle(obb: ReadonlyOBB2D, c: ReadonlyCircle): boolean {
  if (OBB2D.isEmpty(obb) || c.radius < 0) {
    return false;
  }
  return OBB2D.distanceToPoint(obb, c.center) <= c.radius;
}

/** Returns `true` if `obb` intersects line segment `s`. */
export function obbIntersectsSegment(obb: ReadonlyOBB2D, s: ReadonlySegment2D): boolean {
  if (OBB2D.isEmpty(obb)) {
    return false;
  }
  const start = OBB2D.worldToLocal(obb, s.start);
  const end = OBB2D.worldToLocal(obb, s.end);
  return segmentIntersectsAABB({ start, end }, obb2DLocalBox(obb));
}

/** Returns `true` if `obb` intersects triangle `t`. */
export function obbIntersectsTriangle(obb: ReadonlyOBB2D, t: ReadonlyTriangle2D): boolean {
  if (OBB2D.isEmpty(obb)) {
    return false;
  }
  const localTri: ReadonlyTriangle2D = {
    a: OBB2D.worldToLocal(obb, t.a),
    b: OBB2D.worldToLocal(obb, t.b),
    c: OBB2D.worldToLocal(obb, t.c),
  };
  return triangleIntersectsAABB(localTri, obb2DLocalBox(obb));
}

/** Returns `true` if `obb` intersects capsule `cap`. */
export function obbIntersectsCapsule(obb: ReadonlyOBB2D, cap: ReadonlyCapsule2D): boolean {
  if (OBB2D.isEmpty(obb) || cap.radius < 0) {
    return false;
  }
  const localCap: ReadonlyCapsule2D = {
    start: OBB2D.worldToLocal(obb, cap.start),
    end: OBB2D.worldToLocal(obb, cap.end),
    radius: cap.radius,
  };
  return capsuleIntersectsAABB(localCap, obb2DLocalBox(obb));
}

/** Returns `true` if `obb` intersects oriented capsule `cap`. */
export function obbIntersectsOrientedCapsule(
  obb: ReadonlyOBB2D,
  cap: ReadonlyOrientedCapsule2D,
): boolean {
  if (OBB2D.isEmpty(obb) || OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return obbIntersectsCapsule(obb, orientedCapsule2DToCapsule(cap));
}

/** Returns `true` if `obb` intersects ellipse `e`. */
export function obbIntersectsEllipse(obb: ReadonlyOBB2D, e: ReadonlyEllipse): boolean {
  if (OBB2D.isEmpty(obb) || e.radiusX < 0 || e.radiusY < 0) {
    return false;
  }
  const corners = obb2DCorners(obb);
  const cos = Math.cos(e.rotation);
  const sin = Math.sin(e.rotation);
  if (e.radiusX === 0 && e.radiusY === 0) {
    return OBB2D.containsPoint(obb, e.center);
  }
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
    return obbIntersectsSegment(obb, seg);
  }
  // Transform OBB corners into ellipse's unit-circle space
  const unitVerts: Vec2[] = [];
  for (let i = 0; i < 4; i++) {
    const dx = corners[i].x - e.center.x;
    const dy = corners[i].y - e.center.y;
    unitVerts.push(new Vec2((dx * cos + dy * sin) / e.radiusX, (-dx * sin + dy * cos) / e.radiusY));
  }
  return polygonIntersectsCircle({ vertices: unitVerts }, { center: { x: 0, y: 0 }, radius: 1 });
}

/** Returns `true` if `obb` intersects polygon `poly`. */
export function obbIntersectsPolygon(obb: ReadonlyOBB2D, poly: ReadonlyPolygon): boolean {
  if (OBB2D.isEmpty(obb) || poly.vertices.length === 0) {
    return false;
  }
  const localVerts: Vec2[] = [];
  for (let i = 0; i < poly.vertices.length; i++) {
    localVerts.push(OBB2D.worldToLocal(obb, poly.vertices[i]));
  }
  return polygonIntersectsAABB({ vertices: localVerts }, obb2DLocalBox(obb));
}

/** Returns `true` if `obb` intersects Bézier curve `b`. */
export function obbIntersectsBezier(obb: ReadonlyOBB2D, b: ReadonlyBezier2D): boolean {
  if (OBB2D.isEmpty(obb)) {
    return false;
  }
  const localBezier: ReadonlyBezier2D = {
    p0: OBB2D.worldToLocal(obb, b.p0),
    p1: OBB2D.worldToLocal(obb, b.p1),
    p2: OBB2D.worldToLocal(obb, b.p2),
    p3: OBB2D.worldToLocal(obb, b.p3),
  };
  return bezierIntersectsAABB(localBezier, obb2DLocalBox(obb));
}

/** Returns `true` if `ray` intersects `obb`. */
export function rayIntersectsOBB(ray: ReadonlyRay2D, obb: ReadonlyOBB2D): boolean {
  return rayIntersectOBB(ray, obb, discardVec2) !== null;
}

/** Returns `true` if infinite line `l` intersects `obb`. */
export function lineIntersectsOBB(l: ReadonlyLine2D, obb: ReadonlyOBB2D): boolean {
  return lineIntersectOBB(l, obb, discardVec2) !== null;
}

/**
 * Computes the closest intersection point of `ray` against `obb` into `out`,
 * or `null` if disjoint.
 */
export function rayIntersectOBB(
  ray: ReadonlyRay2D,
  obb: ReadonlyOBB2D,
  out = new Vec2(),
): Vec2 | null {
  if (OBB2D.isEmpty(obb)) {
    return null;
  }
  const c = Math.cos(obb.rotation);
  const s = Math.sin(obb.rotation);
  const ox = ray.origin.x - obb.center.x;
  const oy = ray.origin.y - obb.center.y;
  const localRay: ReadonlyRay2D = {
    origin: { x: ox * c + oy * s, y: -ox * s + oy * c },
    direction: {
      x: ray.direction.x * c + ray.direction.y * s,
      y: -ray.direction.x * s + ray.direction.y * c,
    },
  };
  const hit = rayIntersectAABB(localRay, obb2DLocalBox(obb), out);
  if (hit === null) {
    return null;
  }
  return OBB2D.localToWorld(obb, hit, out);
}

/**
 * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
 * against `obb` into `out`, or `null` if disjoint.
 */
export function lineIntersectOBB(
  l: ReadonlyLine2D,
  obb: ReadonlyOBB2D,
  out = new Vec2(),
): Vec2 | null {
  if (OBB2D.isEmpty(obb)) {
    return null;
  }
  const c = Math.cos(obb.rotation);
  const s = Math.sin(obb.rotation);
  const ox = l.origin.x - obb.center.x;
  const oy = l.origin.y - obb.center.y;
  const localLine: ReadonlyLine2D = {
    origin: { x: ox * c + oy * s, y: -ox * s + oy * c },
    direction: {
      x: l.direction.x * c + l.direction.y * s,
      y: -l.direction.x * s + l.direction.y * c,
    },
  };
  const hit = lineIntersectAABB(localLine, obb2DLocalBox(obb), out);
  if (hit === null) {
    return null;
  }
  return OBB2D.localToWorld(obb, hit, out);
}
