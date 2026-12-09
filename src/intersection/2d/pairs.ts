import type { ReadonlyAABB2D } from "../../geometry/2d/AABB2D.js";
import type { ReadonlyCapsule2D } from "../../geometry/2d/Capsule2D.js";
import type { ReadonlyCircle } from "../../geometry/2d/Circle.js";
import type { ReadonlyEllipse } from "../../geometry/2d/Ellipse.js";
import type { ReadonlyOBB2D } from "../../geometry/2d/OBB2D.js";
import type { ReadonlyOrientedCapsule2D } from "../../geometry/2d/OrientedCapsule2D.js";
import type { ReadonlyPolygon } from "../../geometry/2d/Polygon.js";
import type { ReadonlySegment2D } from "../../geometry/2d/Segment2D.js";
import type { ReadonlyTriangle2D } from "../../geometry/2d/Triangle2D.js";
import { Capsule2D } from "../../geometry/2d/Capsule2D.js";
import { Ellipse } from "../../geometry/2d/Ellipse.js";
import { OrientedCapsule2D } from "../../geometry/2d/OrientedCapsule2D.js";
import { Triangle2D } from "../../geometry/2d/Triangle2D.js";
import { Vec2 } from "../../linear/Vec2.js";
import { EPSILON, orientedCapsule2DToCapsule, segmentToSegmentDistanceSq2D } from "./_helpers.js";
import { gjkIntersects2D } from "./gjk.js";
import { obbContainsPoint, rayIntersectOBB } from "./obb.js";
import { orientedCapsuleContainsPoint, rayIntersectOrientedCapsule } from "./orientedCapsule.js";
import {
  aabbContainsPoint,
  circleContainsPoint,
  rayIntersectAABB,
  rayIntersectCircle,
  rayIntersectTriangle,
  segmentIntersectsSegment,
  segmentIntersectsTriangle,
  triangleContainsPoint,
} from "./primitives.js";
import {
  capsuleContainsPoint,
  ellipseContainsPoint,
  ellipseIntersectsSegment,
  polygonContainsPoint,
  rayIntersectCapsule,
  rayIntersectEllipse,
  rayIntersectPolygon,
} from "./shapes.js";

const scratchRay2D = {
  origin: /* @__PURE__ */ new Vec2(),
  direction: /* @__PURE__ */ new Vec2(),
};
const scratchSeg2D = {
  start: /* @__PURE__ */ new Vec2(),
  end: /* @__PURE__ */ new Vec2(),
};
const scratchHit2D = /* @__PURE__ */ new Vec2();

function segmentViaRay2D<T>(
  s: ReadonlySegment2D,
  shape: T,
  containsFn: (sh: T, p: ReadonlySegment2D["start"]) => boolean,
  rayFn: (ray: typeof scratchRay2D, sh: T, out: Vec2) => Vec2 | null,
  out: Vec2,
): Vec2 | null {
  const dx = s.end.x - s.start.x;
  const dy = s.end.y - s.start.y;
  const lenSq = dx * dx + dy * dy;
  if (lenSq <= EPSILON * EPSILON) {
    return containsFn(shape, s.start) ? out.set(s.start.x, s.start.y) : null;
  }
  const len = Math.sqrt(lenSq);
  scratchRay2D.origin.set(s.start.x, s.start.y);
  scratchRay2D.direction.set(dx / len, dy / len);
  const hit = rayFn(scratchRay2D, shape, scratchHit2D);
  if (!hit) {
    return null;
  }
  const hx = hit.x - s.start.x;
  const hy = hit.y - s.start.y;
  if (hx * hx + hy * hy > lenSq + 1e-9 * lenSq + 1e-12) {
    return null;
  }
  return out.set(hit.x, hit.y);
}

//////// Missing 2D shape-vs-shape intersection pairs

/** Returns `true` if `Capsule2D` `cap` intersects `Triangle2D` `t`. */
export function capsuleIntersectsTriangle(cap: ReadonlyCapsule2D, t: ReadonlyTriangle2D): boolean {
  if (cap.radius < 0) {
    return false;
  }
  scratchSeg2D.start.set(cap.start.x, cap.start.y);
  scratchSeg2D.end.set(cap.end.x, cap.end.y);
  if (segmentIntersectsTriangle(scratchSeg2D, t)) {
    return true;
  }
  const rSq = cap.radius * cap.radius;
  return (
    segmentToSegmentDistanceSq2D(
      cap.start.x,
      cap.start.y,
      cap.end.x,
      cap.end.y,
      t.a.x,
      t.a.y,
      t.b.x,
      t.b.y,
    ) <= rSq ||
    segmentToSegmentDistanceSq2D(
      cap.start.x,
      cap.start.y,
      cap.end.x,
      cap.end.y,
      t.b.x,
      t.b.y,
      t.c.x,
      t.c.y,
    ) <= rSq ||
    segmentToSegmentDistanceSq2D(
      cap.start.x,
      cap.start.y,
      cap.end.x,
      cap.end.y,
      t.c.x,
      t.c.y,
      t.a.x,
      t.a.y,
    ) <= rSq
  );
}

/** Returns `true` if `Capsule2D` `cap` intersects `Polygon` `poly` (works for convex & concave polygons). */
export function capsuleIntersectsPolygon(cap: ReadonlyCapsule2D, poly: ReadonlyPolygon): boolean {
  const verts = poly.vertices;
  const n = verts.length;
  if (cap.radius < 0 || n === 0) {
    return false;
  }
  if (polygonContainsPoint(poly, cap.start) || polygonContainsPoint(poly, cap.end)) {
    return true;
  }
  if (capsuleContainsPoint(cap, verts[0])) {
    return true;
  }
  const rSq = cap.radius * cap.radius;
  for (let i = 0; i < n; i++) {
    const a = verts[i];
    const b = verts[(i + 1) % n];
    if (
      segmentToSegmentDistanceSq2D(
        cap.start.x,
        cap.start.y,
        cap.end.x,
        cap.end.y,
        a.x,
        a.y,
        b.x,
        b.y,
      ) <= rSq
    ) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if `Triangle2D` `t` intersects `Polygon` `poly` (works for convex & concave polygons). */
export function triangleIntersectsPolygon(t: ReadonlyTriangle2D, poly: ReadonlyPolygon): boolean {
  const verts = poly.vertices;
  const n = verts.length;
  if (n === 0) {
    return false;
  }
  if (
    polygonContainsPoint(poly, t.a) ||
    polygonContainsPoint(poly, t.b) ||
    polygonContainsPoint(poly, t.c)
  ) {
    return true;
  }
  for (let i = 0; i < n; i++) {
    if (triangleContainsPoint(t, verts[i])) {
      return true;
    }
  }
  for (let i = 0; i < n; i++) {
    scratchSeg2D.start.set(verts[i].x, verts[i].y);
    scratchSeg2D.end.set(verts[(i + 1) % n].x, verts[(i + 1) % n].y);
    if (
      segmentIntersectsSegment(scratchSeg2D, { start: t.a, end: t.b }) ||
      segmentIntersectsSegment(scratchSeg2D, { start: t.b, end: t.c }) ||
      segmentIntersectsSegment(scratchSeg2D, { start: t.c, end: t.a })
    ) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if `Ellipse` `e` intersects `Capsule2D` `cap`. */
export function ellipseIntersectsCapsule(e: ReadonlyEllipse, cap: ReadonlyCapsule2D): boolean {
  if (Ellipse.isEmpty(e) || cap.radius < 0) {
    return false;
  }
  return gjkIntersects2D(
    (dir, out) => Ellipse.getSupport(e, dir, out),
    (dir, out) => Capsule2D.getSupport(cap, dir, out),
  );
}

/** Returns `true` if `Ellipse` `e` intersects `OrientedCapsule2D` `cap`. */
export function ellipseIntersectsOrientedCapsule(
  e: ReadonlyEllipse,
  cap: ReadonlyOrientedCapsule2D,
): boolean {
  if (Ellipse.isEmpty(e) || OrientedCapsule2D.isEmpty(cap)) {
    return false;
  }
  return ellipseIntersectsCapsule(e, orientedCapsule2DToCapsule(cap));
}

/** Returns `true` if `Ellipse` `a` intersects `Ellipse` `b`. */
export function ellipseIntersectsEllipse(a: ReadonlyEllipse, b: ReadonlyEllipse): boolean {
  if (Ellipse.isEmpty(a) || Ellipse.isEmpty(b)) {
    return false;
  }
  return gjkIntersects2D(
    (dir, out) => Ellipse.getSupport(a, dir, out),
    (dir, out) => Ellipse.getSupport(b, dir, out),
  );
}

/** Returns `true` if `Ellipse` `e` intersects `Triangle2D` `t`. */
export function ellipseIntersectsTriangle(e: ReadonlyEllipse, t: ReadonlyTriangle2D): boolean {
  if (Ellipse.isEmpty(e)) {
    return false;
  }
  return gjkIntersects2D(
    (dir, out) => Ellipse.getSupport(e, dir, out),
    (dir, out) => Triangle2D.getSupport(t, dir, out),
  );
}

/** Returns `true` if `Ellipse` `e` intersects `Polygon` `poly` (works for convex & concave polygons). */
export function ellipseIntersectsPolygon(e: ReadonlyEllipse, poly: ReadonlyPolygon): boolean {
  const verts = poly.vertices;
  const n = verts.length;
  if (Ellipse.isEmpty(e) || n === 0) {
    return false;
  }
  if (polygonContainsPoint(poly, e.center) || ellipseContainsPoint(e, verts[0])) {
    return true;
  }
  for (let i = 0; i < n; i++) {
    scratchSeg2D.start.set(verts[i].x, verts[i].y);
    scratchSeg2D.end.set(verts[(i + 1) % n].x, verts[(i + 1) % n].y);
    if (ellipseIntersectsSegment(e, scratchSeg2D)) {
      return true;
    }
  }
  return false;
}

//////// Missing 2D segmentIntersect* point-returning queries

/** Computes the first hit point of segment `s` against circle `c` into `out`, or `null` if no hit. */
export function segmentIntersectCircle(
  s: ReadonlySegment2D,
  c: ReadonlyCircle,
  out = new Vec2(),
): Vec2 | null {
  return segmentViaRay2D(s, c, circleContainsPoint, rayIntersectCircle, out);
}

/** Computes the first hit point of segment `s` against box `r` into `out`, or `null` if no hit. */
export function segmentIntersectAABB(
  s: ReadonlySegment2D,
  r: ReadonlyAABB2D,
  out = new Vec2(),
): Vec2 | null {
  return segmentViaRay2D(s, r, aabbContainsPoint, rayIntersectAABB, out);
}

/** Computes the first hit point of segment `s` against `OBB2D` `obb` into `out`, or `null` if no hit. */
export function segmentIntersectOBB(
  s: ReadonlySegment2D,
  obb: ReadonlyOBB2D,
  out = new Vec2(),
): Vec2 | null {
  return segmentViaRay2D(s, obb, obbContainsPoint, rayIntersectOBB, out);
}

/** Computes the first hit point of segment `s` against `Triangle2D` `t` into `out`, or `null` if no hit. */
export function segmentIntersectTriangle(
  s: ReadonlySegment2D,
  t: ReadonlyTriangle2D,
  out = new Vec2(),
): Vec2 | null {
  return segmentViaRay2D(s, t, triangleContainsPoint, rayIntersectTriangle, out);
}

/** Computes the first hit point of segment `s` against `Capsule2D` `cap` into `out`, or `null` if no hit. */
export function segmentIntersectCapsule(
  s: ReadonlySegment2D,
  cap: ReadonlyCapsule2D,
  out = new Vec2(),
): Vec2 | null {
  return segmentViaRay2D(s, cap, capsuleContainsPoint, rayIntersectCapsule, out);
}

/** Computes the first hit point of segment `s` against `OrientedCapsule2D` `cap` into `out`, or `null` if no hit. */
export function segmentIntersectOrientedCapsule(
  s: ReadonlySegment2D,
  cap: ReadonlyOrientedCapsule2D,
  out = new Vec2(),
): Vec2 | null {
  return segmentViaRay2D(s, cap, orientedCapsuleContainsPoint, rayIntersectOrientedCapsule, out);
}

/** Computes the first hit point of segment `s` against `Ellipse` `e` into `out`, or `null` if no hit. */
export function segmentIntersectEllipse(
  s: ReadonlySegment2D,
  e: ReadonlyEllipse,
  out = new Vec2(),
): Vec2 | null {
  return segmentViaRay2D(s, e, ellipseContainsPoint, rayIntersectEllipse, out);
}

/** Computes the first hit point of segment `s` against `Polygon` `poly` into `out`, or `null` if no hit. */
export function segmentIntersectPolygon(
  s: ReadonlySegment2D,
  poly: ReadonlyPolygon,
  out = new Vec2(),
): Vec2 | null {
  return segmentViaRay2D(s, poly, polygonContainsPoint, rayIntersectPolygon, out);
}
