import type { ReadonlyAABB2D } from "../../geometry/2d/AABB2D.js";
import type { ReadonlyCapsule2D } from "../../geometry/2d/Capsule2D.js";
import type { ReadonlyCircle } from "../../geometry/2d/Circle.js";
import type { ReadonlyEllipse } from "../../geometry/2d/Ellipse.js";
import type { ReadonlyPolygon } from "../../geometry/2d/Polygon.js";
import type { ReadonlyRay2D } from "../../geometry/2d/Ray2D.js";
import type { ReadonlySegment2D } from "../../geometry/2d/Segment2D.js";
import type { ReadonlyVec2 } from "../../linear/Vec2.js";
import { AABB2D } from "../../geometry/2d/AABB2D.js";
import { Capsule2D } from "../../geometry/2d/Capsule2D.js";
import { Ellipse } from "../../geometry/2d/Ellipse.js";
import { Polygon } from "../../geometry/2d/Polygon.js";
import { Segment2D } from "../../geometry/2d/Segment2D.js";
import { Vec2 } from "../../linear/Vec2.js";
import {
  EPSILON,
  discardVec2,
  pointToSegmentDistSq2D,
  rayIntersectSegmentParam,
  segmentIntersect2D,
  segmentToSegmentDistanceSq2D,
} from "./_helpers.js";
import {
  aabbContainsAABB,
  aabbContainsPoint,
  circleContainsPoint,
  segmentIntersectsAABB,
} from "./primitives.js";

/** Returns `true` if `cap` contains `p`. */
export function capsuleContainsPoint(cap: ReadonlyCapsule2D, p: ReadonlyVec2): boolean {
  if (cap.radius < 0) {
    return false;
  }
  return Capsule2D.signedDistanceToPoint(cap, p) <= 0;
}

/** Returns `true` if `cap` completely contains circle `c`. */
export function capsuleContainsCircle(cap: ReadonlyCapsule2D, c: ReadonlyCircle): boolean {
  if (cap.radius < 0 || c.radius < 0 || c.radius > cap.radius) {
    return false;
  }
  return Capsule2D.signedDistanceToPoint(cap, c.center) <= -c.radius;
}

/** Returns `true` if `c` completely contains `cap`. */
export function circleContainsCapsule(c: ReadonlyCircle, cap: ReadonlyCapsule2D): boolean {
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
export function aabbContainsCapsule(r: ReadonlyAABB2D, cap: ReadonlyCapsule2D): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y || cap.radius < 0) {
    return false;
  }
  const bounds = Capsule2D.getBounds(cap, new AABB2D());
  return aabbContainsAABB(r, bounds);
}

/** Returns `true` if `e` contains `p`. */
export function ellipseContainsPoint(e: ReadonlyEllipse, p: ReadonlyVec2): boolean {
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
export function aabbContainsEllipse(r: ReadonlyAABB2D, e: ReadonlyEllipse): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y || e.radiusX < 0 || e.radiusY < 0) {
    return false;
  }
  const bounds = Ellipse.getBounds(e, new AABB2D());
  return aabbContainsAABB(r, bounds);
}

/** Returns `true` if `poly` contains `p`. */
export function polygonContainsPoint(poly: ReadonlyPolygon, p: ReadonlyVec2): boolean {
  if (poly.vertices.length < 3) {
    return false;
  }
  return Polygon.signedDistanceToPoint(poly, p) <= 0;
}

/** Returns `true` if `poly` completely contains circle `c`. */
export function polygonContainsCircle(poly: ReadonlyPolygon, c: ReadonlyCircle): boolean {
  if (poly.vertices.length < 3 || c.radius < 0) {
    return false;
  }
  return Polygon.signedDistanceToPoint(poly, c.center) <= -c.radius;
}

/** Returns `true` if `r` completely contains `poly`. */
export function aabbContainsPolygon(r: ReadonlyAABB2D, poly: ReadonlyPolygon): boolean {
  if (r.max.x < r.min.x || r.max.y < r.min.y || poly.vertices.length === 0) {
    return false;
  }
  for (let i = 0; i < poly.vertices.length; i++) {
    if (!aabbContainsPoint(r, poly.vertices[i])) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if `c` completely contains `poly`. */
export function circleContainsPolygon(c: ReadonlyCircle, poly: ReadonlyPolygon): boolean {
  if (c.radius < 0 || poly.vertices.length === 0) {
    return false;
  }
  for (let i = 0; i < poly.vertices.length; i++) {
    if (!circleContainsPoint(c, poly.vertices[i])) {
      return false;
    }
  }
  return true;
}

/** Returns `true` if `cap` intersects circle `c`. */
export function capsuleIntersectsCircle(cap: ReadonlyCapsule2D, c: ReadonlyCircle): boolean {
  if (cap.radius < 0 || c.radius < 0) {
    return false;
  }
  const rSum = cap.radius + c.radius;
  return (
    pointToSegmentDistSq2D(
      c.center.x,
      c.center.y,
      cap.start.x,
      cap.start.y,
      cap.end.x,
      cap.end.y,
    ) <=
    rSum * rSum
  );
}

/** Returns `true` if capsules `a` and `b` intersect. */
export function capsuleIntersectsCapsule(a: ReadonlyCapsule2D, b: ReadonlyCapsule2D): boolean {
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
export function capsuleIntersectsSegment(cap: ReadonlyCapsule2D, s: ReadonlySegment2D): boolean {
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

/** Returns `true` if `cap` intersects `AABB2D` `r`. */
export function capsuleIntersectsAABB(cap: ReadonlyCapsule2D, r: ReadonlyAABB2D): boolean {
  if (cap.radius < 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  const seg = { start: cap.start, end: cap.end };
  if (segmentIntersectsAABB(seg, r)) {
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
export function ellipseIntersectsCircle(e: ReadonlyEllipse, c: ReadonlyCircle): boolean {
  if (e.radiusX < 0 || e.radiusY < 0 || c.radius < 0) {
    return false;
  }
  return Ellipse.distanceToPoint(e, c.center) <= c.radius;
}

/** Returns `true` if `e` intersects line segment `s`. */
export function ellipseIntersectsSegment(e: ReadonlyEllipse, s: ReadonlySegment2D): boolean {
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

/** Returns `true` if `e` intersects `AABB2D` `r`. */
export function ellipseIntersectsAABB(e: ReadonlyEllipse, r: ReadonlyAABB2D): boolean {
  if (e.radiusX < 0 || e.radiusY < 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  if (aabbContainsPoint(r, e.center)) {
    return true;
  }
  if (ellipseContainsPoint(e, r.min)) {
    return true;
  }
  const edges: ReadonlySegment2D[] = [
    { start: { x: r.min.x, y: r.min.y }, end: { x: r.max.x, y: r.min.y } },
    { start: { x: r.max.x, y: r.min.y }, end: { x: r.max.x, y: r.max.y } },
    { start: { x: r.max.x, y: r.max.y }, end: { x: r.min.x, y: r.max.y } },
    { start: { x: r.min.x, y: r.max.y }, end: { x: r.min.x, y: r.min.y } },
  ];
  for (let i = 0; i < 4; i++) {
    if (ellipseIntersectsSegment(e, edges[i])) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if `poly` intersects line segment `s`. */
export function polygonIntersectsSegment(poly: ReadonlyPolygon, s: ReadonlySegment2D): boolean {
  const verts = poly.vertices;
  const n = verts.length;
  if (n === 0) {
    return false;
  }
  if (n >= 3 && (polygonContainsPoint(poly, s.start) || polygonContainsPoint(poly, s.end))) {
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
export function polygonIntersectsCircle(poly: ReadonlyPolygon, c: ReadonlyCircle): boolean {
  if (poly.vertices.length === 0 || c.radius < 0) {
    return false;
  }
  return Polygon.distanceToPoint(poly, c.center) <= c.radius;
}

/** Returns `true` if `poly` intersects `AABB2D` `r`. */
export function polygonIntersectsAABB(poly: ReadonlyPolygon, r: ReadonlyAABB2D): boolean {
  const verts = poly.vertices;
  const n = verts.length;
  if (n === 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
    return false;
  }
  for (let i = 0; i < n; i++) {
    if (aabbContainsPoint(r, verts[i])) {
      return true;
    }
  }
  if (n >= 3 && polygonContainsPoint(poly, r.min)) {
    return true;
  }
  const edgeCount = n === 2 ? 1 : n;
  for (let i = 0; i < edgeCount; i++) {
    if (segmentIntersectsAABB({ start: verts[i], end: verts[(i + 1) % n] }, r)) {
      return true;
    }
  }
  return false;
}

/** Returns `true` if polygons `a` and `b` intersect (supports convex and simple concave polygons). */
export function polygonIntersectsPolygon(a: ReadonlyPolygon, b: ReadonlyPolygon): boolean {
  const va = a.vertices;
  const vb = b.vertices;
  const na = va.length;
  const nb = vb.length;
  if (na === 0 || nb === 0) {
    return false;
  }
  if (nb >= 3) {
    for (let i = 0; i < na; i++) {
      if (polygonContainsPoint(b, va[i])) {
        return true;
      }
    }
  }
  if (na >= 3) {
    for (let i = 0; i < nb; i++) {
      if (polygonContainsPoint(a, vb[i])) {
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
export function rayIntersectsCapsule(ray: ReadonlyRay2D, cap: ReadonlyCapsule2D): boolean {
  return rayIntersectCapsule(ray, cap, discardVec2) !== null;
}

/** Returns `true` if `ray` intersects `e`. */
export function rayIntersectsEllipse(ray: ReadonlyRay2D, e: ReadonlyEllipse): boolean {
  return rayIntersectEllipse(ray, e, discardVec2) !== null;
}

/** Returns `true` if `ray` intersects `poly`. */
export function rayIntersectsPolygon(ray: ReadonlyRay2D, poly: ReadonlyPolygon): boolean {
  return rayIntersectPolygon(ray, poly, discardVec2) !== null;
}

/** Computes the closest intersection point of `ray` with `cap` into `out`, or `null` if disjoint. */
export function rayIntersectCapsule(
  ray: ReadonlyRay2D,
  cap: ReadonlyCapsule2D,
  out = new Vec2(),
): Vec2 | null {
  if (cap.radius < 0) {
    return null;
  }
  if (capsuleContainsPoint(cap, ray.origin)) {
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
export function rayIntersectEllipse(
  ray: ReadonlyRay2D,
  e: ReadonlyEllipse,
  out = new Vec2(),
): Vec2 | null {
  if (e.radiusX < 0 || e.radiusY < 0) {
    return null;
  }
  if (ellipseContainsPoint(e, ray.origin)) {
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
export function rayIntersectPolygon(
  ray: ReadonlyRay2D,
  poly: ReadonlyPolygon,
  out = new Vec2(),
): Vec2 | null {
  const verts = poly.vertices;
  const n = verts.length;
  if (n === 0) {
    return null;
  }
  if (n >= 3 && polygonContainsPoint(poly, ray.origin)) {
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
