import type { ReadonlyBezier2D } from "../geometry/2d/Bezier2D.js";
import { Bezier2D } from "../geometry/2d/Bezier2D.js";
import type { ReadonlyBox2D } from "../geometry/2d/Box2D.js";
import { Box2D } from "../geometry/2d/Box2D.js";
import type { ReadonlyCapsule2D } from "../geometry/2d/Capsule2D.js";
import { Capsule2D } from "../geometry/2d/Capsule2D.js";
import type { ReadonlyCircle } from "../geometry/2d/Circle.js";
import type { ReadonlyEllipse } from "../geometry/2d/Ellipse.js";
import { Ellipse } from "../geometry/2d/Ellipse.js";
import type { ReadonlyLine2D } from "../geometry/2d/Line2D.js";
import { Line2D } from "../geometry/2d/Line2D.js";
import type { ReadonlyOBB2D } from "../geometry/2d/OBB2D.js";
import { OBB2D } from "../geometry/2d/OBB2D.js";
import type { ReadonlyOrientedCapsule2D } from "../geometry/2d/OrientedCapsule2D.js";
import { OrientedCapsule2D } from "../geometry/2d/OrientedCapsule2D.js";
import type { ReadonlyPolygon } from "../geometry/2d/Polygon.js";
import { Polygon } from "../geometry/2d/Polygon.js";
import type { ReadonlyRay2D } from "../geometry/2d/Ray2D.js";
import type { ReadonlySegment2D } from "../geometry/2d/Segment2D.js";
import { Segment2D } from "../geometry/2d/Segment2D.js";
import type { ReadonlyTriangle2D } from "../geometry/2d/Triangle2D.js";
import { Triangle2D } from "../geometry/2d/Triangle2D.js";
import type { ReadonlyVec2 } from "../vector/Vec2.js";
import { Vec2 } from "../vector/Vec2.js";

const EPSILON = 1e-12;
const BEZIER_FLATNESS_SQ = 1e-10;
const BEZIER_MAX_DEPTH = 14;

/** Write-only discard sink for boolean `*Intersects*` wrappers (never read, never returned). */
const discardVec2 = new Vec2();

function pointToSegmentDistSq2D(
  px: number,
  py: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
): number {
  const dx = bx - ax;
  const dy = by - ay;
  const lenSq = dx * dx + dy * dy;
  let t = 0;
  if (lenSq > 0) {
    t = ((px - ax) * dx + (py - ay) * dy) / lenSq;
    if (t < 0) t = 0;
    else if (t > 1) t = 1;
  }
  const ex = px - (ax + dx * t);
  const ey = py - (ay + dy * t);
  return ex * ex + ey * ey;
}

function orientedCapsule2DToCapsule(cap: ReadonlyOrientedCapsule2D): ReadonlyCapsule2D {
  const ux = -Math.sin(cap.rotation) * cap.halfHeight;
  const uy = Math.cos(cap.rotation) * cap.halfHeight;
  return {
    start: { x: cap.center.x - ux, y: cap.center.y - uy },
    end: { x: cap.center.x + ux, y: cap.center.y + uy },
    radius: cap.radius,
  };
}

function obb2DCorners(obb: ReadonlyOBB2D): [Vec2, Vec2, Vec2, Vec2] {
  const c = Math.cos(obb.rotation);
  const s = Math.sin(obb.rotation);
  const exX = c * obb.halfExtents.x;
  const exY = s * obb.halfExtents.x;
  const eyX = -s * obb.halfExtents.y;
  const eyY = c * obb.halfExtents.y;
  const cx = obb.center.x;
  const cy = obb.center.y;
  return [
    new Vec2(cx - exX - eyX, cy - exY - eyY),
    new Vec2(cx + exX - eyX, cy + exY - eyY),
    new Vec2(cx + exX + eyX, cy + exY + eyY),
    new Vec2(cx - exX + eyX, cy - exY + eyY),
  ];
}

function obb2DLocalBox(obb: ReadonlyOBB2D): ReadonlyBox2D {
  return {
    min: { x: -obb.halfExtents.x, y: -obb.halfExtents.y },
    max: { x: obb.halfExtents.x, y: obb.halfExtents.y },
  };
}

function solveCubicInUnitInterval(a: number, b: number, c: number, d: number): number[] {
  const roots: number[] = [];
  const tryPush = (t: number): void => {
    if (t >= -1e-9 && t <= 1 + 1e-9) {
      let r = Math.max(0, Math.min(1, t));
      // One Newton-Raphson polish step for numerical accuracy
      const f = ((a * r + b) * r + c) * r + d;
      const df = (3 * a * r + 2 * b) * r + c;
      if (Math.abs(df) > 1e-14) {
        const next = r - f / df;
        if (next >= -1e-9 && next <= 1 + 1e-9) {
          r = Math.max(0, Math.min(1, next));
        }
      }
      roots.push(r);
    }
  };

  if (Math.abs(a) <= EPSILON) {
    if (Math.abs(b) <= EPSILON) {
      if (Math.abs(c) > EPSILON) {
        tryPush(-d / c);
      }
      return roots;
    }
    const disc = c * c - 4 * b * d;
    if (disc >= -EPSILON) {
      const s = Math.sqrt(Math.max(0, disc));
      tryPush((-c - s) / (2 * b));
      if (s > 0) {
        tryPush((-c + s) / (2 * b));
      }
    }
    return roots;
  }

  const invA = 1 / a;
  const b1 = b * invA;
  const c1 = c * invA;
  const d1 = d * invA;
  const b1Over3 = b1 / 3;
  const p = c1 - b1 * b1Over3;
  const q = (2 * b1 * b1 * b1) / 27 - (b1 * c1) / 3 + d1;
  const halfQ = q * 0.5;
  const thirdP = p / 3;
  const disc = halfQ * halfQ + thirdP * thirdP * thirdP;

  if (disc > EPSILON) {
    const sqrtD = Math.sqrt(disc);
    const u = Math.cbrt(-halfQ + sqrtD);
    const v = Math.cbrt(-halfQ - sqrtD);
    tryPush(u + v - b1Over3);
  } else if (disc >= -EPSILON) {
    const u = Math.cbrt(-halfQ);
    tryPush(2 * u - b1Over3);
    tryPush(-u - b1Over3);
  } else {
    const r = Math.sqrt(-thirdP);
    const phi = Math.acos(Math.max(-1, Math.min(1, -halfQ / (r * r * r))));
    const twoR = 2 * r;
    tryPush(twoR * Math.cos(phi / 3) - b1Over3);
    tryPush(twoR * Math.cos((phi + 2 * Math.PI) / 3) - b1Over3);
    tryPush(twoR * Math.cos((phi + 4 * Math.PI) / 3) - b1Over3);
  }

  return roots;
}

function splitBezier2DHalf(b: ReadonlyBezier2D): [ReadonlyBezier2D, ReadonlyBezier2D] {
  const m01x = (b.p0.x + b.p1.x) * 0.5;
  const m01y = (b.p0.y + b.p1.y) * 0.5;
  const m12x = (b.p1.x + b.p2.x) * 0.5;
  const m12y = (b.p1.y + b.p2.y) * 0.5;
  const m23x = (b.p2.x + b.p3.x) * 0.5;
  const m23y = (b.p2.y + b.p3.y) * 0.5;
  const m012x = (m01x + m12x) * 0.5;
  const m012y = (m01y + m12y) * 0.5;
  const m123x = (m12x + m23x) * 0.5;
  const m123y = (m12y + m23y) * 0.5;
  const midx = (m012x + m123x) * 0.5;
  const midy = (m012y + m123y) * 0.5;
  const mid = { x: midx, y: midy };
  return [
    { p0: b.p0, p1: { x: m01x, y: m01y }, p2: { x: m012x, y: m012y }, p3: mid },
    { p0: mid, p1: { x: m123x, y: m123y }, p2: { x: m23x, y: m23y }, p3: b.p3 },
  ];
}

function bezier2DFlatnessSq(b: ReadonlyBezier2D): number {
  const ux = 3 * b.p1.x - 2 * b.p0.x - b.p3.x;
  const uy = 3 * b.p1.y - 2 * b.p0.y - b.p3.y;
  const vx = 3 * b.p2.x - 2 * b.p3.x - b.p0.x;
  const vy = 3 * b.p2.y - 2 * b.p3.y - b.p0.y;
  const maxX = Math.max(ux * ux, vx * vx);
  const maxY = Math.max(uy * uy, vy * vy);
  return (maxX + maxY) / 16;
}

function convexContainsBezier2D(
  b: ReadonlyBezier2D,
  containsPoint: (p: ReadonlyVec2) => boolean,
  depth = 0,
): boolean {
  if (!containsPoint(b.p0) || !containsPoint(b.p3)) {
    return false;
  }
  if (containsPoint(b.p1) && containsPoint(b.p2)) {
    return true;
  }
  if (depth >= BEZIER_MAX_DEPTH) {
    return containsPoint(Bezier2D.at(b, 0.5));
  }
  const [left, right] = splitBezier2DHalf(b);
  return (
    convexContainsBezier2D(left, containsPoint, depth + 1) &&
    convexContainsBezier2D(right, containsPoint, depth + 1)
  );
}

function linearIntersectBezier2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  b: ReadonlyBezier2D,
  minU: number,
  maxU: number,
  out: Vec2,
): Vec2 | null {
  const lenSq = dx * dx + dy * dy;
  if (lenSq <= EPSILON) {
    return Bezier2D.distanceToPointSq(b, { x: ox, y: oy }) <= EPSILON ? out.set(ox, oy) : null;
  }
  const invLen = 1 / Math.sqrt(lenSq);
  const nx = -dy * invLen;
  const ny = dx * invLen;

  const d0 = (b.p0.x - ox) * nx + (b.p0.y - oy) * ny;
  const d1 = (b.p1.x - ox) * nx + (b.p1.y - oy) * ny;
  const d2 = (b.p2.x - ox) * nx + (b.p2.y - oy) * ny;
  const d3 = (b.p3.x - ox) * nx + (b.p3.y - oy) * ny;

  if (
    Math.abs(d0) <= 1e-9 &&
    Math.abs(d1) <= 1e-9 &&
    Math.abs(d2) <= 1e-9 &&
    Math.abs(d3) <= 1e-9
  ) {
    // Collinear curve: compute exact [lo, hi] of u(t) = ((B(t) - O) · D) / |D|^2 over t in [0, 1],
    // accounting for interior extrema when p1/p2 overshoot p0/p3.
    const u0 = ((b.p0.x - ox) * dx + (b.p0.y - oy) * dy) / lenSq;
    const u1 = ((b.p1.x - ox) * dx + (b.p1.y - oy) * dy) / lenSq;
    const u2 = ((b.p2.x - ox) * dx + (b.p2.y - oy) * dy) / lenSq;
    const u3 = ((b.p3.x - ox) * dx + (b.p3.y - oy) * dy) / lenSq;
    let lo = Math.min(u0, u3);
    let hi = Math.max(u0, u3);

    // Derivative u'(t) = 3 * (a*t^2 + 2*b*t + c) = 0
    const qa = -u0 + 3 * u1 - 3 * u2 + u3;
    const qb = 2 * (u0 - 2 * u1 + u2);
    const qc = u1 - u0;
    const evalU = (t: number): void => {
      if (t > 0 && t < 1) {
        const mt = 1 - t;
        const val = mt * mt * mt * u0 + 3 * mt * mt * t * u1 + 3 * mt * t * t * u2 + t * t * t * u3;
        if (val < lo) lo = val;
        if (val > hi) hi = val;
      }
    };
    if (Math.abs(qa) <= 1e-12) {
      if (Math.abs(qb) > 1e-12) {
        evalU(-qc / qb);
      }
    } else {
      const disc = qb * qb - 4 * qa * qc;
      if (disc >= 0) {
        const sqrtDisc = Math.sqrt(disc);
        const inv2a = 1 / (2 * qa);
        evalU((-qb - sqrtDisc) * inv2a);
        evalU((-qb + sqrtDisc) * inv2a);
      }
    }

    if (hi < minU - 1e-9 || lo > maxU + 1e-9) {
      return null;
    }
    const uHit = Math.max(lo, minU);
    return out.set(ox + dx * uHit, oy + dy * uHit);
  }

  const c3 = -d0 + 3 * d1 - 3 * d2 + d3;
  const c2 = 3 * d0 - 6 * d1 + 3 * d2;
  const c1 = -3 * d0 + 3 * d1;
  const c0 = d0;

  const roots = solveCubicInUnitInterval(c3, c2, c1, c0);
  let bestU = Infinity;
  let bestX = 0;
  let bestY = 0;
  const tmp = new Vec2();

  for (let i = 0; i < roots.length; i++) {
    Bezier2D.at(b, roots[i], tmp);
    const u = ((tmp.x - ox) * dx + (tmp.y - oy) * dy) / lenSq;
    if (u >= minU - 1e-9 && u <= maxU + 1e-9 && u < bestU) {
      bestU = u;
      bestX = tmp.x;
      bestY = tmp.y;
    }
  }

  if (bestU === Infinity) {
    return null;
  }
  return out.set(bestX, bestY);
}

function bezierIntersectsBezier2DRec(
  a: ReadonlyBezier2D,
  b: ReadonlyBezier2D,
  depth: number,
): boolean {
  const aMinX = Math.min(a.p0.x, a.p1.x, a.p2.x, a.p3.x);
  const aMaxX = Math.max(a.p0.x, a.p1.x, a.p2.x, a.p3.x);
  const aMinY = Math.min(a.p0.y, a.p1.y, a.p2.y, a.p3.y);
  const aMaxY = Math.max(a.p0.y, a.p1.y, a.p2.y, a.p3.y);
  const bMinX = Math.min(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
  const bMaxX = Math.max(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
  const bMinY = Math.min(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
  const bMaxY = Math.max(b.p0.y, b.p1.y, b.p2.y, b.p3.y);

  if (
    aMaxX < bMinX - EPSILON ||
    bMaxX < aMinX - EPSILON ||
    aMaxY < bMinY - EPSILON ||
    bMaxY < aMinY - EPSILON
  ) {
    return false;
  }

  const aFlat = bezier2DFlatnessSq(a) <= BEZIER_FLATNESS_SQ;
  const bFlat = bezier2DFlatnessSq(b) <= BEZIER_FLATNESS_SQ;
  if ((aFlat && bFlat) || depth >= BEZIER_MAX_DEPTH) {
    return (
      segmentIntersect2D(a.p0.x, a.p0.y, a.p3.x, a.p3.y, b.p0.x, b.p0.y, b.p3.x, b.p3.y) !== null
    );
  }

  const aDiagSq = (aMaxX - aMinX) * (aMaxX - aMinX) + (aMaxY - aMinY) * (aMaxY - aMinY);
  const bDiagSq = (bMaxX - bMinX) * (bMaxX - bMinX) + (bMaxY - bMinY) * (bMaxY - bMinY);
  if (!aFlat && (bFlat || aDiagSq >= bDiagSq)) {
    const [aL, aR] = splitBezier2DHalf(a);
    return (
      bezierIntersectsBezier2DRec(aL, b, depth + 1) || bezierIntersectsBezier2DRec(aR, b, depth + 1)
    );
  }
  const [bL, bR] = splitBezier2DHalf(b);
  return (
    bezierIntersectsBezier2DRec(a, bL, depth + 1) || bezierIntersectsBezier2DRec(a, bR, depth + 1)
  );
}

function bezierIntersectsCircle2DRec(
  b: ReadonlyBezier2D,
  c: ReadonlyCircle,
  depth: number,
): boolean {
  const minX = Math.min(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
  const maxX = Math.max(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
  const minY = Math.min(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
  const maxY = Math.max(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
  if (
    maxX < c.center.x - c.radius - EPSILON ||
    minX > c.center.x + c.radius + EPSILON ||
    maxY < c.center.y - c.radius - EPSILON ||
    minY > c.center.y + c.radius + EPSILON
  ) {
    return false;
  }
  if (Collision2D.circleContainsPoint(c, b.p0) || Collision2D.circleContainsPoint(c, b.p3)) {
    return true;
  }
  if (bezier2DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return Collision2D.segmentIntersectsCircle({ start: b.p0, end: b.p3 }, c);
  }
  const [left, right] = splitBezier2DHalf(b);
  return (
    bezierIntersectsCircle2DRec(left, c, depth + 1) ||
    bezierIntersectsCircle2DRec(right, c, depth + 1)
  );
}

function bezierIntersectsCapsule2DRec(
  b: ReadonlyBezier2D,
  cap: ReadonlyCapsule2D,
  depth: number,
): boolean {
  const minX = Math.min(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
  const maxX = Math.max(b.p0.x, b.p1.x, b.p2.x, b.p3.x);
  const minY = Math.min(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
  const maxY = Math.max(b.p0.y, b.p1.y, b.p2.y, b.p3.y);
  const capMinX = Math.min(cap.start.x, cap.end.x) - cap.radius;
  const capMaxX = Math.max(cap.start.x, cap.end.x) + cap.radius;
  const capMinY = Math.min(cap.start.y, cap.end.y) - cap.radius;
  const capMaxY = Math.max(cap.start.y, cap.end.y) + cap.radius;
  if (
    maxX < capMinX - EPSILON ||
    minX > capMaxX + EPSILON ||
    maxY < capMinY - EPSILON ||
    minY > capMaxY + EPSILON
  ) {
    return false;
  }
  if (Collision2D.capsuleContainsPoint(cap, b.p0) || Collision2D.capsuleContainsPoint(cap, b.p3)) {
    return true;
  }
  if (bezier2DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return Collision2D.capsuleIntersectsSegment(cap, { start: b.p0, end: b.p3 });
  }
  const [left, right] = splitBezier2DHalf(b);
  return (
    bezierIntersectsCapsule2DRec(left, cap, depth + 1) ||
    bezierIntersectsCapsule2DRec(right, cap, depth + 1)
  );
}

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
  if (segmentIntersect2D(ax, ay, bx, by, cx, cy, dx, dy, discardVec2) !== null) {
    return 0;
  }
  const d1 = pointToSegmentDistSq2D(cx, cy, ax, ay, bx, by);
  const d2 = pointToSegmentDistSq2D(dx, dy, ax, ay, bx, by);
  const d3 = pointToSegmentDistSq2D(ax, ay, cx, cy, dx, dy);
  const d4 = pointToSegmentDistSq2D(bx, by, cx, cy, dx, dy);
  return Math.min(d1, d2, d3, d4);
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
    const d0 = pointToSegmentDistSq2D(c.center.x, c.center.y, t.a.x, t.a.y, t.b.x, t.b.y);
    if (d0 < rSq) return false;
    const d1 = pointToSegmentDistSq2D(c.center.x, c.center.y, t.b.x, t.b.y, t.c.x, t.c.y);
    if (d1 < rSq) return false;
    const d2 = pointToSegmentDistSq2D(c.center.x, c.center.y, t.c.x, t.c.y, t.a.x, t.a.y);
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
    return Collision2D.rayIntersectCircle(ray, c, discardVec2) !== null;
  }

  /** Returns `true` if ray `ray` intersects box `r` (`false` if empty). */
  static rayIntersectsBox(ray: ReadonlyRay2D, r: ReadonlyBox2D): boolean {
    return Collision2D.rayIntersectBox(ray, r, discardVec2) !== null;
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
    return Collision2D.rayIntersectTriangle(ray, t, discardVec2) !== null;
  }

  /** Returns `true` if rays `a` and `b` intersect. */
  static rayIntersectsRay(a: ReadonlyRay2D, b: ReadonlyRay2D): boolean {
    return Collision2D.rayIntersectRay(a, b, discardVec2) !== null;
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
    return Collision2D.rayIntersectCapsule(ray, cap, discardVec2) !== null;
  }

  /** Returns `true` if `ray` intersects `e`. */
  static rayIntersectsEllipse(ray: ReadonlyRay2D, e: ReadonlyEllipse): boolean {
    return Collision2D.rayIntersectEllipse(ray, e, discardVec2) !== null;
  }

  /** Returns `true` if `ray` intersects `poly`. */
  static rayIntersectsPolygon(ray: ReadonlyRay2D, poly: ReadonlyPolygon): boolean {
    return Collision2D.rayIntersectPolygon(ray, poly, discardVec2) !== null;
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
    return Collision2D.lineIntersectLine(a, b, discardVec2) !== null;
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
    return Collision2D.lineIntersectRay(l, ray, discardVec2) !== null;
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
    return Collision2D.lineIntersectBox(l, r, discardVec2) !== null;
  }

  /** Returns `true` if infinite line `l` intersects triangle `t`. */
  static lineIntersectsTriangle(l: ReadonlyLine2D, t: ReadonlyTriangle2D): boolean {
    return Collision2D.lineIntersectTriangle(l, t, discardVec2) !== null;
  }

  /** Returns `true` if infinite line `l` intersects capsule `cap` (`false` if empty). */
  static lineIntersectsCapsule(l: ReadonlyLine2D, cap: ReadonlyCapsule2D): boolean {
    return Collision2D.lineIntersectCapsule(l, cap, discardVec2) !== null;
  }

  /** Returns `true` if infinite line `l` intersects ellipse `e` (`false` if empty). */
  static lineIntersectsEllipse(l: ReadonlyLine2D, e: ReadonlyEllipse): boolean {
    return Collision2D.lineIntersectEllipse(l, e, discardVec2) !== null;
  }

  /** Returns `true` if infinite line `l` intersects polygon `poly`. */
  static lineIntersectsPolygon(l: ReadonlyLine2D, poly: ReadonlyPolygon): boolean {
    return Collision2D.lineIntersectPolygon(l, poly, discardVec2) !== null;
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

  //////// OBB2D containment

  /** Returns `true` if `obb` contains `p` (inclusive of boundary, `false` if empty). */
  static obbContainsPoint(obb: ReadonlyOBB2D, p: ReadonlyVec2): boolean {
    return OBB2D.containsPoint(obb, p);
  }

  /** Returns `true` if `a` fully contains `b` (`false` if either is empty). */
  static obbContainsOBB(a: ReadonlyOBB2D, b: ReadonlyOBB2D): boolean {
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

  /** Returns `true` if `obb` fully contains `Box2D` `r` (`false` if either is empty). */
  static obbContainsBox(obb: ReadonlyOBB2D, r: ReadonlyBox2D): boolean {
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
  static obbContainsCircle(obb: ReadonlyOBB2D, c: ReadonlyCircle): boolean {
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
  static obbContainsSegment(obb: ReadonlyOBB2D, s: ReadonlySegment2D): boolean {
    return OBB2D.containsPoint(obb, s.start) && OBB2D.containsPoint(obb, s.end);
  }

  /** Returns `true` if `obb` fully contains triangle `t` (`false` if empty). */
  static obbContainsTriangle(obb: ReadonlyOBB2D, t: ReadonlyTriangle2D): boolean {
    return (
      OBB2D.containsPoint(obb, t.a) &&
      OBB2D.containsPoint(obb, t.b) &&
      OBB2D.containsPoint(obb, t.c)
    );
  }

  /** Returns `true` if `obb` fully contains capsule `cap`. */
  static obbContainsCapsule(obb: ReadonlyOBB2D, cap: ReadonlyCapsule2D): boolean {
    if (OBB2D.isEmpty(obb) || cap.radius < 0) {
      return false;
    }
    return (
      Collision2D.obbContainsCircle(obb, { center: cap.start, radius: cap.radius }) &&
      Collision2D.obbContainsCircle(obb, { center: cap.end, radius: cap.radius })
    );
  }

  /** Returns `true` if `obb` fully contains oriented capsule `cap`. */
  static obbContainsOrientedCapsule(obb: ReadonlyOBB2D, cap: ReadonlyOrientedCapsule2D): boolean {
    if (OBB2D.isEmpty(obb) || OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    return Collision2D.obbContainsCapsule(obb, orientedCapsule2DToCapsule(cap));
  }

  /** Returns `true` if `obb` fully contains polygon `poly`. */
  static obbContainsPolygon(obb: ReadonlyOBB2D, poly: ReadonlyPolygon): boolean {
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
  static obbContainsBezier(obb: ReadonlyOBB2D, b: ReadonlyBezier2D): boolean {
    if (OBB2D.isEmpty(obb)) {
      return false;
    }
    return convexContainsBezier2D(b, (p) => OBB2D.containsPoint(obb, p));
  }

  /** Returns `true` if `Box2D` `r` fully contains `obb`. */
  static boxContainsOBB(r: ReadonlyBox2D, obb: ReadonlyOBB2D): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y || OBB2D.isEmpty(obb)) {
      return false;
    }
    const corners = obb2DCorners(obb);
    return (
      Collision2D.boxContainsPoint(r, corners[0]) &&
      Collision2D.boxContainsPoint(r, corners[1]) &&
      Collision2D.boxContainsPoint(r, corners[2]) &&
      Collision2D.boxContainsPoint(r, corners[3])
    );
  }

  /** Returns `true` if circle `c` fully contains `obb`. */
  static circleContainsOBB(c: ReadonlyCircle, obb: ReadonlyOBB2D): boolean {
    if (c.radius < 0 || OBB2D.isEmpty(obb)) {
      return false;
    }
    const corners = obb2DCorners(obb);
    return (
      Collision2D.circleContainsPoint(c, corners[0]) &&
      Collision2D.circleContainsPoint(c, corners[1]) &&
      Collision2D.circleContainsPoint(c, corners[2]) &&
      Collision2D.circleContainsPoint(c, corners[3])
    );
  }

  /** Returns `true` if triangle `t` fully contains `obb`. */
  static triangleContainsOBB(t: ReadonlyTriangle2D, obb: ReadonlyOBB2D): boolean {
    if (OBB2D.isEmpty(obb)) {
      return false;
    }
    const corners = obb2DCorners(obb);
    return (
      Collision2D.triangleContainsPoint(t, corners[0]) &&
      Collision2D.triangleContainsPoint(t, corners[1]) &&
      Collision2D.triangleContainsPoint(t, corners[2]) &&
      Collision2D.triangleContainsPoint(t, corners[3])
    );
  }

  /** Returns `true` if capsule `cap` fully contains `obb`. */
  static capsuleContainsOBB(cap: ReadonlyCapsule2D, obb: ReadonlyOBB2D): boolean {
    if (cap.radius < 0 || OBB2D.isEmpty(obb)) {
      return false;
    }
    const corners = obb2DCorners(obb);
    return (
      Collision2D.capsuleContainsPoint(cap, corners[0]) &&
      Collision2D.capsuleContainsPoint(cap, corners[1]) &&
      Collision2D.capsuleContainsPoint(cap, corners[2]) &&
      Collision2D.capsuleContainsPoint(cap, corners[3])
    );
  }

  /** Returns `true` if ellipse `e` fully contains `obb`. */
  static ellipseContainsOBB(e: ReadonlyEllipse, obb: ReadonlyOBB2D): boolean {
    if (e.radiusX < 0 || e.radiusY < 0 || OBB2D.isEmpty(obb)) {
      return false;
    }
    const corners = obb2DCorners(obb);
    return (
      Collision2D.ellipseContainsPoint(e, corners[0]) &&
      Collision2D.ellipseContainsPoint(e, corners[1]) &&
      Collision2D.ellipseContainsPoint(e, corners[2]) &&
      Collision2D.ellipseContainsPoint(e, corners[3])
    );
  }

  //////// OBB2D intersections

  /** Returns `true` if `a` and `b` intersect. */
  static obbIntersectsOBB(a: ReadonlyOBB2D, b: ReadonlyOBB2D): boolean {
    return OBB2D.intersects(a, b);
  }

  /** Returns `true` if `obb` intersects `Box2D` `r`. */
  static obbIntersectsBox(obb: ReadonlyOBB2D, r: ReadonlyBox2D): boolean {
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
  static obbIntersectsCircle(obb: ReadonlyOBB2D, c: ReadonlyCircle): boolean {
    if (OBB2D.isEmpty(obb) || c.radius < 0) {
      return false;
    }
    return OBB2D.distanceToPoint(obb, c.center) <= c.radius;
  }

  /** Returns `true` if `obb` intersects line segment `s`. */
  static obbIntersectsSegment(obb: ReadonlyOBB2D, s: ReadonlySegment2D): boolean {
    if (OBB2D.isEmpty(obb)) {
      return false;
    }
    const start = OBB2D.worldToLocal(obb, s.start);
    const end = OBB2D.worldToLocal(obb, s.end);
    return Collision2D.segmentIntersectsBox({ start, end }, obb2DLocalBox(obb));
  }

  /** Returns `true` if `obb` intersects triangle `t`. */
  static obbIntersectsTriangle(obb: ReadonlyOBB2D, t: ReadonlyTriangle2D): boolean {
    if (OBB2D.isEmpty(obb)) {
      return false;
    }
    const localTri: ReadonlyTriangle2D = {
      a: OBB2D.worldToLocal(obb, t.a),
      b: OBB2D.worldToLocal(obb, t.b),
      c: OBB2D.worldToLocal(obb, t.c),
    };
    return Collision2D.triangleIntersectsBox(localTri, obb2DLocalBox(obb));
  }

  /** Returns `true` if `obb` intersects capsule `cap`. */
  static obbIntersectsCapsule(obb: ReadonlyOBB2D, cap: ReadonlyCapsule2D): boolean {
    if (OBB2D.isEmpty(obb) || cap.radius < 0) {
      return false;
    }
    const localCap: ReadonlyCapsule2D = {
      start: OBB2D.worldToLocal(obb, cap.start),
      end: OBB2D.worldToLocal(obb, cap.end),
      radius: cap.radius,
    };
    return Collision2D.capsuleIntersectsBox(localCap, obb2DLocalBox(obb));
  }

  /** Returns `true` if `obb` intersects oriented capsule `cap`. */
  static obbIntersectsOrientedCapsule(obb: ReadonlyOBB2D, cap: ReadonlyOrientedCapsule2D): boolean {
    if (OBB2D.isEmpty(obb) || OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    return Collision2D.obbIntersectsCapsule(obb, orientedCapsule2DToCapsule(cap));
  }

  /** Returns `true` if `obb` intersects ellipse `e`. */
  static obbIntersectsEllipse(obb: ReadonlyOBB2D, e: ReadonlyEllipse): boolean {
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
      return Collision2D.obbIntersectsSegment(obb, seg);
    }
    // Transform OBB corners into ellipse's unit-circle space
    const unitVerts: Vec2[] = [];
    for (let i = 0; i < 4; i++) {
      const dx = corners[i].x - e.center.x;
      const dy = corners[i].y - e.center.y;
      unitVerts.push(
        new Vec2((dx * cos + dy * sin) / e.radiusX, (-dx * sin + dy * cos) / e.radiusY),
      );
    }
    return Collision2D.polygonIntersectsCircle(
      { vertices: unitVerts },
      { center: { x: 0, y: 0 }, radius: 1 },
    );
  }

  /** Returns `true` if `obb` intersects polygon `poly`. */
  static obbIntersectsPolygon(obb: ReadonlyOBB2D, poly: ReadonlyPolygon): boolean {
    if (OBB2D.isEmpty(obb) || poly.vertices.length === 0) {
      return false;
    }
    const localVerts: Vec2[] = [];
    for (let i = 0; i < poly.vertices.length; i++) {
      localVerts.push(OBB2D.worldToLocal(obb, poly.vertices[i]));
    }
    return Collision2D.polygonIntersectsBox({ vertices: localVerts }, obb2DLocalBox(obb));
  }

  /** Returns `true` if `obb` intersects Bézier curve `b`. */
  static obbIntersectsBezier(obb: ReadonlyOBB2D, b: ReadonlyBezier2D): boolean {
    if (OBB2D.isEmpty(obb)) {
      return false;
    }
    const localBezier: ReadonlyBezier2D = {
      p0: OBB2D.worldToLocal(obb, b.p0),
      p1: OBB2D.worldToLocal(obb, b.p1),
      p2: OBB2D.worldToLocal(obb, b.p2),
      p3: OBB2D.worldToLocal(obb, b.p3),
    };
    return Collision2D.bezierIntersectsBox(localBezier, obb2DLocalBox(obb));
  }

  /** Returns `true` if `ray` intersects `obb`. */
  static rayIntersectsOBB(ray: ReadonlyRay2D, obb: ReadonlyOBB2D): boolean {
    return Collision2D.rayIntersectOBB(ray, obb, discardVec2) !== null;
  }

  /** Returns `true` if infinite line `l` intersects `obb`. */
  static lineIntersectsOBB(l: ReadonlyLine2D, obb: ReadonlyOBB2D): boolean {
    return Collision2D.lineIntersectOBB(l, obb, discardVec2) !== null;
  }

  /**
   * Computes the closest intersection point of `ray` against `obb` into `out`,
   * or `null` if disjoint.
   */
  static rayIntersectOBB(ray: ReadonlyRay2D, obb: ReadonlyOBB2D, out = new Vec2()): Vec2 | null {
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
    const hit = Collision2D.rayIntersectBox(localRay, obb2DLocalBox(obb), out);
    if (hit === null) {
      return null;
    }
    return OBB2D.localToWorld(obb, hit, out);
  }

  /**
   * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
   * against `obb` into `out`, or `null` if disjoint.
   */
  static lineIntersectOBB(l: ReadonlyLine2D, obb: ReadonlyOBB2D, out = new Vec2()): Vec2 | null {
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
    const hit = Collision2D.lineIntersectBox(localLine, obb2DLocalBox(obb), out);
    if (hit === null) {
      return null;
    }
    return OBB2D.localToWorld(obb, hit, out);
  }

  //////// OrientedCapsule2D containment

  /** Returns `true` if `cap` contains `p` (inclusive of boundary, `false` if empty). */
  static orientedCapsuleContainsPoint(cap: ReadonlyOrientedCapsule2D, p: ReadonlyVec2): boolean {
    return OrientedCapsule2D.containsPoint(cap, p);
  }

  /** Returns `true` if `cap` fully contains circle `c`. */
  static orientedCapsuleContainsCircle(cap: ReadonlyOrientedCapsule2D, c: ReadonlyCircle): boolean {
    if (OrientedCapsule2D.isEmpty(cap) || c.radius < 0) {
      return false;
    }
    return Collision2D.capsuleContainsCircle(orientedCapsule2DToCapsule(cap), c);
  }

  /** Returns `true` if `cap` fully contains `Box2D` `r`. */
  static orientedCapsuleContainsBox(cap: ReadonlyOrientedCapsule2D, r: ReadonlyBox2D): boolean {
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
  static orientedCapsuleContainsOBB(cap: ReadonlyOrientedCapsule2D, obb: ReadonlyOBB2D): boolean {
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
  static orientedCapsuleContainsSegment(
    cap: ReadonlyOrientedCapsule2D,
    s: ReadonlySegment2D,
  ): boolean {
    return (
      OrientedCapsule2D.containsPoint(cap, s.start) && OrientedCapsule2D.containsPoint(cap, s.end)
    );
  }

  /** Returns `true` if `cap` fully contains triangle `t`. */
  static orientedCapsuleContainsTriangle(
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
  static orientedCapsuleContainsCapsule(
    a: ReadonlyOrientedCapsule2D,
    b: ReadonlyCapsule2D,
  ): boolean {
    if (OrientedCapsule2D.isEmpty(a) || b.radius < 0) {
      return false;
    }
    const capA = orientedCapsule2DToCapsule(a);
    return (
      Collision2D.capsuleContainsCircle(capA, { center: b.start, radius: b.radius }) &&
      Collision2D.capsuleContainsCircle(capA, { center: b.end, radius: b.radius })
    );
  }

  /** Returns `true` if `a` fully contains oriented capsule `b`. */
  static orientedCapsuleContainsOrientedCapsule(
    a: ReadonlyOrientedCapsule2D,
    b: ReadonlyOrientedCapsule2D,
  ): boolean {
    if (OrientedCapsule2D.isEmpty(a) || OrientedCapsule2D.isEmpty(b)) {
      return false;
    }
    return Collision2D.orientedCapsuleContainsCapsule(a, orientedCapsule2DToCapsule(b));
  }

  /** Returns `true` if `cap` fully contains polygon `poly`. */
  static orientedCapsuleContainsPolygon(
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
  static orientedCapsuleContainsBezier(
    cap: ReadonlyOrientedCapsule2D,
    b: ReadonlyBezier2D,
  ): boolean {
    if (OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    return convexContainsBezier2D(b, (p) => OrientedCapsule2D.containsPoint(cap, p));
  }

  /** Returns `true` if circle `c` fully contains oriented capsule `cap`. */
  static circleContainsOrientedCapsule(c: ReadonlyCircle, cap: ReadonlyOrientedCapsule2D): boolean {
    if (c.radius < 0 || OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    return Collision2D.circleContainsCapsule(c, orientedCapsule2DToCapsule(cap));
  }

  /** Returns `true` if `Box2D` `r` fully contains oriented capsule `cap`. */
  static boxContainsOrientedCapsule(r: ReadonlyBox2D, cap: ReadonlyOrientedCapsule2D): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y || OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    return Collision2D.boxContainsCapsule(r, orientedCapsule2DToCapsule(cap));
  }

  /** Returns `true` if capsule `a` fully contains oriented capsule `b`. */
  static capsuleContainsOrientedCapsule(
    a: ReadonlyCapsule2D,
    b: ReadonlyOrientedCapsule2D,
  ): boolean {
    if (a.radius < 0 || OrientedCapsule2D.isEmpty(b)) {
      return false;
    }
    const capB = orientedCapsule2DToCapsule(b);
    return (
      Collision2D.capsuleContainsCircle(a, { center: capB.start, radius: capB.radius }) &&
      Collision2D.capsuleContainsCircle(a, { center: capB.end, radius: capB.radius })
    );
  }

  //////// OrientedCapsule2D intersections

  /** Returns `true` if `a` and `b` intersect. */
  static orientedCapsuleIntersectsOrientedCapsule(
    a: ReadonlyOrientedCapsule2D,
    b: ReadonlyOrientedCapsule2D,
  ): boolean {
    return OrientedCapsule2D.intersects(a, b);
  }

  /** Returns `true` if `oc` intersects capsule `cap`. */
  static orientedCapsuleIntersectsCapsule(
    oc: ReadonlyOrientedCapsule2D,
    cap: ReadonlyCapsule2D,
  ): boolean {
    if (OrientedCapsule2D.isEmpty(oc) || cap.radius < 0) {
      return false;
    }
    return Collision2D.capsuleIntersectsCapsule(orientedCapsule2DToCapsule(oc), cap);
  }

  /** Returns `true` if `cap` intersects circle `c`. */
  static orientedCapsuleIntersectsCircle(
    cap: ReadonlyOrientedCapsule2D,
    c: ReadonlyCircle,
  ): boolean {
    if (OrientedCapsule2D.isEmpty(cap) || c.radius < 0) {
      return false;
    }
    return Collision2D.capsuleIntersectsCircle(orientedCapsule2DToCapsule(cap), c);
  }

  /** Returns `true` if `cap` intersects line segment `s`. */
  static orientedCapsuleIntersectsSegment(
    cap: ReadonlyOrientedCapsule2D,
    s: ReadonlySegment2D,
  ): boolean {
    if (OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    return Collision2D.capsuleIntersectsSegment(orientedCapsule2DToCapsule(cap), s);
  }

  /** Returns `true` if `cap` intersects `Box2D` `r`. */
  static orientedCapsuleIntersectsBox(cap: ReadonlyOrientedCapsule2D, r: ReadonlyBox2D): boolean {
    if (OrientedCapsule2D.isEmpty(cap) || r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    return Collision2D.capsuleIntersectsBox(orientedCapsule2DToCapsule(cap), r);
  }

  /** Returns `true` if `cap` intersects triangle `t`. */
  static orientedCapsuleIntersectsTriangle(
    cap: ReadonlyOrientedCapsule2D,
    t: ReadonlyTriangle2D,
  ): boolean {
    if (OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    const c = orientedCapsule2DToCapsule(cap);
    if (Collision2D.segmentIntersectsTriangle({ start: c.start, end: c.end }, t)) {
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
  static orientedCapsuleIntersectsPolygon(
    cap: ReadonlyOrientedCapsule2D,
    poly: ReadonlyPolygon,
  ): boolean {
    const verts = poly.vertices;
    const n = verts.length;
    if (OrientedCapsule2D.isEmpty(cap) || n === 0) {
      return false;
    }
    const c = orientedCapsule2DToCapsule(cap);
    if (Collision2D.polygonIntersectsSegment(poly, { start: c.start, end: c.end })) {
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
  static orientedCapsuleIntersectsBezier(
    cap: ReadonlyOrientedCapsule2D,
    b: ReadonlyBezier2D,
  ): boolean {
    if (OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    return Collision2D.bezierIntersectsCapsule(b, orientedCapsule2DToCapsule(cap));
  }

  /** Returns `true` if `ray` intersects oriented capsule `cap`. */
  static rayIntersectsOrientedCapsule(ray: ReadonlyRay2D, cap: ReadonlyOrientedCapsule2D): boolean {
    if (OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    return Collision2D.rayIntersectsCapsule(ray, orientedCapsule2DToCapsule(cap));
  }

  /** Returns `true` if infinite line `l` intersects oriented capsule `cap`. */
  static lineIntersectsOrientedCapsule(l: ReadonlyLine2D, cap: ReadonlyOrientedCapsule2D): boolean {
    if (OrientedCapsule2D.isEmpty(cap)) {
      return false;
    }
    return Collision2D.lineIntersectsCapsule(l, orientedCapsule2DToCapsule(cap));
  }

  /**
   * Computes the closest intersection point of `ray` against oriented capsule `cap` into `out`,
   * or `null` if disjoint.
   */
  static rayIntersectOrientedCapsule(
    ray: ReadonlyRay2D,
    cap: ReadonlyOrientedCapsule2D,
    out = new Vec2(),
  ): Vec2 | null {
    if (OrientedCapsule2D.isEmpty(cap)) {
      return null;
    }
    return Collision2D.rayIntersectCapsule(ray, orientedCapsule2DToCapsule(cap), out);
  }

  /**
   * Computes the first intersection point along `l.direction` (minimum parameter `t`) of infinite line `l`
   * against oriented capsule `cap` into `out`, or `null` if disjoint.
   */
  static lineIntersectOrientedCapsule(
    l: ReadonlyLine2D,
    cap: ReadonlyOrientedCapsule2D,
    out = new Vec2(),
  ): Vec2 | null {
    if (OrientedCapsule2D.isEmpty(cap)) {
      return null;
    }
    return Collision2D.lineIntersectCapsule(l, orientedCapsule2DToCapsule(cap), out);
  }

  //////// Bezier2D containment

  /** Returns `true` if `p` lies on Bézier curve `b` within `epsilon`. */
  static bezierContainsPoint(
    b: ReadonlyBezier2D,
    p: ReadonlyVec2,
    epsilon = Bezier2D.EPSILON,
  ): boolean {
    if (epsilon < 0) {
      return false;
    }
    return Bezier2D.distanceToPointSq(b, p) <= epsilon * epsilon;
  }

  /** Returns `true` if `Box2D` `r` fully contains Bézier curve `b`. */
  static boxContainsBezier(r: ReadonlyBox2D, b: ReadonlyBezier2D): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    const bounds = Bezier2D.getBounds(b);
    return Collision2D.boxContainsBox(r, bounds);
  }

  /** Returns `true` if circle `c` fully contains Bézier curve `b`. */
  static circleContainsBezier(c: ReadonlyCircle, b: ReadonlyBezier2D): boolean {
    if (c.radius < 0) {
      return false;
    }
    return convexContainsBezier2D(b, (p) => Collision2D.circleContainsPoint(c, p));
  }

  /** Returns `true` if triangle `t` fully contains Bézier curve `b`. */
  static triangleContainsBezier(t: ReadonlyTriangle2D, b: ReadonlyBezier2D): boolean {
    return convexContainsBezier2D(b, (p) => Collision2D.triangleContainsPoint(t, p));
  }

  /** Returns `true` if capsule `cap` fully contains Bézier curve `b`. */
  static capsuleContainsBezier(cap: ReadonlyCapsule2D, b: ReadonlyBezier2D): boolean {
    if (cap.radius < 0) {
      return false;
    }
    return convexContainsBezier2D(b, (p) => Collision2D.capsuleContainsPoint(cap, p));
  }

  /** Returns `true` if ellipse `e` fully contains Bézier curve `b`. */
  static ellipseContainsBezier(e: ReadonlyEllipse, b: ReadonlyBezier2D): boolean {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return false;
    }
    return convexContainsBezier2D(b, (p) => Collision2D.ellipseContainsPoint(e, p));
  }

  /** Returns `true` if polygon `poly` fully contains Bézier curve `b` (supports concave polygons). */
  static polygonContainsBezier(poly: ReadonlyPolygon, b: ReadonlyBezier2D): boolean {
    const verts = poly.vertices;
    const n = verts.length;
    if (n < 3) {
      return false;
    }
    if (
      !Collision2D.polygonContainsPoint(poly, b.p0) ||
      !Collision2D.polygonContainsPoint(poly, b.p3)
    ) {
      return false;
    }
    // Sample midpoint as well to catch curves whose endpoints lie on boundary and arc outward
    if (!Collision2D.polygonContainsPoint(poly, Bezier2D.at(b, 0.5))) {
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
            !Collision2D.polygonContainsPoint(poly, Bezier2D.at(b, tPrev, tmp)) ||
            !Collision2D.polygonContainsPoint(poly, Bezier2D.at(b, tNext, tmp))
          ) {
            return false;
          }
        }
      }
    }
    return true;
  }

  //////// Bezier2D intersections

  /** Returns `true` if Bézier curves `a` and `b` intersect. */
  static bezierIntersectsBezier(a: ReadonlyBezier2D, b: ReadonlyBezier2D): boolean {
    return bezierIntersectsBezier2DRec(a, b, 0);
  }

  /** Returns `true` if Bézier curve `b` intersects line segment `s`. */
  static bezierIntersectsSegment(b: ReadonlyBezier2D, s: ReadonlySegment2D): boolean {
    return Collision2D.segmentIntersectBezier(s, b, discardVec2) !== null;
  }

  /** Returns `true` if Bézier curve `b` intersects circle `c`. */
  static bezierIntersectsCircle(b: ReadonlyBezier2D, c: ReadonlyCircle): boolean {
    if (c.radius < 0) {
      return false;
    }
    return bezierIntersectsCircle2DRec(b, c, 0);
  }

  /** Returns `true` if Bézier curve `b` intersects `Box2D` `r`. */
  static bezierIntersectsBox(b: ReadonlyBezier2D, r: ReadonlyBox2D): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    const bounds = Bezier2D.getBounds(b);
    if (!Collision2D.boxIntersectsBox(bounds, r)) {
      return false;
    }
    if (Collision2D.boxContainsPoint(r, b.p0) || Collision2D.boxContainsPoint(r, b.p3)) {
      return true;
    }
    const bl = r.min;
    const br = { x: r.max.x, y: r.min.y };
    const tr = r.max;
    const tl = { x: r.min.x, y: r.max.y };
    return (
      Collision2D.bezierIntersectsSegment(b, { start: bl, end: br }) ||
      Collision2D.bezierIntersectsSegment(b, { start: br, end: tr }) ||
      Collision2D.bezierIntersectsSegment(b, { start: tr, end: tl }) ||
      Collision2D.bezierIntersectsSegment(b, { start: tl, end: bl })
    );
  }

  /** Returns `true` if Bézier curve `b` intersects triangle `t`. */
  static bezierIntersectsTriangle(b: ReadonlyBezier2D, t: ReadonlyTriangle2D): boolean {
    if (Collision2D.triangleContainsPoint(t, b.p0) || Collision2D.triangleContainsPoint(t, b.p3)) {
      return true;
    }
    return (
      Collision2D.bezierIntersectsSegment(b, { start: t.a, end: t.b }) ||
      Collision2D.bezierIntersectsSegment(b, { start: t.b, end: t.c }) ||
      Collision2D.bezierIntersectsSegment(b, { start: t.c, end: t.a })
    );
  }

  /** Returns `true` if Bézier curve `b` intersects capsule `cap`. */
  static bezierIntersectsCapsule(b: ReadonlyBezier2D, cap: ReadonlyCapsule2D): boolean {
    if (cap.radius < 0) {
      return false;
    }
    return bezierIntersectsCapsule2DRec(b, cap, 0);
  }

  /** Returns `true` if Bézier curve `b` intersects ellipse `e`. */
  static bezierIntersectsEllipse(b: ReadonlyBezier2D, e: ReadonlyEllipse): boolean {
    if (e.radiusX < 0 || e.radiusY < 0) {
      return false;
    }
    if (e.radiusX === 0 && e.radiusY === 0) {
      return Collision2D.bezierContainsPoint(b, e.center);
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
      return Collision2D.bezierIntersectsSegment(b, seg);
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
    return Collision2D.bezierIntersectsCircle(unitBezier, { center: { x: 0, y: 0 }, radius: 1 });
  }

  /** Returns `true` if Bézier curve `b` intersects polygon `poly`. */
  static bezierIntersectsPolygon(b: ReadonlyBezier2D, poly: ReadonlyPolygon): boolean {
    const verts = poly.vertices;
    const n = verts.length;
    if (n === 0) {
      return false;
    }
    if (n === 1) {
      return Collision2D.bezierContainsPoint(b, verts[0]);
    }
    if (
      n >= 3 &&
      (Collision2D.polygonContainsPoint(poly, b.p0) || Collision2D.polygonContainsPoint(poly, b.p3))
    ) {
      return true;
    }
    const edgeCount = n === 2 ? 1 : n;
    for (let i = 0; i < edgeCount; i++) {
      if (Collision2D.bezierIntersectsSegment(b, { start: verts[i], end: verts[(i + 1) % n] })) {
        return true;
      }
    }
    return false;
  }

  /** Returns `true` if `ray` intersects Bézier curve `b`. */
  static rayIntersectsBezier(ray: ReadonlyRay2D, b: ReadonlyBezier2D): boolean {
    return Collision2D.rayIntersectBezier(ray, b, discardVec2) !== null;
  }

  /** Returns `true` if infinite line `l` intersects Bézier curve `b`. */
  static lineIntersectsBezier(l: ReadonlyLine2D, b: ReadonlyBezier2D): boolean {
    return Collision2D.lineIntersectBezier(l, b, discardVec2) !== null;
  }

  /**
   * Computes the closest intersection point along segment `s` against Bézier curve `b` into `out`,
   * or `null` if disjoint.
   */
  static segmentIntersectBezier(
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
  static rayIntersectBezier(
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
  static lineIntersectBezier(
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
}
