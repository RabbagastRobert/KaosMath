import type { ReadonlyBezier2D } from "../../curves/Bezier2D.js";
import type { ReadonlyAABB2D } from "../../geometry/2d/AABB2D.js";
import type { ReadonlyCapsule2D } from "../../geometry/2d/Capsule2D.js";
import type { ReadonlyCircle } from "../../geometry/2d/Circle.js";
import type { ReadonlyOBB2D } from "../../geometry/2d/OBB2D.js";
import type { ReadonlyOrientedCapsule2D } from "../../geometry/2d/OrientedCapsule2D.js";
import type { ReadonlyVec2 } from "../../linear/Vec2.js";
import { Bezier2D } from "../../curves/Bezier2D.js";
import { Vec2 } from "../../linear/Vec2.js";
import { circleContainsPoint, segmentIntersectsCircle } from "./primitives.js";
import { capsuleContainsPoint, capsuleIntersectsSegment } from "./shapes.js";

export const EPSILON = 1e-12;
export const BEZIER_FLATNESS_SQ = 1e-10;
export const BEZIER_MAX_DEPTH = 14;

/** Write-only discard sink for boolean `*Intersects*` wrappers (never read, never returned). */
export const discardVec2 = /* @__PURE__ */ new Vec2();

export function pointToSegmentDistSq2D(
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

export function orientedCapsule2DToCapsule(cap: ReadonlyOrientedCapsule2D): ReadonlyCapsule2D {
  const ux = -Math.sin(cap.rotation) * cap.halfHeight;
  const uy = Math.cos(cap.rotation) * cap.halfHeight;
  return {
    start: { x: cap.center.x - ux, y: cap.center.y - uy },
    end: { x: cap.center.x + ux, y: cap.center.y + uy },
    radius: cap.radius,
  };
}

export function obb2DCorners(obb: ReadonlyOBB2D): [Vec2, Vec2, Vec2, Vec2] {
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

export function obb2DLocalBox(obb: ReadonlyOBB2D): ReadonlyAABB2D {
  return {
    min: { x: -obb.halfExtents.x, y: -obb.halfExtents.y },
    max: { x: obb.halfExtents.x, y: obb.halfExtents.y },
  };
}

export function solveCubicInUnitInterval(a: number, b: number, c: number, d: number): number[] {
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

export function splitBezier2DHalf(b: ReadonlyBezier2D): [ReadonlyBezier2D, ReadonlyBezier2D] {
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

export function bezier2DFlatnessSq(b: ReadonlyBezier2D): number {
  const ux = 3 * b.p1.x - 2 * b.p0.x - b.p3.x;
  const uy = 3 * b.p1.y - 2 * b.p0.y - b.p3.y;
  const vx = 3 * b.p2.x - 2 * b.p3.x - b.p0.x;
  const vy = 3 * b.p2.y - 2 * b.p3.y - b.p0.y;
  const maxX = Math.max(ux * ux, vx * vx);
  const maxY = Math.max(uy * uy, vy * vy);
  return (maxX + maxY) / 16;
}

export function convexContainsBezier2D(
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

export function linearIntersectBezier2D(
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

export function bezierIntersectsBezier2DRec(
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

export function bezierIntersectsCircle2DRec(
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
  if (circleContainsPoint(c, b.p0) || circleContainsPoint(c, b.p3)) {
    return true;
  }
  if (bezier2DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return segmentIntersectsCircle({ start: b.p0, end: b.p3 }, c);
  }
  const [left, right] = splitBezier2DHalf(b);
  return (
    bezierIntersectsCircle2DRec(left, c, depth + 1) ||
    bezierIntersectsCircle2DRec(right, c, depth + 1)
  );
}

export function bezierIntersectsCapsule2DRec(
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
  if (capsuleContainsPoint(cap, b.p0) || capsuleContainsPoint(cap, b.p3)) {
    return true;
  }
  if (bezier2DFlatnessSq(b) <= BEZIER_FLATNESS_SQ || depth >= BEZIER_MAX_DEPTH) {
    return capsuleIntersectsSegment(cap, { start: b.p0, end: b.p3 });
  }
  const [left, right] = splitBezier2DHalf(b);
  return (
    bezierIntersectsCapsule2DRec(left, cap, depth + 1) ||
    bezierIntersectsCapsule2DRec(right, cap, depth + 1)
  );
}

export function segmentToSegmentDistanceSq2D(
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

export function pointOnSegment2D(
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

export function segmentIntersect2D(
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

export function rayIntersectSegmentParam(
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

export function lineIntersectSegmentParam(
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
