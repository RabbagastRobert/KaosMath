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
import { Bezier2D } from "../../curves/Bezier2D.js";
import { Ellipse } from "../../geometry/2d/Ellipse.js";
import { OrientedCapsule2D } from "../../geometry/2d/OrientedCapsule2D.js";
import { Vec2 } from "../../linear/Vec2.js";
import { EPSILON, orientedCapsule2DToCapsule } from "./_helpers.js";
import { rayIntersectBezier } from "./bezier.js";
import { obbContainsPoint } from "./obb.js";
import { aabbContainsPoint, circleContainsPoint, triangleContainsPoint } from "./primitives.js";
import {
  capsuleContainsPoint,
  ellipseContainsPoint,
  polygonContainsPoint,
  rayIntersectCapsule,
  rayIntersectEllipse,
} from "./shapes.js";

/** Read-only view of a 2D raycast / segmentcast hit result. */
export interface ReadonlyRayHit2D {
  readonly t: number;
  readonly point: ReadonlyVec2;
  readonly normal: ReadonlyVec2;
  readonly frontFace: boolean;
  readonly edgeIndex: number;
}

/**
 * Reusable zero-allocation hit result struct for 2D `raycast*` and `segmentcast*` queries.
 *
 * - `t`: ray parameter (`ray.origin + ray.direction * t`) or normalized segment parameter (`[0, 1]`).
 * - `point`: world-space hit point.
 * - `normal`: unit surface normal oriented to oppose the incoming ray (`dot(dir, normal) <= 0`).
 *   For inside-solid `t = 0` hits, `normal = -normalize(dir)` (or `(0, 0)` if degenerate).
 * - `frontFace`: `true` for front/outside hits, `false` for backfaces or inside-solid `t = 0` hits.
 * - `edgeIndex`: hit edge index for `Triangle2D` / `Polygon`, `-1` otherwise.
 */
export class RayHit2D implements ReadonlyRayHit2D {
  t = 0;
  readonly point = new Vec2();
  readonly normal = new Vec2();
  frontFace = true;
  edgeIndex = -1;

  /** Resets all fields to default values. */
  reset(): this {
    this.t = 0;
    this.point.set(0, 0);
    this.normal.set(0, 0);
    this.frontFace = true;
    this.edgeIndex = -1;
    return this;
  }

  /** Copies all fields from `other`. */
  copy(other: ReadonlyRayHit2D): this {
    this.t = other.t;
    this.point.copy(other.point);
    this.normal.copy(other.normal);
    this.frontFace = other.frontFace;
    this.edgeIndex = other.edgeIndex;
    return this;
  }

  /** Returns a new `RayHit2D` with identical values. */
  clone(): RayHit2D {
    return new RayHit2D().copy(this);
  }
}

const scratchRay2D = {
  origin: /* @__PURE__ */ new Vec2(),
  direction: /* @__PURE__ */ new Vec2(),
};
const scratchVec2 = /* @__PURE__ */ new Vec2();
const scratchTan2 = /* @__PURE__ */ new Vec2();

function setInsideHit2D(ox: number, oy: number, dx: number, dy: number, out: RayHit2D): RayHit2D {
  out.t = 0;
  out.point.set(ox, oy);
  out.frontFace = false;
  out.edgeIndex = -1;
  const len = Math.hypot(dx, dy);
  if (len > EPSILON) {
    out.normal.set(-dx / len, -dy / len);
  } else {
    out.normal.set(0, 0);
  }
  return out;
}

function setOrientedNormal2D(nx: number, ny: number, dx: number, dy: number, out: RayHit2D): void {
  const len = Math.hypot(nx, ny);
  if (len <= EPSILON) {
    const dLen = Math.hypot(dx, dy);
    out.normal.set(dLen > EPSILON ? -dx / dLen : 0, dLen > EPSILON ? -dy / dLen : 0);
    out.frontFace = true;
    return;
  }
  const ux = nx / len;
  const uy = ny / len;
  if (dx * ux + dy * uy <= 0) {
    out.normal.set(ux, uy);
    out.frontFace = true;
  } else {
    out.normal.set(-ux, -uy);
    out.frontFace = false;
  }
}

function linearCastCircle2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  c: ReadonlyCircle,
  out: RayHit2D,
): RayHit2D | null {
  if (c.radius < 0) return null;
  if (circleContainsPoint(c, scratchVec2.set(ox, oy))) {
    return setInsideHit2D(ox, oy, dx, dy, out);
  }
  const a = dx * dx + dy * dy;
  if (a <= EPSILON * EPSILON) return null;
  const ocx = ox - c.center.x;
  const ocy = oy - c.center.y;
  const b = ocx * dx + ocy * dy;
  const k = ocx * ocx + ocy * ocy - c.radius * c.radius;
  const disc = b * b - a * k;
  if (disc < 0) return null;
  const t = (-b - Math.sqrt(disc)) / a;
  if (t < 0 || t > maxT) return null;
  const hx = ox + dx * t;
  const hy = oy + dy * t;
  out.t = t;
  out.point.set(hx, hy);
  out.edgeIndex = -1;
  setOrientedNormal2D(hx - c.center.x, hy - c.center.y, dx, dy, out);
  return out;
}

function linearCastAABB2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  r: ReadonlyAABB2D,
  out: RayHit2D,
): RayHit2D | null {
  if (r.max.x < r.min.x || r.max.y < r.min.y) return null;
  if (aabbContainsPoint(r, scratchVec2.set(ox, oy))) {
    return setInsideHit2D(ox, oy, dx, dy, out);
  }
  let tMin = 0;
  let tMax = maxT;
  let nx = 0;
  let ny = 0;

  if (Math.abs(dx) <= EPSILON) {
    if (ox < r.min.x || ox > r.max.x) return null;
  } else {
    const inv = 1 / dx;
    let t1 = (r.min.x - ox) * inv;
    let t2 = (r.max.x - ox) * inv;
    let s = -1;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
      s = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      nx = s;
      ny = 0;
    }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (Math.abs(dy) <= EPSILON) {
    if (oy < r.min.y || oy > r.max.y) return null;
  } else {
    const inv = 1 / dy;
    let t1 = (r.min.y - oy) * inv;
    let t2 = (r.max.y - oy) * inv;
    let s = -1;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
      s = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      nx = 0;
      ny = s;
    }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  out.t = tMin;
  out.point.set(ox + dx * tMin, oy + dy * tMin);
  out.normal.set(nx, ny);
  out.frontFace = true;
  out.edgeIndex = -1;
  return out;
}

function linearCastOBB2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  obb: ReadonlyOBB2D,
  out: RayHit2D,
): RayHit2D | null {
  if (obb.halfExtents.x < 0 || obb.halfExtents.y < 0) return null;
  if (obbContainsPoint(obb, scratchVec2.set(ox, oy))) {
    return setInsideHit2D(ox, oy, dx, dy, out);
  }
  const cos = Math.cos(obb.rotation);
  const sin = Math.sin(obb.rotation);
  const rx = ox - obb.center.x;
  const ry = oy - obb.center.y;
  const lox = rx * cos + ry * sin;
  const loy = -rx * sin + ry * cos;
  const ldx = dx * cos + dy * sin;
  const ldy = -dx * sin + dy * cos;

  const localBox = {
    min: { x: -obb.halfExtents.x, y: -obb.halfExtents.y },
    max: { x: obb.halfExtents.x, y: obb.halfExtents.y },
  };
  const hit = linearCastAABB2D(lox, loy, ldx, ldy, maxT, localBox, out);
  if (!hit) return null;
  const lnx = out.normal.x;
  const lny = out.normal.y;
  out.point.set(ox + dx * out.t, oy + dy * out.t);
  out.normal.set(lnx * cos - lny * sin, lnx * sin + lny * cos);
  return out;
}

function linearCastCapsule2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  cap: ReadonlyCapsule2D,
  out: RayHit2D,
): RayHit2D | null {
  if (cap.radius < 0) return null;
  if (capsuleContainsPoint(cap, scratchVec2.set(ox, oy))) {
    return setInsideHit2D(ox, oy, dx, dy, out);
  }
  const dLenSq = dx * dx + dy * dy;
  if (dLenSq <= EPSILON * EPSILON) return null;
  const dLen = Math.sqrt(dLenSq);
  scratchRay2D.origin.set(ox, oy);
  scratchRay2D.direction.set(dx / dLen, dy / dLen);
  const hitPt = rayIntersectCapsule(scratchRay2D, cap, scratchVec2);
  if (!hitPt) return null;
  const t = ((hitPt.x - ox) * dx + (hitPt.y - oy) * dy) / dLenSq;
  if (t < -EPSILON || t > maxT + EPSILON) return null;
  const clampedT = Math.max(0, Math.min(maxT, t));

  // Closest point on capsule segment to hit point gives exact outward normal
  const sx = cap.end.x - cap.start.x;
  const sy = cap.end.y - cap.start.y;
  const sLenSq = sx * sx + sy * sy;
  let u = 0;
  if (sLenSq > EPSILON * EPSILON) {
    u = ((hitPt.x - cap.start.x) * sx + (hitPt.y - cap.start.y) * sy) / sLenSq;
    if (u < 0) u = 0;
    else if (u > 1) u = 1;
  }
  const cx = cap.start.x + sx * u;
  const cy = cap.start.y + sy * u;

  out.t = clampedT;
  out.point.set(hitPt.x, hitPt.y);
  out.edgeIndex = -1;
  setOrientedNormal2D(hitPt.x - cx, hitPt.y - cy, dx, dy, out);
  return out;
}

function linearCastEllipse2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  e: ReadonlyEllipse,
  out: RayHit2D,
): RayHit2D | null {
  if (Ellipse.isEmpty(e)) return null;
  if (ellipseContainsPoint(e, scratchVec2.set(ox, oy))) {
    return setInsideHit2D(ox, oy, dx, dy, out);
  }
  const dLenSq = dx * dx + dy * dy;
  if (dLenSq <= EPSILON * EPSILON) return null;
  const dLen = Math.sqrt(dLenSq);
  scratchRay2D.origin.set(ox, oy);
  scratchRay2D.direction.set(dx / dLen, dy / dLen);
  const hitPt = rayIntersectEllipse(scratchRay2D, e, scratchVec2);
  if (!hitPt) return null;
  const t = ((hitPt.x - ox) * dx + (hitPt.y - oy) * dy) / dLenSq;
  if (t < -EPSILON || t > maxT + EPSILON) return null;
  const clampedT = Math.max(0, Math.min(maxT, t));

  // Analytical gradient of (lx/rx)^2 + (ly/ry)^2 = 1 in ellipse local space
  const cos = Math.cos(e.rotation);
  const sin = Math.sin(e.rotation);
  const rx = hitPt.x - e.center.x;
  const ry = hitPt.y - e.center.y;
  const lx = rx * cos + ry * sin;
  const ly = -rx * sin + ry * cos;
  const lnx = e.radiusX > EPSILON ? lx / (e.radiusX * e.radiusX) : 0;
  const lny = e.radiusY > EPSILON ? ly / (e.radiusY * e.radiusY) : 0;
  const wnx = lnx * cos - lny * sin;
  const wny = lnx * sin + lny * cos;

  out.t = clampedT;
  out.point.set(hitPt.x, hitPt.y);
  out.edgeIndex = -1;
  setOrientedNormal2D(wnx, wny, dx, dy, out);
  return out;
}

function raySegmentParam2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
  maxT: number,
): number {
  const ex = bx - ax;
  const ey = by - ay;
  const denom = dx * ey - dy * ex;
  if (Math.abs(denom) <= EPSILON) {
    return -1;
  }
  const qpx = ax - ox;
  const qpy = ay - oy;
  const t = (qpx * ey - qpy * ex) / denom;
  const u = (qpx * dy - qpy * dx) / denom;
  if (t >= -EPSILON && t <= maxT + EPSILON && u >= -EPSILON && u <= 1 + EPSILON) {
    return t < 0 ? 0 : t > maxT ? maxT : t;
  }
  return -1;
}

function linearCastTriangle2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  tri: ReadonlyTriangle2D,
  out: RayHit2D,
): RayHit2D | null {
  if (triangleContainsPoint(tri, scratchVec2.set(ox, oy))) {
    return setInsideHit2D(ox, oy, dx, dy, out);
  }
  const verts = [tri.a, tri.b, tri.c];
  let bestT = Infinity;
  let bestEdge = -1;
  let bestNx = 0;
  let bestNy = 0;

  for (let i = 0; i < 3; i++) {
    const a = verts[i];
    const b = verts[(i + 1) % 3];
    const t = raySegmentParam2D(ox, oy, dx, dy, a.x, a.y, b.x, b.y, maxT);
    if (t >= 0 && t < bestT) {
      bestT = t;
      bestEdge = i;
      const ex = b.x - a.x;
      const ey = b.y - a.y;
      bestNx = -ey;
      bestNy = ex;
    }
  }
  if (bestEdge < 0) return null;

  out.t = bestT;
  out.point.set(ox + dx * bestT, oy + dy * bestT);
  out.edgeIndex = bestEdge;
  setOrientedNormal2D(bestNx, bestNy, dx, dy, out);
  out.frontFace = true;
  return out;
}

function linearCastPolygon2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  poly: ReadonlyPolygon,
  out: RayHit2D,
): RayHit2D | null {
  const verts = poly.vertices;
  const n = verts.length;
  if (n === 0) return null;
  if (polygonContainsPoint(poly, scratchVec2.set(ox, oy))) {
    return setInsideHit2D(ox, oy, dx, dy, out);
  }
  let bestT = Infinity;
  let bestEdge = -1;
  let bestNx = 0;
  let bestNy = 0;

  for (let i = 0; i < n; i++) {
    const a = verts[i];
    const b = verts[(i + 1) % n];
    const t = raySegmentParam2D(ox, oy, dx, dy, a.x, a.y, b.x, b.y, maxT);
    if (t >= 0 && t < bestT) {
      bestT = t;
      bestEdge = i;
      const ex = b.x - a.x;
      const ey = b.y - a.y;
      bestNx = -ey;
      bestNy = ex;
    }
  }
  if (bestEdge < 0) return null;

  out.t = bestT;
  out.point.set(ox + dx * bestT, oy + dy * bestT);
  out.edgeIndex = bestEdge;
  setOrientedNormal2D(bestNx, bestNy, dx, dy, out);
  out.frontFace = true;
  return out;
}

function linearCastSegment2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  seg: ReadonlySegment2D,
  out: RayHit2D,
): RayHit2D | null {
  const t = raySegmentParam2D(ox, oy, dx, dy, seg.start.x, seg.start.y, seg.end.x, seg.end.y, maxT);
  if (t < 0) return null;
  const ex = seg.end.x - seg.start.x;
  const ey = seg.end.y - seg.start.y;
  out.t = t;
  out.point.set(ox + dx * t, oy + dy * t);
  out.edgeIndex = -1;
  setOrientedNormal2D(-ey, ex, dx, dy, out);
  return out;
}

function linearCastLine2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  line: ReadonlyLine2D,
  out: RayHit2D,
): RayHit2D | null {
  const lx = line.direction.x;
  const ly = line.direction.y;
  const denom = dx * ly - dy * lx;
  if (Math.abs(denom) <= EPSILON) {
    return null;
  }
  const qpx = line.origin.x - ox;
  const qpy = line.origin.y - oy;
  const t = (qpx * ly - qpy * lx) / denom;
  if (t < 0 || t > maxT) return null;
  out.t = t;
  out.point.set(ox + dx * t, oy + dy * t);
  out.edgeIndex = -1;
  setOrientedNormal2D(-ly, lx, dx, dy, out);
  return out;
}

function linearCastBezier2D(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  maxT: number,
  b: ReadonlyBezier2D,
  out: RayHit2D,
): RayHit2D | null {
  const dLenSq = dx * dx + dy * dy;
  if (dLenSq <= EPSILON * EPSILON) return null;
  const dLen = Math.sqrt(dLenSq);
  scratchRay2D.origin.set(ox, oy);
  scratchRay2D.direction.set(dx / dLen, dy / dLen);
  const hitPt = rayIntersectBezier(scratchRay2D, b, scratchVec2);
  if (!hitPt) return null;
  const t = ((hitPt.x - ox) * dx + (hitPt.y - oy) * dy) / dLenSq;
  if (t < -EPSILON || t > maxT + EPSILON) return null;
  const clampedT = Math.max(0, Math.min(maxT, t));
  const u = Bezier2D.closestPointToPointParameter(b, hitPt);
  Bezier2D.getTangent(b, u, scratchTan2);
  out.t = clampedT;
  out.point.set(hitPt.x, hitPt.y);
  out.edgeIndex = -1;
  setOrientedNormal2D(-scratchTan2.y, scratchTan2.x, dx, dy, out);
  return out;
}

//////// Public 2D raycast* APIs

/** Raycasts `ray` against `Circle` `c`, writing hit info into `out` or returning `null`. */
export function raycastCircle(
  ray: ReadonlyRay2D,
  c: ReadonlyCircle,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastCircle2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    c,
    out,
  );
}

/** Raycasts `ray` against `AABB2D` `r`, writing hit info into `out` or returning `null`. */
export function raycastAABB(
  ray: ReadonlyRay2D,
  r: ReadonlyAABB2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastAABB2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    r,
    out,
  );
}

/** Raycasts `ray` against `OBB2D` `obb`, writing hit info into `out` or returning `null`. */
export function raycastOBB(
  ray: ReadonlyRay2D,
  obb: ReadonlyOBB2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastOBB2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    obb,
    out,
  );
}

/** Raycasts `ray` against `Capsule2D` `cap`, writing hit info into `out` or returning `null`. */
export function raycastCapsule(
  ray: ReadonlyRay2D,
  cap: ReadonlyCapsule2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastCapsule2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    cap,
    out,
  );
}

/** Raycasts `ray` against `OrientedCapsule2D` `cap`, writing hit info into `out` or returning `null`. */
export function raycastOrientedCapsule(
  ray: ReadonlyRay2D,
  cap: ReadonlyOrientedCapsule2D,
  out = new RayHit2D(),
): RayHit2D | null {
  if (OrientedCapsule2D.isEmpty(cap)) return null;
  return linearCastCapsule2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    orientedCapsule2DToCapsule(cap),
    out,
  );
}

/** Raycasts `ray` against `Ellipse` `e`, writing hit info into `out` or returning `null`. */
export function raycastEllipse(
  ray: ReadonlyRay2D,
  e: ReadonlyEllipse,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastEllipse2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    e,
    out,
  );
}

/** Raycasts `ray` against `Triangle2D` `tri`, writing hit info into `out` or returning `null`. */
export function raycastTriangle(
  ray: ReadonlyRay2D,
  tri: ReadonlyTriangle2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastTriangle2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    tri,
    out,
  );
}

/** Raycasts `ray` against `Polygon` `poly`, writing hit info into `out` or returning `null`. */
export function raycastPolygon(
  ray: ReadonlyRay2D,
  poly: ReadonlyPolygon,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastPolygon2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    poly,
    out,
  );
}

/** Raycasts `ray` against `Segment2D` `seg`, writing hit info into `out` or returning `null`. */
export function raycastSegment(
  ray: ReadonlyRay2D,
  seg: ReadonlySegment2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastSegment2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    seg,
    out,
  );
}

/** Raycasts `ray` against `Line2D` `line`, writing hit info into `out` or returning `null`. */
export function raycastLine(
  ray: ReadonlyRay2D,
  line: ReadonlyLine2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastLine2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    line,
    out,
  );
}

/** Raycasts `ray` against `Bezier2D` `b`, writing hit info into `out` or returning `null`. */
export function raycastBezier(
  ray: ReadonlyRay2D,
  b: ReadonlyBezier2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastBezier2D(
    ray.origin.x,
    ray.origin.y,
    ray.direction.x,
    ray.direction.y,
    Infinity,
    b,
    out,
  );
}

//////// Public 2D segmentcast* APIs

/** Casts segment `seg` against `Circle` `c`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastCircle(
  seg: ReadonlySegment2D,
  c: ReadonlyCircle,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastCircle2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    c,
    out,
  );
}

/** Casts segment `seg` against `AABB2D` `r`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastAABB(
  seg: ReadonlySegment2D,
  r: ReadonlyAABB2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastAABB2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    r,
    out,
  );
}

/** Casts segment `seg` against `OBB2D` `obb`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastOBB(
  seg: ReadonlySegment2D,
  obb: ReadonlyOBB2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastOBB2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    obb,
    out,
  );
}

/** Casts segment `seg` against `Capsule2D` `cap`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastCapsule(
  seg: ReadonlySegment2D,
  cap: ReadonlyCapsule2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastCapsule2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    cap,
    out,
  );
}

/** Casts segment `seg` against `OrientedCapsule2D` `cap`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastOrientedCapsule(
  seg: ReadonlySegment2D,
  cap: ReadonlyOrientedCapsule2D,
  out = new RayHit2D(),
): RayHit2D | null {
  if (OrientedCapsule2D.isEmpty(cap)) return null;
  return linearCastCapsule2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    orientedCapsule2DToCapsule(cap),
    out,
  );
}

/** Casts segment `seg` against `Ellipse` `e`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastEllipse(
  seg: ReadonlySegment2D,
  e: ReadonlyEllipse,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastEllipse2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    e,
    out,
  );
}

/** Casts segment `seg` against `Triangle2D` `tri`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastTriangle(
  seg: ReadonlySegment2D,
  tri: ReadonlyTriangle2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastTriangle2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    tri,
    out,
  );
}

/** Casts segment `seg` against `Polygon` `poly`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastPolygon(
  seg: ReadonlySegment2D,
  poly: ReadonlyPolygon,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastPolygon2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    poly,
    out,
  );
}

/** Casts segment `a` against segment `b`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastSegment(
  a: ReadonlySegment2D,
  b: ReadonlySegment2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastSegment2D(
    a.start.x,
    a.start.y,
    a.end.x - a.start.x,
    a.end.y - a.start.y,
    1,
    b,
    out,
  );
}

/** Casts segment `seg` against `Line2D` `line`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastLine(
  seg: ReadonlySegment2D,
  line: ReadonlyLine2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastLine2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    line,
    out,
  );
}

/** Casts segment `seg` against `Bezier2D` `b`, writing hit info (`t` in `[0, 1]`) into `out` or returning `null`. */
export function segmentcastBezier(
  seg: ReadonlySegment2D,
  b: ReadonlyBezier2D,
  out = new RayHit2D(),
): RayHit2D | null {
  return linearCastBezier2D(
    seg.start.x,
    seg.start.y,
    seg.end.x - seg.start.x,
    seg.end.y - seg.start.y,
    1,
    b,
    out,
  );
}
