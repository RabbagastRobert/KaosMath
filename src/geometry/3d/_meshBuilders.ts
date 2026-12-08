import type { ReadonlyVec3 } from "../../vector/Vec3.js";
import { Vec3 } from "../../vector/Vec3.js";
import type { ReadonlyBox3D } from "./Box3D.js";
import type { ReadonlyCone } from "./Cone.js";
import type { ReadonlyCylinder } from "./Cylinder.js";
import type { ReadonlyFrustum } from "./Frustum.js";
import { Frustum } from "./Frustum.js";
import type { ReadonlyOBB3D } from "./OBB3D.js";
import { OBB3D } from "./OBB3D.js";
import type { ReadonlySphere } from "./Sphere.js";

const HULL_EPS = 1e-10;
const TWO_PI = Math.PI * 2;

export interface RawIndexedMesh {
  vertices: Vec3[];
  indices: number[];
}

interface HullFace {
  a: number;
  b: number;
  c: number;
  nx: number;
  ny: number;
  nz: number;
  d: number; // plane constant: n . p = d
  alive: boolean;
  outside: number[];
}

function makeHullFace(
  pts: readonly Vec3[],
  a: number,
  b: number,
  c: number,
  interiorX: number,
  interiorY: number,
  interiorZ: number,
): HullFace | null {
  const va = pts[a];
  const vb = pts[b];
  const vc = pts[c];
  const abx = vb.x - va.x;
  const aby = vb.y - va.y;
  const abz = vb.z - va.z;
  const acx = vc.x - va.x;
  const acy = vc.y - va.y;
  const acz = vc.z - va.z;

  let nx = aby * acz - abz * acy;
  let ny = abz * acx - abx * acz;
  let nz = abx * acy - aby * acx;
  const len = Math.hypot(nx, ny, nz);
  if (len <= HULL_EPS) {
    return null;
  }
  const inv = 1 / len;
  nx *= inv;
  ny *= inv;
  nz *= inv;

  let i0 = a;
  let i1 = b;
  let i2 = c;
  // Ensure normal points away from interior point
  const side = nx * (interiorX - va.x) + ny * (interiorY - va.y) + nz * (interiorZ - va.z);
  if (side > 0) {
    nx = -nx;
    ny = -ny;
    nz = -nz;
    const tmp = i1;
    i1 = i2;
    i2 = tmp;
  }

  const d = nx * va.x + ny * va.y + nz * va.z;
  return { a: i0, b: i1, c: i2, nx, ny, nz, d, alive: true, outside: [] };
}

function faceSignedDist(f: HullFace, p: ReadonlyVec3): number {
  return f.nx * p.x + f.ny * p.y + f.nz * p.z - f.d;
}

/**
 * Computes the 3D convex hull of `points` using incremental Quickhull.
 * Returns compacted vertices and outward-facing CCW triangle indices.
 * Returns an empty mesh if points are fewer than 4 or degenerate (coplanar/collinear).
 */
export function computeConvexHull3D(points: ArrayLike<ReadonlyVec3>): RawIndexedMesh {
  const rawCount = points.length;
  if (rawCount < 4) {
    return { vertices: [], indices: [] };
  }

  // Deduplicate exact/near-identical points and compute scale-adaptive epsilon
  const pts: Vec3[] = [];
  let minX = Infinity;
  let minY = Infinity;
  let minZ = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;

  for (let i = 0; i < rawCount; i++) {
    const p = points[i];
    if (!Number.isFinite(p.x) || !Number.isFinite(p.y) || !Number.isFinite(p.z)) {
      continue;
    }
    if (p.x < minX) minX = p.x;
    if (p.y < minY) minY = p.y;
    if (p.z < minZ) minZ = p.z;
    if (p.x > maxX) maxX = p.x;
    if (p.y > maxY) maxY = p.y;
    if (p.z > maxZ) maxZ = p.z;
    pts.push(new Vec3(p.x, p.y, p.z));
  }

  const n = pts.length;
  if (n < 4) {
    return { vertices: [], indices: [] };
  }

  const scale = Math.max(maxX - minX, maxY - minY, maxZ - minZ, 1);
  const eps = scale * 1e-9;

  // Step 1: Find 6 extreme points along +/- X, Y, Z and pick the farthest pair
  const extremes = [0, 0, 0, 0, 0, 0];
  for (let i = 1; i < n; i++) {
    const p = pts[i];
    if (p.x < pts[extremes[0]].x) extremes[0] = i;
    if (p.x > pts[extremes[1]].x) extremes[1] = i;
    if (p.y < pts[extremes[2]].y) extremes[2] = i;
    if (p.y > pts[extremes[3]].y) extremes[3] = i;
    if (p.z < pts[extremes[4]].z) extremes[4] = i;
    if (p.z > pts[extremes[5]].z) extremes[5] = i;
  }

  let i0 = extremes[0];
  let i1 = extremes[1];
  let maxDistSq = -1;
  for (let a = 0; a < 6; a++) {
    for (let b = a + 1; b < 6; b++) {
      const pa = pts[extremes[a]];
      const pb = pts[extremes[b]];
      const dx = pb.x - pa.x;
      const dy = pb.y - pa.y;
      const dz = pb.z - pa.z;
      const dSq = dx * dx + dy * dy + dz * dz;
      if (dSq > maxDistSq) {
        maxDistSq = dSq;
        i0 = extremes[a];
        i1 = extremes[b];
      }
    }
  }
  if (maxDistSq <= eps * eps) {
    return { vertices: [], indices: [] };
  }

  // Step 2: Find farthest point from line (i0, i1)
  const p0 = pts[i0];
  const p1 = pts[i1];
  const ldx = p1.x - p0.x;
  const ldy = p1.y - p0.y;
  const ldz = p1.z - p0.z;
  const lineLenSq = ldx * ldx + ldy * ldy + ldz * ldz;

  let i2 = -1;
  let maxLineDistSq = eps * eps;
  for (let i = 0; i < n; i++) {
    if (i === i0 || i === i1) continue;
    const vx = pts[i].x - p0.x;
    const vy = pts[i].y - p0.y;
    const vz = pts[i].z - p0.z;
    const cx = ldy * vz - ldz * vy;
    const cy = ldz * vx - ldx * vz;
    const cz = ldx * vy - ldy * vx;
    const distSq = (cx * cx + cy * cy + cz * cz) / lineLenSq;
    if (distSq > maxLineDistSq) {
      maxLineDistSq = distSq;
      i2 = i;
    }
  }
  if (i2 < 0) {
    return { vertices: [], indices: [] };
  }

  // Step 3: Find farthest point from plane (i0, i1, i2)
  const p2 = pts[i2];
  const e1x = p1.x - p0.x;
  const e1y = p1.y - p0.y;
  const e1z = p1.z - p0.z;
  const e2x = p2.x - p0.x;
  const e2y = p2.y - p0.y;
  const e2z = p2.z - p0.z;
  let pnx = e1y * e2z - e1z * e2y;
  let pny = e1z * e2x - e1x * e2z;
  let pnz = e1x * e2y - e1y * e2x;
  const pnLen = Math.hypot(pnx, pny, pnz);
  if (pnLen <= eps) {
    return { vertices: [], indices: [] };
  }
  pnx /= pnLen;
  pny /= pnLen;
  pnz /= pnLen;

  let i3 = -1;
  let maxPlaneDist = eps;
  for (let i = 0; i < n; i++) {
    if (i === i0 || i === i1 || i === i2) continue;
    const dist = Math.abs(
      pnx * (pts[i].x - p0.x) + pny * (pts[i].y - p0.y) + pnz * (pts[i].z - p0.z),
    );
    if (dist > maxPlaneDist) {
      maxPlaneDist = dist;
      i3 = i;
    }
  }
  if (i3 < 0) {
    return { vertices: [], indices: [] };
  }

  // Step 4: Build initial tetrahedron with interior centroid
  const p3 = pts[i3];
  const cx = (p0.x + p1.x + p2.x + p3.x) * 0.25;
  const cy = (p0.y + p1.y + p2.y + p3.y) * 0.25;
  const cz = (p0.z + p1.z + p2.z + p3.z) * 0.25;

  const faces: HullFace[] = [];
  const f0 = makeHullFace(pts, i0, i1, i2, cx, cy, cz);
  const f1 = makeHullFace(pts, i0, i1, i3, cx, cy, cz);
  const f2 = makeHullFace(pts, i1, i2, i3, cx, cy, cz);
  const f3 = makeHullFace(pts, i2, i0, i3, cx, cy, cz);
  if (!f0 || !f1 || !f2 || !f3) {
    return { vertices: [], indices: [] };
  }
  faces.push(f0, f1, f2, f3);

  // Assign remaining points to the face they are farthest in front of
  for (let i = 0; i < n; i++) {
    if (i === i0 || i === i1 || i === i2 || i === i3) continue;
    let bestFace: HullFace | null = null;
    let bestDist = eps;
    for (let j = 0; j < 4; j++) {
      const dist = faceSignedDist(faces[j], pts[i]);
      if (dist > bestDist) {
        bestDist = dist;
        bestFace = faces[j];
      }
    }
    if (bestFace) {
      bestFace.outside.push(i);
    }
  }

  // Step 5: Main Quickhull expansion loop
  let activeIndex = 0;
  while (activeIndex < faces.length) {
    const face = faces[activeIndex];
    activeIndex++;
    if (!face.alive || face.outside.length === 0) {
      continue;
    }

    // Pick farthest point in front of this face
    let eye = -1;
    let maxDist = eps;
    for (let i = 0; i < face.outside.length; i++) {
      const idx = face.outside[i];
      const d = faceSignedDist(face, pts[idx]);
      if (d > maxDist) {
        maxDist = d;
        eye = idx;
      }
    }
    if (eye < 0) {
      face.outside.length = 0;
      continue;
    }

    const eyePt = pts[eye];

    // Find all alive faces visible from eyePt
    const visible: HullFace[] = [];
    for (let i = 0; i < faces.length; i++) {
      const f = faces[i];
      if (f.alive && faceSignedDist(f, eyePt) > eps) {
        f.alive = false;
        visible.push(f);
      }
    }

    // Collect horizon edges: directed edges (u -> v) of visible faces whose twin (v -> u) is NOT in visible
    const visibleEdgeSet = new Set<string>();
    for (let i = 0; i < visible.length; i++) {
      const f = visible[i];
      visibleEdgeSet.add(`${f.a},${f.b}`);
      visibleEdgeSet.add(`${f.b},${f.c}`);
      visibleEdgeSet.add(`${f.c},${f.a}`);
    }

    const horizon: [number, number][] = [];
    for (let i = 0; i < visible.length; i++) {
      const f = visible[i];
      if (!visibleEdgeSet.has(`${f.b},${f.a}`)) horizon.push([f.a, f.b]);
      if (!visibleEdgeSet.has(`${f.c},${f.b}`)) horizon.push([f.b, f.c]);
      if (!visibleEdgeSet.has(`${f.a},${f.c}`)) horizon.push([f.c, f.a]);
    }

    // Create new faces connecting horizon edges to eye
    const newFaces: HullFace[] = [];
    for (let i = 0; i < horizon.length; i++) {
      const [u, v] = horizon[i];
      const nf = makeHullFace(pts, u, v, eye, cx, cy, cz);
      if (nf) {
        faces.push(nf);
        newFaces.push(nf);
      }
    }

    // Reassign outside points of removed faces to new faces
    for (let i = 0; i < visible.length; i++) {
      const outside = visible[i].outside;
      for (let j = 0; j < outside.length; j++) {
        const ptIdx = outside[j];
        if (ptIdx === eye) continue;
        let bestFace: HullFace | null = null;
        let bestDist = eps;
        for (let k = 0; k < newFaces.length; k++) {
          const dist = faceSignedDist(newFaces[k], pts[ptIdx]);
          if (dist > bestDist) {
            bestDist = dist;
            bestFace = newFaces[k];
          }
        }
        if (bestFace) {
          bestFace.outside.push(ptIdx);
        }
      }
      outside.length = 0;
    }
  }

  // Step 6: Compact used vertices and build index list
  const remap = new Map<number, number>();
  const vertices: Vec3[] = [];
  const indices: number[] = [];

  const mapVertex = (oldIdx: number): number => {
    const existing = remap.get(oldIdx);
    if (existing !== undefined) {
      return existing;
    }
    const next = vertices.length;
    remap.set(oldIdx, next);
    const p = pts[oldIdx];
    vertices.push(new Vec3(p.x, p.y, p.z));
    return next;
  };

  for (let i = 0; i < faces.length; i++) {
    const f = faces[i];
    if (!f.alive) continue;
    indices.push(mapVertex(f.a), mapVertex(f.b), mapVertex(f.c));
  }

  return { vertices, indices };
}

/**
 * Builds an indexed outward-CCW triangle mesh for an axis-aligned `Box3D` (8 vertices, 12 triangles).
 */
export function buildBoxMesh(box: ReadonlyBox3D): RawIndexedMesh {
  const { min, max } = box;
  const vertices = [
    new Vec3(min.x, min.y, min.z), // 0: ---
    new Vec3(max.x, min.y, min.z), // 1: +--
    new Vec3(max.x, max.y, min.z), // 2: ++-
    new Vec3(min.x, max.y, min.z), // 3: -+-
    new Vec3(min.x, min.y, max.z), // 4: --+
    new Vec3(max.x, min.y, max.z), // 5: +-+
    new Vec3(max.x, max.y, max.z), // 6: +++
    new Vec3(min.x, max.y, max.z), // 7: -++
  ];
  const indices = [
    // -Z face (normal 0, 0, -1)
    0, 3, 2, 0, 2, 1,
    // +Z face (normal 0, 0, +1)
    4, 5, 6, 4, 6, 7,
    // -Y face (normal 0, -1, 0)
    0, 1, 5, 0, 5, 4,
    // +Y face (normal 0, +1, 0)
    3, 7, 6, 3, 6, 2,
    // -X face (normal -1, 0, 0)
    0, 4, 7, 0, 7, 3,
    // +X face (normal +1, 0, 0)
    1, 2, 6, 1, 6, 5,
  ];
  return { vertices, indices };
}

/**
 * Builds an indexed outward-CCW triangle mesh for an `OBB3D` (8 vertices, 12 triangles).
 */
export function buildOBBMesh(obb: ReadonlyOBB3D): RawIndexedMesh {
  const vertices = OBB3D.getCorners(obb);
  const indices = [
    // -Z
    0, 3, 2, 0, 2, 1,
    // +Z
    4, 5, 6, 4, 6, 7,
    // -Y
    0, 1, 5, 0, 5, 4,
    // +Y
    3, 7, 6, 3, 6, 2,
    // -X
    0, 4, 7, 0, 7, 3,
    // +X
    1, 2, 6, 1, 6, 5,
  ];
  return { vertices, indices };
}

/**
 * Builds an indexed outward-CCW triangle mesh for a `Frustum` (8 vertices, 12 triangles).
 */
export function buildFrustumMesh(frustum: ReadonlyFrustum): RawIndexedMesh {
  const corners = Frustum.getCorners(frustum);
  // Ensure consistent outward winding via signed volume check
  const indices = [
    // near (0, 1, 2, 3)
    0, 1, 2, 0, 2, 3,
    // far (4, 5, 6, 7)
    4, 6, 5, 4, 7, 6,
    // bottom (0, 1, 5, 4)
    0, 4, 5, 0, 5, 1,
    // top (3, 2, 6, 7)
    3, 2, 6, 3, 6, 7,
    // left (0, 3, 7, 4)
    0, 3, 7, 0, 7, 4,
    // right (1, 2, 6, 5)
    1, 5, 6, 1, 6, 2,
  ];
  // Compute signed volume to guarantee outward-facing CCW orientation regardless of handedness of frustum planes
  let vol6 = 0;
  for (let i = 0; i < indices.length; i += 3) {
    const a = corners[indices[i]];
    const b = corners[indices[i + 1]];
    const c = corners[indices[i + 2]];
    vol6 +=
      a.x * (b.y * c.z - b.z * c.y) + a.y * (b.z * c.x - b.x * c.z) + a.z * (b.x * c.y - b.y * c.x);
  }
  if (vol6 < 0) {
    for (let i = 0; i < indices.length; i += 3) {
      const tmp = indices[i + 1];
      indices[i + 1] = indices[i + 2];
      indices[i + 2] = tmp;
    }
  }
  return { vertices: corners, indices };
}

/**
 * Builds a closed, watertight UV-sphere mesh with outward-CCW winding.
 */
export function buildSphereMesh(
  sphere: ReadonlySphere,
  widthSegments = 16,
  heightSegments = 12,
): RawIndexedMesh {
  const wSeg = Math.max(3, Math.floor(widthSegments));
  const hSeg = Math.max(2, Math.floor(heightSegments));
  const { center, radius } = sphere;
  if (radius <= 0) {
    return { vertices: [], indices: [] };
  }

  const vertices: Vec3[] = [];
  const indices: number[] = [];

  // Top pole (index 0)
  vertices.push(new Vec3(center.x, center.y + radius, center.z));

  // Interior rings: y = 1 .. hSeg - 1
  for (let y = 1; y < hSeg; y++) {
    const phi = (y / hSeg) * Math.PI;
    const sinPhi = Math.sin(phi);
    const cosPhi = Math.cos(phi);
    for (let x = 0; x < wSeg; x++) {
      const theta = (x / wSeg) * TWO_PI;
      const vx = center.x + radius * sinPhi * Math.cos(theta);
      const vy = center.y + radius * cosPhi;
      const vz = center.z - radius * sinPhi * Math.sin(theta);
      vertices.push(new Vec3(vx, vy, vz));
    }
  }

  // Bottom pole
  const bottomIdx = vertices.length;
  vertices.push(new Vec3(center.x, center.y - radius, center.z));

  // Top cap
  for (let x = 0; x < wSeg; x++) {
    const next = (x + 1) % wSeg;
    indices.push(0, 1 + x, 1 + next);
  }

  // Middle quads
  for (let y = 0; y < hSeg - 2; y++) {
    const row0 = 1 + y * wSeg;
    const row1 = 1 + (y + 1) * wSeg;
    for (let x = 0; x < wSeg; x++) {
      const next = (x + 1) % wSeg;
      indices.push(row0 + x, row1 + x, row1 + next);
      indices.push(row0 + x, row1 + next, row0 + next);
    }
  }

  // Bottom cap
  const lastRow = 1 + (hSeg - 2) * wSeg;
  for (let x = 0; x < wSeg; x++) {
    const next = (x + 1) % wSeg;
    indices.push(bottomIdx, lastRow + next, lastRow + x);
  }

  return { vertices, indices };
}

/**
 * Builds a closed, watertight Y-aligned cylinder mesh with outward-CCW winding.
 */
export function buildCylinderMesh(cylinder: ReadonlyCylinder, radialSegments = 16): RawIndexedMesh {
  const segs = Math.max(3, Math.floor(radialSegments));
  const { center, radius, height } = cylinder;
  if (radius <= 0 || height <= 0) {
    return { vertices: [], indices: [] };
  }

  const halfH = height * 0.5;
  const topY = center.y + halfH;
  const botY = center.y - halfH;

  const vertices: Vec3[] = [];
  const indices: number[] = [];

  // 0: top center, 1: bottom center
  vertices.push(new Vec3(center.x, topY, center.z));
  vertices.push(new Vec3(center.x, botY, center.z));

  const topRingStart = 2;
  const botRingStart = 2 + segs;

  for (let i = 0; i < segs; i++) {
    const theta = (i / segs) * TWO_PI;
    const x = center.x + radius * Math.cos(theta);
    const z = center.z - radius * Math.sin(theta);
    vertices.push(new Vec3(x, topY, z));
  }
  for (let i = 0; i < segs; i++) {
    const theta = (i / segs) * TWO_PI;
    const x = center.x + radius * Math.cos(theta);
    const z = center.z - radius * Math.sin(theta);
    vertices.push(new Vec3(x, botY, z));
  }

  for (let i = 0; i < segs; i++) {
    const next = (i + 1) % segs;
    const t0 = topRingStart + i;
    const t1 = topRingStart + next;
    const b0 = botRingStart + i;
    const b1 = botRingStart + next;
    // Top cap (+Y normal)
    indices.push(0, t0, t1);
    // Bottom cap (-Y normal)
    indices.push(1, b1, b0);
    // Side quad (outward normal)
    indices.push(t0, b0, b1);
    indices.push(t0, b1, t1);
  }

  return { vertices, indices };
}

/**
 * Builds a closed, watertight cone mesh with outward-CCW winding.
 */
export function buildConeMesh(cone: ReadonlyCone, radialSegments = 16): RawIndexedMesh {
  const segs = Math.max(3, Math.floor(radialSegments));
  const { apex, direction, height, radius } = cone;
  if (radius <= 0 || height <= 0) {
    return { vertices: [], indices: [] };
  }

  const dLen = Math.hypot(direction.x, direction.y, direction.z);
  if (dLen <= HULL_EPS) {
    return { vertices: [], indices: [] };
  }
  const dx = direction.x / dLen;
  const dy = direction.y / dLen;
  const dz = direction.z / dLen;

  // Orthonormal basis (u, v) perpendicular to d such that u × v = d
  let ux: number;
  let uy: number;
  let uz: number;
  if (Math.abs(dy) < 0.9) {
    // cross((0, 1, 0), d) = (dz, 0, -dx)
    const inv = 1 / Math.hypot(dz, dx);
    ux = dz * inv;
    uy = 0;
    uz = -dx * inv;
  } else {
    // cross((1, 0, 0), d) = (0, -dz, dy)
    const inv = 1 / Math.hypot(dz, dy);
    ux = 0;
    uy = -dz * inv;
    uz = dy * inv;
  }
  // v = d × u
  const vx = dy * uz - dz * uy;
  const vy = dz * ux - dx * uz;
  const vz = dx * uy - dy * ux;

  const baseX = apex.x + dx * height;
  const baseY = apex.y + dy * height;
  const baseZ = apex.z + dz * height;

  const vertices: Vec3[] = [];
  const indices: number[] = [];

  // 0: apex, 1: base center
  vertices.push(new Vec3(apex.x, apex.y, apex.z));
  vertices.push(new Vec3(baseX, baseY, baseZ));

  for (let i = 0; i < segs; i++) {
    const theta = (i / segs) * TWO_PI;
    const c = Math.cos(theta) * radius;
    const s = Math.sin(theta) * radius;
    vertices.push(
      new Vec3(baseX + ux * c + vx * s, baseY + uy * c + vy * s, baseZ + uz * c + vz * s),
    );
  }

  for (let i = 0; i < segs; i++) {
    const next = (i + 1) % segs;
    const r0 = 2 + i;
    const r1 = 2 + next;
    // Side triangle: outward normal points away from axis & toward -d
    // Since u × v = d, going r1 -> r0 around d has (r0 - apex) × (r1 - apex) pointing outward?
    // Check: apex=(0,1,0), d=(0,-1,0), base=(0,0,0), u=(0,0,-1), v=(1,0,0) -> u×v=(0,-1,0)=d.
    // r0 = (0,0,-r), r1 = (r,0,0). (r1-apex)=(r,-1,0), (r0-apex)=(0,-1,-r).
    // (r1-apex)×(r0-apex) = (r, r^2, -r) -> outward!
    indices.push(0, r1, r0);
    // Base cap: normal along +d = u × v -> (1, r0, r1) has (r0-base)×(r1-base) = +d
    indices.push(1, r0, r1);
  }

  return { vertices, indices };
}
