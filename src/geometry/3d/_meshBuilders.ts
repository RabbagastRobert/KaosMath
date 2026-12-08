import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import type { ReadonlyAABB3D } from "./AABB3D.js";
import type { ReadonlyCone } from "./Cone.js";
import type { ReadonlyCylinder } from "./Cylinder.js";
import type { ReadonlyFrustum } from "./Frustum.js";
import { Frustum } from "./Frustum.js";
import type { ReadonlyOBB3D } from "./OBB3D.js";
import { OBB3D } from "./OBB3D.js";
import type { ReadonlySphere } from "./Sphere.js";

const TWO_PI = Math.PI * 2;

export interface RawIndexedMesh {
  positions: Float32Array;
  indices: Uint32Array;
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

function emptyRawMesh(): RawIndexedMesh {
  return { positions: new Float32Array(0), indices: new Uint32Array(0) };
}

function makeHullFace(
  coords: Float64Array,
  a: number,
  b: number,
  c: number,
  interiorX: number,
  interiorY: number,
  interiorZ: number,
  areaEps: number,
): HullFace | null {
  const ia = a * 3;
  const ib = b * 3;
  const ic = c * 3;
  const ax = coords[ia];
  const ay = coords[ia + 1];
  const az = coords[ia + 2];
  const abx = coords[ib] - ax;
  const aby = coords[ib + 1] - ay;
  const abz = coords[ib + 2] - az;
  const acx = coords[ic] - ax;
  const acy = coords[ic + 1] - ay;
  const acz = coords[ic + 2] - az;

  let nx = aby * acz - abz * acy;
  let ny = abz * acx - abx * acz;
  let nz = abx * acy - aby * acx;
  const len = Math.hypot(nx, ny, nz);
  if (len <= areaEps) {
    return null;
  }
  const inv = 1 / len;
  nx *= inv;
  ny *= inv;
  nz *= inv;

  let i1 = b;
  let i2 = c;
  // Ensure normal points away from interior point
  const side = nx * (interiorX - ax) + ny * (interiorY - ay) + nz * (interiorZ - az);
  if (side > 0) {
    nx = -nx;
    ny = -ny;
    nz = -nz;
    const tmp = i1;
    i1 = i2;
    i2 = tmp;
  }

  const d = nx * ax + ny * ay + nz * az;
  return { a, b: i1, c: i2, nx, ny, nz, d, alive: true, outside: [] };
}

function faceSignedDist(f: HullFace, coords: Float64Array, ptIdx: number): number {
  const o = ptIdx * 3;
  return f.nx * coords[o] + f.ny * coords[o + 1] + f.nz * coords[o + 2] - f.d;
}

function computeConvexHullFromCoords(rawCoords: Float64Array, rawCount: number): RawIndexedMesh {
  if (rawCount < 4) {
    return emptyRawMesh();
  }

  let minX = Infinity;
  let minY = Infinity;
  let minZ = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;
  let finiteCount = 0;

  for (let i = 0; i < rawCount; i++) {
    const o = i * 3;
    const x = rawCoords[o];
    const y = rawCoords[o + 1];
    const z = rawCoords[o + 2];
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
      continue;
    }
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
    finiteCount++;
  }

  if (finiteCount < 4) {
    return emptyRawMesh();
  }

  const scale = Math.max(maxX - minX, maxY - minY, maxZ - minZ);
  if (scale === 0 || !Number.isFinite(scale)) {
    return emptyRawMesh();
  }

  const eps = scale * 1e-9;
  const epsSq = eps * eps;
  const areaEps = scale * scale * 1e-12;

  // Deduplicate exact/near-identical points within eps using spatial grid
  const coords = new Float64Array(finiteCount * 3);
  let n = 0;
  const cellSize = Math.max(eps * 2, scale * 1e-7);
  const invCell = 1 / cellSize;
  const grid = new Map<string, number[]>();

  for (let i = 0; i < rawCount; i++) {
    const o = i * 3;
    const x = rawCoords[o];
    const y = rawCoords[o + 1];
    const z = rawCoords[o + 2];
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
      continue;
    }
    const gx = Math.floor((x - minX) * invCell);
    const gy = Math.floor((y - minY) * invCell);
    const gz = Math.floor((z - minZ) * invCell);
    let dup = false;
    for (let dx = -1; dx <= 1 && !dup; dx++) {
      for (let dy = -1; dy <= 1 && !dup; dy++) {
        for (let dz = -1; dz <= 1 && !dup; dz++) {
          const bucket = grid.get(`${gx + dx},${gy + dy},${gz + dz}`);
          if (!bucket) continue;
          for (let k = 0; k < bucket.length; k++) {
            const bo = bucket[k] * 3;
            const ex = x - coords[bo];
            const ey = y - coords[bo + 1];
            const ez = z - coords[bo + 2];
            if (ex * ex + ey * ey + ez * ez <= epsSq) {
              dup = true;
              break;
            }
          }
        }
      }
    }
    if (!dup) {
      const no = n * 3;
      coords[no] = x;
      coords[no + 1] = y;
      coords[no + 2] = z;
      const key = `${gx},${gy},${gz}`;
      const bucket = grid.get(key);
      if (bucket) {
        bucket.push(n);
      } else {
        grid.set(key, [n]);
      }
      n++;
    }
  }

  if (n < 4) {
    return emptyRawMesh();
  }

  // Step 1: Find 6 extreme points along +/- X, Y, Z and pick the farthest pair
  const extremes = [0, 0, 0, 0, 0, 0];
  for (let i = 1; i < n; i++) {
    const o = i * 3;
    const x = coords[o];
    const y = coords[o + 1];
    const z = coords[o + 2];
    if (x < coords[extremes[0] * 3]) extremes[0] = i;
    if (x > coords[extremes[1] * 3]) extremes[1] = i;
    if (y < coords[extremes[2] * 3 + 1]) extremes[2] = i;
    if (y > coords[extremes[3] * 3 + 1]) extremes[3] = i;
    if (z < coords[extremes[4] * 3 + 2]) extremes[4] = i;
    if (z > coords[extremes[5] * 3 + 2]) extremes[5] = i;
  }

  let i0 = extremes[0];
  let i1 = extremes[1];
  let maxDistSq = -1;
  for (let a = 0; a < 6; a++) {
    for (let b = a + 1; b < 6; b++) {
      const oa = extremes[a] * 3;
      const ob = extremes[b] * 3;
      const dx = coords[ob] - coords[oa];
      const dy = coords[ob + 1] - coords[oa + 1];
      const dz = coords[ob + 2] - coords[oa + 2];
      const dSq = dx * dx + dy * dy + dz * dz;
      if (dSq > maxDistSq) {
        maxDistSq = dSq;
        i0 = extremes[a];
        i1 = extremes[b];
      }
    }
  }
  if (maxDistSq <= epsSq) {
    return emptyRawMesh();
  }

  // Step 2: Find farthest point from line (i0, i1)
  const o0 = i0 * 3;
  const o1 = i1 * 3;
  const p0x = coords[o0];
  const p0y = coords[o0 + 1];
  const p0z = coords[o0 + 2];
  const ldx = coords[o1] - p0x;
  const ldy = coords[o1 + 1] - p0y;
  const ldz = coords[o1 + 2] - p0z;
  const lineLenSq = ldx * ldx + ldy * ldy + ldz * ldz;

  let i2 = -1;
  let maxLineDistSq = epsSq;
  for (let i = 0; i < n; i++) {
    if (i === i0 || i === i1) continue;
    const o = i * 3;
    const vx = coords[o] - p0x;
    const vy = coords[o + 1] - p0y;
    const vz = coords[o + 2] - p0z;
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
    return emptyRawMesh();
  }

  // Step 3: Find farthest point from plane (i0, i1, i2)
  const o2 = i2 * 3;
  const e2x = coords[o2] - p0x;
  const e2y = coords[o2 + 1] - p0y;
  const e2z = coords[o2 + 2] - p0z;
  let pnx = ldy * e2z - ldz * e2y;
  let pny = ldz * e2x - ldx * e2z;
  let pnz = ldx * e2y - ldy * e2x;
  const pnLen = Math.hypot(pnx, pny, pnz);
  if (pnLen <= areaEps) {
    return emptyRawMesh();
  }
  pnx /= pnLen;
  pny /= pnLen;
  pnz /= pnLen;

  let i3 = -1;
  let maxPlaneDist = eps;
  for (let i = 0; i < n; i++) {
    if (i === i0 || i === i1 || i === i2) continue;
    const o = i * 3;
    const dist = Math.abs(
      pnx * (coords[o] - p0x) + pny * (coords[o + 1] - p0y) + pnz * (coords[o + 2] - p0z),
    );
    if (dist > maxPlaneDist) {
      maxPlaneDist = dist;
      i3 = i;
    }
  }
  if (i3 < 0) {
    return emptyRawMesh();
  }

  // Step 4: Build initial tetrahedron with interior centroid
  const o3 = i3 * 3;
  const cx = (p0x + coords[o1] + coords[o2] + coords[o3]) * 0.25;
  const cy = (p0y + coords[o1 + 1] + coords[o2 + 1] + coords[o3 + 1]) * 0.25;
  const cz = (p0z + coords[o1 + 2] + coords[o2 + 2] + coords[o3 + 2]) * 0.25;

  const faces: HullFace[] = [];
  const f0 = makeHullFace(coords, i0, i1, i2, cx, cy, cz, areaEps);
  const f1 = makeHullFace(coords, i0, i1, i3, cx, cy, cz, areaEps);
  const f2 = makeHullFace(coords, i1, i2, i3, cx, cy, cz, areaEps);
  const f3 = makeHullFace(coords, i2, i0, i3, cx, cy, cz, areaEps);
  if (!f0 || !f1 || !f2 || !f3) {
    return emptyRawMesh();
  }
  faces.push(f0, f1, f2, f3);

  // Assign remaining points to the face they are farthest in front of
  for (let i = 0; i < n; i++) {
    if (i === i0 || i === i1 || i === i2 || i === i3) continue;
    let bestFace: HullFace | null = null;
    let bestDist = eps;
    for (let j = 0; j < 4; j++) {
      const dist = faceSignedDist(faces[j], coords, i);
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
      const d = faceSignedDist(face, coords, idx);
      if (d > maxDist) {
        maxDist = d;
        eye = idx;
      }
    }
    if (eye < 0) {
      face.outside.length = 0;
      continue;
    }

    // Collect all alive faces visible from eye (distance > eps).
    // If any horizon edge would create a degenerate/coplanar triangle with eye,
    // also absorb adjacent coplanar faces (distance >= -eps) so the hull stays watertight.
    const visible: HullFace[] = [];
    const visibleSet = new Set<HullFace>();
    for (let i = 0; i < faces.length; i++) {
      const f = faces[i];
      if (f.alive && faceSignedDist(f, coords, eye) > eps) {
        visible.push(f);
        visibleSet.add(f);
      }
    }
    if (visible.length === 0) {
      face.outside.length = 0;
      continue;
    }

    // Build horizon and validate all candidate new faces BEFORE mutating face.alive.
    // This guarantees we never leave an open hole if numerical degeneracy occurs.
    let horizon: [number, number][] = [];
    let newFaces: HullFace[] = [];
    let validExpansion = false;

    for (let attempt = 0; attempt < 2; attempt++) {
      const visibleEdgeSet = new Set<string>();
      for (let i = 0; i < visible.length; i++) {
        const f = visible[i];
        visibleEdgeSet.add(`${f.a},${f.b}`);
        visibleEdgeSet.add(`${f.b},${f.c}`);
        visibleEdgeSet.add(`${f.c},${f.a}`);
      }

      horizon = [];
      for (let i = 0; i < visible.length; i++) {
        const f = visible[i];
        if (!visibleEdgeSet.has(`${f.b},${f.a}`)) horizon.push([f.a, f.b]);
        if (!visibleEdgeSet.has(`${f.c},${f.b}`)) horizon.push([f.b, f.c]);
        if (!visibleEdgeSet.has(`${f.a},${f.c}`)) horizon.push([f.c, f.a]);
      }

      newFaces = [];
      let allValid = horizon.length >= 3;
      if (allValid) {
        for (let i = 0; i < horizon.length; i++) {
          const [u, v] = horizon[i];
          const nf = makeHullFace(coords, u, v, eye, cx, cy, cz, areaEps);
          if (!nf || nf.a !== u || nf.b !== v) {
            allValid = false;
            break;
          }
          newFaces.push(nf);
        }
      }

      if (allValid) {
        validExpansion = true;
        break;
      }

      // Retry once by absorbing nearly-coplanar faces (dist >= -eps)
      if (attempt === 0) {
        let added = false;
        for (let i = 0; i < faces.length; i++) {
          const f = faces[i];
          if (f.alive && !visibleSet.has(f) && faceSignedDist(f, coords, eye) >= -eps) {
            visible.push(f);
            visibleSet.add(f);
            added = true;
          }
        }
        if (!added) {
          break;
        }
      }
    }

    if (!validExpansion) {
      // Remove eye from face.outside and keep hull watertight
      face.outside = face.outside.filter((idx) => idx !== eye);
      if (face.outside.length > 0) {
        activeIndex--;
      }
      continue;
    }

    for (let i = 0; i < visible.length; i++) {
      visible[i].alive = false;
    }
    for (let i = 0; i < newFaces.length; i++) {
      faces.push(newFaces[i]);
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
          const dist = faceSignedDist(newFaces[k], coords, ptIdx);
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

  // Step 6: Compact used vertices into tightly sized Float32Array + Uint32Array
  const remap = new Map<number, number>();
  let aliveFaceCount = 0;
  for (let i = 0; i < faces.length; i++) {
    if (faces[i].alive) {
      aliveFaceCount++;
    }
  }
  if (aliveFaceCount < 4) {
    return emptyRawMesh();
  }

  const outIndices = new Uint32Array(aliveFaceCount * 3);
  const uniqueOrder: number[] = [];
  const mapVertex = (oldIdx: number): number => {
    const existing = remap.get(oldIdx);
    if (existing !== undefined) {
      return existing;
    }
    const next = uniqueOrder.length;
    remap.set(oldIdx, next);
    uniqueOrder.push(oldIdx);
    return next;
  };

  let writeIdx = 0;
  for (let i = 0; i < faces.length; i++) {
    const f = faces[i];
    if (!f.alive) continue;
    outIndices[writeIdx++] = mapVertex(f.a);
    outIndices[writeIdx++] = mapVertex(f.b);
    outIndices[writeIdx++] = mapVertex(f.c);
  }

  const outPositions = new Float32Array(uniqueOrder.length * 3);
  for (let i = 0; i < uniqueOrder.length; i++) {
    const src = uniqueOrder[i] * 3;
    const dst = i * 3;
    outPositions[dst] = coords[src];
    outPositions[dst + 1] = coords[src + 1];
    outPositions[dst + 2] = coords[src + 2];
  }

  return { positions: outPositions, indices: outIndices };
}

/**
 * Computes the 3D convex hull of `points` using incremental Quickhull.
 * Returns tightly sized `Float32Array` positions and outward-facing CCW `Uint32Array` indices.
 * Returns an empty mesh if points are fewer than 4 or degenerate (coplanar/collinear).
 */
export function computeConvexHull3D(points: ArrayLike<ReadonlyVec3>): RawIndexedMesh {
  const rawCount = points.length;
  if (rawCount < 4) {
    return emptyRawMesh();
  }
  const coords = new Float64Array(rawCount * 3);
  for (let i = 0; i < rawCount; i++) {
    const p = points[i];
    const o = i * 3;
    coords[o] = p.x;
    coords[o + 1] = p.y;
    coords[o + 2] = p.z;
  }
  return computeConvexHullFromCoords(coords, rawCount);
}

/**
 * Computes the 3D convex hull from flat position coordinates `[x0, y0, z0, ...]`.
 */
export function computeConvexHull3DPositions(
  positions: ArrayLike<number>,
  vertexCount?: number,
  offset = 0,
): RawIndexedMesh {
  const avail = Math.max(0, Math.floor((positions.length - offset) / 3));
  const count = vertexCount === undefined ? avail : Math.max(0, Math.min(vertexCount, avail));
  if (count < 4) {
    return emptyRawMesh();
  }
  const coords = new Float64Array(count * 3);
  for (let i = 0; i < count; i++) {
    const src = offset + i * 3;
    const dst = i * 3;
    coords[dst] = positions[src];
    coords[dst + 1] = positions[src + 1];
    coords[dst + 2] = positions[src + 2];
  }
  return computeConvexHullFromCoords(coords, count);
}

/**
 * Builds an indexed outward-CCW triangle mesh for an axis-aligned `AABB3D` (8 vertices, 12 triangles).
 * Returns an empty mesh if `box` is empty.
 */
export function buildBoxMesh(box: ReadonlyAABB3D): RawIndexedMesh {
  const { min, max } = box;
  if (!(
    min.x <= max.x &&
    min.y <= max.y &&
    min.z <= max.z &&
    Number.isFinite(min.x) &&
    Number.isFinite(min.y) &&
    Number.isFinite(min.z) &&
    Number.isFinite(max.x) &&
    Number.isFinite(max.y) &&
    Number.isFinite(max.z)
  )) {
    return emptyRawMesh();
  }
  const positions = new Float32Array([
    min.x,
    min.y,
    min.z, // 0: ---
    max.x,
    min.y,
    min.z, // 1: +--
    max.x,
    max.y,
    min.z, // 2: ++-
    min.x,
    max.y,
    min.z, // 3: -+-
    min.x,
    min.y,
    max.z, // 4: --+
    max.x,
    min.y,
    max.z, // 5: +-+
    max.x,
    max.y,
    max.z, // 6: +++
    min.x,
    max.y,
    max.z, // 7: -++
  ]);
  const indices = new Uint32Array([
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
  ]);
  return { positions, indices };
}

/**
 * Builds an indexed outward-CCW triangle mesh for an `OBB3D` (8 vertices, 12 triangles).
 * Returns an empty mesh if `obb` is empty.
 */
export function buildOBBMesh(obb: ReadonlyOBB3D): RawIndexedMesh {
  if (!(
    obb.halfExtents.x >= 0 &&
    obb.halfExtents.y >= 0 &&
    obb.halfExtents.z >= 0 &&
    Number.isFinite(obb.center.x) &&
    Number.isFinite(obb.center.y) &&
    Number.isFinite(obb.center.z) &&
    Number.isFinite(obb.halfExtents.x) &&
    Number.isFinite(obb.halfExtents.y) &&
    Number.isFinite(obb.halfExtents.z)
  )) {
    return emptyRawMesh();
  }
  const corners = OBB3D.getCorners(obb);
  const positions = new Float32Array(24);
  for (let i = 0; i < 8; i++) {
    const c = corners[i];
    const o = i * 3;
    positions[o] = c.x;
    positions[o + 1] = c.y;
    positions[o + 2] = c.z;
  }
  const indices = new Uint32Array([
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
  ]);
  return { positions, indices };
}

/**
 * Builds an indexed outward-CCW triangle mesh for a `Frustum` (8 vertices, 12 triangles).
 * For infinite-far frustums, pass a finite `maxFarDistance`; otherwise returns an empty mesh.
 */
export function buildFrustumMesh(
  frustum: ReadonlyFrustum,
  maxFarDistance?: number,
): RawIndexedMesh {
  if (
    Frustum.hasInfiniteFar(frustum) &&
    (maxFarDistance === undefined || !Number.isFinite(maxFarDistance))
  ) {
    return emptyRawMesh();
  }
  const corners = Frustum.getCorners(frustum, undefined, maxFarDistance);
  const positions = new Float32Array(24);
  for (let i = 0; i < 8; i++) {
    const c = corners[i];
    if (!Number.isFinite(c.x) || !Number.isFinite(c.y) || !Number.isFinite(c.z)) {
      return emptyRawMesh();
    }
    const o = i * 3;
    positions[o] = c.x;
    positions[o + 1] = c.y;
    positions[o + 2] = c.z;
  }
  const indices = new Uint32Array([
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
  ]);
  // Compute signed volume shifted by corner 0 to guarantee outward-facing CCW orientation
  const r0x = corners[0].x;
  const r0y = corners[0].y;
  const r0z = corners[0].z;
  let vol6 = 0;
  for (let i = 0; i < indices.length; i += 3) {
    const a = corners[indices[i]];
    const b = corners[indices[i + 1]];
    const c = corners[indices[i + 2]];
    const ax = a.x - r0x;
    const ay = a.y - r0y;
    const az = a.z - r0z;
    const bx = b.x - r0x;
    const by = b.y - r0y;
    const bz = b.z - r0z;
    const cx = c.x - r0x;
    const cy = c.y - r0y;
    const cz = c.z - r0z;
    vol6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
  }
  if (vol6 < 0) {
    for (let i = 0; i < indices.length; i += 3) {
      const tmp = indices[i + 1];
      indices[i + 1] = indices[i + 2];
      indices[i + 2] = tmp;
    }
  }
  return { positions, indices };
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
  if (!(radius > 0)) {
    return emptyRawMesh();
  }

  const vCount = 2 + (hSeg - 1) * wSeg;
  const triCount = wSeg * 2 + (hSeg - 2) * wSeg * 2;
  const positions = new Float32Array(vCount * 3);
  const indices = new Uint32Array(triCount * 3);

  let pv = 0;
  // Top pole (index 0)
  positions[pv++] = center.x;
  positions[pv++] = center.y + radius;
  positions[pv++] = center.z;

  // Interior rings: y = 1 .. hSeg - 1
  for (let y = 1; y < hSeg; y++) {
    const phi = (y / hSeg) * Math.PI;
    const sinPhi = Math.sin(phi);
    const cosPhi = Math.cos(phi);
    for (let x = 0; x < wSeg; x++) {
      const theta = (x / wSeg) * TWO_PI;
      positions[pv++] = center.x + radius * sinPhi * Math.cos(theta);
      positions[pv++] = center.y + radius * cosPhi;
      positions[pv++] = center.z - radius * sinPhi * Math.sin(theta);
    }
  }

  // Bottom pole
  const bottomIdx = vCount - 1;
  positions[pv++] = center.x;
  positions[pv++] = center.y - radius;
  positions[pv++] = center.z;

  let pi = 0;
  // Top cap
  for (let x = 0; x < wSeg; x++) {
    const next = (x + 1) % wSeg;
    indices[pi++] = 0;
    indices[pi++] = 1 + x;
    indices[pi++] = 1 + next;
  }

  // Middle quads
  for (let y = 0; y < hSeg - 2; y++) {
    const row0 = 1 + y * wSeg;
    const row1 = 1 + (y + 1) * wSeg;
    for (let x = 0; x < wSeg; x++) {
      const next = (x + 1) % wSeg;
      indices[pi++] = row0 + x;
      indices[pi++] = row1 + x;
      indices[pi++] = row1 + next;
      indices[pi++] = row0 + x;
      indices[pi++] = row1 + next;
      indices[pi++] = row0 + next;
    }
  }

  // Bottom cap
  const lastRow = 1 + (hSeg - 2) * wSeg;
  for (let x = 0; x < wSeg; x++) {
    const next = (x + 1) % wSeg;
    indices[pi++] = bottomIdx;
    indices[pi++] = lastRow + next;
    indices[pi++] = lastRow + x;
  }

  return { positions, indices };
}

/**
 * Builds a closed, watertight Y-aligned cylinder mesh with outward-CCW winding.
 */
export function buildCylinderMesh(cylinder: ReadonlyCylinder, radialSegments = 16): RawIndexedMesh {
  const segs = Math.max(3, Math.floor(radialSegments));
  const { center, radius, height } = cylinder;
  if (!(radius > 0 && height > 0)) {
    return emptyRawMesh();
  }

  const halfH = height * 0.5;
  const topY = center.y + halfH;
  const botY = center.y - halfH;

  const vCount = 2 + segs * 2;
  const triCount = segs * 4;
  const positions = new Float32Array(vCount * 3);
  const indices = new Uint32Array(triCount * 3);

  let pv = 0;
  // 0: top center, 1: bottom center
  positions[pv++] = center.x;
  positions[pv++] = topY;
  positions[pv++] = center.z;
  positions[pv++] = center.x;
  positions[pv++] = botY;
  positions[pv++] = center.z;

  const topRingStart = 2;
  const botRingStart = 2 + segs;

  for (let i = 0; i < segs; i++) {
    const theta = (i / segs) * TWO_PI;
    positions[pv++] = center.x + radius * Math.cos(theta);
    positions[pv++] = topY;
    positions[pv++] = center.z - radius * Math.sin(theta);
  }
  for (let i = 0; i < segs; i++) {
    const theta = (i / segs) * TWO_PI;
    positions[pv++] = center.x + radius * Math.cos(theta);
    positions[pv++] = botY;
    positions[pv++] = center.z - radius * Math.sin(theta);
  }

  let pi = 0;
  for (let i = 0; i < segs; i++) {
    const next = (i + 1) % segs;
    const t0 = topRingStart + i;
    const t1 = topRingStart + next;
    const b0 = botRingStart + i;
    const b1 = botRingStart + next;
    // Top cap (+Y normal)
    indices[pi++] = 0;
    indices[pi++] = t0;
    indices[pi++] = t1;
    // Bottom cap (-Y normal)
    indices[pi++] = 1;
    indices[pi++] = b1;
    indices[pi++] = b0;
    // Side quad (outward normal)
    indices[pi++] = t0;
    indices[pi++] = b0;
    indices[pi++] = b1;
    indices[pi++] = t0;
    indices[pi++] = b1;
    indices[pi++] = t1;
  }

  return { positions, indices };
}

/**
 * Builds a closed, watertight cone mesh with outward-CCW winding.
 */
export function buildConeMesh(cone: ReadonlyCone, radialSegments = 16): RawIndexedMesh {
  const segs = Math.max(3, Math.floor(radialSegments));
  const { apex, direction, height, radius } = cone;
  if (!(radius > 0 && height > 0)) {
    return emptyRawMesh();
  }

  const dLen = Math.hypot(direction.x, direction.y, direction.z);
  if (dLen <= 1e-10) {
    return emptyRawMesh();
  }
  const dx = direction.x / dLen;
  const dy = direction.y / dLen;
  const dz = direction.z / dLen;

  // Orthonormal basis (u, v) perpendicular to d such that u × v = d
  let ux: number;
  let uy: number;
  let uz: number;
  if (Math.abs(dy) < 0.9) {
    const inv = 1 / Math.hypot(dz, dx);
    ux = dz * inv;
    uy = 0;
    uz = -dx * inv;
  } else {
    const inv = 1 / Math.hypot(dz, dy);
    ux = 0;
    uy = -dz * inv;
    uz = dy * inv;
  }
  const vx = dy * uz - dz * uy;
  const vy = dz * ux - dx * uz;
  const vz = dx * uy - dy * ux;

  const baseX = apex.x + dx * height;
  const baseY = apex.y + dy * height;
  const baseZ = apex.z + dz * height;

  const vCount = 2 + segs;
  const triCount = segs * 2;
  const positions = new Float32Array(vCount * 3);
  const indices = new Uint32Array(triCount * 3);

  let pv = 0;
  // 0: apex, 1: base center
  positions[pv++] = apex.x;
  positions[pv++] = apex.y;
  positions[pv++] = apex.z;
  positions[pv++] = baseX;
  positions[pv++] = baseY;
  positions[pv++] = baseZ;

  for (let i = 0; i < segs; i++) {
    const theta = (i / segs) * TWO_PI;
    const c = Math.cos(theta) * radius;
    const s = Math.sin(theta) * radius;
    positions[pv++] = baseX + ux * c + vx * s;
    positions[pv++] = baseY + uy * c + vy * s;
    positions[pv++] = baseZ + uz * c + vz * s;
  }

  let pi = 0;
  for (let i = 0; i < segs; i++) {
    const next = (i + 1) % segs;
    const r0 = 2 + i;
    const r1 = 2 + next;
    indices[pi++] = 0;
    indices[pi++] = r1;
    indices[pi++] = r0;
    indices[pi++] = 1;
    indices[pi++] = r0;
    indices[pi++] = r1;
  }

  return { positions, indices };
}
