/**
 * Internal numerical helpers shared across KaosMath modules.
 * Not part of the public package exports.
 */

/**
 * Computes the exact largest singular value (spectral norm) of a 2×2 matrix
 * `[[m00, m01], [m10, m11]]` without heap allocation or overflow.
 */
export function maxSingularValue2x2(m00: number, m01: number, m10: number, m11: number): number {
  const s1 = Math.hypot(m00 + m11, m01 - m10);
  const s2 = Math.hypot(m00 - m11, m01 + m10);
  return 0.5 * (s1 + s2);
}

/**
 * Computes the exact largest singular value (spectral norm) of a 3×3 matrix
 * given in column-major order `(m00, m10, m20, m01, m11, m21, m02, m12, m22)`
 * without heap allocation, using scale normalization + Cardano's closed-form
 * largest eigenvalue for symmetric 3×3 `A^T A`.
 */
export function maxSingularValue3x3(
  m00: number,
  m10: number,
  m20: number,
  m01: number,
  m11: number,
  m21: number,
  m02: number,
  m12: number,
  m22: number,
): number {
  const scale = Math.max(
    Math.abs(m00),
    Math.abs(m10),
    Math.abs(m20),
    Math.abs(m01),
    Math.abs(m11),
    Math.abs(m21),
    Math.abs(m02),
    Math.abs(m12),
    Math.abs(m22),
  );
  if (scale === 0) {
    return 0;
  }
  if (!Number.isFinite(scale)) {
    return scale;
  }

  const inv = 1 / scale;
  const a00 = m00 * inv;
  const a10 = m10 * inv;
  const a20 = m20 * inv;
  const a01 = m01 * inv;
  const a11 = m11 * inv;
  const a21 = m21 * inv;
  const a02 = m02 * inv;
  const a12 = m12 * inv;
  const a22 = m22 * inv;

  // Symmetric Gram matrix G = A^T * A
  const g00 = a00 * a00 + a10 * a10 + a20 * a20;
  const g11 = a01 * a01 + a11 * a11 + a21 * a21;
  const g22 = a02 * a02 + a12 * a12 + a22 * a22;
  const g01 = a00 * a01 + a10 * a11 + a20 * a21;
  const g02 = a00 * a02 + a10 * a12 + a20 * a22;
  const g12 = a01 * a02 + a11 * a12 + a21 * a22;

  // Fast path for orthogonal columns (no shear)
  const offDiagSq = g01 * g01 + g02 * g02 + g12 * g12;
  if (offDiagSq <= 1e-24) {
    return scale * Math.sqrt(Math.max(g00, g11, g22));
  }

  const q = (g00 + g11 + g22) / 3;
  const b00 = g00 - q;
  const b11 = g11 - q;
  const b22 = g22 - q;
  const p2 = b00 * b00 + b11 * b11 + b22 * b22 + 2 * offDiagSq;
  if (p2 <= 0) {
    return scale * Math.sqrt(Math.max(0, q));
  }

  const p = Math.sqrt(p2 / 6);
  const invP = 1 / p;
  const c00 = b00 * invP;
  const c11 = b11 * invP;
  const c22 = b22 * invP;
  const c01 = g01 * invP;
  const c02 = g02 * invP;
  const c12 = g12 * invP;

  // det(B) / 2 where B = (G - q*I) / p
  const detB =
    c00 * (c11 * c22 - c12 * c12) - c01 * (c01 * c22 - c12 * c02) + c02 * (c01 * c12 - c11 * c02);
  const r = Math.max(-1, Math.min(1, detB * 0.5));
  const phi = Math.acos(r) / 3;
  const lambdaMax = q + 2 * p * Math.cos(phi);
  return scale * Math.sqrt(Math.max(0, lambdaMax));
}

/**
 * Sets a quaternion-like target from a right-handed orthonormal 3×3 rotation matrix
 * (columns `(m00,m10,m20)`, `(m01,m11,m21)`, `(m02,m12,m22)`) without heap allocation.
 */
export function setQuatFromBasis(
  out: { x: number; y: number; z: number; w: number },
  m00: number,
  m10: number,
  m20: number,
  m01: number,
  m11: number,
  m21: number,
  m02: number,
  m12: number,
  m22: number,
): void {
  const trace = m00 + m11 + m22;
  let qx: number;
  let qy: number;
  let qz: number;
  let qw: number;

  if (trace > 0) {
    const s = 0.5 / Math.sqrt(trace + 1);
    qw = 0.25 / s;
    qx = (m21 - m12) * s;
    qy = (m02 - m20) * s;
    qz = (m10 - m01) * s;
  } else if (m00 > m11 && m00 > m22) {
    const radicand = 1 + m00 - m11 - m22;
    if (radicand <= 0) {
      out.x = 0;
      out.y = 0;
      out.z = 0;
      out.w = 1;
      return;
    }
    const s = 2 * Math.sqrt(radicand);
    const invS = 1 / s;
    qw = (m21 - m12) * invS;
    qx = 0.25 * s;
    qy = (m01 + m10) * invS;
    qz = (m02 + m20) * invS;
  } else if (m11 > m22) {
    const radicand = 1 + m11 - m00 - m22;
    if (radicand <= 0) {
      out.x = 0;
      out.y = 0;
      out.z = 0;
      out.w = 1;
      return;
    }
    const s = 2 * Math.sqrt(radicand);
    const invS = 1 / s;
    qw = (m02 - m20) * invS;
    qx = (m01 + m10) * invS;
    qy = 0.25 * s;
    qz = (m12 + m21) * invS;
  } else {
    const radicand = 1 + m22 - m00 - m11;
    if (radicand <= 0) {
      out.x = 0;
      out.y = 0;
      out.z = 0;
      out.w = 1;
      return;
    }
    const s = 2 * Math.sqrt(radicand);
    const invS = 1 / s;
    qw = (m10 - m01) * invS;
    qx = (m02 + m20) * invS;
    qy = (m12 + m21) * invS;
    qz = 0.25 * s;
  }

  const len = Math.hypot(qx, qy, qz, qw);
  if (len > 0) {
    const inv = 1 / len;
    out.x = qx * inv;
    out.y = qy * inv;
    out.z = qz * inv;
    out.w = qw * inv;
  } else {
    out.x = 0;
    out.y = 0;
    out.z = 0;
    out.w = 1;
  }
}

/**
 * Closest point on 3D triangle `(a, b, c)` to point `p` (Ericson, Real-Time Collision Detection §5.1.5)
 * with safe handling of degenerate (collapsed/collinear) triangles.
 * Writes the closest point to `out` and returns the squared Euclidean distance.
 */
export function closestPointOnTriangle3DCoords(
  px: number,
  py: number,
  pz: number,
  ax: number,
  ay: number,
  az: number,
  bx: number,
  by: number,
  bz: number,
  cx: number,
  cy: number,
  cz: number,
  out: { x: number; y: number; z: number } | null,
): number {
  const abx = bx - ax;
  const aby = by - ay;
  const abz = bz - az;
  const acx = cx - ax;
  const acy = cy - ay;
  const acz = cz - az;
  const apx = px - ax;
  const apy = py - ay;
  const apz = pz - az;

  // Vertex region outside A
  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) {
    if (out !== null) {
      out.x = ax;
      out.y = ay;
      out.z = az;
    }
    const dx = px - ax;
    const dy = py - ay;
    const dz = pz - az;
    return dx * dx + dy * dy + dz * dz;
  }

  // Vertex region outside B
  const bpx = px - bx;
  const bpy = py - by;
  const bpz = pz - bz;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) {
    if (out !== null) {
      out.x = bx;
      out.y = by;
      out.z = bz;
    }
    const dx = px - bx;
    const dy = py - by;
    const dz = pz - bz;
    return dx * dx + dy * dy + dz * dz;
  }

  // Edge region of AB (require d1 - d3 > 0 to avoid degenerating when a === b)
  const vc = d1 * d4 - d3 * d2;
  const denomAB = d1 - d3;
  if (vc <= 0 && d1 >= 0 && d3 <= 0 && denomAB > 0) {
    const v = d1 / denomAB;
    const rx = ax + abx * v;
    const ry = ay + aby * v;
    const rz = az + abz * v;
    if (out !== null) {
      out.x = rx;
      out.y = ry;
      out.z = rz;
    }
    const dx = px - rx;
    const dy = py - ry;
    const dz = pz - rz;
    return dx * dx + dy * dy + dz * dz;
  }

  // Vertex region outside C
  const cpx = px - cx;
  const cpy = py - cy;
  const cpz = pz - cz;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) {
    if (out !== null) {
      out.x = cx;
      out.y = cy;
      out.z = cz;
    }
    const dx = px - cx;
    const dy = py - cy;
    const dz = pz - cz;
    return dx * dx + dy * dy + dz * dz;
  }

  // Edge region of AC (require d2 - d6 > 0 to avoid degenerating when a === c)
  const vb = d5 * d2 - d1 * d6;
  const denomAC = d2 - d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0 && denomAC > 0) {
    const w = d2 / denomAC;
    const rx = ax + acx * w;
    const ry = ay + acy * w;
    const rz = az + acz * w;
    if (out !== null) {
      out.x = rx;
      out.y = ry;
      out.z = rz;
    }
    const dx = px - rx;
    const dy = py - ry;
    const dz = pz - rz;
    return dx * dx + dy * dy + dz * dz;
  }

  // Edge region of BC (require denomBC > 0 to avoid degenerating when b === c)
  const va = d3 * d6 - d5 * d4;
  const d43 = d4 - d3;
  const d56 = d5 - d6;
  const denomBC = d43 + d56;
  if (va <= 0 && d43 >= 0 && d56 >= 0 && denomBC > 0) {
    const w = d43 / denomBC;
    const rx = bx + (cx - bx) * w;
    const ry = by + (cy - by) * w;
    const rz = bz + (cz - bz) * w;
    if (out !== null) {
      out.x = rx;
      out.y = ry;
      out.z = rz;
    }
    const dx = px - rx;
    const dy = py - ry;
    const dz = pz - rz;
    return dx * dx + dy * dy + dz * dz;
  }

  // Inside face region
  const sum = va + vb + vc;
  if (sum > 0) {
    const invSum = 1 / sum;
    const v = vb * invSum;
    const w = vc * invSum;
    const rx = ax + abx * v + acx * w;
    const ry = ay + aby * v + acy * w;
    const rz = az + abz * v + acz * w;
    if (out !== null) {
      out.x = rx;
      out.y = ry;
      out.z = rz;
    }
    const dx = px - rx;
    const dy = py - ry;
    const dz = pz - rz;
    return dx * dx + dy * dy + dz * dz;
  }

  // Degenerate fallback: closest point across the 3 segments AB, AC, BC (zero allocations)
  let bestX = ax;
  let bestY = ay;
  let bestZ = az;
  let bestSq = (px - ax) * (px - ax) + (py - ay) * (py - ay) + (pz - az) * (pz - az);

  // Edge AB
  let lenSq = abx * abx + aby * aby + abz * abz;
  if (lenSq > 0) {
    let t = (apx * abx + apy * aby + apz * abz) / lenSq;
    if (t < 0) t = 0;
    else if (t > 1) t = 1;
    const qx = ax + abx * t;
    const qy = ay + aby * t;
    const qz = az + abz * t;
    const dSq = (px - qx) * (px - qx) + (py - qy) * (py - qy) + (pz - qz) * (pz - qz);
    if (dSq < bestSq) {
      bestSq = dSq;
      bestX = qx;
      bestY = qy;
      bestZ = qz;
    }
  }

  // Edge AC
  lenSq = acx * acx + acy * acy + acz * acz;
  if (lenSq > 0) {
    let t = (apx * acx + apy * acy + apz * acz) / lenSq;
    if (t < 0) t = 0;
    else if (t > 1) t = 1;
    const qx = ax + acx * t;
    const qy = ay + acy * t;
    const qz = az + acz * t;
    const dSq = (px - qx) * (px - qx) + (py - qy) * (py - qy) + (pz - qz) * (pz - qz);
    if (dSq < bestSq) {
      bestSq = dSq;
      bestX = qx;
      bestY = qy;
      bestZ = qz;
    }
  }

  // Edge BC
  const bcx = cx - bx;
  const bcy = cy - by;
  const bcz = cz - bz;
  lenSq = bcx * bcx + bcy * bcy + bcz * bcz;
  if (lenSq > 0) {
    let t = (bpx * bcx + bpy * bcy + bpz * bcz) / lenSq;
    if (t < 0) t = 0;
    else if (t > 1) t = 1;
    const qx = bx + bcx * t;
    const qy = by + bcy * t;
    const qz = bz + bcz * t;
    const dSq = (px - qx) * (px - qx) + (py - qy) * (py - qy) + (pz - qz) * (pz - qz);
    if (dSq < bestSq) {
      bestSq = dSq;
      bestX = qx;
      bestY = qy;
      bestZ = qz;
    }
  }

  if (out !== null) {
    out.x = bestX;
    out.y = bestY;
    out.z = bestZ;
  }
  return bestSq;
}
