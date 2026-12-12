import type { ReadonlyMat4 } from "../../linear/Mat4.js";
import type { ReadonlyTransform3D } from "../../transform/Transform3D.js";
import type { MutableArrayLike } from "../../core/types.js";
import type { ReadonlyVec3 } from "../../linear/Vec3.js";
import { Vec3 } from "../../linear/Vec3.js";
import { AABB3D } from "./AABB3D.js";
import type { PlaneLike, ReadonlyPlane } from "./Plane.js";
import { Plane } from "./Plane.js";
import { EPSILON } from "../../core/scalar.js";

/** A mutable 3D view frustum-like object defined by 6 outward-facing bounding planes. */
export interface FrustumLike {
  left: PlaneLike;
  right: PlaneLike;
  bottom: PlaneLike;
  top: PlaneLike;
  near: PlaneLike;
  far: PlaneLike;
}

/** A read-only 3D view frustum-like object defined by 6 outward-facing bounding planes. */
export interface ReadonlyFrustum {
  readonly left: ReadonlyPlane;
  readonly right: ReadonlyPlane;
  readonly bottom: ReadonlyPlane;
  readonly top: ReadonlyPlane;
  readonly near: ReadonlyPlane;
  readonly far: ReadonlyPlane;
}

const DET_EPS = 1e-12;

const scratchCorners: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
  /* @__PURE__ */ new Vec3(),
];
const scratchCapPlane = /* @__PURE__ */ new Plane();

function pointTriangleDistanceSq(
  px: number,
  py: number,
  pz: number,
  a: ReadonlyVec3,
  b: ReadonlyVec3,
  c: ReadonlyVec3,
): number {
  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const abz = b.z - a.z;
  const acx = c.x - a.x;
  const acy = c.y - a.y;
  const acz = c.z - a.z;
  const apx = px - a.x;
  const apy = py - a.y;
  const apz = pz - a.z;

  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) {
    return apx * apx + apy * apy + apz * apz;
  }

  const bpx = px - b.x;
  const bpy = py - b.y;
  const bpz = pz - b.z;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) {
    return bpx * bpx + bpy * bpy + bpz * bpz;
  }

  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    const dx = a.x + v * abx - px;
    const dy = a.y + v * aby - py;
    const dz = a.z + v * abz - pz;
    return dx * dx + dy * dy + dz * dz;
  }

  const cpx = px - c.x;
  const cpy = py - c.y;
  const cpz = pz - c.z;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) {
    return cpx * cpx + cpy * cpy + cpz * cpz;
  }

  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    const dx = a.x + w * acx - px;
    const dy = a.y + w * acy - py;
    const dz = a.z + w * acz - pz;
    return dx * dx + dy * dy + dz * dz;
  }

  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / (d4 - d3 + (d5 - d6));
    const dx = b.x + w * (c.x - b.x) - px;
    const dy = b.y + w * (c.y - b.y) - py;
    const dz = b.z + w * (c.z - b.z) - pz;
    return dx * dx + dy * dy + dz * dz;
  }

  const denom = 1 / (va + vb + vc);
  const v = vb * denom;
  const w = vc * denom;
  const dx = a.x + abx * v + acx * w - px;
  const dy = a.y + aby * v + acy * w - py;
  const dz = a.z + abz * v + acz * w - pz;
  return dx * dx + dy * dy + dz * dz;
}

function pointQuadDistanceSq(
  px: number,
  py: number,
  pz: number,
  a: ReadonlyVec3,
  b: ReadonlyVec3,
  c: ReadonlyVec3,
  d: ReadonlyVec3,
): number {
  const d1 = pointTriangleDistanceSq(px, py, pz, a, b, c);
  const d2 = pointTriangleDistanceSq(px, py, pz, a, c, d);
  return d1 < d2 ? d1 : d2;
}

function setNormalizedPlane(p: Plane, nx: number, ny: number, nz: number, c: number): void {
  const len = Math.hypot(nx, ny, nz);
  if (len === 0) {
    p.normal.set(0, 0, 0);
    // An infinite far plane has zero normal and strictly negative constant (always inside: d = -Infinity).
    p.constant = c < 0 ? Number.NEGATIVE_INFINITY : c;
    return;
  }
  const inv = 1 / len;
  p.normal.set(nx * inv, ny * inv, nz * inv);
  p.constant = c * inv;
}

function isInfiniteFarPlane(far: ReadonlyPlane): boolean {
  return (
    far.normal.x === 0 &&
    far.normal.y === 0 &&
    far.normal.z === 0 &&
    far.constant === Number.NEGATIVE_INFINITY
  );
}

function projectInfiniteCorner(
  p1: ReadonlyPlane,
  p2: ReadonlyPlane,
  near: ReadonlyPlane,
  nearCorner: ReadonlyVec3,
  out: Vec3,
): Vec3 {
  const n1 = p1.normal;
  const n2 = p2.normal;
  let dx = n1.y * n2.z - n1.z * n2.y;
  let dy = n1.z * n2.x - n1.x * n2.z;
  let dz = n1.x * n2.y - n1.y * n2.x;
  const len = Math.hypot(dx, dy, dz);
  if (len <= DET_EPS) {
    return out.set(nearCorner.x, nearCorner.y, nearCorner.z);
  }
  const invLen = 1 / len;
  dx *= invLen;
  dy *= invLen;
  dz *= invLen;
  // Outward near normal points behind the camera; forward into frustum has dot < 0.
  if (dx * near.normal.x + dy * near.normal.y + dz * near.normal.z > 0) {
    dx = -dx;
    dy = -dy;
    dz = -dz;
  }
  return out.set(
    Math.abs(dx) <= DET_EPS
      ? nearCorner.x
      : dx > 0
        ? Number.POSITIVE_INFINITY
        : Number.NEGATIVE_INFINITY,
    Math.abs(dy) <= DET_EPS
      ? nearCorner.y
      : dy > 0
        ? Number.POSITIVE_INFINITY
        : Number.NEGATIVE_INFINITY,
    Math.abs(dz) <= DET_EPS
      ? nearCorner.z
      : dz > 0
        ? Number.POSITIVE_INFINITY
        : Number.NEGATIVE_INFINITY,
  );
}

function intersectThreePlanes(
  p1: ReadonlyPlane,
  p2: ReadonlyPlane,
  p3: ReadonlyPlane,
  out: Vec3,
): Vec3 {
  const n1 = p1.normal;
  const n2 = p2.normal;
  const n3 = p3.normal;

  const c23x = n2.y * n3.z - n2.z * n3.y;
  const c23y = n2.z * n3.x - n2.x * n3.z;
  const c23z = n2.x * n3.y - n2.y * n3.x;

  const denom = n1.x * c23x + n1.y * c23y + n1.z * c23z;
  if (Math.abs(denom) <= DET_EPS) {
    return out.set(0, 0, 0);
  }

  const c31x = n3.y * n1.z - n3.z * n1.y;
  const c31y = n3.z * n1.x - n3.x * n1.z;
  const c31z = n3.x * n1.y - n3.y * n1.x;

  const c12x = n1.y * n2.z - n1.z * n2.y;
  const c12y = n1.z * n2.x - n1.x * n2.z;
  const c12z = n1.x * n2.y - n1.y * n2.x;

  const inv = -1 / denom;
  return out.set(
    (p1.constant * c23x + p2.constant * c31x + p3.constant * c12x) * inv,
    (p1.constant * c23y + p2.constant * c31y + p3.constant * c12y) * inv,
    (p1.constant * c23z + p2.constant * c31z + p3.constant * c12z) * inv,
  );
}

function expandBoxByThreePlanes(
  p1: ReadonlyPlane,
  p2: ReadonlyPlane,
  n3x: number,
  n3y: number,
  n3z: number,
  c3: number,
  out: AABB3D,
): void {
  const n1 = p1.normal;
  const n2 = p2.normal;
  const c23x = n2.y * n3z - n2.z * n3y;
  const c23y = n2.z * n3x - n2.x * n3z;
  const c23z = n2.x * n3y - n2.y * n3x;
  const denom = n1.x * c23x + n1.y * c23y + n1.z * c23z;
  let x = 0;
  let y = 0;
  let z = 0;
  if (Math.abs(denom) > DET_EPS) {
    const c31x = n3y * n1.z - n3z * n1.y;
    const c31y = n3z * n1.x - n3x * n1.z;
    const c31z = n3x * n1.y - n3y * n1.x;
    const c12x = n1.y * n2.z - n1.z * n2.y;
    const c12y = n1.z * n2.x - n1.x * n2.z;
    const c12z = n1.x * n2.y - n1.y * n2.x;
    const inv = -1 / denom;
    x = (p1.constant * c23x + p2.constant * c31x + c3 * c12x) * inv;
    y = (p1.constant * c23y + p2.constant * c31y + c3 * c12y) * inv;
    z = (p1.constant * c23z + p2.constant * c31z + c3 * c12z) * inv;
  }
  if (x < out.min.x) out.min.x = x;
  if (y < out.min.y) out.min.y = y;
  if (z < out.min.z) out.min.z = z;
  if (x > out.max.x) out.max.x = x;
  if (y > out.max.y) out.max.y = y;
  if (z > out.max.z) out.max.z = z;
}

function expandBoxByInfiniteCorner(
  p1: ReadonlyPlane,
  p2: ReadonlyPlane,
  near: ReadonlyPlane,
  out: AABB3D,
): void {
  const n1 = p1.normal;
  const n2 = p2.normal;
  let dx = n1.y * n2.z - n1.z * n2.y;
  let dy = n1.z * n2.x - n1.x * n2.z;
  let dz = n1.x * n2.y - n1.y * n2.x;
  const len = Math.hypot(dx, dy, dz);
  if (len <= DET_EPS) {
    return;
  }
  const invLen = 1 / len;
  dx *= invLen;
  dy *= invLen;
  dz *= invLen;
  if (dx * near.normal.x + dy * near.normal.y + dz * near.normal.z > 0) {
    dx = -dx;
    dy = -dy;
    dz = -dz;
  }
  if (Math.abs(dx) > DET_EPS) {
    if (dx > 0) out.max.x = Number.POSITIVE_INFINITY;
    else out.min.x = Number.NEGATIVE_INFINITY;
  }
  if (Math.abs(dy) > DET_EPS) {
    if (dy > 0) out.max.y = Number.POSITIVE_INFINITY;
    else out.min.y = Number.NEGATIVE_INFINITY;
  }
  if (Math.abs(dz) > DET_EPS) {
    if (dz > 0) out.max.z = Number.POSITIVE_INFINITY;
    else out.min.z = Number.NEGATIVE_INFINITY;
  }
}

/**
 * 3D view frustum defined by 6 bounding planes (`left`, `right`, `bottom`, `top`, `near`, `far`)
 * with **outward-pointing** unit normals (right-handed, Y-up).
 *
 * With outward normals, a point `p` is inside or on the frustum iff
 * `plane.signedDistanceToPoint(p) <= 0` for all 6 planes — matching the SDF sign convention
 * of `Sphere`, `AABB3D`, `Cylinder`, `Capsule3D`, and `Cone`.
 */
export class Frustum implements FrustumLike {
  //////// Constants

  /** Default epsilon for approximate floating-point comparisons. */
  static readonly EPSILON = EPSILON;
  /** Number of scalar components written by `toArray()` / read by `fromArray()`. */
  static readonly STRIDE = 24;

  /** Frozen unit cube frustum spanning `[-1, 1]^3` with outward-pointing unit normals. */
  static readonly UNIT: ReadonlyFrustum = /* @__PURE__ */ (() => {
    const f = new Frustum(
      new Plane({ x: -1, y: 0, z: 0 }, -1),
      new Plane({ x: 1, y: 0, z: 0 }, -1),
      new Plane({ x: 0, y: -1, z: 0 }, -1),
      new Plane({ x: 0, y: 1, z: 0 }, -1),
      new Plane({ x: 0, y: 0, z: 1 }, -1),
      new Plane({ x: 0, y: 0, z: -1 }, -1),
    );
    Object.freeze(f.left.normal);
    Object.freeze(f.left);
    Object.freeze(f.right.normal);
    Object.freeze(f.right);
    Object.freeze(f.bottom.normal);
    Object.freeze(f.bottom);
    Object.freeze(f.top.normal);
    Object.freeze(f.top);
    Object.freeze(f.near.normal);
    Object.freeze(f.near);
    Object.freeze(f.far.normal);
    Object.freeze(f.far);
    return Object.freeze(f);
  })();

  //////// Properties

  readonly left: Plane;
  readonly right: Plane;
  readonly bottom: Plane;
  readonly top: Plane;
  readonly near: Plane;
  readonly far: Plane;

  //////// Constructor

  /**
   * Creates a new 3D frustum from 6 planes (`left`, `right`, `bottom`, `top`, `near`, `far`).
   * Unspecified planes default to the `[-1, 1]^3` unit cube planes with outward normals.
   */
  constructor(
    left?: ReadonlyPlane,
    right?: ReadonlyPlane,
    bottom?: ReadonlyPlane,
    top?: ReadonlyPlane,
    near?: ReadonlyPlane,
    far?: ReadonlyPlane,
  ) {
    this.left = left ? new Plane(left.normal, left.constant) : new Plane({ x: -1, y: 0, z: 0 }, -1);
    this.right = right
      ? new Plane(right.normal, right.constant)
      : new Plane({ x: 1, y: 0, z: 0 }, -1);
    this.bottom = bottom
      ? new Plane(bottom.normal, bottom.constant)
      : new Plane({ x: 0, y: -1, z: 0 }, -1);
    this.top = top ? new Plane(top.normal, top.constant) : new Plane({ x: 0, y: 1, z: 0 }, -1);
    this.near = near ? new Plane(near.normal, near.constant) : new Plane({ x: 0, y: 0, z: 1 }, -1);
    this.far = far ? new Plane(far.normal, far.constant) : new Plane({ x: 0, y: 0, z: -1 }, -1);
  }

  //////// Public methods

  /** Sets all 6 planes. */
  set(
    left: ReadonlyPlane,
    right: ReadonlyPlane,
    bottom: ReadonlyPlane,
    top: ReadonlyPlane,
    near: ReadonlyPlane,
    far: ReadonlyPlane,
  ): this {
    this.left.copy(left);
    this.right.copy(right);
    this.bottom.copy(bottom);
    this.top.copy(top);
    this.near.copy(near);
    this.far.copy(far);
    return this;
  }

  /** Copies all 6 planes from `f`. */
  copy(f: ReadonlyFrustum): this {
    this.left.copy(f.left);
    this.right.copy(f.right);
    this.bottom.copy(f.bottom);
    this.top.copy(f.top);
    this.near.copy(f.near);
    this.far.copy(f.far);
    return this;
  }

  /** Returns a new `Frustum` with copies of all 6 planes. */
  clone(): Frustum {
    return new Frustum(this.left, this.right, this.bottom, this.top, this.near, this.far);
  }

  /** Returns the 6 planes as a tuple `[left, right, bottom, top, near, far]`. */
  getPlanes(): [Plane, Plane, Plane, Plane, Plane, Plane] {
    return [this.left, this.right, this.bottom, this.top, this.near, this.far];
  }

  /** Normalizes all 6 planes to unit-length normals. */
  normalize(): this {
    this.left.normalize();
    this.right.normalize();
    this.bottom.normalize();
    this.top.normalize();
    this.near.normalize();
    this.far.normalize();
    return this;
  }

  /**
   * Reads 24 numbers (`[nx, ny, nz, c]` × 6 in order `left, right, bottom, top, near, far`)
   * from an interleaved array/TypedArray starting at `offset`.
   */
  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.left.fromArray(array, offset);
    this.right.fromArray(array, offset + 4);
    this.bottom.fromArray(array, offset + 8);
    this.top.fromArray(array, offset + 12);
    this.near.fromArray(array, offset + 16);
    this.far.fromArray(array, offset + 20);
    return this;
  }

  /**
   * Reads the 6 frustum planes from per-plane SoA buffers (`[nx, ny, nz, constant]` at `index * 4`).
   */
  fromSoA(
    lefts: ArrayLike<number>,
    rights: ArrayLike<number>,
    bottoms: ArrayLike<number>,
    tops: ArrayLike<number>,
    nears: ArrayLike<number>,
    fars: ArrayLike<number>,
    index: number,
  ): this {
    const o = index * 4;
    this.left.fromArray(lefts, o);
    this.right.fromArray(rights, o);
    this.bottom.fromArray(bottoms, o);
    this.top.fromArray(tops, o);
    this.near.fromArray(nears, o);
    this.far.fromArray(fars, o);
    return this;
  }

  /**
   * Writes the 6 frustum planes into per-plane SoA buffers (`[nx, ny, nz, constant]` at `index * 4`).
   */
  toSoA(
    lefts: MutableArrayLike<number>,
    rights: MutableArrayLike<number>,
    bottoms: MutableArrayLike<number>,
    tops: MutableArrayLike<number>,
    nears: MutableArrayLike<number>,
    fars: MutableArrayLike<number>,
    index: number,
  ): this {
    const o = index * 4;
    this.left.toArray(lefts, o);
    this.right.toArray(rights, o);
    this.bottom.toArray(bottoms, o);
    this.top.toArray(tops, o);
    this.near.toArray(nears, o);
    this.far.toArray(fars, o);
    return this;
  }

  /**
   * Writes 24 numbers (`[nx, ny, nz, c]` × 6 in order `left, right, bottom, top, near, far`)
   * into `out` starting at `offset`, or returns a new 24-element array.
   */
  toArray(): number[];
  toArray<T extends MutableArrayLike<number>>(out: T, offset?: number): T;
  toArray(out?: MutableArrayLike<number>, offset = 0): MutableArrayLike<number> {
    if (out === undefined) {
      return [
        ...this.left.toArray(),
        ...this.right.toArray(),
        ...this.bottom.toArray(),
        ...this.top.toArray(),
        ...this.near.toArray(),
        ...this.far.toArray(),
      ];
    }
    this.left.toArray(out, offset);
    this.right.toArray(out, offset + 4);
    this.bottom.toArray(out, offset + 8);
    this.top.toArray(out, offset + 12);
    this.near.toArray(out, offset + 16);
    this.far.toArray(out, offset + 20);
    return out;
  }

  //////// Projection matrix extraction

  /**
   * Extracts the 6 outward-facing unit planes from a view-projection (or projection) matrix `m`
   * using OpenGL/WebGL clip-space depth `z in [-1, 1]` (Gribb-Hartmann method).
   */
  fromMat4(m: ReadonlyMat4): this {
    setNormalizedPlane(this.left, -m.m00 - m.m30, -m.m01 - m.m31, -m.m02 - m.m32, -m.m03 - m.m33);
    setNormalizedPlane(this.right, m.m00 - m.m30, m.m01 - m.m31, m.m02 - m.m32, m.m03 - m.m33);
    setNormalizedPlane(this.bottom, -m.m10 - m.m30, -m.m11 - m.m31, -m.m12 - m.m32, -m.m13 - m.m33);
    setNormalizedPlane(this.top, m.m10 - m.m30, m.m11 - m.m31, m.m12 - m.m32, m.m13 - m.m33);
    setNormalizedPlane(this.near, -m.m20 - m.m30, -m.m21 - m.m31, -m.m22 - m.m32, -m.m23 - m.m33);
    setNormalizedPlane(this.far, m.m20 - m.m30, m.m21 - m.m31, m.m22 - m.m32, m.m23 - m.m33);
    return this;
  }

  /**
   * Extracts the 6 outward-facing unit planes from a view-projection (or projection) matrix `m`
   * using WebGPU/Vulkan/DirectX clip-space depth `z in [0, 1]` (Gribb-Hartmann method).
   */
  fromMat4ZO(m: ReadonlyMat4): this {
    setNormalizedPlane(this.left, -m.m00 - m.m30, -m.m01 - m.m31, -m.m02 - m.m32, -m.m03 - m.m33);
    setNormalizedPlane(this.right, m.m00 - m.m30, m.m01 - m.m31, m.m02 - m.m32, m.m03 - m.m33);
    setNormalizedPlane(this.bottom, -m.m10 - m.m30, -m.m11 - m.m31, -m.m12 - m.m32, -m.m13 - m.m33);
    setNormalizedPlane(this.top, m.m10 - m.m30, m.m11 - m.m31, m.m12 - m.m32, m.m13 - m.m33);
    setNormalizedPlane(this.near, -m.m20, -m.m21, -m.m22, -m.m23);
    setNormalizedPlane(this.far, m.m20 - m.m30, m.m21 - m.m31, m.m22 - m.m32, m.m23 - m.m33);
    return this;
  }

  /**
   * Extracts the 6 outward-facing unit planes from a view-projection (or projection) matrix `m`
   * using reversed-Z clip-space depth `z in [0, 1]` (`near -> 1`, `far -> 0`, Gribb-Hartmann method).
   */
  fromMat4ReversedZO(m: ReadonlyMat4): this {
    setNormalizedPlane(this.left, -m.m00 - m.m30, -m.m01 - m.m31, -m.m02 - m.m32, -m.m03 - m.m33);
    setNormalizedPlane(this.right, m.m00 - m.m30, m.m01 - m.m31, m.m02 - m.m32, m.m03 - m.m33);
    setNormalizedPlane(this.bottom, -m.m10 - m.m30, -m.m11 - m.m31, -m.m12 - m.m32, -m.m13 - m.m33);
    setNormalizedPlane(this.top, m.m10 - m.m30, m.m11 - m.m31, m.m12 - m.m32, m.m13 - m.m33);
    setNormalizedPlane(this.near, m.m20 - m.m30, m.m21 - m.m31, m.m22 - m.m32, m.m23 - m.m33);
    setNormalizedPlane(this.far, -m.m20, -m.m21, -m.m22, -m.m23);
    return this;
  }

  /** Returns `true` if this frustum has an infinite far plane (`far.normal = (0,0,0), far.constant = -Infinity`). */
  hasInfiniteFar(): boolean {
    return Frustum.hasInfiniteFar(this);
  }

  //////// Derived geometry & transforms

  /**
   * Computes the 8 corners of this frustum via triple-plane intersections in order:
   * `[nearBL, nearBR, nearTR, nearTL, farBL, farBR, farTR, farTL]`.
   *
   * When `hasInfiniteFar()` is `true`, pass a finite `maxFarDistance` (depth beyond the near plane)
   * to cap the 4 far corners on a parallel plane; otherwise far corners project to `±Infinity` along
   * their respective corner rays.
   */
  getCorners(
    maxFarDistance?: number,
    out: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
    ],
  ): [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] {
    return Frustum.getCorners(this, maxFarDistance, out);
  }

  /**
   * Writes the axis-aligned bounding `AABB3D` enclosing all 8 frustum corners into `out`.
   * For infinite-far frustums, pass a finite `maxFarDistance` to cap the far plane depth.
   */
  getBounds(maxFarDistance?: number, out = new AABB3D()): AABB3D {
    return Frustum.getBounds(this, maxFarDistance, out);
  }

  /** Translates all 6 planes by `offset`. */
  translate(offset: ReadonlyVec3): this {
    this.left.translate(offset);
    this.right.translate(offset);
    this.bottom.translate(offset);
    this.top.translate(offset);
    this.near.translate(offset);
    this.far.translate(offset);
    return this;
  }

  /** Transforms all 6 planes by a 3D TRS transform `t`. */
  transformByTransform3D(t: ReadonlyTransform3D): this {
    this.left.transformByTransform3D(t);
    this.right.transformByTransform3D(t);
    this.bottom.transformByTransform3D(t);
    this.top.transformByTransform3D(t);
    this.near.transformByTransform3D(t);
    this.far.transformByTransform3D(t);
    return this;
  }

  /** Transforms all 6 planes by an invertible 3D affine `Mat4` `m`. */
  transformByMat4(m: ReadonlyMat4): this {
    this.left.transformByMat4(m);
    this.right.transformByMat4(m);
    this.bottom.transformByMat4(m);
    this.top.transformByMat4(m);
    this.near.transformByMat4(m);
    this.far.transformByMat4(m);
    return this;
  }

  //////// Spatial queries

  /**
   * Returns the maximum signed distance across all 6 outward-facing planes to `p`:
   * negative inside, `0` on the boundary, positive outside.
   * (Exact signed distance inside the frustum; conservative lower bound outside near corners/edges.)
   */
  signedDistanceToPoint(p: ReadonlyVec3): number {
    return Frustum.signedDistanceToPoint(this, p);
  }

  /** Returns the unsigned Euclidean distance from this frustum to `p` (`0` inside). */
  distanceToPoint(p: ReadonlyVec3): number {
    return Frustum.distanceToPoint(this, p);
  }

  /** Returns the squared Euclidean distance from this frustum to `p` (`0` inside). */
  distanceToPointSq(p: ReadonlyVec3): number {
    return Frustum.distanceToPointSq(this, p);
  }

  /**
   * Writes the farthest corner of this frustum in `direction` (convex support point) into `out`.
   * For infinite-far frustums, pass a finite `maxFarDistance`.
   */
  getSupport(direction: ReadonlyVec3, maxFarDistance?: number, out = new Vec3()): Vec3 {
    return Frustum.getSupport(this, direction, maxFarDistance, out);
  }

  //////// Comparisons & diagnostics

  /** Returns `true` if all 6 planes strictly equal `f`. */
  equals(f: ReadonlyFrustum): boolean {
    return Frustum.equals(this, f);
  }

  /** Returns `true` if all 6 planes are within `epsilon` of `f`. */
  approxEquals(f: ReadonlyFrustum, epsilon = Frustum.EPSILON): boolean {
    return Frustum.approxEquals(this, f, epsilon);
  }

  /** Returns `true` if all 6 planes have finite components. */
  isFinite(): boolean {
    return (
      this.left.isFinite() &&
      this.right.isFinite() &&
      this.bottom.isFinite() &&
      this.top.isFinite() &&
      this.near.isFinite() &&
      this.far.isFinite()
    );
  }

  toString(): string {
    return `Frustum(left=${this.left.toString()}, right=${this.right.toString()}, bottom=${this.bottom.toString()}, top=${this.top.toString()}, near=${this.near.toString()}, far=${this.far.toString()})`;
  }

  //////// Static constructors & operations

  /** Copies `f` into `out`. */
  static from(f: ReadonlyFrustum, out = new Frustum()): Frustum {
    return out.copy(f);
  }

  /** Extracts a frustum from a `Mat4` with NDC `z in [-1, 1]` into `out`. */
  static fromMat4(m: ReadonlyMat4, out = new Frustum()): Frustum {
    return out.fromMat4(m);
  }

  /** Extracts a frustum from a `Mat4` with NDC `z in [0, 1]` into `out`. */
  static fromMat4ZO(m: ReadonlyMat4, out = new Frustum()): Frustum {
    return out.fromMat4ZO(m);
  }

  /** Extracts a frustum from a reversed-Z `Mat4` (`near -> 1`, `far -> 0`) into `out`. */
  static fromMat4ReversedZO(m: ReadonlyMat4, out = new Frustum()): Frustum {
    return out.fromMat4ReversedZO(m);
  }

  /** Returns `true` if `f` has an infinite far plane. */
  static hasInfiniteFar(f: ReadonlyFrustum): boolean {
    return isInfiniteFarPlane(f.far);
  }

  /** Reads 24 numbers from `array` starting at `offset` into `out`. */
  static fromArray(array: ArrayLike<number>, offset = 0, out = new Frustum()): Frustum {
    return out.fromArray(array, offset);
  }

  /**
   * Writes 24 numbers (`[nx, ny, nz, c]` × 6 in order `left, right, bottom, top, near, far`)
   * of `f` into `out` starting at `offset`, or returns a new 24-element array.
   */
  static toArray(f: ReadonlyFrustum): number[];
  static toArray<T extends MutableArrayLike<number>>(
    f: ReadonlyFrustum,
    out: T,
    offset?: number,
  ): T;
  static toArray(
    f: ReadonlyFrustum,
    out?: MutableArrayLike<number>,
    offset = 0,
  ): MutableArrayLike<number> {
    const target: MutableArrayLike<number> = out ?? [];
    Plane.toArray(f.left, target, offset);
    Plane.toArray(f.right, target, offset + 4);
    Plane.toArray(f.bottom, target, offset + 8);
    Plane.toArray(f.top, target, offset + 12);
    Plane.toArray(f.near, target, offset + 16);
    Plane.toArray(f.far, target, offset + 20);
    return target;
  }

  /** Reads the 6 frustum planes from per-plane SoA buffers (`[nx, ny, nz, constant]` at `index * 4`) into `out`. */
  static fromSoA(
    lefts: ArrayLike<number>,
    rights: ArrayLike<number>,
    bottoms: ArrayLike<number>,
    tops: ArrayLike<number>,
    nears: ArrayLike<number>,
    fars: ArrayLike<number>,
    index: number,
    out = new Frustum(),
  ): Frustum {
    return out.fromSoA(lefts, rights, bottoms, tops, nears, fars, index);
  }

  /** Writes the 6 frustum planes of `f` into per-plane SoA buffers (`[nx, ny, nz, constant]` at `index * 4`). */
  static toSoA(
    f: ReadonlyFrustum,
    lefts: MutableArrayLike<number>,
    rights: MutableArrayLike<number>,
    bottoms: MutableArrayLike<number>,
    tops: MutableArrayLike<number>,
    nears: MutableArrayLike<number>,
    fars: MutableArrayLike<number>,
    index: number,
  ): void {
    const o = index * 4;
    lefts[o] = f.left.normal.x;
    lefts[o + 1] = f.left.normal.y;
    lefts[o + 2] = f.left.normal.z;
    lefts[o + 3] = f.left.constant;
    rights[o] = f.right.normal.x;
    rights[o + 1] = f.right.normal.y;
    rights[o + 2] = f.right.normal.z;
    rights[o + 3] = f.right.constant;
    bottoms[o] = f.bottom.normal.x;
    bottoms[o + 1] = f.bottom.normal.y;
    bottoms[o + 2] = f.bottom.normal.z;
    bottoms[o + 3] = f.bottom.constant;
    tops[o] = f.top.normal.x;
    tops[o + 1] = f.top.normal.y;
    tops[o + 2] = f.top.normal.z;
    tops[o + 3] = f.top.constant;
    nears[o] = f.near.normal.x;
    nears[o + 1] = f.near.normal.y;
    nears[o + 2] = f.near.normal.z;
    nears[o + 3] = f.near.constant;
    fars[o] = f.far.normal.x;
    fars[o + 1] = f.far.normal.y;
    fars[o + 2] = f.far.normal.z;
    fars[o + 3] = f.far.constant;
  }

  /** Translates `f` by `offset` into `out`. */
  static translate(f: ReadonlyFrustum, offset: ReadonlyVec3, out = new Frustum()): Frustum {
    return out.copy(f).translate(offset);
  }

  /** Transforms `f` by `Transform3D` `t` into `out`. */
  static transformByTransform3D(
    f: ReadonlyFrustum,
    t: ReadonlyTransform3D,
    out = new Frustum(),
  ): Frustum {
    return out.copy(f).transformByTransform3D(t);
  }

  /** Transforms `f` by `Mat4` `m` into `out`. */
  static transformByMat4(f: ReadonlyFrustum, m: ReadonlyMat4, out = new Frustum()): Frustum {
    return out.copy(f).transformByMat4(m);
  }

  /**
   * Computes the 8 corners of `f` into `out`.
   * For infinite-far frustums, pass a finite `maxFarDistance` (depth beyond the near plane)
   * to cap far corners on a parallel plane; otherwise far corners project to `±Infinity`.
   */
  static getCorners(
    f: ReadonlyFrustum,
    maxFarDistance?: number,
    out: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
    ],
  ): [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] {
    intersectThreePlanes(f.left, f.bottom, f.near, out[0]);
    intersectThreePlanes(f.right, f.bottom, f.near, out[1]);
    intersectThreePlanes(f.right, f.top, f.near, out[2]);
    intersectThreePlanes(f.left, f.top, f.near, out[3]);

    if (isInfiniteFarPlane(f.far)) {
      if (maxFarDistance !== undefined && Number.isFinite(maxFarDistance)) {
        scratchCapPlane.normal.set(-f.near.normal.x, -f.near.normal.y, -f.near.normal.z);
        scratchCapPlane.constant = -f.near.constant - maxFarDistance;
        intersectThreePlanes(f.left, f.bottom, scratchCapPlane, out[4]);
        intersectThreePlanes(f.right, f.bottom, scratchCapPlane, out[5]);
        intersectThreePlanes(f.right, f.top, scratchCapPlane, out[6]);
        intersectThreePlanes(f.left, f.top, scratchCapPlane, out[7]);
      } else {
        projectInfiniteCorner(f.left, f.bottom, f.near, out[0], out[4]);
        projectInfiniteCorner(f.right, f.bottom, f.near, out[1], out[5]);
        projectInfiniteCorner(f.right, f.top, f.near, out[2], out[6]);
        projectInfiniteCorner(f.left, f.top, f.near, out[3], out[7]);
      }
    } else {
      intersectThreePlanes(f.left, f.bottom, f.far, out[4]);
      intersectThreePlanes(f.right, f.bottom, f.far, out[5]);
      intersectThreePlanes(f.right, f.top, f.far, out[6]);
      intersectThreePlanes(f.left, f.top, f.far, out[7]);
    }
    return out;
  }

  /**
   * Writes the axis-aligned bounding `AABB3D` of `f`'s 8 corners into `out`.
   * For infinite-far frustums, pass a finite `maxFarDistance` to cap the far plane depth.
   */
  static getBounds(f: ReadonlyFrustum, maxFarDistance?: number, out = new AABB3D()): AABB3D {
    out.makeEmpty();
    const near = f.near;
    const nnx = near.normal.x;
    const nny = near.normal.y;
    const nnz = near.normal.z;
    const nc = near.constant;

    expandBoxByThreePlanes(f.left, f.bottom, nnx, nny, nnz, nc, out);
    expandBoxByThreePlanes(f.right, f.bottom, nnx, nny, nnz, nc, out);
    expandBoxByThreePlanes(f.right, f.top, nnx, nny, nnz, nc, out);
    expandBoxByThreePlanes(f.left, f.top, nnx, nny, nnz, nc, out);

    if (isInfiniteFarPlane(f.far)) {
      if (maxFarDistance !== undefined && Number.isFinite(maxFarDistance)) {
        const cnx = -nnx;
        const cny = -nny;
        const cnz = -nnz;
        const cc = -nc - maxFarDistance;
        expandBoxByThreePlanes(f.left, f.bottom, cnx, cny, cnz, cc, out);
        expandBoxByThreePlanes(f.right, f.bottom, cnx, cny, cnz, cc, out);
        expandBoxByThreePlanes(f.right, f.top, cnx, cny, cnz, cc, out);
        expandBoxByThreePlanes(f.left, f.top, cnx, cny, cnz, cc, out);
      } else {
        expandBoxByInfiniteCorner(f.left, f.bottom, near, out);
        expandBoxByInfiniteCorner(f.right, f.bottom, near, out);
        expandBoxByInfiniteCorner(f.right, f.top, near, out);
        expandBoxByInfiniteCorner(f.left, f.top, near, out);
      }
    } else {
      const far = f.far;
      const fnx = far.normal.x;
      const fny = far.normal.y;
      const fnz = far.normal.z;
      const fc = far.constant;
      expandBoxByThreePlanes(f.left, f.bottom, fnx, fny, fnz, fc, out);
      expandBoxByThreePlanes(f.right, f.bottom, fnx, fny, fnz, fc, out);
      expandBoxByThreePlanes(f.right, f.top, fnx, fny, fnz, fc, out);
      expandBoxByThreePlanes(f.left, f.top, fnx, fny, fnz, fc, out);
    }
    return out;
  }

  /** Returns the maximum signed plane distance across all 6 outward planes of `f` to `p`. */
  static signedDistanceToPoint(f: ReadonlyFrustum, p: ReadonlyVec3): number {
    return Math.max(
      Plane.signedDistanceToPoint(f.left, p),
      Plane.signedDistanceToPoint(f.right, p),
      Plane.signedDistanceToPoint(f.bottom, p),
      Plane.signedDistanceToPoint(f.top, p),
      Plane.signedDistanceToPoint(f.near, p),
      Plane.signedDistanceToPoint(f.far, p),
    );
  }

  /** Returns the unsigned Euclidean distance from `f` to `p` (`0` inside). */
  static distanceToPoint(f: ReadonlyFrustum, p: ReadonlyVec3): number {
    return Math.sqrt(Frustum.distanceToPointSq(f, p));
  }

  /** Returns the squared Euclidean distance from `f` to `p` (`0` inside). */
  static distanceToPointSq(f: ReadonlyFrustum, p: ReadonlyVec3): number {
    const dL = Plane.signedDistanceToPoint(f.left, p);
    const dR = Plane.signedDistanceToPoint(f.right, p);
    const dB = Plane.signedDistanceToPoint(f.bottom, p);
    const dT = Plane.signedDistanceToPoint(f.top, p);
    const dN = Plane.signedDistanceToPoint(f.near, p);
    const dF = Plane.signedDistanceToPoint(f.far, p);

    if (dL <= 0 && dR <= 0 && dB <= 0 && dT <= 0 && dN <= 0 && dF <= 0) {
      return 0;
    }

    const px = p.x;
    const py = p.y;
    const pz = p.z;
    const infFar = isInfiniteFarPlane(f.far);

    if (infFar) {
      // Compute the 4 near corners first to get an exact upper bound on the closest point depth.
      intersectThreePlanes(f.left, f.bottom, f.near, scratchCorners[0]);
      const d0 = Math.hypot(
        px - scratchCorners[0].x,
        py - scratchCorners[0].y,
        pz - scratchCorners[0].z,
      );
      const capDepth = Math.max(1, Math.max(0, -dN) + d0 + 1);
      Frustum.getCorners(f, capDepth, scratchCorners);
    } else {
      Frustum.getCorners(f, undefined, scratchCorners);
    }

    const c0 = scratchCorners[0];
    const c1 = scratchCorners[1];
    const c2 = scratchCorners[2];
    const c3 = scratchCorners[3];
    const c4 = scratchCorners[4];
    const c5 = scratchCorners[5];
    const c6 = scratchCorners[6];
    const c7 = scratchCorners[7];

    let minDistSq = Number.POSITIVE_INFINITY;
    if (dN > 0) {
      const d = pointQuadDistanceSq(px, py, pz, c0, c1, c2, c3);
      if (d < minDistSq) minDistSq = d;
    }
    if (!infFar && dF > 0) {
      const d = pointQuadDistanceSq(px, py, pz, c4, c5, c6, c7);
      if (d < minDistSq) minDistSq = d;
    }
    if (dL > 0) {
      const d = pointQuadDistanceSq(px, py, pz, c0, c3, c7, c4);
      if (d < minDistSq) minDistSq = d;
    }
    if (dR > 0) {
      const d = pointQuadDistanceSq(px, py, pz, c1, c2, c6, c5);
      if (d < minDistSq) minDistSq = d;
    }
    if (dB > 0) {
      const d = pointQuadDistanceSq(px, py, pz, c0, c1, c5, c4);
      if (d < minDistSq) minDistSq = d;
    }
    if (dT > 0) {
      const d = pointQuadDistanceSq(px, py, pz, c3, c2, c6, c7);
      if (d < minDistSq) minDistSq = d;
    }
    return minDistSq;
  }

  /**
   * Writes the farthest corner of `f` in `direction` (convex support point) into `out`.
   * For infinite-far frustums, pass a finite `maxFarDistance`.
   */
  static getSupport(
    f: ReadonlyFrustum,
    direction: ReadonlyVec3,
    maxFarDistance?: number,
    out = new Vec3(),
  ): Vec3 {
    const dx = direction.x;
    const dy = direction.y;
    const dz = direction.z;
    const corners = Frustum.getCorners(f, maxFarDistance, scratchCorners);
    let bestIdx = 0;
    let bestDot = corners[0].x * dx + corners[0].y * dy + corners[0].z * dz;
    for (let i = 1; i < 8; i++) {
      const c = corners[i];
      const d = c.x * dx + c.y * dy + c.z * dz;
      if (d > bestDot) {
        bestDot = d;
        bestIdx = i;
      }
    }
    const best = corners[bestIdx];
    return out.set(best.x, best.y, best.z);
  }

  /** Returns `true` if `a` strictly equals `b`. */
  static equals(a: ReadonlyFrustum, b: ReadonlyFrustum): boolean {
    return (
      Plane.equals(a.left, b.left) &&
      Plane.equals(a.right, b.right) &&
      Plane.equals(a.bottom, b.bottom) &&
      Plane.equals(a.top, b.top) &&
      Plane.equals(a.near, b.near) &&
      Plane.equals(a.far, b.far)
    );
  }

  /** Returns `true` if all 6 planes of `a` and `b` are within `epsilon`. */
  static approxEquals(a: ReadonlyFrustum, b: ReadonlyFrustum, epsilon = Frustum.EPSILON): boolean {
    return (
      Plane.approxEquals(a.left, b.left, epsilon) &&
      Plane.approxEquals(a.right, b.right, epsilon) &&
      Plane.approxEquals(a.bottom, b.bottom, epsilon) &&
      Plane.approxEquals(a.top, b.top, epsilon) &&
      Plane.approxEquals(a.near, b.near, epsilon) &&
      Plane.approxEquals(a.far, b.far, epsilon)
    );
  }
}
