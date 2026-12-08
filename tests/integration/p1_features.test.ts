import { describe, expect, it } from "vitest";

import { Intersect3D } from "../../src/intersection/index.js";
import { AABB2D } from "../../src/geometry/2d/AABB2D.js";
import { Capsule2D } from "../../src/geometry/2d/Capsule2D.js";
import { Circle } from "../../src/geometry/2d/Circle.js";
import { Ellipse } from "../../src/geometry/2d/Ellipse.js";
import { OBB2D } from "../../src/geometry/2d/OBB2D.js";
import { OrientedCapsule2D } from "../../src/geometry/2d/OrientedCapsule2D.js";
import { Polygon } from "../../src/geometry/2d/Polygon.js";
import { Segment2D } from "../../src/geometry/2d/Segment2D.js";
import { Triangle2D } from "../../src/geometry/2d/Triangle2D.js";
import { AABB3D } from "../../src/geometry/3d/AABB3D.js";
import { Capsule3D } from "../../src/geometry/3d/Capsule3D.js";
import { Cone } from "../../src/geometry/3d/Cone.js";
import { Cylinder } from "../../src/geometry/3d/Cylinder.js";
import { Frustum } from "../../src/geometry/3d/Frustum.js";
import { OBB3D } from "../../src/geometry/3d/OBB3D.js";
import { OrientedCapsule3D } from "../../src/geometry/3d/OrientedCapsule3D.js";
import { Segment3D } from "../../src/geometry/3d/Segment3D.js";
import { Sphere } from "../../src/geometry/3d/Sphere.js";
import { Triangle3D } from "../../src/geometry/3d/Triangle3D.js";
import { Mat2 } from "../../src/linear/Mat2.js";
import { Mat3 } from "../../src/linear/Mat3.js";
import { Mat4 } from "../../src/linear/Mat4.js";
import { Quat } from "../../src/linear/Quat.js";
import { Vec2 } from "../../src/linear/Vec2.js";
import { Vec3 } from "../../src/linear/Vec3.js";
import { Vec4 } from "../../src/linear/Vec4.js";

describe("P1 WebGPU/WebGL, Rigid-Body Math, Support Functions & Intersect3D Pairs", () => {
  describe("Vec2 & Vec3 P1 primitives", () => {
    it("supports normalizeAndGetLength and 2D scalar cross products on Vec2", () => {
      const v = new Vec2(3, 4);
      expect(v.normalizeAndGetLength()).toBeCloseTo(5, 10);
      expect(v.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);

      const z = new Vec2(0, 0);
      expect(z.normalizeAndGetLength()).toBe(0);
      expect(z.equals(Vec2.ZERO)).toBe(true);

      const r = new Vec2(2, 3);
      // ω × r = (-ω*ry, ω*rx)
      expect(Vec2.scalarCross(5, r).equals({ x: -15, y: 10 })).toBe(true);
      // r × ω = (ry*ω, -rx*ω)
      expect(Vec2.crossScalar(r, 5).equals({ x: 15, y: -10 })).toBe(true);
      // Aliasing out === a
      const alias = new Vec2(2, 3);
      Vec2.scalarCross(5, alias, alias);
      expect(alias.equals({ x: -15, y: 10 })).toBe(true);
      alias.set(2, 3).crossScalar(5);
      expect(alias.equals({ x: 15, y: -10 })).toBe(true);
    });

    it("supports Vec3 normalizeAndGetLength, toPaddedArray, tripleProduct, and Duff orthonormalBasis", () => {
      const v = new Vec3(2, 3, 6);
      expect(v.normalizeAndGetLength()).toBeCloseTo(7, 10);
      expect(v.length()).toBeCloseTo(1, 10);
      expect(new Vec3(0, 0, 0).normalizeAndGetLength()).toBe(0);

      // 16-byte WGSL / std140 padded export
      expect(new Vec3(1, 2, 3).toPaddedArray()).toEqual([1, 2, 3, 0]);
      const buf = new Float32Array(8);
      new Vec3(4, 5, 6).toPaddedArray(buf, 4, 1);
      expect(Array.from(buf)).toEqual([0, 0, 0, 0, 4, 5, 6, 1]);

      // tripleProduct (a × b) × c
      const a = new Vec3(1, 2, 3);
      const b = new Vec3(-2, 4, 1);
      const c = new Vec3(3, -1, 2);
      const expected = Vec3.cross(Vec3.cross(a, b), c);
      expect(Vec3.tripleProduct(a, b, c).approxEquals(expected)).toBe(true);

      // orthonormalBasis across all cardinal axes (including -Z singularity) and arbitrary normals
      const testNormals = [
        new Vec3(0, 0, 1),
        new Vec3(0, 0, -1),
        new Vec3(1, 0, 0),
        new Vec3(-1, 0, 0),
        new Vec3(0, 1, 0),
        new Vec3(0, -1, 0),
        new Vec3(1, 2, -3),
        new Vec3(-4, 0.001, -0.001),
      ];
      const t1 = new Vec3();
      const t2 = new Vec3();
      for (const n of testNormals) {
        Vec3.orthonormalBasis(n, t1, t2);
        const unitN = Vec3.normalize(n);
        expect(t1.length()).toBeCloseTo(1, 10);
        expect(t2.length()).toBeCloseTo(1, 10);
        expect(t1.dot(unitN)).toBeCloseTo(0, 10);
        expect(t2.dot(unitN)).toBeCloseTo(0, 10);
        expect(t1.dot(t2)).toBeCloseTo(0, 10);
        expect(Vec3.cross(t1, t2).approxEquals(unitN, 1e-10)).toBe(true);
      }
    });
  });

  describe("Mat2, Mat3, Mat4 WebGPU/std140 & rigid-body methods", () => {
    it("supports tryInvert without corrupting singular matrices on Mat2, Mat3, Mat4", () => {
      const s2 = new Mat2(1, 2, 2, 4);
      expect(s2.tryInvert()).toBe(false);
      expect(s2.equals(new Mat2(1, 2, 2, 4))).toBe(true);
      const inv2 = new Mat2(1, 2, 3, 4);
      expect(inv2.tryInvert()).toBe(true);
      expect(Mat2.mul(new Mat2(1, 2, 3, 4), inv2).isIdentity(1e-10)).toBe(true);

      const s3 = new Mat3(1, 2, 3, 2, 4, 6, 3, 6, 9);
      expect(s3.tryInvert()).toBe(false);
      expect(s3.m00).toBe(1);

      const s4 = new Mat4().zero();
      expect(s4.tryInvert()).toBe(false);
      expect(s4.tryInvertAffine()).toBe(false);
    });

    it("supports Mat3 WGSL/std140 padded array, fromMat4, normalFromMat4, fromQuat, skew, outer, orthonormalize, mulTranspose, solve", () => {
      const m = new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9);
      const padded = m.toPaddedArray();
      expect(padded).toEqual([1, 2, 3, 0, 4, 5, 6, 0, 7, 8, 9, 0]);
      const f32 = new Float32Array(16);
      m.toPaddedArray(f32, 4);
      expect(Mat3.fromPaddedArray(f32, 4).equals(m)).toBe(true);

      // normalFromMat4: preserves perpendicularity of normals to tangents under non-uniform scale + rotation + shear
      const model = Mat4.fromTRS(
        new Vec3(5, -3, 2),
        Quat.fromAxisAngle(new Vec3(1, 2, 3).normalize(), 0.7),
        new Vec3(2, 0.5, 4),
      );
      model.m01 += 0.3; // add shear
      const normalMat = Mat3.normalFromMat4(model);
      const nLocal = new Vec3(0, 1, 0);
      const tLocal = new Vec3(1, 0, 0);
      const nWorld = normalMat.transformVec3(nLocal);
      const tWorld = model.transformDirection(tLocal);
      expect(nWorld.dot(tWorld)).toBeCloseTo(0, 10);

      // Singular scale-0 falls back to identity (no NaN)
      expect(Mat3.normalFromMat4(Mat4.fromScaling(0, 0, 0)).isIdentity()).toBe(true);

      // fromMat4 & fromQuat
      const q = Quat.fromAxisAngle(new Vec3(0, 1, 0), Math.PI / 3);
      expect(Mat3.fromQuat(q).approxEquals(q.toMat3())).toBe(true);
      expect(Mat3.fromMat4(Mat4.fromQuat(q)).approxEquals(q.toMat3())).toBe(true);

      // fromSkewSymmetric: [v]_x * u === v × u
      const v = new Vec3(2, -3, 5);
      const u = new Vec3(-1, 4, 2);
      expect(Mat3.fromSkewSymmetric(v).transformVec3(u).approxEquals(Vec3.cross(v, u))).toBe(true);

      // outerProduct: (a * b^T) * u === a * (b · u)
      const outer = Mat3.outerProduct(v, u);
      const w = new Vec3(3, 1, -2);
      expect(outer.transformVec3(w).approxEquals(Vec3.scale(v, u.dot(w)))).toBe(true);

      // orthonormalize
      const drifted = Mat3.fromQuat(q);
      drifted.m00 += 0.05;
      drifted.m11 -= 0.04;
      drifted.m02 += 0.03;
      drifted.orthonormalize();
      expect(drifted.determinant()).toBeCloseTo(1, 10);
      expect(Mat3.mulTranspose(drifted, drifted).isIdentity(1e-10)).toBe(true);

      // World inertia tensor R * I_local * R^T via mulTranspose + transformVec3Transpose
      const R = Mat3.fromQuat(q);
      const ILocal = Mat3.fromScaling(2, 3, 5);
      const IWorld = Mat3.mul(R, ILocal).mulTranspose(R);
      const expectedIWorld = Mat3.mul(Mat3.mul(R, ILocal), Mat3.transpose(R));
      expect(IWorld.approxEquals(expectedIWorld, 1e-10)).toBe(true);
      expect(R.transformVec3Transpose(R.transformVec3(u)).approxEquals(u, 1e-10)).toBe(true);

      // solve(b, out)
      const A = new Mat3(2, 1, 0, 1, 3, 1, 0, 1, 2);
      const xTrue = new Vec3(3, -1, 4);
      const rhs = A.transformVec3(xTrue);
      const xSolved = A.solve(rhs);
      expect(xSolved).not.toBeNull();
      expect(xSolved!.approxEquals(xTrue, 1e-10)).toBe(true);
      // Aliasing out === rhs
      const rhsAlias = rhs.clone();
      expect(A.solve(rhsAlias, rhsAlias)!.approxEquals(xTrue, 1e-10)).toBe(true);
      // Singular returns null and leaves out untouched
      const keep = new Vec3(9, 8, 7);
      expect(new Mat3().zero().solve(rhs, keep)).toBeNull();
      expect(keep.equals({ x: 9, y: 8, z: 7 })).toBe(true);
    });

    it("supports Mat4 frustum*, fromQuat, fromTRS, decompose, targetTo, invertRigid, invertAffine, transformPointAffine", () => {
      // Symmetric frustum matches perspective*
      const fov = Math.PI / 3;
      const aspect = 1.5;
      const near = 0.5;
      const far = 50;
      const top = near * Math.tan(fov * 0.5);
      const right = top * aspect;
      expect(
        Mat4.frustum(-right, right, -top, top, near, far).approxEquals(
          Mat4.perspective(fov, aspect, near, far),
        ),
      ).toBe(true);
      expect(
        Mat4.frustumZO(-right, right, -top, top, near, far).approxEquals(
          Mat4.perspectiveZO(fov, aspect, near, far),
        ),
      ).toBe(true);
      expect(
        Mat4.frustumReversedZO(-right, right, -top, top, near, far).approxEquals(
          Mat4.perspectiveReversedZO(fov, aspect, near, far),
        ),
      ).toBe(true);

      // Asymmetric off-axis frustumReversedZO with infinite far
      const asym = Mat4.frustumReversedZO(-0.2, 0.8, -0.3, 0.5, 1, Number.POSITIVE_INFINITY);
      const nearBL = asym.transformVec4(new Vec4(-0.2, -0.3, -1, 1));
      const nearTR = asym.transformVec4(new Vec4(0.8, 0.5, -1, 1));
      expect(nearBL.x / nearBL.w).toBeCloseTo(-1, 6);
      expect(nearBL.y / nearBL.w).toBeCloseTo(-1, 6);
      expect(nearBL.z / nearBL.w).toBeCloseTo(1, 6);
      expect(nearTR.x / nearTR.w).toBeCloseTo(1, 6);
      expect(nearTR.y / nearTR.w).toBeCloseTo(1, 6);
      expect(nearTR.z / nearTR.w).toBeCloseTo(1, 6);

      // fromTRS + decompose round-trip (including negative reflection scale)
      const pos = new Vec3(3, -4, 5);
      const rot = Quat.fromAxisAngle(new Vec3(1, 1, 0).normalize(), 1.1);
      const scl = new Vec3(-2, 3, 4);
      const trs = Mat4.fromTRS(pos, rot, scl);
      const outPos = new Vec3();
      const outRot = new Quat();
      const outScl = new Vec3();
      expect(trs.decompose(outPos, outRot, outScl)).toBe(true);
      expect(outPos.approxEquals(pos)).toBe(true);
      expect(Mat4.fromTRS(outPos, outRot, outScl).approxEquals(trs, 1e-6)).toBe(true);
      expect(Mat4.fromScaling(0, 1, 1).decompose(outPos, outRot, outScl)).toBe(false);

      // targetTo vs lookAt + invertRigid
      const eye = new Vec3(4, 2, 6);
      const target = new Vec3(0, 1, 0);
      const objMat = Mat4.targetTo(eye, target, Vec3.UP);
      const viewMat = Mat4.lookAt(eye, target, Vec3.UP);
      expect(Mat4.invertRigid(objMat).approxEquals(viewMat, 1e-6)).toBe(true);
      expect(objMat.transformPointAffine(Vec3.ZERO).approxEquals(eye)).toBe(true);
      const fwd = objMat.transformDirection(new Vec3(0, 0, -1));
      expect(fwd.approxEquals(Vec3.sub(target, eye).normalize())).toBe(true);

      // invertAffine & transformPointAffine
      const invAff = Mat4.invertAffine(trs);
      expect(Mat4.mul(trs, invAff).isIdentity(1e-6)).toBe(true);
      const pt = new Vec3(1, -2, 3);
      expect(trs.transformPointAffine(pt).approxEquals(trs.transformPoint(pt))).toBe(true);
    });
  });

  describe("Quat rigid-body primitives", () => {
    it("integrates world-space and local-space angular velocity with exact exponential map", () => {
      // Exact 180-degree spin in a single step (zero linear overshoot)
      const q = new Quat();
      q.integrate(new Vec3(0, Math.PI, 0), 1);
      expect(q.rotationEquals(Quat.fromAxisAngle(Vec3.UNIT_Y, Math.PI))).toBe(true);

      // Small-angle Taylor path matches axis-angle
      const qSmall = new Quat().integrate(new Vec3(0, 1, 0), 1e-5);
      expect(qSmall.rotationEquals(Quat.fromAxisAngle(Vec3.UNIT_Y, 1e-5), 1e-10)).toBe(true);

      // World-space vs local-space differ on a tilted body
      const tilted = Quat.fromAxisAngle(Vec3.UNIT_X, Math.PI / 2);
      const worldSpun = Quat.integrate(tilted, new Vec3(0, Math.PI / 2, 0), 1);
      const localSpun = Quat.integrateLocal(tilted, new Vec3(0, Math.PI / 2, 0), 1);
      const expectedWorld = Quat.mul(Quat.fromAxisAngle(Vec3.UNIT_Y, Math.PI / 2), tilted);
      const expectedLocal = Quat.mul(tilted, Quat.fromAxisAngle(Vec3.UNIT_Y, Math.PI / 2));
      expect(worldSpun.rotationEquals(expectedWorld)).toBe(true);
      expect(localSpun.rotationEquals(expectedLocal)).toBe(true);
      expect(worldSpun.rotationEquals(localSpun)).toBe(false);
    });

    it("supports inverseTransformVec3, canonicalize, and swingTwist decomposition", () => {
      const q = Quat.fromEuler(0.4, 0.8, -0.3);
      const v = new Vec3(2, -5, 3);
      const rotated = q.transformVec3(v);
      expect(q.inverseTransformVec3(rotated).approxEquals(v, 1e-10)).toBe(true);

      const neg = q.clone().negate();
      expect(neg.w).toBeLessThan(0);
      neg.canonicalize();
      expect(neg.w).toBeGreaterThanOrEqual(0);
      expect(neg.rotationEquals(q)).toBe(true);

      // swingTwist: q === swing * twist, twist around Y, swing axis perpendicular to Y
      const swing = new Quat();
      const twist = new Quat();
      q.swingTwist(Vec3.UNIT_Y, swing, twist);
      expect(Quat.mul(swing, twist).rotationEquals(q, 1e-6)).toBe(true);
      expect(swing.y).toBeCloseTo(0, 10);
      expect(twist.x).toBeCloseTo(0, 10);
      expect(twist.z).toBeCloseTo(0, 10);

      // 180-degree swing singularity
      const flipX = Quat.fromAxisAngle(Vec3.UNIT_X, Math.PI);
      flipX.swingTwist(Vec3.UNIT_Y, swing, twist);
      expect(twist.isIdentity(1e-6)).toBe(true);
      expect(swing.rotationEquals(flipX, 1e-6)).toBe(true);
    });
  });

  describe("Convex getSupport across all 2D & 3D shapes", () => {
    it("computes accurate support points on all 9 2D convex shapes (including out === direction)", () => {
      const dir = new Vec2(1, 2);

      expect(
        new AABB2D({ x: -1, y: -2 }, { x: 3, y: 4 }).getSupport(dir).equals({ x: 3, y: 4 }),
      ).toBe(true);
      expect(
        new OBB2D({ x: 1, y: 2 }, { x: 2, y: 1 }, Math.PI / 4)
          .getSupport(new Vec2(1, 1))
          .approxEquals(new OBB2D({ x: 1, y: 2 }, { x: 2, y: 1 }, Math.PI / 4).getCorners()[2]),
      ).toBe(true);
      expect(
        new Circle({ x: 1, y: 2 }, 3)
          .getSupport(new Vec2(3, 4))
          .approxEquals({ x: 1 + 1.8, y: 2 + 2.4 }),
      ).toBe(true);

      // Ellipse support maximizes d · p over boundary
      const ell = new Ellipse({ x: 1, y: -1 }, 4, 2, 0.5);
      const ellSup = ell.getSupport(dir);
      expect(ell.signedDistanceToPoint(ellSup)).toBeCloseTo(0, 6);
      const supDot = ellSup.dot(dir);
      for (let i = 0; i < 32; i++) {
        const a = (i / 32) * Math.PI * 2;
        const c = Math.cos(ell.rotation);
        const s = Math.sin(ell.rotation);
        const lx = Math.cos(a) * ell.radiusX;
        const ly = Math.sin(a) * ell.radiusY;
        const p = new Vec2(ell.center.x + c * lx - s * ly, ell.center.y + s * lx + c * ly);
        expect(supDot).toBeGreaterThanOrEqual(p.dot(dir) - 1e-9);
      }

      expect(
        new Capsule2D({ x: 0, y: 0 }, { x: 0, y: 4 }, 1)
          .getSupport(new Vec2(0, 1))
          .approxEquals({ x: 0, y: 5 }),
      ).toBe(true);
      expect(
        new OrientedCapsule2D({ x: 0, y: 2 }, 2, 1, 0)
          .getSupport(new Vec2(0, -1))
          .approxEquals({ x: 0, y: -1 }),
      ).toBe(true);
      expect(
        new Triangle2D({ x: 0, y: 0 }, { x: 3, y: 1 }, { x: 1, y: 4 })
          .getSupport(new Vec2(0, 1))
          .equals({ x: 1, y: 4 }),
      ).toBe(true);
      expect(
        new Segment2D({ x: -2, y: 0 }, { x: 5, y: 1 })
          .getSupport(new Vec2(1, 0))
          .equals({ x: 5, y: 1 }),
      ).toBe(true);
      expect(
        new Polygon([new Vec2(0, 0), new Vec2(4, 0), new Vec2(2, 3)])
          .getSupport(new Vec2(1, 0))
          .equals({ x: 4, y: 0 }),
      ).toBe(true);

      // Aliasing out === direction
      const aliasDir = new Vec2(3, 4);
      new Circle({ x: 0, y: 0 }, 5).getSupport(aliasDir, aliasDir);
      expect(aliasDir.approxEquals({ x: 3, y: 4 })).toBe(true);
    });

    it("computes accurate support points on all 10 3D convex shapes (including out === direction)", () => {
      expect(
        new AABB3D({ x: -1, y: -2, z: -3 }, { x: 4, y: 5, z: 6 })
          .getSupport(new Vec3(1, -1, 1))
          .equals({ x: 4, y: -2, z: 6 }),
      ).toBe(true);
      expect(
        new OBB3D({ x: 1, y: 2, z: 3 }, { x: 1, y: 2, z: 3 }, Quat.IDENTITY)
          .getSupport(new Vec3(1, 1, 1))
          .approxEquals({ x: 2, y: 4, z: 6 }),
      ).toBe(true);
      expect(
        new Sphere({ x: 1, y: 2, z: 3 }, 5)
          .getSupport(new Vec3(0, 0, -2))
          .approxEquals({ x: 1, y: 2, z: -2 }),
      ).toBe(true);
      expect(
        new Capsule3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 4, z: 0 }, 1)
          .getSupport(new Vec3(0, 1, 0))
          .approxEquals({ x: 0, y: 5, z: 0 }),
      ).toBe(true);
      expect(
        new OrientedCapsule3D({ x: 0, y: 2, z: 0 }, 2, 1, Quat.IDENTITY)
          .getSupport(new Vec3(0, -1, 0))
          .approxEquals({ x: 0, y: -1, z: 0 }),
      ).toBe(true);
      expect(
        new Cylinder({ x: 0, y: 0, z: 0 }, 2, 6)
          .getSupport(new Vec3(1, 1, 0))
          .approxEquals({ x: 2, y: 3, z: 0 }),
      ).toBe(true);
      expect(
        new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 2)
          .getSupport(new Vec3(0, 1, 0))
          .approxEquals({ x: 0, y: 4, z: 0 }),
      ).toBe(true);
      expect(
        new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 2)
          .getSupport(new Vec3(1, -1, 0))
          .approxEquals({ x: 2, y: 0, z: 0 }),
      ).toBe(true);
      expect(
        new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 3, y: 0, z: 0 }, { x: 0, y: 0, z: 5 })
          .getSupport(new Vec3(0, 0, 1))
          .equals({ x: 0, y: 0, z: 5 }),
      ).toBe(true);
      expect(
        new Segment3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -7 })
          .getSupport(new Vec3(0, 0, -1))
          .equals({ x: 0, y: 0, z: -7 }),
      ).toBe(true);
      expect(
        Frustum.getSupport(Frustum.UNIT, new Vec3(1, 1, 1)).approxEquals({ x: 1, y: 1, z: 1 }),
      ).toBe(true);
      expect(
        new Frustum()
          .copy(Frustum.UNIT)
          .getSupport(new Vec3(-1, 1, -1))
          .approxEquals({ x: -1, y: 1, z: -1 }),
      ).toBe(true);

      // Aliasing out === direction
      const aliasDir = new Vec3(0, 3, 4);
      new Sphere({ x: 0, y: 0, z: 0 }, 5).getSupport(aliasDir, aliasDir);
      expect(aliasDir.approxEquals({ x: 0, y: 3, z: 4 })).toBe(true);
    });
  });

  describe("Missing Intersect3D pairs", () => {
    it("tests capsuleIntersectsAABB, capsuleIntersectsTriangle, orientedCapsuleIntersectsTriangle, triangleIntersectsTriangle, and segmentIntersectCapsule", () => {
      const box = new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 });
      const capHitBox = new Capsule3D({ x: 1.5, y: 0, z: 0 }, { x: 1.5, y: 2, z: 0 }, 0.6);
      const capMissBox = new Capsule3D({ x: 2.5, y: 0, z: 0 }, { x: 2.5, y: 2, z: 0 }, 0.6);
      expect(Intersect3D.capsuleIntersectsAABB(capHitBox, box)).toBe(true);
      expect(Intersect3D.capsuleIntersectsAABB(capMissBox, box)).toBe(false);

      const tri = new Triangle3D(
        { x: -2, y: 0, z: -2 },
        { x: 2, y: 0, z: -2 },
        { x: 0, y: 0, z: 2 },
      );
      const capHitTri = new Capsule3D({ x: 0, y: 0.4, z: 0 }, { x: 0, y: 2, z: 0 }, 0.5);
      const capMissTri = new Capsule3D({ x: 0, y: 1.0, z: 0 }, { x: 0, y: 2, z: 0 }, 0.5);
      expect(Intersect3D.capsuleIntersectsTriangle(capHitTri, tri)).toBe(true);
      expect(Intersect3D.capsuleIntersectsTriangle(capMissTri, tri)).toBe(false);

      const ocapHitTri = new OrientedCapsule3D({ x: 0, y: 1.2, z: 0 }, 0.8, 0.5, Quat.IDENTITY);
      const ocapMissTri = new OrientedCapsule3D({ x: 0, y: 1.5, z: 0 }, 0.8, 0.5, Quat.IDENTITY);
      expect(Intersect3D.orientedCapsuleIntersectsTriangle(ocapHitTri, tri)).toBe(true);
      expect(Intersect3D.orientedCapsuleIntersectsTriangle(ocapMissTri, tri)).toBe(false);

      const triCross = new Triangle3D(
        { x: 0, y: -1, z: 0 },
        { x: 0, y: 1, z: 0 },
        { x: 1, y: 0, z: 0 },
      );
      const triFar = new Triangle3D(
        { x: 0, y: 3, z: 0 },
        { x: 1, y: 3, z: 0 },
        { x: 0, y: 3, z: 1 },
      );
      expect(Intersect3D.triangleIntersectsTriangle(tri, triCross)).toBe(true);
      expect(Intersect3D.triangleIntersectsTriangle(tri, triFar)).toBe(false);

      // segmentIntersectCapsule: hit, inside, miss (leaves out untouched)
      const cap = new Capsule3D({ x: 0, y: -1, z: 0 }, { x: 0, y: 1, z: 0 }, 1);
      const hitPt = Intersect3D.segmentIntersectCapsule(
        new Segment3D({ x: -5, y: 0, z: 0 }, { x: 5, y: 0, z: 0 }),
        cap,
      );
      expect(hitPt).not.toBeNull();
      expect(hitPt!.approxEquals({ x: -1, y: 0, z: 0 })).toBe(true);

      const insidePt = Intersect3D.segmentIntersectCapsule(
        new Segment3D({ x: 0, y: 0, z: 0 }, { x: 5, y: 0, z: 0 }),
        cap,
      );
      expect(insidePt).not.toBeNull();
      expect(insidePt!.approxEquals({ x: 0, y: 0, z: 0 })).toBe(true);

      const untouched = new Vec3(9, 8, 7);
      const miss = Intersect3D.segmentIntersectCapsule(
        new Segment3D({ x: -5, y: 0, z: 0 }, { x: -2, y: 0, z: 0 }),
        cap,
        untouched,
      );
      expect(miss).toBeNull();
      expect(untouched.equals({ x: 9, y: 8, z: 7 })).toBe(true);
    });
  });
});
