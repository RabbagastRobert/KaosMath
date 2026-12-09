import { describe, expect, it } from "vitest";
import { Mat3 } from "../../src/linear/Mat3.js";
import { Mat4 } from "../../src/linear/Mat4.js";
import { Vec3 } from "../../src/linear/Vec3.js";
import { Vec4 } from "../../src/linear/Vec4.js";

describe("Mat4", () => {
  describe("construction and constants", () => {
    it("defaults to the identity matrix", () => {
      const m = new Mat4();
      expect(m.toArray()).toEqual([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
    });

    it("initializes with given column-major elements", () => {
      const m = new Mat4(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
      expect(m.m00).toBe(1);
      expect(m.m10).toBe(2);
      expect(m.m20).toBe(3);
      expect(m.m30).toBe(4);
      expect(m.m01).toBe(5);
      expect(m.m11).toBe(6);
      expect(m.m21).toBe(7);
      expect(m.m31).toBe(8);
      expect(m.m02).toBe(9);
      expect(m.m12).toBe(10);
      expect(m.m22).toBe(11);
      expect(m.m32).toBe(12);
      expect(m.m03).toBe(13);
      expect(m.m13).toBe(14);
      expect(m.m23).toBe(15);
      expect(m.m33).toBe(16);
    });

    it("provides frozen identity and zero constants", () => {
      expect(Mat4.from(Mat4.IDENTITY).isIdentity()).toBe(true);
      expect(Mat4.from(Mat4.ZERO).isZero()).toBe(true);

      expect(Object.isFrozen(Mat4.IDENTITY)).toBe(true);
      expect(Object.isFrozen(Mat4.ZERO)).toBe(true);
    });
  });

  describe("assignment, cloning, columns/rows, and buffer interop", () => {
    it("supports set, setRowMajor, identity, zero, copy, clone, and fromMat3", () => {
      const m = new Mat4();
      expect(m.set(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16)).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]);

      expect(m.setRowMajor(1, 5, 9, 13, 2, 6, 10, 14, 3, 7, 11, 15, 4, 8, 12, 16)).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]);

      expect(m.zero()).toBe(m);
      expect(m.isZero()).toBe(true);

      expect(m.identity()).toBe(m);
      expect(m.isIdentity()).toBe(true);

      const src = new Mat4(16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1);
      expect(m.copy(src)).toBe(m);
      expect(m.equals(src)).toBe(true);

      const c = m.clone();
      expect(c).not.toBe(m);
      expect(c.equals(src)).toBe(true);

      expect(m.fromMat3(new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9))).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 0, 4, 5, 6, 0, 7, 8, 9, 0, 0, 0, 0, 1]);
    });

    it("reads and writes column-major TypedArrays and plain arrays", () => {
      const buf = new Float32Array(24);
      for (let i = 0; i < buf.length; i++) {
        buf[i] = (i + 1) * 10;
      }

      const m = new Mat4();
      expect(m.fromArray(buf, 4)).toBe(m);
      expect(m.toArray()).toEqual([
        50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160, 170, 180, 190, 200,
      ]);

      m.set(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
      expect(m.toArray(buf, 2)).toBe(buf);
      expect(Array.from(buf.slice(2, 18))).toEqual([
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16,
      ]);

      const staticMat = Mat4.fromArray(buf, 2);
      expect(staticMat.equals(m)).toBe(true);

      const reused = new Mat4();
      expect(Mat4.fromArray(buf, 2, reused)).toBe(reused);
      expect(reused.equals(m)).toBe(true);
    });

    it("gets and sets columns, rows, translation, and scaling", () => {
      const m = new Mat4(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);

      expect(m.getColumn(0)).toEqual({ x: 1, y: 2, z: 3, w: 4 });
      expect(m.getColumn(1)).toEqual({ x: 5, y: 6, z: 7, w: 8 });
      expect(m.getColumn(2)).toEqual({ x: 9, y: 10, z: 11, w: 12 });
      expect(m.getColumn(3)).toEqual({ x: 13, y: 14, z: 15, w: 16 });

      expect(m.getRow(0)).toEqual({ x: 1, y: 5, z: 9, w: 13 });
      expect(m.getRow(1)).toEqual({ x: 2, y: 6, z: 10, w: 14 });
      expect(m.getRow(2)).toEqual({ x: 3, y: 7, z: 11, w: 15 });
      expect(m.getRow(3)).toEqual({ x: 4, y: 8, z: 12, w: 16 });

      const out = new Vec4();
      expect(m.getColumn(3, out)).toBe(out);
      expect(out).toEqual({ x: 13, y: 14, z: 15, w: 16 });

      expect(m.setColumn(0, { x: 10, y: 20, z: 30, w: 40 })).toBe(m);
      expect(m.setColumn(1, { x: 50, y: 60, z: 70, w: 80 })).toBe(m);
      expect(m.setColumn(2, { x: 90, y: 100, z: 110, w: 120 })).toBe(m);
      expect(m.setColumn(3, { x: 130, y: 140, z: 150, w: 160 })).toBe(m);
      expect(m.toArray()).toEqual([
        10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160,
      ]);

      expect(m.setRow(0, { x: 1, y: 5, z: 9, w: 13 })).toBe(m);
      expect(m.setRow(1, { x: 2, y: 6, z: 10, w: 14 })).toBe(m);
      expect(m.setRow(2, { x: 3, y: 7, z: 11, w: 15 })).toBe(m);
      expect(m.setRow(3, { x: 4, y: 8, z: 12, w: 16 })).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]);

      expect(
        m.fromColumns(
          { x: 1, y: 2, z: 3, w: 4 },
          { x: 5, y: 6, z: 7, w: 8 },
          { x: 9, y: 10, z: 11, w: 12 },
          { x: 13, y: 14, z: 15, w: 16 },
        ),
      ).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]);

      expect(
        m.fromRows(
          { x: 1, y: 5, z: 9, w: 13 },
          { x: 2, y: 6, z: 10, w: 14 },
          { x: 3, y: 7, z: 11, w: 15 },
          { x: 4, y: 8, z: 12, w: 16 },
        ),
      ).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]);

      const trs = new Mat4()
        .translate({ x: 3, y: -4, z: 5 })
        .rotateY(0.7)
        .scaleBy({ x: 2, y: 3, z: 4 });
      expect(trs.getTranslation()).toEqual({ x: 3, y: -4, z: 5 });
      expect(trs.getScaling().approxEquals({ x: 2, y: 3, z: 4 })).toBe(true);
    });
  });

  describe("in-place arithmetic", () => {
    it("supports add, addScaled, sub, scale, and negate", () => {
      const m = new Mat4(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
      const b = new Mat4(16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1);

      expect(m.add(b)).toBe(m);
      expect(m.toArray()).toEqual(Array.from({ length: 16 }, () => 17));

      expect(m.addScaled(new Mat4(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1), 3)).toBe(m);
      expect(m.m00).toBe(20);
      expect(m.m10).toBe(17);

      expect(m.sub(new Mat4(20, 17, 17, 17, 17, 20, 17, 17, 17, 17, 20, 17, 17, 17, 17, 20))).toBe(
        m,
      );
      expect(m.isZero()).toBe(true);

      m.identity().scale(3);
      expect(m.trace()).toBe(12);

      m.negate();
      expect(m.trace()).toBe(-12);
    });

    it("supports post-multiplication (mul), pre-multiplication (premul), and self-multiplication", () => {
      const a = Mat4.fromRowMajor(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
      const b = Mat4.fromRowMajor(16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1);
      const expected = Mat4.fromRowMajor(
        80,
        70,
        60,
        50,
        240,
        214,
        188,
        162,
        400,
        358,
        316,
        274,
        560,
        502,
        444,
        386,
      );

      expect(a.mul(b)).toBe(a);
      expect(a.equals(expected)).toBe(true);

      const aOrig = Mat4.fromRowMajor(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
      expect(b.premul(aOrig)).toBe(b);
      expect(b.equals(expected)).toBe(true);

      const s = Mat4.fromRowMajor(1, 2, 0, 0, 0, 1, 3, 0, 0, 0, 1, 4, 0, 0, 0, 1);
      expect(s.mul(s)).toBe(s);
      expect(s.equals(Mat4.fromRowMajor(1, 4, 6, 0, 0, 1, 6, 12, 0, 0, 1, 8, 0, 0, 0, 1))).toBe(
        true,
      );
    });
  });

  describe("matrix operations", () => {
    it("computes transpose, determinant, trace, frobeniusNorm, and adjoint", () => {
      const m = Mat4.fromRowMajor(2, 1, 0, 3, 1, 3, 2, 0, 0, 2, 4, 1, 3, 0, 1, 2);
      const det = m.determinant();
      expect(det).toBe(-65);
      expect(m.trace()).toBe(11);
      expect(m.frobeniusNorm()).toBeCloseTo(Math.hypot(...m.toArray()));

      const t = m.clone().transpose();
      expect(t.equals(Mat4.fromRowMajor(2, 1, 0, 3, 1, 3, 2, 0, 0, 2, 4, 1, 3, 0, 1, 2))).toBe(
        true,
      );

      const asym = Mat4.fromRowMajor(1, 2, 3, 4, 2, 5, 7, 3, 4, 1, 2, 6, 3, 4, 1, 2);
      const asymDet = asym.determinant();
      const adj = asym.clone().adjoint();
      // A * adj(A) = det(A) * I
      const scaledI = new Mat4().scale(asymDet);
      expect(Mat4.mul(asym, adj).approxEquals(scaledI, 1e-5)).toBe(true);
    });

    it("inverts invertible matrices and safely zeros singular matrices", () => {
      const m = Mat4.fromRowMajor(1, 2, 3, 4, 2, 5, 7, 3, 4, 1, 2, 6, 3, 4, 1, 2);
      const inv = m.clone().invert();
      expect(Mat4.mul(m, inv).isIdentity(1e-6)).toBe(true);
      expect(Mat4.mul(inv, m).isIdentity(1e-6)).toBe(true);

      const singular = Mat4.fromRowMajor(
        1,
        2,
        3,
        4,
        5,
        6,
        7,
        8,
        9,
        10,
        11,
        12,
        13,
        14,
        15,
        16,
      ).invert();
      expect(singular.isZero()).toBe(true);
      expect(singular.isFinite()).toBe(true);
    });
  });

  describe("3D affine transformations, camera, projections, and interpolation", () => {
    it("composes translate, rotateX/Y/Z, and scaleBy and transforms points/directions/Vec4", () => {
      // M = T(10, 20, 30) * Rz(90°) * S(2, 3, 4)
      // Point (1, 1, 1) -> scale (2, 3, 4) -> Rz(90°) (-3, 2, 4) -> translate (7, 22, 34)
      const m = new Mat4()
        .translate({ x: 10, y: 20, z: 30 })
        .rotateZ(Math.PI / 2)
        .scaleBy({ x: 2, y: 3, z: 4 });

      expect(m.transformPoint({ x: 1, y: 1, z: 1 }).approxEquals({ x: 7, y: 22, z: 34 })).toBe(
        true,
      );
      expect(m.transformVector({ x: 1, y: 1, z: 1 }).approxEquals({ x: -3, y: 2, z: 4 })).toBe(
        true,
      );
      expect(
        m.transformDirection({ x: 1, y: 1, z: 1 }).approxEquals(new Vec3(-3, 2, 4).normalize()),
      ).toBe(true);
      expect(
        m.transformVec4({ x: 1, y: 1, z: 1, w: 1 }).approxEquals({ x: 7, y: 22, z: 34, w: 1 }),
      ).toBe(true);

      // In-place aliasing
      const p = new Vec3(1, 1, 1);
      expect(m.transformPoint(p, p)).toBe(p);
      expect(p.approxEquals({ x: 7, y: 22, z: 34 })).toBe(true);

      const v4 = new Vec4(1, 1, 1, 0);
      expect(m.transformVec4(v4, v4)).toBe(v4);
      expect(v4.approxEquals({ x: -3, y: 2, z: 4, w: 0 })).toBe(true);
    });

    it("builds 3D rotations (X, Y, Z, axis-angle), translation, and scaling", () => {
      expect(
        Mat4.fromRotationX(Math.PI / 2)
          .transformDirection(Vec3.UNIT_Y)
          .approxEquals(Vec3.UNIT_Z),
      ).toBe(true);
      expect(
        Mat4.fromRotationY(Math.PI / 2)
          .transformDirection(Vec3.UNIT_Z)
          .approxEquals(Vec3.UNIT_X),
      ).toBe(true);
      expect(
        Mat4.fromRotationZ(Math.PI / 2)
          .transformDirection(Vec3.UNIT_X)
          .approxEquals(Vec3.UNIT_Y),
      ).toBe(true);

      expect(
        Mat4.fromAxisAngle({ x: 2, y: 0, z: 0 }, 0.6).approxEquals(Mat4.fromRotationX(0.6)),
      ).toBe(true);
      expect(
        Mat4.fromAxisAngle({ x: 0, y: 3, z: 0 }, 0.6).approxEquals(Mat4.fromRotationY(0.6)),
      ).toBe(true);
      expect(
        Mat4.fromAxisAngle({ x: 0, y: 0, z: 4 }, 0.6).approxEquals(Mat4.fromRotationZ(0.6)),
      ).toBe(true);
      expect(Mat4.fromAxisAngle(Vec3.ZERO, 1.0).isIdentity()).toBe(true);

      const base = Mat4.fromTranslation(1, 2, 3).rotateY(0.3);
      expect(
        base
          .clone()
          .rotateX(0.4)
          .approxEquals(Mat4.mul(base, Mat4.fromRotationX(0.4))),
      ).toBe(true);
      expect(
        base
          .clone()
          .rotateY(0.5)
          .approxEquals(Mat4.mul(base, Mat4.fromRotationY(0.5))),
      ).toBe(true);
      expect(
        base
          .clone()
          .rotateZ(0.6)
          .approxEquals(Mat4.mul(base, Mat4.fromRotationZ(0.6))),
      ).toBe(true);
      expect(
        base
          .clone()
          .scaleBy({ x: 2, y: 3, z: 4 })
          .approxEquals(Mat4.mul(base, Mat4.fromScaling(2, 3, 4))),
      ).toBe(true);

      expect(
        Mat4.fromTranslationVec({ x: 1, y: 2, z: 3 }).equals(Mat4.fromTranslation(1, 2, 3)),
      ).toBe(true);
      expect(Mat4.fromScalingVec({ x: 2, y: 3, z: 4 }).equals(Mat4.fromScaling(2, 3, 4))).toBe(
        true,
      );
    });

    it("builds right-handed lookAt view matrices", () => {
      const view = Mat4.lookAt({ x: 0, y: 0, z: 5 }, { x: 0, y: 0, z: 0 }, Vec3.UP);
      // Origin is 5 units in front of camera -> (0, 0, -5) in view space
      expect(view.transformPoint(Vec3.ZERO).approxEquals({ x: 0, y: 0, z: -5 })).toBe(true);
      // Camera eye maps to view-space origin
      expect(view.transformPoint({ x: 0, y: 0, z: 5 }).approxEquals(Vec3.ZERO)).toBe(true);

      // Degenerate lookAt safely resets to identity
      expect(Mat4.lookAt(Vec3.ZERO, Vec3.ZERO).isIdentity()).toBe(true);
      expect(Mat4.lookAt({ x: 0, y: 5, z: 0 }, Vec3.ZERO, Vec3.UP).isIdentity()).toBe(true);
    });

    it("builds perspective, perspectiveZO, ortho, and orthoZO projection matrices", () => {
      const proj = Mat4.perspective(Math.PI / 2, 2, 1, 101);
      // Near plane maps to z = -1, far plane maps to z = +1
      expect(proj.transformPoint({ x: 0, y: 0, z: -1 }).approxEquals({ x: 0, y: 0, z: -1 })).toBe(
        true,
      );
      expect(proj.transformPoint({ x: 0, y: 0, z: -101 }).approxEquals({ x: 0, y: 0, z: 1 })).toBe(
        true,
      );

      // Infinite far plane
      const projInf = Mat4.perspective(Math.PI / 2, 1, 1, Number.POSITIVE_INFINITY);
      expect(
        projInf.transformPoint({ x: 0, y: 0, z: -1 }).approxEquals({ x: 0, y: 0, z: -1 }),
      ).toBe(true);

      // WebGPU / [0, 1] depth
      const projZO = Mat4.perspectiveZO(Math.PI / 2, 2, 1, 101);
      expect(projZO.transformPoint({ x: 0, y: 0, z: -1 }).approxEquals({ x: 0, y: 0, z: 0 })).toBe(
        true,
      );
      expect(
        projZO.transformPoint({ x: 0, y: 0, z: -101 }).approxEquals({ x: 0, y: 0, z: 1 }),
      ).toBe(true);

      const projZOInf = Mat4.perspectiveZO(Math.PI / 2, 1, 1, Number.POSITIVE_INFINITY);
      expect(
        projZOInf.transformPoint({ x: 0, y: 0, z: -1 }).approxEquals({ x: 0, y: 0, z: 0 }),
      ).toBe(true);

      // Orthographic [-1, 1]
      const ortho = Mat4.ortho(-10, 10, -5, 5, 1, 101);
      expect(
        ortho.transformPoint({ x: -10, y: -5, z: -1 }).approxEquals({ x: -1, y: -1, z: -1 }),
      ).toBe(true);
      expect(
        ortho.transformPoint({ x: 10, y: 5, z: -101 }).approxEquals({ x: 1, y: 1, z: 1 }),
      ).toBe(true);

      // Orthographic [0, 1]
      const orthoZO = Mat4.orthoZO(-10, 10, -5, 5, 1, 101);
      expect(
        orthoZO.transformPoint({ x: -10, y: -5, z: -1 }).approxEquals({ x: -1, y: -1, z: 0 }),
      ).toBe(true);
      expect(
        orthoZO.transformPoint({ x: 10, y: 5, z: -101 }).approxEquals({ x: 1, y: 1, z: 1 }),
      ).toBe(true);
    });

    it("projects and unprojects between world space and viewport pixels (WebGL, WebGPU, Reversed-Z)", () => {
      const vp = { x: 100, y: 50, width: 800, height: 600 };
      const view = Mat4.lookAt({ x: 0, y: 2, z: 10 }, { x: 0, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
      const worldPt = { x: 1.5, y: -0.75, z: -2.0 };

      // 1. WebGL [-1, 1]
      const vpGL = Mat4.mul(Mat4.perspective(Math.PI / 3, 800 / 600, 0.5, 100), view);
      const invGL = Mat4.invert(vpGL);
      const scrGL = vpGL.project(worldPt, vp);
      expect(scrGL.x).toBeGreaterThan(vp.x);
      expect(scrGL.x).toBeLessThan(vp.x + vp.width);
      expect(scrGL.y).toBeGreaterThan(vp.y);
      expect(scrGL.y).toBeLessThan(vp.y + vp.height);
      expect(scrGL.z).toBeGreaterThan(0);
      expect(scrGL.z).toBeLessThan(1);
      expect(invGL.unproject(scrGL, vp).approxEquals(worldPt, 1e-4)).toBe(true);

      // Center of view (camera target) projects to viewport center
      const centerGL = Mat4.project(vpGL, { x: 0, y: 0, z: 0 }, vp);
      expect(centerGL.x).toBeCloseTo(vp.x + vp.width * 0.5, 4);
      expect(centerGL.y).toBeCloseTo(vp.y + vp.height * 0.5, 4);

      // 2. WebGPU standard-Z [0, 1]
      const vpZO = Mat4.mul(Mat4.perspectiveZO(Math.PI / 3, 800 / 600, 0.5, 100), view);
      const invZO = Mat4.invert(vpZO);
      const scrZO = vpZO.projectZO(worldPt, vp);
      expect(scrZO.x).toBeCloseTo(scrGL.x, 4);
      expect(scrZO.y).toBeCloseTo(scrGL.y, 4);
      expect(scrZO.z).toBeGreaterThan(0);
      expect(scrZO.z).toBeLessThan(1);
      expect(invZO.unprojectZO(scrZO, vp).approxEquals(worldPt, 1e-4)).toBe(true);

      // 3. WebGPU Reversed-Z [1, 0] with infinite far plane
      const vpRev = Mat4.mul(
        Mat4.perspectiveReversedZO(Math.PI / 3, 800 / 600, 0.5, Number.POSITIVE_INFINITY),
        view,
      );
      const invRev = Mat4.invert(vpRev);
      const scrRev = vpRev.projectZO(worldPt, vp);
      expect(scrRev.x).toBeCloseTo(scrGL.x, 4);
      expect(scrRev.y).toBeCloseTo(scrGL.y, 4);
      expect(scrRev.z).toBeGreaterThan(0);
      expect(scrRev.z).toBeLessThan(1);
      expect(invRev.unprojectZO(scrRev, vp).approxEquals(worldPt, 1e-4)).toBe(true);
    });

    it("lerps element-wise between two matrices", () => {
      const a = new Mat4().zero();
      const b = new Mat4(4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60, 64);
      expect(a.lerp(b, 0.25).toArray()).toEqual([
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16,
      ]);
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals, approxEquals, isIdentity, isZero, isFinite, and toString", () => {
      const a = new Mat4(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
      expect(a.equals(a.clone())).toBe(true);
      const slightlyOff = a.clone();
      slightlyOff.m33 += 5e-7;
      expect(a.equals(slightlyOff)).toBe(false);
      expect(a.approxEquals(slightlyOff)).toBe(true);
      slightlyOff.m33 = 16 + 5e-6;
      expect(a.approxEquals(slightlyOff)).toBe(false);

      expect(new Mat4().isIdentity()).toBe(true);
      expect(new Mat4(1 + 1e-7, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1).isIdentity(1e-6)).toBe(
        true,
      );
      expect(new Mat4().zero().isZero()).toBe(true);
      expect(new Mat4(1e-7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0).isZero(1e-6)).toBe(true);
      expect(new Mat4(1, Number.NaN, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1).isFinite()).toBe(
        false,
      );
      expect(a.toString()).toBe("Mat4(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16)");
    });
  });

  describe("static out-parameter methods and aliasing safety", () => {
    it("writes into provided out matrix without mutating inputs", () => {
      const a = new Mat4(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
      const b = new Mat4(16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1);
      const out = new Mat4();

      expect(Mat4.add(a, b, out)).toBe(out);
      expect(out.toArray()).toEqual(Array.from({ length: 16 }, () => 17));
      expect(a.m00).toBe(1);
      expect(b.m00).toBe(16);

      expect(Mat4.sub(b, a, out).m00).toBe(15);
      expect(Mat4.addScaled(a, b, 2, out).m00).toBe(33);
      expect(Mat4.scale(a, 2, out).m00).toBe(2);
      expect(Mat4.negate(a, out).m00).toBe(-1);
      expect(Mat4.transpose(a, out).m10).toBe(5);
      expect(Mat4.lerp(a, b, 0.5, out).m00).toBe(8.5);
      expect(Mat4.scaleBy(a, { x: 2, y: 3, z: 4 }, out).m01).toBe(15);
      expect(Mat4.invert(Mat4.ZERO, out).isZero()).toBe(true);
    });

    it("is safe when out aliases an input operand", () => {
      const s = Mat4.fromRowMajor(1, 2, 0, 0, 0, 1, 3, 0, 0, 0, 1, 4, 0, 0, 0, 1);
      expect(Mat4.mul(s, s, s)).toBe(s);
      expect(s.equals(Mat4.fromRowMajor(1, 4, 6, 0, 0, 1, 6, 12, 0, 0, 1, 8, 0, 0, 0, 1))).toBe(
        true,
      );

      const t = new Mat4(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
      expect(Mat4.transpose(t, t)).toBe(t);
      expect(t.m10).toBe(5);
      expect(t.m01).toBe(2);

      const m = Mat4.fromRowMajor(1, 2, 3, 4, 2, 5, 7, 3, 4, 1, 2, 6, 3, 4, 1, 2);
      const adj = m.clone();
      expect(Mat4.adjoint(adj, adj)).toBe(adj);
      expect(Mat4.mul(m, adj).approxEquals(new Mat4().scale(m.determinant()), 1e-5)).toBe(true);

      const inv = m.clone();
      expect(Mat4.invert(inv, inv)).toBe(inv);
      expect(Mat4.mul(m, inv).isIdentity(1e-6)).toBe(true);

      const tr = new Mat4();
      expect(Mat4.translate(tr, { x: 1, y: 2, z: 3 }, tr)).toBe(tr);
      expect(Mat4.transformPoint(tr, { x: 4, y: 5, z: 6 })).toEqual({ x: 5, y: 7, z: 9 });

      const rx = new Mat4();
      expect(Mat4.rotateX(rx, Math.PI / 2, rx)).toBe(rx);
      expect(Mat4.transformDirection(rx, Vec3.UNIT_Y).approxEquals(Vec3.UNIT_Z)).toBe(true);

      const ry = new Mat4();
      expect(Mat4.rotateY(ry, Math.PI / 2, ry)).toBe(ry);
      expect(Mat4.transformDirection(ry, Vec3.UNIT_Z).approxEquals(Vec3.UNIT_X)).toBe(true);

      const rz = new Mat4();
      expect(Mat4.rotateZ(rz, Math.PI / 2, rz)).toBe(rz);
      expect(Mat4.transformVec4(rz, Vec4.UNIT_X).approxEquals(Vec4.UNIT_Y)).toBe(true);
    });

    it("provides static constructors and scalar helpers for ReadonlyMat4 inputs", () => {
      const m = Mat4.fromRowMajor(2, 1, 0, 3, 1, 3, 2, 0, 0, 2, 4, 1, 3, 0, 1, 2);
      const raw = { ...m };

      expect(Mat4.from(raw).equals(m)).toBe(true);
      expect(Mat4.fromMat3(new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9)).m22).toBe(9);
      expect(
        Mat4.fromColumns(m.getColumn(0), m.getColumn(1), m.getColumn(2), m.getColumn(3)).equals(m),
      ).toBe(true);
      expect(Mat4.fromRows(m.getRow(0), m.getRow(1), m.getRow(2), m.getRow(3)).equals(m)).toBe(
        true,
      );

      expect(Mat4.determinant(raw)).toBe(-65);
      expect(Mat4.trace(raw)).toBe(11);
      expect(Mat4.frobeniusNorm(raw)).toBeCloseTo(Math.hypot(...m.toArray()));
      expect(Mat4.equals(raw, { ...raw })).toBe(true);
      expect(Mat4.approxEquals(raw, { ...raw, m33: raw.m33 + 1e-7 })).toBe(true);
    });
  });
});
