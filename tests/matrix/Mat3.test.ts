import { describe, expect, it } from "vitest";
import { Mat2 } from "../../src/matrix/Mat2.js";
import { Mat3 } from "../../src/matrix/Mat3.js";
import { Vec2 } from "../../src/vector/Vec2.js";
import { Vec3 } from "../../src/vector/Vec3.js";

describe("Mat3", () => {
  describe("construction and constants", () => {
    it("defaults to the identity matrix", () => {
      const m = new Mat3();
      expect(m).toEqual({
        m00: 1,
        m10: 0,
        m20: 0,
        m01: 0,
        m11: 1,
        m21: 0,
        m02: 0,
        m12: 0,
        m22: 1,
      });
    });

    it("initializes with given column-major elements", () => {
      const m = new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9);
      expect(m.m00).toBe(1);
      expect(m.m10).toBe(2);
      expect(m.m20).toBe(3);
      expect(m.m01).toBe(4);
      expect(m.m11).toBe(5);
      expect(m.m21).toBe(6);
      expect(m.m02).toBe(7);
      expect(m.m12).toBe(8);
      expect(m.m22).toBe(9);
    });

    it("provides frozen identity and zero constants", () => {
      expect(Mat3.IDENTITY).toEqual({
        m00: 1,
        m10: 0,
        m20: 0,
        m01: 0,
        m11: 1,
        m21: 0,
        m02: 0,
        m12: 0,
        m22: 1,
      });
      expect(Mat3.ZERO).toEqual({
        m00: 0,
        m10: 0,
        m20: 0,
        m01: 0,
        m11: 0,
        m21: 0,
        m02: 0,
        m12: 0,
        m22: 0,
      });

      expect(Object.isFrozen(Mat3.IDENTITY)).toBe(true);
      expect(Object.isFrozen(Mat3.ZERO)).toBe(true);
    });
  });

  describe("assignment, cloning, columns/rows, and buffer interop", () => {
    it("supports set, setRowMajor, identity, zero, copy, clone, and fromMat2", () => {
      const m = new Mat3();
      expect(m.set(1, 2, 3, 4, 5, 6, 7, 8, 9)).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);

      expect(m.setRowMajor(1, 4, 7, 2, 5, 8, 3, 6, 9)).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);

      expect(m.zero()).toBe(m);
      expect(m.toArray()).toEqual([0, 0, 0, 0, 0, 0, 0, 0, 0]);

      expect(m.identity()).toBe(m);
      expect(m.toArray()).toEqual([1, 0, 0, 0, 1, 0, 0, 0, 1]);

      const src = new Mat3(9, 8, 7, 6, 5, 4, 3, 2, 1);
      expect(m.copy(src)).toBe(m);
      expect(m.toArray()).toEqual([9, 8, 7, 6, 5, 4, 3, 2, 1]);

      const c = m.clone();
      expect(c).not.toBe(m);
      expect(c.toArray()).toEqual([9, 8, 7, 6, 5, 4, 3, 2, 1]);

      expect(m.fromMat2(new Mat2(2, 3, 4, 5))).toBe(m);
      expect(m.toArray()).toEqual([2, 3, 0, 4, 5, 0, 0, 0, 1]);
    });

    it("reads and writes column-major TypedArrays and plain arrays", () => {
      const buf = new Float32Array([
        10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150,
      ]);
      const m = new Mat3();

      expect(m.fromArray(buf, 3)).toBe(m);
      expect(m.toArray()).toEqual([40, 50, 60, 70, 80, 90, 100, 110, 120]);

      m.set(1, 2, 3, 4, 5, 6, 7, 8, 9);
      expect(m.toArray(buf, 2)).toBe(buf);
      expect(Array.from(buf.slice(2, 11))).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);

      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);

      const staticMat = Mat3.fromArray(buf, 2);
      expect(staticMat.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);

      const reused = new Mat3();
      expect(Mat3.fromArray(buf, 2, reused)).toBe(reused);
      expect(reused.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);
    });

    it("gets and sets columns and rows", () => {
      const m = new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9);

      expect(m.getColumn(0)).toEqual({ x: 1, y: 2, z: 3 });
      expect(m.getColumn(1)).toEqual({ x: 4, y: 5, z: 6 });
      expect(m.getColumn(2)).toEqual({ x: 7, y: 8, z: 9 });
      expect(m.getRow(0)).toEqual({ x: 1, y: 4, z: 7 });
      expect(m.getRow(1)).toEqual({ x: 2, y: 5, z: 8 });
      expect(m.getRow(2)).toEqual({ x: 3, y: 6, z: 9 });

      const out = new Vec3();
      expect(m.getColumn(2, out)).toBe(out);
      expect(out).toEqual({ x: 7, y: 8, z: 9 });

      expect(m.setColumn(0, { x: 10, y: 20, z: 30 })).toBe(m);
      expect(m.setColumn(1, { x: 40, y: 50, z: 60 })).toBe(m);
      expect(m.setColumn(2, { x: 70, y: 80, z: 90 })).toBe(m);
      expect(m.toArray()).toEqual([10, 20, 30, 40, 50, 60, 70, 80, 90]);

      expect(m.setRow(0, { x: 1, y: 4, z: 7 })).toBe(m);
      expect(m.setRow(1, { x: 2, y: 5, z: 8 })).toBe(m);
      expect(m.setRow(2, { x: 3, y: 6, z: 9 })).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);

      expect(m.fromColumns({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, { x: 7, y: 8, z: 9 })).toBe(
        m,
      );
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);

      expect(m.fromRows({ x: 1, y: 4, z: 7 }, { x: 2, y: 5, z: 8 }, { x: 3, y: 6, z: 9 })).toBe(m);
      expect(m.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);
    });
  });

  describe("in-place arithmetic", () => {
    it("supports add, addScaled, sub, scale, and negate", () => {
      const m = new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9);
      const b = new Mat3(9, 8, 7, 6, 5, 4, 3, 2, 1);

      expect(m.add(b)).toBe(m);
      expect(m.toArray()).toEqual([10, 10, 10, 10, 10, 10, 10, 10, 10]);

      expect(m.addScaled(new Mat3(1, -1, 2, -2, 3, -3, 4, -4, 5), 2)).toBe(m);
      expect(m.toArray()).toEqual([12, 8, 14, 6, 16, 4, 18, 2, 20]);

      expect(m.sub(new Mat3(2, 2, 2, 2, 2, 2, 2, 2, 2))).toBe(m);
      expect(m.toArray()).toEqual([10, 6, 12, 4, 14, 2, 16, 0, 18]);

      expect(m.scale(0.5)).toBe(m);
      expect(m.toArray()).toEqual([5, 3, 6, 2, 7, 1, 8, 0, 9]);

      expect(m.negate()).toBe(m);
      expect(m.toArray()).toEqual([-5, -3, -6, -2, -7, -1, -8, -0, -9]);
    });

    it("supports post-multiplication (mul), pre-multiplication (premul), and self-multiplication", () => {
      // A (row-major) = | 1 2 3 |   B (row-major) = | 9 8 7 |
      //                 | 4 5 6 |                   | 6 5 4 |
      //                 | 7 8 9 |                   | 3 2 1 |
      // A * B (row-major) = |  30  24  18 |
      //                     |  84  69  54 |
      //                     | 138 114  90 |
      const a = Mat3.fromRowMajor(1, 2, 3, 4, 5, 6, 7, 8, 9);
      const b = Mat3.fromRowMajor(9, 8, 7, 6, 5, 4, 3, 2, 1);
      const expected = Mat3.fromRowMajor(30, 24, 18, 84, 69, 54, 138, 114, 90);

      expect(a.mul(b)).toBe(a);
      expect(a.equals(expected)).toBe(true);

      const aOrig = Mat3.fromRowMajor(1, 2, 3, 4, 5, 6, 7, 8, 9);
      expect(b.premul(aOrig)).toBe(b);
      expect(b.equals(expected)).toBe(true);

      // self-multiplication: A * A
      // |  30  36  42 |
      // |  66  81  96 |
      // | 102 126 150 |
      const s = Mat3.fromRowMajor(1, 2, 3, 4, 5, 6, 7, 8, 9);
      expect(s.mul(s)).toBe(s);
      expect(s.equals(Mat3.fromRowMajor(30, 36, 42, 66, 81, 96, 102, 126, 150))).toBe(true);
    });
  });

  describe("matrix operations", () => {
    it("computes transpose, determinant, trace, frobeniusNorm, and adjoint", () => {
      const m = Mat3.fromRowMajor(1, 2, 3, 0, 1, 4, 5, 6, 0);
      expect(m.determinant()).toBe(1);
      expect(m.trace()).toBe(2);
      expect(m.frobeniusNorm()).toBeCloseTo(Math.hypot(1, 0, 5, 2, 1, 6, 3, 4, 0));

      const t = m.clone().transpose();
      expect(t.equals(Mat3.fromRowMajor(1, 0, 5, 2, 1, 6, 3, 4, 0))).toBe(true);

      // Since det = 1, adj(m) === m^-1
      const adj = m.clone().adjoint();
      expect(Mat3.mul(m, adj).isIdentity(1e-6)).toBe(true);
    });

    it("inverts invertible matrices and safely zeros singular matrices", () => {
      const m = Mat3.fromRowMajor(2, -1, 0, -1, 2, -1, 0, -1, 2);
      const inv = m.clone().invert();
      expect(Mat3.mul(m, inv).isIdentity(1e-6)).toBe(true);
      expect(Mat3.mul(inv, m).isIdentity(1e-6)).toBe(true);

      const singular = Mat3.fromRowMajor(1, 2, 3, 4, 5, 6, 7, 8, 9).invert();
      expect(singular.isZero()).toBe(true);
      expect(singular.isFinite()).toBe(true);
    });
  });

  describe("2D affine and 3D linear transformations and interpolation", () => {
    it("builds 2D affine translation, rotation, and scaling matrices and transforms Vec2", () => {
      // M = T(10, 20) * R(90°) * S(2, 3)
      // Point (1, 1) -> scale (2, 3) -> rotate 90° CCW (-3, 2) -> translate (7, 22)
      const m = new Mat3()
        .translate({ x: 10, y: 20 })
        .rotate(Math.PI / 2)
        .scaleBy2D({ x: 2, y: 3 });

      const pt = m.transformPoint2D({ x: 1, y: 1 });
      expect(pt.approxEquals({ x: 7, y: 22 })).toBe(true);

      // Direction vector ignores translation
      const dir = m.transformVector2D({ x: 1, y: 1 });
      expect(dir.approxEquals({ x: -3, y: 2 })).toBe(true);

      // In-place aliasing on transformPoint2D / transformVector2D
      const aliased = new Vec2(1, 1);
      expect(m.transformPoint2D(aliased, aliased)).toBe(aliased);
      expect(aliased.approxEquals({ x: 7, y: 22 })).toBe(true);

      const t = Mat3.fromTranslation(3, -4);
      expect(t.transformPoint2D({ x: 1, y: 2 })).toEqual({ x: 4, y: -2 });
      expect(Mat3.fromTranslationVec({ x: 3, y: -4 }).equals(t)).toBe(true);

      const s2 = Mat3.fromScalingVec2({ x: 2, y: 5 });
      expect(s2.equals(Mat3.fromScaling(2, 5))).toBe(true);
    });

    it("builds 3D right-handed rotations (X, Y, Z, axis-angle) and scaling and transforms Vec3", () => {
      const rx = Mat3.fromRotationX(Math.PI / 2);
      expect(rx.transformVec3(Vec3.UNIT_Y).approxEquals(Vec3.UNIT_Z)).toBe(true);

      const ry = Mat3.fromRotationY(Math.PI / 2);
      expect(ry.transformVec3(Vec3.UNIT_Z).approxEquals(Vec3.UNIT_X)).toBe(true);

      const rz = Mat3.fromRotationZ(Math.PI / 2);
      expect(rz.transformVec3(Vec3.UNIT_X).approxEquals(Vec3.UNIT_Y)).toBe(true);

      // Axis-angle matches cardinal axes and normalizes non-unit axes
      expect(
        Mat3.fromAxisAngle({ x: 3, y: 0, z: 0 }, 0.7).approxEquals(Mat3.fromRotationX(0.7)),
      ).toBe(true);
      expect(
        Mat3.fromAxisAngle({ x: 0, y: 2, z: 0 }, 0.7).approxEquals(Mat3.fromRotationY(0.7)),
      ).toBe(true);
      expect(
        Mat3.fromAxisAngle({ x: 0, y: 0, z: 5 }, 0.7).approxEquals(Mat3.fromRotationZ(0.7)),
      ).toBe(true);
      // Zero-length axis safely returns identity
      expect(Mat3.fromAxisAngle(Vec3.ZERO, 1.2).isIdentity()).toBe(true);

      // In-place aliasing on transformVec3
      const v = new Vec3(1, 0, 0);
      expect(rz.transformVec3(v, v)).toBe(v);
      expect(v.approxEquals(Vec3.UNIT_Y)).toBe(true);

      const s3 = Mat3.fromScalingVec({ x: 2, y: 3, z: 4 });
      expect(s3.transformVec3({ x: 1, y: 2, z: 3 })).toEqual({ x: 2, y: 6, z: 12 });
    });

    it("composes rotateX, rotateY, rotateZ, and scaleBy via post-multiplication", () => {
      const base = Mat3.fromRowMajor(1, 2, 3, 4, 5, 6, 7, 8, 10);

      expect(
        base
          .clone()
          .rotateX(0.4)
          .approxEquals(Mat3.mul(base, Mat3.fromRotationX(0.4))),
      ).toBe(true);
      expect(
        base
          .clone()
          .rotateY(0.5)
          .approxEquals(Mat3.mul(base, Mat3.fromRotationY(0.5))),
      ).toBe(true);
      expect(
        base
          .clone()
          .rotateZ(0.6)
          .approxEquals(Mat3.mul(base, Mat3.fromRotationZ(0.6))),
      ).toBe(true);
      expect(
        base
          .clone()
          .scaleBy({ x: 2, y: 3, z: 4 })
          .approxEquals(Mat3.mul(base, Mat3.fromScaling(2, 3, 4))),
      ).toBe(true);
    });

    it("lerps element-wise between two matrices", () => {
      const a = new Mat3(0, 10, 20, 30, 40, 50, 60, 70, 80);
      const b = new Mat3(10, 20, 30, 40, 50, 60, 70, 80, 90);
      expect(a.lerp(b, 0.25).toArray()).toEqual([
        2.5, 12.5, 22.5, 32.5, 42.5, 52.5, 62.5, 72.5, 82.5,
      ]);
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals, approxEquals, isIdentity, isZero, isFinite, and toString", () => {
      const a = new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9);
      expect(a.equals(new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9))).toBe(true);
      expect(a.equals(new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9.0000001))).toBe(false);
      expect(a.approxEquals(new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9 + 5e-7))).toBe(true);
      expect(a.approxEquals(new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9 + 5e-6))).toBe(false);

      expect(new Mat3().isIdentity()).toBe(true);
      expect(new Mat3(1 + 1e-7, 0, 0, 0, 1 - 1e-7, 0, 0, 0, 1 + 1e-7).isIdentity(1e-6)).toBe(true);
      expect(new Mat3(0, 0, 0, 0, 0, 0, 0, 0, 0).isZero()).toBe(true);
      expect(new Mat3(1e-7, -1e-7, 0, 0, 0, 0, 0, 0, 0).isZero(1e-6)).toBe(true);
      expect(new Mat3(1, Number.NaN, 0, 0, 1, 0, 0, 0, 1).isFinite()).toBe(false);
      expect(a.toString()).toBe("Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9)");
    });
  });

  describe("static out-parameter methods and aliasing safety", () => {
    it("writes into provided out matrix without mutating inputs", () => {
      const a = new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9);
      const b = new Mat3(9, 8, 7, 6, 5, 4, 3, 2, 1);
      const out = new Mat3();

      expect(Mat3.add(a, b, out)).toBe(out);
      expect(out.toArray()).toEqual([10, 10, 10, 10, 10, 10, 10, 10, 10]);
      expect(a.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);
      expect(b.toArray()).toEqual([9, 8, 7, 6, 5, 4, 3, 2, 1]);

      expect(Mat3.sub(b, a, out).toArray()).toEqual([8, 6, 4, 2, 0, -2, -4, -6, -8]);
      expect(Mat3.addScaled(a, b, 2, out).toArray()).toEqual([19, 18, 17, 16, 15, 14, 13, 12, 11]);
      expect(Mat3.scale(a, 2, out).toArray()).toEqual([2, 4, 6, 8, 10, 12, 14, 16, 18]);
      expect(Mat3.negate(a, out).toArray()).toEqual([-1, -2, -3, -4, -5, -6, -7, -8, -9]);
      expect(Mat3.transpose(a, out).toArray()).toEqual([1, 4, 7, 2, 5, 8, 3, 6, 9]);
      expect(Mat3.lerp(a, b, 0.5, out).toArray()).toEqual([5, 5, 5, 5, 5, 5, 5, 5, 5]);
      expect(Mat3.scaleBy(a, { x: 2, y: 3, z: 4 }, out).toArray()).toEqual([
        2, 4, 6, 12, 15, 18, 28, 32, 36,
      ]);
      expect(Mat3.scaleBy2D(a, { x: 2, y: 3 }, out).toArray()).toEqual([
        2, 4, 6, 12, 15, 18, 7, 8, 9,
      ]);
      expect(Mat3.invert(Mat3.ZERO, out).isZero()).toBe(true);
    });

    it("is safe when out aliases an input operand", () => {
      const a = Mat3.fromRowMajor(1, 2, 3, 4, 5, 6, 7, 8, 9);
      expect(Mat3.mul(a, a, a)).toBe(a);
      expect(a.equals(Mat3.fromRowMajor(30, 36, 42, 66, 81, 96, 102, 126, 150))).toBe(true);

      const t = new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9);
      expect(Mat3.transpose(t, t)).toBe(t);
      expect(t.toArray()).toEqual([1, 4, 7, 2, 5, 8, 3, 6, 9]);

      const m = Mat3.fromRowMajor(1, 2, 3, 0, 1, 4, 5, 6, 0);
      const adj = m.clone();
      expect(Mat3.adjoint(adj, adj)).toBe(adj);
      expect(Mat3.mul(m, adj).isIdentity(1e-6)).toBe(true);

      const inv = Mat3.fromRowMajor(2, -1, 0, -1, 2, -1, 0, -1, 2);
      const orig = inv.clone();
      expect(Mat3.invert(inv, inv)).toBe(inv);
      expect(Mat3.mul(orig, inv).isIdentity(1e-6)).toBe(true);

      const tr = new Mat3();
      expect(Mat3.translate(tr, { x: 3, y: 4 }, tr)).toBe(tr);
      expect(Mat3.transformPoint2D(tr, { x: 1, y: 2 })).toEqual({ x: 4, y: 6 });

      const rx = new Mat3();
      expect(Mat3.rotateX(rx, Math.PI / 2, rx)).toBe(rx);
      expect(Mat3.transformVec3(rx, Vec3.UNIT_Y).approxEquals(Vec3.UNIT_Z)).toBe(true);

      const ry = new Mat3();
      expect(Mat3.rotateY(ry, Math.PI / 2, ry)).toBe(ry);
      expect(Mat3.transformVec3(ry, Vec3.UNIT_Z).approxEquals(Vec3.UNIT_X)).toBe(true);

      const rz = new Mat3();
      expect(Mat3.rotate(rz, Math.PI / 2, rz)).toBe(rz);
      expect(Mat3.transformVec3(rz, Vec3.UNIT_X).approxEquals(Vec3.UNIT_Y)).toBe(true);
      expect(Mat3.transformVector2D(rz, Vec2.RIGHT).approxEquals(Vec2.UP)).toBe(true);
    });

    it("provides static constructors and scalar helpers for ReadonlyMat3 inputs", () => {
      const raw = {
        m00: 1,
        m10: 0,
        m20: 5,
        m01: 2,
        m11: 1,
        m21: 6,
        m02: 3,
        m12: 4,
        m22: 0,
      };
      expect(Mat3.from(raw)).toEqual(raw);
      expect(Mat3.fromMat2(new Mat2(1, 2, 3, 4)).toArray()).toEqual([1, 2, 0, 3, 4, 0, 0, 0, 1]);
      expect(
        Mat3.fromColumns({ x: 1, y: 0, z: 5 }, { x: 2, y: 1, z: 6 }, { x: 3, y: 4, z: 0 }),
      ).toEqual(raw);
      expect(
        Mat3.fromRows({ x: 1, y: 2, z: 3 }, { x: 0, y: 1, z: 4 }, { x: 5, y: 6, z: 0 }),
      ).toEqual(raw);

      expect(Mat3.determinant(raw)).toBe(1);
      expect(Mat3.trace(raw)).toBe(2);
      expect(Mat3.frobeniusNorm(raw)).toBeCloseTo(Math.hypot(1, 0, 5, 2, 1, 6, 3, 4, 0));
      expect(Mat3.equals(raw, { ...raw })).toBe(true);
      expect(Mat3.approxEquals(raw, { ...raw, m22: 1e-7 })).toBe(true);
    });
  });
});
