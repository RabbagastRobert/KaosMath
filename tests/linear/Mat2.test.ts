import { describe, expect, it } from "vitest";
import { Mat2 } from "../../src/linear/Mat2.js";
import { Vec2 } from "../../src/linear/Vec2.js";

describe("Mat2", () => {
  describe("construction and constants", () => {
    it("defaults to the identity matrix", () => {
      const m = new Mat2();
      expect(m).toEqual({ m00: 1, m10: 0, m01: 0, m11: 1 });
    });

    it("initializes with given column-major elements", () => {
      const m = new Mat2(1, 2, 3, 4);
      expect(m.m00).toBe(1);
      expect(m.m10).toBe(2);
      expect(m.m01).toBe(3);
      expect(m.m11).toBe(4);
    });

    it("provides frozen identity and zero constants", () => {
      expect(Mat2.IDENTITY).toEqual({ m00: 1, m10: 0, m01: 0, m11: 1 });
      expect(Mat2.ZERO).toEqual({ m00: 0, m10: 0, m01: 0, m11: 0 });

      expect(Object.isFrozen(Mat2.IDENTITY)).toBe(true);
      expect(Object.isFrozen(Mat2.ZERO)).toBe(true);
    });
  });

  describe("assignment, cloning, columns/rows, and buffer interop", () => {
    it("supports set, setRowMajor, identity, zero, copy, and clone", () => {
      const m = new Mat2();
      expect(m.set(1, 2, 3, 4)).toBe(m);
      expect(m).toEqual({ m00: 1, m10: 2, m01: 3, m11: 4 });

      expect(m.setRowMajor(1, 3, 2, 4)).toBe(m);
      expect(m).toEqual({ m00: 1, m10: 2, m01: 3, m11: 4 });

      expect(m.zero()).toBe(m);
      expect(m).toEqual({ m00: 0, m10: 0, m01: 0, m11: 0 });

      expect(m.identity()).toBe(m);
      expect(m).toEqual({ m00: 1, m10: 0, m01: 0, m11: 1 });

      expect(m.copy({ m00: 5, m10: 6, m01: 7, m11: 8 })).toBe(m);
      expect(m).toEqual({ m00: 5, m10: 6, m01: 7, m11: 8 });

      const c = m.clone();
      expect(c).not.toBe(m);
      expect(c).toEqual({ m00: 5, m10: 6, m01: 7, m11: 8 });
    });

    it("reads and writes column-major TypedArrays and plain arrays", () => {
      const buf = new Float32Array([10, 20, 30, 40, 50, 60, 70, 80]);
      const m = new Mat2();

      expect(m.fromArray(buf, 4)).toBe(m);
      expect(m).toEqual({ m00: 50, m10: 60, m01: 70, m11: 80 });

      m.set(1, 2, 3, 4);
      expect(m.toArray(buf, 2)).toBe(buf);
      expect(Array.from(buf.slice(2, 6))).toEqual([1, 2, 3, 4]);

      expect(m.toArray()).toEqual([1, 2, 3, 4]);

      const staticMat = Mat2.fromArray(buf, 0);
      expect(staticMat).toEqual({ m00: 10, m10: 20, m01: 1, m11: 2 });

      const reused = new Mat2();
      expect(Mat2.fromArray(buf, 2, reused)).toBe(reused);
      expect(reused).toEqual({ m00: 1, m10: 2, m01: 3, m11: 4 });
    });

    it("gets and sets columns and rows", () => {
      const m = new Mat2(1, 2, 3, 4);

      expect(m.getColumn(0)).toEqual({ x: 1, y: 2 });
      expect(m.getColumn(1)).toEqual({ x: 3, y: 4 });
      expect(m.getRow(0)).toEqual({ x: 1, y: 3 });
      expect(m.getRow(1)).toEqual({ x: 2, y: 4 });

      const out = new Vec2();
      expect(m.getColumn(1, out)).toBe(out);
      expect(out).toEqual({ x: 3, y: 4 });

      expect(m.setColumn(0, { x: 10, y: 20 })).toBe(m);
      expect(m.setColumn(1, { x: 30, y: 40 })).toBe(m);
      expect(m).toEqual({ m00: 10, m10: 20, m01: 30, m11: 40 });

      expect(m.setRow(0, { x: 5, y: 6 })).toBe(m);
      expect(m.setRow(1, { x: 7, y: 8 })).toBe(m);
      expect(m).toEqual({ m00: 5, m10: 7, m01: 6, m11: 8 });

      expect(m.fromColumns({ x: 1, y: 2 }, { x: 3, y: 4 })).toBe(m);
      expect(m).toEqual({ m00: 1, m10: 2, m01: 3, m11: 4 });

      expect(m.fromRows({ x: 1, y: 3 }, { x: 2, y: 4 })).toBe(m);
      expect(m).toEqual({ m00: 1, m10: 2, m01: 3, m11: 4 });
    });
  });

  describe("in-place arithmetic", () => {
    it("supports add, addScaled, sub, scale, and negate", () => {
      const m = new Mat2(1, 2, 3, 4);
      expect(m.add({ m00: 5, m10: 6, m01: 7, m11: 8 })).toBe(m);
      expect(m).toEqual({ m00: 6, m10: 8, m01: 10, m11: 12 });

      expect(m.addScaled({ m00: 1, m10: -1, m01: 2, m11: -2 }, 3)).toBe(m);
      expect(m).toEqual({ m00: 9, m10: 5, m01: 16, m11: 6 });

      expect(m.sub({ m00: 4, m10: 1, m01: 6, m11: 2 })).toBe(m);
      expect(m).toEqual({ m00: 5, m10: 4, m01: 10, m11: 4 });

      expect(m.scale(2)).toBe(m);
      expect(m).toEqual({ m00: 10, m10: 8, m01: 20, m11: 8 });

      expect(m.negate()).toBe(m);
      expect(m).toEqual({ m00: -10, m10: -8, m01: -20, m11: -8 });
    });

    it("supports post-multiplication (mul), pre-multiplication (premul), and self-multiplication", () => {
      // A = | 1  3 |   B = | 5  7 |
      //     | 2  4 |       | 6  8 |
      // A * B = | 1*5+3*6  1*7+3*8 | = | 23  31 |
      //         | 2*5+4*6  2*7+4*8 |   | 34  46 |
      const a = new Mat2(1, 2, 3, 4);
      const b = new Mat2(5, 6, 7, 8);

      expect(a.mul(b)).toBe(a);
      expect(a).toEqual({ m00: 23, m10: 34, m01: 31, m11: 46 });

      // premul: b = aOrig * b
      const aOrig = new Mat2(1, 2, 3, 4);
      expect(b.premul(aOrig)).toBe(b);
      expect(b).toEqual({ m00: 23, m10: 34, m01: 31, m11: 46 });

      // self-multiplication: M * M
      const s = new Mat2(1, 2, 3, 4);
      expect(s.mul(s)).toBe(s);
      expect(s).toEqual({ m00: 7, m10: 10, m01: 15, m11: 22 });
    });
  });

  describe("matrix operations", () => {
    it("computes transpose, determinant, trace, frobeniusNorm, and adjoint", () => {
      const m = new Mat2(1, 2, 3, 4);
      expect(m.determinant()).toBe(-2);
      expect(m.trace()).toBe(5);
      expect(m.frobeniusNorm()).toBeCloseTo(Math.hypot(1, 2, 3, 4));

      const t = m.clone().transpose();
      expect(t).toEqual({ m00: 1, m10: 3, m01: 2, m11: 4 });

      const adj = m.clone().adjoint();
      expect(adj).toEqual({ m00: 4, m10: -2, m01: -3, m11: 1 });
    });

    it("inverts invertible matrices and safely zeros singular matrices", () => {
      const m = new Mat2(4, 2, 7, 6);
      const inv = m.clone().invert();
      const prod = Mat2.mul(m, inv);
      expect(prod.isIdentity(1e-6)).toBe(true);

      const singular = new Mat2(1, 2, 2, 4).invert();
      expect(singular).toEqual({ m00: 0, m10: 0, m01: 0, m11: 0 });
      expect(singular.isFinite()).toBe(true);
    });
  });

  describe("2D linear transformations and interpolation", () => {
    it("builds rotation and scaling matrices and transforms Vec2", () => {
      const rot = Mat2.fromRotation(Math.PI / 2);
      const v = rot.transformVec2(Vec2.RIGHT);
      expect(v.approxEquals(Vec2.UP)).toBe(true);

      // In-place aliasing on transformVec2
      const aliased = new Vec2(1, 0);
      expect(rot.transformVec2(aliased, aliased)).toBe(aliased);
      expect(aliased.approxEquals(Vec2.UP)).toBe(true);

      const scale = Mat2.fromScaling(2, 3);
      expect(scale.transformVec2({ x: 4, y: 5 })).toEqual({ x: 8, y: 15 });

      const scaleVec = Mat2.fromScalingVec({ x: -2, y: 0.5 });
      expect(scaleVec).toEqual({ m00: -2, m10: 0, m01: 0, m11: 0.5 });
    });

    it("composes rotate and scaleBy via post-multiplication", () => {
      // M = R(90°) * S(2, 3) -> scales first, then rotates 90° CCW
      // (1, 1) -> scale (2, 3) -> rotate 90° CCW -> (-3, 2)
      const m = new Mat2().rotate(Math.PI / 2).scaleBy({ x: 2, y: 3 });
      const res = m.transformVec2({ x: 1, y: 1 });
      expect(res.approxEquals({ x: -3, y: 2 })).toBe(true);

      // Verify rotate matches post-multiplication with fromRotation
      const base = new Mat2(1, 2, 3, 4);
      const expected = Mat2.mul(base, Mat2.fromRotation(0.7));
      expect(base.clone().rotate(0.7).approxEquals(expected)).toBe(true);
    });

    it("lerps element-wise between two matrices", () => {
      const m = new Mat2(0, 10, 20, 30).lerp({ m00: 10, m10: 20, m01: 30, m11: 40 }, 0.25);
      expect(m).toEqual({ m00: 2.5, m10: 12.5, m01: 22.5, m11: 32.5 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals, approxEquals, isIdentity, isZero, isFinite, and toString", () => {
      const a = new Mat2(1, 2, 3, 4);
      expect(a.equals({ m00: 1, m10: 2, m01: 3, m11: 4 })).toBe(true);
      expect(a.equals({ m00: 1, m10: 2, m01: 3, m11: 4.0000001 })).toBe(false);
      expect(a.approxEquals({ m00: 1, m10: 2, m01: 3, m11: 4 + 5e-7 })).toBe(true);
      expect(a.approxEquals({ m00: 1, m10: 2, m01: 3, m11: 4 + 5e-6 })).toBe(false);

      expect(new Mat2().isIdentity()).toBe(true);
      expect(new Mat2(1 + 1e-7, 0, 0, 1 - 1e-7).isIdentity(1e-6)).toBe(true);
      expect(new Mat2(0, 0, 0, 0).isZero()).toBe(true);
      expect(new Mat2(1e-7, -1e-7, 0, 0).isZero(1e-6)).toBe(true);
      expect(new Mat2(1, Number.NaN, 0, 1).isFinite()).toBe(false);
      expect(a.toString()).toBe("Mat2(1, 2, 3, 4)");
    });
  });

  describe("static out-parameter methods and aliasing safety", () => {
    it("writes into provided out matrix without mutating inputs", () => {
      const a = new Mat2(1, 2, 3, 4);
      const b = new Mat2(5, 6, 7, 8);
      const out = new Mat2();

      expect(Mat2.add(a, b, out)).toBe(out);
      expect(out).toEqual({ m00: 6, m10: 8, m01: 10, m11: 12 });
      expect(a).toEqual({ m00: 1, m10: 2, m01: 3, m11: 4 });
      expect(b).toEqual({ m00: 5, m10: 6, m01: 7, m11: 8 });

      expect(Mat2.sub(b, a, out)).toEqual({ m00: 4, m10: 4, m01: 4, m11: 4 });
      expect(Mat2.addScaled(a, b, 2, out)).toEqual({ m00: 11, m10: 14, m01: 17, m11: 20 });
      expect(Mat2.mul(a, b, out)).toEqual({ m00: 23, m10: 34, m01: 31, m11: 46 });
      expect(Mat2.scale(a, 3, out)).toEqual({ m00: 3, m10: 6, m01: 9, m11: 12 });
      expect(Mat2.negate(a, out)).toEqual({ m00: -1, m10: -2, m01: -3, m11: -4 });
      expect(Mat2.transpose(a, out)).toEqual({ m00: 1, m10: 3, m01: 2, m11: 4 });
      expect(Mat2.adjoint(a, out)).toEqual({ m00: 4, m10: -2, m01: -3, m11: 1 });
      expect(Mat2.lerp(a, b, 0.5, out)).toEqual({ m00: 3, m10: 4, m01: 5, m11: 6 });
      expect(Mat2.scaleBy(a, { x: 2, y: 3 }, out)).toEqual({ m00: 2, m10: 4, m01: 9, m11: 12 });
      expect(Mat2.invert(Mat2.ZERO, out)).toEqual({ m00: 0, m10: 0, m01: 0, m11: 0 });
    });

    it("is safe when out aliases an input operand", () => {
      const a = new Mat2(1, 2, 3, 4);
      expect(Mat2.mul(a, a, a)).toBe(a);
      expect(a).toEqual({ m00: 7, m10: 10, m01: 15, m11: 22 });

      const t = new Mat2(1, 2, 3, 4);
      expect(Mat2.transpose(t, t)).toBe(t);
      expect(t).toEqual({ m00: 1, m10: 3, m01: 2, m11: 4 });

      const adj = new Mat2(1, 2, 3, 4);
      expect(Mat2.adjoint(adj, adj)).toBe(adj);
      expect(adj).toEqual({ m00: 4, m10: -2, m01: -3, m11: 1 });

      const inv = new Mat2(4, 2, 7, 6);
      expect(Mat2.invert(inv, inv)).toBe(inv);
      expect(Mat2.mul({ m00: 4, m10: 2, m01: 7, m11: 6 }, inv).isIdentity(1e-6)).toBe(true);

      const rot = new Mat2();
      expect(Mat2.rotate(rot, Math.PI / 2, rot)).toBe(rot);
      expect(Mat2.transformVec2(rot, Vec2.RIGHT).approxEquals(Vec2.UP)).toBe(true);
    });

    it("provides static constructors and scalar helpers for ReadonlyMat2 inputs", () => {
      expect(Mat2.from({ m00: 1, m10: 2, m01: 3, m11: 4 })).toEqual({
        m00: 1,
        m10: 2,
        m01: 3,
        m11: 4,
      });
      expect(Mat2.fromRowMajor(1, 3, 2, 4)).toEqual({ m00: 1, m10: 2, m01: 3, m11: 4 });
      expect(Mat2.fromColumns({ x: 1, y: 2 }, { x: 3, y: 4 })).toEqual({
        m00: 1,
        m10: 2,
        m01: 3,
        m11: 4,
      });
      expect(Mat2.fromRows({ x: 1, y: 3 }, { x: 2, y: 4 })).toEqual({
        m00: 1,
        m10: 2,
        m01: 3,
        m11: 4,
      });

      const m = { m00: 1, m10: 2, m01: 3, m11: 4 };
      expect(Mat2.determinant(m)).toBe(-2);
      expect(Mat2.trace(m)).toBe(5);
      expect(Mat2.frobeniusNorm(m)).toBeCloseTo(Math.hypot(1, 2, 3, 4));
      expect(Mat2.equals(m, { m00: 1, m10: 2, m01: 3, m11: 4 })).toBe(true);
      expect(Mat2.approxEquals(m, { m00: 1, m10: 2, m01: 3, m11: 4 + 1e-7 })).toBe(true);
    });

    it("supports WebGL2 std140 toPaddedArray and fromPaddedArray", () => {
      const m = new Mat2(1, 2, 3, 4);
      expect(m.toPaddedArray()).toEqual([1, 2, 0, 0, 3, 4, 0, 0]);

      const buf = new Float32Array(12);
      buf.fill(99);
      const ret = m.toPaddedArray(buf, 2);
      expect(ret).toBe(buf);
      expect(Array.from(buf)).toEqual([99, 99, 1, 2, 0, 0, 3, 4, 0, 0, 99, 99]);

      expect(Mat2.fromPaddedArray(buf, 2).equals(m)).toBe(true);
      const out = new Mat2();
      expect(out.fromPaddedArray(buf, 2)).toBe(out);
      expect(out.equals(m)).toBe(true);
    });

    it("solves 2x2 linear systems via instance and static solve()", () => {
      // [3 1; 2 4] * [2; -1] = [5; 0]
      const m = new Mat2(3, 2, 1, 4);
      const b = new Vec2(5, 0);

      const x1 = m.solve(b);
      expect(x1).not.toBeNull();
      expect(x1!.x).toBeCloseTo(2, 12);
      expect(x1!.y).toBeCloseTo(-1, 12);

      // Reused out parameter and aliasing out === b
      const alias = new Vec2(5, 0);
      expect(Mat2.solve(m, alias, alias)).toBe(alias);
      expect(alias.x).toBeCloseTo(2, 12);
      expect(alias.y).toBeCloseTo(-1, 12);

      // Singular matrix returns null without mutating out
      const singular = new Mat2(1, 2, 2, 4);
      const untouched = new Vec2(7, 8);
      expect(singular.solve(b, untouched)).toBeNull();
      expect(untouched).toEqual({ x: 7, y: 8 });
    });
  });
});
