import { describe, expect, it } from "vitest";
import { Vec4 } from "../../src/linear/Vec4.js";

describe("Vec4", () => {
  describe("construction and constants", () => {
    it("defaults to (0, 0, 0, 0)", () => {
      const v = new Vec4();
      expect(v.x).toBe(0);
      expect(v.y).toBe(0);
      expect(v.z).toBe(0);
      expect(v.w).toBe(0);
    });

    it("initializes with given coordinates", () => {
      const v = new Vec4(1, -2, 3, -4);
      expect(v.x).toBe(1);
      expect(v.y).toBe(-2);
      expect(v.z).toBe(3);
      expect(v.w).toBe(-4);
    });

    it("provides frozen unit and zero constants", () => {
      expect(Vec4.ZERO).toEqual({ x: 0, y: 0, z: 0, w: 0 });
      expect(Vec4.ONE).toEqual({ x: 1, y: 1, z: 1, w: 1 });
      expect(Vec4.UNIT_X).toEqual({ x: 1, y: 0, z: 0, w: 0 });
      expect(Vec4.UNIT_Y).toEqual({ x: 0, y: 1, z: 0, w: 0 });
      expect(Vec4.UNIT_Z).toEqual({ x: 0, y: 0, z: 1, w: 0 });
      expect(Vec4.UNIT_W).toEqual({ x: 0, y: 0, z: 0, w: 1 });

      expect(Object.isFrozen(Vec4.ZERO)).toBe(true);
      expect(Object.isFrozen(Vec4.UNIT_W)).toBe(true);
    });
  });

  describe("assignment, cloning, and ECS buffer interop", () => {
    it("supports set, setScalar, zero, copy, and clone", () => {
      const v = new Vec4(1, 2, 3, 4);
      expect(v.set(5, 6, 7, 8)).toBe(v);
      expect(v).toEqual({ x: 5, y: 6, z: 7, w: 8 });

      expect(v.setScalar(9)).toBe(v);
      expect(v).toEqual({ x: 9, y: 9, z: 9, w: 9 });

      expect(v.zero()).toBe(v);
      expect(v).toEqual({ x: 0, y: 0, z: 0, w: 0 });

      expect(v.copy({ x: 3, y: 4, z: 5, w: 6 })).toBe(v);
      expect(v).toEqual({ x: 3, y: 4, z: 5, w: 6 });

      const c = v.clone();
      expect(c).not.toBe(v);
      expect(c).toEqual({ x: 3, y: 4, z: 5, w: 6 });
    });

    it("reads and writes interleaved AoS TypedArrays and plain arrays", () => {
      const buf = new Float32Array([1, 2, 3, 4, 10, 20, 30, 40, 50, 60, 70, 80]);
      const v = new Vec4();

      expect(v.fromArray(buf, 4)).toBe(v);
      expect(v).toEqual({ x: 10, y: 20, z: 30, w: 40 });

      v.set(7, 8, 9, 10);
      expect(v.toArray(buf, 8)).toBe(buf);
      expect(buf[8]).toBe(7);
      expect(buf[9]).toBe(8);
      expect(buf[10]).toBe(9);
      expect(buf[11]).toBe(10);

      expect(v.toArray()).toEqual([7, 8, 9, 10]);

      const staticVec = Vec4.fromArray(buf, 0);
      expect(staticVec).toEqual({ x: 1, y: 2, z: 3, w: 4 });

      const reused = new Vec4();
      expect(Vec4.fromArray(buf, 4, reused)).toBe(reused);
      expect(reused).toEqual({ x: 10, y: 20, z: 30, w: 40 });
    });

    it("reads and writes split SoA TypedArrays", () => {
      const xs = new Float64Array([1, 2, 3]);
      const ys = new Float64Array([10, 20, 30]);
      const zs = new Float64Array([100, 200, 300]);
      const ws = new Float64Array([1000, 2000, 3000]);
      const v = new Vec4();

      expect(v.fromSoA(xs, ys, zs, ws, 1)).toBe(v);
      expect(v).toEqual({ x: 2, y: 20, z: 200, w: 2000 });

      v.set(99, -42, 7, 1);
      expect(v.toSoA(xs, ys, zs, ws, 2)).toBe(v);
      expect(xs[2]).toBe(99);
      expect(ys[2]).toBe(-42);
      expect(zs[2]).toBe(7);
      expect(ws[2]).toBe(1);

      const out = new Vec4();
      expect(Vec4.fromSoA(xs, ys, zs, ws, 0, out)).toBe(out);
      expect(out).toEqual({ x: 1, y: 10, z: 100, w: 1000 });
    });

    it("supports zero-allocation ECS loop", () => {
      const xs = new Float32Array([0, 10]);
      const ys = new Float32Array([0, 20]);
      const zs = new Float32Array([0, 30]);
      const ws = new Float32Array([1, 1]);
      const delta = new Float32Array([2, 4, 6, 0, -4, 6, -8, 2]);
      const dt = 0.5;

      const a = new Vec4();
      const b = new Vec4();

      for (let i = 0; i < 2; i++) {
        a.fromSoA(xs, ys, zs, ws, i)
          .addScaled(b.fromArray(delta, i * 4), dt)
          .toSoA(xs, ys, zs, ws, i);
      }

      expect(Array.from(xs)).toEqual([1, 8]);
      expect(Array.from(ys)).toEqual([2, 23]);
      expect(Array.from(zs)).toEqual([3, 26]);
      expect(Array.from(ws)).toEqual([1, 2]);
    });
  });

  describe("in-place arithmetic", () => {
    it("supports add, addScalar, addScaled, sub, subScalar", () => {
      const v = new Vec4(1, 2, 3, 4);
      expect(v.add({ x: 3, y: 4, z: 5, w: 6 })).toBe(v);
      expect(v).toEqual({ x: 4, y: 6, z: 8, w: 10 });

      v.addScalar(2);
      expect(v).toEqual({ x: 6, y: 8, z: 10, w: 12 });

      v.addScaled({ x: 1, y: -2, z: 3, w: -1 }, 3);
      expect(v).toEqual({ x: 9, y: 2, z: 19, w: 9 });

      v.sub({ x: 4, y: 1, z: 9, w: 4 });
      expect(v).toEqual({ x: 5, y: 1, z: 10, w: 5 });

      v.subScalar(1);
      expect(v).toEqual({ x: 4, y: 0, z: 9, w: 4 });
    });

    it("supports mul, scale, div, divScalar, and IEEE 754 division by zero", () => {
      const v = new Vec4(2, 6, 8, 10);
      v.mul({ x: 3, y: 0.5, z: 0.25, w: 0.5 });
      expect(v).toEqual({ x: 6, y: 3, z: 2, w: 5 });

      v.scale(2);
      expect(v).toEqual({ x: 12, y: 6, z: 4, w: 10 });

      v.div({ x: 4, y: 2, z: 4, w: 5 });
      expect(v).toEqual({ x: 3, y: 3, z: 1, w: 2 });

      v.divScalar(2);
      expect(v).toEqual({ x: 1.5, y: 1.5, z: 0.5, w: 1 });

      const inf = new Vec4(1, 0, -1, 2).divScalar(0);
      expect(inf.x).toBe(Number.POSITIVE_INFINITY);
      expect(Number.isNaN(inf.y)).toBe(true);
      expect(inf.z).toBe(Number.NEGATIVE_INFINITY);
      expect(inf.w).toBe(Number.POSITIVE_INFINITY);

      const infVec = new Vec4(1, -1, 0, -2).div({ x: 0, y: 0, z: 0, w: 0 });
      expect(infVec.x).toBe(Number.POSITIVE_INFINITY);
      expect(infVec.y).toBe(Number.NEGATIVE_INFINITY);
      expect(Number.isNaN(infVec.z)).toBe(true);
      expect(infVec.w).toBe(Number.NEGATIVE_INFINITY);
    });

    it("supports negate, abs, floor, ceil, round, min, max, clamp, clampScalar", () => {
      expect(new Vec4(3, -4, 5, -6).negate()).toEqual({ x: -3, y: 4, z: -5, w: 6 });
      expect(new Vec4(-3, -4, -5, -6).abs()).toEqual({ x: 3, y: 4, z: 5, w: 6 });
      expect(new Vec4(1.9, -1.1, 2.5, -2.5).floor()).toEqual({ x: 1, y: -2, z: 2, w: -3 });
      expect(new Vec4(1.1, -1.9, 2.5, -2.5).ceil()).toEqual({ x: 2, y: -1, z: 3, w: -2 });
      expect(new Vec4(1.4, 1.6, -1.6, 2.4).round()).toEqual({ x: 1, y: 2, z: -2, w: 2 });

      expect(new Vec4(5, 2, 7, 1).min({ x: 3, y: 4, z: 6, w: 2 })).toEqual({
        x: 3,
        y: 2,
        z: 6,
        w: 1,
      });
      expect(new Vec4(5, 2, 7, 1).max({ x: 3, y: 4, z: 6, w: 2 })).toEqual({
        x: 5,
        y: 4,
        z: 7,
        w: 2,
      });
      expect(
        new Vec4(-5, 10, 3, 8).clamp({ x: 0, y: 1, z: 2, w: 3 }, { x: 4, y: 5, z: 6, w: 7 }),
      ).toEqual({ x: 0, y: 5, z: 3, w: 7 });
      expect(new Vec4(-5, 10, 2, 4).clampScalar(0, 3)).toEqual({ x: 0, y: 3, z: 2, w: 3 });
    });
  });

  describe("length, normalization, and distance", () => {
    it("computes lengthSq, length, manhattanLength", () => {
      const v = new Vec4(1, -2, 2, 4);
      expect(v.lengthSq()).toBe(25);
      expect(v.length()).toBe(5);
      expect(v.manhattanLength()).toBe(9);
    });

    it("normalizes non-zero vectors and safely preserves zero vectors", () => {
      const v = new Vec4(1, 2, 2, 4).normalize();
      expect(v.approxEquals({ x: 0.2, y: 0.4, z: 0.4, w: 0.8 })).toBe(true);

      const z = new Vec4(0, 0, 0, 0).normalize();
      expect(z).toEqual({ x: 0, y: 0, z: 0, w: 0 });
      expect(z.isFinite()).toBe(true);
    });

    it("normalizeAndGetLength returns original length and handles zero safely", () => {
      const v = new Vec4(1, 2, 2, 4);
      expect(v.normalizeAndGetLength()).toBeCloseTo(5, 12);
      expect(v.approxEquals({ x: 0.2, y: 0.4, z: 0.4, w: 0.8 })).toBe(true);

      const z = new Vec4(0, 0, 0, 0);
      expect(z.normalizeAndGetLength()).toBe(0);
      expect(z).toEqual({ x: 0, y: 0, z: 0, w: 0 });
    });

    it("supports setLength and clampLength with safe zero handling", () => {
      const v = new Vec4(1, 2, 2, 4).setLength(10);
      expect(v.approxEquals({ x: 2, y: 4, z: 4, w: 8 })).toBe(true);

      expect(new Vec4(0, 0, 0, 0).setLength(10)).toEqual({ x: 0, y: 0, z: 0, w: 0 });

      expect(
        new Vec4(1, 2, 2, 4).clampLength(1, 2.5).approxEquals({ x: 0.5, y: 1, z: 1, w: 2 }),
      ).toBe(true);
      expect(
        new Vec4(1, 2, 2, 4).clampLength(10, 20).approxEquals({ x: 2, y: 4, z: 4, w: 8 }),
      ).toBe(true);
      expect(new Vec4(1, 2, 2, 4).clampLength(1, 10)).toEqual({ x: 1, y: 2, z: 2, w: 4 });
      expect(new Vec4(0, 0, 0, 0).clampLength(1, 10)).toEqual({ x: 0, y: 0, z: 0, w: 0 });
    });

    it("computes dot and distances", () => {
      const a = new Vec4(1, 2, 3, 4);
      const b = new Vec4(2, 4, 5, 8);

      expect(a.dot(b)).toBe(57);
      expect(a.distanceToSq(b)).toBe(25);
      expect(a.distanceTo(b)).toBe(5);
      expect(a.manhattanDistanceTo(b)).toBe(9);
    });
  });

  describe("interpolation and movement", () => {
    it("lerps between two vectors", () => {
      const v = new Vec4(0, 10, 20, 30).lerp({ x: 10, y: 20, z: 40, w: 50 }, 0.25);
      expect(v).toEqual({ x: 2.5, y: 12.5, z: 25, w: 35 });
    });

    it("moves toward a target without overshooting", () => {
      const a = new Vec4(0, 0, 0, 0).moveTowards({ x: 1, y: 2, z: 2, w: 4 }, 2.5);
      expect(a.approxEquals({ x: 0.5, y: 1, z: 1, w: 2 })).toBe(true);

      const snapped = new Vec4(0, 0, 0, 0).moveTowards({ x: 1, y: 2, z: 2, w: 4 }, 10);
      expect(snapped).toEqual({ x: 1, y: 2, z: 2, w: 4 });

      const stationary = new Vec4(1, 2, 2, 4).moveTowards({ x: 1, y: 2, z: 2, w: 4 }, 5);
      expect(stationary).toEqual({ x: 1, y: 2, z: 2, w: 4 });
    });
  });

  describe("angles and geometry", () => {
    it("computes angleTo and project", () => {
      expect(new Vec4(1, 0, 0, 0).angleTo(Vec4.UNIT_W)).toBeCloseTo(Math.PI / 2);
      expect(new Vec4(0, 0, 0, 0).angleTo(Vec4.UNIT_W)).toBe(0);

      const projected = new Vec4(3, 4, 5, 6).project({ x: 0, y: 0, z: 0, w: 2 });
      expect(projected.approxEquals({ x: 0, y: 0, z: 0, w: 6 })).toBe(true);

      const zeroProj = new Vec4(3, 4, 5, 6).project(Vec4.ZERO);
      expect(zeroProj).toEqual({ x: 0, y: 0, z: 0, w: 0 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals, approxEquals, isZero, isFinite, toString", () => {
      const a = new Vec4(1, 2, 3, 4);
      expect(a.equals({ x: 1, y: 2, z: 3, w: 4 })).toBe(true);
      expect(a.equals({ x: 1, y: 2, z: 3, w: 4.0000001 })).toBe(false);
      expect(a.approxEquals({ x: 1, y: 2, z: 3, w: 4 + 5e-7 })).toBe(true);
      expect(a.approxEquals({ x: 1, y: 2, z: 3, w: 4 + 5e-6 })).toBe(false);

      expect(new Vec4(0, 0, 0, 0).isZero()).toBe(true);
      expect(new Vec4(1e-7, -1e-7, 1e-7, -1e-7).isZero(1e-6)).toBe(true);
      expect(new Vec4(1, 2, 3, Number.NaN).isFinite()).toBe(false);
      expect(a.toString()).toBe("Vec4(1, 2, 3, 4)");
    });
  });

  describe("static out-parameter methods and aliasing safety", () => {
    it("writes into provided out vector without mutating inputs", () => {
      const a = new Vec4(2, 3, 4, 5);
      const b = new Vec4(4, 5, 6, 7);
      const out = new Vec4();

      expect(Vec4.add(a, b, out)).toBe(out);
      expect(out).toEqual({ x: 6, y: 8, z: 10, w: 12 });
      expect(a).toEqual({ x: 2, y: 3, z: 4, w: 5 });
      expect(b).toEqual({ x: 4, y: 5, z: 6, w: 7 });

      expect(Vec4.sub(a, b, out)).toEqual({ x: -2, y: -2, z: -2, w: -2 });
      expect(Vec4.addScaled(a, b, 2, out)).toEqual({ x: 10, y: 13, z: 16, w: 19 });
      expect(Vec4.mul(a, b, out)).toEqual({ x: 8, y: 15, z: 24, w: 35 });
      expect(Vec4.scale(a, 3, out)).toEqual({ x: 6, y: 9, z: 12, w: 15 });
      expect(Vec4.lerp(a, b, 0.5, out)).toEqual({ x: 3, y: 4, z: 5, w: 6 });
      expect(Vec4.normalize(Vec4.ZERO, out)).toEqual({ x: 0, y: 0, z: 0, w: 0 });
    });

    it("is safe when out aliases an input operand", () => {
      const p = new Vec4(1, 2, 2, 4);
      expect(Vec4.normalize(p, p)).toBe(p);
      expect(p.approxEquals({ x: 0.2, y: 0.4, z: 0.4, w: 0.8 })).toBe(true);

      const q = new Vec4(3, 4, 5, 6);
      expect(Vec4.project(q, q, q)).toBe(q);
      expect(q.approxEquals({ x: 3, y: 4, z: 5, w: 6 })).toBe(true);
    });

    it("provides static scalar helpers for ReadonlyVec4 inputs", () => {
      expect(Vec4.dot({ x: 1, y: 2, z: 3, w: 4 }, { x: 5, y: 6, z: 7, w: 8 })).toBe(70);
      expect(Vec4.lengthSq({ x: 1, y: 2, z: 2, w: 4 })).toBe(25);
      expect(Vec4.length({ x: 1, y: 2, z: 2, w: 4 })).toBe(5);
      expect(Vec4.distanceSq({ x: 1, y: 1, z: 1, w: 1 }, { x: 2, y: 3, z: 3, w: 5 })).toBe(25);
      expect(Vec4.distance({ x: 1, y: 1, z: 1, w: 1 }, { x: 2, y: 3, z: 3, w: 5 })).toBe(5);
      expect(Vec4.angleBetween(Vec4.UNIT_X, Vec4.UNIT_W)).toBeCloseTo(Math.PI / 2);
      expect(Vec4.equals({ x: 1, y: 2, z: 3, w: 4 }, { x: 1, y: 2, z: 3, w: 4 })).toBe(true);
      expect(Vec4.approxEquals({ x: 1, y: 2, z: 3, w: 4 }, { x: 1, y: 2, z: 3, w: 4 + 1e-7 })).toBe(
        true,
      );
    });
  });
});
