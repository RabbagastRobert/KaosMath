import { describe, expect, it } from "vitest";

import { Ray2D } from "../../../src/geometry/2d/Ray2D.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Vec2 } from "../../../src/linear/Vec2.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";

describe("Ray2D", () => {
  describe("construction and constants", () => {
    it("defaults to origin=(0, 0) and direction=(1, 0)", () => {
      const r = new Ray2D();
      expect(r.origin).toEqual({ x: 0, y: 0 });
      expect(r.direction).toEqual({ x: 1, y: 0 });
      expect(r.equals(Ray2D.UNIT_X)).toBe(true);
    });

    it("deep-copies constructor arguments", () => {
      const o = new Vec2(1, 2);
      const d = new Vec2(3, 4);
      const r = new Ray2D(o, d);
      o.set(99, 99);
      d.set(99, 99);
      expect(r.origin).toEqual({ x: 1, y: 2 });
      expect(r.direction).toEqual({ x: 3, y: 4 });
    });

    it("exposes STRIDE, EPSILON, and deeply frozen UNIT_X / UNIT_Y", () => {
      expect(Ray2D.STRIDE).toBe(4);
      expect(Ray2D.EPSILON).toBeGreaterThan(0);

      expect(Object.isFrozen(Ray2D.UNIT_X)).toBe(true);
      expect(Object.isFrozen(Ray2D.UNIT_X.origin)).toBe(true);
      expect(Object.isFrozen(Ray2D.UNIT_X.direction)).toBe(true);
      expect(Ray2D.UNIT_X.origin).toEqual({ x: 0, y: 0 });
      expect(Ray2D.UNIT_X.direction).toEqual({ x: 1, y: 0 });

      expect(Object.isFrozen(Ray2D.UNIT_Y)).toBe(true);
      expect(Object.isFrozen(Ray2D.UNIT_Y.origin)).toBe(true);
      expect(Object.isFrozen(Ray2D.UNIT_Y.direction)).toBe(true);
      expect(Ray2D.UNIT_Y.origin).toEqual({ x: 0, y: 0 });
      expect(Ray2D.UNIT_Y.direction).toEqual({ x: 0, y: 1 });
    });
  });

  describe("setters, copying, and cloning", () => {
    it("supports set, setOrigin, setOriginVec, setDirection, setDirectionVec with chaining", () => {
      const r = new Ray2D();
      expect(r.set({ x: 2, y: 3 }, { x: 0, y: -1 })).toBe(r);
      expect(r.origin).toEqual({ x: 2, y: 3 });
      expect(r.direction).toEqual({ x: 0, y: -1 });

      expect(r.setOrigin(5, 6)).toBe(r);
      expect(r.origin).toEqual({ x: 5, y: 6 });

      expect(r.setOriginVec({ x: -1, y: -2 })).toBe(r);
      expect(r.origin).toEqual({ x: -1, y: -2 });

      expect(r.setDirection(3, 4)).toBe(r);
      expect(r.direction).toEqual({ x: 3, y: 4 });

      expect(r.setDirectionVec({ x: 0, y: 1 })).toBe(r);
      expect(r.direction).toEqual({ x: 0, y: 1 });
    });

    it("supports fromPoints for distinct and coincident points", () => {
      const r = new Ray2D();
      expect(r.fromPoints({ x: 1, y: 1 }, { x: 4, y: 5 })).toBe(r);
      expect(r.origin).toEqual({ x: 1, y: 1 });
      expect(r.direction.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);

      // Coincident points -> zero direction
      r.fromPoints({ x: 2, y: 3 }, { x: 2, y: 3 });
      expect(r.origin).toEqual({ x: 2, y: 3 });
      expect(r.direction).toEqual({ x: 0, y: 0 });

      const out = new Ray2D();
      const s = Ray2D.fromPoints({ x: 0, y: 0 }, { x: 0, y: -5 }, out);
      expect(s).toBe(out);
      expect(s.origin).toEqual({ x: 0, y: 0 });
      expect(s.direction).toEqual({ x: 0, y: -1 });
    });

    it("supports copy, clone, and static from", () => {
      const src = new Ray2D({ x: 1, y: 2 }, { x: 0, y: 1 });
      const cloned = src.clone();
      expect(cloned).not.toBe(src);
      expect(cloned.equals(src)).toBe(true);
      cloned.setOrigin(10, 20);
      expect(src.origin).toEqual({ x: 1, y: 2 });

      const target = new Ray2D();
      expect(target.copy(src)).toBe(target);
      expect(target.equals(src)).toBe(true);

      const out = new Ray2D();
      expect(Ray2D.from(src, out)).toBe(out);
      expect(out.equals(src)).toBe(true);
      expect(Ray2D.from(src).equals(src)).toBe(true);
    });
  });

  describe("array and SoA serialization", () => {
    it("round-trips toArray and fromArray with default and non-zero offsets", () => {
      const r = new Ray2D({ x: 1.5, y: -2.5 }, { x: 0.6, y: 0.8 });
      expect(r.toArray()).toEqual([1.5, -2.5, 0.6, 0.8]);

      const buf = new Float32Array(10);
      expect(r.toArray(buf, 3)).toBe(buf);
      expect(Array.from(buf.slice(3, 7))).toEqual([
        Math.fround(1.5),
        Math.fround(-2.5),
        Math.fround(0.6),
        Math.fround(0.8),
      ]);

      const restored = new Ray2D();
      expect(restored.fromArray(buf, 3)).toBe(restored);
      expect(restored.approxEquals(r, 1e-6)).toBe(true);

      const out = new Ray2D();
      expect(Ray2D.fromArray(buf, 3, out)).toBe(out);
      expect(out.approxEquals(r, 1e-6)).toBe(true);
      expect(Ray2D.fromArray([1, 2, 3, 4]).equals(new Ray2D({ x: 1, y: 2 }, { x: 3, y: 4 }))).toBe(
        true,
      );
    });

    it("round-trips toSoA and fromSoA at non-zero indices", () => {
      const r = new Ray2D({ x: 7, y: -3 }, { x: 0, y: 1 });
      const ox = new Float64Array(4);
      const oy = new Float64Array(4);
      const dx = new Float64Array(4);
      const dy = new Float64Array(4);

      expect(r.toSoA(ox, oy, dx, dy, 2)).toBe(r);
      expect(ox[2]).toBe(7);
      expect(oy[2]).toBe(-3);
      expect(dx[2]).toBe(0);
      expect(dy[2]).toBe(1);

      const restored = new Ray2D();
      expect(restored.fromSoA(ox, oy, dx, dy, 2)).toBe(restored);
      expect(restored.equals(r)).toBe(true);

      const out = new Ray2D();
      expect(Ray2D.fromSoA(ox, oy, dx, dy, 2, out)).toBe(out);
      expect(out.equals(r)).toBe(true);
      expect(Ray2D.fromSoA(ox, oy, dx, dy, 2).equals(r)).toBe(true);
    });
  });

  describe("transformations", () => {
    it("normalizes direction and handles zero-length direction as a no-op", () => {
      const r = new Ray2D({ x: 1, y: 2 }, { x: 3, y: 4 });
      expect(r.normalize()).toBe(r);
      expect(r.origin).toEqual({ x: 1, y: 2 });
      expect(r.direction.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);

      const zero = new Ray2D({ x: 1, y: 2 }, { x: 0, y: 0 });
      zero.normalize();
      expect(zero.direction).toEqual({ x: 0, y: 0 });

      // Static non-mutating
      const src = new Ray2D({ x: 0, y: 0 }, { x: 0, y: 5 });
      const out = new Ray2D();
      expect(Ray2D.normalize(src, out)).toBe(out);
      expect(out.direction).toEqual({ x: 0, y: 1 });
      expect(src.direction).toEqual({ x: 0, y: 5 });
    });

    it("supports recast (positive, negative, zero) and static recast", () => {
      const r = new Ray2D({ x: 1, y: 2 }, { x: 0.6, y: 0.8 });
      expect(r.recast(5)).toBe(r);
      expect(r.origin.approxEquals({ x: 4, y: 6 })).toBe(true);
      r.recast(-5);
      expect(r.origin.approxEquals({ x: 1, y: 2 })).toBe(true);

      const out = new Ray2D();
      const s = Ray2D.recast(Ray2D.UNIT_X, 10, out);
      expect(s).toBe(out);
      expect(s.origin).toEqual({ x: 10, y: 0 });
      expect(s.direction).toEqual({ x: 1, y: 0 });
    });

    it("supports lookAt for distinct and coincident targets", () => {
      const r = new Ray2D({ x: 2, y: 3 }, { x: 1, y: 0 });
      expect(r.lookAt({ x: 2, y: 13 })).toBe(r);
      expect(r.direction.approxEquals({ x: 0, y: 1 })).toBe(true);

      r.lookAt({ x: 2, y: 3 });
      expect(r.direction).toEqual({ x: 0, y: 0 });
    });

    it("supports translate (in-place and static)", () => {
      const r = new Ray2D({ x: 1, y: 2 }, { x: 0, y: 1 });
      expect(r.translate({ x: 3, y: -4 })).toBe(r);
      expect(r.origin).toEqual({ x: 4, y: -2 });
      expect(r.direction).toEqual({ x: 0, y: 1 });

      const out = new Ray2D();
      const s = Ray2D.translate(Ray2D.UNIT_Y, { x: 5, y: 6 }, out);
      expect(s).toBe(out);
      expect(s.origin).toEqual({ x: 5, y: 6 });
      expect(s.direction).toEqual({ x: 0, y: 1 });
    });

    it("supports transformByTransform2D (in-place and static, uniform and non-uniform scale)", () => {
      const t = new Transform2D({ x: 2, y: 3 }, Math.PI / 2, { x: 2, y: 2 });
      const r = new Ray2D({ x: 1, y: 0 }, { x: 1, y: 0 });
      expect(r.transformByTransform2D(t)).toBe(r);
      // (1, 0) * scale(2,2) -> (2, 0), rot90 -> (0, 2), + (2, 3) -> (2, 5)
      expect(r.origin.approxEquals({ x: 2, y: 5 })).toBe(true);
      expect(r.direction.approxEquals({ x: 0, y: 1 })).toBe(true);

      // Non-uniform scale re-normalizes direction
      const nonUniform = new Transform2D({ x: 0, y: 0 }, 0, { x: 3, y: 4 });
      const out = new Ray2D();
      const s = Ray2D.transformByTransform2D(
        new Ray2D({ x: 0, y: 0 }, { x: 1, y: 1 }),
        nonUniform,
        out,
      );
      expect(s).toBe(out);
      expect(s.direction.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);
    });

    it("supports transformByMat3 (in-place and static, translation, rotation, shear)", () => {
      const m = new Mat3(3, 0, 0, 0, 4, 0, 4, 5, 1);
      const r = new Ray2D({ x: 1, y: 1 }, { x: 1, y: 1 });
      expect(r.transformByMat3(m)).toBe(r);
      expect(r.origin).toEqual({ x: 7, y: 9 });
      expect(r.direction.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);

      const out = new Ray2D();
      const s = Ray2D.transformByMat3(Ray2D.UNIT_X, Mat3.fromRotation(Math.PI / 2), out);
      expect(s).toBe(out);
      expect(s.origin.approxEquals({ x: 0, y: 0 })).toBe(true);
      expect(s.direction.approxEquals({ x: 0, y: 1 })).toBe(true);
    });
  });

  describe("spatial queries", () => {
    it("evaluates points with at() and Ray2D.at() including out parameter", () => {
      const r = new Ray2D({ x: 1, y: 2 }, { x: 3, y: 4 });
      const out = new Vec2();
      expect(r.at(2, out)).toBe(out);
      expect(out).toEqual({ x: 7, y: 10 });
      expect(r.at(0)).toEqual({ x: 1, y: 2 });
      expect(r.at(-1)).toEqual({ x: -2, y: -2 });

      const out2 = new Vec2();
      expect(Ray2D.at(r, 0.5, out2)).toBe(out2);
      expect(out2).toEqual({ x: 2.5, y: 4 });
      expect(Ray2D.at(r, 1)).toEqual({ x: 4, y: 6 });
    });

    it("computes closestPointToPoint for ahead, behind, at-origin, non-unit, and zero direction", () => {
      const r = new Ray2D({ x: 1, y: 1 }, { x: 2, y: 0 }); // non-unit direction
      const out = new Vec2();

      // Ahead (t > 0)
      expect(r.closestPointToPoint({ x: 6, y: 4 }, out)).toBe(out);
      expect(out).toEqual({ x: 6, y: 1 });

      // Behind (t < 0) -> clamps to origin
      expect(r.closestPointToPoint({ x: -5, y: 4 })).toEqual({ x: 1, y: 1 });

      // Exactly at t = 0
      expect(r.closestPointToPoint({ x: 1, y: 5 })).toEqual({ x: 1, y: 1 });

      // Static call with out
      expect(Ray2D.closestPointToPoint(r, { x: 3, y: -2 }, out)).toBe(out);
      expect(out).toEqual({ x: 3, y: 1 });

      // Zero-length direction -> always returns origin
      const degen = new Ray2D({ x: 2, y: 3 }, { x: 0, y: 0 });
      expect(degen.closestPointToPoint({ x: 10, y: 20 })).toEqual({ x: 2, y: 3 });
    });

    it("computes distanceToPoint and distanceToPointSq (instance and static)", () => {
      const r = new Ray2D({ x: 0, y: 0 }, { x: 3, y: 0 }); // non-unit
      // Ahead
      expect(r.distanceToPointSq({ x: 5, y: 3 })).toBe(9);
      expect(r.distanceToPoint({ x: 5, y: 3 })).toBe(3);
      expect(Ray2D.distanceToPointSq(r, { x: 5, y: -4 })).toBe(16);
      expect(Ray2D.distanceToPoint(r, { x: 5, y: -4 })).toBe(4);

      // Behind origin
      expect(r.distanceToPointSq({ x: -3, y: 4 })).toBe(25);
      expect(r.distanceToPoint({ x: -3, y: 4 })).toBe(5);

      // On ray
      expect(r.distanceToPointSq({ x: 10, y: 0 })).toBe(0);
      expect(r.distanceToPoint({ x: 10, y: 0 })).toBe(0);

      // Zero-length direction
      const degen = new Ray2D({ x: 1, y: 1 }, { x: 0, y: 0 });
      expect(degen.distanceToPointSq({ x: 4, y: 5 })).toBe(25);
      expect(degen.distanceToPoint({ x: 4, y: 5 })).toBe(5);
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals (instance and static)", () => {
      const a = new Ray2D({ x: 1, y: 2 }, { x: 0, y: 1 });
      const b = new Ray2D({ x: 1, y: 2 }, { x: 0, y: 1 });
      expect(a.equals(b)).toBe(true);
      expect(Ray2D.equals(a, b)).toBe(true);

      expect(a.equals(new Ray2D({ x: 9, y: 2 }, { x: 0, y: 1 }))).toBe(false);
      expect(a.equals(new Ray2D({ x: 1, y: 9 }, { x: 0, y: 1 }))).toBe(false);
      expect(a.equals(new Ray2D({ x: 1, y: 2 }, { x: 9, y: 1 }))).toBe(false);
      expect(a.equals(new Ray2D({ x: 1, y: 2 }, { x: 0, y: 9 }))).toBe(false);

      const near = new Ray2D({ x: 1 + 1e-7, y: 2 - 1e-7 }, { x: 1e-7, y: 1 - 1e-7 });
      expect(a.approxEquals(near)).toBe(true);
      expect(Ray2D.approxEquals(a, near)).toBe(true);
      expect(a.approxEquals(near, 1e-9)).toBe(false);
      expect(Ray2D.approxEquals(a, near, 1e-9)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const r = new Ray2D({ x: 1, y: 2 }, { x: 3, y: 4 });
      expect(r.isFinite()).toBe(true);
      expect(new Ray2D({ x: Number.NaN, y: 0 }, { x: 1, y: 0 }).isFinite()).toBe(false);
      expect(new Ray2D({ x: 0, y: Infinity }, { x: 1, y: 0 }).isFinite()).toBe(false);
      expect(new Ray2D({ x: 0, y: 0 }, { x: -Infinity, y: 0 }).isFinite()).toBe(false);
      expect(new Ray2D({ x: 0, y: 0 }, { x: 1, y: Number.NaN }).isFinite()).toBe(false);

      expect(r.toString()).toBe("Ray2D(origin=(1, 2), direction=(3, 4))");
    });
  });
});
