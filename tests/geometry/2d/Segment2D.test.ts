import { describe, expect, it } from "vitest";

import { Segment2D } from "../../../src/geometry/2d/Segment2D.js";
import { Mat3 } from "../../../src/matrix/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";
import { Vec2 } from "../../../src/vector/Vec2.js";

describe("Segment2D", () => {
  describe("construction and constants", () => {
    it("defaults to start=(0, 0) and end=(0, 0)", () => {
      const s = new Segment2D();
      expect(s.start).toEqual({ x: 0, y: 0 });
      expect(s.end).toEqual({ x: 0, y: 0 });
    });

    it("clones input vectors", () => {
      const a = new Vec2(1, 2);
      const b = new Vec2(4, 6);
      const s = new Segment2D(a, b);
      a.set(9, 9);
      b.set(8, 8);
      expect(s.start).toEqual({ x: 1, y: 2 });
      expect(s.end).toEqual({ x: 4, y: 6 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(Segment2D.ZERO.start).toEqual({ x: 0, y: 0 });
      expect(Segment2D.ZERO.end).toEqual({ x: 0, y: 0 });
      expect(Object.isFrozen(Segment2D.ZERO)).toBe(true);
      expect(Object.isFrozen(Segment2D.ZERO.start)).toBe(true);
      expect(Object.isFrozen(Segment2D.ZERO.end)).toBe(true);

      expect(Segment2D.UNIT.start).toEqual({ x: 0, y: 0 });
      expect(Segment2D.UNIT.end).toEqual({ x: 1, y: 0 });
      expect(Object.isFrozen(Segment2D.UNIT)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, copy, clone, and array/SoA interop", () => {
      const s = new Segment2D();
      expect(s.set({ x: 1, y: 2 }, { x: 3, y: 4 })).toBe(s);
      expect(s.setStart(5, 6)).toBe(s);
      expect(s.setEnd(7, 8)).toBe(s);
      expect(s.setStartVec({ x: 1, y: 2 })).toBe(s);
      expect(s.setEndVec({ x: 4, y: 6 })).toBe(s);

      const c = s.clone();
      expect(c).not.toBe(s);
      expect(c.equals(s)).toBe(true);

      const buf = new Float32Array(6);
      expect(s.toArray()).toEqual([1, 2, 4, 6]);
      expect(s.toArray(buf, 1)).toBe(buf);
      expect(Segment2D.fromArray(buf, 1).equals(s)).toBe(true);

      const sx = new Float32Array(2);
      const sy = new Float32Array(2);
      const ex = new Float32Array(2);
      const ey = new Float32Array(2);
      s.toSoA(sx, sy, ex, ey, 1);
      expect(Segment2D.fromSoA(sx, sy, ex, ey, 1).equals(s)).toBe(true);

      expect(s.zero().equals(Segment2D.ZERO)).toBe(true);
      expect(s.copy(c).equals(c)).toBe(true);
    });
  });

  describe("metrics and derived geometry", () => {
    it("computes length, lengthSq, delta, center, direction, normal, and at", () => {
      const s = new Segment2D({ x: 1, y: 2 }, { x: 4, y: 6 });
      expect(s.length()).toBe(5);
      expect(s.lengthSq()).toBe(25);
      expect(s.delta()).toEqual({ x: 3, y: 4 });
      expect(s.getCenter()).toEqual({ x: 2.5, y: 4 });
      expect(s.getDirection().approxEquals({ x: 0.6, y: 0.8 })).toBe(true);
      expect(s.getNormal().approxEquals({ x: -0.8, y: 0.6 })).toBe(true);
      expect(s.at(0.5)).toEqual({ x: 2.5, y: 4 });

      const deg = new Segment2D({ x: 2, y: 2 }, { x: 2, y: 2 });
      expect(deg.getDirection()).toEqual({ x: 0, y: 0 });
      expect(deg.getNormal()).toEqual({ x: 0, y: 0 });
    });
  });

  describe("transformations and spatial queries", () => {
    it("supports flip, translate, scale, transformByTransform2D, transformByMat3, lerp", () => {
      const s = new Segment2D({ x: 0, y: 0 }, { x: 2, y: 0 });
      expect(s.flip().equals({ start: { x: 2, y: 0 }, end: { x: 0, y: 0 } })).toBe(true);
      s.flip();

      s.translate({ x: 1, y: 2 });
      expect(s.equals({ start: { x: 1, y: 2 }, end: { x: 3, y: 2 } })).toBe(true);

      s.scale(2);
      expect(s.equals({ start: { x: 0, y: 2 }, end: { x: 4, y: 2 } })).toBe(true);

      const t = new Transform2D({ x: 10, y: 0 }, Math.PI / 2, { x: 1, y: 1 });
      const transformed = Segment2D.transformByTransform2D(Segment2D.UNIT, t);
      expect(transformed.approxEquals({ start: { x: 10, y: 0 }, end: { x: 10, y: 1 } })).toBe(true);

      const m = Mat3.fromTranslation(3, 4);
      expect(
        Segment2D.transformByMat3(Segment2D.UNIT, m).equals({
          start: { x: 3, y: 4 },
          end: { x: 4, y: 4 },
        }),
      ).toBe(true);

      const lerped = Segment2D.lerp(Segment2D.ZERO, Segment2D.UNIT, 0.5);
      expect(lerped.equals({ start: { x: 0, y: 0 }, end: { x: 0.5, y: 0 } })).toBe(true);
    });

    it("computes closestPoint and distanceToPoint", () => {
      const s = new Segment2D({ x: 0, y: 0 }, { x: 10, y: 0 });
      expect(s.closestPointToPointParameter({ x: 5, y: 3 })).toBe(0.5);
      expect(s.closestPointToPointParameter({ x: 15, y: 3 }, true)).toBe(1);
      expect(s.closestPointToPointParameter({ x: 15, y: 3 }, false)).toBe(1.5);
      expect(s.closestPointToPoint({ x: 5, y: 3 })).toEqual({ x: 5, y: 0 });
      expect(s.closestPointToPoint({ x: -2, y: 4 })).toEqual({ x: 0, y: 0 });
      expect(s.distanceToPoint({ x: 5, y: 3 })).toBe(3);
      expect(s.distanceToPointSq({ x: -3, y: 4 })).toBe(25);
      expect(s.isFinite()).toBe(true);
      expect(s.toString()).toContain("Segment2D(");
    });
  });
});
