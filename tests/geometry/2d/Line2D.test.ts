import { describe, expect, it } from "vitest";

import { Line2D } from "../../../src/geometry/2d/Line2D.js";
import { Mat3 } from "../../../src/matrix/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";
import { Vec2 } from "../../../src/vector/Vec2.js";

describe("Line2D", () => {
  describe("construction and constants", () => {
    it("defaults to start=(0, 0) and end=(0, 0)", () => {
      const l = new Line2D();
      expect(l.start).toEqual({ x: 0, y: 0 });
      expect(l.end).toEqual({ x: 0, y: 0 });
    });

    it("clones input vectors", () => {
      const a = new Vec2(1, 2);
      const b = new Vec2(4, 6);
      const l = new Line2D(a, b);
      a.set(9, 9);
      b.set(8, 8);
      expect(l.start).toEqual({ x: 1, y: 2 });
      expect(l.end).toEqual({ x: 4, y: 6 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(Line2D.ZERO.start).toEqual({ x: 0, y: 0 });
      expect(Line2D.ZERO.end).toEqual({ x: 0, y: 0 });
      expect(Object.isFrozen(Line2D.ZERO)).toBe(true);
      expect(Object.isFrozen(Line2D.ZERO.start)).toBe(true);
      expect(Object.isFrozen(Line2D.ZERO.end)).toBe(true);

      expect(Line2D.UNIT.start).toEqual({ x: 0, y: 0 });
      expect(Line2D.UNIT.end).toEqual({ x: 1, y: 0 });
      expect(Object.isFrozen(Line2D.UNIT)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, copy, clone, and array/SoA interop", () => {
      const l = new Line2D();
      expect(l.set({ x: 1, y: 2 }, { x: 3, y: 4 })).toBe(l);
      expect(l.setStart(5, 6)).toBe(l);
      expect(l.setEnd(7, 8)).toBe(l);
      expect(l.setStartVec({ x: 1, y: 2 })).toBe(l);
      expect(l.setEndVec({ x: 4, y: 6 })).toBe(l);

      const c = l.clone();
      expect(c).not.toBe(l);
      expect(c.equals(l)).toBe(true);

      const buf = new Float32Array(6);
      expect(l.toArray()).toEqual([1, 2, 4, 6]);
      expect(l.toArray(buf, 1)).toBe(buf);
      expect(Line2D.fromArray(buf, 1).equals(l)).toBe(true);

      const sx = new Float32Array(2);
      const sy = new Float32Array(2);
      const ex = new Float32Array(2);
      const ey = new Float32Array(2);
      l.toSoA(sx, sy, ex, ey, 1);
      expect(Line2D.fromSoA(sx, sy, ex, ey, 1).equals(l)).toBe(true);

      expect(l.zero().equals(Line2D.ZERO)).toBe(true);
      expect(l.copy(c).equals(c)).toBe(true);
    });
  });

  describe("metrics and derived geometry", () => {
    it("computes length, lengthSq, delta, center, direction, normal, and at", () => {
      const l = new Line2D({ x: 1, y: 2 }, { x: 4, y: 6 });
      expect(l.length()).toBe(5);
      expect(l.lengthSq()).toBe(25);
      expect(l.delta()).toEqual({ x: 3, y: 4 });
      expect(l.getCenter()).toEqual({ x: 2.5, y: 4 });
      expect(l.getDirection().approxEquals({ x: 0.6, y: 0.8 })).toBe(true);
      expect(l.getNormal().approxEquals({ x: -0.8, y: 0.6 })).toBe(true);
      expect(l.at(0.5)).toEqual({ x: 2.5, y: 4 });

      const deg = new Line2D({ x: 2, y: 2 }, { x: 2, y: 2 });
      expect(deg.getDirection()).toEqual({ x: 0, y: 0 });
      expect(deg.getNormal()).toEqual({ x: 0, y: 0 });
    });
  });

  describe("transformations and spatial queries", () => {
    it("supports flip, translate, scale, transformByTransform2D, transformByMat3, lerp", () => {
      const l = new Line2D({ x: 0, y: 0 }, { x: 2, y: 0 });
      expect(l.flip().equals({ start: { x: 2, y: 0 }, end: { x: 0, y: 0 } })).toBe(true);
      l.flip();

      l.translate({ x: 1, y: 2 });
      expect(l.equals({ start: { x: 1, y: 2 }, end: { x: 3, y: 2 } })).toBe(true);

      l.scale(2);
      expect(l.equals({ start: { x: 0, y: 2 }, end: { x: 4, y: 2 } })).toBe(true);

      const t = new Transform2D({ x: 10, y: 0 }, Math.PI / 2, { x: 1, y: 1 });
      const transformed = Line2D.transformByTransform2D(Line2D.UNIT, t);
      expect(transformed.approxEquals({ start: { x: 10, y: 0 }, end: { x: 10, y: 1 } })).toBe(true);

      const m = Mat3.fromTranslation(3, 4);
      expect(
        Line2D.transformByMat3(Line2D.UNIT, m).equals({
          start: { x: 3, y: 4 },
          end: { x: 4, y: 4 },
        }),
      ).toBe(true);

      const lerped = Line2D.lerp(Line2D.ZERO, Line2D.UNIT, 0.5);
      expect(lerped.equals({ start: { x: 0, y: 0 }, end: { x: 0.5, y: 0 } })).toBe(true);
    });

    it("computes closestPoint and distanceToPoint", () => {
      const l = new Line2D({ x: 0, y: 0 }, { x: 10, y: 0 });
      expect(l.closestPointToPointParameter({ x: 5, y: 3 })).toBe(0.5);
      expect(l.closestPointToPointParameter({ x: 15, y: 3 }, true)).toBe(1);
      expect(l.closestPointToPointParameter({ x: 15, y: 3 }, false)).toBe(1.5);
      expect(l.closestPointToPoint({ x: 5, y: 3 })).toEqual({ x: 5, y: 0 });
      expect(l.closestPointToPoint({ x: -2, y: 4 })).toEqual({ x: 0, y: 0 });
      expect(l.distanceToPoint({ x: 5, y: 3 })).toBe(3);
      expect(l.distanceToPointSq({ x: -3, y: 4 })).toBe(25);
      expect(l.isFinite()).toBe(true);
      expect(l.toString()).toContain("Line2D(");
    });
  });
});
