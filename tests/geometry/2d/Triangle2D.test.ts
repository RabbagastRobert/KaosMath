import { describe, expect, it } from "vitest";

import { Triangle2D } from "../../../src/geometry/2d/Triangle2D.js";
import { Mat3 } from "../../../src/matrix/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";

describe("Triangle2D", () => {
  describe("construction and constants", () => {
    it("defaults to zero and provides frozen ZERO and UNIT", () => {
      const t = new Triangle2D();
      expect(t.equals(Triangle2D.ZERO)).toBe(true);
      expect(Object.isFrozen(Triangle2D.UNIT)).toBe(true);
      expect(Object.isFrozen(Triangle2D.UNIT.a)).toBe(true);
      expect(Triangle2D.area(Triangle2D.UNIT)).toBe(0.5);
      expect(Triangle2D.isCCW(Triangle2D.UNIT)).toBe(true);
    });
  });

  describe("metrics, barycentric, and buffer interop", () => {
    it("computes signedArea, area, perimeter, midpoint, and barycoords", () => {
      const t = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 0, y: 3 });
      expect(t.signedArea()).toBe(6);
      expect(t.area()).toBe(6);
      expect(t.perimeter()).toBe(12);
      expect(t.isCCW()).toBe(true);
      expect(t.getMidpoint().approxEquals({ x: 4 / 3, y: 1 })).toBe(true);

      expect(t.getBarycoord({ x: 0, y: 0 }).approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
      expect(t.getBarycoord({ x: 4, y: 0 }).approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);
      expect(t.getBarycoord({ x: 0, y: 3 }).approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);
      expect(t.getBarycoord(t.getMidpoint()).approxEquals({ x: 1 / 3, y: 1 / 3, z: 1 / 3 })).toBe(
        true,
      );

      expect(Triangle2D.ZERO.a).toEqual({ x: 0, y: 0 });
      expect(Triangle2D.getBarycoord(Triangle2D.ZERO, { x: 1, y: 1 })).toEqual({
        x: 0,
        y: 0,
        z: 0,
      });

      const buf = new Float32Array(6);
      t.toArray(buf);
      expect(Triangle2D.fromArray(buf).equals(t)).toBe(true);
    });
  });

  describe("transformations and spatial queries", () => {
    it("supports flip, translate, scale, transform, and closest/signed distance", () => {
      const t = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 0, y: 3 });
      t.flip();
      expect(t.isCCW()).toBe(false);
      expect(t.signedArea()).toBe(-6);
      expect(t.area()).toBe(6);
      t.flip();

      expect(t.closestPointToPoint({ x: 1, y: 1 })).toEqual({ x: 1, y: 1 });
      expect(t.closestPointToPoint({ x: -1, y: -1 })).toEqual({ x: 0, y: 0 });
      expect(t.closestPointToPoint({ x: 2, y: -2 })).toEqual({ x: 2, y: 0 });
      expect(t.distanceToPoint({ x: 2, y: -2 })).toBe(2);
      expect(t.distanceToPoint({ x: 1, y: 1 })).toBe(0);

      expect(t.signedDistanceToPoint({ x: 1, y: 1 })).toBeLessThan(0);
      expect(t.signedDistanceToPoint({ x: 2, y: 0 })).toBe(0);
      expect(t.signedDistanceToPoint({ x: 2, y: -2 })).toBe(2);

      const tr = new Transform2D({ x: 1, y: 2 }, 0, { x: 2, y: 2 });
      const moved = Triangle2D.transformByTransform2D(Triangle2D.UNIT, tr);
      expect(moved.area()).toBeCloseTo(2);

      const m = Mat3.fromTranslation(5, 5);
      expect(Triangle2D.transformByMat3(Triangle2D.UNIT, m).a).toEqual({ x: 5, y: 5 });
      expect(t.isFinite()).toBe(true);
      expect(t.toString()).toContain("Triangle2D(");
    });
  });
});
