import { describe, expect, it } from "vitest";

import { Circle } from "../../../src/geometry/2d/Circle.js";
import { AABB2D } from "../../../src/geometry/2d/AABB2D.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";
import { Vec2 } from "../../../src/linear/Vec2.js";

describe("AABB2D", () => {
  describe("construction and constants", () => {
    it("defaults to min (0, 0) and max (0, 0)", () => {
      const r = new AABB2D();
      expect(r.min).toEqual({ x: 0, y: 0 });
      expect(r.max).toEqual({ x: 0, y: 0 });
      expect(r.isEmpty()).toBe(false);
    });

    it("initializes with cloned min and max vectors", () => {
      const min = new Vec2(1, 2);
      const max = new Vec2(5, 8);
      const r = new AABB2D(min, max);
      expect(r.min).toEqual({ x: 1, y: 2 });
      expect(r.max).toEqual({ x: 5, y: 8 });

      min.set(99, 99);
      max.set(99, 99);
      expect(r.min).toEqual({ x: 1, y: 2 });
      expect(r.max).toEqual({ x: 5, y: 8 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(AABB2D.ZERO.min).toEqual({ x: 0, y: 0 });
      expect(AABB2D.ZERO.max).toEqual({ x: 0, y: 0 });
      expect(Object.isFrozen(AABB2D.ZERO)).toBe(true);
      expect(Object.isFrozen(AABB2D.ZERO.min)).toBe(true);
      expect(Object.isFrozen(AABB2D.ZERO.max)).toBe(true);

      expect(AABB2D.UNIT.min).toEqual({ x: 0, y: 0 });
      expect(AABB2D.UNIT.max).toEqual({ x: 1, y: 1 });
      expect(Object.isFrozen(AABB2D.UNIT)).toBe(true);
      expect(Object.isFrozen(AABB2D.UNIT.min)).toBe(true);
      expect(Object.isFrozen(AABB2D.UNIT.max)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, makeEmpty, copy, and clone", () => {
      const r = new AABB2D();
      expect(r.set({ x: 1, y: 2 }, { x: 3, y: 4 })).toBe(r);
      expect(r.min).toEqual({ x: 1, y: 2 });
      expect(r.max).toEqual({ x: 3, y: 4 });

      expect(r.setMin(5, 6)).toBe(r);
      expect(r.min).toEqual({ x: 5, y: 6 });

      expect(r.setMinVec({ x: 2, y: 3 })).toBe(r);
      expect(r.min).toEqual({ x: 2, y: 3 });

      expect(r.setMax(7, 8)).toBe(r);
      expect(r.max).toEqual({ x: 7, y: 8 });

      expect(r.setMaxVec({ x: 9, y: 10 })).toBe(r);
      expect(r.max).toEqual({ x: 9, y: 10 });

      const cloned = r.clone();
      expect(cloned).not.toBe(r);
      expect(cloned.min).not.toBe(r.min);
      expect(cloned.max).not.toBe(r.max);
      expect(cloned.equals(r)).toBe(true);

      expect(r.makeEmpty()).toBe(r);
      expect(r.isEmpty()).toBe(true);
      expect(r.min).toEqual({ x: Infinity, y: Infinity });
      expect(r.max).toEqual({ x: -Infinity, y: -Infinity });

      expect(r.zero()).toBe(r);
      expect(r.isEmpty()).toBe(false);
      expect(r.equals(AABB2D.ZERO)).toBe(true);

      expect(r.copy(cloned)).toBe(r);
      expect(r.equals(cloned)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 0, 1, 2, 10, 20, 0]);
      const r = new AABB2D();

      expect(r.fromArray(buf, 2)).toBe(r);
      expect(r.min).toEqual({ x: 1, y: 2 });
      expect(r.max).toEqual({ x: 10, y: 20 });

      r.set({ x: 3, y: 4 }, { x: 8, y: 12 });
      expect(r.toArray()).toEqual([3, 4, 8, 12]);
      expect(r.toArray(buf, 1)).toBe(buf);
      expect(Array.from(buf.slice(1, 5))).toEqual([3, 4, 8, 12]);
      expect(AABB2D.fromArray(buf, 1).equals(r)).toBe(true);

      const minXs = new Float32Array([0, 5]);
      const minYs = new Float32Array([0, 6]);
      const maxXs = new Float32Array([0, 15]);
      const maxYs = new Float32Array([0, 16]);

      expect(r.fromSoA(minXs, minYs, maxXs, maxYs, 1)).toBe(r);
      expect(r.min).toEqual({ x: 5, y: 6 });
      expect(r.max).toEqual({ x: 15, y: 16 });

      r.set({ x: 1, y: 2 }, { x: 3, y: 4 });
      expect(r.toSoA(minXs, minYs, maxXs, maxYs, 0)).toBe(r);
      expect([minXs[0], minYs[0], maxXs[0], maxYs[0]]).toEqual([1, 2, 3, 4]);
      expect(AABB2D.fromSoA(minXs, minYs, maxXs, maxYs, 0).equals(r)).toBe(true);
    });
  });

  describe("construction helpers and metrics", () => {
    it("constructs from position+size, center+size, center+halfExtents, points, and circle", () => {
      const r = new AABB2D();

      expect(r.fromPositionSize({ x: 2, y: 3 }, { x: 4, y: 6 })).toBe(r);
      expect(r.min).toEqual({ x: 2, y: 3 });
      expect(r.max).toEqual({ x: 6, y: 9 });

      expect(r.fromCenterSize({ x: 5, y: 5 }, { x: 4, y: 6 })).toBe(r);
      expect(r.min).toEqual({ x: 3, y: 2 });
      expect(r.max).toEqual({ x: 7, y: 8 });

      expect(r.fromCenterHalfExtents({ x: 1, y: 2 }, { x: 3, y: 4 })).toBe(r);
      expect(r.min).toEqual({ x: -2, y: -2 });
      expect(r.max).toEqual({ x: 4, y: 6 });

      expect(r.fromPoints([]).isEmpty()).toBe(true);
      r.fromPoints([
        { x: 3, y: -1 },
        { x: -2, y: 5 },
        { x: 1, y: 2 },
      ]);
      expect(r.min).toEqual({ x: -2, y: -1 });
      expect(r.max).toEqual({ x: 3, y: 5 });

      r.fromCircle(new Circle({ x: 2, y: 3 }, 4));
      expect(r.min).toEqual({ x: -2, y: -1 });
      expect(r.max).toEqual({ x: 6, y: 7 });

      expect(r.fromCircle(new Circle().makeEmpty()).isEmpty()).toBe(true);
    });

    it("computes width, height, area, perimeter, center, size, and halfExtents", () => {
      const r = new AABB2D({ x: 2, y: 4 }, { x: 8, y: 14 });
      const out = new Vec2();

      expect(r.width()).toBe(6);
      expect(r.height()).toBe(10);
      expect(r.area()).toBe(60);
      expect(r.perimeter()).toBe(32);

      expect(r.getCenter(out)).toBe(out);
      expect(out).toEqual({ x: 5, y: 9 });
      expect(r.getSize(out)).toEqual({ x: 6, y: 10 });
      expect(r.getHalfExtents(out)).toEqual({ x: 3, y: 5 });

      const empty = new AABB2D().makeEmpty();
      expect(empty.width()).toBe(0);
      expect(empty.height()).toBe(0);
      expect(empty.area()).toBe(0);
      expect(empty.perimeter()).toBe(0);
      expect(empty.getCenter(out)).toEqual({ x: 0, y: 0 });
      expect(empty.getSize(out)).toEqual({ x: 0, y: 0 });
      expect(empty.getHalfExtents(out)).toEqual({ x: 0, y: 0 });
    });
  });

  describe("transformations and bounding operations", () => {
    it("supports translate, scale, scaleBy, expandByScalar, and expandByVec", () => {
      const r = new AABB2D({ x: 0, y: 0 }, { x: 4, y: 6 });

      expect(r.translate({ x: 2, y: -1 })).toBe(r);
      expect(r.min).toEqual({ x: 2, y: -1 });
      expect(r.max).toEqual({ x: 6, y: 5 });

      // Scale around center (4, 2) by |-2| = 2 => size (8, 12)
      expect(r.scale(-2)).toBe(r);
      expect(r.min).toEqual({ x: 0, y: -4 });
      expect(r.max).toEqual({ x: 8, y: 8 });

      // scaleBy around center (4, 2) by (0.5, -0.25) => size (4, 3)
      expect(r.scaleBy({ x: 0.5, y: -0.25 })).toBe(r);
      expect(r.min).toEqual({ x: 2, y: 0.5 });
      expect(r.max).toEqual({ x: 6, y: 3.5 });

      expect(r.expandByScalar(1)).toBe(r);
      expect(r.min).toEqual({ x: 1, y: -0.5 });
      expect(r.max).toEqual({ x: 7, y: 4.5 });

      // Over-shrinking collapses to center rather than becoming empty
      expect(r.expandByScalar(-10)).toBe(r);
      expect(r.isEmpty()).toBe(false);
      expect(r.min).toEqual({ x: 4, y: 2 });
      expect(r.max).toEqual({ x: 4, y: 2 });

      expect(r.expandByVec({ x: 3, y: 2 })).toBe(r);
      expect(r.min).toEqual({ x: 1, y: 0 });
      expect(r.max).toEqual({ x: 7, y: 4 });

      expect(r.expandByVec({ x: -10, y: -1 })).toBe(r);
      expect(r.min).toEqual({ x: 4, y: 1 });
      expect(r.max).toEqual({ x: 4, y: 3 });

      const empty = new AABB2D().makeEmpty();
      empty
        .translate({ x: 1, y: 2 })
        .scale(2)
        .scaleBy({ x: 2, y: 3 })
        .expandByScalar(5)
        .expandByVec({ x: 1, y: 1 });
      expect(empty.isEmpty()).toBe(true);
    });

    it("supports expandByPoint, union, and intersect", () => {
      const r = new AABB2D().makeEmpty();
      r.expandByPoint({ x: 2, y: 3 });
      expect(r.min).toEqual({ x: 2, y: 3 });
      expect(r.max).toEqual({ x: 2, y: 3 });

      r.expandByPoint({ x: -1, y: 7 });
      expect(r.min).toEqual({ x: -1, y: 3 });
      expect(r.max).toEqual({ x: 2, y: 7 });

      const a = new AABB2D({ x: 0, y: 0 }, { x: 4, y: 4 });
      const b = new AABB2D({ x: 2, y: 1 }, { x: 6, y: 5 });
      const empty = new AABB2D().makeEmpty();

      expect(a.clone().union(b)).toEqual(new AABB2D({ x: 0, y: 0 }, { x: 6, y: 5 }));
      expect(a.clone().union(empty).equals(a)).toBe(true);
      expect(empty.clone().union(a).equals(a)).toBe(true);

      expect(a.clone().intersect(b)).toEqual(new AABB2D({ x: 2, y: 1 }, { x: 4, y: 4 }));
      expect(
        a
          .clone()
          .intersect(new AABB2D({ x: 5, y: 5 }, { x: 6, y: 6 }))
          .isEmpty(),
      ).toBe(true);
      expect(a.clone().intersect(empty).isEmpty()).toBe(true);
      expect(empty.clone().intersect(a).isEmpty()).toBe(true);
    });

    it("transforms by Transform2D and Mat3 consistently", () => {
      const t = new Transform2D({ x: 10, y: -5 }, Math.PI / 2, { x: 2, y: -3 });
      const m = t.toMat3(new Mat3());

      const r1 = new AABB2D({ x: 1, y: 2 }, { x: 3, y: 5 }).transformByTransform2D(t);
      const r2 = new AABB2D({ x: 1, y: 2 }, { x: 3, y: 5 }).transformByMat3(m);

      // Compute exact AABB from the 4 transformed corners
      const corners = [
        t.transformPoint({ x: 1, y: 2 }),
        t.transformPoint({ x: 3, y: 2 }),
        t.transformPoint({ x: 3, y: 5 }),
        t.transformPoint({ x: 1, y: 5 }),
      ];
      const expected = AABB2D.fromPoints(corners);

      expect(r1.approxEquals(expected)).toBe(true);
      expect(r2.approxEquals(expected)).toBe(true);

      const empty = new AABB2D().makeEmpty();
      expect(empty.transformByTransform2D(t).isEmpty()).toBe(true);
      expect(empty.transformByMat3(m).isEmpty()).toBe(true);
    });

    it("interpolates with lerp", () => {
      const a = new AABB2D({ x: 0, y: 2 }, { x: 4, y: 6 });
      const b = new AABB2D({ x: 4, y: 6 }, { x: 8, y: 14 });
      expect(a.lerp(b, 0.25)).toBe(a);
      expect(a.min).toEqual({ x: 1, y: 3 });
      expect(a.max).toEqual({ x: 5, y: 8 });
    });
  });

  describe("spatial queries", () => {
    it("computes signedDistanceToPoint, distanceToPoint, clampPoint, and getParameter", () => {
      const r = new AABB2D({ x: 0, y: 0 }, { x: 10, y: 6 });

      expect(r.signedDistanceToPoint({ x: 5, y: 3 })).toBe(-3);
      expect(r.signedDistanceToPoint({ x: 2, y: 3 })).toBe(-2);
      expect(r.signedDistanceToPoint({ x: 10, y: 3 })).toBe(0);
      expect(r.signedDistanceToPoint({ x: 13, y: 3 })).toBe(3);
      expect(r.signedDistanceToPoint({ x: 13, y: 10 })).toBeCloseTo(5);

      expect(r.distanceToPoint({ x: 5, y: 3 })).toBe(0);
      expect(r.distanceToPoint({ x: 10, y: 3 })).toBe(0);
      expect(r.distanceToPoint({ x: 13, y: 10 })).toBeCloseTo(5);

      const out = new Vec2();
      expect(r.clampPoint({ x: 5, y: 3 }, out)).toBe(out);
      expect(out).toEqual({ x: 5, y: 3 });
      expect(r.clampPoint({ x: -4, y: 12 }, out)).toEqual({ x: 0, y: 6 });

      // Aliasing out === p
      const p = new Vec2(15, -2);
      r.clampPoint(p, p);
      expect(p).toEqual({ x: 10, y: 0 });

      expect(r.getParameter({ x: 5, y: 3 }, out)).toEqual({ x: 0.5, y: 0.5 });
      expect(r.getParameter({ x: 0, y: 6 }, out)).toEqual({ x: 0, y: 1 });
      expect(new AABB2D({ x: 2, y: 2 }, { x: 2, y: 6 }).getParameter({ x: 5, y: 4 }, out)).toEqual({
        x: 0,
        y: 0.5,
      });

      const empty = new AABB2D().makeEmpty();
      expect(empty.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.clampPoint({ x: 5, y: 5 }, out)).toEqual({ x: 0, y: 0 });
      expect(empty.getParameter({ x: 5, y: 5 }, out)).toEqual({ x: 0, y: 0 });
    });
  });

  describe("comparisons, diagnostics, and static helpers", () => {
    it("supports equals, approxEquals, isFinite, and toString", () => {
      const a = new AABB2D({ x: 1, y: 2 }, { x: 3, y: 4 });
      const b = new AABB2D({ x: 1 + 1e-7, y: 2 - 1e-7 }, { x: 3 + 1e-7, y: 4 - 1e-7 });

      expect(a.equals({ min: { x: 1, y: 2 }, max: { x: 3, y: 4 } })).toBe(true);
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b)).toBe(true);
      expect(a.approxEquals(b, 1e-9)).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(new AABB2D().makeEmpty().isFinite()).toBe(false);
      expect(new AABB2D({ x: Number.NaN, y: 0 }, { x: 1, y: 1 }).isFinite()).toBe(false);

      expect(a.toString()).toBe("AABB2D(min=(1, 2), max=(3, 4))");
    });

    it("provides non-mutating static operations with optional out and aliasing safety", () => {
      const a = new AABB2D({ x: 0, y: 0 }, { x: 4, y: 4 });
      const b = new AABB2D({ x: 2, y: 2 }, { x: 6, y: 6 });
      const out = new AABB2D();
      const vOut = new Vec2();

      expect(AABB2D.from(a, out)).toBe(out);
      expect(out.equals(a)).toBe(true);

      expect(AABB2D.fromPositionSize({ x: 1, y: 2 }, { x: 3, y: 4 }, out).max).toEqual({
        x: 4,
        y: 6,
      });
      expect(AABB2D.fromCenterSize({ x: 2, y: 2 }, { x: 4, y: 4 }, out).equals(a)).toBe(true);
      expect(AABB2D.fromCenterHalfExtents({ x: 2, y: 2 }, { x: 2, y: 2 }, out).equals(a)).toBe(
        true,
      );
      expect(
        AABB2D.fromPoints(
          [
            { x: 0, y: 0 },
            { x: 4, y: 4 },
          ],
          out,
        ).equals(a),
      ).toBe(true);
      expect(AABB2D.fromCircle(new Circle({ x: 2, y: 2 }, 2), out).equals(a)).toBe(true);

      expect(AABB2D.translate(a, { x: 1, y: 2 }, out).min).toEqual({ x: 1, y: 2 });
      expect(a.min).toEqual({ x: 0, y: 0 });

      expect(AABB2D.scale(a, 2, out).width()).toBe(8);
      expect(AABB2D.scaleBy(a, { x: 2, y: 0.5 }, out).getSize(vOut)).toEqual({ x: 8, y: 2 });
      expect(AABB2D.expandByScalar(a, 1, out).width()).toBe(6);
      expect(AABB2D.expandByVec(a, { x: 1, y: 2 }, out).getSize(vOut)).toEqual({ x: 6, y: 8 });
      expect(AABB2D.expandByPoint(a, { x: 10, y: 0 }, out).max.x).toBe(10);

      // Union and intersect with out aliasing b
      const bUnion = b.clone();
      expect(AABB2D.union(a, bUnion, bUnion)).toBe(bUnion);
      expect(bUnion.equals({ min: { x: 0, y: 0 }, max: { x: 6, y: 6 } })).toBe(true);

      const bIntersect = b.clone();
      expect(AABB2D.intersect(a, bIntersect, bIntersect)).toBe(bIntersect);
      expect(bIntersect.equals({ min: { x: 2, y: 2 }, max: { x: 4, y: 4 } })).toBe(true);

      // Lerp with out aliasing b
      const bLerp = b.clone();
      expect(AABB2D.lerp(a, bLerp, 0.5, bLerp)).toBe(bLerp);
      expect(bLerp.equals({ min: { x: 1, y: 1 }, max: { x: 5, y: 5 } })).toBe(true);

      const t = new Transform2D({ x: 1, y: 2 }, 0, { x: 2, y: 2 });
      expect(AABB2D.transformByTransform2D(a, t, out).width()).toBe(8);
      expect(AABB2D.transformByMat3(a, t.toMat3(), out).width()).toBe(8);

      expect(AABB2D.getCenter(a, vOut)).toEqual({ x: 2, y: 2 });
      expect(AABB2D.getSize(a, vOut)).toEqual({ x: 4, y: 4 });
      expect(AABB2D.getHalfExtents(a, vOut)).toEqual({ x: 2, y: 2 });
      expect(AABB2D.clampPoint(a, { x: 10, y: -5 }, vOut)).toEqual({ x: 4, y: 0 });
      expect(AABB2D.getParameter(a, { x: 2, y: 1 }, vOut)).toEqual({ x: 0.5, y: 0.25 });

      // Static scalar & query helpers
      expect(AABB2D.width(a)).toBe(4);
      expect(AABB2D.height(a)).toBe(4);
      expect(AABB2D.area(a)).toBe(16);
      expect(AABB2D.perimeter(a)).toBe(16);
      expect(AABB2D.isEmpty(a)).toBe(false);
      expect(AABB2D.signedDistanceToPoint(a, { x: 2, y: 2 })).toBe(-2);
      expect(AABB2D.distanceToPoint(a, { x: 7, y: 2 })).toBe(3);
      expect(AABB2D.equals(a, { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } })).toBe(true);
      expect(AABB2D.approxEquals(a, { min: { x: 1e-7, y: 0 }, max: { x: 4, y: 4 } })).toBe(true);
    });
  });
});
