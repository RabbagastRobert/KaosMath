import { describe, expect, it } from "vitest";

import { AABB2D } from "../../../src/geometry/2d/AABB2D.js";
import { Triangle2D } from "../../../src/geometry/2d/Triangle2D.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Vec2 } from "../../../src/linear/Vec2.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";

describe("Triangle2D", () => {
  describe("construction and constants", () => {
    it("defaults to zero and provides deeply frozen ZERO and UNIT", () => {
      const t = new Triangle2D();
      expect(t.equals(Triangle2D.ZERO)).toBe(true);
      expect(Triangle2D.STRIDE).toBe(6);
      expect(Triangle2D.EPSILON).toBeGreaterThan(0);

      expect(Object.isFrozen(Triangle2D.ZERO)).toBe(true);
      expect(Object.isFrozen(Triangle2D.ZERO.a)).toBe(true);
      expect(Object.isFrozen(Triangle2D.ZERO.b)).toBe(true);
      expect(Object.isFrozen(Triangle2D.ZERO.c)).toBe(true);

      expect(Object.isFrozen(Triangle2D.UNIT)).toBe(true);
      expect(Object.isFrozen(Triangle2D.UNIT.a)).toBe(true);
      expect(Object.isFrozen(Triangle2D.UNIT.b)).toBe(true);
      expect(Object.isFrozen(Triangle2D.UNIT.c)).toBe(true);
      expect(Triangle2D.area(Triangle2D.UNIT)).toBe(0.5);
      expect(Triangle2D.isCCW(Triangle2D.UNIT)).toBe(true);
    });

    it("deep-copies constructor vertex arguments", () => {
      const a = new Vec2(1, 2);
      const b = new Vec2(3, 4);
      const c = new Vec2(5, 6);
      const t = new Triangle2D(a, b, c);
      a.set(99, 99);
      b.set(99, 99);
      c.set(99, 99);
      expect(t.a).toEqual({ x: 1, y: 2 });
      expect(t.b).toEqual({ x: 3, y: 4 });
      expect(t.c).toEqual({ x: 5, y: 6 });
    });
  });

  describe("setters, zero, copying, and cloning", () => {
    it("supports set, setA/B/C, setAVec/BVec/CVec, zero, copy, clone, and static from", () => {
      const t = new Triangle2D();
      expect(t.set({ x: 1, y: 2 }, { x: 3, y: 4 }, { x: 5, y: 6 })).toBe(t);
      expect(t.setA(10, 20)).toBe(t);
      expect(t.a).toEqual({ x: 10, y: 20 });
      expect(t.setAVec({ x: 1, y: 1 })).toBe(t);
      expect(t.a).toEqual({ x: 1, y: 1 });

      expect(t.setB(30, 40)).toBe(t);
      expect(t.b).toEqual({ x: 30, y: 40 });
      expect(t.setBVec({ x: 2, y: 2 })).toBe(t);
      expect(t.b).toEqual({ x: 2, y: 2 });

      expect(t.setC(50, 60)).toBe(t);
      expect(t.c).toEqual({ x: 50, y: 60 });
      expect(t.setCVec({ x: 3, y: 3 })).toBe(t);
      expect(t.c).toEqual({ x: 3, y: 3 });

      const cloned = t.clone();
      expect(cloned).not.toBe(t);
      expect(cloned.equals(t)).toBe(true);
      cloned.setA(99, 99);
      expect(t.a).toEqual({ x: 1, y: 1 });

      expect(t.zero()).toBe(t);
      expect(t.equals(Triangle2D.ZERO)).toBe(true);

      expect(t.copy(Triangle2D.UNIT)).toBe(t);
      expect(t.equals(Triangle2D.UNIT)).toBe(true);

      const out = new Triangle2D();
      expect(Triangle2D.from(Triangle2D.UNIT, out)).toBe(out);
      expect(out.equals(Triangle2D.UNIT)).toBe(true);
      expect(Triangle2D.from(Triangle2D.UNIT).equals(Triangle2D.UNIT)).toBe(true);
    });
  });

  describe("array and SoA serialization", () => {
    it("round-trips toArray and fromArray with default and non-zero offsets", () => {
      const t = new Triangle2D({ x: 1, y: 2 }, { x: 3, y: 4 }, { x: 5, y: 6 });
      expect(t.toArray()).toEqual([1, 2, 3, 4, 5, 6]);

      const buf = new Float32Array(12);
      expect(t.toArray(buf, 4)).toBe(buf);
      expect(Array.from(buf.slice(4, 10))).toEqual([1, 2, 3, 4, 5, 6]);

      const restored = new Triangle2D();
      expect(restored.fromArray(buf, 4)).toBe(restored);
      expect(restored.equals(t)).toBe(true);

      const out = new Triangle2D();
      expect(Triangle2D.fromArray(buf, 4, out)).toBe(out);
      expect(out.equals(t)).toBe(true);
      expect(Triangle2D.fromArray([1, 2, 3, 4, 5, 6]).equals(t)).toBe(true);
    });

    it("round-trips toSoA and fromSoA at non-zero indices", () => {
      const t = new Triangle2D({ x: -1, y: 2 }, { x: 3, y: -4 }, { x: 5, y: 6 });
      const aXs = new Float64Array(4);
      const aYs = new Float64Array(4);
      const bXs = new Float64Array(4);
      const bYs = new Float64Array(4);
      const cXs = new Float64Array(4);
      const cYs = new Float64Array(4);

      expect(t.toSoA(aXs, aYs, bXs, bYs, cXs, cYs, 2)).toBe(t);
      const restored = new Triangle2D();
      expect(restored.fromSoA(aXs, aYs, bXs, bYs, cXs, cYs, 2)).toBe(restored);
      expect(restored.equals(t)).toBe(true);

      const out = new Triangle2D();
      expect(Triangle2D.fromSoA(aXs, aYs, bXs, bYs, cXs, cYs, 2, out)).toBe(out);
      expect(out.equals(t)).toBe(true);
      expect(Triangle2D.fromSoA(aXs, aYs, bXs, bYs, cXs, cYs, 2).equals(t)).toBe(true);
    });
  });

  describe("metrics and barycentric coordinates", () => {
    it("computes signedArea, area, perimeter, isCCW, and getMidpoint (instance and static)", () => {
      const t = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 0, y: 3 });
      expect(t.signedArea()).toBe(6);
      expect(Triangle2D.signedArea(t)).toBe(6);
      expect(t.area()).toBe(6);
      expect(Triangle2D.area(t)).toBe(6);
      expect(t.perimeter()).toBe(12);
      expect(Triangle2D.perimeter(t)).toBe(12);
      expect(t.isCCW()).toBe(true);
      expect(Triangle2D.isCCW(t)).toBe(true);

      const midOut = new Vec2();
      expect(t.getMidpoint(midOut)).toBe(midOut);
      expect(midOut.approxEquals({ x: 4 / 3, y: 1 })).toBe(true);
      expect(Triangle2D.getMidpoint(t).approxEquals({ x: 4 / 3, y: 1 })).toBe(true);

      // Collinear triangle -> zero area, not CCW
      const col = new Triangle2D({ x: 0, y: 0 }, { x: 2, y: 0 }, { x: 5, y: 0 });
      expect(col.signedArea()).toBe(0);
      expect(col.area()).toBe(0);
      expect(col.isCCW()).toBe(false);
      expect(col.perimeter()).toBe(10);
    });

    it("computes barycentric coordinates for vertices, interior, exterior, and degenerate triangles", () => {
      const t = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 0, y: 3 });
      const out = new Vec3();

      expect(t.getBarycoord({ x: 0, y: 0 }, out)).toBe(out);
      expect(out.approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
      expect(t.getBarycoord({ x: 4, y: 0 }).approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);
      expect(t.getBarycoord({ x: 0, y: 3 }).approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);
      expect(t.getBarycoord(t.getMidpoint()).approxEquals({ x: 1 / 3, y: 1 / 3, z: 1 / 3 })).toBe(
        true,
      );

      // Outside point: sum is still 1, at least one coordinate negative
      const outside = Triangle2D.getBarycoord(t, { x: 4, y: 3 });
      expect(outside.x + outside.y + outside.z).toBeCloseTo(1);
      expect(outside.x).toBeLessThan(0);

      // Degenerate zero and collinear triangles -> (0, 0, 0)
      expect(Triangle2D.getBarycoord(Triangle2D.ZERO, { x: 1, y: 1 })).toEqual({
        x: 0,
        y: 0,
        z: 0,
      });
      const collinear = new Triangle2D({ x: 0, y: 0 }, { x: 2, y: 2 }, { x: 4, y: 4 });
      expect(collinear.getBarycoord({ x: 1, y: 1 })).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("transformations", () => {
    it("supports flip (in-place and static)", () => {
      const t = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 0, y: 3 });
      const flipped = Triangle2D.flip(t);
      expect(t.isCCW()).toBe(true);
      expect(flipped.isCCW()).toBe(false);
      expect(flipped.signedArea()).toBe(-6);
      expect(flipped.b).toEqual({ x: 0, y: 3 });
      expect(flipped.c).toEqual({ x: 4, y: 0 });

      expect(t.flip()).toBe(t);
      expect(t.equals(flipped)).toBe(true);
    });

    it("supports translate and scale around centroid (in-place and static)", () => {
      const t = new Triangle2D({ x: 0, y: 0 }, { x: 3, y: 0 }, { x: 0, y: 3 });
      const out = new Triangle2D();
      expect(Triangle2D.translate(t, { x: 2, y: -1 }, out)).toBe(out);
      expect(out.a).toEqual({ x: 2, y: -1 });
      expect(out.b).toEqual({ x: 5, y: -1 });
      expect(out.c).toEqual({ x: 2, y: 2 });
      expect(t.a).toEqual({ x: 0, y: 0 });

      const centroidBefore = t.getMidpoint();
      const scaled = Triangle2D.scale(t, 2, out);
      expect(scaled).toBe(out);
      expect(scaled.getMidpoint().approxEquals(centroidBefore)).toBe(true);
      expect(scaled.area()).toBeCloseTo(t.area() * 4);

      expect(t.translate({ x: 1, y: 1 }).scale(0)).toBe(t);
      expect(t.a.approxEquals({ x: 2, y: 2 })).toBe(true);
      expect(t.b.approxEquals({ x: 2, y: 2 })).toBe(true);
      expect(t.c.approxEquals({ x: 2, y: 2 })).toBe(true);
    });

    it("supports transformByTransform2D and transformByMat3 (in-place and static)", () => {
      const tr = new Transform2D({ x: 1, y: 2 }, Math.PI / 2, { x: 2, y: 3 });
      const out = new Triangle2D();
      const moved = Triangle2D.transformByTransform2D(Triangle2D.UNIT, tr, out);
      expect(moved).toBe(out);
      expect(moved.a.approxEquals({ x: 1, y: 2 })).toBe(true);
      expect(moved.b.approxEquals({ x: 1, y: 4 })).toBe(true);
      expect(moved.c.approxEquals({ x: -2, y: 2 })).toBe(true);
      expect(moved.area()).toBeCloseTo(3);

      const m = new Mat3(2, 0, 0, 0, 4, 0, 5, 6, 1);
      const t = Triangle2D.from(Triangle2D.UNIT);
      expect(t.transformByMat3(m)).toBe(t);
      expect(t.a).toEqual({ x: 5, y: 6 });
      expect(t.b).toEqual({ x: 7, y: 6 });
      expect(t.c).toEqual({ x: 5, y: 10 });

      const staticM = Triangle2D.transformByMat3(Triangle2D.UNIT, m, out);
      expect(staticM).toBe(out);
      expect(staticM.equals(t)).toBe(true);
    });

    it("supports lerp (in-place and static)", () => {
      const t1 = new Triangle2D({ x: 0, y: 0 }, { x: 2, y: 0 }, { x: 0, y: 2 });
      const t2 = new Triangle2D({ x: 2, y: 4 }, { x: 6, y: 4 }, { x: 2, y: 6 });
      const out = new Triangle2D();

      expect(Triangle2D.lerp(t1, t2, 0.5, out)).toBe(out);
      expect(out.a).toEqual({ x: 1, y: 2 });
      expect(out.b).toEqual({ x: 4, y: 2 });
      expect(out.c).toEqual({ x: 1, y: 4 });

      expect(t1.lerp(t2, 1)).toBe(t1);
      expect(t1.equals(t2)).toBe(true);
    });
  });

  describe("spatial queries", () => {
    it("computes closestPointToPoint across all 7 Voronoi regions and degenerate cases", () => {
      const t = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 0, y: 3 });
      const out = new Vec2();

      // 1. Vertex region outside A
      expect(t.closestPointToPoint({ x: -1, y: -2 }, out)).toBe(out);
      expect(out).toEqual({ x: 0, y: 0 });
      // 2. Vertex region outside B
      expect(t.closestPointToPoint({ x: 6, y: -1 })).toEqual({ x: 4, y: 0 });
      // 3. Edge region of AB
      expect(t.closestPointToPoint({ x: 2, y: -3 })).toEqual({ x: 2, y: 0 });
      // 4. Vertex region outside C
      expect(t.closestPointToPoint({ x: -1, y: 5 })).toEqual({ x: 0, y: 3 });
      // 5. Edge region of AC
      expect(t.closestPointToPoint({ x: -2, y: 1.5 })).toEqual({ x: 0, y: 1.5 });
      // 6. Edge region of BC (hypotenuse from (4,0) to (0,3), normal (3,4))
      const projBC = t.closestPointToPoint({ x: 2 + 3, y: 1.5 + 4 });
      expect(projBC.approxEquals({ x: 2, y: 1.5 })).toBe(true);
      // 7. Inside face region
      expect(t.closestPointToPoint({ x: 1, y: 1 })).toEqual({ x: 1, y: 1 });

      // Degenerate zero triangle
      expect(Triangle2D.closestPointToPoint(Triangle2D.ZERO, { x: 3, y: 4 })).toEqual({
        x: 0,
        y: 0,
      });

      // Degenerate collinear segment triangle
      const seg = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 2, y: 0 });
      expect(seg.closestPointToPoint({ x: 3, y: 2 }).approxEquals({ x: 3, y: 0 })).toBe(true);
    });

    it("computes distanceToPoint, distanceToPointSq, and signedDistanceToPoint for CCW, CW, and degenerate triangles", () => {
      const ccw = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 0, y: 3 });
      const cw = Triangle2D.flip(ccw);

      for (const tri of [ccw, cw]) {
        // Inside: distance = 0, signedDistance < 0
        expect(tri.distanceToPoint({ x: 1, y: 1 })).toBe(0);
        expect(tri.distanceToPointSq({ x: 1, y: 1 })).toBe(0);
        // Closest edge from (1, 1) to 3-4-5 triangle: hypotenuse is |(3*1 + 4*1 - 12)|/5 = 1, legs = 1
        expect(tri.signedDistanceToPoint({ x: 1, y: 1 })).toBeCloseTo(-1);

        // On edge & on vertex
        expect(tri.signedDistanceToPoint({ x: 2, y: 0 })).toBe(0);
        expect(tri.signedDistanceToPoint({ x: 0, y: 0 })).toBe(0);
        expect(tri.distanceToPointSq({ x: 2, y: 0 })).toBe(0);

        // Outside
        expect(tri.distanceToPoint({ x: 2, y: -2 })).toBe(2);
        expect(tri.distanceToPointSq({ x: 2, y: -2 })).toBe(4);
        expect(tri.signedDistanceToPoint({ x: 2, y: -2 })).toBe(2);

        // Outside near vertex A
        expect(tri.distanceToPointSq({ x: -3, y: -4 })).toBe(25);
        expect(tri.signedDistanceToPoint({ x: -3, y: -4 })).toBe(5);
      }

      // Degenerate zero-area triangle
      const zero = new Triangle2D({ x: 1, y: 1 }, { x: 1, y: 1 }, { x: 1, y: 1 });
      expect(zero.distanceToPointSq({ x: 4, y: 5 })).toBe(25);
      expect(zero.signedDistanceToPoint({ x: 4, y: 5 })).toBe(5);
      expect(zero.signedDistanceToPoint({ x: 1, y: 1 })).toBe(0);

      // Collinear segment triangle
      const col = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 2, y: 0 });
      expect(col.signedDistanceToPoint({ x: 2, y: 3 })).toBe(3);
      expect(col.signedDistanceToPoint({ x: 2, y: 0 })).toBe(0);
      expect(col.distanceToPointSq({ x: 2, y: 3 })).toBe(9);
    });

    it("computes getSupport and getBounds (instance and static)", () => {
      const t = new Triangle2D({ x: -1, y: 2 }, { x: 4, y: -3 }, { x: 1, y: 5 });
      const out = new Vec2();

      expect(t.getSupport({ x: -1, y: 0 }, out)).toBe(out);
      expect(out).toEqual({ x: -1, y: 2 });
      expect(t.getSupport({ x: 1, y: -1 })).toEqual({ x: 4, y: -3 });
      expect(Triangle2D.getSupport(t, { x: 0, y: 1 })).toEqual({ x: 1, y: 5 });

      const boundsOut = new AABB2D();
      expect(t.getBounds(boundsOut)).toBe(boundsOut);
      expect(boundsOut.min).toEqual({ x: -1, y: -3 });
      expect(boundsOut.max).toEqual({ x: 4, y: 5 });
      expect(Triangle2D.getBounds(t).equals(boundsOut)).toBe(true);
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals (instance and static)", () => {
      const t = new Triangle2D({ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 0, y: 1 });
      expect(t.equals(Triangle2D.UNIT)).toBe(true);
      expect(Triangle2D.equals(t, Triangle2D.UNIT)).toBe(true);

      expect(t.equals(new Triangle2D({ x: 9, y: 0 }, { x: 1, y: 0 }, { x: 0, y: 1 }))).toBe(false);
      expect(t.equals(new Triangle2D({ x: 0, y: 9 }, { x: 1, y: 0 }, { x: 0, y: 1 }))).toBe(false);
      expect(t.equals(new Triangle2D({ x: 0, y: 0 }, { x: 9, y: 0 }, { x: 0, y: 1 }))).toBe(false);
      expect(t.equals(new Triangle2D({ x: 0, y: 0 }, { x: 1, y: 9 }, { x: 0, y: 1 }))).toBe(false);
      expect(t.equals(new Triangle2D({ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 9, y: 1 }))).toBe(false);
      expect(t.equals(new Triangle2D({ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 0, y: 9 }))).toBe(false);

      const near = new Triangle2D({ x: 1e-7, y: 0 }, { x: 1, y: -1e-7 }, { x: 0, y: 1 + 1e-7 });
      expect(t.approxEquals(near)).toBe(true);
      expect(Triangle2D.approxEquals(t, near)).toBe(true);
      expect(t.approxEquals(near, 1e-9)).toBe(false);
      expect(Triangle2D.approxEquals(t, near, 1e-9)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const t = new Triangle2D({ x: 1, y: 2 }, { x: 3, y: 4 }, { x: 5, y: 6 });
      expect(t.isFinite()).toBe(true);
      expect(
        new Triangle2D({ x: Number.NaN, y: 0 }, { x: 1, y: 0 }, { x: 0, y: 1 }).isFinite(),
      ).toBe(false);
      expect(new Triangle2D({ x: 0, y: 0 }, { x: Infinity, y: 0 }, { x: 0, y: 1 }).isFinite()).toBe(
        false,
      );
      expect(
        new Triangle2D({ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 0, y: -Infinity }).isFinite(),
      ).toBe(false);

      expect(t.toString()).toBe("Triangle2D(a=(1, 2), b=(3, 4), c=(5, 6))");
    });
  });
});
