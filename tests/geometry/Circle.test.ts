import { describe, expect, it } from "vitest";

import { Circle } from "../../src/geometry/Circle.js";
import { Mat3 } from "../../src/matrix/Mat3.js";
import { Transform2D } from "../../src/transform/Transform2D.js";
import { Vec2 } from "../../src/vector/Vec2.js";

describe("Circle", () => {
  describe("construction and constants", () => {
    it("defaults to center (0, 0) and radius 0", () => {
      const c = new Circle();
      expect(c.center).toEqual({ x: 0, y: 0 });
      expect(c.radius).toBe(0);
      expect(c.isEmpty()).toBe(false);
    });

    it("initializes with a cloned center vector", () => {
      const center = new Vec2(3, 4);
      const c = new Circle(center, 5);
      expect(c.center).toEqual({ x: 3, y: 4 });
      expect(c.radius).toBe(5);

      center.set(99, 99);
      expect(c.center).toEqual({ x: 3, y: 4 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(Circle.ZERO.center).toEqual({ x: 0, y: 0 });
      expect(Circle.ZERO.radius).toBe(0);
      expect(Object.isFrozen(Circle.ZERO)).toBe(true);
      expect(Object.isFrozen(Circle.ZERO.center)).toBe(true);

      expect(Circle.UNIT.center).toEqual({ x: 0, y: 0 });
      expect(Circle.UNIT.radius).toBe(1);
      expect(Object.isFrozen(Circle.UNIT)).toBe(true);
      expect(Object.isFrozen(Circle.UNIT.center)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, makeEmpty, copy, and clone", () => {
      const c = new Circle();
      expect(c.set({ x: 1, y: 2 }, 3)).toBe(c);
      expect(c.center).toEqual({ x: 1, y: 2 });
      expect(c.radius).toBe(3);

      expect(c.setCenter(4, 5)).toBe(c);
      expect(c.center).toEqual({ x: 4, y: 5 });

      expect(c.setCenterVec({ x: 6, y: 7 })).toBe(c);
      expect(c.center).toEqual({ x: 6, y: 7 });

      expect(c.setRadius(8)).toBe(c);
      expect(c.radius).toBe(8);

      const cloned = c.clone();
      expect(cloned).not.toBe(c);
      expect(cloned.center).not.toBe(c.center);
      expect(cloned.equals(c)).toBe(true);

      expect(c.makeEmpty()).toBe(c);
      expect(c.isEmpty()).toBe(true);
      expect(c.center).toEqual({ x: 0, y: 0 });
      expect(c.radius).toBe(-1);

      expect(c.zero()).toBe(c);
      expect(c.isEmpty()).toBe(false);
      expect(c.equals(Circle.ZERO)).toBe(true);

      expect(c.copy(cloned)).toBe(c);
      expect(c.equals(cloned)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 0, 10, 20, 5.5, 0]);
      const c = new Circle();

      expect(c.fromArray(buf, 2)).toBe(c);
      expect(c.center).toEqual({ x: 10, y: 20 });
      expect(c.radius).toBe(5.5);

      c.set({ x: 1, y: 2 }, 3);
      expect(c.toArray()).toEqual([1, 2, 3]);
      expect(c.toArray(buf, 1)).toBe(buf);
      expect(Array.from(buf.slice(1, 4))).toEqual([1, 2, 3]);
      expect(Circle.fromArray(buf, 1).equals(c)).toBe(true);

      const xs = new Float32Array([0, 7]);
      const ys = new Float32Array([0, 8]);
      const radii = new Float32Array([0, 9]);

      expect(c.fromSoA(xs, ys, radii, 1)).toBe(c);
      expect(c.center).toEqual({ x: 7, y: 8 });
      expect(c.radius).toBe(9);

      c.set({ x: 1, y: 2 }, 3);
      expect(c.toSoA(xs, ys, radii, 0)).toBe(c);
      expect([xs[0], ys[0], radii[0]]).toEqual([1, 2, 3]);
      expect(Circle.fromSoA(xs, ys, radii, 0).equals(c)).toBe(true);
    });
  });

  describe("metrics", () => {
    it("computes diameter, circumference, and area", () => {
      const c = new Circle({ x: 1, y: 2 }, 3);
      expect(c.diameter()).toBe(6);
      expect(c.circumference()).toBeCloseTo(2 * Math.PI * 3);
      expect(c.area()).toBeCloseTo(Math.PI * 9);

      const empty = new Circle().makeEmpty();
      expect(empty.diameter()).toBe(0);
      expect(empty.circumference()).toBe(0);
      expect(empty.area()).toBe(0);
    });
  });

  describe("transformations and bounding operations", () => {
    it("supports translate, scale, and expandByScalar (with empty no-op)", () => {
      const c = new Circle({ x: 1, y: 2 }, 4);

      expect(c.translate({ x: 3, y: -1 })).toBe(c);
      expect(c.center).toEqual({ x: 4, y: 1 });
      expect(c.radius).toBe(4);

      expect(c.scale(-2)).toBe(c);
      expect(c.radius).toBe(8);

      expect(c.expandByScalar(2)).toBe(c);
      expect(c.radius).toBe(10);

      expect(c.expandByScalar(-15)).toBe(c);
      expect(c.radius).toBe(0);

      const empty = new Circle().makeEmpty();
      empty.translate({ x: 5, y: 5 }).scale(2).expandByScalar(3);
      expect(empty.isEmpty()).toBe(true);
      expect(empty.center).toEqual({ x: 0, y: 0 });
    });

    it("expands minimally to include points", () => {
      const c = new Circle().makeEmpty();

      c.expandByPoint({ x: 2, y: 3 });
      expect(c.center).toEqual({ x: 2, y: 3 });
      expect(c.radius).toBe(0);

      // Expand to (6, 3): minimal enclosing circle is center (4, 3), radius 2
      c.expandByPoint({ x: 6, y: 3 });
      expect(c.center.approxEquals({ x: 4, y: 3 })).toBe(true);
      expect(c.radius).toBeCloseTo(2);

      // Point already inside leaves circle unchanged
      c.expandByPoint({ x: 5, y: 3 });
      expect(c.center.approxEquals({ x: 4, y: 3 })).toBe(true);
      expect(c.radius).toBeCloseTo(2);
    });

    it("computes minimal union of two circles", () => {
      const a = new Circle({ x: 0, y: 0 }, 2);
      const b = new Circle({ x: 6, y: 0 }, 2);
      // Spans x in [-2, 8] => center (3, 0), radius 5
      expect(a.union(b)).toBe(a);
      expect(a.center.approxEquals({ x: 3, y: 0 })).toBe(true);
      expect(a.radius).toBeCloseTo(5);

      // Union when one contains the other
      const big = new Circle({ x: 0, y: 0 }, 10);
      const small = new Circle({ x: 2, y: 1 }, 3);
      expect(big.clone().union(small).equals(big)).toBe(true);
      expect(small.clone().union(big).equals(big)).toBe(true);

      // Concentric circles
      const c1 = new Circle({ x: 5, y: 5 }, 2);
      const c2 = new Circle({ x: 5, y: 5 }, 7);
      expect(c1.union(c2).equals(c2)).toBe(true);

      // Empty circle cases
      const empty = new Circle().makeEmpty();
      expect(c2.clone().union(empty).equals(c2)).toBe(true);
      expect(empty.clone().union(c2).equals(c2)).toBe(true);
    });

    it("fits circles with fromDiameter and fromPoints", () => {
      const c = new Circle().fromDiameter({ x: 0, y: 0 }, { x: 6, y: 8 });
      expect(c.center).toEqual({ x: 3, y: 4 });
      expect(c.radius).toBeCloseTo(5);

      expect(c.fromPoints([]).isEmpty()).toBe(true);

      c.fromPoints([{ x: 4, y: -2 }]);
      expect(c.center).toEqual({ x: 4, y: -2 });
      expect(c.radius).toBe(0);

      const pts = [
        { x: 0, y: 0 },
        { x: 4, y: 0 },
        { x: 4, y: 3 },
        { x: 0, y: 3 },
      ];
      c.fromPoints(pts);
      expect(c.center).toEqual({ x: 2, y: 1.5 });
      expect(c.radius).toBeCloseTo(2.5);
      for (const p of pts) {
        expect(c.containsPoint(p)).toBe(true);
      }
    });

    it("transforms by Transform2D and Mat3 consistently", () => {
      const t = new Transform2D({ x: 10, y: -5 }, Math.PI / 2, { x: 2, y: -3 });
      const m = t.toMat3(new Mat3());

      const c1 = new Circle({ x: 1, y: 2 }, 4).transformByTransform2D(t);
      const c2 = new Circle({ x: 1, y: 2 }, 4).transformByMat3(m);

      // Local (1, 2) * scale (2, -3) = (2, -6), rotated +90 deg = (6, 2), translated = (16, -3)
      // Radius scaled by max(|2|, |-3|) = 3 => 12
      expect(c1.center.approxEquals({ x: 16, y: -3 })).toBe(true);
      expect(c1.radius).toBeCloseTo(12);
      expect(c2.approxEquals(c1)).toBe(true);

      const empty = new Circle().makeEmpty();
      expect(empty.transformByTransform2D(t).isEmpty()).toBe(true);
      expect(empty.transformByMat3(m).isEmpty()).toBe(true);
    });

    it("interpolates with lerp", () => {
      const a = new Circle({ x: 0, y: 2 }, 4);
      const b = new Circle({ x: 10, y: 6 }, 8);
      expect(a.lerp(b, 0.25)).toBe(a);
      expect(a.center).toEqual({ x: 2.5, y: 3 });
      expect(a.radius).toBe(5);
    });
  });

  describe("spatial queries", () => {
    it("tests point containment, circle containment, and circle intersection", () => {
      const c = new Circle({ x: 1, y: 2 }, 5);

      expect(c.containsPoint({ x: 1, y: 2 })).toBe(true);
      expect(c.containsPoint({ x: 6, y: 2 })).toBe(true); // on boundary
      expect(c.containsPoint({ x: 6.01, y: 2 })).toBe(false);

      expect(c.containsCircle(new Circle({ x: 2, y: 2 }, 4))).toBe(true); // tangent inside
      expect(c.containsCircle(new Circle({ x: 2, y: 2 }, 4.1))).toBe(false);
      expect(c.containsCircle(new Circle({ x: 1, y: 2 }, 6))).toBe(false);

      expect(c.intersectsCircle(new Circle({ x: 9, y: 2 }, 3))).toBe(true); // tangent outside
      expect(c.intersectsCircle(new Circle({ x: 9, y: 2 }, 2.99))).toBe(false);
      expect(c.intersectsCircle(new Circle({ x: 1, y: 2 }, 1))).toBe(true);

      const empty = new Circle().makeEmpty();
      expect(empty.containsPoint({ x: 0, y: 0 })).toBe(false);
      expect(empty.containsCircle(c)).toBe(false);
      expect(c.containsCircle(empty)).toBe(false);
      expect(empty.intersectsCircle(c)).toBe(false);
      expect(c.intersectsCircle(empty)).toBe(false);
    });

    it("computes signedDistanceToPoint, distanceToPoint, clampPoint, and pointAtAngle", () => {
      const c = new Circle({ x: 1, y: 2 }, 5);

      expect(c.signedDistanceToPoint({ x: 1, y: 2 })).toBe(-5);
      expect(c.signedDistanceToPoint({ x: 6, y: 2 })).toBe(0);
      expect(c.signedDistanceToPoint({ x: 9, y: 2 })).toBe(3);

      expect(c.distanceToPoint({ x: 1, y: 2 })).toBe(0);
      expect(c.distanceToPoint({ x: 6, y: 2 })).toBe(0);
      expect(c.distanceToPoint({ x: 9, y: 2 })).toBe(3);

      const out = new Vec2();
      // Inside point stays unchanged
      expect(c.clampPoint({ x: 2, y: 3 }, out)).toBe(out);
      expect(out).toEqual({ x: 2, y: 3 });

      // Outside point projects onto boundary
      c.clampPoint({ x: 11, y: 2 }, out);
      expect(out.approxEquals({ x: 6, y: 2 })).toBe(true);

      // Aliasing out === p
      const p = new Vec2(1, 12);
      c.clampPoint(p, p);
      expect(p.approxEquals({ x: 1, y: 7 })).toBe(true);

      // pointAtAngle
      expect(c.pointAtAngle(0, out).approxEquals({ x: 6, y: 2 })).toBe(true);
      expect(c.pointAtAngle(Math.PI / 2, out).approxEquals({ x: 1, y: 7 })).toBe(true);
      expect(c.pointAtAngle(Math.PI, out).approxEquals({ x: -4, y: 2 })).toBe(true);

      // Empty circle
      const empty = new Circle().makeEmpty();
      expect(empty.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.clampPoint({ x: 5, y: 5 }, out)).toEqual({ x: 0, y: 0 });
      expect(empty.pointAtAngle(1, out)).toEqual({ x: 0, y: 0 });
    });
  });

  describe("comparisons, diagnostics, and static helpers", () => {
    it("supports equals, approxEquals, isFinite, and toString", () => {
      const a = new Circle({ x: 1, y: 2 }, 3);
      const b = new Circle({ x: 1 + 1e-7, y: 2 - 1e-7 }, 3 + 1e-7);

      expect(a.equals({ center: { x: 1, y: 2 }, radius: 3 })).toBe(true);
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b)).toBe(true);
      expect(a.approxEquals(b, 1e-9)).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(new Circle({ x: 0, y: 0 }, Number.NaN).isFinite()).toBe(false);
      expect(new Circle({ x: Infinity, y: 0 }, 1).isFinite()).toBe(false);

      expect(a.toString()).toBe("Circle(center=(1, 2), radius=3)");
    });

    it("provides non-mutating static operations with optional out and aliasing safety", () => {
      const a = new Circle({ x: 0, y: 0 }, 2);
      const b = new Circle({ x: 6, y: 0 }, 2);
      const out = new Circle();

      expect(Circle.from(a, out)).toBe(out);
      expect(out.equals(a)).toBe(true);

      expect(Circle.fromCenterRadius(3, 4, 5, out)).toBe(out);
      expect(out.equals({ center: { x: 3, y: 4 }, radius: 5 })).toBe(true);

      expect(Circle.fromDiameter({ x: 0, y: 0 }, { x: 4, y: 0 }, out).radius).toBe(2);
      expect(
        Circle.fromPoints(
          [
            { x: 0, y: 0 },
            { x: 4, y: 0 },
          ],
          out,
        ).radius,
      ).toBe(2);

      expect(Circle.translate(a, { x: 5, y: -2 }, out).center).toEqual({ x: 5, y: -2 });
      expect(a.center).toEqual({ x: 0, y: 0 });

      expect(Circle.scale(a, 3, out).radius).toBe(6);
      expect(Circle.expandByScalar(a, 1.5, out).radius).toBe(3.5);
      expect(Circle.expandByPoint(a, { x: 4, y: 0 }, out).radius).toBeCloseTo(3);

      // Union with out aliasing b
      const bAlias = b.clone();
      expect(Circle.union(a, bAlias, bAlias)).toBe(bAlias);
      expect(bAlias.center.approxEquals({ x: 3, y: 0 })).toBe(true);
      expect(bAlias.radius).toBeCloseTo(5);

      // Lerp with out aliasing b
      const bLerp = new Circle({ x: 10, y: 0 }, 6);
      expect(Circle.lerp(a, bLerp, 0.5, bLerp)).toBe(bLerp);
      expect(bLerp.center).toEqual({ x: 5, y: 0 });
      expect(bLerp.radius).toBe(4);

      const t = new Transform2D({ x: 1, y: 2 }, 0, { x: 2, y: 2 });
      expect(Circle.transformByTransform2D(a, t, out).radius).toBe(4);
      expect(Circle.transformByMat3(a, t.toMat3(), out).radius).toBe(4);

      const vOut = new Vec2();
      expect(Circle.clampPoint(a, { x: 10, y: 0 }, vOut)).toEqual({ x: 2, y: 0 });
      expect(Circle.pointAtAngle(a, 0, vOut)).toEqual({ x: 2, y: 0 });

      // Static scalar & query helpers
      expect(Circle.diameter(a)).toBe(4);
      expect(Circle.circumference(a)).toBeCloseTo(4 * Math.PI);
      expect(Circle.area(a)).toBeCloseTo(4 * Math.PI);
      expect(Circle.isEmpty(a)).toBe(false);
      expect(Circle.containsPoint(a, { x: 1, y: 0 })).toBe(true);
      expect(Circle.containsCircle(a, { center: { x: 0, y: 0 }, radius: 1 })).toBe(true);
      expect(Circle.intersectsCircle(a, b)).toBe(false);
      expect(Circle.signedDistanceToPoint(a, { x: 5, y: 0 })).toBe(3);
      expect(Circle.distanceToPoint(a, { x: 1, y: 0 })).toBe(0);
      expect(Circle.equals(a, { center: { x: 0, y: 0 }, radius: 2 })).toBe(true);
      expect(Circle.approxEquals(a, { center: { x: 1e-7, y: 0 }, radius: 2 })).toBe(true);
    });
  });
});
