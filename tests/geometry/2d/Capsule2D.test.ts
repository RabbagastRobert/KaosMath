import { describe, expect, it } from "vitest";

import { AABB2D } from "../../../src/geometry/2d/AABB2D.js";
import { Capsule2D } from "../../../src/geometry/2d/Capsule2D.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Vec2 } from "../../../src/linear/Vec2.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";

describe("Capsule2D", () => {
  describe("construction and constants", () => {
    it("defaults to zero and provides deeply frozen ZERO and UNIT", () => {
      const c = new Capsule2D();
      expect(c.equals(Capsule2D.ZERO)).toBe(true);
      expect(c.isEmpty()).toBe(false);
      expect(Capsule2D.STRIDE).toBe(5);
      expect(Capsule2D.EPSILON).toBeGreaterThan(0);

      expect(Object.isFrozen(Capsule2D.ZERO)).toBe(true);
      expect(Object.isFrozen(Capsule2D.ZERO.start)).toBe(true);
      expect(Object.isFrozen(Capsule2D.ZERO.end)).toBe(true);

      expect(Object.isFrozen(Capsule2D.UNIT)).toBe(true);
      expect(Object.isFrozen(Capsule2D.UNIT.start)).toBe(true);
      expect(Object.isFrozen(Capsule2D.UNIT.end)).toBe(true);
      expect(Capsule2D.UNIT.start).toEqual({ x: 0, y: -0.5 });
      expect(Capsule2D.UNIT.end).toEqual({ x: 0, y: 0.5 });
      expect(Capsule2D.UNIT.radius).toBe(1);
    });

    it("deep-copies constructor arguments", () => {
      const s = new Vec2(1, 2);
      const e = new Vec2(3, 4);
      const c = new Capsule2D(s, e, 5);
      s.set(99, 99);
      e.set(99, 99);
      expect(c.start).toEqual({ x: 1, y: 2 });
      expect(c.end).toEqual({ x: 3, y: 4 });
      expect(c.radius).toBe(5);
    });
  });

  describe("setters, zero, empty, copying, and cloning", () => {
    it("supports all setters, zero, makeEmpty, copy, clone, and static from", () => {
      const c = new Capsule2D();
      expect(c.set({ x: 1, y: 2 }, { x: 3, y: 4 }, 5)).toBe(c);
      expect(c.setStart(10, 20)).toBe(c);
      expect(c.start).toEqual({ x: 10, y: 20 });
      expect(c.setStartVec({ x: -1, y: -2 })).toBe(c);
      expect(c.start).toEqual({ x: -1, y: -2 });

      expect(c.setEnd(30, 40)).toBe(c);
      expect(c.end).toEqual({ x: 30, y: 40 });
      expect(c.setEndVec({ x: 2, y: 3 })).toBe(c);
      expect(c.end).toEqual({ x: 2, y: 3 });

      expect(c.setRadius(4)).toBe(c);
      expect(c.radius).toBe(4);

      const cloned = c.clone();
      expect(cloned).not.toBe(c);
      expect(cloned.equals(c)).toBe(true);
      cloned.setStart(99, 99);
      expect(c.start).toEqual({ x: -1, y: -2 });

      expect(c.zero()).toBe(c);
      expect(c.equals(Capsule2D.ZERO)).toBe(true);

      expect(c.makeEmpty()).toBe(c);
      expect(c.isEmpty()).toBe(true);
      expect(Capsule2D.isEmpty(c)).toBe(true);
      expect(c.radius).toBe(-1);

      expect(c.copy(Capsule2D.UNIT)).toBe(c);
      expect(c.equals(Capsule2D.UNIT)).toBe(true);

      const out = new Capsule2D();
      expect(Capsule2D.from(Capsule2D.UNIT, out)).toBe(out);
      expect(out.equals(Capsule2D.UNIT)).toBe(true);
      expect(Capsule2D.from(Capsule2D.UNIT).equals(Capsule2D.UNIT)).toBe(true);
    });

    it("supports fromCenterHeight and fromCenterAxis (normal and degenerate)", () => {
      const c = new Capsule2D();
      expect(c.fromCenterHeight({ x: 1, y: 2 }, 10, 2)).toBe(c);
      expect(c.start).toEqual({ x: 1, y: -1 });
      expect(c.end).toEqual({ x: 1, y: 5 });
      expect(c.radius).toBe(2);

      // height <= 2 * radius collapses segment to center
      const collapsed = Capsule2D.fromCenterHeight({ x: 3, y: 4 }, 2, 5);
      expect(collapsed.start).toEqual({ x: 3, y: 4 });
      expect(collapsed.end).toEqual({ x: 3, y: 4 });
      expect(collapsed.radius).toBe(5);

      // fromCenterAxis with non-unit axis
      const out = new Capsule2D();
      expect(Capsule2D.fromCenterAxis({ x: 0, y: 0 }, { x: 3, y: 4 }, 10, 1, out)).toBe(out);
      expect(out.start.approxEquals({ x: -3, y: -4 })).toBe(true);
      expect(out.end.approxEquals({ x: 3, y: 4 })).toBe(true);
      expect(out.radius).toBe(1);

      // fromCenterAxis with zero-length axis collapses to center
      const zeroAxis = Capsule2D.fromCenterAxis({ x: 2, y: 5 }, { x: 0, y: 0 }, 10, 2);
      expect(zeroAxis.start).toEqual({ x: 2, y: 5 });
      expect(zeroAxis.end).toEqual({ x: 2, y: 5 });
      expect(zeroAxis.radius).toBe(2);
    });
  });

  describe("array and SoA serialization", () => {
    it("round-trips toArray and fromArray with default and non-zero offsets", () => {
      const c = new Capsule2D({ x: 1, y: -2 }, { x: 3, y: 4 }, 2.5);
      expect(c.toArray()).toEqual([1, -2, 3, 4, 2.5]);

      const buf = new Float32Array(10);
      expect(c.toArray(buf, 3)).toBe(buf);
      expect(Array.from(buf.slice(3, 8))).toEqual([1, -2, 3, 4, 2.5]);

      const restored = new Capsule2D();
      expect(restored.fromArray(buf, 3)).toBe(restored);
      expect(restored.equals(c)).toBe(true);

      const out = new Capsule2D();
      expect(Capsule2D.fromArray(buf, 3, out)).toBe(out);
      expect(out.equals(c)).toBe(true);
      expect(Capsule2D.fromArray([1, -2, 3, 4, 2.5]).equals(c)).toBe(true);
    });

    it("round-trips toSoA and fromSoA at non-zero indices", () => {
      const c = new Capsule2D({ x: 1, y: 2 }, { x: 5, y: 6 }, 3);
      const sxs = new Float64Array(4);
      const sys = new Float64Array(4);
      const exs = new Float64Array(4);
      const eys = new Float64Array(4);
      const rs = new Float64Array(4);

      expect(c.toSoA(sxs, sys, exs, eys, rs, 2)).toBe(c);
      const restored = new Capsule2D();
      expect(restored.fromSoA(sxs, sys, exs, eys, rs, 2)).toBe(restored);
      expect(restored.equals(c)).toBe(true);

      const out = new Capsule2D();
      expect(Capsule2D.fromSoA(sxs, sys, exs, eys, rs, 2, out)).toBe(out);
      expect(out.equals(c)).toBe(true);
      expect(Capsule2D.fromSoA(sxs, sys, exs, eys, rs, 2).equals(c)).toBe(true);
    });
  });

  describe("metrics and derived geometry", () => {
    it("computes segmentLengthSq, segmentLength, totalLength, diameter, perimeter, area, center, direction, bounds", () => {
      const c = Capsule2D.fromCenterHeight({ x: 1, y: 2 }, 10, 2);
      expect(c.segmentLengthSq()).toBe(36);
      expect(Capsule2D.segmentLengthSq(c)).toBe(36);
      expect(c.segmentLength()).toBe(6);
      expect(Capsule2D.segmentLength(c)).toBe(6);
      expect(c.totalLength()).toBe(10);
      expect(Capsule2D.totalLength(c)).toBe(10);
      expect(c.diameter()).toBe(4);
      expect(c.perimeter()).toBeCloseTo(12 + 4 * Math.PI);
      expect(Capsule2D.perimeter(c)).toBeCloseTo(12 + 4 * Math.PI);
      expect(c.area()).toBeCloseTo(24 + 4 * Math.PI);
      expect(Capsule2D.area(c)).toBeCloseTo(24 + 4 * Math.PI);

      const outV = new Vec2();
      expect(c.getCenter(outV)).toBe(outV);
      expect(outV).toEqual({ x: 1, y: 2 });
      expect(Capsule2D.getCenter(c)).toEqual({ x: 1, y: 2 });

      expect(c.getDirection(outV)).toBe(outV);
      expect(outV).toEqual({ x: 0, y: 1 });

      const outB = new AABB2D();
      expect(c.getBounds(outB)).toBe(outB);
      expect(outB.min).toEqual({ x: -1, y: -3 });
      expect(outB.max).toEqual({ x: 3, y: 7 });
      expect(Capsule2D.getBounds(c).equals(outB)).toBe(true);
    });

    it("handles degenerate zero-length segment (circle) and empty capsule metrics", () => {
      const circle = new Capsule2D({ x: 2, y: 3 }, { x: 2, y: 3 }, 4);
      expect(circle.segmentLengthSq()).toBe(0);
      expect(circle.segmentLength()).toBe(0);
      expect(circle.totalLength()).toBe(8);
      expect(circle.perimeter()).toBeCloseTo(8 * Math.PI);
      expect(circle.area()).toBeCloseTo(16 * Math.PI);
      expect(circle.getDirection()).toEqual({ x: 0, y: 0 });

      const empty = new Capsule2D({ x: 1, y: 2 }, { x: 5, y: 6 }, -1);
      expect(empty.isEmpty()).toBe(true);
      expect(empty.segmentLengthSq()).toBe(0);
      expect(Capsule2D.segmentLengthSq(empty)).toBe(0);
      expect(empty.segmentLength()).toBe(0);
      expect(Capsule2D.segmentLength(empty)).toBe(0);
      expect(empty.totalLength()).toBe(0);
      expect(Capsule2D.totalLength(empty)).toBe(0);
      expect(empty.diameter()).toBe(0);
      expect(empty.perimeter()).toBe(0);
      expect(Capsule2D.perimeter(empty)).toBe(0);
      expect(empty.area()).toBe(0);
      expect(Capsule2D.area(empty)).toBe(0);
      expect(empty.getDirection()).toEqual({ x: 0, y: 0 });
      expect(empty.getBounds().isEmpty()).toBe(true);
    });
  });

  describe("transformations", () => {
    it("supports translate, scale, expandByScalar (in-place, static, and empty no-op)", () => {
      const c = new Capsule2D({ x: -2, y: 0 }, { x: 2, y: 0 }, 1);
      const out = new Capsule2D();

      expect(Capsule2D.translate(c, { x: 3, y: 4 }, out)).toBe(out);
      expect(out.start).toEqual({ x: 1, y: 4 });
      expect(out.end).toEqual({ x: 5, y: 4 });
      expect(c.start).toEqual({ x: -2, y: 0 });

      // scale uses Math.abs(factor) around center
      expect(Capsule2D.scale(c, -2, out)).toBe(out);
      expect(out.start).toEqual({ x: -4, y: 0 });
      expect(out.end).toEqual({ x: 4, y: 0 });
      expect(out.radius).toBe(2);

      // expandByScalar clamps radius to 0
      expect(Capsule2D.expandByScalar(c, 2, out)).toBe(out);
      expect(out.radius).toBe(3);
      expect(Capsule2D.expandByScalar(c, -10, out)).toBe(out);
      expect(out.radius).toBe(0);

      // Empty no-ops
      const empty = new Capsule2D({ x: 1, y: 2 }, { x: 3, y: 4 }, -1);
      empty.translate({ x: 10, y: 10 }).scale(5).expandByScalar(10);
      expect(empty.start).toEqual({ x: 1, y: 2 });
      expect(empty.end).toEqual({ x: 3, y: 4 });
      expect(empty.radius).toBe(-1);
    });

    it("supports transformByTransform2D, transformByMat3 (including shear), and lerp", () => {
      const c = Capsule2D.fromCenterAxis({ x: 0, y: 0 }, { x: 1, y: 0 }, 4, 1);
      const out = new Capsule2D();

      // Non-uniform TRS scales radius by max(|sx|, |sy|)
      const trs = new Transform2D({ x: 1, y: 2 }, Math.PI / 2, { x: 2, y: 3 });
      expect(Capsule2D.transformByTransform2D(c, trs, out)).toBe(out);
      expect(out.start.approxEquals({ x: 1, y: -2 })).toBe(true);
      expect(out.end.approxEquals({ x: 1, y: 6 })).toBe(true);
      expect(out.radius).toBeCloseTo(3);

      // Mat3 with translation and scaling
      const m = new Mat3(2, 0, 0, 0, 5, 0, 3, 4, 1);
      expect(Capsule2D.transformByMat3(c, m, out)).toBe(out);
      expect(out.start).toEqual({ x: -1, y: 4 });
      expect(out.end).toEqual({ x: 7, y: 4 });
      expect(out.radius).toBeCloseTo(5);

      // Mat3 with shear: radius scales by largest singular value sigma_max > 1
      const shear = new Mat3(1, 0, 0, 2, 1, 0, 0, 0, 1);
      const sheared = Capsule2D.transformByMat3(c, shear);
      expect(sheared.radius).toBeCloseTo(Math.SQRT2 + 1);

      // Empty no-ops for TRS and Mat3
      const empty = new Capsule2D().makeEmpty();
      empty.transformByTransform2D(trs).transformByMat3(m);
      expect(empty.isEmpty()).toBe(true);
      expect(empty.start).toEqual({ x: 0, y: 0 });

      // lerp (in-place and static)
      expect(Capsule2D.lerp(c, Capsule2D.ZERO, 0.5, out)).toBe(out);
      expect(out.start).toEqual({ x: -1, y: 0 });
      expect(out.end).toEqual({ x: 1, y: 0 });
      expect(out.radius).toBe(0.5);

      const inPlace = c.clone();
      expect(inPlace.lerp(Capsule2D.ZERO, 0.5)).toBe(inPlace);
      expect(inPlace.equals(out)).toBe(true);
    });
  });

  describe("spatial queries", () => {
    it("computes closestPointOnSegment, signedDistanceToPoint, distanceToPoint, distanceToPointSq", () => {
      const c = Capsule2D.fromCenterAxis({ x: 0, y: 0 }, { x: 1, y: 0 }, 4, 1);
      const out = new Vec2();

      expect(c.closestPointOnSegment({ x: 5, y: 3 }, out)).toBe(out);
      expect(out).toEqual({ x: 2, y: 0 });
      expect(Capsule2D.closestPointOnSegment(c, { x: -5, y: 3 })).toEqual({ x: -2, y: 0 });
      expect(c.closestPointOnSegment({ x: 0.5, y: 3 })).toEqual({ x: 0.5, y: 0 });

      // Zero-length segment
      const dot = new Capsule2D({ x: 2, y: 3 }, { x: 2, y: 3 }, 1);
      expect(dot.closestPointOnSegment({ x: 10, y: 10 })).toEqual({ x: 2, y: 3 });
      expect(dot.signedDistanceToPoint({ x: 5, y: 7 })).toBeCloseTo(4);
      expect(dot.distanceToPointSq({ x: 5, y: 7 })).toBeCloseTo(16);

      // Signed / unsigned / squared distances
      expect(c.signedDistanceToPoint({ x: 0, y: 0 })).toBe(-1);
      expect(c.signedDistanceToPoint({ x: 0, y: 1 })).toBe(0);
      expect(c.signedDistanceToPoint({ x: 0, y: 4 })).toBe(3);
      expect(c.signedDistanceToPoint({ x: 5, y: 0 })).toBe(2);
      expect(c.distanceToPoint({ x: 1, y: 0.5 })).toBe(0);
      expect(c.distanceToPoint({ x: 5, y: 0 })).toBe(2);
      expect(c.distanceToPointSq({ x: 1, y: 0.5 })).toBe(0);
      expect(c.distanceToPointSq({ x: 5, y: 0 })).toBeCloseTo(4);
      expect(c.distanceToPointSq({ x: 0, y: 4 })).toBeCloseTo(9);

      // Empty capsule -> Infinity
      const empty = new Capsule2D().makeEmpty();
      expect(empty.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.distanceToPointSq({ x: 0, y: 0 })).toBe(Infinity);
    });

    it("computes clampPoint and getSupport (including degenerate and empty cases)", () => {
      const c = Capsule2D.fromCenterAxis({ x: 0, y: 0 }, { x: 1, y: 0 }, 4, 1);
      const out = new Vec2();

      // Inside -> unchanged
      expect(c.clampPoint({ x: 1, y: 0.5 }, out)).toBe(out);
      expect(out).toEqual({ x: 1, y: 0.5 });
      // Outside cap & side
      expect(c.clampPoint({ x: 5, y: 0 })).toEqual({ x: 3, y: 0 });
      expect(c.clampPoint({ x: 0, y: 4 })).toEqual({ x: 0, y: 1 });

      // Zero-length segment clampPoint
      const circle = new Capsule2D({ x: 1, y: 1 }, { x: 1, y: 1 }, 2);
      expect(circle.clampPoint({ x: 5, y: 1 })).toEqual({ x: 3, y: 1 });

      // Empty capsule clampPoint -> midpoint
      const empty = new Capsule2D({ x: 0, y: 0 }, { x: 4, y: 6 }, -1);
      expect(empty.clampPoint({ x: 10, y: 10 })).toEqual({ x: 2, y: 3 });

      // getSupport
      expect(c.getSupport({ x: 1, y: 0 }, out)).toBe(out);
      expect(out).toEqual({ x: 3, y: 0 });
      expect(c.getSupport({ x: -1, y: 0 })).toEqual({ x: -3, y: 0 });
      expect(c.getSupport({ x: 0, y: 1 })).toEqual({ x: -2, y: 1 });
      // Zero direction
      expect(c.getSupport({ x: 0, y: 0 })).toEqual({ x: -2, y: 0 });
      // Empty capsule support -> (0, 0)
      expect(empty.getSupport({ x: 1, y: 0 })).toEqual({ x: 0, y: 0 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals (instance and static)", () => {
      const a = new Capsule2D({ x: 1, y: 2 }, { x: 3, y: 4 }, 5);
      const b = new Capsule2D({ x: 1, y: 2 }, { x: 3, y: 4 }, 5);
      expect(a.equals(b)).toBe(true);
      expect(Capsule2D.equals(a, b)).toBe(true);

      expect(a.equals(new Capsule2D({ x: 9, y: 2 }, { x: 3, y: 4 }, 5))).toBe(false);
      expect(a.equals(new Capsule2D({ x: 1, y: 9 }, { x: 3, y: 4 }, 5))).toBe(false);
      expect(a.equals(new Capsule2D({ x: 1, y: 2 }, { x: 9, y: 4 }, 5))).toBe(false);
      expect(a.equals(new Capsule2D({ x: 1, y: 2 }, { x: 3, y: 9 }, 5))).toBe(false);
      expect(a.equals(new Capsule2D({ x: 1, y: 2 }, { x: 3, y: 4 }, 9))).toBe(false);

      const near = new Capsule2D({ x: 1 + 1e-7, y: 2 - 1e-7 }, { x: 3 + 1e-7, y: 4 }, 5 - 1e-7);
      expect(a.approxEquals(near)).toBe(true);
      expect(Capsule2D.approxEquals(a, near)).toBe(true);
      expect(a.approxEquals(near, 1e-9)).toBe(false);
      expect(Capsule2D.approxEquals(a, near, 1e-9)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const c = new Capsule2D({ x: 1, y: 2 }, { x: 3, y: 4 }, 5);
      expect(c.isFinite()).toBe(true);
      expect(new Capsule2D({ x: Number.NaN, y: 0 }, { x: 0, y: 0 }, 1).isFinite()).toBe(false);
      expect(new Capsule2D({ x: 0, y: 0 }, { x: 0, y: Infinity }, 1).isFinite()).toBe(false);
      expect(new Capsule2D({ x: 0, y: 0 }, { x: 0, y: 0 }, -Infinity).isFinite()).toBe(false);

      expect(c.toString()).toBe("Capsule2D(start=(1, 2), end=(3, 4), radius=5)");
    });
  });
});
