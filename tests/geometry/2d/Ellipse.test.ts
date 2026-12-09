import { describe, expect, it } from "vitest";

import { AABB2D } from "../../../src/geometry/2d/AABB2D.js";
import { Circle } from "../../../src/geometry/2d/Circle.js";
import { Ellipse } from "../../../src/geometry/2d/Ellipse.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Vec2 } from "../../../src/linear/Vec2.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";

describe("Ellipse", () => {
  describe("construction and constants", () => {
    it("defaults to zero and provides deeply frozen ZERO and UNIT", () => {
      const e = new Ellipse();
      expect(e.equals(Ellipse.ZERO)).toBe(true);
      expect(e.isEmpty()).toBe(false);
      expect(Ellipse.STRIDE).toBe(5);
      expect(Ellipse.EPSILON).toBeGreaterThan(0);

      expect(Object.isFrozen(Ellipse.ZERO)).toBe(true);
      expect(Object.isFrozen(Ellipse.ZERO.center)).toBe(true);
      expect(Object.isFrozen(Ellipse.UNIT)).toBe(true);
      expect(Object.isFrozen(Ellipse.UNIT.center)).toBe(true);
      expect(Ellipse.UNIT.center).toEqual({ x: 0, y: 0 });
      expect(Ellipse.UNIT.radiusX).toBe(1);
      expect(Ellipse.UNIT.radiusY).toBe(1);
      expect(Ellipse.UNIT.rotation).toBe(0);
    });

    it("deep-copies constructor center argument", () => {
      const c = new Vec2(2, 3);
      const e = new Ellipse(c, 4, 5, 0.5);
      c.set(99, 99);
      expect(e.center).toEqual({ x: 2, y: 3 });
      expect(e.radiusX).toBe(4);
      expect(e.radiusY).toBe(5);
      expect(e.rotation).toBe(0.5);
    });
  });

  describe("setters, zero, empty, copying, cloning, and builders", () => {
    it("supports all setters, zero, makeEmpty, copy, clone, and static from", () => {
      const e = new Ellipse();
      expect(e.set({ x: 1, y: 2 }, 3, 4)).toBe(e);
      expect(e.rotation).toBe(0);
      expect(e.set({ x: 1, y: 2 }, 3, 4, 0.25)).toBe(e);
      expect(e.rotation).toBe(0.25);

      expect(e.setCenter(5, 6)).toBe(e);
      expect(e.center).toEqual({ x: 5, y: 6 });
      expect(e.setCenterVec({ x: -1, y: -2 })).toBe(e);
      expect(e.center).toEqual({ x: -1, y: -2 });
      expect(e.setRadii(7, 8)).toBe(e);
      expect(e.radiusX).toBe(7);
      expect(e.radiusY).toBe(8);
      expect(e.setRotation(1.5)).toBe(e);
      expect(e.rotation).toBe(1.5);

      const cloned = e.clone();
      expect(cloned).not.toBe(e);
      expect(cloned.equals(e)).toBe(true);
      cloned.setCenter(99, 99);
      expect(e.center).toEqual({ x: -1, y: -2 });

      expect(e.zero()).toBe(e);
      expect(e.equals(Ellipse.ZERO)).toBe(true);

      expect(e.makeEmpty()).toBe(e);
      expect(e.isEmpty()).toBe(true);
      expect(Ellipse.isEmpty(e)).toBe(true);
      expect(e.radiusX).toBe(-1);
      expect(e.radiusY).toBe(-1);

      expect(e.copy(Ellipse.UNIT)).toBe(e);
      expect(e.equals(Ellipse.UNIT)).toBe(true);

      const out = new Ellipse();
      expect(Ellipse.from(Ellipse.UNIT, out)).toBe(out);
      expect(out.equals(Ellipse.UNIT)).toBe(true);
      expect(Ellipse.from(Ellipse.UNIT).equals(Ellipse.UNIT)).toBe(true);
    });

    it("supports fromCircle and fromAABB including empty inputs", () => {
      const out = new Ellipse();
      expect(Ellipse.fromCircle(new Circle({ x: 2, y: 3 }, 4), out)).toBe(out);
      expect(out.center).toEqual({ x: 2, y: 3 });
      expect(out.radiusX).toBe(4);
      expect(out.radiusY).toBe(4);
      expect(out.rotation).toBe(0);

      expect(Ellipse.fromCircle(new Circle().makeEmpty()).isEmpty()).toBe(true);

      expect(Ellipse.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 10, y: 4 }), out)).toBe(out);
      expect(out.center).toEqual({ x: 5, y: 2 });
      expect(out.radiusX).toBe(5);
      expect(out.radiusY).toBe(2);
      expect(out.rotation).toBe(0);

      expect(Ellipse.fromAABB(new AABB2D().makeEmpty()).isEmpty()).toBe(true);
    });
  });

  describe("array and SoA serialization", () => {
    it("round-trips toArray and fromArray with default and non-zero offsets", () => {
      const e = new Ellipse({ x: 1, y: -2 }, 5, 3, 0.5);
      expect(e.toArray()).toEqual([1, -2, 5, 3, 0.5]);

      const buf = new Float32Array(10);
      expect(e.toArray(buf, 3)).toBe(buf);
      expect(Array.from(buf.slice(3, 8))).toEqual([1, -2, 5, 3, 0.5]);

      const restored = new Ellipse();
      expect(restored.fromArray(buf, 3)).toBe(restored);
      expect(restored.equals(e)).toBe(true);

      const out = new Ellipse();
      expect(Ellipse.fromArray(buf, 3, out)).toBe(out);
      expect(out.equals(e)).toBe(true);
      expect(Ellipse.fromArray([1, -2, 5, 3, 0.5]).equals(e)).toBe(true);
    });

    it("round-trips toSoA and fromSoA at non-zero indices", () => {
      const e = new Ellipse({ x: 3, y: 4 }, 6, 2, 1.25);
      const xs = new Float64Array(4);
      const ys = new Float64Array(4);
      const rxs = new Float64Array(4);
      const rys = new Float64Array(4);
      const rots = new Float64Array(4);

      expect(e.toSoA(xs, ys, rxs, rys, rots, 2)).toBe(e);
      const restored = new Ellipse();
      expect(restored.fromSoA(xs, ys, rxs, rys, rots, 2)).toBe(restored);
      expect(restored.equals(e)).toBe(true);

      const out = new Ellipse();
      expect(Ellipse.fromSoA(xs, ys, rxs, rys, rots, 2, out)).toBe(out);
      expect(out.equals(e)).toBe(true);
      expect(Ellipse.fromSoA(xs, ys, rxs, rys, rots, 2).equals(e)).toBe(true);
    });
  });

  describe("metrics and derived geometry", () => {
    it("computes majorRadius, minorRadius, area, circumference, eccentricity, foci, pointAtAngle, and bounds", () => {
      const e = new Ellipse({ x: 1, y: 2 }, 5, 3, 0);
      expect(e.majorRadius()).toBe(5);
      expect(e.minorRadius()).toBe(3);
      expect(e.area()).toBeCloseTo(Math.PI * 15);
      expect(Ellipse.area(e)).toBeCloseTo(Math.PI * 15);
      expect(e.eccentricity()).toBeCloseTo(0.8);
      expect(e.circumference()).toBeCloseTo(25.52699886, 5);
      expect(Ellipse.circumference(Ellipse.UNIT)).toBeCloseTo(2 * Math.PI);
      expect(Ellipse.circumference(Ellipse.ZERO)).toBe(0);
      expect(new Ellipse({ x: 0, y: 0 }, 0, 0).eccentricity()).toBe(0);

      // Horizontal foci (rx >= ry)
      const fA = new Vec2();
      const fB = new Vec2();
      const [rA, rB] = e.getFoci(fA, fB);
      expect(rA).toBe(fA);
      expect(rB).toBe(fB);
      expect(fA.approxEquals({ x: -3, y: 2 })).toBe(true);
      expect(fB.approxEquals({ x: 5, y: 2 })).toBe(true);

      // Vertical foci (ry > rx) with rotation
      const vert = new Ellipse({ x: 1, y: 2 }, 3, 5, 0);
      const [vf1, vf2] = vert.getFoci();
      expect(vf1.approxEquals({ x: 1, y: -2 })).toBe(true);
      expect(vf2.approxEquals({ x: 1, y: 6 })).toBe(true);

      // pointAtAngle and getBounds on rotated ellipse
      const rot = new Ellipse({ x: 1, y: 2 }, 4, 2, Math.PI / 2);
      const outV = new Vec2();
      expect(rot.pointAtAngle(0, outV)).toBe(outV);
      expect(outV.approxEquals({ x: 1, y: 6 })).toBe(true);
      expect(Ellipse.pointAtAngle(rot, Math.PI / 2).approxEquals({ x: -1, y: 2 })).toBe(true);

      const outB = new AABB2D();
      expect(rot.getBounds(outB)).toBe(outB);
      expect(outB.min.approxEquals({ x: -1, y: -2 })).toBe(true);
      expect(outB.max.approxEquals({ x: 3, y: 6 })).toBe(true);

      // 45-degree rotated bounds: halfW = halfH = hypot(4*cos45, 2*sin45) = sqrt(10)
      const rot45 = new Ellipse({ x: 0, y: 0 }, 4, 2, Math.PI / 4);
      const b45 = rot45.getBounds();
      expect(b45.max.x).toBeCloseTo(Math.sqrt(10));
      expect(b45.max.y).toBeCloseTo(Math.sqrt(10));
    });

    it("handles empty ellipse metrics and queries", () => {
      const empty = new Ellipse({ x: 2, y: 3 }, -1, 4, 0.5);
      expect(empty.isEmpty()).toBe(true);
      expect(new Ellipse({ x: 0, y: 0 }, 4, -1).isEmpty()).toBe(true);
      expect(empty.majorRadius()).toBe(0);
      expect(empty.minorRadius()).toBe(0);
      expect(empty.area()).toBe(0);
      expect(Ellipse.area(empty)).toBe(0);
      expect(empty.circumference()).toBe(0);
      expect(empty.eccentricity()).toBe(0);
      const [f1, f2] = empty.getFoci();
      expect(f1).toEqual({ x: 2, y: 3 });
      expect(f2).toEqual({ x: 2, y: 3 });
      expect(empty.pointAtAngle(0.5)).toEqual({ x: 2, y: 3 });
      expect(empty.getBounds().isEmpty()).toBe(true);
    });
  });

  describe("transformations", () => {
    it("supports translate, rotate, scale, scaleBy, expandByScalar (in-place, static, and empty no-op)", () => {
      const e = new Ellipse({ x: 1, y: 2 }, 4, 2, 0.5);
      const out = new Ellipse();

      expect(Ellipse.translate(e, { x: 3, y: -1 }, out)).toBe(out);
      expect(out.center).toEqual({ x: 4, y: 1 });
      expect(e.center).toEqual({ x: 1, y: 2 });

      expect(Ellipse.rotate(e, 0.5, out)).toBe(out);
      expect(out.rotation).toBeCloseTo(1);

      expect(Ellipse.scale(e, -2, out)).toBe(out);
      expect(out.radiusX).toBe(8);
      expect(out.radiusY).toBe(4);

      expect(Ellipse.scaleBy(e, { x: -3, y: 2 }, out)).toBe(out);
      expect(out.radiusX).toBe(12);
      expect(out.radiusY).toBe(4);

      expect(Ellipse.expandByScalar(e, 1, out)).toBe(out);
      expect(out.radiusX).toBe(5);
      expect(out.radiusY).toBe(3);

      expect(Ellipse.expandByScalar(e, -3, out)).toBe(out);
      expect(out.radiusX).toBe(1);
      expect(out.radiusY).toBe(0);

      // Empty no-ops
      const empty = new Ellipse({ x: 1, y: 2 }, -1, -1, 0.5);
      empty.translate({ x: 5, y: 5 }).rotate(1).scale(2).scaleBy({ x: 2, y: 3 }).expandByScalar(10);
      expect(empty.center).toEqual({ x: 1, y: 2 });
      expect(empty.radiusX).toBe(-1);
      expect(empty.rotation).toBe(0.5);
    });

    it("supports transformByTransform2D (uniform, reflection, non-uniform, circle-forming) and transformByMat3", () => {
      const e = new Ellipse({ x: 0, y: 0 }, 4, 2, 0.3);
      const out = new Ellipse();

      // Uniform positive scale fast path
      const trsUniform = new Transform2D({ x: 2, y: 3 }, Math.PI / 2, { x: 2, y: 2 });
      expect(Ellipse.transformByTransform2D(e, trsUniform, out)).toBe(out);
      expect(out.center).toEqual({ x: 2, y: 3 });
      expect(out.radiusX).toBeCloseTo(8);
      expect(out.radiusY).toBeCloseTo(4);
      expect(out.rotation).toBeCloseTo(0.3 + Math.PI / 2);

      // Uniform reflection fast path (sx * sy < 0)
      const trsReflect = new Transform2D({ x: 0, y: 0 }, 0.5, { x: -2, y: 2 });
      const reflected = Ellipse.transformByTransform2D(e, trsReflect);
      expect(reflected.radiusX).toBeCloseTo(8);
      expect(reflected.radiusY).toBeCloseTo(4);
      expect(reflected.rotation).toBeCloseTo(-0.3 + 0.5);

      // Non-uniform scale general path
      const trsNonUniform = new Transform2D({ x: 1, y: 2 }, 0, { x: 1, y: 2 });
      const toCircle = Ellipse.transformByTransform2D(
        new Ellipse({ x: 0, y: 0 }, 4, 2, 0),
        trsNonUniform,
      );
      expect(toCircle.radiusX).toBeCloseTo(4);
      expect(toCircle.radiusY).toBeCloseTo(4);
      expect(toCircle.rotation).toBe(0); // disc === 0 -> rotation 0

      // Mat3 non-uniform scale & shear
      const scaled = Ellipse.transformByMat3(Ellipse.UNIT, Mat3.fromScaling(3, 5), out);
      expect(scaled).toBe(out);
      expect(scaled.majorRadius()).toBeCloseTo(5);
      expect(scaled.minorRadius()).toBeCloseTo(3);

      // Mat3 on circle -> disc === 0
      const unitScaled = Ellipse.transformByMat3(Ellipse.UNIT, Mat3.fromScaling(2, 2));
      expect(unitScaled.radiusX).toBeCloseTo(2);
      expect(unitScaled.radiusY).toBeCloseTo(2);
      expect(unitScaled.rotation).toBe(0);

      // Empty no-ops
      const empty = new Ellipse().makeEmpty();
      empty.transformByTransform2D(trsUniform).transformByMat3(Mat3.fromTranslation(5, 5));
      expect(empty.isEmpty()).toBe(true);
    });

    it("supports lerp (in-place and static)", () => {
      const a = new Ellipse({ x: 0, y: 0 }, 2, 4, 0);
      const b = new Ellipse({ x: 4, y: 6 }, 6, 8, 2);
      const out = new Ellipse();
      expect(Ellipse.lerp(a, b, 0.5, out)).toBe(out);
      expect(out.center).toEqual({ x: 2, y: 3 });
      expect(out.radiusX).toBe(4);
      expect(out.radiusY).toBe(6);
      expect(out.rotation).toBe(1);

      expect(a.lerp(b, 0.5)).toBe(a);
      expect(a.equals(out)).toBe(true);
    });
  });

  describe("spatial queries", () => {
    it("computes exact signedDistance, distance, distanceSq, and clampPoint across all branches", () => {
      // Horizontal ellipse (rx > ry)
      const e = new Ellipse({ x: 0, y: 0 }, 4, 2, 0);
      expect(e.signedDistanceToPoint({ x: 0, y: 0 })).toBeCloseTo(-2);
      expect(e.signedDistanceToPoint({ x: 4, y: 0 })).toBeCloseTo(0);
      expect(e.signedDistanceToPoint({ x: 0, y: 2 })).toBeCloseTo(0);
      expect(e.signedDistanceToPoint({ x: 7, y: 0 })).toBeCloseTo(3);
      expect(e.signedDistanceToPoint({ x: 0, y: 5 })).toBeCloseTo(3);
      // Inside on major axis inside evolute (numer < denom branch)
      expect(e.signedDistanceToPoint({ x: 1, y: 0 })).toBeLessThan(0);
      // Off-axis inside (bisection with g0 < 0) and outside (bisection with g0 > 0) in negative quadrant
      const sdInside = e.signedDistanceToPoint({ x: -1, y: -0.5 });
      expect(sdInside).toBeLessThan(0);
      const sdOutside = e.signedDistanceToPoint({ x: -5, y: -3 });
      expect(sdOutside).toBeGreaterThan(0);
      expect(e.distanceToPoint({ x: -5, y: -3 })).toBeCloseTo(sdOutside);
      expect(e.distanceToPointSq({ x: -5, y: -3 })).toBeCloseTo(sdOutside * sdOutside);
      expect(e.distanceToPointSq({ x: -1, y: -0.5 })).toBe(0);
      expect(e.distanceToPoint({ x: 1, y: 1 })).toBe(0);

      // Vertical ellipse (rx < ry -> swapped = true)
      const vert = new Ellipse({ x: 0, y: 0 }, 2, 4, 0);
      expect(vert.signedDistanceToPoint({ x: 0, y: 7 })).toBeCloseTo(3);
      expect(vert.signedDistanceToPoint({ x: 5, y: 0 })).toBeCloseTo(3);
      expect(vert.signedDistanceToPoint({ x: 0, y: 0 })).toBeCloseTo(-2);

      // clampPoint inside & outside & rotated
      const out = new Vec2();
      expect(e.clampPoint({ x: 1, y: 0.5 }, out)).toBe(out);
      expect(out).toEqual({ x: 1, y: 0.5 });
      expect(e.clampPoint({ x: 10, y: 0 }).approxEquals({ x: 4, y: 0 })).toBe(true);
      const clampedOff = e.clampPoint({ x: -5, y: -3 });
      expect(clampedOff.x).toBeLessThan(0);
      expect(clampedOff.y).toBeLessThan(0);
      expect((clampedOff.x / 4) ** 2 + (clampedOff.y / 2) ** 2).toBeCloseTo(1, 5);

      // Rotated ellipse
      const rot = new Ellipse({ x: 1, y: 2 }, 4, 2, Math.PI / 2);
      expect(rot.signedDistanceToPoint({ x: 1, y: 6 })).toBeCloseTo(0);
      expect(rot.signedDistanceToPoint({ x: 1, y: 9 })).toBeCloseTo(3);
      expect(rot.signedDistanceToPoint({ x: 4, y: 2 })).toBeCloseTo(1);
    });

    it("handles degenerate zero-radius and empty ellipses in distance and clamp queries", () => {
      // Point ellipse (rx=0, ry=0)
      const pt = new Ellipse({ x: 1, y: 2 }, 0, 0, 0);
      expect(pt.signedDistanceToPoint({ x: 1, y: 2 })).toBe(0);
      expect(pt.signedDistanceToPoint({ x: 4, y: 6 })).toBe(5);
      expect(pt.distanceToPointSq({ x: 4, y: 6 })).toBe(25);
      expect(pt.distanceToPointSq({ x: 1, y: 2 })).toBe(0);

      // Vertical segment ellipse (rx=0, ry=3)
      const vseg = new Ellipse({ x: 0, y: 0 }, 0, 3, 0);
      expect(vseg.signedDistanceToPoint({ x: 0, y: 2 })).toBe(0);
      expect(vseg.signedDistanceToPoint({ x: 4, y: 2 })).toBe(4);
      expect(vseg.signedDistanceToPoint({ x: 0, y: 5 })).toBe(2);

      // Horizontal segment ellipse (rx=3, ry=0)
      const hseg = new Ellipse({ x: 0, y: 0 }, 3, 0, 0);
      expect(hseg.signedDistanceToPoint({ x: 2, y: 0 })).toBe(0);
      expect(hseg.signedDistanceToPoint({ x: 2, y: 4 })).toBe(4);
      expect(hseg.signedDistanceToPoint({ x: 5, y: 0 })).toBe(2);

      // Empty ellipse
      const empty = new Ellipse({ x: 2, y: 3 }, -1, 2, 0);
      expect(empty.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.distanceToPointSq({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.clampPoint({ x: 10, y: 10 })).toEqual({ x: 2, y: 3 });
    });

    it("computes getSupport for axis-aligned, rotated, zero-direction, zero-size, and empty ellipses", () => {
      const e = new Ellipse({ x: 1, y: 2 }, 4, 2, 0);
      const out = new Vec2();

      expect(e.getSupport({ x: 1, y: 0 }, out)).toBe(out);
      expect(out.approxEquals({ x: 5, y: 2 })).toBe(true);
      expect(e.getSupport({ x: 0, y: -1 }).approxEquals({ x: 1, y: 0 })).toBe(true);
      // Zero direction -> center
      expect(e.getSupport({ x: 0, y: 0 })).toEqual({ x: 1, y: 2 });

      // Rotated 90 deg: +Y support is center + (0, 4)
      const rot = new Ellipse({ x: 1, y: 2 }, 4, 2, Math.PI / 2);
      expect(Ellipse.getSupport(rot, { x: 0, y: 1 }).approxEquals({ x: 1, y: 6 })).toBe(true);

      // Zero-size -> center
      expect(new Ellipse({ x: 3, y: 4 }, 0, 0).getSupport({ x: 1, y: 1 })).toEqual({ x: 3, y: 4 });

      // Empty -> (0, 0)
      expect(new Ellipse().makeEmpty().getSupport({ x: 1, y: 0 })).toEqual({ x: 0, y: 0 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals (instance and static)", () => {
      const a = new Ellipse({ x: 1, y: 2 }, 3, 4, 0.5);
      const b = new Ellipse({ x: 1, y: 2 }, 3, 4, 0.5);
      expect(a.equals(b)).toBe(true);
      expect(Ellipse.equals(a, b)).toBe(true);

      expect(a.equals(new Ellipse({ x: 9, y: 2 }, 3, 4, 0.5))).toBe(false);
      expect(a.equals(new Ellipse({ x: 1, y: 9 }, 3, 4, 0.5))).toBe(false);
      expect(a.equals(new Ellipse({ x: 1, y: 2 }, 9, 4, 0.5))).toBe(false);
      expect(a.equals(new Ellipse({ x: 1, y: 2 }, 3, 9, 0.5))).toBe(false);
      expect(a.equals(new Ellipse({ x: 1, y: 2 }, 3, 4, 9))).toBe(false);

      const near = new Ellipse({ x: 1 + 1e-7, y: 2 - 1e-7 }, 3 + 1e-7, 4, 0.5 - 1e-7);
      expect(a.approxEquals(near)).toBe(true);
      expect(Ellipse.approxEquals(a, near)).toBe(true);
      expect(a.approxEquals(near, 1e-9)).toBe(false);
      expect(Ellipse.approxEquals(a, near, 1e-9)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const e = new Ellipse({ x: 1, y: 2 }, 3, 4, 0.5);
      expect(e.isFinite()).toBe(true);
      expect(new Ellipse({ x: Number.NaN, y: 0 }, 1, 1, 0).isFinite()).toBe(false);
      expect(new Ellipse({ x: 0, y: 0 }, Infinity, 1, 0).isFinite()).toBe(false);
      expect(new Ellipse({ x: 0, y: 0 }, 1, -Infinity, 0).isFinite()).toBe(false);
      expect(new Ellipse({ x: 0, y: 0 }, 1, 1, Number.NaN).isFinite()).toBe(false);

      expect(e.toString()).toBe("Ellipse(center=(1, 2), radiusX=3, radiusY=4, rotation=0.5)");
    });
  });
});
