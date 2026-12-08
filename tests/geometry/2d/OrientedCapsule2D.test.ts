import { describe, expect, it } from "vitest";

import { Capsule2D } from "../../../src/geometry/2d/Capsule2D.js";
import { OrientedCapsule2D } from "../../../src/geometry/2d/OrientedCapsule2D.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";
import { Vec2 } from "../../../src/linear/Vec2.js";

describe("OrientedCapsule2D", () => {
  describe("construction and constants", () => {
    it("defaults to center (0, 0), halfHeight 0, radius 0, and rotation 0", () => {
      const c = new OrientedCapsule2D();
      expect(c.center).toEqual({ x: 0, y: 0 });
      expect(c.halfHeight).toBe(0);
      expect(c.radius).toBe(0);
      expect(c.rotation).toBe(0);
      expect(c.isEmpty()).toBe(false);
    });

    it("initializes with cloned center vector", () => {
      const center = new Vec2(1, 2);
      const c = new OrientedCapsule2D(center, 3, 1.5, Math.PI / 4);
      expect(c.center).toEqual({ x: 1, y: 2 });
      expect(c.halfHeight).toBe(3);
      expect(c.radius).toBe(1.5);
      expect(c.rotation).toBeCloseTo(Math.PI / 4);

      center.set(99, 99);
      expect(c.center).toEqual({ x: 1, y: 2 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(OrientedCapsule2D.ZERO.center).toEqual({ x: 0, y: 0 });
      expect(OrientedCapsule2D.ZERO.halfHeight).toBe(0);
      expect(OrientedCapsule2D.ZERO.radius).toBe(0);
      expect(OrientedCapsule2D.ZERO.rotation).toBe(0);
      expect(Object.isFrozen(OrientedCapsule2D.ZERO)).toBe(true);
      expect(Object.isFrozen(OrientedCapsule2D.ZERO.center)).toBe(true);

      expect(OrientedCapsule2D.UNIT.center).toEqual({ x: 0, y: 0 });
      expect(OrientedCapsule2D.UNIT.halfHeight).toBe(0.5);
      expect(OrientedCapsule2D.UNIT.radius).toBe(1);
      expect(OrientedCapsule2D.UNIT.rotation).toBe(0);
      expect(OrientedCapsule2D.segmentLength(OrientedCapsule2D.UNIT)).toBe(1);
      expect(OrientedCapsule2D.totalLength(OrientedCapsule2D.UNIT)).toBe(3);
      expect(Object.isFrozen(OrientedCapsule2D.UNIT)).toBe(true);
      expect(Object.isFrozen(OrientedCapsule2D.UNIT.center)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, makeEmpty, copy, and clone", () => {
      const c = new OrientedCapsule2D();
      expect(c.set({ x: 1, y: 2 }, 3, 1, 0.5)).toBe(c);
      expect(c.center).toEqual({ x: 1, y: 2 });
      expect(c.halfHeight).toBe(3);
      expect(c.radius).toBe(1);
      expect(c.rotation).toBe(0.5);

      expect(c.setCenter(5, 6)).toBe(c);
      expect(c.center).toEqual({ x: 5, y: 6 });

      expect(c.setCenterVec({ x: 2, y: 3 })).toBe(c);
      expect(c.center).toEqual({ x: 2, y: 3 });

      expect(c.setHalfHeight(4)).toBe(c);
      expect(c.halfHeight).toBe(4);

      expect(c.setSegmentLength(10)).toBe(c);
      expect(c.halfHeight).toBe(5);

      expect(c.setRadius(2)).toBe(c);
      expect(c.radius).toBe(2);

      expect(c.setRotation(1.25)).toBe(c);
      expect(c.rotation).toBe(1.25);

      const cloned = c.clone();
      expect(cloned).not.toBe(c);
      expect(cloned.center).not.toBe(c.center);
      expect(cloned.equals(c)).toBe(true);

      expect(c.makeEmpty()).toBe(c);
      expect(c.isEmpty()).toBe(true);
      expect(OrientedCapsule2D.isEmpty(c)).toBe(true);

      expect(c.zero()).toBe(c);
      expect(c.isEmpty()).toBe(false);
      expect(c.equals(OrientedCapsule2D.ZERO)).toBe(true);

      expect(c.copy(cloned)).toBe(c);
      expect(c.equals(cloned)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 1, 2, 3, 4, 0.5, 0]);
      const c = new OrientedCapsule2D();

      expect(c.fromArray(buf, 1)).toBe(c);
      expect(c.center).toEqual({ x: 1, y: 2 });
      expect(c.halfHeight).toBe(3);
      expect(c.radius).toBe(4);
      expect(c.rotation).toBeCloseTo(0.5);

      c.set({ x: 5, y: 6 }, 7, 2, 1.0);
      expect(c.toArray()).toEqual([5, 6, 7, 2, 1.0]);
      expect(c.toArray(buf, 2)).toBe(buf);
      expect(Array.from(buf.slice(2, 7))).toEqual([5, 6, 7, 2, 1.0]);
      expect(OrientedCapsule2D.fromArray(buf, 2).equals(c)).toBe(true);

      const cxs = new Float32Array([0, 2]);
      const cys = new Float32Array([0, 3]);
      const hhs = new Float32Array([0, 4]);
      const rs = new Float32Array([0, 1.5]);
      const rots = new Float32Array([0, 0.25]);

      expect(c.fromSoA(cxs, cys, hhs, rs, rots, 1)).toBe(c);
      expect(c.center).toEqual({ x: 2, y: 3 });
      expect(c.halfHeight).toBe(4);
      expect(c.radius).toBe(1.5);
      expect(c.rotation).toBeCloseTo(0.25);

      c.set({ x: 1, y: 2 }, 3, 0.5, 0.75);
      expect(c.toSoA(cxs, cys, hhs, rs, rots, 0)).toBe(c);
      expect(OrientedCapsule2D.fromSoA(cxs, cys, hhs, rs, rots, 0).equals(c)).toBe(true);
    });
  });

  describe("construction and Capsule2D conversion helpers", () => {
    it("constructs from center/height, endpoints, and converts to/from Capsule2D", () => {
      const c = OrientedCapsule2D.fromCenterHeight({ x: 1, y: 2 }, 10, 2, Math.PI / 2);
      expect(c.center).toEqual({ x: 1, y: 2 });
      expect(c.halfHeight).toBe(3);
      expect(c.radius).toBe(2);
      expect(c.rotation).toBeCloseTo(Math.PI / 2);

      // Collapsed height <= 2 * radius
      const collapsed = OrientedCapsule2D.fromCenterHeight({ x: 0, y: 0 }, 2, 2);
      expect(collapsed.halfHeight).toBe(0);
      expect(collapsed.radius).toBe(2);

      // Horizontal segment from (-2, 1) to (4, 1)
      const fromEp = OrientedCapsule2D.fromEndpoints({ x: -2, y: 1 }, { x: 4, y: 1 }, 1.5);
      expect(fromEp.center).toEqual({ x: 1, y: 1 });
      expect(fromEp.halfHeight).toBeCloseTo(3);
      expect(fromEp.radius).toBe(1.5);
      expect(fromEp.getStart().approxEquals({ x: -2, y: 1 })).toBe(true);
      expect(fromEp.getEnd().approxEquals({ x: 4, y: 1 })).toBe(true);

      // Degenerate zero-length endpoints
      const degen = OrientedCapsule2D.fromEndpoints({ x: 3, y: 4 }, { x: 3, y: 4 }, 1);
      expect(degen.center).toEqual({ x: 3, y: 4 });
      expect(degen.halfHeight).toBe(0);
      expect(degen.rotation).toBe(0);

      // Roundtrip with Capsule2D
      const segCap = fromEp.toCapsule();
      expect(segCap.start.approxEquals({ x: -2, y: 1 })).toBe(true);
      expect(segCap.end.approxEquals({ x: 4, y: 1 })).toBe(true);
      expect(segCap.radius).toBe(1.5);

      const roundtrip = OrientedCapsule2D.fromCapsule(segCap);
      expect(roundtrip.approxEquals(fromEp)).toBe(true);

      // Empty capsule conversion
      const emptySeg = new Capsule2D().makeEmpty();
      expect(OrientedCapsule2D.fromCapsule(emptySeg).isEmpty()).toBe(true);
      expect(new OrientedCapsule2D().makeEmpty().toCapsule().isEmpty()).toBe(true);
    });
  });

  describe("metrics, axes, endpoints, and bounds", () => {
    it("computes segmentLength, totalLength, diameter, perimeter, area, axes, and bounds", () => {
      const c = new OrientedCapsule2D({ x: 1, y: 2 }, 3, 2, 0);
      expect(c.segmentLength()).toBe(6);
      expect(c.totalLength()).toBe(10);
      expect(c.diameter()).toBe(4);
      expect(c.perimeter()).toBeCloseTo(12 + 4 * Math.PI);
      expect(c.area()).toBeCloseTo(24 + 4 * Math.PI);

      expect(OrientedCapsule2D.segmentLength(c)).toBe(6);
      expect(OrientedCapsule2D.totalLength(c)).toBe(10);
      expect(OrientedCapsule2D.diameter(c)).toBe(4);
      expect(OrientedCapsule2D.perimeter(c)).toBeCloseTo(12 + 4 * Math.PI);
      expect(OrientedCapsule2D.area(c)).toBeCloseTo(24 + 4 * Math.PI);

      const [ax, ay] = c.getAxes();
      expect(ax.approxEquals({ x: 1, y: 0 })).toBe(true);
      expect(ay.approxEquals({ x: 0, y: 1 })).toBe(true);

      const [start, end] = c.getEndpoints();
      expect(start.approxEquals({ x: 1, y: -1 })).toBe(true);
      expect(end.approxEquals({ x: 1, y: 5 })).toBe(true);

      const bounds = c.getBounds();
      expect(bounds.min.approxEquals({ x: -1, y: -3 })).toBe(true);
      expect(bounds.max.approxEquals({ x: 3, y: 7 })).toBe(true);

      // Rotated 90 degrees CCW: spine aligns with -X/+X
      c.rotate(Math.PI / 2);
      expect(c.getAxisX().approxEquals({ x: 0, y: 1 })).toBe(true);
      expect(c.getAxisY().approxEquals({ x: -1, y: 0 })).toBe(true);
      const rotBounds = c.getBounds();
      expect(rotBounds.min.approxEquals({ x: -4, y: 0 })).toBe(true);
      expect(rotBounds.max.approxEquals({ x: 6, y: 4 })).toBe(true);
    });

    it("handles empty capsule metrics and bounds", () => {
      const e = new OrientedCapsule2D().makeEmpty();
      expect(e.segmentLength()).toBe(0);
      expect(e.totalLength()).toBe(0);
      expect(e.diameter()).toBe(0);
      expect(e.perimeter()).toBe(0);
      expect(e.area()).toBe(0);
      expect(e.getBounds().isEmpty()).toBe(true);
      expect(e.getStart()).toEqual({ x: 0, y: 0 });
      expect(e.getEnd()).toEqual({ x: 0, y: 0 });
      expect(e.containsPoint({ x: 0, y: 0 })).toBe(false);
      expect(e.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(e.distanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
    });
  });

  describe("transformations", () => {
    it("supports translate, rotate, scale, expandByScalar, and lerp", () => {
      const c = new OrientedCapsule2D({ x: 1, y: 2 }, 3, 1, 0);
      c.translate({ x: 4, y: -1 });
      expect(c.center).toEqual({ x: 5, y: 1 });

      c.rotate(Math.PI / 4);
      expect(c.rotation).toBeCloseTo(Math.PI / 4);

      c.scale(-2);
      expect(c.halfHeight).toBe(6);
      expect(c.radius).toBe(2);

      c.expandByScalar(1.5);
      expect(c.radius).toBe(3.5);
      c.expandByScalar(-10);
      expect(c.radius).toBe(0);

      const lerped = OrientedCapsule2D.lerp(
        new OrientedCapsule2D({ x: 0, y: 0 }, 2, 1, 0),
        new OrientedCapsule2D({ x: 4, y: 6 }, 6, 3, Math.PI),
        0.5,
      );
      expect(lerped.center).toEqual({ x: 2, y: 3 });
      expect(lerped.halfHeight).toBe(4);
      expect(lerped.radius).toBe(2);
      expect(lerped.rotation).toBeCloseTo(Math.PI / 2);

      // No-op on empty
      const empty = new OrientedCapsule2D().makeEmpty();
      empty.translate({ x: 5, y: 5 }).rotate(1).scale(2).expandByScalar(3);
      expect(empty.isEmpty()).toBe(true);
    });

    it("transforms by Transform2D and Mat3 consistently with Capsule2D", () => {
      const c = new OrientedCapsule2D({ x: 1, y: -2 }, 3, 1, Math.PI / 6);
      const t = new Transform2D({ x: 5, y: -3 }, Math.PI / 3, { x: 2, y: 2 });

      const transformed = OrientedCapsule2D.transformByTransform2D(c, t);
      const expected = Capsule2D.transformByTransform2D(c.toCapsule(), t);
      const actualAsCap = transformed.toCapsule();

      expect(actualAsCap.start.approxEquals(expected.start, 1e-5)).toBe(true);
      expect(actualAsCap.end.approxEquals(expected.end, 1e-5)).toBe(true);
      expect(actualAsCap.radius).toBeCloseTo(expected.radius);

      // Non-uniform scale
      const nonUniform = new Transform2D({ x: 1, y: 2 }, Math.PI / 4, { x: 3, y: 1.5 });
      const nuTransformed = OrientedCapsule2D.transformByTransform2D(c, nonUniform);
      const nuExpected = Capsule2D.transformByTransform2D(c.toCapsule(), nonUniform);
      const nuActualCap = nuTransformed.toCapsule();
      expect(nuActualCap.start.approxEquals(nuExpected.start, 1e-5)).toBe(true);
      expect(nuActualCap.end.approxEquals(nuExpected.end, 1e-5)).toBe(true);
      expect(nuActualCap.radius).toBeCloseTo(nuExpected.radius);

      // Mat3 affine transform
      const m = Mat3.fromTranslation(3, 4)
        .mul(Mat3.fromRotation(Math.PI / 2))
        .mul(Mat3.fromScaling(2, 1));
      const mTransformed = OrientedCapsule2D.transformByMat3(c, m);
      const mExpected = Capsule2D.transformByMat3(c.toCapsule(), m);
      const mActualCap = mTransformed.toCapsule();
      expect(mActualCap.start.approxEquals(mExpected.start, 1e-5)).toBe(true);
      expect(mActualCap.end.approxEquals(mExpected.end, 1e-5)).toBe(true);
      expect(mActualCap.radius).toBeCloseTo(mExpected.radius);
    });
  });

  describe("spatial queries and intersection", () => {
    it("transforms points between world and local space", () => {
      const c = new OrientedCapsule2D({ x: 2, y: 3 }, 4, 1, Math.PI / 2);
      const worldPt = c.localToWorld({ x: 1, y: 2 });
      expect(worldPt.approxEquals({ x: 0, y: 4 })).toBe(true);
      expect(c.worldToLocal(worldPt).approxEquals({ x: 1, y: 2 })).toBe(true);
    });

    it("computes containsPoint, signedDistanceToPoint, distanceToPoint, closestPointOnSegment, and clampPoint", () => {
      // Horizontal capsule centered at (0, 0) spanning x in [-2, 2] with radius 1
      const c = new OrientedCapsule2D({ x: 0, y: 0 }, 2, 1, Math.PI / 2);

      expect(c.containsPoint({ x: 0, y: 0 })).toBe(true);
      expect(c.containsPoint({ x: 3, y: 0 })).toBe(true);
      expect(c.containsPoint({ x: 0, y: 1 })).toBe(true);
      expect(c.containsPoint({ x: 3.1, y: 0 })).toBe(false);
      expect(c.containsPoint({ x: 0, y: 1.1 })).toBe(false);

      expect(c.signedDistanceToPoint({ x: 0, y: 0 })).toBeCloseTo(-1);
      expect(c.signedDistanceToPoint({ x: 0, y: 1 })).toBeCloseTo(0);
      expect(c.signedDistanceToPoint({ x: 0, y: 4 })).toBeCloseTo(3);
      expect(c.signedDistanceToPoint({ x: 5, y: 0 })).toBeCloseTo(2);

      expect(c.distanceToPoint({ x: 1, y: 0.5 })).toBe(0);
      expect(c.distanceToPoint({ x: 5, y: 0 })).toBeCloseTo(2);

      expect(c.closestPointOnSegment({ x: 5, y: 3 }).approxEquals({ x: 2, y: 0 })).toBe(true);
      expect(c.clampPoint({ x: 1, y: 0.5 }).approxEquals({ x: 1, y: 0.5 })).toBe(true);
      expect(c.clampPoint({ x: 5, y: 0 }).approxEquals({ x: 3, y: 0 })).toBe(true);
      expect(c.clampPoint({ x: 0, y: 4 }).approxEquals({ x: 0, y: 1 })).toBe(true);
    });

    it("detects capsule-capsule intersection", () => {
      const a = new OrientedCapsule2D({ x: 0, y: 0 }, 2, 1, 0);
      const b = new OrientedCapsule2D({ x: 1.5, y: 0 }, 2, 1, Math.PI / 4);
      const far = new OrientedCapsule2D({ x: 10, y: 0 }, 2, 1, 0);
      const touching = new OrientedCapsule2D({ x: 2, y: 0 }, 2, 1, 0);
      const empty = new OrientedCapsule2D().makeEmpty();

      expect(a.intersects(b)).toBe(true);
      expect(a.intersects(touching)).toBe(true);
      expect(a.intersects(far)).toBe(false);
      expect(a.intersects(empty)).toBe(false);
      expect(empty.intersects(a)).toBe(false);

      // Degenerate zero-halfHeight (circles)
      const c1 = new OrientedCapsule2D({ x: 0, y: 0 }, 0, 1, 0);
      const c2 = new OrientedCapsule2D({ x: 1.9, y: 0 }, 0, 1, 0);
      const c3 = new OrientedCapsule2D({ x: 2.1, y: 0 }, 0, 1, 0);
      expect(c1.intersects(c2)).toBe(true);
      expect(c1.intersects(c3)).toBe(false);
    });

    it("supports equals, approxEquals, isFinite, and toString", () => {
      const a = new OrientedCapsule2D({ x: 1, y: 2 }, 3, 1, 0.5);
      const b = new OrientedCapsule2D({ x: 1 + 1e-7, y: 2 }, 3, 1, 0.5);
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b)).toBe(true);
      expect(OrientedCapsule2D.approxEquals(a, b)).toBe(true);
      expect(a.isFinite()).toBe(true);
      expect(new OrientedCapsule2D({ x: NaN, y: 0 }, 1, 1, 0).isFinite()).toBe(false);
      expect(a.toString()).toContain("OrientedCapsule2D(");
    });
  });
});
