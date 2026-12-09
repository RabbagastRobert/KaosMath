import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Capsule3D } from "../../../src/geometry/3d/Capsule3D.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Capsule3D", () => {
  describe("construction, defaults, constants & immutability", () => {
    it("constructs default zero capsule matching Capsule3D.ZERO", () => {
      const c = new Capsule3D();
      expect(c.equals(Capsule3D.ZERO)).toBe(true);
      expect(c.isEmpty()).toBe(false);
      expect(Capsule3D.STRIDE).toBe(7);
      expect(Capsule3D.EPSILON).toBeGreaterThan(0);
    });

    it("deeply freezes ZERO and UNIT constants", () => {
      expect(Object.isFrozen(Capsule3D.ZERO)).toBe(true);
      expect(Object.isFrozen(Capsule3D.ZERO.start)).toBe(true);
      expect(Object.isFrozen(Capsule3D.ZERO.end)).toBe(true);
      expect(Object.isFrozen(Capsule3D.UNIT)).toBe(true);
      expect(Object.isFrozen(Capsule3D.UNIT.start)).toBe(true);
      expect(Object.isFrozen(Capsule3D.UNIT.end)).toBe(true);
      expect(Capsule3D.UNIT.start).toEqual({ x: 0, y: -0.5, z: 0 });
      expect(Capsule3D.UNIT.end).toEqual({ x: 0, y: 0.5, z: 0 });
      expect(Capsule3D.UNIT.radius).toBe(1);
    });

    it("deep-copies start and end in constructor", () => {
      const s = new Vec3(1, 2, 3);
      const e = new Vec3(4, 5, 6);
      const c = new Capsule3D(s, e, 2);
      s.set(0, 0, 0);
      e.set(0, 0, 0);
      expect(c.start).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.end).toEqual({ x: 4, y: 5, z: 6 });
      expect(c.radius).toBe(2);
    });
  });

  describe("mutators, empty state, copying & cloning", () => {
    it("supports set, component setters, zero, makeEmpty, copy, clone, and static from", () => {
      const c = new Capsule3D();
      expect(c.set({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, 2)).toBe(c);
      expect(c.start).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.end).toEqual({ x: 4, y: 5, z: 6 });
      expect(c.radius).toBe(2);

      expect(c.setStart(7, 8, 9)).toBe(c);
      expect(c.start).toEqual({ x: 7, y: 8, z: 9 });
      expect(c.setStartVec({ x: -1, y: -2, z: -3 })).toBe(c);
      expect(c.start).toEqual({ x: -1, y: -2, z: -3 });

      expect(c.setEnd(10, 11, 12)).toBe(c);
      expect(c.end).toEqual({ x: 10, y: 11, z: 12 });
      expect(c.setEndVec({ x: 2, y: 3, z: 4 })).toBe(c);
      expect(c.end).toEqual({ x: 2, y: 3, z: 4 });

      expect(c.setRadius(5)).toBe(c);
      expect(c.radius).toBe(5);

      const cloned = c.clone();
      expect(cloned).not.toBe(c);
      expect(cloned.equals(c)).toBe(true);

      const copied = new Capsule3D();
      expect(copied.copy(c)).toBe(copied);
      expect(copied.equals(c)).toBe(true);

      const out = new Capsule3D();
      expect(Capsule3D.from(c, out)).toBe(out);
      expect(out.equals(c)).toBe(true);
      expect(Capsule3D.from(c).equals(c)).toBe(true);

      expect(c.zero()).toBe(c);
      expect(c.equals(Capsule3D.ZERO)).toBe(true);

      expect(c.makeEmpty()).toBe(c);
      expect(c.isEmpty()).toBe(true);
      expect(Capsule3D.isEmpty(c)).toBe(true);
    });
  });

  describe("construction helpers (fromCenterHeight, fromCenterAxis)", () => {
    it("constructs vertical capsule via fromCenterHeight (normal and collapsed)", () => {
      const c = new Capsule3D();
      expect(c.fromCenterHeight({ x: 1, y: 2, z: 3 }, 10, 2)).toBe(c);
      expect(c.start).toEqual({ x: 1, y: -1, z: 3 });
      expect(c.end).toEqual({ x: 1, y: 5, z: 3 });
      expect(c.radius).toBe(2);

      // Collapsed when height <= 2 * radius
      const out = new Capsule3D();
      expect(Capsule3D.fromCenterHeight({ x: 1, y: 2, z: 3 }, 3, 2, out)).toBe(out);
      expect(out.start).toEqual({ x: 1, y: 2, z: 3 });
      expect(out.end).toEqual({ x: 1, y: 2, z: 3 });
      expect(out.radius).toBe(2);
    });

    it("constructs oriented capsule via fromCenterAxis (normal and zero-length axis)", () => {
      const out = new Capsule3D();
      expect(Capsule3D.fromCenterAxis({ x: 1, y: 2, z: 3 }, { x: 3, y: 0, z: 0 }, 4, 1, out)).toBe(
        out,
      );
      expect(out.start).toEqual({ x: -1, y: 2, z: 3 });
      expect(out.end).toEqual({ x: 3, y: 2, z: 3 });
      expect(out.radius).toBe(1);

      // Zero-length axis collapses to center
      const deg = Capsule3D.fromCenterAxis({ x: 1, y: 2, z: 3 }, { x: 0, y: 0, z: 0 }, 4, 1);
      expect(deg.start).toEqual({ x: 1, y: 2, z: 3 });
      expect(deg.end).toEqual({ x: 1, y: 2, z: 3 });
      expect(deg.radius).toBe(1);
    });
  });

  describe("array & SoA serialization", () => {
    it("round-trips toArray and fromArray with default and non-zero offsets", () => {
      const c = new Capsule3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, 2.5);
      expect(c.toArray()).toEqual([1, 2, 3, 4, 5, 6, 2.5]);

      const buf = new Float32Array(16);
      expect(c.toArray(buf, 4)).toBe(buf);
      expect(Capsule3D.fromArray(buf, 4).equals(c)).toBe(true);

      const out = new Capsule3D();
      expect(Capsule3D.fromArray(buf, 4, out)).toBe(out);
      expect(out.equals(c)).toBe(true);

      const inst = new Capsule3D();
      expect(inst.fromArray(buf, 4)).toBe(inst);
      expect(inst.equals(c)).toBe(true);
    });

    it("round-trips toSoA and fromSoA (instance and static) at non-zero index", () => {
      const c = new Capsule3D({ x: -1, y: 2, z: -3 }, { x: 4, y: -5, z: 6 }, 1.5);
      const sx = new Float32Array(4);
      const sy = new Float32Array(4);
      const sz = new Float32Array(4);
      const ex = new Float32Array(4);
      const ey = new Float32Array(4);
      const ez = new Float32Array(4);
      const radii = new Float32Array(4);

      expect(c.toSoA(sx, sy, sz, ex, ey, ez, radii, 2)).toBe(c);

      const inst = new Capsule3D();
      expect(inst.fromSoA(sx, sy, sz, ex, ey, ez, radii, 2)).toBe(inst);
      expect(inst.equals(c)).toBe(true);

      const out = new Capsule3D();
      expect(Capsule3D.fromSoA(sx, sy, sz, ex, ey, ez, radii, 2, out)).toBe(out);
      expect(out.equals(c)).toBe(true);
    });
  });

  describe("metrics & derived geometry", () => {
    it("computes lengths, diameter, area, volume, center, direction, and bounds", () => {
      const c = Capsule3D.fromCenterHeight({ x: 1, y: 2, z: 3 }, 10, 2); // seg=6, r=2
      expect(c.segmentLengthSq()).toBe(36);
      expect(Capsule3D.segmentLengthSq(c)).toBe(36);
      expect(c.segmentLength()).toBe(6);
      expect(Capsule3D.segmentLength(c)).toBe(6);
      expect(c.totalLength()).toBe(10);
      expect(Capsule3D.totalLength(c)).toBe(10);
      expect(c.diameter()).toBe(4);
      expect(c.surfaceArea()).toBeCloseTo(2 * Math.PI * 2 * (6 + 4));
      expect(Capsule3D.surfaceArea(c)).toBeCloseTo(2 * Math.PI * 2 * (6 + 4));
      expect(c.volume()).toBeCloseTo(Math.PI * 4 * 6 + (4 / 3) * Math.PI * 8);
      expect(Capsule3D.volume(c)).toBeCloseTo(Math.PI * 4 * 6 + (4 / 3) * Math.PI * 8);

      const centerOut = new Vec3();
      expect(c.getCenter(centerOut)).toBe(centerOut);
      expect(centerOut).toEqual({ x: 1, y: 2, z: 3 });
      expect(Capsule3D.getCenter(c)).toEqual({ x: 1, y: 2, z: 3 });

      const dirOut = new Vec3();
      expect(c.getDirection(dirOut)).toBe(dirOut);
      expect(dirOut).toEqual({ x: 0, y: 1, z: 0 });

      const boundsOut = new AABB3D();
      expect(c.getBounds(boundsOut)).toBe(boundsOut);
      expect(boundsOut.min).toEqual({ x: -1, y: -3, z: 1 });
      expect(boundsOut.max).toEqual({ x: 3, y: 7, z: 5 });
    });

    it("handles degenerate sphere-capsule (start === end) and empty capsule metrics", () => {
      const sphereCap = new Capsule3D({ x: 1, y: 2, z: 3 }, { x: 1, y: 2, z: 3 }, 3);
      expect(sphereCap.segmentLength()).toBe(0);
      expect(sphereCap.getDirection()).toEqual({ x: 0, y: 0, z: 0 });
      expect(sphereCap.surfaceArea()).toBeCloseTo(4 * Math.PI * 9);
      expect(sphereCap.volume()).toBeCloseTo((4 / 3) * Math.PI * 27);

      const empty = new Capsule3D().makeEmpty();
      expect(empty.segmentLengthSq()).toBe(0);
      expect(Capsule3D.segmentLengthSq(empty)).toBe(0);
      expect(empty.segmentLength()).toBe(0);
      expect(Capsule3D.segmentLength(empty)).toBe(0);
      expect(empty.totalLength()).toBe(0);
      expect(Capsule3D.totalLength(empty)).toBe(0);
      expect(empty.diameter()).toBe(0);
      expect(empty.surfaceArea()).toBe(0);
      expect(Capsule3D.surfaceArea(empty)).toBe(0);
      expect(empty.volume()).toBe(0);
      expect(Capsule3D.volume(empty)).toBe(0);
      expect(empty.getDirection()).toEqual({ x: 0, y: 0, z: 0 });
      expect(empty.getBounds().isEmpty()).toBe(true);
    });
  });

  describe("transformations", () => {
    it("translates, scales, expandsByScalar, and lerps (mutating and static out)", () => {
      const c = new Capsule3D({ x: -2, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }, 1);
      const out = new Capsule3D();

      expect(Capsule3D.translate(c, { x: 1, y: 2, z: 3 }, out)).toBe(out);
      expect(out.start).toEqual({ x: -1, y: 2, z: 3 });
      expect(out.end).toEqual({ x: 3, y: 2, z: 3 });

      expect(Capsule3D.scale(c, -2, out)).toBe(out);
      expect(out.start).toEqual({ x: -4, y: 0, z: 0 });
      expect(out.end).toEqual({ x: 4, y: 0, z: 0 });
      expect(out.radius).toBe(2);

      expect(Capsule3D.expandByScalar(c, 1.5, out)).toBe(out);
      expect(out.radius).toBe(2.5);
      expect(Capsule3D.expandByScalar(c, -5, out)).toBe(out);
      expect(out.radius).toBe(0);

      const b = new Capsule3D({ x: 2, y: 4, z: 0 }, { x: 6, y: 4, z: 0 }, 3);
      expect(Capsule3D.lerp(c, b, 0.5, out)).toBe(out);
      expect(out.start).toEqual({ x: 0, y: 2, z: 0 });
      expect(out.end).toEqual({ x: 4, y: 2, z: 0 });
      expect(out.radius).toBe(2);

      const mut = c.clone();
      expect(mut.lerp(b, 0.25)).toBe(mut);
      expect(mut.radius).toBe(1.5);
    });

    it("transforms by Transform3D and Mat4 (including non-uniform scale)", () => {
      const c = Capsule3D.fromCenterAxis({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, 4, 1);
      const out = new Capsule3D();

      const t = new Transform3D(
        { x: 1, y: 2, z: 3 },
        Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2),
        { x: 2, y: 3, z: 1 },
      );
      expect(Capsule3D.transformByTransform3D(c, t, out)).toBe(out);
      expect(out.start.x).toBeCloseTo(1);
      expect(out.start.y).toBeCloseTo(-2);
      expect(out.start.z).toBeCloseTo(3);
      expect(out.end.x).toBeCloseTo(1);
      expect(out.end.y).toBeCloseTo(6);
      expect(out.end.z).toBeCloseTo(3);
      expect(out.radius).toBeCloseTo(3); // max(|2|, |3|, |1|)

      const m = Mat4.fromTranslation(3, 4, 5).mul(Mat4.fromScaling(1, 2, 4));
      expect(Capsule3D.transformByMat4(c, m, out)).toBe(out);
      expect(out.start).toEqual({ x: 1, y: 4, z: 5 });
      expect(out.end).toEqual({ x: 5, y: 4, z: 5 });
      expect(out.radius).toBeCloseTo(4);
    });

    it("treats transforms as no-ops on empty capsules", () => {
      const empty = new Capsule3D().makeEmpty();
      empty.translate({ x: 5, y: 5, z: 5 });
      empty.scale(3);
      empty.expandByScalar(5);
      empty.transformByTransform3D(
        new Transform3D({ x: 1, y: 2, z: 3 }, Quat.IDENTITY, { x: 2, y: 2, z: 2 }),
      );
      empty.transformByMat4(Mat4.fromTranslation(1, 2, 3));
      expect(empty.isEmpty()).toBe(true);
      expect(empty.start).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("spatial queries", () => {
    it("computes closestPointOnSegment, SDF, distance, distanceSq, clampPoint, and getSupport", () => {
      const c = Capsule3D.fromCenterAxis({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, 4, 1);

      const segOut = new Vec3();
      expect(c.closestPointOnSegment({ x: 5, y: 3, z: -2 }, segOut)).toBe(segOut);
      expect(segOut).toEqual({ x: 2, y: 0, z: 0 });
      expect(Capsule3D.closestPointOnSegment(c, { x: -5, y: 3, z: 0 })).toEqual({
        x: -2,
        y: 0,
        z: 0,
      });
      expect(c.closestPointOnSegment({ x: 0.5, y: 3, z: 0 })).toEqual({ x: 0.5, y: 0, z: 0 });

      // Degenerate zero-length segment
      const deg = new Capsule3D({ x: 1, y: 2, z: 3 }, { x: 1, y: 2, z: 3 }, 2);
      expect(deg.closestPointOnSegment({ x: 9, y: 9, z: 9 })).toEqual({ x: 1, y: 2, z: 3 });
      expect(deg.signedDistanceToPoint({ x: 4, y: 2, z: 3 })).toBeCloseTo(1);
      expect(deg.distanceToPointSq({ x: 4, y: 2, z: 3 })).toBeCloseTo(1);
      expect(deg.clampPoint({ x: 5, y: 2, z: 3 })).toEqual({ x: 3, y: 2, z: 3 });

      // Signed & unsigned distance on normal capsule
      expect(c.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(-1);
      expect(c.signedDistanceToPoint({ x: 0, y: 1, z: 0 })).toBe(0);
      expect(c.signedDistanceToPoint({ x: 0, y: 0, z: 4 })).toBe(3);
      expect(c.signedDistanceToPoint({ x: 5, y: 0, z: 0 })).toBe(2);
      expect(c.distanceToPoint({ x: 1, y: 0.5, z: 0 })).toBe(0);
      expect(c.distanceToPoint({ x: 5, y: 0, z: 0 })).toBe(2);
      expect(c.distanceToPointSq({ x: 1, y: 0.5, z: 0 })).toBe(0);
      expect(c.distanceToPointSq({ x: 5, y: 0, z: 0 })).toBe(4);
      expect(c.distanceToPointSq({ x: 0, y: 0, z: 4 })).toBe(9);

      // clampPoint
      const clampOut = new Vec3();
      expect(c.clampPoint({ x: 1, y: 0.5, z: 0 }, clampOut)).toBe(clampOut);
      expect(clampOut).toEqual({ x: 1, y: 0.5, z: 0 });
      expect(c.clampPoint({ x: 5, y: 0, z: 0 })).toEqual({ x: 3, y: 0, z: 0 });
      expect(c.clampPoint({ x: 0, y: 4, z: 0 })).toEqual({ x: 0, y: 1, z: 0 });

      // getSupport
      const supOut = new Vec3();
      expect(c.getSupport({ x: 1, y: 0, z: 0 }, supOut)).toBe(supOut);
      expect(supOut).toEqual({ x: 3, y: 0, z: 0 });
      expect(c.getSupport({ x: -1, y: 0, z: 0 })).toEqual({ x: -3, y: 0, z: 0 });
      expect(c.getSupport({ x: 0, y: 1, z: 0 })).toEqual({ x: -2, y: 1, z: 0 });
      expect(c.getSupport({ x: 0, y: 0, z: 0 })).toEqual({ x: -2, y: 0, z: 0 });

      // Empty capsule spatial queries
      const empty = new Capsule3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 0, z: 0 }, -1);
      expect(empty.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPointSq({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.clampPoint({ x: 9, y: 9, z: 9 })).toEqual({ x: 2, y: 0, z: 0 });
      expect(empty.getSupport({ x: 1, y: 0, z: 0 })).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("comparisons & diagnostics", () => {
    it("supports equals, approxEquals, isFinite, and toString", () => {
      const a = new Capsule3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, 2);
      const b = a.clone();
      expect(a.equals(b)).toBe(true);
      expect(Capsule3D.equals(a, b)).toBe(true);

      b.radius = 2 + 1e-7;
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b, 1e-6)).toBe(true);
      expect(Capsule3D.approxEquals(a, b, 1e-6)).toBe(true);
      expect(a.approxEquals(b, 1e-8)).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(new Capsule3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }, Number.NaN).isFinite()).toBe(
        false,
      );
      expect(
        new Capsule3D(
          { x: Number.POSITIVE_INFINITY, y: 0, z: 0 },
          { x: 1, y: 1, z: 1 },
          1,
        ).isFinite(),
      ).toBe(false);

      expect(a.toString()).toBe("Capsule3D(start=(1, 2, 3), end=(4, 5, 6), radius=2)");
    });
  });
});
