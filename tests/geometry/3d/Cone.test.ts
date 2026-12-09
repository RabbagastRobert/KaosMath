import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Cone } from "../../../src/geometry/3d/Cone.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Cone", () => {
  describe("construction, defaults, constants & immutability", () => {
    it("constructs default zero cone matching Cone.ZERO", () => {
      const c = new Cone();
      expect(c.equals(Cone.ZERO)).toBe(true);
      expect(c.isEmpty()).toBe(false);
      expect(Cone.STRIDE).toBe(8);
      expect(Cone.EPSILON).toBeGreaterThan(0);
    });

    it("deeply freezes ZERO and UNIT constants", () => {
      expect(Object.isFrozen(Cone.ZERO)).toBe(true);
      expect(Object.isFrozen(Cone.ZERO.apex)).toBe(true);
      expect(Object.isFrozen(Cone.ZERO.direction)).toBe(true);
      expect(Object.isFrozen(Cone.UNIT)).toBe(true);
      expect(Object.isFrozen(Cone.UNIT.apex)).toBe(true);
      expect(Object.isFrozen(Cone.UNIT.direction)).toBe(true);
      expect(Cone.UNIT.apex).toEqual({ x: 0, y: 1, z: 0 });
      expect(Cone.UNIT.direction).toEqual({ x: 0, y: -1, z: 0 });
      expect(Cone.UNIT.height).toBe(1);
      expect(Cone.UNIT.radius).toBe(1);
    });

    it("deep-copies apex and direction in constructor", () => {
      const apex = new Vec3(1, 2, 3);
      const dir = new Vec3(0, 1, 0);
      const c = new Cone(apex, dir, 4, 3);
      apex.set(0, 0, 0);
      dir.set(0, 0, 0);
      expect(c.apex).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.direction).toEqual({ x: 0, y: 1, z: 0 });
    });
  });

  describe("mutators, empty state, copying & cloning", () => {
    it("supports set, component setters, normalizeDirection, zero, makeEmpty, copy, clone, and static from", () => {
      const c = new Cone();
      expect(c.set({ x: 1, y: 2, z: 3 }, { x: 0, y: 3, z: 4 }, 5, 2)).toBe(c);
      expect(c.normalizeDirection()).toBe(c);
      expect(c.direction.y).toBeCloseTo(0.6);
      expect(c.direction.z).toBeCloseTo(0.8);

      // Zero direction falls back to (0, -1, 0)
      c.setDirection(0, 0, 0).normalizeDirection();
      expect(c.direction).toEqual({ x: 0, y: -1, z: 0 });

      expect(c.setApex(4, 5, 6)).toBe(c);
      expect(c.apex).toEqual({ x: 4, y: 5, z: 6 });
      expect(c.setApexVec({ x: -1, y: -2, z: -3 })).toBe(c);
      expect(c.apex).toEqual({ x: -1, y: -2, z: -3 });

      expect(c.setDirectionVec({ x: 1, y: 0, z: 0 })).toBe(c);
      expect(c.direction).toEqual({ x: 1, y: 0, z: 0 });

      expect(c.setHeight(7)).toBe(c);
      expect(c.height).toBe(7);
      expect(c.setRadius(3)).toBe(c);
      expect(c.radius).toBe(3);

      const cloned = c.clone();
      expect(cloned).not.toBe(c);
      expect(cloned.equals(c)).toBe(true);

      const copied = new Cone();
      expect(copied.copy(c)).toBe(copied);
      expect(copied.equals(c)).toBe(true);

      const out = new Cone();
      expect(Cone.from(c, out)).toBe(out);
      expect(out.equals(c)).toBe(true);
      expect(Cone.from(c).equals(c)).toBe(true);

      expect(c.zero()).toBe(c);
      expect(c.equals(Cone.ZERO)).toBe(true);

      expect(c.makeEmpty()).toBe(c);
      expect(c.isEmpty()).toBe(true);
      expect(Cone.isEmpty(c)).toBe(true);
    });

    it("treats negative height or negative radius as empty", () => {
      expect(new Cone({ x: 0, y: 0, z: 0 }, { x: 0, y: -1, z: 0 }, -1, 2).isEmpty()).toBe(true);
      expect(new Cone({ x: 0, y: 0, z: 0 }, { x: 0, y: -1, z: 0 }, 2, -1).isEmpty()).toBe(true);
    });
  });

  describe("construction helpers (fromHalfAngle, fromApexBaseCenter)", () => {
    it("constructs via fromHalfAngle (normal, zero direction, negative height)", () => {
      const out = new Cone();
      expect(
        Cone.fromHalfAngle({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -2 }, 4, Math.PI / 4, out),
      ).toBe(out);
      expect(out.direction).toEqual({ x: 0, y: 0, z: -1 });
      expect(out.height).toBe(4);
      expect(out.radius).toBeCloseTo(4);

      // Zero direction defaults to (0, -1, 0)
      const zeroDir = Cone.fromHalfAngle(
        { x: 1, y: 2, z: 3 },
        { x: 0, y: 0, z: 0 },
        2,
        Math.PI / 4,
      );
      expect(zeroDir.direction).toEqual({ x: 0, y: -1, z: 0 });

      // Negative height produces empty cone (radius = -1)
      const empty = Cone.fromHalfAngle(
        { x: 0, y: 0, z: 0 },
        { x: 0, y: -1, z: 0 },
        -2,
        Math.PI / 4,
      );
      expect(empty.isEmpty()).toBe(true);
      expect(empty.radius).toBe(-1);
    });

    it("constructs via fromApexBaseCenter (normal and degenerate coincident points)", () => {
      const out = new Cone();
      expect(Cone.fromApexBaseCenter({ x: 0, y: 4, z: 0 }, { x: 0, y: 0, z: 0 }, 3, out)).toBe(out);
      expect(out.direction).toEqual({ x: 0, y: -1, z: 0 });
      expect(out.height).toBe(4);
      expect(out.radius).toBe(3);

      // Coincident apex and baseCenter
      const deg = Cone.fromApexBaseCenter({ x: 1, y: 2, z: 3 }, { x: 1, y: 2, z: 3 }, 3);
      expect(deg.direction).toEqual({ x: 0, y: -1, z: 0 });
      expect(deg.height).toBe(0);
      expect(deg.radius).toBe(3);
    });
  });

  describe("array & SoA serialization", () => {
    it("round-trips toArray and fromArray with default and non-zero offsets", () => {
      const c = new Cone({ x: 1, y: 2, z: 3 }, { x: 0, y: -1, z: 0 }, 4, 3);
      expect(c.toArray()).toEqual([1, 2, 3, 0, -1, 0, 4, 3]);

      const buf = new Float32Array(16);
      expect(c.toArray(buf, 3)).toBe(buf);
      expect(Cone.fromArray(buf, 3).equals(c)).toBe(true);

      const out = new Cone();
      expect(Cone.fromArray(buf, 3, out)).toBe(out);
      expect(out.equals(c)).toBe(true);

      const inst = new Cone();
      expect(inst.fromArray(buf, 3)).toBe(inst);
      expect(inst.equals(c)).toBe(true);
    });

    it("round-trips toSoA and fromSoA (instance and static) at non-zero index", () => {
      const c = new Cone({ x: 1, y: 4, z: -2 }, { x: 1, y: 0, z: 0 }, 5, 2.5);
      const ax = new Float32Array(4);
      const ay = new Float32Array(4);
      const az = new Float32Array(4);
      const dx = new Float32Array(4);
      const dy = new Float32Array(4);
      const dz = new Float32Array(4);
      const h = new Float32Array(4);
      const r = new Float32Array(4);

      expect(c.toSoA(ax, ay, az, dx, dy, dz, h, r, 1)).toBe(c);
      const inst = new Cone();
      expect(inst.fromSoA(ax, ay, az, dx, dy, dz, h, r, 1)).toBe(inst);
      expect(inst.equals(c)).toBe(true);

      Cone.toSoA(Cone.UNIT, ax, ay, az, dx, dy, dz, h, r, 3);
      const out = new Cone();
      expect(Cone.fromSoA(ax, ay, az, dx, dy, dz, h, r, 3, out)).toBe(out);
      expect(out.equals(Cone.UNIT)).toBe(true);
    });
  });

  describe("metrics & derived geometry", () => {
    it("computes halfAngle, slantHeight, areas, volume, baseCenter, centroid, and tight bounds", () => {
      // 3-4-5 right cone: apex=(0,4,0), base=(0,0,0), r=3, h=4, slant=5
      const c = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 3);

      expect(c.halfAngle()).toBeCloseTo(Math.atan2(3, 4));
      expect(Cone.halfAngle(c)).toBeCloseTo(Math.atan2(3, 4));
      expect(c.slantHeight()).toBe(5);
      expect(Cone.slantHeight(c)).toBe(5);
      expect(c.baseArea()).toBeCloseTo(9 * Math.PI);
      expect(c.lateralArea()).toBeCloseTo(15 * Math.PI);
      expect(c.surfaceArea()).toBeCloseTo(24 * Math.PI);
      expect(Cone.surfaceArea(c)).toBeCloseTo(24 * Math.PI);
      expect(c.volume()).toBeCloseTo(12 * Math.PI);
      expect(Cone.volume(c)).toBeCloseTo(12 * Math.PI);

      const baseOut = new Vec3();
      expect(c.getBaseCenter(baseOut)).toBe(baseOut);
      expect(baseOut).toEqual({ x: 0, y: 0, z: 0 });

      const centOut = new Vec3();
      expect(c.getCentroid(centOut)).toBe(centOut);
      expect(centOut).toEqual({ x: 0, y: 1, z: 0 });

      const boundsOut = new AABB3D();
      expect(c.getBounds(boundsOut)).toBe(boundsOut);
      expect(boundsOut.min).toEqual({ x: -3, y: 0, z: -3 });
      expect(boundsOut.max).toEqual({ x: 3, y: 4, z: 3 });

      // Tilted cone along +X: apex=(0,0,0), base=(4,0,0), r=3 -> x in [0,4], y in [-3,3], z in [-3,3]
      const xCone = new Cone({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, 4, 3);
      const xb = xCone.getBounds();
      expect(xb.min.x).toBeCloseTo(0);
      expect(xb.max.x).toBeCloseTo(4);
      expect(xb.min.y).toBeCloseTo(-3);
      expect(xb.max.y).toBeCloseTo(3);
      expect(xb.min.z).toBeCloseTo(-3);
      expect(xb.max.z).toBeCloseTo(3);
    });

    it("handles empty cone and zero-direction fallback in derived geometry", () => {
      const empty = new Cone({ x: 1, y: 2, z: 3 }, { x: 0, y: -1, z: 0 }, -1, -1);
      expect(empty.halfAngle()).toBe(0);
      expect(Cone.halfAngle(empty)).toBe(0);
      expect(empty.slantHeight()).toBe(0);
      expect(Cone.slantHeight(empty)).toBe(0);
      expect(empty.baseArea()).toBe(0);
      expect(empty.lateralArea()).toBe(0);
      expect(empty.surfaceArea()).toBe(0);
      expect(Cone.surfaceArea(empty)).toBe(0);
      expect(empty.volume()).toBe(0);
      expect(Cone.volume(empty)).toBe(0);
      expect(empty.getBaseCenter()).toEqual({ x: 1, y: 2, z: 3 });
      expect(empty.getCentroid()).toEqual({ x: 1, y: 2, z: 3 });
      expect(empty.getBounds().isEmpty()).toBe(true);

      // Zero direction falls back to (0, -1, 0)
      const zeroDir = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: 0, z: 0 }, 4, 3);
      expect(zeroDir.getBaseCenter()).toEqual({ x: 0, y: 0, z: 0 });
      expect(zeroDir.getCentroid()).toEqual({ x: 0, y: 1, z: 0 });
      expect(zeroDir.getBounds().min).toEqual({ x: -3, y: 0, z: -3 });
    });
  });

  describe("transformations", () => {
    it("translates, scales, and lerps (mutating and static out)", () => {
      const c = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 3);
      const out = new Cone();

      expect(Cone.translate(c, { x: 1, y: 2, z: 3 }, out)).toBe(out);
      expect(out.apex).toEqual({ x: 1, y: 6, z: 3 });

      expect(Cone.scale(c, -2, out)).toBe(out);
      expect(out.height).toBe(8);
      expect(out.radius).toBe(6);

      const b = new Cone({ x: 2, y: 4, z: 0 }, { x: 1, y: 0, z: 0 }, 8, 5);
      expect(Cone.lerp(c, b, 0.5, out)).toBe(out);
      expect(out.apex).toEqual({ x: 1, y: 4, z: 0 });
      expect(out.direction.x).toBeCloseTo(Math.SQRT1_2);
      expect(out.direction.y).toBeCloseTo(-Math.SQRT1_2);
      expect(out.height).toBe(6);
      expect(out.radius).toBe(4);

      const mut = c.clone();
      expect(mut.lerp(b, 0.5)).toBe(mut);
      expect(mut.approxEquals(out, 1e-6)).toBe(true);
    });

    it("transforms by Transform3D and Mat4 (rotation, scaling, zero-scale, empty no-op)", () => {
      const c = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 3);
      const out = new Cone();

      const t = new Transform3D(
        { x: 1, y: 0, z: 0 },
        Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2),
        { x: 2, y: 2, z: 2 },
      );
      expect(Cone.transformByTransform3D(c, t, out)).toBe(out);
      expect(out.direction.x).toBeCloseTo(1);
      expect(out.direction.y).toBeCloseTo(0);
      expect(out.height).toBeCloseTo(8);
      expect(out.radius).toBeCloseTo(6);

      const moved = Cone.transformByMat4(c, Mat4.fromTranslation(2, 3, 4), out);
      expect(moved).toBe(out);
      expect(moved.apex).toEqual({ x: 2, y: 7, z: 4 });

      // Zero scale collapses height and radius to 0
      const zeroScaled = Cone.transformByMat4(c, Mat4.fromScaling(0, 0, 0));
      expect(zeroScaled.height).toBe(0);
      expect(zeroScaled.radius).toBe(0);

      // Empty cone is a no-op
      const empty = new Cone().makeEmpty();
      empty.translate({ x: 5, y: 5, z: 5 });
      empty.scale(3);
      empty.transformByTransform3D(t);
      empty.transformByMat4(Mat4.fromTranslation(2, 3, 4));
      expect(empty.isEmpty()).toBe(true);
      expect(empty.apex).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("spatial queries", () => {
    it("computes SDF, distance, distanceSq, clampPoint across all cone regions", () => {
      // 3-4-5 cone: apex=(0,4,0), dir=(0,-1,0), h=4, r=3
      const c = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 3);

      // Boundary & interior
      expect(c.signedDistanceToPoint({ x: 0, y: 4, z: 0 })).toBeCloseTo(0); // apex
      expect(c.signedDistanceToPoint({ x: 3, y: 0, z: 0 })).toBeCloseTo(0); // base rim
      expect(c.signedDistanceToPoint({ x: 0, y: 1, z: 0 })).toBeCloseTo(-1); // inside
      expect(c.distanceToPoint({ x: 0, y: 1, z: 0 })).toBe(0);
      expect(c.distanceToPointSq({ x: 0, y: 1, z: 0 })).toBe(0);

      // Above apex
      expect(c.signedDistanceToPoint({ x: 0, y: 7, z: 0 })).toBeCloseTo(3);
      expect(c.distanceToPoint({ x: 0, y: 7, z: 0 })).toBeCloseTo(3);
      expect(c.distanceToPointSq({ x: 0, y: 7, z: 0 })).toBeCloseTo(9);

      // Below base center
      expect(c.signedDistanceToPoint({ x: 0, y: -2, z: 0 })).toBeCloseTo(2);
      expect(c.distanceToPointSq({ x: 0, y: -2, z: 0 })).toBeCloseTo(4);

      // Outside lateral surface: midpoint of slant is (1.5, 2, 0), outward normal is (4/5, 3/5, 0)
      const lateralPt = { x: 1.5 + 4, y: 2 + 3, z: 0 };
      expect(c.signedDistanceToPoint(lateralPt)).toBeCloseTo(5);
      expect(c.distanceToPointSq(lateralPt)).toBeCloseTo(25);

      // Outside base rim: (6, -4, 0) -> nearest is rim (3, 0, 0), dist = 5
      expect(c.signedDistanceToPoint({ x: 6, y: -4, z: 0 })).toBeCloseTo(5);
      expect(c.distanceToPointSq({ x: 6, y: -4, z: 0 })).toBeCloseTo(25);

      // clampPoint
      const out = new Vec3();
      expect(c.clampPoint({ x: 0, y: 1, z: 0 }, out)).toBe(out);
      expect(out).toEqual({ x: 0, y: 1, z: 0 });
      expect(c.clampPoint({ x: 0, y: 7, z: 0 })).toEqual({ x: 0, y: 4, z: 0 });
      expect(c.clampPoint({ x: 0, y: -2, z: 0 })).toEqual({ x: 0, y: 0, z: 0 });
      expect(c.clampPoint({ x: 6, y: -4, z: 0 }).approxEquals({ x: 3, y: 0, z: 0 })).toBe(true);
      expect(c.clampPoint(lateralPt).approxEquals({ x: 1.5, y: 2, z: 0 })).toBe(true);
    });

    it("handles degenerate zero-height disk, zero-radius needle, zero-size point, and empty cones", () => {
      // Zero-height disk: apex=(0,0,0), h=0, r=3
      const disk = new Cone({ x: 0, y: 0, z: 0 }, { x: 0, y: -1, z: 0 }, 0, 3);
      expect(disk.signedDistanceToPoint({ x: 1, y: 0, z: 0 })).toBe(0);
      expect(disk.distanceToPointSq({ x: 1, y: 0, z: 0 })).toBe(0);
      expect(disk.distanceToPoint({ x: 5, y: 0, z: 0 })).toBeCloseTo(2);
      expect(disk.clampPoint({ x: 1, y: 0, z: 0 })).toEqual({ x: 1, y: 0, z: 0 });
      expect(disk.clampPoint({ x: 5, y: 0, z: 0 })).toEqual({ x: 3, y: 0, z: 0 });

      // Zero-radius needle: apex=(0,4,0), h=4, r=0
      const needle = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 0);
      expect(needle.distanceToPoint({ x: 3, y: 2, z: 0 })).toBeCloseTo(3);
      expect(needle.clampPoint({ x: 3, y: 2, z: 0 })).toEqual({ x: 0, y: 2, z: 0 });

      // Zero-size point cone: h=0, r=0
      const pt = new Cone({ x: 1, y: 2, z: 3 }, { x: 0, y: -1, z: 0 }, 0, 0);
      expect(pt.distanceToPoint({ x: 4, y: 6, z: 3 })).toBeCloseTo(5);
      expect(pt.clampPoint({ x: 4, y: 6, z: 3 })).toEqual({ x: 1, y: 2, z: 3 });

      // Empty cone
      const empty = new Cone({ x: 1, y: 2, z: 3 }, { x: 0, y: -1, z: 0 }, -1, -1);
      expect(empty.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPointSq({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.clampPoint({ x: 9, y: 9, z: 9 })).toEqual({ x: 1, y: 2, z: 3 });
    });

    it("computes convex support points via getSupport (instance and static)", () => {
      const c = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 3);
      const out = new Vec3();

      // Toward apex
      expect(c.getSupport({ x: 0, y: 1, z: 0 }, out)).toBe(out);
      expect(out).toEqual({ x: 0, y: 4, z: 0 });

      // Toward base center
      expect(c.getSupport({ x: 0, y: -1, z: 0 })).toEqual({ x: 0, y: 0, z: 0 });

      // Perpendicular to axis (+X) -> base rim (3, 0, 0)
      expect(c.getSupport({ x: 1, y: 0, z: 0 })).toEqual({ x: 3, y: 0, z: 0 });

      // Zero direction -> apexDot (0) >= baseDot (0) -> apex
      expect(c.getSupport({ x: 0, y: 0, z: 0 })).toEqual({ x: 0, y: 4, z: 0 });

      // Empty cone -> (0, 0, 0)
      const empty = new Cone().makeEmpty();
      expect(empty.getSupport({ x: 1, y: 0, z: 0 })).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("comparisons & diagnostics", () => {
    it("supports equals, approxEquals, isFinite, and toString", () => {
      const a = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 3);
      const b = a.clone();
      expect(a.equals(b)).toBe(true);
      expect(Cone.equals(a, b)).toBe(true);

      b.radius = 3 + 1e-7;
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b, 1e-6)).toBe(true);
      expect(Cone.approxEquals(a, b, 1e-6)).toBe(true);
      expect(a.approxEquals(b, 1e-8)).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(new Cone({ x: 0, y: 0, z: 0 }, { x: 0, y: -1, z: 0 }, Number.NaN, 1).isFinite()).toBe(
        false,
      );
      expect(
        new Cone(
          { x: 0, y: 0, z: 0 },
          { x: 0, y: -1, z: 0 },
          1,
          Number.POSITIVE_INFINITY,
        ).isFinite(),
      ).toBe(false);

      expect(a.toString()).toBe("Cone(apex=(0, 4, 0), direction=(0, -1, 0), height=4, radius=3)");
    });
  });
});
