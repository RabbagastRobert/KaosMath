import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Cylinder } from "../../../src/geometry/3d/Cylinder.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Cylinder", () => {
  describe("construction, defaults, constants & immutability", () => {
    it("constructs default zero cylinder matching Cylinder.ZERO", () => {
      const c = new Cylinder();
      expect(c.equals(Cylinder.ZERO)).toBe(true);
      expect(c.isEmpty()).toBe(false);
      expect(Cylinder.STRIDE).toBe(5);
      expect(Cylinder.EPSILON).toBeGreaterThan(0);
    });

    it("deeply freezes ZERO and UNIT constants", () => {
      expect(Object.isFrozen(Cylinder.ZERO)).toBe(true);
      expect(Object.isFrozen(Cylinder.ZERO.center)).toBe(true);
      expect(Object.isFrozen(Cylinder.UNIT)).toBe(true);
      expect(Object.isFrozen(Cylinder.UNIT.center)).toBe(true);
      expect(Cylinder.UNIT.radius).toBe(1);
      expect(Cylinder.UNIT.height).toBe(1);
    });

    it("deep-copies center in constructor", () => {
      const center = new Vec3(1, 2, 3);
      const c = new Cylinder(center, 4, 5);
      center.set(9, 9, 9);
      expect(c.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.radius).toBe(4);
      expect(c.height).toBe(5);
    });
  });

  describe("mutators, empty state, copying & cloning", () => {
    it("supports set, component setters, zero, makeEmpty, copy, clone, and static from", () => {
      const c = new Cylinder();
      expect(c.set({ x: 1, y: 2, z: 3 }, 4, 10)).toBe(c);
      expect(c.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.radius).toBe(4);
      expect(c.height).toBe(10);

      expect(c.setCenter(5, 6, 7)).toBe(c);
      expect(c.center).toEqual({ x: 5, y: 6, z: 7 });

      expect(c.setCenterVec({ x: -1, y: -2, z: -3 })).toBe(c);
      expect(c.center).toEqual({ x: -1, y: -2, z: -3 });

      expect(c.setRadius(8)).toBe(c);
      expect(c.radius).toBe(8);

      expect(c.setHeight(12)).toBe(c);
      expect(c.height).toBe(12);

      const cloned = c.clone();
      expect(cloned).not.toBe(c);
      expect(cloned.equals(c)).toBe(true);

      const out = new Cylinder();
      expect(Cylinder.from(c, out)).toBe(out);
      expect(out.equals(c)).toBe(true);
      expect(Cylinder.from(c).equals(c)).toBe(true);

      const copied = new Cylinder();
      expect(copied.copy(c)).toBe(copied);
      expect(copied.equals(c)).toBe(true);

      expect(c.zero()).toBe(c);
      expect(c.equals(Cylinder.ZERO)).toBe(true);

      expect(c.makeEmpty()).toBe(c);
      expect(c.isEmpty()).toBe(true);
      expect(Cylinder.isEmpty(c)).toBe(true);
    });

    it("treats negative radius or negative height as empty", () => {
      expect(new Cylinder({ x: 0, y: 0, z: 0 }, -0.1, 2).isEmpty()).toBe(true);
      expect(new Cylinder({ x: 0, y: 0, z: 0 }, 2, -0.1).isEmpty()).toBe(true);
      expect(new Cylinder({ x: 0, y: 0, z: 0 }, 0, 0).isEmpty()).toBe(false);
    });
  });

  describe("array & SoA serialization", () => {
    it("round-trips toArray and fromArray with default and non-zero offsets", () => {
      const c = new Cylinder({ x: 1, y: 2, z: 3 }, 4, 10);
      expect(c.toArray()).toEqual([1, 2, 3, 4, 10]);

      const buf = new Float32Array(12);
      expect(c.toArray(buf, 3)).toBe(buf);
      expect(Cylinder.fromArray(buf, 3).equals(c)).toBe(true);

      const out = new Cylinder();
      expect(Cylinder.fromArray(buf, 3, out)).toBe(out);
      expect(out.equals(c)).toBe(true);

      const inst = new Cylinder();
      expect(inst.fromArray(buf, 3)).toBe(inst);
      expect(inst.equals(c)).toBe(true);
    });

    it("round-trips toSoA and fromSoA (instance and static) at non-zero index", () => {
      const c = new Cylinder({ x: 2, y: -4, z: 6 }, 3, 8);
      const xs = new Float32Array(4);
      const ys = new Float32Array(4);
      const zs = new Float32Array(4);
      const radii = new Float32Array(4);
      const heights = new Float32Array(4);

      expect(c.toSoA(xs, ys, zs, radii, heights, 2)).toBe(c);

      const inst = new Cylinder();
      expect(inst.fromSoA(xs, ys, zs, radii, heights, 2)).toBe(inst);
      expect(inst.equals(c)).toBe(true);

      const out = new Cylinder();
      expect(Cylinder.fromSoA(xs, ys, zs, radii, heights, 2, out)).toBe(out);
      expect(out.equals(c)).toBe(true);
    });
  });

  describe("fromPoints fitting", () => {
    it("handles empty, single-point, and multi-point arrays", () => {
      expect(Cylinder.fromPoints([]).isEmpty()).toBe(true);

      const single = Cylinder.fromPoints([{ x: 3, y: 4, z: 5 }]);
      expect(single.center).toEqual({ x: 3, y: 4, z: 5 });
      expect(single.radius).toBe(0);
      expect(single.height).toBe(0);

      const pts = [
        { x: -2, y: 1, z: 0 },
        { x: 2, y: 5, z: 0 },
        { x: 0, y: 3, z: -3 },
        { x: 0, y: 3, z: 3 },
      ];
      const out = new Cylinder();
      expect(Cylinder.fromPoints(pts, out)).toBe(out);
      expect(out.center).toEqual({ x: 0, y: 3, z: 0 });
      expect(out.radius).toBeCloseTo(3);
      expect(out.height).toBeCloseTo(4);
    });
  });

  describe("metrics & derived geometry", () => {
    it("computes diameter, halfHeight, minY, maxY, cap centers, areas, volume, and bounds", () => {
      const c = new Cylinder({ x: 1, y: 2, z: 3 }, 4, 10);
      expect(c.diameter()).toBe(8);
      expect(Cylinder.diameter(c)).toBe(8);
      expect(c.halfHeight()).toBe(5);
      expect(Cylinder.halfHeight(c)).toBe(5);
      expect(c.minY()).toBe(-3);
      expect(c.maxY()).toBe(7);

      const topOut = new Vec3();
      expect(c.getTopCenter(topOut)).toBe(topOut);
      expect(topOut).toEqual({ x: 1, y: 7, z: 3 });
      expect(Cylinder.getTopCenter(c)).toEqual({ x: 1, y: 7, z: 3 });

      const botOut = new Vec3();
      expect(c.getBottomCenter(botOut)).toBe(botOut);
      expect(botOut).toEqual({ x: 1, y: -3, z: 3 });
      expect(Cylinder.getBottomCenter(c)).toEqual({ x: 1, y: -3, z: 3 });

      expect(c.lateralArea()).toBeCloseTo(2 * Math.PI * 4 * 10);
      expect(Cylinder.lateralArea(c)).toBeCloseTo(2 * Math.PI * 4 * 10);
      expect(c.surfaceArea()).toBeCloseTo(2 * Math.PI * 4 * 14);
      expect(Cylinder.surfaceArea(c)).toBeCloseTo(2 * Math.PI * 4 * 14);
      expect(c.volume()).toBeCloseTo(Math.PI * 16 * 10);
      expect(Cylinder.volume(c)).toBeCloseTo(Math.PI * 16 * 10);

      const boundsOut = new AABB3D();
      expect(c.getBounds(boundsOut)).toBe(boundsOut);
      expect(boundsOut.min).toEqual({ x: -3, y: -3, z: -1 });
      expect(boundsOut.max).toEqual({ x: 5, y: 7, z: 7 });
    });

    it("returns empty sentinels for all metrics when empty", () => {
      const empty = new Cylinder({ x: 1, y: 2, z: 3 }, -1, -1);
      expect(empty.diameter()).toBe(0);
      expect(Cylinder.diameter(empty)).toBe(0);
      expect(empty.halfHeight()).toBe(0);
      expect(Cylinder.halfHeight(empty)).toBe(0);
      expect(empty.minY()).toBe(Infinity);
      expect(empty.maxY()).toBe(-Infinity);
      expect(empty.getTopCenter()).toEqual({ x: 1, y: 2, z: 3 });
      expect(Cylinder.getTopCenter(empty)).toEqual({ x: 1, y: 2, z: 3 });
      expect(empty.getBottomCenter()).toEqual({ x: 1, y: 2, z: 3 });
      expect(Cylinder.getBottomCenter(empty)).toEqual({ x: 1, y: 2, z: 3 });
      expect(empty.lateralArea()).toBe(0);
      expect(Cylinder.lateralArea(empty)).toBe(0);
      expect(empty.surfaceArea()).toBe(0);
      expect(Cylinder.surfaceArea(empty)).toBe(0);
      expect(empty.volume()).toBe(0);
      expect(Cylinder.volume(empty)).toBe(0);
      expect(empty.getBounds().isEmpty()).toBe(true);
    });
  });

  describe("transformations & bounding operations", () => {
    it("translates, scales, scalesBy, expandsByScalar, and lerps (mutating and static out)", () => {
      const base = new Cylinder({ x: 1, y: 2, z: 3 }, 2, 4);

      const out = new Cylinder();
      expect(Cylinder.translate(base, { x: 3, y: -1, z: 2 }, out)).toBe(out);
      expect(out.center).toEqual({ x: 4, y: 1, z: 5 });

      expect(Cylinder.scale(base, -3, out)).toBe(out);
      expect(out.radius).toBe(6);
      expect(out.height).toBe(12);

      expect(Cylinder.scaleBy(base, { x: -2, y: 3, z: 5 }, out)).toBe(out);
      expect(out.radius).toBe(10); // max(|-2|, |5|) * 2
      expect(out.height).toBe(12); // |3| * 4

      expect(Cylinder.expandByScalar(base, 1.5, out)).toBe(out);
      expect(out.radius).toBe(3.5);
      expect(out.height).toBe(7);

      // Shrinking clamps to 0
      expect(Cylinder.expandByScalar(base, -10, out)).toBe(out);
      expect(out.radius).toBe(0);
      expect(out.height).toBe(0);

      // Lerp (instance & static)
      const b = new Cylinder({ x: 5, y: 6, z: 7 }, 6, 12);
      const lerped = Cylinder.lerp(base, b, 0.25, out);
      expect(lerped).toBe(out);
      expect(lerped.center).toEqual({ x: 2, y: 3, z: 4 });
      expect(lerped.radius).toBe(3);
      expect(lerped.height).toBe(6);

      const mut = base.clone();
      expect(mut.lerp(b, 0.5)).toBe(mut);
      expect(mut.center).toEqual({ x: 3, y: 4, z: 5 });
      expect(mut.radius).toBe(4);
      expect(mut.height).toBe(8);
    });

    it("treats transforms as no-ops on empty cylinders", () => {
      const empty = new Cylinder().makeEmpty();
      empty.translate({ x: 5, y: 5, z: 5 });
      empty.scale(3);
      empty.scaleBy({ x: 2, y: 3, z: 4 });
      empty.expandByScalar(5);
      empty.transformByTransform3D(
        new Transform3D({ x: 1, y: 2, z: 3 }, Quat.IDENTITY, { x: 2, y: 2, z: 2 }),
      );
      empty.transformByMat4(Mat4.fromTranslation(1, 2, 3));
      expect(empty.isEmpty()).toBe(true);
      expect(empty.center).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("expands by points minimally (empty, inside, outside)", () => {
      const c = new Cylinder().makeEmpty();
      c.expandByPoint({ x: 0, y: 0, z: 0 });
      expect(c.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(c.radius).toBe(0);
      expect(c.height).toBe(0);

      c.expandByPoint({ x: 4, y: 6, z: 0 });
      expect(c.center).toEqual({ x: 2, y: 3, z: 0 });
      expect(c.radius).toBe(2);
      expect(c.height).toBe(6);

      // Inside point does not expand
      const snapshot = c.clone();
      c.expandByPoint({ x: 2, y: 3, z: 0.5 });
      expect(c.equals(snapshot)).toBe(true);

      // Static expandByPoint with out
      const out = new Cylinder();
      expect(Cylinder.expandByPoint(c, { x: 2, y: 10, z: 0 }, out)).toBe(out);
      expect(out.maxY()).toBe(10);
      expect(out.minY()).toBe(0);
    });

    it("unions cylinders across all containment, concentric, disjoint, empty, and aliased cases", () => {
      const a = new Cylinder({ x: 0, y: 0, z: 0 }, 1, 2);
      const b = new Cylinder({ x: 4, y: 2, z: 0 }, 1, 2);
      const u = Cylinder.union(a, b);
      expect(u.center).toEqual({ x: 2, y: 1, z: 0 });
      expect(u.radius).toBe(3);
      expect(u.height).toBe(4);

      // Aliasing out === b
      const aliasOut = b.clone();
      expect(Cylinder.union(a, aliasOut, aliasOut)).toBe(aliasOut);
      expect(aliasOut.equals(u)).toBe(true);

      // Concentric (distSq === 0)
      const big = new Cylinder({ x: 0, y: 0, z: 0 }, 5, 2);
      const small = new Cylinder({ x: 0, y: 0, z: 0 }, 2, 6);
      expect(Cylinder.union(small, big).radius).toBe(5);
      expect(Cylinder.union(small, big).height).toBe(6);
      expect(Cylinder.union(big, small).radius).toBe(5);

      // One encloses the other (non-concentric)
      const inner = new Cylinder({ x: 1, y: 0, z: 0 }, 1, 2);
      const outer = new Cylinder({ x: 0, y: 0, z: 0 }, 5, 2);
      expect(Cylinder.union(outer, inner).radius).toBe(5);
      expect(Cylinder.union(outer, inner).center.x).toBe(0);
      expect(Cylinder.union(inner, outer).radius).toBe(5);
      expect(Cylinder.union(inner, outer).center.x).toBe(0);

      // Empty cases
      const empty = new Cylinder().makeEmpty();
      expect(Cylinder.union(a, empty).equals(a)).toBe(true);
      expect(Cylinder.union(empty, a).equals(a)).toBe(true);
      expect(Cylinder.union(empty, empty).isEmpty()).toBe(true);
    });

    it("transforms by Transform3D and Mat4 (rotation, scaling, shear)", () => {
      const cyl = new Cylinder({ x: 0, y: 0, z: 0 }, 2, 4);

      // 90 deg rotation around X lays cylinder flat -> height = 2*r = 4, radius = r + h/2 = 4
      const t = new Transform3D(
        { x: 1, y: 2, z: 3 },
        Quat.fromAxisAngle({ x: 1, y: 0, z: 0 }, Math.PI / 2),
        { x: 1, y: 1, z: 1 },
      );
      const out = new Cylinder();
      expect(Cylinder.transformByTransform3D(cyl, t, out)).toBe(out);
      expect(out.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(out.height).toBeCloseTo(4);
      expect(out.radius).toBeCloseTo(4);

      const scaled = Cylinder.transformByMat4(cyl, Mat4.fromScaling(2, 3, 2), out);
      expect(scaled).toBe(out);
      expect(scaled.radius).toBeCloseTo(4);
      expect(scaled.height).toBeCloseTo(12);
    });
  });

  describe("spatial queries (SDF, distance, clampPoint, getSupport)", () => {
    it("computes signedDistanceToPoint, distanceToPoint, and distanceToPointSq", () => {
      const cyl = new Cylinder({ x: 0, y: 0, z: 0 }, 2, 4); // r=2, y in [-2, 2]

      // Inside
      expect(cyl.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(-2);
      expect(cyl.signedDistanceToPoint({ x: 1.5, y: 0, z: 0 })).toBeCloseTo(-0.5);
      expect(cyl.signedDistanceToPoint({ x: 0, y: 1.5, z: 0 })).toBeCloseTo(-0.5);
      expect(cyl.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(0);
      expect(cyl.distanceToPointSq({ x: 0, y: 0, z: 0 })).toBe(0);

      // On surface
      expect(cyl.signedDistanceToPoint({ x: 2, y: 0, z: 0 })).toBe(0);
      expect(cyl.signedDistanceToPoint({ x: 0, y: 2, z: 0 })).toBe(0);
      expect(cyl.distanceToPointSq({ x: 2, y: 2, z: 0 })).toBe(0);

      // Outside radially only
      expect(cyl.signedDistanceToPoint({ x: 5, y: 0, z: 0 })).toBe(3);
      expect(cyl.distanceToPoint({ x: 5, y: 0, z: 0 })).toBe(3);
      expect(cyl.distanceToPointSq({ x: 5, y: 0, z: 0 })).toBe(9);

      // Outside vertically only (within radius)
      expect(cyl.signedDistanceToPoint({ x: 1, y: 5, z: 0 })).toBe(3);
      expect(cyl.distanceToPoint({ x: 1, y: 5, z: 0 })).toBe(3);
      expect(cyl.distanceToPointSq({ x: 1, y: 5, z: 0 })).toBe(9);

      // Outside diagonally (dr=3, dy=4 -> 5)
      expect(cyl.signedDistanceToPoint({ x: 5, y: 6, z: 0 })).toBe(5);
      expect(cyl.distanceToPoint({ x: 5, y: 6, z: 0 })).toBe(5);
      expect(cyl.distanceToPointSq({ x: 5, y: 6, z: 0 })).toBe(25);

      // Empty
      const empty = new Cylinder().makeEmpty();
      expect(empty.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPointSq({ x: 0, y: 0, z: 0 })).toBe(Infinity);
    });

    it("clamps points to cylinder volume and handles empty cylinder", () => {
      const cyl = new Cylinder({ x: 0, y: 0, z: 0 }, 2, 4);
      const out = new Vec3();

      expect(cyl.clampPoint({ x: 1, y: 1, z: 0 }, out)).toBe(out);
      expect(out).toEqual({ x: 1, y: 1, z: 0 });

      expect(cyl.clampPoint({ x: 0, y: 5, z: 0 })).toEqual({ x: 0, y: 2, z: 0 });
      expect(cyl.clampPoint({ x: 4, y: 0, z: 0 })).toEqual({ x: 2, y: 0, z: 0 });
      expect(cyl.clampPoint({ x: 4, y: 5, z: 0 })).toEqual({ x: 2, y: 2, z: 0 });

      const empty = new Cylinder({ x: 1, y: 2, z: 3 }, -1, -1);
      expect(empty.clampPoint({ x: 9, y: 9, z: 9 })).toEqual({ x: 1, y: 2, z: 3 });
    });

    it("computes convex support points in all directions and on empty cylinder", () => {
      const cyl = new Cylinder({ x: 1, y: 2, z: 3 }, 2, 6); // y in [-1, 5]
      const out = new Vec3();

      expect(cyl.getSupport({ x: 1, y: 1, z: 0 }, out)).toBe(out);
      expect(out).toEqual({ x: 3, y: 5, z: 3 });

      expect(cyl.getSupport({ x: 0, y: -1, z: 0 })).toEqual({ x: 1, y: -1, z: 3 });
      expect(cyl.getSupport({ x: 0, y: 1, z: 0 })).toEqual({ x: 1, y: 5, z: 3 });
      expect(cyl.getSupport({ x: 0, y: 0, z: 0 })).toEqual({ x: 1, y: 5, z: 3 });

      const empty = new Cylinder().makeEmpty();
      expect(empty.getSupport({ x: 1, y: 1, z: 1 })).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("comparisons & diagnostics", () => {
    it("supports equals, approxEquals, isFinite, and toString", () => {
      const a = new Cylinder({ x: 1, y: 2, z: 3 }, 4, 5);
      const b = new Cylinder({ x: 1, y: 2, z: 3 }, 4, 5);
      expect(a.equals(b)).toBe(true);
      expect(Cylinder.equals(a, b)).toBe(true);

      b.height = 5 + 1e-7;
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b, 1e-6)).toBe(true);
      expect(Cylinder.approxEquals(a, b, 1e-6)).toBe(true);
      expect(a.approxEquals(b, 1e-8)).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(new Cylinder({ x: 0, y: 0, z: 0 }, Number.NaN, 1).isFinite()).toBe(false);
      expect(new Cylinder({ x: 0, y: 0, z: 0 }, 1, Number.POSITIVE_INFINITY).isFinite()).toBe(
        false,
      );

      expect(a.toString()).toBe("Cylinder(center=(1, 2, 3), radius=4, height=5)");
    });
  });
});
