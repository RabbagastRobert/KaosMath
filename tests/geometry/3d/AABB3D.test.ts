import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Sphere } from "../../../src/geometry/3d/Sphere.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";
import { Vec3 } from "../../../src/linear/Vec3.js";

describe("AABB3D", () => {
  describe("construction and constants", () => {
    it("defaults to min (0, 0, 0) and max (0, 0, 0)", () => {
      const c = new AABB3D();
      expect(c.min).toEqual({ x: 0, y: 0, z: 0 });
      expect(c.max).toEqual({ x: 0, y: 0, z: 0 });
      expect(c.isEmpty()).toBe(false);
    });

    it("initializes with cloned min and max vectors", () => {
      const min = new Vec3(1, 2, 3);
      const max = new Vec3(5, 8, 11);
      const c = new AABB3D(min, max);
      expect(c.min).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.max).toEqual({ x: 5, y: 8, z: 11 });

      min.set(99, 99, 99);
      max.set(99, 99, 99);
      expect(c.min).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.max).toEqual({ x: 5, y: 8, z: 11 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(AABB3D.ZERO.min).toEqual({ x: 0, y: 0, z: 0 });
      expect(AABB3D.ZERO.max).toEqual({ x: 0, y: 0, z: 0 });
      expect(Object.isFrozen(AABB3D.ZERO)).toBe(true);
      expect(Object.isFrozen(AABB3D.ZERO.min)).toBe(true);
      expect(Object.isFrozen(AABB3D.ZERO.max)).toBe(true);

      expect(AABB3D.UNIT.min).toEqual({ x: 0, y: 0, z: 0 });
      expect(AABB3D.UNIT.max).toEqual({ x: 1, y: 1, z: 1 });
      expect(Object.isFrozen(AABB3D.UNIT)).toBe(true);
      expect(Object.isFrozen(AABB3D.UNIT.min)).toBe(true);
      expect(Object.isFrozen(AABB3D.UNIT.max)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, makeEmpty, copy, and clone", () => {
      const c = new AABB3D();
      expect(c.set({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 })).toBe(c);
      expect(c.min).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.max).toEqual({ x: 4, y: 5, z: 6 });

      expect(c.setMin(5, 6, 7)).toBe(c);
      expect(c.min).toEqual({ x: 5, y: 6, z: 7 });

      expect(c.setMinVec({ x: 2, y: 3, z: 4 })).toBe(c);
      expect(c.min).toEqual({ x: 2, y: 3, z: 4 });

      expect(c.setMax(7, 8, 9)).toBe(c);
      expect(c.max).toEqual({ x: 7, y: 8, z: 9 });

      expect(c.setMaxVec({ x: 9, y: 10, z: 11 })).toBe(c);
      expect(c.max).toEqual({ x: 9, y: 10, z: 11 });

      const cloned = c.clone();
      expect(cloned).not.toBe(c);
      expect(cloned.min).not.toBe(c.min);
      expect(cloned.max).not.toBe(c.max);
      expect(cloned.equals(c)).toBe(true);

      expect(c.makeEmpty()).toBe(c);
      expect(c.isEmpty()).toBe(true);
      expect(c.min).toEqual({ x: Infinity, y: Infinity, z: Infinity });
      expect(c.max).toEqual({ x: -Infinity, y: -Infinity, z: -Infinity });

      expect(c.zero()).toBe(c);
      expect(c.isEmpty()).toBe(false);
      expect(c.equals(AABB3D.ZERO)).toBe(true);

      expect(c.copy(cloned)).toBe(c);
      expect(c.equals(cloned)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 0, 1, 2, 3, 10, 20, 30, 0]);
      const c = new AABB3D();

      expect(c.fromArray(buf, 2)).toBe(c);
      expect(c.min).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.max).toEqual({ x: 10, y: 20, z: 30 });

      c.set({ x: 3, y: 4, z: 5 }, { x: 8, y: 12, z: 15 });
      expect(c.toArray()).toEqual([3, 4, 5, 8, 12, 15]);
      expect(c.toArray(buf, 1)).toBe(buf);
      expect(Array.from(buf.slice(1, 7))).toEqual([3, 4, 5, 8, 12, 15]);
      expect(AABB3D.fromArray(buf, 1).equals(c)).toBe(true);

      const minXs = new Float32Array([0, 5]);
      const minYs = new Float32Array([0, 6]);
      const minZs = new Float32Array([0, 7]);
      const maxXs = new Float32Array([0, 15]);
      const maxYs = new Float32Array([0, 16]);
      const maxZs = new Float32Array([0, 17]);

      expect(c.fromSoA(minXs, minYs, minZs, maxXs, maxYs, maxZs, 1)).toBe(c);
      expect(c.min).toEqual({ x: 5, y: 6, z: 7 });
      expect(c.max).toEqual({ x: 15, y: 16, z: 17 });

      c.set({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 });
      expect(c.toSoA(minXs, minYs, minZs, maxXs, maxYs, maxZs, 0)).toBe(c);
      expect([minXs[0], minYs[0], minZs[0], maxXs[0], maxYs[0], maxZs[0]]).toEqual([
        1, 2, 3, 4, 5, 6,
      ]);
      expect(AABB3D.fromSoA(minXs, minYs, minZs, maxXs, maxYs, maxZs, 0).equals(c)).toBe(true);
    });
  });

  describe("construction helpers and metrics", () => {
    it("constructs from position+size, center+size, center+halfExtents, points, and sphere", () => {
      const c = new AABB3D();

      expect(c.fromPositionSize({ x: 2, y: 3, z: 4 }, { x: 4, y: 6, z: 8 })).toBe(c);
      expect(c.min).toEqual({ x: 2, y: 3, z: 4 });
      expect(c.max).toEqual({ x: 6, y: 9, z: 12 });

      expect(c.fromCenterSize({ x: 5, y: 5, z: 5 }, { x: 4, y: 6, z: 8 })).toBe(c);
      expect(c.min).toEqual({ x: 3, y: 2, z: 1 });
      expect(c.max).toEqual({ x: 7, y: 8, z: 9 });

      expect(c.fromCenterHalfExtents({ x: 1, y: 2, z: 3 }, { x: 3, y: 4, z: 5 })).toBe(c);
      expect(c.min).toEqual({ x: -2, y: -2, z: -2 });
      expect(c.max).toEqual({ x: 4, y: 6, z: 8 });

      expect(c.fromPoints([]).isEmpty()).toBe(true);
      c.fromPoints([
        { x: 3, y: -1, z: 4 },
        { x: -2, y: 5, z: -3 },
        { x: 1, y: 2, z: 0 },
      ]);
      expect(c.min).toEqual({ x: -2, y: -1, z: -3 });
      expect(c.max).toEqual({ x: 3, y: 5, z: 4 });

      c.fromSphere(new Sphere({ x: 2, y: 3, z: 4 }, 5));
      expect(c.min).toEqual({ x: -3, y: -2, z: -1 });
      expect(c.max).toEqual({ x: 7, y: 8, z: 9 });

      expect(c.fromSphere(new Sphere().makeEmpty()).isEmpty()).toBe(true);
    });

    it("computes width, height, depth, surfaceArea, volume, center, size, and halfExtents", () => {
      const c = new AABB3D({ x: 2, y: 4, z: 6 }, { x: 8, y: 14, z: 10 });
      const out = new Vec3();

      expect(c.width()).toBe(6);
      expect(c.height()).toBe(10);
      expect(c.depth()).toBe(4);
      expect(c.surfaceArea()).toBe(2 * (6 * 10 + 10 * 4 + 4 * 6));
      expect(c.volume()).toBe(240);

      expect(c.getCenter(out)).toBe(out);
      expect(out).toEqual({ x: 5, y: 9, z: 8 });
      expect(c.getSize(out)).toEqual({ x: 6, y: 10, z: 4 });
      expect(c.getHalfExtents(out)).toEqual({ x: 3, y: 5, z: 2 });

      const empty = new AABB3D().makeEmpty();
      expect(empty.width()).toBe(0);
      expect(empty.height()).toBe(0);
      expect(empty.depth()).toBe(0);
      expect(empty.surfaceArea()).toBe(0);
      expect(empty.volume()).toBe(0);
      expect(empty.getCenter(out)).toEqual({ x: 0, y: 0, z: 0 });
      expect(empty.getSize(out)).toEqual({ x: 0, y: 0, z: 0 });
      expect(empty.getHalfExtents(out)).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("transformations and bounding operations", () => {
    it("supports translate, scale, scaleBy, expandByScalar, and expandByVec", () => {
      const c = new AABB3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 6, z: 8 });

      expect(c.translate({ x: 2, y: -1, z: 3 })).toBe(c);
      expect(c.min).toEqual({ x: 2, y: -1, z: 3 });
      expect(c.max).toEqual({ x: 6, y: 5, z: 11 });

      // Scale around center (4, 2, 7) by |-2| = 2 => size (8, 12, 16)
      expect(c.scale(-2)).toBe(c);
      expect(c.min).toEqual({ x: 0, y: -4, z: -1 });
      expect(c.max).toEqual({ x: 8, y: 8, z: 15 });

      // scaleBy around center (4, 2, 7) by (0.5, -0.25, 0.5) => size (4, 3, 8)
      expect(c.scaleBy({ x: 0.5, y: -0.25, z: 0.5 })).toBe(c);
      expect(c.min).toEqual({ x: 2, y: 0.5, z: 3 });
      expect(c.max).toEqual({ x: 6, y: 3.5, z: 11 });

      expect(c.expandByScalar(1)).toBe(c);
      expect(c.min).toEqual({ x: 1, y: -0.5, z: 2 });
      expect(c.max).toEqual({ x: 7, y: 4.5, z: 12 });

      // Over-shrinking collapses to center rather than becoming empty
      expect(c.expandByScalar(-10)).toBe(c);
      expect(c.isEmpty()).toBe(false);
      expect(c.min).toEqual({ x: 4, y: 2, z: 7 });
      expect(c.max).toEqual({ x: 4, y: 2, z: 7 });

      expect(c.expandByVec({ x: 3, y: 2, z: 4 })).toBe(c);
      expect(c.min).toEqual({ x: 1, y: 0, z: 3 });
      expect(c.max).toEqual({ x: 7, y: 4, z: 11 });

      expect(c.expandByVec({ x: -10, y: -1, z: -2 })).toBe(c);
      expect(c.min).toEqual({ x: 4, y: 1, z: 5 });
      expect(c.max).toEqual({ x: 4, y: 3, z: 9 });

      const empty = new AABB3D().makeEmpty();
      empty
        .translate({ x: 1, y: 2, z: 3 })
        .scale(2)
        .scaleBy({ x: 2, y: 3, z: 4 })
        .expandByScalar(5)
        .expandByVec({ x: 1, y: 1, z: 1 });
      expect(empty.isEmpty()).toBe(true);
    });

    it("supports expandByPoint, union, and intersect", () => {
      const c = new AABB3D().makeEmpty();
      c.expandByPoint({ x: 2, y: 3, z: 4 });
      expect(c.min).toEqual({ x: 2, y: 3, z: 4 });
      expect(c.max).toEqual({ x: 2, y: 3, z: 4 });

      c.expandByPoint({ x: -1, y: 7, z: 1 });
      expect(c.min).toEqual({ x: -1, y: 3, z: 1 });
      expect(c.max).toEqual({ x: 2, y: 7, z: 4 });

      const a = new AABB3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 4, z: 4 });
      const b = new AABB3D({ x: 2, y: 1, z: -1 }, { x: 6, y: 5, z: 3 });
      const empty = new AABB3D().makeEmpty();

      expect(a.clone().union(b)).toEqual(new AABB3D({ x: 0, y: 0, z: -1 }, { x: 6, y: 5, z: 4 }));
      expect(a.clone().union(empty).equals(a)).toBe(true);
      expect(empty.clone().union(a).equals(a)).toBe(true);

      expect(a.clone().intersect(b)).toEqual(
        new AABB3D({ x: 2, y: 1, z: 0 }, { x: 4, y: 4, z: 3 }),
      );
      expect(
        a
          .clone()
          .intersect(new AABB3D({ x: 5, y: 5, z: 5 }, { x: 6, y: 6, z: 6 }))
          .isEmpty(),
      ).toBe(true);
      expect(a.clone().intersect(empty).isEmpty()).toBe(true);
      expect(empty.clone().intersect(a).isEmpty()).toBe(true);
    });

    it("transforms by Transform3D and Mat4 consistently", () => {
      const rot = Quat.fromEuler(0.4, -0.7, 1.1, "XYZ");
      const t = new Transform3D({ x: 10, y: -5, z: 3 }, rot, { x: 2, y: -3, z: 1.5 });
      const m = t.toMat4(new Mat4());

      const c1 = new AABB3D({ x: 1, y: 2, z: -1 }, { x: 3, y: 5, z: 4 }).transformByTransform3D(t);
      const c2 = new AABB3D({ x: 1, y: 2, z: -1 }, { x: 3, y: 5, z: 4 }).transformByMat4(m);

      // Compute exact AABB from the 8 transformed corners
      const xs = [1, 3];
      const ys = [2, 5];
      const zs = [-1, 4];
      const corners: Vec3[] = [];
      for (const x of xs) {
        for (const y of ys) {
          for (const z of zs) {
            corners.push(t.transformPoint({ x, y, z }));
          }
        }
      }
      const expected = AABB3D.fromPoints(corners);

      expect(c1.approxEquals(expected)).toBe(true);
      expect(c2.approxEquals(expected)).toBe(true);

      const empty = new AABB3D().makeEmpty();
      expect(empty.transformByTransform3D(t).isEmpty()).toBe(true);
      expect(empty.transformByMat4(m).isEmpty()).toBe(true);
    });

    it("interpolates with lerp", () => {
      const a = new AABB3D({ x: 0, y: 2, z: 4 }, { x: 4, y: 6, z: 8 });
      const b = new AABB3D({ x: 4, y: 6, z: 8 }, { x: 8, y: 14, z: 16 });
      expect(a.lerp(b, 0.25)).toBe(a);
      expect(a.min).toEqual({ x: 1, y: 3, z: 5 });
      expect(a.max).toEqual({ x: 5, y: 8, z: 10 });
    });
  });

  describe("spatial queries", () => {
    it("computes signedDistanceToPoint, distanceToPoint, clampPoint, and getParameter", () => {
      const c = new AABB3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 6, z: 8 });

      expect(c.signedDistanceToPoint({ x: 5, y: 3, z: 4 })).toBe(-3);
      expect(c.signedDistanceToPoint({ x: 2, y: 3, z: 4 })).toBe(-2);
      expect(c.signedDistanceToPoint({ x: 10, y: 3, z: 4 })).toBe(0);
      expect(c.signedDistanceToPoint({ x: 13, y: 3, z: 4 })).toBe(3);
      expect(c.signedDistanceToPoint({ x: 13, y: 10, z: 8 })).toBeCloseTo(5);
      expect(c.signedDistanceToPoint({ x: 12, y: 8, z: 9 })).toBeCloseTo(3);

      expect(c.distanceToPoint({ x: 5, y: 3, z: 4 })).toBe(0);
      expect(c.distanceToPoint({ x: 10, y: 3, z: 4 })).toBe(0);
      expect(c.distanceToPoint({ x: 12, y: 8, z: 9 })).toBeCloseTo(3);

      const out = new Vec3();
      expect(c.clampPoint({ x: 5, y: 3, z: 4 }, out)).toBe(out);
      expect(out).toEqual({ x: 5, y: 3, z: 4 });
      expect(c.clampPoint({ x: -4, y: 12, z: 20 }, out)).toEqual({ x: 0, y: 6, z: 8 });

      // Aliasing out === p
      const p = new Vec3(15, -2, 10);
      c.clampPoint(p, p);
      expect(p).toEqual({ x: 10, y: 0, z: 8 });

      expect(c.getParameter({ x: 5, y: 3, z: 4 }, out)).toEqual({ x: 0.5, y: 0.5, z: 0.5 });
      expect(c.getParameter({ x: 0, y: 6, z: 8 }, out)).toEqual({ x: 0, y: 1, z: 1 });
      expect(
        new AABB3D({ x: 2, y: 2, z: 2 }, { x: 2, y: 6, z: 2 }).getParameter(
          { x: 5, y: 4, z: 9 },
          out,
        ),
      ).toEqual({ x: 0, y: 0.5, z: 0 });

      const empty = new AABB3D().makeEmpty();
      expect(empty.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.clampPoint({ x: 5, y: 5, z: 5 }, out)).toEqual({ x: 0, y: 0, z: 0 });
      expect(empty.getParameter({ x: 5, y: 5, z: 5 }, out)).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("comparisons, diagnostics, and static helpers", () => {
    it("supports equals, approxEquals, isFinite, and toString", () => {
      const a = new AABB3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 });
      const b = new AABB3D(
        { x: 1 + 1e-7, y: 2 - 1e-7, z: 3 + 1e-7 },
        { x: 4 + 1e-7, y: 5 - 1e-7, z: 6 + 1e-7 },
      );

      expect(a.equals({ min: { x: 1, y: 2, z: 3 }, max: { x: 4, y: 5, z: 6 } })).toBe(true);
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b)).toBe(true);
      expect(a.approxEquals(b, 1e-9)).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(new AABB3D().makeEmpty().isFinite()).toBe(false);
      expect(new AABB3D({ x: Number.NaN, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }).isFinite()).toBe(
        false,
      );

      expect(a.toString()).toBe("AABB3D(min=(1, 2, 3), max=(4, 5, 6))");
    });

    it("provides non-mutating static operations with optional out and aliasing safety", () => {
      const a = new AABB3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 4, z: 4 });
      const b = new AABB3D({ x: 2, y: 2, z: 2 }, { x: 6, y: 6, z: 6 });
      const out = new AABB3D();
      const vOut = new Vec3();

      expect(AABB3D.from(a, out)).toBe(out);
      expect(out.equals(a)).toBe(true);

      expect(AABB3D.fromPositionSize({ x: 1, y: 2, z: 3 }, { x: 3, y: 4, z: 5 }, out).max).toEqual({
        x: 4,
        y: 6,
        z: 8,
      });
      expect(AABB3D.fromCenterSize({ x: 2, y: 2, z: 2 }, { x: 4, y: 4, z: 4 }, out).equals(a)).toBe(
        true,
      );
      expect(
        AABB3D.fromCenterHalfExtents({ x: 2, y: 2, z: 2 }, { x: 2, y: 2, z: 2 }, out).equals(a),
      ).toBe(true);
      expect(
        AABB3D.fromPoints(
          [
            { x: 0, y: 0, z: 0 },
            { x: 4, y: 4, z: 4 },
          ],
          out,
        ).equals(a),
      ).toBe(true);
      expect(AABB3D.fromSphere(new Sphere({ x: 2, y: 2, z: 2 }, 2), out).equals(a)).toBe(true);

      expect(AABB3D.translate(a, { x: 1, y: 2, z: 3 }, out).min).toEqual({ x: 1, y: 2, z: 3 });
      expect(a.min).toEqual({ x: 0, y: 0, z: 0 });

      expect(AABB3D.scale(a, 2, out).width()).toBe(8);
      expect(AABB3D.scaleBy(a, { x: 2, y: 0.5, z: 1.5 }, out).getSize(vOut)).toEqual({
        x: 8,
        y: 2,
        z: 6,
      });
      expect(AABB3D.expandByScalar(a, 1, out).width()).toBe(6);
      expect(AABB3D.expandByVec(a, { x: 1, y: 2, z: 3 }, out).getSize(vOut)).toEqual({
        x: 6,
        y: 8,
        z: 10,
      });
      expect(AABB3D.expandByPoint(a, { x: 10, y: 0, z: 0 }, out).max.x).toBe(10);

      // Union and intersect with out aliasing b
      const bUnion = b.clone();
      expect(AABB3D.union(a, bUnion, bUnion)).toBe(bUnion);
      expect(bUnion.equals({ min: { x: 0, y: 0, z: 0 }, max: { x: 6, y: 6, z: 6 } })).toBe(true);

      const bIntersect = b.clone();
      expect(AABB3D.intersect(a, bIntersect, bIntersect)).toBe(bIntersect);
      expect(bIntersect.equals({ min: { x: 2, y: 2, z: 2 }, max: { x: 4, y: 4, z: 4 } })).toBe(
        true,
      );

      // Lerp with out aliasing b
      const bLerp = b.clone();
      expect(AABB3D.lerp(a, bLerp, 0.5, bLerp)).toBe(bLerp);
      expect(bLerp.equals({ min: { x: 1, y: 1, z: 1 }, max: { x: 5, y: 5, z: 5 } })).toBe(true);

      const t = new Transform3D({ x: 1, y: 2, z: 3 }, Quat.IDENTITY, { x: 2, y: 2, z: 2 });
      expect(AABB3D.transformByTransform3D(a, t, out).width()).toBe(8);
      expect(AABB3D.transformByMat4(a, t.toMat4(), out).width()).toBe(8);

      expect(AABB3D.getCenter(a, vOut)).toEqual({ x: 2, y: 2, z: 2 });
      expect(AABB3D.getSize(a, vOut)).toEqual({ x: 4, y: 4, z: 4 });
      expect(AABB3D.getHalfExtents(a, vOut)).toEqual({ x: 2, y: 2, z: 2 });
      expect(AABB3D.clampPoint(a, { x: 10, y: -5, z: 2 }, vOut)).toEqual({ x: 4, y: 0, z: 2 });
      expect(AABB3D.getParameter(a, { x: 2, y: 1, z: 4 }, vOut)).toEqual({ x: 0.5, y: 0.25, z: 1 });

      // Static scalar & query helpers
      expect(AABB3D.width(a)).toBe(4);
      expect(AABB3D.height(a)).toBe(4);
      expect(AABB3D.depth(a)).toBe(4);
      expect(AABB3D.surfaceArea(a)).toBe(96);
      expect(AABB3D.volume(a)).toBe(64);
      expect(AABB3D.isEmpty(a)).toBe(false);
      expect(AABB3D.signedDistanceToPoint(a, { x: 2, y: 2, z: 2 })).toBe(-2);
      expect(AABB3D.distanceToPoint(a, { x: 7, y: 2, z: 2 })).toBe(3);
      expect(AABB3D.equals(a, { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } })).toBe(true);
      expect(
        AABB3D.approxEquals(a, { min: { x: 1e-7, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } }),
      ).toBe(true);
    });
  });
});
