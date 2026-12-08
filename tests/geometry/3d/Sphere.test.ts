import { describe, expect, it } from "vitest";

import { Sphere } from "../../../src/geometry/3d/Sphere.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";
import { Vec3 } from "../../../src/vector/Vec3.js";

describe("Sphere", () => {
  describe("construction and constants", () => {
    it("defaults to center (0, 0, 0) and radius 0", () => {
      const s = new Sphere();
      expect(s.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(s.radius).toBe(0);
      expect(s.isEmpty()).toBe(false);
    });

    it("initializes with a cloned center vector", () => {
      const center = new Vec3(3, 4, 5);
      const s = new Sphere(center, 6);
      expect(s.center).toEqual({ x: 3, y: 4, z: 5 });
      expect(s.radius).toBe(6);

      center.set(99, 99, 99);
      expect(s.center).toEqual({ x: 3, y: 4, z: 5 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(Sphere.ZERO.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(Sphere.ZERO.radius).toBe(0);
      expect(Object.isFrozen(Sphere.ZERO)).toBe(true);
      expect(Object.isFrozen(Sphere.ZERO.center)).toBe(true);

      expect(Sphere.UNIT.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(Sphere.UNIT.radius).toBe(1);
      expect(Object.isFrozen(Sphere.UNIT)).toBe(true);
      expect(Object.isFrozen(Sphere.UNIT.center)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, makeEmpty, copy, and clone", () => {
      const s = new Sphere();
      expect(s.set({ x: 1, y: 2, z: 3 }, 4)).toBe(s);
      expect(s.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(s.radius).toBe(4);

      expect(s.setCenter(5, 6, 7)).toBe(s);
      expect(s.center).toEqual({ x: 5, y: 6, z: 7 });

      expect(s.setCenterVec({ x: 8, y: 9, z: 10 })).toBe(s);
      expect(s.center).toEqual({ x: 8, y: 9, z: 10 });

      expect(s.setRadius(11)).toBe(s);
      expect(s.radius).toBe(11);

      const cloned = s.clone();
      expect(cloned).not.toBe(s);
      expect(cloned.center).not.toBe(s.center);
      expect(cloned.equals(s)).toBe(true);

      expect(s.makeEmpty()).toBe(s);
      expect(s.isEmpty()).toBe(true);
      expect(s.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(s.radius).toBe(-1);

      expect(s.zero()).toBe(s);
      expect(s.isEmpty()).toBe(false);
      expect(s.equals(Sphere.ZERO)).toBe(true);

      expect(s.copy(cloned)).toBe(s);
      expect(s.equals(cloned)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 0, 10, 20, 30, 5.5, 0]);
      const s = new Sphere();

      expect(s.fromArray(buf, 2)).toBe(s);
      expect(s.center).toEqual({ x: 10, y: 20, z: 30 });
      expect(s.radius).toBe(5.5);

      s.set({ x: 1, y: 2, z: 3 }, 4);
      expect(s.toArray()).toEqual([1, 2, 3, 4]);
      expect(s.toArray(buf, 1)).toBe(buf);
      expect(Array.from(buf.slice(1, 5))).toEqual([1, 2, 3, 4]);
      expect(Sphere.fromArray(buf, 1).equals(s)).toBe(true);

      const xs = new Float32Array([0, 7]);
      const ys = new Float32Array([0, 8]);
      const zs = new Float32Array([0, 9]);
      const radii = new Float32Array([0, 10]);

      expect(s.fromSoA(xs, ys, zs, radii, 1)).toBe(s);
      expect(s.center).toEqual({ x: 7, y: 8, z: 9 });
      expect(s.radius).toBe(10);

      s.set({ x: 1, y: 2, z: 3 }, 4);
      expect(s.toSoA(xs, ys, zs, radii, 0)).toBe(s);
      expect([xs[0], ys[0], zs[0], radii[0]]).toEqual([1, 2, 3, 4]);
      expect(Sphere.fromSoA(xs, ys, zs, radii, 0).equals(s)).toBe(true);
    });
  });

  describe("metrics", () => {
    it("computes diameter, surfaceArea, and volume", () => {
      const s = new Sphere({ x: 1, y: 2, z: 3 }, 3);
      expect(s.diameter()).toBe(6);
      expect(s.surfaceArea()).toBeCloseTo(4 * Math.PI * 9);
      expect(s.volume()).toBeCloseTo((4 / 3) * Math.PI * 27);

      const empty = new Sphere().makeEmpty();
      expect(empty.diameter()).toBe(0);
      expect(empty.surfaceArea()).toBe(0);
      expect(empty.volume()).toBe(0);
    });
  });

  describe("transformations and bounding operations", () => {
    it("supports translate, scale, and expandByScalar (with empty no-op)", () => {
      const s = new Sphere({ x: 1, y: 2, z: 3 }, 4);

      expect(s.translate({ x: 3, y: -1, z: 2 })).toBe(s);
      expect(s.center).toEqual({ x: 4, y: 1, z: 5 });
      expect(s.radius).toBe(4);

      expect(s.scale(-2)).toBe(s);
      expect(s.radius).toBe(8);

      expect(s.expandByScalar(2)).toBe(s);
      expect(s.radius).toBe(10);

      expect(s.expandByScalar(-15)).toBe(s);
      expect(s.radius).toBe(0);

      const empty = new Sphere().makeEmpty();
      empty.translate({ x: 5, y: 5, z: 5 }).scale(2).expandByScalar(3);
      expect(empty.isEmpty()).toBe(true);
      expect(empty.center).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("expands minimally to include points", () => {
      const s = new Sphere().makeEmpty();

      s.expandByPoint({ x: 2, y: 3, z: 4 });
      expect(s.center).toEqual({ x: 2, y: 3, z: 4 });
      expect(s.radius).toBe(0);

      // Expand to (6, 3, 4): minimal enclosing sphere is center (4, 3, 4), radius 2
      s.expandByPoint({ x: 6, y: 3, z: 4 });
      expect(s.center.approxEquals({ x: 4, y: 3, z: 4 })).toBe(true);
      expect(s.radius).toBeCloseTo(2);

      // Point already inside leaves sphere unchanged
      s.expandByPoint({ x: 5, y: 3, z: 4 });
      expect(s.center.approxEquals({ x: 4, y: 3, z: 4 })).toBe(true);
      expect(s.radius).toBeCloseTo(2);
    });

    it("computes minimal union of two spheres", () => {
      const a = new Sphere({ x: 0, y: 0, z: 0 }, 2);
      const b = new Sphere({ x: 6, y: 0, z: 0 }, 2);
      // Spans x in [-2, 8] => center (3, 0, 0), radius 5
      expect(a.union(b)).toBe(a);
      expect(a.center.approxEquals({ x: 3, y: 0, z: 0 })).toBe(true);
      expect(a.radius).toBeCloseTo(5);

      // Union when one contains the other
      const big = new Sphere({ x: 0, y: 0, z: 0 }, 10);
      const small = new Sphere({ x: 2, y: 1, z: -1 }, 3);
      expect(big.clone().union(small).equals(big)).toBe(true);
      expect(small.clone().union(big).equals(big)).toBe(true);

      // Concentric spheres
      const s1 = new Sphere({ x: 5, y: 5, z: 5 }, 2);
      const s2 = new Sphere({ x: 5, y: 5, z: 5 }, 7);
      expect(s1.union(s2).equals(s2)).toBe(true);

      // Empty sphere cases
      const empty = new Sphere().makeEmpty();
      expect(s2.clone().union(empty).equals(s2)).toBe(true);
      expect(empty.clone().union(s2).equals(s2)).toBe(true);
    });

    it("fits spheres with fromDiameter and fromPoints", () => {
      const s = new Sphere().fromDiameter({ x: 0, y: 0, z: 0 }, { x: 2, y: 4, z: 4 });
      expect(s.center).toEqual({ x: 1, y: 2, z: 2 });
      expect(s.radius).toBeCloseTo(3);

      expect(s.fromPoints([]).isEmpty()).toBe(true);

      s.fromPoints([{ x: 4, y: -2, z: 1 }]);
      expect(s.center).toEqual({ x: 4, y: -2, z: 1 });
      expect(s.radius).toBe(0);

      const pts = [
        { x: 0, y: 0, z: 0 },
        { x: 2, y: 0, z: 0 },
        { x: 0, y: 4, z: 0 },
        { x: 2, y: 4, z: 4 },
      ];
      s.fromPoints(pts);
      expect(s.center).toEqual({ x: 1, y: 2, z: 2 });
      expect(s.radius).toBeCloseTo(3);
      for (const p of pts) {
        expect(s.distanceToPoint(p)).toBe(0);
      }
    });

    it("transforms by Transform3D and Mat4 consistently", () => {
      const rot = Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2);
      const t = new Transform3D({ x: 10, y: -5, z: 3 }, rot, { x: 2, y: -3, z: 4 });
      const m = t.toMat4(new Mat4());

      const s1 = new Sphere({ x: 1, y: 2, z: 3 }, 4).transformByTransform3D(t);
      const s2 = new Sphere({ x: 1, y: 2, z: 3 }, 4).transformByMat4(m);

      // Local (1, 2, 3) * scale (2, -3, 4) = (2, -6, 12)
      // Rotated +90 deg around +Y: (z, y, -x) = (12, -6, -2)
      // Translated by (10, -5, 3) = (22, -11, 1)
      // Radius scaled by max(|2|, |-3|, |4|) = 4 => 16
      expect(s1.center.approxEquals({ x: 22, y: -11, z: 1 })).toBe(true);
      expect(s1.radius).toBeCloseTo(16);
      expect(s2.approxEquals(s1)).toBe(true);

      const empty = new Sphere().makeEmpty();
      expect(empty.transformByTransform3D(t).isEmpty()).toBe(true);
      expect(empty.transformByMat4(m).isEmpty()).toBe(true);
    });

    it("interpolates with lerp", () => {
      const a = new Sphere({ x: 0, y: 2, z: 4 }, 4);
      const b = new Sphere({ x: 10, y: 6, z: 8 }, 8);
      expect(a.lerp(b, 0.25)).toBe(a);
      expect(a.center).toEqual({ x: 2.5, y: 3, z: 5 });
      expect(a.radius).toBe(5);
    });
  });

  describe("spatial queries", () => {
    it("computes signedDistanceToPoint, distanceToPoint, clampPoint, and pointAtSpherical", () => {
      const s = new Sphere({ x: 1, y: 2, z: 3 }, 5);

      expect(s.signedDistanceToPoint({ x: 1, y: 2, z: 3 })).toBe(-5);
      expect(s.signedDistanceToPoint({ x: 6, y: 2, z: 3 })).toBe(0);
      expect(s.signedDistanceToPoint({ x: 9, y: 2, z: 3 })).toBe(3);

      expect(s.distanceToPoint({ x: 1, y: 2, z: 3 })).toBe(0);
      expect(s.distanceToPoint({ x: 6, y: 2, z: 3 })).toBe(0);
      expect(s.distanceToPoint({ x: 9, y: 2, z: 3 })).toBe(3);

      const out = new Vec3();
      // Inside point stays unchanged
      expect(s.clampPoint({ x: 2, y: 3, z: 4 }, out)).toBe(out);
      expect(out).toEqual({ x: 2, y: 3, z: 4 });

      // Outside point projects onto surface
      s.clampPoint({ x: 11, y: 2, z: 3 }, out);
      expect(out.approxEquals({ x: 6, y: 2, z: 3 })).toBe(true);

      // Aliasing out === p
      const p = new Vec3(1, 12, 3);
      s.clampPoint(p, p);
      expect(p.approxEquals({ x: 1, y: 7, z: 3 })).toBe(true);

      // pointAtSpherical (Y-up: phi from +Y, theta from +Z toward +X)
      expect(s.pointAtSpherical(0, 0, out).approxEquals({ x: 1, y: 7, z: 3 })).toBe(true);
      expect(s.pointAtSpherical(0, Math.PI, out).approxEquals({ x: 1, y: -3, z: 3 })).toBe(true);
      expect(s.pointAtSpherical(0, Math.PI / 2, out).approxEquals({ x: 1, y: 2, z: 8 })).toBe(true);
      expect(
        s.pointAtSpherical(Math.PI / 2, Math.PI / 2, out).approxEquals({ x: 6, y: 2, z: 3 }),
      ).toBe(true);
      expect(
        s.pointAtSpherical(Math.PI, Math.PI / 2, out).approxEquals({ x: 1, y: 2, z: -2 }),
      ).toBe(true);

      // Empty sphere
      const empty = new Sphere().makeEmpty();
      expect(empty.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.clampPoint({ x: 5, y: 5, z: 5 }, out)).toEqual({ x: 0, y: 0, z: 0 });
      expect(empty.pointAtSpherical(1, 1, out)).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("comparisons, diagnostics, and static helpers", () => {
    it("supports equals, approxEquals, isFinite, and toString", () => {
      const a = new Sphere({ x: 1, y: 2, z: 3 }, 4);
      const b = new Sphere({ x: 1 + 1e-7, y: 2 - 1e-7, z: 3 + 1e-7 }, 4 + 1e-7);

      expect(a.equals({ center: { x: 1, y: 2, z: 3 }, radius: 4 })).toBe(true);
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b)).toBe(true);
      expect(a.approxEquals(b, 1e-9)).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(new Sphere({ x: 0, y: 0, z: 0 }, Number.NaN).isFinite()).toBe(false);
      expect(new Sphere({ x: Infinity, y: 0, z: 0 }, 1).isFinite()).toBe(false);

      expect(a.toString()).toBe("Sphere(center=(1, 2, 3), radius=4)");
    });

    it("provides non-mutating static operations with optional out and aliasing safety", () => {
      const a = new Sphere({ x: 0, y: 0, z: 0 }, 2);
      const b = new Sphere({ x: 6, y: 0, z: 0 }, 2);
      const out = new Sphere();

      expect(Sphere.from(a, out)).toBe(out);
      expect(out.equals(a)).toBe(true);

      expect(Sphere.fromCenterRadius(3, 4, 5, 6, out)).toBe(out);
      expect(out.equals({ center: { x: 3, y: 4, z: 5 }, radius: 6 })).toBe(true);

      expect(Sphere.fromDiameter({ x: 0, y: 0, z: 0 }, { x: 4, y: 0, z: 0 }, out).radius).toBe(2);
      expect(
        Sphere.fromPoints(
          [
            { x: 0, y: 0, z: 0 },
            { x: 4, y: 0, z: 0 },
          ],
          out,
        ).radius,
      ).toBe(2);

      expect(Sphere.translate(a, { x: 5, y: -2, z: 1 }, out).center).toEqual({ x: 5, y: -2, z: 1 });
      expect(a.center).toEqual({ x: 0, y: 0, z: 0 });

      expect(Sphere.scale(a, 3, out).radius).toBe(6);
      expect(Sphere.expandByScalar(a, 1.5, out).radius).toBe(3.5);
      expect(Sphere.expandByPoint(a, { x: 4, y: 0, z: 0 }, out).radius).toBeCloseTo(3);

      // Union with out aliasing b
      const bAlias = b.clone();
      expect(Sphere.union(a, bAlias, bAlias)).toBe(bAlias);
      expect(bAlias.center.approxEquals({ x: 3, y: 0, z: 0 })).toBe(true);
      expect(bAlias.radius).toBeCloseTo(5);

      // Lerp with out aliasing b
      const bLerp = new Sphere({ x: 10, y: 0, z: 0 }, 6);
      expect(Sphere.lerp(a, bLerp, 0.5, bLerp)).toBe(bLerp);
      expect(bLerp.center).toEqual({ x: 5, y: 0, z: 0 });
      expect(bLerp.radius).toBe(4);

      const t = new Transform3D({ x: 1, y: 2, z: 3 }, Quat.IDENTITY, { x: 2, y: 2, z: 2 });
      expect(Sphere.transformByTransform3D(a, t, out).radius).toBe(4);
      expect(Sphere.transformByMat4(a, t.toMat4(), out).radius).toBe(4);

      const vOut = new Vec3();
      expect(Sphere.clampPoint(a, { x: 10, y: 0, z: 0 }, vOut)).toEqual({ x: 2, y: 0, z: 0 });
      expect(
        Sphere.pointAtSpherical(a, 0, Math.PI / 2, vOut).approxEquals({ x: 0, y: 0, z: 2 }),
      ).toBe(true);

      // Static scalar & query helpers
      expect(Sphere.diameter(a)).toBe(4);
      expect(Sphere.surfaceArea(a)).toBeCloseTo(16 * Math.PI);
      expect(Sphere.volume(a)).toBeCloseTo((32 / 3) * Math.PI);
      expect(Sphere.isEmpty(a)).toBe(false);
      expect(Sphere.signedDistanceToPoint(a, { x: 5, y: 0, z: 0 })).toBe(3);
      expect(Sphere.distanceToPoint(a, { x: 1, y: 0, z: 0 })).toBe(0);
      expect(Sphere.equals(a, { center: { x: 0, y: 0, z: 0 }, radius: 2 })).toBe(true);
      expect(Sphere.approxEquals(a, { center: { x: 1e-7, y: 0, z: 0 }, radius: 2 })).toBe(true);
    });
  });
});
