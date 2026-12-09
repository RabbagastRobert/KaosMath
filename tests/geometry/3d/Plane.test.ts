import { describe, expect, it } from "vitest";

import { Plane } from "../../../src/geometry/3d/Plane.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Plane", () => {
  describe("construction and constants", () => {
    it("defaults to XZ ground plane (normal=(0, 1, 0), constant=0)", () => {
      const p = new Plane();
      expect(p.normal).toEqual({ x: 0, y: 1, z: 0 });
      expect(p.constant).toBe(0);
      expect(p.equals(Plane.XZ)).toBe(true);
    });

    it("initializes with a cloned normal vector and constant", () => {
      const normal = new Vec3(0, 0, 1);
      const p = new Plane(normal, -5);
      expect(p.normal).toEqual({ x: 0, y: 0, z: 1 });
      expect(p.constant).toBe(-5);

      normal.set(99, 99, 99);
      expect(p.normal).toEqual({ x: 0, y: 0, z: 1 });

      const normalOnly = new Plane({ x: 1, y: 0, z: 0 });
      expect(normalOnly.normal).toEqual({ x: 1, y: 0, z: 0 });
      expect(normalOnly.constant).toBe(0);
    });

    it("provides deeply frozen XY, XZ, YZ constants and STRIDE = 4", () => {
      expect(Plane.STRIDE).toBe(4);
      expect(Plane.EPSILON).toBeGreaterThan(0);

      for (const [constant, normal] of [
        [Plane.XY, { x: 0, y: 0, z: 1 }],
        [Plane.XZ, { x: 0, y: 1, z: 0 }],
        [Plane.YZ, { x: 1, y: 0, z: 0 }],
      ] as const) {
        expect(constant.normal).toEqual(normal);
        expect(constant.constant).toBe(0);
        expect(Object.isFrozen(constant)).toBe(true);
        expect(Object.isFrozen(constant.normal)).toBe(true);
      }
    });
  });

  describe("setters, coplanar constructors, copying, and cloning", () => {
    it("supports set, setComponents, setNormal, setNormalVec, setConstant, copy, clone, and static from", () => {
      const p = new Plane();
      expect(p.set({ x: 1, y: 0, z: 0 }, -2)).toBe(p);
      expect(p.normal).toEqual({ x: 1, y: 0, z: 0 });
      expect(p.constant).toBe(-2);

      expect(p.setComponents(0, 0, 1, 7)).toBe(p);
      expect(p.normal).toEqual({ x: 0, y: 0, z: 1 });
      expect(p.constant).toBe(7);

      expect(p.setNormal(0, 3, 4)).toBe(p);
      expect(p.normal).toEqual({ x: 0, y: 3, z: 4 });

      expect(p.setNormalVec({ x: 0, y: 1, z: 0 })).toBe(p);
      expect(p.normal).toEqual({ x: 0, y: 1, z: 0 });

      expect(p.setConstant(-4)).toBe(p);
      expect(p.constant).toBe(-4);

      const cloned = p.clone();
      expect(cloned).not.toBe(p);
      expect(cloned.normal).not.toBe(p.normal);
      expect(cloned.equals(p)).toBe(true);

      const other = new Plane();
      expect(other.copy(p)).toBe(other);
      expect(other.equals(p)).toBe(true);

      const fromDefault = Plane.from(p);
      expect(fromDefault).not.toBe(p);
      expect(fromDefault.equals(p)).toBe(true);

      const out = new Plane();
      expect(Plane.from(p, out)).toBe(out);
      expect(out.equals(p)).toBe(true);
    });

    it("constructs planes from normal + coplanar point and from 3 coplanar points (including collinear)", () => {
      const p = new Plane();
      expect(p.fromNormalAndCoplanarPoint({ x: 0, y: 1, z: 0 }, { x: 5, y: 3, z: -2 })).toBe(p);
      expect(p.normal).toEqual({ x: 0, y: 1, z: 0 });
      expect(p.constant).toBe(-3);

      const pStatic = Plane.fromNormalAndCoplanarPoint({ x: 1, y: 0, z: 0 }, { x: -4, y: 2, z: 1 });
      expect(pStatic.normal).toEqual({ x: 1, y: 0, z: 0 });
      expect(pStatic.constant).toBe(4);

      const out = new Plane();
      expect(
        Plane.fromNormalAndCoplanarPoint({ x: 0, y: 0, z: 1 }, { x: 1, y: 2, z: 6 }, out),
      ).toBe(out);
      expect(out.constant).toBe(-6);

      // 3 coplanar points with CCW winding -> +Y normal at y = 2
      const p2 = Plane.fromCoplanarPoints(
        { x: 0, y: 2, z: 0 },
        { x: 0, y: 2, z: 1 },
        { x: 1, y: 2, z: 0 },
      );
      expect(p2.normal.approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);
      expect(p2.constant).toBeCloseTo(-2);

      // Collinear points -> zero normal and zero constant
      const degen = Plane.fromCoplanarPoints(
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 1, z: 1 },
        { x: 2, y: 2, z: 2 },
      );
      expect(degen.normal).toEqual({ x: 0, y: 0, z: 0 });
      expect(degen.constant).toBe(0);

      // Coincident points
      expect(
        p.fromCoplanarPoints({ x: 3, y: 4, z: 5 }, { x: 3, y: 4, z: 5 }, { x: 3, y: 4, z: 5 }),
      ).toBe(p);
      expect(p.normal).toEqual({ x: 0, y: 0, z: 0 });
      expect(p.constant).toBe(0);
    });
  });

  describe("array and SoA serialization", () => {
    it("round-trips through toArray and fromArray with default and non-zero offsets", () => {
      const p = new Plane({ x: 0, y: 0.6, z: 0.8 }, -3.5);
      expect(p.toArray()).toEqual([0, 0.6, 0.8, -3.5]);

      const buf = new Float32Array(8);
      expect(p.toArray(buf, 2)).toBe(buf);
      expect(buf[0]).toBe(0);
      expect(buf[6]).toBe(0);

      const loaded = new Plane();
      expect(loaded.fromArray(buf, 2)).toBe(loaded);
      expect(loaded.approxEquals(p, 1e-6)).toBe(true);

      expect(Plane.fromArray(buf, 2).approxEquals(p, 1e-6)).toBe(true);

      const out = new Plane();
      expect(Plane.fromArray([1, 0, 0, -5], 0, out)).toBe(out);
      expect(out.normal).toEqual({ x: 1, y: 0, z: 0 });
      expect(out.constant).toBe(-5);
    });

    it("round-trips through toSoA and fromSoA at non-zero indices", () => {
      const nxs = new Float64Array(4);
      const nys = new Float64Array(4);
      const nzs = new Float64Array(4);
      const cs = new Float64Array(4);

      const p = new Plane({ x: 0.6, y: 0, z: -0.8 }, 4.25);
      expect(p.toSoA(nxs, nys, nzs, cs, 2)).toBe(p);
      expect(nxs[0]).toBe(0);
      expect(nxs[2]).toBe(0.6);
      expect(cs[2]).toBe(4.25);

      const loaded = new Plane();
      expect(loaded.fromSoA(nxs, nys, nzs, cs, 2)).toBe(loaded);
      expect(loaded.equals(p)).toBe(true);

      expect(Plane.fromSoA(nxs, nys, nzs, cs, 2).equals(p)).toBe(true);

      const out = new Plane();
      expect(Plane.fromSoA(nxs, nys, nzs, cs, 2, out)).toBe(out);
      expect(out.equals(p)).toBe(true);
    });
  });

  describe("transformations", () => {
    it("supports normalize, negate, and translate (instance and static)", () => {
      const p = new Plane({ x: 0, y: 3, z: 4 }, -10);

      // Static normalize does not mutate input
      const normStatic = Plane.normalize(p);
      expect(normStatic.normal.approxEquals({ x: 0, y: 0.6, z: 0.8 })).toBe(true);
      expect(normStatic.constant).toBeCloseTo(-2);
      expect(p.constant).toBe(-10);

      expect(p.normalize()).toBe(p);
      expect(p.equals(normStatic)).toBe(true);

      // Zero normal normalize is a no-op
      const zero = new Plane({ x: 0, y: 0, z: 0 }, 5);
      expect(zero.normalize().constant).toBe(5);
      expect(zero.normal).toEqual({ x: 0, y: 0, z: 0 });

      // translate
      const transStatic = Plane.translate(new Plane({ x: 0, y: 1, z: 0 }, -3), {
        x: 10,
        y: 2,
        z: -5,
      });
      expect(transStatic.normal).toEqual({ x: 0, y: 1, z: 0 });
      expect(transStatic.constant).toBe(-5);

      const p2 = new Plane({ x: 0, y: 1, z: 0 }, -3);
      expect(p2.translate({ x: 0, y: 2, z: 0 })).toBe(p2);
      expect(p2.constant).toBe(-5);

      // negate
      const negStatic = Plane.negate(p2);
      expect(negStatic.normal).toEqual({ x: -0, y: -1, z: -0 });
      expect(negStatic.constant).toBe(5);
      expect(p2.constant).toBe(-5);

      expect(p2.negate()).toBe(p2);
      expect(p2.constant).toBe(5);
      expect(p2.normal.y).toBe(-1);
    });

    it("transforms planes by Transform3D (rotation, translation, non-uniform scale, and degenerate cases)", () => {
      // Rotate XZ plane by 90 deg around Z -> normal (-1, 0, 0), shift by (4, 0, 0) -> x = 4, constant = 4
      const t = new Transform3D(
        { x: 4, y: 0, z: 0 },
        Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2),
        { x: 1, y: 1, z: 1 },
      );
      const tp = Plane.transformByTransform3D(Plane.XZ, t);
      expect(tp.normal.approxEquals({ x: -1, y: 0, z: 0 })).toBe(true);
      expect(tp.constant).toBeCloseTo(4);

      // Non-uniform scale on oblique plane: verify transformed coplanar points stay on transformed plane
      const oblique = new Plane({ x: 1, y: 1, z: 0 }, -1).normalize();
      const tNonUniform = new Transform3D(
        { x: 1, y: -2, z: 3 },
        Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 4),
        { x: 2, y: 5, z: 3 },
      );
      const transformed = Plane.transformByTransform3D(oblique, tNonUniform);
      expect(transformed.normal.length()).toBeCloseTo(1, 6);

      // Three points on original plane x + y = 1: (1,0,0), (0,1,0), (0.5,0.5,2)
      for (const pt of [
        { x: 1, y: 0, z: 0 },
        { x: 0, y: 1, z: 0 },
        { x: 0.5, y: 0.5, z: 2 },
      ]) {
        const moved = tNonUniform.transformPoint(pt);
        expect(transformed.signedDistanceToPoint(moved)).toBeCloseTo(0, 5);
      }

      // Instance method matches static method
      const inst = oblique.clone();
      expect(inst.transformByTransform3D(tNonUniform)).toBe(inst);
      expect(inst.approxEquals(transformed, 1e-6)).toBe(true);

      // Degenerate zero normal is a no-op
      const zeroNormal = new Plane({ x: 0, y: 0, z: 0 }, 3);
      expect(zeroNormal.transformByTransform3D(t).constant).toBe(3);

      // Degenerate zero scale is a no-op
      const zeroScale = new Transform3D({ x: 1, y: 2, z: 3 }, Quat.IDENTITY, { x: 1, y: 0, z: 1 });
      const untouched = new Plane({ x: 0, y: 1, z: 0 }, -2);
      expect(untouched.transformByTransform3D(zeroScale).constant).toBe(-2);
      expect(untouched.normal).toEqual({ x: 0, y: 1, z: 0 });
    });

    it("transforms planes by Mat4 (TRS, reflection, singular, and non-finite matrices)", () => {
      // Reflection matrix via Mat4
      const refl = Mat4.fromScaling(-1, 1, 1);
      const planeX1 = new Plane({ x: 1, y: 0, z: 0 }, -1); // x = 1, positive side x > 1
      const reflPlane = Plane.transformByMat4(planeX1, refl);
      expect(reflPlane.normal.approxEquals({ x: -1, y: 0, z: 0 })).toBe(true);
      expect(reflPlane.constant).toBeCloseTo(-1); // x = -1, positive side x < -1
      expect(reflPlane.signedDistanceToPoint({ x: -2, y: 0, z: 0 })).toBeCloseTo(1);

      // General non-uniform TRS Mat4 matches Transform3D result
      const oblique = new Plane({ x: 1, y: 2, z: -1 }, -3).normalize();
      const t = new Transform3D(
        { x: 3, y: -1, z: 2 },
        Quat.fromAxisAngle({ x: 1, y: 1, z: 0 }, Math.PI / 3),
        { x: 2, y: 0.5, z: 4 },
      );
      const fromTRS = Plane.transformByTransform3D(oblique, t);
      const fromMat = Plane.transformByMat4(oblique, t.toMat4());
      expect(fromMat.approxEquals(fromTRS, 1e-5)).toBe(true);

      // Instance method with explicit out on static
      const out = new Plane();
      expect(Plane.transformByMat4(oblique, t.toMat4(), out)).toBe(out);
      expect(out.approxEquals(fromTRS, 1e-5)).toBe(true);

      // Degenerate zero normal is a no-op
      const zeroNormal = new Plane({ x: 0, y: 0, z: 0 }, 5);
      expect(zeroNormal.transformByMat4(t.toMat4()).constant).toBe(5);

      // Singular matrix (det = 0) is a no-op
      const singular = Mat4.fromScaling(1, 0, 1);
      const p = new Plane({ x: 0, y: 1, z: 0 }, -2);
      expect(
        p.transformByMat4(singular).equals({ normal: { x: 0, y: 1, z: 0 }, constant: -2 }),
      ).toBe(true);

      // Non-finite matrix (det = NaN) is a no-op
      const nanMat = new Mat4();
      nanMat.m00 = Number.NaN;
      expect(p.transformByMat4(nanMat).equals({ normal: { x: 0, y: 1, z: 0 }, constant: -2 })).toBe(
        true,
      );
    });
  });

  describe("spatial queries", () => {
    it("computes signedDistanceToPoint, distanceToPoint, distanceToPointSq, projectPoint, and coplanarPoint", () => {
      const p = new Plane({ x: 0, y: 1, z: 0 }, -3); // y = 3

      // Positive side
      expect(p.signedDistanceToPoint({ x: 10, y: 5, z: -4 })).toBe(2);
      expect(Plane.signedDistanceToPoint(p, { x: 10, y: 5, z: -4 })).toBe(2);
      expect(p.distanceToPoint({ x: 10, y: 5, z: -4 })).toBe(2);
      expect(Plane.distanceToPoint(p, { x: 10, y: 5, z: -4 })).toBe(2);
      expect(p.distanceToPointSq({ x: 10, y: 5, z: -4 })).toBe(4);
      expect(Plane.distanceToPointSq(p, { x: 10, y: 5, z: -4 })).toBe(4);

      // Negative side
      expect(p.signedDistanceToPoint({ x: 0, y: 1, z: 0 })).toBe(-2);
      expect(p.distanceToPoint({ x: 0, y: 1, z: 0 })).toBe(2);
      expect(p.distanceToPointSq({ x: 0, y: 1, z: 0 })).toBe(4);

      // On plane
      expect(p.signedDistanceToPoint({ x: 7, y: 3, z: -9 })).toBe(0);
      expect(p.distanceToPoint({ x: 7, y: 3, z: -9 })).toBe(0);
      expect(p.distanceToPointSq({ x: 7, y: 3, z: -9 })).toBe(0);

      // projectPoint (instance and static, with and without out)
      const out = new Vec3();
      expect(p.projectPoint({ x: 10, y: 5, z: -4 })).toEqual({ x: 10, y: 3, z: -4 });
      expect(p.projectPoint({ x: 10, y: 1, z: -4 }, out)).toBe(out);
      expect(out).toEqual({ x: 10, y: 3, z: -4 });
      expect(Plane.projectPoint(p, { x: 10, y: 5, z: -4 })).toEqual({ x: 10, y: 3, z: -4 });
      expect(Plane.projectPoint(p, { x: 10, y: 1, z: -4 }, out)).toBe(out);
      expect(out).toEqual({ x: 10, y: 3, z: -4 });

      // coplanarPoint (instance and static, with and without out)
      const cp = p.coplanarPoint();
      expect(cp).toEqual({ x: 0, y: 3, z: 0 });
      expect(p.signedDistanceToPoint(cp)).toBe(0);

      expect(Plane.coplanarPoint(p, out)).toBe(out);
      expect(out).toEqual({ x: 0, y: 3, z: 0 });
      expect(Plane.coplanarPoint(p)).toEqual({ x: 0, y: 3, z: 0 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals across all 4 fields", () => {
      const a = new Plane({ x: 0, y: 1, z: 0 }, -3);
      const b = new Plane({ x: 0, y: 1, z: 0 }, -3);
      expect(a.equals(b)).toBe(true);
      expect(Plane.equals(a, b)).toBe(true);

      const diffs: Plane[] = [
        new Plane({ x: 1, y: 1, z: 0 }, -3),
        new Plane({ x: 0, y: 2, z: 0 }, -3),
        new Plane({ x: 0, y: 1, z: 1 }, -3),
        new Plane({ x: 0, y: 1, z: 0 }, -4),
      ];
      for (const d of diffs) {
        expect(a.equals(d)).toBe(false);
        expect(Plane.equals(a, d)).toBe(false);
        expect(a.approxEquals(d)).toBe(false);
        expect(Plane.approxEquals(a, d)).toBe(false);
      }

      const near = new Plane({ x: 1e-4, y: 1, z: 0 }, -3 + 1e-4);
      expect(a.approxEquals(near, 1e-3)).toBe(true);
      expect(Plane.approxEquals(a, near, 1e-3)).toBe(true);
      expect(a.approxEquals(near, 1e-5)).toBe(false);
      expect(Plane.approxEquals(a, near, 1e-5)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const p = new Plane({ x: 0, y: 1, z: 0 }, -3);
      expect(p.isFinite()).toBe(true);
      expect(p.toString()).toBe("Plane(normal=(0, 1, 0), constant=-3)");

      expect(new Plane({ x: Number.NaN, y: 1, z: 0 }, 0).isFinite()).toBe(false);
      expect(new Plane({ x: 0, y: 1, z: 0 }, Number.POSITIVE_INFINITY).isFinite()).toBe(false);
      expect(new Plane({ x: 0, y: 1, z: 0 }, Number.NaN).isFinite()).toBe(false);
    });
  });
});
