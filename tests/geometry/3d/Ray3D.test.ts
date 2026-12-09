import { describe, expect, it } from "vitest";

import { Ray3D } from "../../../src/geometry/3d/Ray3D.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Ray3D", () => {
  describe("construction and constants", () => {
    it("defaults to origin (0, 0, 0) and direction (0, 0, -1)", () => {
      const r = new Ray3D();
      expect(r.origin).toEqual({ x: 0, y: 0, z: 0 });
      expect(r.direction).toEqual({ x: 0, y: 0, z: -1 });
      expect(r.equals(Ray3D.FORWARD)).toBe(true);
    });

    it("initializes with cloned origin and direction vectors", () => {
      const origin = new Vec3(1, 2, 3);
      const direction = new Vec3(0, 1, 0);
      const r = new Ray3D(origin, direction);
      expect(r.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(r.direction).toEqual({ x: 0, y: 1, z: 0 });

      origin.set(99, 99, 99);
      direction.set(99, 99, 99);
      expect(r.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(r.direction).toEqual({ x: 0, y: 1, z: 0 });

      const originOnly = new Ray3D({ x: 4, y: 5, z: 6 });
      expect(originOnly.origin).toEqual({ x: 4, y: 5, z: 6 });
      expect(originOnly.direction).toEqual({ x: 0, y: 0, z: -1 });
    });

    it("provides deeply frozen constants and STRIDE = 6", () => {
      expect(Ray3D.STRIDE).toBe(6);
      expect(Ray3D.EPSILON).toBeGreaterThan(0);

      for (const [constant, dir] of [
        [Ray3D.FORWARD, { x: 0, y: 0, z: -1 }],
        [Ray3D.UNIT_X, { x: 1, y: 0, z: 0 }],
        [Ray3D.UNIT_Y, { x: 0, y: 1, z: 0 }],
        [Ray3D.UNIT_Z, { x: 0, y: 0, z: 1 }],
      ] as const) {
        expect(constant.origin).toEqual({ x: 0, y: 0, z: 0 });
        expect(constant.direction).toEqual(dir);
        expect(Object.isFrozen(constant)).toBe(true);
        expect(Object.isFrozen(constant.origin)).toBe(true);
        expect(Object.isFrozen(constant.direction)).toBe(true);
      }
    });
  });

  describe("setters, copying, cloning, and fromPoints", () => {
    it("supports set, setOrigin, setOriginVec, setDirection, setDirectionVec, copy, and clone", () => {
      const r = new Ray3D();
      expect(r.set({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 })).toBe(r);
      expect(r.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(r.direction).toEqual({ x: 4, y: 5, z: 6 });

      expect(r.setOrigin(7, 8, 9)).toBe(r);
      expect(r.origin).toEqual({ x: 7, y: 8, z: 9 });

      expect(r.setOriginVec({ x: -1, y: -2, z: -3 })).toBe(r);
      expect(r.origin).toEqual({ x: -1, y: -2, z: -3 });

      expect(r.setDirection(0, 3, 4)).toBe(r);
      expect(r.direction).toEqual({ x: 0, y: 3, z: 4 });

      expect(r.setDirectionVec({ x: 1, y: 0, z: 0 })).toBe(r);
      expect(r.direction).toEqual({ x: 1, y: 0, z: 0 });

      const cloned = r.clone();
      expect(cloned).not.toBe(r);
      expect(cloned.origin).not.toBe(r.origin);
      expect(cloned.direction).not.toBe(r.direction);
      expect(cloned.equals(r)).toBe(true);

      const other = new Ray3D();
      expect(other.copy(r)).toBe(other);
      expect(other.equals(r)).toBe(true);

      const fromDefault = Ray3D.from(r);
      expect(fromDefault).not.toBe(r);
      expect(fromDefault.equals(r)).toBe(true);

      const out = new Ray3D();
      expect(Ray3D.from(r, out)).toBe(out);
      expect(out.equals(r)).toBe(true);
    });

    it("constructs rays via fromPoints and handles coincident points", () => {
      const r = new Ray3D();
      expect(r.fromPoints({ x: 1, y: 2, z: 3 }, { x: 1, y: 5, z: 7 })).toBe(r);
      expect(r.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(r.direction.approxEquals({ x: 0, y: 0.6, z: 0.8 })).toBe(true);

      // Coincident points yield zero direction
      r.fromPoints({ x: 2, y: 3, z: 4 }, { x: 2, y: 3, z: 4 });
      expect(r.origin).toEqual({ x: 2, y: 3, z: 4 });
      expect(r.direction).toEqual({ x: 0, y: 0, z: 0 });

      // Static fromPoints with default and explicit out
      const staticRay = Ray3D.fromPoints({ x: 0, y: 0, z: 0 }, { x: 3, y: 0, z: 4 });
      expect(staticRay.origin).toEqual({ x: 0, y: 0, z: 0 });
      expect(staticRay.direction.approxEquals({ x: 0.6, y: 0, z: 0.8 })).toBe(true);

      const out = new Ray3D();
      expect(Ray3D.fromPoints({ x: 1, y: 1, z: 1 }, { x: 1, y: 1, z: 1 }, out)).toBe(out);
      expect(out.origin).toEqual({ x: 1, y: 1, z: 1 });
      expect(out.direction).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("array and SoA serialization", () => {
    it("round-trips through toArray and fromArray with default and non-zero offsets", () => {
      const r = new Ray3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 0.6, z: 0.8 });

      const tuple = r.toArray();
      expect(tuple).toEqual([1, 2, 3, 0, 0.6, 0.8]);

      const buf = new Float32Array(10);
      expect(r.toArray(buf, 2)).toBe(buf);
      expect(buf[0]).toBe(0);
      expect(buf[1]).toBe(0);
      expect(buf[8]).toBe(0);

      const loaded = new Ray3D();
      expect(loaded.fromArray(buf, 2)).toBe(loaded);
      expect(loaded.approxEquals(r, 1e-6)).toBe(true);

      const staticLoaded = Ray3D.fromArray(buf, 2);
      expect(staticLoaded.approxEquals(r, 1e-6)).toBe(true);

      const out = new Ray3D();
      expect(Ray3D.fromArray([9, 8, 7, 1, 0, 0], 0, out)).toBe(out);
      expect(out.origin).toEqual({ x: 9, y: 8, z: 7 });
      expect(out.direction).toEqual({ x: 1, y: 0, z: 0 });
    });

    it("round-trips through toSoA and fromSoA at non-zero indices", () => {
      const ox = new Float64Array(4);
      const oy = new Float64Array(4);
      const oz = new Float64Array(4);
      const dx = new Float64Array(4);
      const dy = new Float64Array(4);
      const dz = new Float64Array(4);

      const r = new Ray3D({ x: -3, y: 4.5, z: 6 }, { x: 0, y: 0.6, z: -0.8 });
      expect(r.toSoA(ox, oy, oz, dx, dy, dz, 2)).toBe(r);
      expect(ox[0]).toBe(0);
      expect(ox[2]).toBe(-3);

      const loaded = new Ray3D();
      expect(loaded.fromSoA(ox, oy, oz, dx, dy, dz, 2)).toBe(loaded);
      expect(loaded.equals(r)).toBe(true);

      const staticLoaded = Ray3D.fromSoA(ox, oy, oz, dx, dy, dz, 2);
      expect(staticLoaded.equals(r)).toBe(true);

      const out = new Ray3D();
      expect(Ray3D.fromSoA(ox, oy, oz, dx, dy, dz, 2, out)).toBe(out);
      expect(out.equals(r)).toBe(true);
    });
  });

  describe("transformations", () => {
    it("supports normalize, recast, lookAt, and translate (instance and static)", () => {
      const r = new Ray3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 3, z: 4 });
      expect(r.normalize()).toBe(r);
      expect(r.direction.approxEquals({ x: 0, y: 0.6, z: 0.8 })).toBe(true);

      // Zero-length direction normalize is a no-op
      const zero = new Ray3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 0, z: 0 });
      expect(zero.normalize().direction).toEqual({ x: 0, y: 0, z: 0 });

      // Static normalize does not mutate input
      const unnorm = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 3, y: 4, z: 0 });
      const normOut = new Ray3D();
      expect(Ray3D.normalize(unnorm, normOut)).toBe(normOut);
      expect(normOut.direction.approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);
      expect(unnorm.direction).toEqual({ x: 3, y: 4, z: 0 });
      expect(Ray3D.normalize(unnorm).direction.approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);

      // recast
      expect(r.recast(5)).toBe(r);
      expect(r.origin.approxEquals({ x: 1, y: 5, z: 7 })).toBe(true);
      expect(r.recast(-5).origin.approxEquals({ x: 1, y: 2, z: 3 })).toBe(true);

      const recastOut = new Ray3D();
      expect(Ray3D.recast(Ray3D.UNIT_X, 4, recastOut)).toBe(recastOut);
      expect(recastOut.origin).toEqual({ x: 4, y: 0, z: 0 });
      expect(Ray3D.recast(Ray3D.UNIT_X, 4).origin).toEqual({ x: 4, y: 0, z: 0 });

      // lookAt
      r.setOrigin(1, 2, 3);
      expect(r.lookAt({ x: 4, y: 6, z: 3 })).toBe(r);
      expect(r.direction.approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);
      // lookAt own origin -> zero direction
      expect(r.lookAt({ x: 1, y: 2, z: 3 }).direction).toEqual({ x: 0, y: 0, z: 0 });

      // translate
      expect(r.translate({ x: 10, y: -2, z: 5 })).toBe(r);
      expect(r.origin).toEqual({ x: 11, y: 0, z: 8 });
      const transOut = new Ray3D();
      expect(Ray3D.translate(Ray3D.UNIT_Y, { x: 1, y: 2, z: 3 }, transOut)).toBe(transOut);
      expect(transOut.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(transOut.direction).toEqual({ x: 0, y: 1, z: 0 });
      expect(Ray3D.translate(Ray3D.UNIT_Y, { x: 1, y: 2, z: 3 }).origin).toEqual({
        x: 1,
        y: 2,
        z: 3,
      });
    });

    it("transforms rays by Transform3D and Mat4 (including non-uniform scale and rotation)", () => {
      const t = new Transform3D(
        { x: 1, y: 2, z: 3 },
        Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
        { x: 2, y: 3, z: 4 },
      );

      // Origin (1, 0, 0) -> scale (2, 0, 0) -> rotY(90) (0, 0, -2) -> +pos (1, 2, 1)
      // Direction (1, 1, 0) -> scale (2, 3, 0) -> rotY(90) (0, 3, -2) -> normalize
      const r = new Ray3D({ x: 1, y: 0, z: 0 }, { x: 1, y: 1, z: 0 });
      const staticTr = Ray3D.transformByTransform3D(r, t);
      const outTr = new Ray3D();
      expect(Ray3D.transformByTransform3D(r, t, outTr)).toBe(outTr);
      expect(r.transformByTransform3D(t)).toBe(r);

      const expectedDir = new Vec3(0, 3, -2).normalize();
      for (const res of [r, staticTr, outTr]) {
        expect(res.origin.approxEquals({ x: 1, y: 2, z: 1 })).toBe(true);
        expect(res.direction.approxEquals(expectedDir)).toBe(true);
      }

      // Mat4 equivalent of the same TRS transform
      const m = t.toMat4();
      const rMat = new Ray3D({ x: 1, y: 0, z: 0 }, { x: 1, y: 1, z: 0 });
      const staticMat = Ray3D.transformByMat4(rMat, m);
      const outMat = new Ray3D();
      expect(Ray3D.transformByMat4(rMat, m, outMat)).toBe(outMat);
      expect(rMat.transformByMat4(m)).toBe(rMat);

      for (const res of [rMat, staticMat, outMat]) {
        expect(res.origin.approxEquals({ x: 1, y: 2, z: 1 })).toBe(true);
        expect(res.direction.approxEquals(expectedDir)).toBe(true);
      }

      // Zero scale collapses direction to (0, 0, 0) without producing NaN
      const zeroScale = new Transform3D({ x: 5, y: 6, z: 7 }, Quat.IDENTITY, { x: 0, y: 0, z: 0 });
      const collapsed = Ray3D.transformByTransform3D(Ray3D.UNIT_X, zeroScale);
      expect(collapsed.origin).toEqual({ x: 5, y: 6, z: 7 });
      expect(collapsed.direction).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("spatial queries", () => {
    it("evaluates at(t) for instance and static methods", () => {
      const r = new Ray3D({ x: 1, y: 2, z: 3 }, { x: 2, y: -1, z: 0.5 });
      expect(r.at(0)).toEqual({ x: 1, y: 2, z: 3 });
      expect(r.at(4)).toEqual({ x: 9, y: -2, z: 5 });

      const out = new Vec3();
      expect(r.at(-2, out)).toBe(out);
      expect(out).toEqual({ x: -3, y: 4, z: 2 });

      expect(Ray3D.at(r, 4)).toEqual({ x: 9, y: -2, z: 5 });
      expect(Ray3D.at(r, 2, out)).toBe(out);
      expect(out).toEqual({ x: 5, y: 0, z: 4 });
    });

    it("computes closestPointToPoint and distances for unit, non-unit, behind-origin, and zero-length rays", () => {
      const r = new Ray3D({ x: 1, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }); // non-unit direction

      // In front of origin
      const out = new Vec3();
      expect(r.closestPointToPoint({ x: 5, y: 3, z: 4 }, out)).toBe(out);
      expect(out).toEqual({ x: 5, y: 0, z: 0 });
      expect(r.distanceToPointSq({ x: 5, y: 3, z: 4 })).toBe(25);
      expect(r.distanceToPoint({ x: 5, y: 3, z: 4 })).toBe(5);
      expect(Ray3D.closestPointToPoint(r, { x: 5, y: 3, z: 4 })).toEqual({ x: 5, y: 0, z: 0 });
      expect(Ray3D.distanceToPointSq(r, { x: 5, y: 3, z: 4 })).toBe(25);
      expect(Ray3D.distanceToPoint(r, { x: 5, y: 3, z: 4 })).toBe(5);

      // Behind origin -> clamped to origin (1, 0, 0)
      expect(r.closestPointToPoint({ x: -2, y: 4, z: 0 })).toEqual({ x: 1, y: 0, z: 0 });
      expect(r.distanceToPointSq({ x: -2, y: 4, z: 0 })).toBe(25);
      expect(r.distanceToPoint({ x: -2, y: 4, z: 0 })).toBe(5);

      // Exactly at origin (t = 0)
      expect(r.closestPointToPoint({ x: 1, y: 3, z: 4 })).toEqual({ x: 1, y: 0, z: 0 });
      expect(r.distanceToPoint({ x: 1, y: 3, z: 4 })).toBe(5);

      // On ray
      expect(r.distanceToPointSq({ x: 10, y: 0, z: 0 })).toBe(0);
      expect(r.distanceToPoint({ x: 10, y: 0, z: 0 })).toBe(0);

      // Zero-length direction -> closest point is always origin
      const degenerate = new Ray3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 0, z: 0 });
      expect(degenerate.closestPointToPoint({ x: 4, y: 6, z: 3 })).toEqual({ x: 1, y: 2, z: 3 });
      expect(degenerate.distanceToPointSq({ x: 4, y: 6, z: 3 })).toBe(25);
      expect(degenerate.distanceToPoint({ x: 4, y: 6, z: 3 })).toBe(5);
    });
  });

  describe("screen unprojection", () => {
    it("constructs picking rays via fromScreen, fromScreenZO, and fromScreenReversedZO", () => {
      const vp = { x: 10, y: 20, width: 800, height: 600 };
      const eye = { x: 0, y: 0, z: 10 };
      const view = Mat4.lookAt(eye, { x: 0, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
      const worldTarget = { x: 2, y: -1.5, z: -5 };

      // WebGL [-1, 1] (instance and static)
      const vpGL = Mat4.mul(Mat4.perspective(Math.PI / 3, 800 / 600, 1, 100), view);
      const invGL = Mat4.invert(vpGL);
      const scrGL = vpGL.project(worldTarget, vp);
      const rayGL = Ray3D.fromScreen(scrGL.x, scrGL.y, vp, invGL);
      expect(rayGL.origin.z).toBeCloseTo(9, 4);
      expect(rayGL.direction.length()).toBeCloseTo(1, 6);
      expect(rayGL.distanceToPoint(worldTarget)).toBeCloseTo(0, 4);

      const instGL = new Ray3D();
      expect(instGL.fromScreen(scrGL.x, scrGL.y, vp, invGL)).toBe(instGL);
      expect(instGL.approxEquals(rayGL, 1e-6)).toBe(true);

      // WebGPU [0, 1] (instance and static)
      const vpZO = Mat4.mul(Mat4.perspectiveZO(Math.PI / 3, 800 / 600, 1, 100), view);
      const invZO = Mat4.invert(vpZO);
      const scrZO = vpZO.projectZO(worldTarget, vp);
      const rayZO = new Ray3D().fromScreenZO(scrZO.x, scrZO.y, vp, invZO);
      expect(rayZO.origin.approxEquals(rayGL.origin, 1e-4)).toBe(true);
      expect(rayZO.direction.approxEquals(rayGL.direction, 1e-4)).toBe(true);
      expect(rayZO.distanceToPoint(worldTarget)).toBeCloseTo(0, 4);

      // WebGPU Reversed-Z [1, 0] with far = Infinity (instance and static)
      const vpRev = Mat4.mul(
        Mat4.perspectiveReversedZO(Math.PI / 3, 800 / 600, 1, Number.POSITIVE_INFINITY),
        view,
      );
      const invRev = Mat4.invert(vpRev);
      const scrRev = vpRev.projectZO(worldTarget, vp);
      const rayRev = Ray3D.fromScreenReversedZO(scrRev.x, scrRev.y, vp, invRev);
      expect(rayRev.origin.approxEquals(rayGL.origin, 1e-4)).toBe(true);
      expect(rayRev.direction.approxEquals(rayGL.direction, 1e-4)).toBe(true);
      expect(rayRev.distanceToPoint(worldTarget)).toBeCloseTo(0, 4);

      const instRev = new Ray3D();
      expect(instRev.fromScreenReversedZO(scrRev.x, scrRev.y, vp, invRev)).toBe(instRev);
      expect(instRev.approxEquals(rayRev, 1e-6)).toBe(true);

      // Orthographic picking ray with viewport omitting x/y (defaults to 0, 0)
      const vpNoOffset = { width: 800, height: 600 };
      const vpOrtho = Mat4.mul(Mat4.orthoZO(-10, 10, -10, 10, 1, 50), view);
      const rayOrtho = Ray3D.fromScreenZO(400, 300, vpNoOffset, Mat4.invert(vpOrtho));
      expect(rayOrtho.origin.approxEquals({ x: 0, y: 0, z: 9 }, 1e-4)).toBe(true);
      expect(rayOrtho.direction.approxEquals({ x: 0, y: 0, z: -1 }, 1e-4)).toBe(true);
    });

    it("handles degenerate zero inverse matrix without producing NaN", () => {
      const zeroMat = new Mat4().zero();
      const ray = Ray3D.fromScreen(100, 100, { width: 200, height: 200 }, zeroMat);
      expect(ray.origin).toEqual({ x: 0, y: 0, z: 0 });
      expect(ray.direction).toEqual({ x: 0, y: 0, z: 0 });
      expect(ray.isFinite()).toBe(true);
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals across all components", () => {
      const a = new Ray3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 1, z: 0 });
      const b = new Ray3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 1, z: 0 });
      expect(a.equals(b)).toBe(true);
      expect(Ray3D.equals(a, b)).toBe(true);

      const diffs: Ray3D[] = [
        new Ray3D({ x: 2, y: 2, z: 3 }, { x: 0, y: 1, z: 0 }),
        new Ray3D({ x: 1, y: 3, z: 3 }, { x: 0, y: 1, z: 0 }),
        new Ray3D({ x: 1, y: 2, z: 4 }, { x: 0, y: 1, z: 0 }),
        new Ray3D({ x: 1, y: 2, z: 3 }, { x: 1, y: 1, z: 0 }),
        new Ray3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 2, z: 0 }),
        new Ray3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 1, z: 1 }),
      ];
      for (const d of diffs) {
        expect(a.equals(d)).toBe(false);
        expect(Ray3D.equals(a, d)).toBe(false);
        expect(a.approxEquals(d)).toBe(false);
        expect(Ray3D.approxEquals(a, d)).toBe(false);
      }

      const near = new Ray3D({ x: 1 + 1e-4, y: 2, z: 3 }, { x: 0, y: 1 - 1e-4, z: 0 });
      expect(a.approxEquals(near, 1e-3)).toBe(true);
      expect(Ray3D.approxEquals(a, near, 1e-3)).toBe(true);
      expect(a.approxEquals(near, 1e-5)).toBe(false);
      expect(Ray3D.approxEquals(a, near, 1e-5)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const r = new Ray3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 0, z: -1 });
      expect(r.isFinite()).toBe(true);
      expect(r.toString()).toBe("Ray3D(origin=(1, 2, 3), direction=(0, 0, -1))");

      expect(new Ray3D({ x: Number.NaN, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }).isFinite()).toBe(false);
      expect(
        new Ray3D({ x: 0, y: Number.POSITIVE_INFINITY, z: 0 }, { x: 1, y: 0, z: 0 }).isFinite(),
      ).toBe(false);
      expect(
        new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: Number.NEGATIVE_INFINITY }).isFinite(),
      ).toBe(false);
    });
  });
});
