import { describe, expect, it } from "vitest";

import { Line3D } from "../../../src/geometry/3d/Line3D.js";
import { Segment3D } from "../../../src/geometry/3d/Segment3D.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Line3D", () => {
  describe("construction and constants", () => {
    it("defaults to origin (0, 0, 0) and direction (1, 0, 0)", () => {
      const l = new Line3D();
      expect(l.origin).toEqual({ x: 0, y: 0, z: 0 });
      expect(l.direction).toEqual({ x: 1, y: 0, z: 0 });
      expect(l.equals(Line3D.UNIT_X)).toBe(true);
    });

    it("initializes with cloned origin and direction vectors", () => {
      const origin = new Vec3(1, 2, 3);
      const direction = new Vec3(0, 1, 0);
      const l = new Line3D(origin, direction);
      expect(l.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(l.direction).toEqual({ x: 0, y: 1, z: 0 });

      origin.set(99, 99, 99);
      direction.set(99, 99, 99);
      expect(l.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(l.direction).toEqual({ x: 0, y: 1, z: 0 });

      const originOnly = new Line3D({ x: 4, y: 5, z: 6 });
      expect(originOnly.origin).toEqual({ x: 4, y: 5, z: 6 });
      expect(originOnly.direction).toEqual({ x: 1, y: 0, z: 0 });
    });

    it("provides deeply frozen UNIT_X/Y/Z constants and STRIDE = 6", () => {
      expect(Line3D.STRIDE).toBe(6);
      expect(Line3D.EPSILON).toBeGreaterThan(0);

      for (const [constant, dir] of [
        [Line3D.UNIT_X, { x: 1, y: 0, z: 0 }],
        [Line3D.UNIT_Y, { x: 0, y: 1, z: 0 }],
        [Line3D.UNIT_Z, { x: 0, y: 0, z: 1 }],
      ] as const) {
        expect(constant.origin).toEqual({ x: 0, y: 0, z: 0 });
        expect(constant.direction).toEqual(dir);
        expect(Object.isFrozen(constant)).toBe(true);
        expect(Object.isFrozen(constant.origin)).toBe(true);
        expect(Object.isFrozen(constant.direction)).toBe(true);
      }
    });
  });

  describe("setters, copying, cloning, fromPoints, and Segment3D interop", () => {
    it("supports set, setOrigin, setOriginVec, setDirection, setDirectionVec, copy, clone, and static from", () => {
      const l = new Line3D();
      expect(l.set({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 })).toBe(l);
      expect(l.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(l.direction).toEqual({ x: 4, y: 5, z: 6 });

      expect(l.setOrigin(7, 8, 9)).toBe(l);
      expect(l.origin).toEqual({ x: 7, y: 8, z: 9 });

      expect(l.setOriginVec({ x: -1, y: -2, z: -3 })).toBe(l);
      expect(l.origin).toEqual({ x: -1, y: -2, z: -3 });

      expect(l.setDirection(0, 3, 4)).toBe(l);
      expect(l.direction).toEqual({ x: 0, y: 3, z: 4 });

      expect(l.setDirectionVec({ x: 0, y: 0, z: 1 })).toBe(l);
      expect(l.direction).toEqual({ x: 0, y: 0, z: 1 });

      const cloned = l.clone();
      expect(cloned).not.toBe(l);
      expect(cloned.origin).not.toBe(l.origin);
      expect(cloned.direction).not.toBe(l.direction);
      expect(cloned.equals(l)).toBe(true);

      const other = new Line3D();
      expect(other.copy(l)).toBe(other);
      expect(other.equals(l)).toBe(true);

      const fromDefault = Line3D.from(l);
      expect(fromDefault).not.toBe(l);
      expect(fromDefault.equals(l)).toBe(true);

      const out = new Line3D();
      expect(Line3D.from(l, out)).toBe(out);
      expect(out.equals(l)).toBe(true);
    });

    it("supports fromPoints including coincident points", () => {
      const l = new Line3D();
      expect(l.fromPoints({ x: 1, y: 2, z: 3 }, { x: 1, y: 5, z: 7 })).toBe(l);
      expect(l.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(l.direction.approxEquals({ x: 0, y: 0.6, z: 0.8 })).toBe(true);

      l.fromPoints({ x: 2, y: 3, z: 4 }, { x: 2, y: 3, z: 4 });
      expect(l.origin).toEqual({ x: 2, y: 3, z: 4 });
      expect(l.direction).toEqual({ x: 0, y: 0, z: 0 });

      const staticLine = Line3D.fromPoints({ x: 0, y: 0, z: 0 }, { x: 3, y: 4, z: 0 });
      expect(staticLine.direction.approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);

      const out = new Line3D();
      expect(Line3D.fromPoints({ x: 5, y: 5, z: 5 }, { x: 5, y: 5, z: 5 }, out)).toBe(out);
      expect(out.direction).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("converts to and from Segment3D", () => {
      const seg = new Segment3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 6, z: 3 });
      const fromSeg = Line3D.fromSegment(seg);
      expect(fromSeg.origin).toEqual({ x: 1, y: 2, z: 3 });
      expect(fromSeg.direction.approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);

      const instFromSeg = new Line3D();
      expect(instFromSeg.fromSegment(seg)).toBe(instFromSeg);
      expect(instFromSeg.equals(fromSeg)).toBe(true);

      // Default toSegment (t0=0, t1=1)
      const defaultSeg = fromSeg.toSegment();
      expect(defaultSeg.start).toEqual({ x: 1, y: 2, z: 3 });
      expect(defaultSeg.end.approxEquals({ x: 1.6, y: 2.8, z: 3 })).toBe(true);

      // Custom t0, t1 and explicit out
      const outSeg = new Segment3D();
      expect(fromSeg.toSegment(0, 5, outSeg)).toBe(outSeg);
      expect(outSeg.approxEquals(seg)).toBe(true);

      expect(
        Line3D.toSegment(fromSeg, -5, 0).approxEquals({
          start: { x: -2, y: -2, z: 3 },
          end: { x: 1, y: 2, z: 3 },
        }),
      ).toBe(true);
      expect(Line3D.toSegment(Line3D.UNIT_X).equals(Segment3D.UNIT)).toBe(true);

      // Zero-length segment -> zero direction
      const zeroLine = Line3D.fromSegment(
        new Segment3D({ x: 3, y: 4, z: 5 }, { x: 3, y: 4, z: 5 }),
      );
      expect(zeroLine.origin).toEqual({ x: 3, y: 4, z: 5 });
      expect(zeroLine.direction).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("array and SoA serialization", () => {
    it("round-trips through toArray and fromArray with default and non-zero offsets", () => {
      const l = new Line3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 0.6, z: 0.8 });
      expect(l.toArray()).toEqual([1, 2, 3, 0, 0.6, 0.8]);

      const buf = new Float32Array(10);
      expect(l.toArray(buf, 2)).toBe(buf);
      expect(buf[0]).toBe(0);
      expect(buf[8]).toBe(0);

      const loaded = new Line3D();
      expect(loaded.fromArray(buf, 2)).toBe(loaded);
      expect(loaded.approxEquals(l, 1e-6)).toBe(true);

      expect(Line3D.fromArray(buf, 2).approxEquals(l, 1e-6)).toBe(true);

      const out = new Line3D();
      expect(Line3D.fromArray([5, 6, 7, 0, 1, 0], 0, out)).toBe(out);
      expect(out.origin).toEqual({ x: 5, y: 6, z: 7 });
      expect(out.direction).toEqual({ x: 0, y: 1, z: 0 });
    });

    it("round-trips through toSoA and fromSoA at non-zero indices", () => {
      const ox = new Float64Array(4);
      const oy = new Float64Array(4);
      const oz = new Float64Array(4);
      const dx = new Float64Array(4);
      const dy = new Float64Array(4);
      const dz = new Float64Array(4);

      const l = new Line3D({ x: -2, y: 3.5, z: 4 }, { x: 0.6, y: -0.8, z: 0 });
      expect(l.toSoA(ox, oy, oz, dx, dy, dz, 3)).toBe(l);
      expect(ox[0]).toBe(0);
      expect(ox[3]).toBe(-2);

      const loaded = new Line3D();
      expect(loaded.fromSoA(ox, oy, oz, dx, dy, dz, 3)).toBe(loaded);
      expect(loaded.equals(l)).toBe(true);

      expect(Line3D.fromSoA(ox, oy, oz, dx, dy, dz, 3).equals(l)).toBe(true);

      const out = new Line3D();
      expect(Line3D.fromSoA(ox, oy, oz, dx, dy, dz, 3, out)).toBe(out);
      expect(out.equals(l)).toBe(true);
    });
  });

  describe("transformations", () => {
    it("supports normalize, flip, recast, and translate (instance and static)", () => {
      const l = new Line3D({ x: 1, y: 2, z: 3 }, { x: 3, y: 4, z: 0 });

      // normalize
      const normStatic = Line3D.normalize(l);
      expect(normStatic.direction.approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);
      expect(l.direction).toEqual({ x: 3, y: 4, z: 0 }); // non-mutating
      expect(l.normalize()).toBe(l);
      expect(l.direction.approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);

      // Zero-length normalize is a no-op
      const zero = new Line3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 0, z: 0 });
      expect(zero.normalize().direction).toEqual({ x: 0, y: 0, z: 0 });

      // flip (also check no -0 on zero components)
      const flipStatic = Line3D.flip(Line3D.UNIT_X);
      expect(flipStatic.direction).toEqual({ x: -1, y: 0, z: 0 });
      expect(Object.is(flipStatic.direction.y, 0)).toBe(true);

      const flipOut = new Line3D();
      expect(Line3D.flip(l, flipOut)).toBe(flipOut);
      expect(flipOut.direction.approxEquals({ x: -0.6, y: -0.8, z: 0 })).toBe(true);
      expect(l.flip()).toBe(l);
      expect(l.direction.approxEquals({ x: -0.6, y: -0.8, z: 0 })).toBe(true);

      // recast
      const recastStatic = Line3D.recast(Line3D.UNIT_X, -3);
      expect(recastStatic.origin).toEqual({ x: -3, y: 0, z: 0 });
      expect(l.recast(5)).toBe(l);
      expect(l.origin.approxEquals({ x: -2, y: -2, z: 3 })).toBe(true);

      // translate
      const transStatic = Line3D.translate(Line3D.UNIT_Y, { x: 2, y: 3, z: 4 });
      expect(transStatic.origin).toEqual({ x: 2, y: 3, z: 4 });
      expect(transStatic.direction).toEqual({ x: 0, y: 1, z: 0 });
      expect(l.translate({ x: 2, y: 2, z: -3 })).toBe(l);
      expect(l.origin.approxEquals({ x: 0, y: 0, z: 0 })).toBe(true);
    });

    it("transforms lines by Transform3D and Mat4 (including non-uniform scale and rotation)", () => {
      const t = new Transform3D(
        { x: 1, y: 2, z: 3 },
        Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
        { x: 2, y: 3, z: 4 },
      );

      const l = new Line3D({ x: 1, y: 0, z: 0 }, { x: 1, y: 1, z: 0 });
      const expectedOrigin = { x: 1, y: 2, z: 1 };
      const expectedDir = new Vec3(0, 3, -2).normalize();

      const staticTr = Line3D.transformByTransform3D(l, t);
      const outTr = new Line3D();
      expect(Line3D.transformByTransform3D(l, t, outTr)).toBe(outTr);
      expect(l.transformByTransform3D(t)).toBe(l);
      for (const res of [l, staticTr, outTr]) {
        expect(res.origin.approxEquals(expectedOrigin)).toBe(true);
        expect(res.direction.approxEquals(expectedDir)).toBe(true);
      }

      const m = t.toMat4();
      const lMat = new Line3D({ x: 1, y: 0, z: 0 }, { x: 1, y: 1, z: 0 });
      const staticMat = Line3D.transformByMat4(lMat, m);
      const outMat = new Line3D();
      expect(Line3D.transformByMat4(lMat, m, outMat)).toBe(outMat);
      expect(lMat.transformByMat4(m)).toBe(lMat);
      for (const res of [lMat, staticMat, outMat]) {
        expect(res.origin.approxEquals(expectedOrigin)).toBe(true);
        expect(res.direction.approxEquals(expectedDir)).toBe(true);
      }
    });
  });

  describe("spatial queries", () => {
    it("evaluates at(t) for positive, zero, and negative t (instance and static)", () => {
      const l = new Line3D({ x: 1, y: 2, z: 3 }, { x: 2, y: -1, z: 0.5 });
      expect(l.at(0)).toEqual({ x: 1, y: 2, z: 3 });
      expect(l.at(2)).toEqual({ x: 5, y: 0, z: 4 });
      expect(l.at(-2)).toEqual({ x: -3, y: 4, z: 2 });

      const out = new Vec3();
      expect(Line3D.at(l, -4, out)).toBe(out);
      expect(out).toEqual({ x: -7, y: 6, z: 1 });
      expect(Line3D.at(l, 2)).toEqual({ x: 5, y: 0, z: 4 });
    });

    it("computes unclamped closestPointToPointParameter, closestPointToPoint, and distances", () => {
      // Non-unit direction (2, 0, 0)
      const l = new Line3D({ x: 1, y: 0, z: 0 }, { x: 2, y: 0, z: 0 });

      // Negative t (unclamped!)
      expect(l.closestPointToPointParameter({ x: -5, y: 3, z: 4 })).toBe(-3);
      expect(Line3D.closestPointToPointParameter(l, { x: -5, y: 3, z: 4 })).toBe(-3);
      expect(l.closestPointToPoint({ x: -5, y: 3, z: 4 })).toEqual({ x: -5, y: 0, z: 0 });
      expect(l.distanceToPointSq({ x: -5, y: 3, z: 4 })).toBe(25);
      expect(l.distanceToPoint({ x: -5, y: 3, z: 4 })).toBe(5);
      expect(Line3D.distanceToPointSq(l, { x: -5, y: 3, z: 4 })).toBe(25);
      expect(Line3D.distanceToPoint(l, { x: -5, y: 3, z: 4 })).toBe(5);

      // Positive t with explicit out
      const out = new Vec3();
      expect(Line3D.closestPointToPoint(l, { x: 7, y: 0, z: 0 }, out)).toBe(out);
      expect(out).toEqual({ x: 7, y: 0, z: 0 });
      expect(l.distanceToPoint({ x: 7, y: 0, z: 0 })).toBe(0);

      // Zero-length direction -> parameter is 0, closest point is origin
      const zero = new Line3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 0, z: 0 });
      expect(zero.closestPointToPointParameter({ x: 4, y: 6, z: 3 })).toBe(0);
      expect(zero.closestPointToPoint({ x: 4, y: 6, z: 3 })).toEqual({ x: 1, y: 2, z: 3 });
      expect(zero.distanceToPoint({ x: 4, y: 6, z: 3 })).toBe(5);
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals across all components", () => {
      const a = new Line3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 1, z: 0 });
      const b = new Line3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 1, z: 0 });
      expect(a.equals(b)).toBe(true);
      expect(Line3D.equals(a, b)).toBe(true);

      const diffs: Line3D[] = [
        new Line3D({ x: 2, y: 2, z: 3 }, { x: 0, y: 1, z: 0 }),
        new Line3D({ x: 1, y: 3, z: 3 }, { x: 0, y: 1, z: 0 }),
        new Line3D({ x: 1, y: 2, z: 4 }, { x: 0, y: 1, z: 0 }),
        new Line3D({ x: 1, y: 2, z: 3 }, { x: 1, y: 1, z: 0 }),
        new Line3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 2, z: 0 }),
        new Line3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 1, z: 1 }),
      ];
      for (const d of diffs) {
        expect(a.equals(d)).toBe(false);
        expect(Line3D.equals(a, d)).toBe(false);
        expect(a.approxEquals(d)).toBe(false);
        expect(Line3D.approxEquals(a, d)).toBe(false);
      }

      const near = new Line3D({ x: 1 + 1e-4, y: 2, z: 3 }, { x: 0, y: 1 - 1e-4, z: 0 });
      expect(a.approxEquals(near, 1e-3)).toBe(true);
      expect(Line3D.approxEquals(a, near, 1e-3)).toBe(true);
      expect(a.approxEquals(near, 1e-5)).toBe(false);
      expect(Line3D.approxEquals(a, near, 1e-5)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const l = new Line3D({ x: 1, y: 2, z: 3 }, { x: 1, y: 0, z: 0 });
      expect(l.isFinite()).toBe(true);
      expect(l.toString()).toBe("Line3D(origin=(1, 2, 3), direction=(1, 0, 0))");

      expect(new Line3D({ x: Number.NaN, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }).isFinite()).toBe(
        false,
      );
      expect(
        new Line3D({ x: 0, y: 0, z: 0 }, { x: 0, y: Number.NEGATIVE_INFINITY, z: 0 }).isFinite(),
      ).toBe(false);
    });
  });
});
