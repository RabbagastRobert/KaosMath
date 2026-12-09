import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Segment3D } from "../../../src/geometry/3d/Segment3D.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Segment3D", () => {
  describe("construction and constants", () => {
    it("defaults to start (0, 0, 0) and end (0, 0, 0)", () => {
      const s = new Segment3D();
      expect(s.start).toEqual({ x: 0, y: 0, z: 0 });
      expect(s.end).toEqual({ x: 0, y: 0, z: 0 });
      expect(s.equals(Segment3D.ZERO)).toBe(true);
    });

    it("initializes with cloned start and end vectors", () => {
      const start = new Vec3(1, 2, 3);
      const end = new Vec3(4, 5, 6);
      const s = new Segment3D(start, end);
      expect(s.start).toEqual({ x: 1, y: 2, z: 3 });
      expect(s.end).toEqual({ x: 4, y: 5, z: 6 });

      start.set(99, 99, 99);
      end.set(99, 99, 99);
      expect(s.start).toEqual({ x: 1, y: 2, z: 3 });
      expect(s.end).toEqual({ x: 4, y: 5, z: 6 });

      const startOnly = new Segment3D({ x: 2, y: 3, z: 4 });
      expect(startOnly.start).toEqual({ x: 2, y: 3, z: 4 });
      expect(startOnly.end).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("provides deeply frozen ZERO and UNIT constants and STRIDE = 6", () => {
      expect(Segment3D.STRIDE).toBe(6);
      expect(Segment3D.EPSILON).toBeGreaterThan(0);

      expect(Segment3D.ZERO.start).toEqual({ x: 0, y: 0, z: 0 });
      expect(Segment3D.ZERO.end).toEqual({ x: 0, y: 0, z: 0 });
      expect(Object.isFrozen(Segment3D.ZERO)).toBe(true);
      expect(Object.isFrozen(Segment3D.ZERO.start)).toBe(true);
      expect(Object.isFrozen(Segment3D.ZERO.end)).toBe(true);

      expect(Segment3D.UNIT.start).toEqual({ x: 0, y: 0, z: 0 });
      expect(Segment3D.UNIT.end).toEqual({ x: 1, y: 0, z: 0 });
      expect(Object.isFrozen(Segment3D.UNIT)).toBe(true);
      expect(Object.isFrozen(Segment3D.UNIT.start)).toBe(true);
      expect(Object.isFrozen(Segment3D.UNIT.end)).toBe(true);
    });
  });

  describe("setters, zero, copying, and cloning", () => {
    it("supports set, setStart, setStartVec, setEnd, setEndVec, zero, copy, clone, and static from", () => {
      const s = new Segment3D();
      expect(s.set({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 })).toBe(s);
      expect(s.start).toEqual({ x: 1, y: 2, z: 3 });
      expect(s.end).toEqual({ x: 4, y: 5, z: 6 });

      expect(s.setStart(7, 8, 9)).toBe(s);
      expect(s.start).toEqual({ x: 7, y: 8, z: 9 });

      expect(s.setStartVec({ x: -1, y: -2, z: -3 })).toBe(s);
      expect(s.start).toEqual({ x: -1, y: -2, z: -3 });

      expect(s.setEnd(10, 11, 12)).toBe(s);
      expect(s.end).toEqual({ x: 10, y: 11, z: 12 });

      expect(s.setEndVec({ x: 3, y: 4, z: 5 })).toBe(s);
      expect(s.end).toEqual({ x: 3, y: 4, z: 5 });

      const cloned = s.clone();
      expect(cloned).not.toBe(s);
      expect(cloned.start).not.toBe(s.start);
      expect(cloned.end).not.toBe(s.end);
      expect(cloned.equals(s)).toBe(true);

      expect(s.zero()).toBe(s);
      expect(s.equals(Segment3D.ZERO)).toBe(true);

      expect(s.copy(cloned)).toBe(s);
      expect(s.equals(cloned)).toBe(true);

      const fromDefault = Segment3D.from(s);
      expect(fromDefault).not.toBe(s);
      expect(fromDefault.equals(s)).toBe(true);

      const out = new Segment3D();
      expect(Segment3D.from(s, out)).toBe(out);
      expect(out.equals(s)).toBe(true);
    });
  });

  describe("array and SoA serialization", () => {
    it("round-trips through toArray and fromArray with default and non-zero offsets", () => {
      const s = new Segment3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 6, z: 9 });
      expect(s.toArray()).toEqual([1, 2, 3, 4, 6, 9]);

      const buf = new Float32Array(10);
      expect(s.toArray(buf, 3)).toBe(buf);
      expect(buf[0]).toBe(0);
      expect(buf[9]).toBe(0);

      const loaded = new Segment3D();
      expect(loaded.fromArray(buf, 3)).toBe(loaded);
      expect(loaded.equals(s)).toBe(true);

      expect(Segment3D.fromArray(buf, 3).equals(s)).toBe(true);

      const out = new Segment3D();
      expect(Segment3D.fromArray([5, 6, 7, 8, 9, 10], 0, out)).toBe(out);
      expect(out.start).toEqual({ x: 5, y: 6, z: 7 });
      expect(out.end).toEqual({ x: 8, y: 9, z: 10 });
    });

    it("round-trips through toSoA and fromSoA at non-zero indices", () => {
      const sx = new Float64Array(4);
      const sy = new Float64Array(4);
      const sz = new Float64Array(4);
      const ex = new Float64Array(4);
      const ey = new Float64Array(4);
      const ez = new Float64Array(4);

      const s = new Segment3D({ x: -1, y: 2.5, z: 3 }, { x: 4, y: -5.5, z: 6 });
      expect(s.toSoA(sx, sy, sz, ex, ey, ez, 2)).toBe(s);
      expect(sx[0]).toBe(0);
      expect(sx[2]).toBe(-1);

      const loaded = new Segment3D();
      expect(loaded.fromSoA(sx, sy, sz, ex, ey, ez, 2)).toBe(loaded);
      expect(loaded.equals(s)).toBe(true);

      expect(Segment3D.fromSoA(sx, sy, sz, ex, ey, ez, 2).equals(s)).toBe(true);

      const out = new Segment3D();
      expect(Segment3D.fromSoA(sx, sy, sz, ex, ey, ez, 2, out)).toBe(out);
      expect(out.equals(s)).toBe(true);
    });
  });

  describe("metrics and derived geometry", () => {
    it("computes length, lengthSq, delta, getCenter, getDirection, and at (instance and static)", () => {
      const s = new Segment3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 6, z: 3 });

      expect(s.length()).toBe(5);
      expect(Segment3D.length(s)).toBe(5);
      expect(s.lengthSq()).toBe(25);
      expect(Segment3D.lengthSq(s)).toBe(25);

      const out = new Vec3();
      expect(s.delta()).toEqual({ x: 3, y: 4, z: 0 });
      expect(s.delta(out)).toBe(out);
      expect(out).toEqual({ x: 3, y: 4, z: 0 });
      expect(Segment3D.delta(s)).toEqual({ x: 3, y: 4, z: 0 });
      expect(Segment3D.delta(s, out)).toBe(out);

      expect(s.getCenter()).toEqual({ x: 2.5, y: 4, z: 3 });
      expect(s.getCenter(out)).toBe(out);
      expect(out).toEqual({ x: 2.5, y: 4, z: 3 });
      expect(Segment3D.getCenter(s)).toEqual({ x: 2.5, y: 4, z: 3 });

      expect(s.getDirection().approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);
      expect(s.getDirection(out)).toBe(out);
      expect(out.approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);
      expect(Segment3D.getDirection(s).approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);

      expect(s.at(0)).toEqual({ x: 1, y: 2, z: 3 });
      expect(s.at(0.5)).toEqual({ x: 2.5, y: 4, z: 3 });
      expect(s.at(1)).toEqual({ x: 4, y: 6, z: 3 });
      expect(s.at(2, out)).toBe(out);
      expect(out).toEqual({ x: 7, y: 10, z: 3 });
      expect(Segment3D.at(s, -1)).toEqual({ x: -2, y: -2, z: 3 });
    });

    it("handles zero-length segments cleanly", () => {
      const zero = new Segment3D({ x: 3, y: 4, z: 5 }, { x: 3, y: 4, z: 5 });
      expect(zero.length()).toBe(0);
      expect(zero.lengthSq()).toBe(0);
      expect(zero.delta()).toEqual({ x: 0, y: 0, z: 0 });
      expect(zero.getCenter()).toEqual({ x: 3, y: 4, z: 5 });
      expect(zero.getDirection()).toEqual({ x: 0, y: 0, z: 0 });
      expect(Segment3D.getDirection(zero)).toEqual({ x: 0, y: 0, z: 0 });
      expect(zero.at(0.5)).toEqual({ x: 3, y: 4, z: 5 });
    });
  });

  describe("transformations", () => {
    it("supports flip, translate, scale, and lerp (instance and static)", () => {
      const s = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 0, z: 0 });

      // flip
      const flippedStatic = Segment3D.flip(s);
      expect(flippedStatic.start).toEqual({ x: 4, y: 0, z: 0 });
      expect(flippedStatic.end).toEqual({ x: 0, y: 0, z: 0 });
      expect(s.start).toEqual({ x: 0, y: 0, z: 0 }); // non-mutating

      expect(s.flip()).toBe(s);
      expect(s.start).toEqual({ x: 4, y: 0, z: 0 });
      expect(s.end).toEqual({ x: 0, y: 0, z: 0 });
      s.flip();

      // translate
      const transOut = new Segment3D();
      expect(Segment3D.translate(s, { x: 1, y: 2, z: 3 }, transOut)).toBe(transOut);
      expect(transOut.start).toEqual({ x: 1, y: 2, z: 3 });
      expect(transOut.end).toEqual({ x: 5, y: 2, z: 3 });
      expect(Segment3D.translate(s, { x: 1, y: 2, z: 3 }).equals(transOut)).toBe(true);

      expect(s.translate({ x: 1, y: 2, z: 3 })).toBe(s);
      expect(s.equals(transOut)).toBe(true);

      // scale around midpoint (3, 2, 3)
      const scaledStatic = Segment3D.scale(s, 2);
      expect(scaledStatic.start).toEqual({ x: -1, y: 2, z: 3 });
      expect(scaledStatic.end).toEqual({ x: 7, y: 2, z: 3 });
      expect(scaledStatic.getCenter()).toEqual({ x: 3, y: 2, z: 3 });

      expect(s.scale(0.5)).toBe(s);
      expect(s.start).toEqual({ x: 2, y: 2, z: 3 });
      expect(s.end).toEqual({ x: 4, y: 2, z: 3 });
      expect(s.getCenter()).toEqual({ x: 3, y: 2, z: 3 });

      // scale by 0 collapses to midpoint
      expect(Segment3D.scale(s, 0).start).toEqual({ x: 3, y: 2, z: 3 });
      expect(Segment3D.scale(s, 0).end).toEqual({ x: 3, y: 2, z: 3 });

      // lerp
      const a = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 4, z: 6 });
      const b = new Segment3D({ x: 10, y: 20, z: 30 }, { x: 12, y: 24, z: 36 });
      const lerped = Segment3D.lerp(a, b, 0.5);
      expect(lerped.start).toEqual({ x: 5, y: 10, z: 15 });
      expect(lerped.end).toEqual({ x: 7, y: 14, z: 21 });

      // Static lerp with aliasing (out === a)
      const alias = a.clone();
      expect(Segment3D.lerp(alias, b, 0.5, alias)).toBe(alias);
      expect(alias.equals(lerped)).toBe(true);

      expect(a.lerp(b, 0.5)).toBe(a);
      expect(a.equals(lerped)).toBe(true);
    });

    it("transforms segments by Transform3D and Mat4", () => {
      const t = new Transform3D(
        { x: 1, y: 2, z: 3 },
        Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
        { x: 2, y: 3, z: 4 },
      );

      const s = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 0 });
      // start -> (1, 2, 3)
      // end (1, 1, 0) -> scale (2, 3, 0) -> rotY(90) (0, 3, -2) -> +pos (1, 5, 1)
      const expected = { start: { x: 1, y: 2, z: 3 }, end: { x: 1, y: 5, z: 1 } };

      const staticTr = Segment3D.transformByTransform3D(s, t);
      const outTr = new Segment3D();
      expect(Segment3D.transformByTransform3D(s, t, outTr)).toBe(outTr);
      expect(s.transformByTransform3D(t)).toBe(s);
      for (const res of [s, staticTr, outTr]) {
        expect(res.approxEquals(expected)).toBe(true);
      }

      const m = t.toMat4();
      const sMat = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 0 });
      const staticMat = Segment3D.transformByMat4(sMat, m);
      const outMat = new Segment3D();
      expect(Segment3D.transformByMat4(sMat, m, outMat)).toBe(outMat);
      expect(sMat.transformByMat4(m)).toBe(sMat);
      for (const res of [sMat, staticMat, outMat]) {
        expect(res.approxEquals(expected)).toBe(true);
      }

      // Reflection Mat4
      const refl = Mat4.fromScaling(-1, 1, 1);
      expect(Segment3D.transformByMat4(Segment3D.UNIT, refl).end).toEqual({ x: -1, y: 0, z: 0 });
    });
  });

  describe("spatial queries", () => {
    it("computes closestPointToPointParameter, closestPointToPoint, and distances", () => {
      const s = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 0, z: 0 });

      // Interior
      expect(s.closestPointToPointParameter({ x: 5, y: 3, z: 4 })).toBe(0.5);
      expect(Segment3D.closestPointToPointParameter(s, { x: 5, y: 3, z: 4 })).toBe(0.5);
      expect(s.closestPointToPoint({ x: 5, y: 3, z: 4 })).toEqual({ x: 5, y: 0, z: 0 });
      expect(s.distanceToPointSq({ x: 5, y: 3, z: 4 })).toBe(25);
      expect(s.distanceToPoint({ x: 5, y: 3, z: 4 })).toBe(5);
      expect(Segment3D.distanceToPointSq(s, { x: 5, y: 3, z: 4 })).toBe(25);
      expect(Segment3D.distanceToPoint(s, { x: 5, y: 3, z: 4 })).toBe(5);

      // Past end: clamped vs unclamped
      expect(s.closestPointToPointParameter({ x: 20, y: 0, z: 0 }, true)).toBe(1);
      expect(s.closestPointToPointParameter({ x: 20, y: 0, z: 0 }, false)).toBe(2);
      expect(Segment3D.closestPointToPointParameter(s, { x: 20, y: 0, z: 0 }, false)).toBe(2);
      expect(s.closestPointToPoint({ x: 20, y: 0, z: 0 }, true)).toEqual({ x: 10, y: 0, z: 0 });
      expect(s.closestPointToPoint({ x: 20, y: 0, z: 0 }, false)).toEqual({ x: 20, y: 0, z: 0 });

      const out = new Vec3();
      expect(Segment3D.closestPointToPoint(s, { x: -5, y: 3, z: 4 }, true, out)).toBe(out);
      expect(out).toEqual({ x: 0, y: 0, z: 0 });
      expect(Segment3D.closestPointToPoint(s, { x: -5, y: 3, z: 4 }, false)).toEqual({
        x: -5,
        y: 0,
        z: 0,
      });

      // Past start distance
      expect(s.distanceToPointSq({ x: -3, y: 4, z: 0 })).toBe(25);
      expect(s.distanceToPoint({ x: -3, y: 4, z: 0 })).toBe(5);

      // Zero-length segment
      const zero = new Segment3D({ x: 1, y: 2, z: 3 }, { x: 1, y: 2, z: 3 });
      expect(zero.closestPointToPointParameter({ x: 4, y: 6, z: 3 })).toBe(0);
      expect(Segment3D.closestPointToPointParameter(zero, { x: 4, y: 6, z: 3 })).toBe(0);
      expect(zero.closestPointToPoint({ x: 4, y: 6, z: 3 })).toEqual({ x: 1, y: 2, z: 3 });
      expect(zero.distanceToPoint({ x: 4, y: 6, z: 3 })).toBe(5);
    });

    it("computes getSupport and getBounds (instance and static)", () => {
      const s = new Segment3D({ x: 5, y: -2, z: 4 }, { x: -1, y: 6, z: 1 });
      const out = new Vec3();

      // Direction favoring start (+X)
      expect(s.getSupport({ x: 1, y: 0, z: 0 }, out)).toBe(out);
      expect(out).toEqual({ x: 5, y: -2, z: 4 });

      // Direction favoring end (+Y)
      expect(s.getSupport({ x: 0, y: 1, z: 0 })).toEqual({ x: -1, y: 6, z: 1 });
      expect(Segment3D.getSupport(s, { x: 0, y: 1, z: 0 })).toEqual({ x: -1, y: 6, z: 1 });

      // Tie / zero direction returns start
      expect(s.getSupport({ x: 0, y: 0, z: 0 })).toEqual({ x: 5, y: -2, z: 4 });

      // Bounds
      const bounds = s.getBounds();
      expect(bounds.min).toEqual({ x: -1, y: -2, z: 1 });
      expect(bounds.max).toEqual({ x: 5, y: 6, z: 4 });

      const outBox = new AABB3D();
      expect(Segment3D.getBounds(s, outBox)).toBe(outBox);
      expect(outBox.min).toEqual({ x: -1, y: -2, z: 1 });
      expect(outBox.max).toEqual({ x: 5, y: 6, z: 4 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals across all components", () => {
      const a = new Segment3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 });
      const b = new Segment3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 });
      expect(a.equals(b)).toBe(true);
      expect(Segment3D.equals(a, b)).toBe(true);

      const diffs: Segment3D[] = [
        new Segment3D({ x: 0, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }),
        new Segment3D({ x: 1, y: 0, z: 3 }, { x: 4, y: 5, z: 6 }),
        new Segment3D({ x: 1, y: 2, z: 0 }, { x: 4, y: 5, z: 6 }),
        new Segment3D({ x: 1, y: 2, z: 3 }, { x: 0, y: 5, z: 6 }),
        new Segment3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 0, z: 6 }),
        new Segment3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 0 }),
      ];
      for (const d of diffs) {
        expect(a.equals(d)).toBe(false);
        expect(Segment3D.equals(a, d)).toBe(false);
        expect(a.approxEquals(d)).toBe(false);
        expect(Segment3D.approxEquals(a, d)).toBe(false);
      }

      const near = new Segment3D({ x: 1 + 1e-4, y: 2, z: 3 }, { x: 4, y: 5 - 1e-4, z: 6 });
      expect(a.approxEquals(near, 1e-3)).toBe(true);
      expect(Segment3D.approxEquals(a, near, 1e-3)).toBe(true);
      expect(a.approxEquals(near, 1e-5)).toBe(false);
      expect(Segment3D.approxEquals(a, near, 1e-5)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const s = new Segment3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 });
      expect(s.isFinite()).toBe(true);
      expect(s.toString()).toBe("Segment3D(start=(1, 2, 3), end=(4, 5, 6))");

      expect(new Segment3D({ x: Number.NaN, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }).isFinite()).toBe(
        false,
      );
      expect(
        new Segment3D({ x: 0, y: 0, z: 0 }, { x: 0, y: Number.POSITIVE_INFINITY, z: 0 }).isFinite(),
      ).toBe(false);
    });
  });
});
