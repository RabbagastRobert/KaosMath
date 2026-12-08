import { describe, expect, it } from "vitest";

import { Line2D } from "../../../src/geometry/2d/Line2D.js";
import { Segment2D } from "../../../src/geometry/2d/Segment2D.js";
import { Mat3 } from "../../../src/matrix/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";
import { Vec2 } from "../../../src/vector/Vec2.js";

describe("Line2D", () => {
  describe("construction, constants, and Segment2D interop", () => {
    it("defaults to UNIT_X and provides deeply frozen constants", () => {
      const l = new Line2D();
      expect(l.equals(Line2D.UNIT_X)).toBe(true);
      expect(Object.isFrozen(Line2D.UNIT_X)).toBe(true);
      expect(Object.isFrozen(Line2D.UNIT_X.origin)).toBe(true);
      expect(Object.isFrozen(Line2D.UNIT_X.direction)).toBe(true);
      expect(Object.isFrozen(Line2D.UNIT_Y)).toBe(true);
    });

    it("clones input vectors and converts to/from Segment2D and points", () => {
      const o = new Vec2(1, 2);
      const d = new Vec2(3, 4);
      const l = new Line2D(o, d);
      o.set(9, 9);
      d.set(8, 8);
      expect(l.origin).toEqual({ x: 1, y: 2 });
      expect(l.direction).toEqual({ x: 3, y: 4 });

      const fromPts = Line2D.fromPoints({ x: 1, y: 1 }, { x: 4, y: 5 });
      expect(fromPts.origin).toEqual({ x: 1, y: 1 });
      expect(fromPts.direction.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);

      const seg = new Segment2D({ x: 2, y: 3 }, { x: 5, y: 7 });
      const fromSeg = Line2D.fromSegment(seg);
      expect(fromSeg.origin).toEqual({ x: 2, y: 3 });
      expect(fromSeg.direction.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);

      const extracted = fromSeg.toSegment(-5, 5);
      expect(
        extracted.approxEquals({
          start: { x: -1, y: -1 },
          end: { x: 5, y: 7 },
        }),
      ).toBe(true);
      expect(Line2D.toSegment(fromSeg, 0, 5).approxEquals(seg)).toBe(true);
    });
  });

  describe("buffer interop, transformations, and spatial queries", () => {
    it("supports setters, copy, clone, and array/SoA interop", () => {
      const l = new Line2D();
      expect(l.set({ x: 1, y: 2 }, { x: 3, y: 4 })).toBe(l);
      expect(l.setOrigin(5, 6)).toBe(l);
      expect(l.setDirection(7, 8)).toBe(l);
      expect(l.setOriginVec({ x: 1, y: 2 })).toBe(l);
      expect(l.setDirectionVec({ x: 3, y: 4 })).toBe(l);

      const c = l.clone();
      expect(c).not.toBe(l);
      expect(c.equals(l)).toBe(true);

      const buf = new Float32Array(6);
      expect(l.toArray()).toEqual([1, 2, 3, 4]);
      expect(l.toArray(buf, 1)).toBe(buf);
      expect(Line2D.fromArray(buf, 1).equals(l)).toBe(true);

      const ox = new Float32Array(2);
      const oy = new Float32Array(2);
      const dx = new Float32Array(2);
      const dy = new Float32Array(2);
      l.toSoA(ox, oy, dx, dy, 1);
      expect(Line2D.fromSoA(ox, oy, dx, dy, 1).equals(l)).toBe(true);
    });

    it("supports normalize, flip, recast, translate, transform, and normal", () => {
      const l = new Line2D({ x: 0, y: 0 }, { x: 3, y: 4 });
      expect(l.getNormal().approxEquals({ x: -0.8, y: 0.6 })).toBe(true);

      l.normalize();
      expect(l.direction.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);
      expect(l.at(-5).approxEquals({ x: -3, y: -4 })).toBe(true);

      l.recast(5);
      expect(l.origin.approxEquals({ x: 3, y: 4 })).toBe(true);

      l.flip();
      expect(l.direction.approxEquals({ x: -0.6, y: -0.8 })).toBe(true);

      const t = new Transform2D({ x: 2, y: 3 }, Math.PI / 2, { x: 2, y: 2 });
      const tr = Line2D.transformByTransform2D(Line2D.UNIT_X, t);
      expect(tr.origin.approxEquals({ x: 2, y: 3 })).toBe(true);
      expect(tr.direction.approxEquals({ x: 0, y: 1 })).toBe(true);

      const m = Mat3.fromTranslation(4, 5);
      expect(Line2D.transformByMat3(Line2D.UNIT_X, m).origin).toEqual({ x: 4, y: 5 });
    });

    it("computes unclamped closestPoint, distanceToPoint, and signedDistanceToPoint", () => {
      const l = new Line2D({ x: 0, y: 0 }, { x: 1, y: 0 });
      expect(l.closestPointToPointParameter({ x: -5, y: 3 })).toBe(-5);
      expect(l.closestPointToPoint({ x: -5, y: 3 })).toEqual({ x: -5, y: 0 });
      expect(l.distanceToPoint({ x: -5, y: 3 })).toBe(3);
      expect(l.distanceToPointSq({ x: -5, y: -4 })).toBe(16);
      expect(l.signedDistanceToPoint({ x: 2, y: 3 })).toBe(3);
      expect(l.signedDistanceToPoint({ x: 2, y: -3 })).toBe(-3);
      expect(l.isFinite()).toBe(true);
      expect(l.toString()).toContain("Line2D(");
    });
  });
});
