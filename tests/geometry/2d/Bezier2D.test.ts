import { describe, expect, it } from "vitest";

import { Bezier2D } from "../../../src/geometry/2d/Bezier2D.js";
import { Box2D } from "../../../src/geometry/2d/Box2D.js";
import { Mat3 } from "../../../src/matrix/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";
import { Vec2 } from "../../../src/vector/Vec2.js";

describe("Bezier2D", () => {
  describe("construction and constants", () => {
    it("defaults all control points to (0, 0)", () => {
      const b = new Bezier2D();
      expect(b.p0).toEqual({ x: 0, y: 0 });
      expect(b.p1).toEqual({ x: 0, y: 0 });
      expect(b.p2).toEqual({ x: 0, y: 0 });
      expect(b.p3).toEqual({ x: 0, y: 0 });
    });

    it("clones input vectors", () => {
      const p0 = new Vec2(0, 0);
      const p1 = new Vec2(1, 2);
      const p2 = new Vec2(3, 4);
      const p3 = new Vec2(5, 6);
      const b = new Bezier2D(p0, p1, p2, p3);
      p0.set(9, 9);
      p1.set(9, 9);
      p2.set(9, 9);
      p3.set(9, 9);
      expect(b.p0).toEqual({ x: 0, y: 0 });
      expect(b.p1).toEqual({ x: 1, y: 2 });
      expect(b.p2).toEqual({ x: 3, y: 4 });
      expect(b.p3).toEqual({ x: 5, y: 6 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(Object.isFrozen(Bezier2D.ZERO)).toBe(true);
      expect(Object.isFrozen(Bezier2D.ZERO.p0)).toBe(true);
      expect(Object.isFrozen(Bezier2D.ZERO.p1)).toBe(true);
      expect(Object.isFrozen(Bezier2D.ZERO.p2)).toBe(true);
      expect(Object.isFrozen(Bezier2D.ZERO.p3)).toBe(true);
      expect(Bezier2D.ZERO.p0).toEqual({ x: 0, y: 0 });

      expect(Object.isFrozen(Bezier2D.UNIT)).toBe(true);
      expect(Object.isFrozen(Bezier2D.UNIT.p0)).toBe(true);
      expect(Object.isFrozen(Bezier2D.UNIT.p3)).toBe(true);
      expect(Bezier2D.at(Bezier2D.UNIT, 0.5).approxEquals({ x: 0.5, y: 0 })).toBe(true);
      expect(Bezier2D.length(Bezier2D.UNIT)).toBeCloseTo(1, 6);
    });
  });

  describe("assignment, degree elevation, cloning, and buffer interop", () => {
    it("supports setters, zero, copy, clone, and array/SoA interop", () => {
      const b = new Bezier2D();
      expect(b.set({ x: 1, y: 2 }, { x: 3, y: 4 }, { x: 5, y: 6 }, { x: 7, y: 8 })).toBe(b);
      expect(b.setP0(10, 20)).toBe(b);
      expect(b.setP1(30, 40)).toBe(b);
      expect(b.setP2(50, 60)).toBe(b);
      expect(b.setP3(70, 80)).toBe(b);
      expect(b.setP0Vec({ x: 1, y: 2 })).toBe(b);
      expect(b.setP1Vec({ x: 3, y: 4 })).toBe(b);
      expect(b.setP2Vec({ x: 5, y: 6 })).toBe(b);
      expect(b.setP3Vec({ x: 7, y: 8 })).toBe(b);

      const c = b.clone();
      expect(c).not.toBe(b);
      expect(c.equals(b)).toBe(true);

      const buf = new Float32Array(10);
      expect(b.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8]);
      expect(b.toArray(buf, 1)).toBe(buf);
      expect(Bezier2D.fromArray(buf, 1).equals(b)).toBe(true);

      const p0x = new Float32Array(2);
      const p0y = new Float32Array(2);
      const p1x = new Float32Array(2);
      const p1y = new Float32Array(2);
      const p2x = new Float32Array(2);
      const p2y = new Float32Array(2);
      const p3x = new Float32Array(2);
      const p3y = new Float32Array(2);
      b.toSoA(p0x, p0y, p1x, p1y, p2x, p2y, p3x, p3y, 1);
      expect(Bezier2D.fromSoA(p0x, p0y, p1x, p1y, p2x, p2y, p3x, p3y, 1).equals(b)).toBe(true);

      expect(b.zero().equals(Bezier2D.ZERO)).toBe(true);
      expect(b.copy(c).equals(c)).toBe(true);
      expect(Bezier2D.from(c).equals(c)).toBe(true);
    });

    it("creates exact cubic curves from lines and quadratics", () => {
      const line = Bezier2D.fromLine({ x: 1, y: 2 }, { x: 4, y: 8 });
      expect(line.at(0).approxEquals({ x: 1, y: 2 })).toBe(true);
      expect(line.at(0.25).approxEquals({ x: 1.75, y: 3.5 })).toBe(true);
      expect(line.at(0.5).approxEquals({ x: 2.5, y: 5 })).toBe(true);
      expect(line.at(1).approxEquals({ x: 4, y: 8 })).toBe(true);

      // Quadratic (0,0), (2,4), (4,0): Q(t) = (4t, 8t(1-t))
      const quad = Bezier2D.fromQuadratic({ x: 0, y: 0 }, { x: 2, y: 4 }, { x: 4, y: 0 });
      for (const t of [0, 0.2, 0.5, 0.75, 1]) {
        const expected = { x: 4 * t, y: 8 * t * (1 - t) };
        expect(quad.at(t).approxEquals(expected, 1e-6)).toBe(true);
      }
    });
  });

  describe("evaluation, derivatives, tangent, normal, and curvature", () => {
    it("evaluates position, derivatives, tangent, normal, and curvature accurately", () => {
      // Quadratic parabola y = 2x(1-x) -> Q0=(0,0), Q1=(0.5, 1), Q2=(1,0)
      // At t=0.5: pos=(0.5, 0.5), B'(0.5)=(1, 0), B''(0.5)=(0, -4)
      const b = Bezier2D.fromQuadratic({ x: 0, y: 0 }, { x: 0.5, y: 1 }, { x: 1, y: 0 });
      expect(b.at(0.5).approxEquals({ x: 0.5, y: 0.5 })).toBe(true);
      expect(b.derivative(0.5).approxEquals({ x: 1, y: 0 })).toBe(true);
      expect(b.secondDerivative(0.5).approxEquals({ x: 0, y: -4 })).toBe(true);
      expect(b.getTangent(0.5).approxEquals({ x: 1, y: 0 })).toBe(true);
      expect(b.getNormal(0.5).approxEquals({ x: 0, y: 1 })).toBe(true);
      // Curvature k = (1 * -4 - 0) / 1^3 = -4
      expect(b.curvature(0.5)).toBeCloseTo(-4, 6);
    });

    it("handles degenerate tangents gracefully", () => {
      // Zero velocity at t=0 (p0 == p1)
      const b = new Bezier2D({ x: 0, y: 0 }, { x: 0, y: 0 }, { x: 1, y: 0 }, { x: 2, y: 0 });
      expect(b.getTangent(0).approxEquals({ x: 1, y: 0 })).toBe(true);
      expect(b.getNormal(0).approxEquals({ x: 0, y: 1 })).toBe(true);

      // Completely degenerate point
      const deg = new Bezier2D({ x: 3, y: 4 }, { x: 3, y: 4 }, { x: 3, y: 4 }, { x: 3, y: 4 });
      expect(deg.getTangent(0.5)).toEqual({ x: 0, y: 0 });
      expect(deg.getNormal(0.5)).toEqual({ x: 0, y: 0 });
      expect(deg.curvature(0.5)).toBe(0);
    });
  });

  describe("arc length, bounds, subdivision, and sampling", () => {
    it("computes accurate arc length and arc-length parameterization", () => {
      const line = Bezier2D.fromLine({ x: 1, y: 2 }, { x: 4, y: 6 });
      expect(line.length()).toBeCloseTo(5, 6);
      expect(line.arcLengthToParameter(0)).toBe(0);
      expect(line.arcLengthToParameter(2.5)).toBeCloseTo(0.5, 6);
      expect(line.arcLengthToParameter(10)).toBe(1);
      expect(line.atArcLength(2.5).approxEquals({ x: 2.5, y: 4 }, 1e-5)).toBe(true);

      // Standard cubic approximation of quarter unit circle: k = 4*(sqrt(2)-1)/3
      const k = (4 * (Math.SQRT2 - 1)) / 3;
      const quarterCircle = new Bezier2D(
        { x: 1, y: 0 },
        { x: 1, y: k },
        { x: k, y: 1 },
        { x: 0, y: 1 },
      );
      expect(quarterCircle.length()).toBeCloseTo(Math.PI * 0.5, 3);

      // Mid-arc-length point on symmetric quarter circle is at 45 degrees
      const midArc = quarterCircle.atArcLength(quarterCircle.length() * 0.5);
      expect(midArc.approxEquals({ x: Math.SQRT1_2, y: Math.SQRT1_2 }, 1e-3)).toBe(true);
    });

    it("computes exact tight bounds and control bounds", () => {
      // Arch with control points at y=4, peak of curve at y=3 (for cubic (0,0),(0,4),(4,4),(4,0) -> at t=0.5, y=3)
      const arch = new Bezier2D({ x: 0, y: 0 }, { x: 0, y: 4 }, { x: 4, y: 4 }, { x: 4, y: 0 });
      const tight = arch.getBounds(new Box2D());
      expect(tight.min.approxEquals({ x: 0, y: 0 })).toBe(true);
      expect(tight.max.approxEquals({ x: 4, y: 3 })).toBe(true);

      const ctrl = arch.getControlBounds(new Box2D());
      expect(ctrl.equals({ min: { x: 0, y: 0 }, max: { x: 4, y: 4 } })).toBe(true);

      // S-curve that overshoots endpoints horizontally
      const scurve = new Bezier2D({ x: 0, y: 0 }, { x: -3, y: 2 }, { x: 5, y: 4 }, { x: 2, y: 6 });
      const sBounds = scurve.getBounds();
      for (let i = 0; i <= 100; i++) {
        const pt = scurve.at(i / 100);
        expect(pt.x).toBeGreaterThanOrEqual(sBounds.min.x - 1e-6);
        expect(pt.x).toBeLessThanOrEqual(sBounds.max.x + 1e-6);
        expect(pt.y).toBeGreaterThanOrEqual(sBounds.min.y - 1e-6);
        expect(pt.y).toBeLessThanOrEqual(sBounds.max.y + 1e-6);
      }
    });

    it("splits and extracts sub-curves accurately (including aliasing)", () => {
      const b = new Bezier2D({ x: 0, y: 0 }, { x: 1, y: 4 }, { x: 3, y: -2 }, { x: 5, y: 1 });
      const [left, right] = b.split(0.35);

      for (const u of [0, 0.25, 0.5, 0.75, 1]) {
        expect(left.at(u).approxEquals(b.at(u * 0.35), 1e-6)).toBe(true);
        expect(right.at(u).approxEquals(b.at(0.35 + u * 0.65), 1e-6)).toBe(true);
      }
      expect(left.length() + right.length()).toBeCloseTo(b.length(), 5);

      // Aliasing leftOut === b
      const aliased = b.clone();
      const rightAlias = new Bezier2D();
      aliased.split(0.35, aliased, rightAlias);
      expect(aliased.approxEquals(left)).toBe(true);
      expect(rightAlias.approxEquals(right)).toBe(true);

      // Sub-curve over [0.2, 0.8]
      const sub = b.subCurve(0.2, 0.8);
      for (const u of [0, 0.5, 1]) {
        expect(sub.at(u).approxEquals(b.at(0.2 + u * 0.6), 1e-6)).toBe(true);
      }

      // Degenerate sub-curve when t0 === t1
      const pointSub = b.subCurve(0.5, 0.5);
      const mid = b.at(0.5);
      expect(pointSub.p0.approxEquals(mid)).toBe(true);
      expect(pointSub.p3.approxEquals(mid)).toBe(true);
    });

    it("samples uniformly by parameter and by arc length", () => {
      // Non-uniformly parameterized line: control points clustered near start
      const b = new Bezier2D({ x: 0, y: 0 }, { x: 0.1, y: 0 }, { x: 0.2, y: 0 }, { x: 10, y: 0 });
      const paramPts = b.sample(4);
      expect(paramPts).toHaveLength(5);
      expect(paramPts[0]).toEqual({ x: 0, y: 0 });
      expect(paramPts[4]).toEqual({ x: 10, y: 0 });

      const arcPts = b.sampleByArcLength(4);
      expect(arcPts).toHaveLength(5);
      for (let i = 0; i <= 4; i++) {
        expect(arcPts[i].approxEquals({ x: i * 2.5, y: 0 }, 1e-4)).toBe(true);
      }

      expect(b.sample(0)).toHaveLength(1);
      expect(b.sampleByArcLength(0)).toHaveLength(1);
    });
  });

  describe("transformations and spatial queries", () => {
    it("supports flip, translate, scale, transformByTransform2D, transformByMat3, and lerp", () => {
      const b = new Bezier2D({ x: 0, y: 0 }, { x: 1, y: 2 }, { x: 3, y: 2 }, { x: 4, y: 0 });
      const flipped = Bezier2D.flip(b);
      expect(flipped.at(0.25).approxEquals(b.at(0.75), 1e-6)).toBe(true);

      const translated = Bezier2D.translate(b, { x: 5, y: -3 });
      expect(translated.at(0.5).approxEquals({ x: 7, y: -1.5 }, 1e-6)).toBe(true);

      const scaled = Bezier2D.scale(Bezier2D.UNIT, 2);
      expect(scaled.p0.approxEquals({ x: -0.5, y: 0 })).toBe(true);
      expect(scaled.p3.approxEquals({ x: 1.5, y: 0 })).toBe(true);

      const t = new Transform2D({ x: 10, y: 0 }, Math.PI / 2, { x: 1, y: 1 });
      const transformed = Bezier2D.transformByTransform2D(Bezier2D.UNIT, t);
      expect(transformed.p0.approxEquals({ x: 10, y: 0 })).toBe(true);
      expect(transformed.p3.approxEquals({ x: 10, y: 1 })).toBe(true);

      const m = Mat3.fromTranslation(3, 4);
      const matTransformed = Bezier2D.transformByMat3(Bezier2D.UNIT, m);
      expect(matTransformed.p0.approxEquals({ x: 3, y: 4 })).toBe(true);
      expect(matTransformed.p3.approxEquals({ x: 4, y: 4 })).toBe(true);

      const lerped = Bezier2D.lerp(Bezier2D.ZERO, Bezier2D.UNIT, 0.5);
      expect(lerped.p3.approxEquals({ x: 0.5, y: 0 })).toBe(true);
    });

    it("computes closestPoint and distanceToPoint accurately", () => {
      // Arch: (0,0), (0,4), (4,4), (4,0), peak at (2,3) when t=0.5
      const arch = new Bezier2D({ x: 0, y: 0 }, { x: 0, y: 4 }, { x: 4, y: 4 }, { x: 4, y: 0 });

      // Point directly above peak
      const tPeak = arch.closestPointToPointParameter({ x: 2, y: 5 });
      expect(tPeak).toBeCloseTo(0.5, 5);
      expect(arch.closestPointToPoint({ x: 2, y: 5 }).approxEquals({ x: 2, y: 3 }, 1e-5)).toBe(
        true,
      );
      expect(arch.distanceToPoint({ x: 2, y: 5 })).toBeCloseTo(2, 5);
      expect(arch.distanceToPointSq({ x: 2, y: 5 })).toBeCloseTo(4, 5);

      // Point on the curve
      const onCurve = arch.at(0.27);
      expect(arch.closestPointToPointParameter(onCurve)).toBeCloseTo(0.27, 5);
      expect(arch.distanceToPoint(onCurve)).toBeCloseTo(0, 5);

      // Closest to endpoint p0
      expect(arch.closestPointToPointParameter({ x: -3, y: -4 })).toBeCloseTo(0, 5);
      expect(arch.distanceToPoint({ x: -3, y: -4 })).toBeCloseTo(5, 5);

      // Closest to endpoint p3
      expect(arch.closestPointToPointParameter({ x: 7, y: -4 })).toBeCloseTo(1, 5);
      expect(arch.distanceToPoint({ x: 7, y: -4 })).toBeCloseTo(5, 5);

      expect(arch.isFinite()).toBe(true);
      expect(new Bezier2D({ x: Number.NaN, y: 0 }).isFinite()).toBe(false);
      expect(arch.toString()).toContain("Bezier2D(");
    });
  });
});
