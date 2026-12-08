import { describe, expect, it } from "vitest";

import { Bezier3D } from "../../../src/geometry/3d/Bezier3D.js";
import { Box3D } from "../../../src/geometry/3d/Box3D.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";
import { Vec3 } from "../../../src/vector/Vec3.js";

describe("Bezier3D", () => {
  describe("construction and constants", () => {
    it("defaults all control points to (0, 0, 0)", () => {
      const b = new Bezier3D();
      expect(b.p0).toEqual({ x: 0, y: 0, z: 0 });
      expect(b.p1).toEqual({ x: 0, y: 0, z: 0 });
      expect(b.p2).toEqual({ x: 0, y: 0, z: 0 });
      expect(b.p3).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("clones input vectors", () => {
      const p0 = new Vec3(0, 0, 0);
      const p1 = new Vec3(1, 2, 3);
      const p2 = new Vec3(4, 5, 6);
      const p3 = new Vec3(7, 8, 9);
      const b = new Bezier3D(p0, p1, p2, p3);
      p0.set(9, 9, 9);
      p1.set(9, 9, 9);
      p2.set(9, 9, 9);
      p3.set(9, 9, 9);
      expect(b.p0).toEqual({ x: 0, y: 0, z: 0 });
      expect(b.p1).toEqual({ x: 1, y: 2, z: 3 });
      expect(b.p2).toEqual({ x: 4, y: 5, z: 6 });
      expect(b.p3).toEqual({ x: 7, y: 8, z: 9 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(Object.isFrozen(Bezier3D.ZERO)).toBe(true);
      expect(Object.isFrozen(Bezier3D.ZERO.p0)).toBe(true);
      expect(Object.isFrozen(Bezier3D.ZERO.p1)).toBe(true);
      expect(Object.isFrozen(Bezier3D.ZERO.p2)).toBe(true);
      expect(Object.isFrozen(Bezier3D.ZERO.p3)).toBe(true);
      expect(Bezier3D.ZERO.p0).toEqual({ x: 0, y: 0, z: 0 });

      expect(Object.isFrozen(Bezier3D.UNIT)).toBe(true);
      expect(Object.isFrozen(Bezier3D.UNIT.p0)).toBe(true);
      expect(Object.isFrozen(Bezier3D.UNIT.p3)).toBe(true);
      expect(Bezier3D.at(Bezier3D.UNIT, 0.5).approxEquals({ x: 0.5, y: 0, z: 0 })).toBe(true);
      expect(Bezier3D.length(Bezier3D.UNIT)).toBeCloseTo(1, 6);
    });
  });

  describe("assignment, degree elevation, cloning, and buffer interop", () => {
    it("supports setters, zero, copy, clone, and array/SoA interop", () => {
      const b = new Bezier3D();
      expect(
        b.set(
          { x: 1, y: 2, z: 3 },
          { x: 4, y: 5, z: 6 },
          { x: 7, y: 8, z: 9 },
          { x: 10, y: 11, z: 12 },
        ),
      ).toBe(b);
      expect(b.setP0(10, 20, 30)).toBe(b);
      expect(b.setP1(40, 50, 60)).toBe(b);
      expect(b.setP2(70, 80, 90)).toBe(b);
      expect(b.setP3(100, 110, 120)).toBe(b);
      expect(b.setP0Vec({ x: 1, y: 2, z: 3 })).toBe(b);
      expect(b.setP1Vec({ x: 4, y: 5, z: 6 })).toBe(b);
      expect(b.setP2Vec({ x: 7, y: 8, z: 9 })).toBe(b);
      expect(b.setP3Vec({ x: 10, y: 11, z: 12 })).toBe(b);

      const c = b.clone();
      expect(c).not.toBe(b);
      expect(c.equals(b)).toBe(true);

      const buf = new Float32Array(14);
      expect(b.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
      expect(b.toArray(buf, 1)).toBe(buf);
      expect(Bezier3D.fromArray(buf, 1).equals(b)).toBe(true);

      const p0x = new Float32Array(2);
      const p0y = new Float32Array(2);
      const p0z = new Float32Array(2);
      const p1x = new Float32Array(2);
      const p1y = new Float32Array(2);
      const p1z = new Float32Array(2);
      const p2x = new Float32Array(2);
      const p2y = new Float32Array(2);
      const p2z = new Float32Array(2);
      const p3x = new Float32Array(2);
      const p3y = new Float32Array(2);
      const p3z = new Float32Array(2);
      b.toSoA(p0x, p0y, p0z, p1x, p1y, p1z, p2x, p2y, p2z, p3x, p3y, p3z, 1);
      expect(
        Bezier3D.fromSoA(p0x, p0y, p0z, p1x, p1y, p1z, p2x, p2y, p2z, p3x, p3y, p3z, 1).equals(b),
      ).toBe(true);

      expect(b.zero().equals(Bezier3D.ZERO)).toBe(true);
      expect(b.copy(c).equals(c)).toBe(true);
      expect(Bezier3D.from(c).equals(c)).toBe(true);
    });

    it("creates exact cubic curves from lines and quadratics", () => {
      const line = Bezier3D.fromLine({ x: 1, y: 2, z: 3 }, { x: 4, y: 8, z: 15 });
      expect(line.at(0).approxEquals({ x: 1, y: 2, z: 3 })).toBe(true);
      expect(line.at(0.5).approxEquals({ x: 2.5, y: 5, z: 9 })).toBe(true);
      expect(line.at(1).approxEquals({ x: 4, y: 8, z: 15 })).toBe(true);

      const quad = Bezier3D.fromQuadratic(
        { x: 0, y: 0, z: 0 },
        { x: 2, y: 4, z: 2 },
        { x: 4, y: 0, z: 4 },
      );
      for (const t of [0, 0.25, 0.5, 0.75, 1]) {
        const expected = { x: 4 * t, y: 8 * t * (1 - t), z: 4 * t };
        expect(quad.at(t).approxEquals(expected, 1e-6)).toBe(true);
      }
    });
  });

  describe("evaluation, derivatives, Frenet frame, and curvature", () => {
    it("evaluates position, derivatives, tangent, normal, binormal, and curvature", () => {
      // Planar parabola in XY: Q0=(0,0,0), Q1=(0.5,1,0), Q2=(1,0,0)
      // At t=0.5: pos=(0.5,0.5,0), B'=(1,0,0), B''=(0,-4,0)
      // B' x B'' = (0,0,-4) -> Binormal = (0,0,-1)
      // Principal Normal = B x T = (0,0,-1) x (1,0,0) = (0,-1,0) (points toward center of curvature)
      const b = Bezier3D.fromQuadratic(
        { x: 0, y: 0, z: 0 },
        { x: 0.5, y: 1, z: 0 },
        { x: 1, y: 0, z: 0 },
      );
      expect(b.at(0.5).approxEquals({ x: 0.5, y: 0.5, z: 0 })).toBe(true);
      expect(b.derivative(0.5).approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
      expect(b.secondDerivative(0.5).approxEquals({ x: 0, y: -4, z: 0 })).toBe(true);
      expect(b.getTangent(0.5).approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
      expect(b.getNormal(0.5).approxEquals({ x: 0, y: -1, z: 0 })).toBe(true);
      expect(b.getBinormal(0.5).approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);
      expect(b.curvature(0.5)).toBeCloseTo(4, 6);
    });

    it("handles straight and degenerate curves gracefully", () => {
      // Zero velocity at t=0 (p0 == p1)
      const b = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 0, y: 0, z: 0 },
        { x: 0, y: 0, z: 1 },
        { x: 0, y: 0, z: 2 },
      );
      expect(b.getTangent(0).approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);
      expect(b.getNormal(0.5)).toEqual({ x: 0, y: 0, z: 0 });
      expect(b.getBinormal(0.5)).toEqual({ x: 0, y: 0, z: 0 });
      expect(b.curvature(0.5)).toBe(0);

      // Completely degenerate point
      const deg = new Bezier3D(
        { x: 1, y: 2, z: 3 },
        { x: 1, y: 2, z: 3 },
        { x: 1, y: 2, z: 3 },
        { x: 1, y: 2, z: 3 },
      );
      expect(deg.getTangent(0.5)).toEqual({ x: 0, y: 0, z: 0 });
      expect(deg.getNormal(0.5)).toEqual({ x: 0, y: 0, z: 0 });
      expect(deg.getBinormal(0.5)).toEqual({ x: 0, y: 0, z: 0 });
      expect(deg.curvature(0.5)).toBe(0);
    });
  });

  describe("arc length, bounds, subdivision, and sampling", () => {
    it("computes accurate arc length and arc-length parameterization", () => {
      const line = Bezier3D.fromLine({ x: 1, y: 2, z: 3 }, { x: 3, y: 5, z: 9 });
      expect(line.length()).toBeCloseTo(7, 6);
      expect(line.arcLengthToParameter(0)).toBe(0);
      expect(line.arcLengthToParameter(3.5)).toBeCloseTo(0.5, 6);
      expect(line.arcLengthToParameter(100)).toBe(1);
      expect(line.atArcLength(3.5).approxEquals({ x: 2, y: 3.5, z: 6 }, 1e-5)).toBe(true);

      // Quarter circle in XZ plane
      const k = (4 * (Math.SQRT2 - 1)) / 3;
      const quarterCircle = new Bezier3D(
        { x: 1, y: 0, z: 0 },
        { x: 1, y: 0, z: k },
        { x: k, y: 0, z: 1 },
        { x: 0, y: 0, z: 1 },
      );
      expect(quarterCircle.length()).toBeCloseTo(Math.PI * 0.5, 3);
      const midArc = quarterCircle.atArcLength(quarterCircle.length() * 0.5);
      expect(midArc.approxEquals({ x: Math.SQRT1_2, y: 0, z: Math.SQRT1_2 }, 1e-3)).toBe(true);
    });

    it("computes exact tight bounds and control bounds", () => {
      // 3D arch peaking at y=3 and z=-3 while control points reach y=4, z=-4
      const arch = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 0, y: 4, z: -4 },
        { x: 4, y: 4, z: -4 },
        { x: 4, y: 0, z: 0 },
      );
      const tight = arch.getBounds(new Box3D());
      expect(tight.min.approxEquals({ x: 0, y: 0, z: -3 })).toBe(true);
      expect(tight.max.approxEquals({ x: 4, y: 3, z: 0 })).toBe(true);

      const ctrl = arch.getControlBounds(new Box3D());
      expect(ctrl.equals({ min: { x: 0, y: 0, z: -4 }, max: { x: 4, y: 4, z: 0 } })).toBe(true);

      // 3D S-curve
      const scurve = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: -3, y: 5, z: -4 },
        { x: 5, y: -2, z: 6 },
        { x: 2, y: 3, z: 1 },
      );
      const sBounds = scurve.getBounds();
      for (let i = 0; i <= 100; i++) {
        const pt = scurve.at(i / 100);
        expect(pt.x).toBeGreaterThanOrEqual(sBounds.min.x - 1e-6);
        expect(pt.x).toBeLessThanOrEqual(sBounds.max.x + 1e-6);
        expect(pt.y).toBeGreaterThanOrEqual(sBounds.min.y - 1e-6);
        expect(pt.y).toBeLessThanOrEqual(sBounds.max.y + 1e-6);
        expect(pt.z).toBeGreaterThanOrEqual(sBounds.min.z - 1e-6);
        expect(pt.z).toBeLessThanOrEqual(sBounds.max.z + 1e-6);
      }
    });

    it("splits and extracts sub-curves accurately (including aliasing)", () => {
      const b = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 4, z: -2 },
        { x: 3, y: -2, z: 5 },
        { x: 5, y: 1, z: 2 },
      );
      const [left, right] = b.split(0.4);

      for (const u of [0, 0.25, 0.5, 0.75, 1]) {
        expect(left.at(u).approxEquals(b.at(u * 0.4), 1e-6)).toBe(true);
        expect(right.at(u).approxEquals(b.at(0.4 + u * 0.6), 1e-6)).toBe(true);
      }
      expect(left.length() + right.length()).toBeCloseTo(b.length(), 5);

      // Aliasing leftOut === b
      const aliased = b.clone();
      const rightAlias = new Bezier3D();
      aliased.split(0.4, aliased, rightAlias);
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
      const b = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 0.1, y: 0, z: 0 },
        { x: 0.2, y: 0, z: 0 },
        { x: 10, y: 0, z: 0 },
      );
      const paramPts = b.sample(4);
      expect(paramPts).toHaveLength(5);
      expect(paramPts[0]).toEqual({ x: 0, y: 0, z: 0 });
      expect(paramPts[4]).toEqual({ x: 10, y: 0, z: 0 });

      const arcPts = b.sampleByArcLength(4);
      expect(arcPts).toHaveLength(5);
      for (let i = 0; i <= 4; i++) {
        expect(arcPts[i].approxEquals({ x: i * 2.5, y: 0, z: 0 }, 1e-4)).toBe(true);
      }

      expect(b.sample(0)).toHaveLength(1);
      expect(b.sampleByArcLength(0)).toHaveLength(1);
    });
  });

  describe("transformations and spatial queries", () => {
    it("supports flip, translate, scale, transformByTransform3D, transformByMat4, and lerp", () => {
      const b = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 2, z: 1 },
        { x: 3, y: 2, z: -1 },
        { x: 4, y: 0, z: 0 },
      );
      const flipped = Bezier3D.flip(b);
      expect(flipped.at(0.25).approxEquals(b.at(0.75), 1e-6)).toBe(true);

      const translated = Bezier3D.translate(b, { x: 5, y: -3, z: 2 });
      expect(translated.at(0.5).approxEquals({ x: 7, y: -1.5, z: 2 }, 1e-6)).toBe(true);

      const scaled = Bezier3D.scale(Bezier3D.UNIT, 2);
      expect(scaled.p0.approxEquals({ x: -0.5, y: 0, z: 0 })).toBe(true);
      expect(scaled.p3.approxEquals({ x: 1.5, y: 0, z: 0 })).toBe(true);

      const rotY90 = Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2);
      const t = new Transform3D({ x: 10, y: 1, z: 2 }, rotY90, { x: 1, y: 1, z: 1 });
      const transformed = Bezier3D.transformByTransform3D(Bezier3D.UNIT, t);
      expect(transformed.p0.approxEquals({ x: 10, y: 1, z: 2 })).toBe(true);
      expect(transformed.p3.approxEquals({ x: 10, y: 1, z: 1 })).toBe(true);

      const m = Mat4.fromTranslation(3, 4, 5);
      const matTransformed = Bezier3D.transformByMat4(Bezier3D.UNIT, m);
      expect(matTransformed.p0.approxEquals({ x: 3, y: 4, z: 5 })).toBe(true);
      expect(matTransformed.p3.approxEquals({ x: 4, y: 4, z: 5 })).toBe(true);

      const lerped = Bezier3D.lerp(Bezier3D.ZERO, Bezier3D.UNIT, 0.5);
      expect(lerped.p3.approxEquals({ x: 0.5, y: 0, z: 0 })).toBe(true);
    });

    it("computes closestPoint and distanceToPoint accurately", () => {
      // 3D arch peaking at (2, 3, 0) when t=0.5
      const arch = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 0, y: 4, z: 0 },
        { x: 4, y: 4, z: 0 },
        { x: 4, y: 0, z: 0 },
      );

      // Point offset in Y and Z from peak: (2, 6, 4) -> distance to (2, 3, 0) is 5
      const tPeak = arch.closestPointToPointParameter({ x: 2, y: 6, z: 4 });
      expect(tPeak).toBeCloseTo(0.5, 5);
      expect(
        arch.closestPointToPoint({ x: 2, y: 6, z: 4 }).approxEquals({ x: 2, y: 3, z: 0 }, 1e-5),
      ).toBe(true);
      expect(arch.distanceToPoint({ x: 2, y: 6, z: 4 })).toBeCloseTo(5, 5);
      expect(arch.distanceToPointSq({ x: 2, y: 6, z: 4 })).toBeCloseTo(25, 5);

      // Point on a 3D twisted curve
      const twisted = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 3, z: -2 },
        { x: 3, y: -1, z: 4 },
        { x: 5, y: 2, z: 1 },
      );
      const onCurve = twisted.at(0.63);
      expect(twisted.closestPointToPointParameter(onCurve)).toBeCloseTo(0.63, 5);
      expect(twisted.distanceToPoint(onCurve)).toBeCloseTo(0, 5);

      // Closest to endpoints
      expect(arch.closestPointToPointParameter({ x: -3, y: -4, z: 0 })).toBeCloseTo(0, 5);
      expect(arch.distanceToPoint({ x: -3, y: -4, z: 0 })).toBeCloseTo(5, 5);
      expect(arch.closestPointToPointParameter({ x: 7, y: -4, z: 0 })).toBeCloseTo(1, 5);
      expect(arch.distanceToPoint({ x: 7, y: -4, z: 0 })).toBeCloseTo(5, 5);

      expect(arch.isFinite()).toBe(true);
      expect(new Bezier3D({ x: 0, y: Number.POSITIVE_INFINITY, z: 0 }).isFinite()).toBe(false);
      expect(arch.toString()).toContain("Bezier3D(");
    });
  });
});
