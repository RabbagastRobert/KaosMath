import { describe, expect, it } from "vitest";
import {
  CatmullRom2D,
  Mat3,
  Polyline2D,
  Transform2D,
  Vec2,
  type CatmullRomType,
} from "../../src/index.js";

/** Independent Barry-Goldman triangular evaluation for verifying algebraic equivalence. */
function barryGoldman2D(p0: Vec2, p1: Vec2, p2: Vec2, p3: Vec2, u: number, alpha: number): Vec2 {
  const dt0 = alpha === 0 ? 1 : Math.hypot(p1.x - p0.x, p1.y - p0.y) ** alpha;
  const dt1 = alpha === 0 ? 1 : Math.hypot(p2.x - p1.x, p2.y - p1.y) ** alpha;
  const dt2 = alpha === 0 ? 1 : Math.hypot(p3.x - p2.x, p3.y - p2.y) ** alpha;
  const t0 = 0;
  const t1 = dt0;
  const t2 = t1 + dt1;
  const t3 = t2 + dt2;
  const t = t1 + u * (t2 - t1);

  const lerpPt = (a: Vec2, b: Vec2, ta: number, tb: number): Vec2 => {
    const w = (t - ta) / (tb - ta);
    return new Vec2(a.x + (b.x - a.x) * w, a.y + (b.y - a.y) * w);
  };

  const a1 = lerpPt(p0, p1, t0, t1);
  const a2 = lerpPt(p1, p2, t1, t2);
  const a3 = lerpPt(p2, p3, t2, t3);
  const b1 = lerpPt(a1, a2, t0, t2);
  const b2 = lerpPt(a2, a3, t1, t3);
  return lerpPt(b1, b2, t1, t2);
}

describe("CatmullRom2D", () => {
  it("handles empty, single-point, two-point linear, mutators, and serialization", () => {
    const empty = new CatmullRom2D();
    expect(empty.isEmpty()).toBe(true);
    expect(empty.pointCount()).toBe(0);
    expect(empty.segmentCount()).toBe(0);
    expect(empty.length()).toBe(0);
    expect(empty.at(0.5).equals({ x: 0, y: 0 })).toBe(true);
    expect(empty.getBounds().isEmpty()).toBe(true);
    expect(empty.distanceToPointSq({ x: 1, y: 1 })).toBe(Infinity);
    expect(empty.equals(CatmullRom2D.EMPTY)).toBe(true);
    expect(Object.isFrozen(CatmullRom2D.EMPTY)).toBe(true);

    const single = new CatmullRom2D([{ x: 2, y: 3 }]);
    expect(single.segmentCount()).toBe(0);
    expect(single.at(0.5).equals({ x: 2, y: 3 })).toBe(true);
    expect(single.closestPointToPoint({ x: 0, y: 0 }).equals({ x: 2, y: 3 })).toBe(true);

    // Two points reduce cleanly to the straight line segment between them
    const line = new CatmullRom2D([
      { x: 0, y: 0 },
      { x: 3, y: 4 },
    ]);
    expect(line.segmentCount()).toBe(1);
    expect(line.length()).toBeCloseTo(5, 8);
    expect(line.at(0.5).approxEquals({ x: 1.5, y: 2 }, 1e-8)).toBe(true);
    expect(line.atArcLength(2.5).approxEquals({ x: 1.5, y: 2 }, 1e-6)).toBe(true);

    // Mutators & serialization
    const c = new CatmullRom2D();
    c.addPoint({ x: 0, y: 0 })
      .addPoint({ x: 2, y: 3 })
      .addPoint({ x: 5, y: 1 })
      .insertPoint(1, { x: 1, y: 1 })
      .removePoint(1)
      .setPoint(2, { x: 5, y: 1 })
      .setClosed(false)
      .setCurveType("chordal")
      .setTension(0.25);
    const flat = c.toArray();
    expect(flat).toEqual([0, 0, 2, 3, 5, 1]);
    const restored = CatmullRom2D.fromArray(flat, 0, undefined, false, "chordal", 0.25);
    expect(restored.equals(c)).toBe(true);
    expect(restored.approxEquals(c)).toBe(true);
    expect(c.isFinite()).toBe(true);
    expect(c.toString()).toContain("CatmullRom2D(");

    c.clear();
    expect(c.isEmpty()).toBe(true);
  });

  it("matches exact Barry-Goldman evaluation across uniform, centripetal, and chordal parameterizations", () => {
    const pts = [
      new Vec2(0, 0),
      new Vec2(0.4, 3.2),
      new Vec2(4.5, 2.8),
      new Vec2(5.1, -1.0),
      new Vec2(9.0, 0.5),
    ];

    const cases: [CatmullRomType, number][] = [
      ["uniform", 0],
      ["centripetal", 0.5],
      ["chordal", 1],
    ];

    for (const [type, alpha] of cases) {
      const open = new CatmullRom2D(pts, false, type);
      const segCount = open.segmentCount();
      expect(segCount).toBe(pts.length - 1);

      // Exact interpolation of every control point
      for (let i = 0; i < pts.length; i++) {
        expect(open.at(i / segCount).approxEquals(pts[i], 1e-9)).toBe(true);
      }

      // Interior segments (1 and 2) match independent Barry-Goldman exactly
      for (const segIdx of [1, 2]) {
        for (const u of [0.1, 0.35, 0.5, 0.72, 0.9]) {
          const t = (segIdx + u) / segCount;
          const expected = barryGoldman2D(
            pts[segIdx - 1],
            pts[segIdx],
            pts[segIdx + 1],
            pts[segIdx + 2],
            u,
            alpha,
          );
          expect(open.at(t).approxEquals(expected, 1e-9)).toBe(true);
        }
      }

      // C1 tangent continuity across interior knots
      const eps = 1e-6;
      for (let i = 1; i < pts.length - 1; i++) {
        const knotT = i / segCount;
        const tanLeft = open.getTangent(knotT - eps);
        const tanRight = open.getTangent(knotT + eps);
        expect(tanLeft.approxEquals(tanRight, 1e-3)).toBe(true);
      }
    }
  });

  it("supports closed loops with C1 seam continuity, tension, derivatives, and tight bounds", () => {
    const pts = [new Vec2(0, 0), new Vec2(4, 0), new Vec2(4, 3), new Vec2(0, 3)];
    const loop = new CatmullRom2D(pts, true, "centripetal");
    expect(loop.segmentCount()).toBe(4);
    expect(loop.at(0).approxEquals(pts[0], 1e-9)).toBe(true);
    expect(loop.at(1).approxEquals(pts[0], 1e-9)).toBe(true);

    // C1 tangent continuity across the closed seam t = 0 / t = 1
    const t0 = loop.getTangent(1e-6);
    const t1 = loop.getTangent(1 - 1e-6);
    expect(t0.approxEquals(t1, 1e-3)).toBe(true);

    // Derivatives match finite differences
    const t = 0.37;
    const h = 1e-6;
    const pMinus = loop.at(t - h);
    const pMid = loop.at(t);
    const pPlus = loop.at(t + h);
    const fd1 = new Vec2((pPlus.x - pMinus.x) / (2 * h), (pPlus.y - pMinus.y) / (2 * h));
    const fd2 = new Vec2(
      (pPlus.x - 2 * pMid.x + pMinus.x) / (h * h),
      (pPlus.y - 2 * pMid.y + pMinus.y) / (h * h),
    );
    expect(loop.derivative(t).approxEquals(fd1, 1e-4)).toBe(true);
    expect(loop.secondDerivative(t).approxEquals(fd2, 1e-2)).toBe(true);

    // Tangent & normal are orthonormal; curvature is non-zero
    const tan = loop.getTangent(t);
    const nrm = loop.getNormal(t);
    expect(tan.length()).toBeCloseTo(1, 6);
    expect(nrm.length()).toBeCloseTo(1, 6);
    expect(tan.dot(nrm)).toBeCloseTo(0, 6);
    expect(Math.abs(loop.curvature(t))).toBeGreaterThan(0);

    // Exact tight bounds enclose all sampled points (including overshoot beyond control polygon)
    const bounds = loop.getBounds();
    const samples = loop.sample(200);
    for (const s of samples) {
      expect(s.x).toBeGreaterThanOrEqual(bounds.min.x - 1e-9);
      expect(s.x).toBeLessThanOrEqual(bounds.max.x + 1e-9);
      expect(s.y).toBeGreaterThanOrEqual(bounds.min.y - 1e-9);
      expect(s.y).toBeLessThanOrEqual(bounds.max.y + 1e-9);
    }

    // tension = 1 matches polyline length exactly
    const tight = new CatmullRom2D(pts, true, "centripetal", 1);
    const poly = new Polyline2D(pts, true);
    expect(tight.length()).toBeCloseTo(poly.length(), 6);
  });

  it("supports arc-length lookup, Bézier/Polyline conversions, closest point, and transforms", () => {
    const spline = new CatmullRom2D(
      [
        { x: 0, y: 0 },
        { x: 2, y: 3 },
        { x: 6, y: 2 },
        { x: 9, y: -1 },
      ],
      false,
      "centripetal",
    );

    const totalLen = spline.length();
    expect(totalLen).toBeGreaterThan(9);
    expect(spline.getArcLengths().length).toBe(spline.segmentCount() + 1);

    // Round-trip parameter <-> arc length
    const sMid = totalLen * 0.45;
    const tMid = spline.arcLengthToParameter(sMid);
    expect(spline.parameterToArcLength(tMid)).toBeCloseTo(sMid, 4);
    expect(spline.at(tMid).approxEquals(spline.atArcLength(sMid), 1e-6)).toBe(true);
    expect(spline.atNormalizedArcLength(0.45).approxEquals(spline.atArcLength(sMid), 1e-6)).toBe(
      true,
    );
    expect(spline.getTangentAtArcLength(sMid).approxEquals(spline.getTangent(tMid), 1e-6)).toBe(
      true,
    );
    expect(spline.getNormalAtArcLength(sMid).approxEquals(spline.getNormal(tMid), 1e-6)).toBe(true);

    // Uniform arc-length sampling produces nearly equal spacing between consecutive points
    const arcSamples = spline.sampleByArcLength(20);
    expect(arcSamples).toHaveLength(21);
    const step = totalLen / 20;
    for (let i = 0; i < 20; i++) {
      const chord = arcSamples[i].distanceTo(arcSamples[i + 1]);
      expect(chord).toBeGreaterThan(step * 0.9);
      expect(chord).toBeLessThanOrEqual(step + 1e-4);
    }

    // Conversion to Beziers and Polyline
    const beziers = spline.toBeziers();
    expect(beziers).toHaveLength(3);
    expect(beziers[1].at(0.5).approxEquals(spline.at(0.5), 1e-9)).toBe(true);
    const poly = spline.toPolyline(16);
    expect(poly.pointCount()).toBe(3 * 16 + 1);
    expect(poly.length()).toBeCloseTo(totalLen, 2);

    // Closest point query
    const onCurve = spline.at(0.62);
    const normal = spline.getNormal(0.62);
    const offsetPt = new Vec2(onCurve.x + normal.x * 0.5, onCurve.y + normal.y * 0.5);
    expect(spline.distanceToPoint(offsetPt)).toBeCloseTo(0.5, 3);
    expect(spline.closestPointToPoint(offsetPt).approxEquals(onCurve, 1e-2)).toBe(true);

    // Flip preserves geometry in reverse
    const flipped = CatmullRom2D.flip(spline);
    expect(flipped.at(0.3).approxEquals(spline.at(0.7), 1e-6)).toBe(true);

    // Transforms
    const trs = new Transform2D({ x: 3, y: -2 }, Math.PI / 3, { x: 2, y: 2 });
    const byTrs = CatmullRom2D.transformByTransform2D(spline, trs);
    const byMat = CatmullRom2D.transformByMat3(spline, trs.toMat3(new Mat3()));
    expect(byTrs.approxEquals(byMat, 1e-6)).toBe(true);
    expect(byTrs.length()).toBeCloseTo(totalLen * 2, 4);
  });
});
