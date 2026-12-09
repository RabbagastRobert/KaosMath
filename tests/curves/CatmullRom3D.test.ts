import { describe, expect, it } from "vitest";
import {
  CatmullRom3D,
  Mat4,
  Polyline3D,
  Quat,
  Transform3D,
  Vec3,
  type CatmullRomType,
} from "../../src/index.js";

function barryGoldman3D(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, u: number, alpha: number): Vec3 {
  const dt0 = alpha === 0 ? 1 : Math.hypot(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z) ** alpha;
  const dt1 = alpha === 0 ? 1 : Math.hypot(p2.x - p1.x, p2.y - p1.y, p2.z - p1.z) ** alpha;
  const dt2 = alpha === 0 ? 1 : Math.hypot(p3.x - p2.x, p3.y - p2.y, p3.z - p2.z) ** alpha;
  const t0 = 0;
  const t1 = dt0;
  const t2 = t1 + dt1;
  const t3 = t2 + dt2;
  const t = t1 + u * (t2 - t1);

  const lerpPt = (a: Vec3, b: Vec3, ta: number, tb: number): Vec3 => {
    const w = (t - ta) / (tb - ta);
    return new Vec3(a.x + (b.x - a.x) * w, a.y + (b.y - a.y) * w, a.z + (b.z - a.z) * w);
  };

  const a1 = lerpPt(p0, p1, t0, t1);
  const a2 = lerpPt(p1, p2, t1, t2);
  const a3 = lerpPt(p2, p3, t2, t3);
  const b1 = lerpPt(a1, a2, t0, t2);
  const b2 = lerpPt(a2, a3, t1, t3);
  return lerpPt(b1, b2, t1, t2);
}

describe("CatmullRom3D", () => {
  it("handles empty, single-point, two-point linear, mutators, and serialization", () => {
    const empty = new CatmullRom3D();
    expect(empty.isEmpty()).toBe(true);
    expect(empty.pointCount()).toBe(0);
    expect(empty.segmentCount()).toBe(0);
    expect(empty.length()).toBe(0);
    expect(empty.getBounds().isEmpty()).toBe(true);
    expect(empty.distanceToPointSq({ x: 1, y: 1, z: 1 })).toBe(Infinity);
    expect(empty.equals(CatmullRom3D.EMPTY)).toBe(true);
    expect(Object.isFrozen(CatmullRom3D.EMPTY)).toBe(true);

    const line = new CatmullRom3D([
      { x: 0, y: 0, z: 0 },
      { x: 2, y: 3, z: 6 },
    ]);
    expect(line.length()).toBeCloseTo(7, 8);
    expect(line.at(0.5).approxEquals({ x: 1, y: 1.5, z: 3 }, 1e-8)).toBe(true);

    const c = new CatmullRom3D();
    c.addPoint({ x: 0, y: 0, z: 0 })
      .addPoint({ x: 1, y: 2, z: 3 })
      .addPoint({ x: 4, y: 5, z: 6 })
      .setCurveType("uniform")
      .setTension(0.1);
    const flat = c.toArray();
    expect(flat).toEqual([0, 0, 0, 1, 2, 3, 4, 5, 6]);
    expect(CatmullRom3D.fromArray(flat, 0, undefined, false, "uniform", 0.1).equals(c)).toBe(true);
    expect(c.isFinite()).toBe(true);
    expect(c.toString()).toContain("CatmullRom3D(");

    c.clear();
    expect(c.isEmpty()).toBe(true);
  });

  it("matches exact 3D Barry-Goldman evaluation across uniform, centripetal, and chordal parameterizations", () => {
    const pts = [
      new Vec3(0, 0, 0),
      new Vec3(1.2, 2.5, 0.8),
      new Vec3(4.0, 1.5, 3.6),
      new Vec3(6.2, -1.0, 2.1),
      new Vec3(9.5, 2.0, -1.5),
    ];
    const cases: [CatmullRomType, number][] = [
      ["uniform", 0],
      ["centripetal", 0.5],
      ["chordal", 1],
    ];

    for (const [type, alpha] of cases) {
      const spline = new CatmullRom3D(pts, false, type);
      const segCount = spline.segmentCount();
      for (let i = 0; i < pts.length; i++) {
        expect(spline.at(i / segCount).approxEquals(pts[i], 1e-9)).toBe(true);
      }
      for (const segIdx of [1, 2]) {
        for (const u of [0.15, 0.5, 0.85]) {
          const expected = barryGoldman3D(
            pts[segIdx - 1],
            pts[segIdx],
            pts[segIdx + 1],
            pts[segIdx + 2],
            u,
            alpha,
          );
          expect(spline.at((segIdx + u) / segCount).approxEquals(expected, 1e-9)).toBe(true);
        }
      }
    }
  });

  it("supports closed 3D loops, Frenet-Serret frames, arc-length lookup, conversions, closest point, and transforms", () => {
    const pts = [new Vec3(2, 0, 0), new Vec3(0, 1, 2), new Vec3(-2, 0, 0), new Vec3(0, -1, -2)];
    const loop = new CatmullRom3D(pts, true, "centripetal");
    expect(loop.segmentCount()).toBe(4);
    expect(loop.at(0).approxEquals(pts[0], 1e-9)).toBe(true);
    expect(loop.at(1).approxEquals(pts[0], 1e-9)).toBe(true);

    // Closed seam C1 tangent continuity
    expect(loop.getTangent(1e-6).approxEquals(loop.getTangent(1 - 1e-6), 1e-3)).toBe(true);

    // Orthonormal Frenet-Serret frame (T, N, B)
    const t = 0.31;
    const T = loop.getTangent(t);
    const N = loop.getNormal(t);
    const B = loop.getBinormal(t);
    expect(T.length()).toBeCloseTo(1, 6);
    expect(N.length()).toBeCloseTo(1, 6);
    expect(B.length()).toBeCloseTo(1, 6);
    expect(T.dot(N)).toBeCloseTo(0, 6);
    expect(T.dot(B)).toBeCloseTo(0, 6);
    expect(N.dot(B)).toBeCloseTo(0, 6);
    expect(loop.curvature(t)).toBeGreaterThan(0);

    // Derivatives match finite differences
    const h = 1e-6;
    const pM = loop.at(t - h);
    const p0 = loop.at(t);
    const pP = loop.at(t + h);
    const fd1 = new Vec3((pP.x - pM.x) / (2 * h), (pP.y - pM.y) / (2 * h), (pP.z - pM.z) / (2 * h));
    const fd2 = new Vec3(
      (pP.x - 2 * p0.x + pM.x) / (h * h),
      (pP.y - 2 * p0.y + pM.y) / (h * h),
      (pP.z - 2 * p0.z + pM.z) / (h * h),
    );
    expect(loop.derivative(t).approxEquals(fd1, 1e-4)).toBe(true);
    expect(loop.secondDerivative(t).approxEquals(fd2, 1e-2)).toBe(true);

    // Exact tight bounds
    const bounds = loop.getBounds();
    for (const s of loop.sample(160)) {
      expect(s.x).toBeGreaterThanOrEqual(bounds.min.x - 1e-9);
      expect(s.x).toBeLessThanOrEqual(bounds.max.x + 1e-9);
      expect(s.y).toBeGreaterThanOrEqual(bounds.min.y - 1e-9);
      expect(s.y).toBeLessThanOrEqual(bounds.max.y + 1e-9);
      expect(s.z).toBeGreaterThanOrEqual(bounds.min.z - 1e-9);
      expect(s.z).toBeLessThanOrEqual(bounds.max.z + 1e-9);
    }

    // Arc-length lookup round-trip
    const totalLen = loop.length();
    const sQ = totalLen * 0.63;
    const tQ = loop.arcLengthToParameter(sQ);
    expect(loop.parameterToArcLength(tQ)).toBeCloseTo(sQ, 4);
    expect(loop.atArcLength(sQ).approxEquals(loop.at(tQ), 1e-6)).toBe(true);
    expect(loop.atNormalizedArcLength(0.63).approxEquals(loop.atArcLength(sQ), 1e-6)).toBe(true);
    expect(loop.getTangentAtArcLength(sQ).approxEquals(loop.getTangent(tQ), 1e-6)).toBe(true);
    expect(loop.getNormalAtArcLength(sQ).approxEquals(loop.getNormal(tQ), 1e-6)).toBe(true);
    expect(loop.getBinormalAtArcLength(sQ).approxEquals(loop.getBinormal(tQ), 1e-6)).toBe(true);

    // tension = 1 matches closed polyline length
    const tight = new CatmullRom3D(pts, true, "centripetal", 1);
    expect(tight.length()).toBeCloseTo(new Polyline3D(pts, true).length(), 6);

    // Conversions
    const beziers = loop.toBeziers();
    expect(beziers).toHaveLength(4);
    const poly = loop.toPolyline(16);
    expect(poly.closed).toBe(true);
    expect(poly.pointCount()).toBe(64);
    expect(poly.length()).toBeCloseTo(totalLen, 1);

    // Closest point
    const onLoop = loop.at(0.42);
    const nrm = loop.getNormal(0.42);
    const query = new Vec3(onLoop.x + nrm.x * 0.4, onLoop.y + nrm.y * 0.4, onLoop.z + nrm.z * 0.4);
    expect(loop.distanceToPoint(query)).toBeCloseTo(0.4, 3);
    expect(loop.closestPointToPoint(query).approxEquals(onLoop, 1e-2)).toBe(true);

    // Flip & Transforms
    const flipped = CatmullRom3D.flip(loop);
    expect(flipped.at(0.25).approxEquals(loop.at(0.75), 1e-6)).toBe(true);

    const trs = new Transform3D(
      { x: 1, y: -2, z: 3 },
      Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
      { x: 2, y: 2, z: 2 },
    );
    const byTrs = CatmullRom3D.transformByTransform3D(loop, trs);
    const byMat = CatmullRom3D.transformByMat4(loop, trs.toMat4(new Mat4()));
    expect(byTrs.approxEquals(byMat, 1e-6)).toBe(true);
    expect(byTrs.length()).toBeCloseTo(totalLen * 2, 4);
  });
});
