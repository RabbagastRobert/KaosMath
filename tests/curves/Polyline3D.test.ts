import { describe, expect, it } from "vitest";
import { AABB3D } from "../../src/geometry/3d/index.js";
import { Mat4, Polyline3D, Quat, Transform3D, Vec3 } from "../../src/index.js";

describe("Polyline3D", () => {
  it("handles empty, single-point, mutators, serialization, and equality", () => {
    const empty = new Polyline3D();
    expect(empty.isEmpty()).toBe(true);
    expect(empty.pointCount()).toBe(0);
    expect(empty.segmentCount()).toBe(0);
    expect(empty.length()).toBe(0);
    expect(empty.at(0.5).equals({ x: 0, y: 0, z: 0 })).toBe(true);
    expect(empty.getBounds().isEmpty()).toBe(true);
    expect(empty.distanceToPointSq({ x: 1, y: 2, z: 3 })).toBe(Infinity);
    expect(empty.equals(Polyline3D.EMPTY)).toBe(true);
    expect(Object.isFrozen(Polyline3D.EMPTY)).toBe(true);

    const single = new Polyline3D([{ x: 1, y: 2, z: 2 }]);
    expect(single.segmentCount()).toBe(0);
    expect(single.distanceToPoint({ x: 0, y: 0, z: 0 })).toBeCloseTo(3, 9);

    const p = new Polyline3D();
    p.addPoint({ x: 0, y: 0, z: 0 })
      .addPoint({ x: 3, y: 0, z: 0 })
      .addPoint({ x: 3, y: 4, z: 0 })
      .insertPoint(1, { x: 1, y: 0, z: 0 })
      .removePoint(1)
      .setPoint(2, { x: 3, y: 4, z: 0 });
    expect(p.pointCount()).toBe(3);
    expect(p.segmentCount()).toBe(2);
    expect(p.getPoint(1).equals({ x: 3, y: 0, z: 0 })).toBe(true);
    expect(p.getSegment(0).end.equals({ x: 3, y: 0, z: 0 })).toBe(true);

    const flat = p.toArray();
    expect(flat).toEqual([0, 0, 0, 3, 0, 0, 3, 4, 0]);
    const buf = new Float32Array(9);
    p.toArray(buf);
    expect(Polyline3D.fromArray(buf).equals(p)).toBe(true);
    expect(p.isFinite()).toBe(true);
    expect(p.toString()).toContain("Polyline3D(");

    p.clear();
    expect(p.isEmpty()).toBe(true);
  });

  it("evaluates open and closed 3D polylines with exact O(log N) arc-length lookup", () => {
    const p = new Polyline3D(
      [
        { x: 0, y: 0, z: 0 },
        { x: 2, y: 0, z: 0 },
        { x: 2, y: 0, z: 8 },
      ],
      false,
    );
    expect(p.length()).toBeCloseTo(10, 9);
    expect(p.at(0.5).approxEquals({ x: 2, y: 0, z: 0 })).toBe(true);
    expect(p.atArcLength(5).approxEquals({ x: 2, y: 0, z: 3 })).toBe(true);
    expect(p.atNormalizedArcLength(0.5).approxEquals({ x: 2, y: 0, z: 3 })).toBe(true);
    expect(p.getTangentAtArcLength(6).approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);

    const t5 = p.arcLengthToParameter(5);
    expect(p.parameterToArcLength(t5)).toBeCloseTo(5, 9);
    expect(p.at(t5).approxEquals({ x: 2, y: 0, z: 3 })).toBe(true);

    // Closed loop in 3D
    const loop = new Polyline3D(
      [
        { x: 0, y: 0, z: 0 },
        { x: 2, y: 0, z: 0 },
        { x: 2, y: 2, z: 0 },
        { x: 0, y: 2, z: 0 },
      ],
      true,
    );
    expect(loop.segmentCount()).toBe(4);
    expect(loop.length()).toBeCloseTo(8, 9);
    expect(loop.atArcLength(7).approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);
    expect(loop.at(1).approxEquals({ x: 0, y: 0, z: 0 })).toBe(true);

    const flippedLoop = Polyline3D.flip(loop);
    expect(flippedLoop.points[0].equals({ x: 0, y: 0, z: 0 })).toBe(true);
    expect(flippedLoop.points[1].equals({ x: 0, y: 2, z: 0 })).toBe(true);
  });

  it("supports bounds, sampling, 3D simplification, transforms, and closest-point queries", () => {
    const p = new Polyline3D([
      { x: 0, y: 0, z: 0 },
      { x: 2, y: 0.02, z: 0.02 },
      { x: 4, y: 0, z: 0 },
      { x: 4, y: 0, z: 4 },
    ]);
    expect(p.getBounds().equals(new AABB3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 0.02, z: 4 }))).toBe(
      true,
    );

    const simplified = Polyline3D.simplify(p, 0.1);
    expect(simplified.pointCount()).toBe(3);

    const samples = simplified.sampleByArcLength(4);
    expect(samples).toHaveLength(5);
    expect(samples[2].approxEquals({ x: 4, y: 0, z: 0 })).toBe(true);

    const q = new Vec3(2, 3, 0);
    expect(simplified.closestPointToPoint(q).approxEquals({ x: 2, y: 0, z: 0 })).toBe(true);
    expect(simplified.distanceToPoint(q)).toBeCloseTo(3, 9);
    expect(simplified.closestPointToPointArcLength(q)).toBeCloseTo(2, 9);

    const trs = new Transform3D(
      { x: 1, y: 2, z: 3 },
      Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
      { x: 2, y: 2, z: 2 },
    );
    const byTrs = Polyline3D.transformByTransform3D(simplified, trs);
    const byMat = Polyline3D.transformByMat4(simplified, trs.toMat4(new Mat4()));
    expect(byTrs.approxEquals(byMat, 1e-6)).toBe(true);

    const rotated = Polyline3D.rotate(
      simplified,
      Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
    );
    expect(rotated.length()).toBeCloseTo(simplified.length(), 6);
  });
});
