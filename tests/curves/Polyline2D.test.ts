import { describe, expect, it } from "vitest";
import { AABB2D } from "../../src/geometry/2d/index.js";
import { Mat3, Polyline2D, Transform2D, Vec2 } from "../../src/index.js";

describe("Polyline2D", () => {
  it("handles empty, single-point, mutators, serialization, and equality", () => {
    const empty = new Polyline2D();
    expect(empty.isEmpty()).toBe(true);
    expect(empty.pointCount()).toBe(0);
    expect(empty.segmentCount()).toBe(0);
    expect(empty.length()).toBe(0);
    expect(empty.at(0.5).equals({ x: 0, y: 0 })).toBe(true);
    expect(empty.atArcLength(1).equals({ x: 0, y: 0 })).toBe(true);
    expect(empty.getTangent(0.5).equals({ x: 0, y: 0 })).toBe(true);
    expect(empty.getBounds().isEmpty()).toBe(true);
    expect(empty.distanceToPointSq({ x: 1, y: 2 })).toBe(Infinity);
    expect(empty.equals(Polyline2D.EMPTY)).toBe(true);
    expect(Object.isFrozen(Polyline2D.EMPTY)).toBe(true);

    const single = new Polyline2D([{ x: 3, y: 4 }]);
    expect(single.segmentCount()).toBe(0);
    expect(single.length()).toBe(0);
    expect(single.at(0.5).equals({ x: 3, y: 4 })).toBe(true);
    expect(single.atArcLength(5).equals({ x: 3, y: 4 })).toBe(true);
    expect(single.closestPointToPoint({ x: 0, y: 0 }).equals({ x: 3, y: 4 })).toBe(true);
    expect(single.distanceToPoint({ x: 0, y: 0 })).toBeCloseTo(5, 9);

    const p = new Polyline2D();
    p.addPoint({ x: 0, y: 0 })
      .addPoint({ x: 3, y: 0 })
      .addPoint({ x: 3, y: 4 })
      .insertPoint(1, { x: 1, y: 0 })
      .removePoint(1)
      .setPoint(2, { x: 3, y: 4 });
    expect(p.pointCount()).toBe(3);
    expect(p.segmentCount()).toBe(2);
    expect(p.getPoint(1).equals({ x: 3, y: 0 })).toBe(true);
    expect(p.getSegment(1).start.equals({ x: 3, y: 0 })).toBe(true);
    expect(p.getSegment(1).end.equals({ x: 3, y: 4 })).toBe(true);

    const flat = p.toArray();
    expect(flat).toEqual([0, 0, 3, 0, 3, 4]);
    const buf = new Float32Array(6);
    p.toArray(buf);
    const restored = Polyline2D.fromArray(buf);
    expect(restored.equals(p)).toBe(true);
    expect(restored.approxEquals(p)).toBe(true);
    expect(p.isFinite()).toBe(true);
    expect(p.toString()).toContain("Polyline2D(");

    p.clear();
    expect(p.isEmpty()).toBe(true);
  });

  it("evaluates open and closed polylines with exact O(log N) arc-length lookup", () => {
    // Open L-shape: segment 0 length = 2, segment 1 length = 8 -> total length = 10
    const open = new Polyline2D(
      [
        { x: 0, y: 0 },
        { x: 2, y: 0 },
        { x: 2, y: 8 },
      ],
      false,
    );
    expect(open.length()).toBeCloseTo(10, 9);
    expect(Array.from(open.getArcLengths())).toEqual([0, 2, 10]);

    // Uniform parameter t=0.5 is the corner (2, 0), whereas arc-length s=5 is at (2, 3)
    expect(open.at(0.5).approxEquals({ x: 2, y: 0 })).toBe(true);
    expect(open.atArcLength(5).approxEquals({ x: 2, y: 3 })).toBe(true);
    expect(open.atNormalizedArcLength(0.5).approxEquals({ x: 2, y: 3 })).toBe(true);
    expect(open.atArcLength(-5).approxEquals({ x: 0, y: 0 })).toBe(true);
    expect(open.atArcLength(99).approxEquals({ x: 2, y: 8 })).toBe(true);

    // Round-trip parameter <-> arc length
    const tFor5 = open.arcLengthToParameter(5);
    expect(tFor5).toBeCloseTo(0.5 + (3 / 8) * 0.5, 9);
    expect(open.parameterToArcLength(tFor5)).toBeCloseTo(5, 9);
    expect(open.at(tFor5).approxEquals({ x: 2, y: 3 })).toBe(true);

    // Tangent & normal
    expect(open.getTangent(0.25).approxEquals({ x: 1, y: 0 })).toBe(true);
    expect(open.getNormal(0.25).approxEquals({ x: 0, y: 1 })).toBe(true);
    expect(open.getTangentAtArcLength(6).approxEquals({ x: 0, y: 1 })).toBe(true);
    expect(open.getNormalAtArcLength(6).approxEquals({ x: -1, y: 0 })).toBe(true);

    // Closed square of side 2 -> perimeter 8, 4 segments
    const square = new Polyline2D(
      [
        { x: 0, y: 0 },
        { x: 2, y: 0 },
        { x: 2, y: 2 },
        { x: 0, y: 2 },
      ],
      true,
    );
    expect(square.segmentCount()).toBe(4);
    expect(square.length()).toBeCloseTo(8, 9);
    expect(square.at(0).approxEquals({ x: 0, y: 0 })).toBe(true);
    expect(square.at(1).approxEquals({ x: 0, y: 0 })).toBe(true);
    expect(square.atArcLength(7).approxEquals({ x: 0, y: 1 })).toBe(true);
    expect(square.atArcLength(8).approxEquals({ x: 0, y: 0 })).toBe(true);

    // Cache invalidation after direct point mutation
    square.points[1].x = 4;
    square.invalidateArcLengthCache();
    expect(square.length()).toBeGreaterThan(8);
  });

  it("supports bounds, sampling, simplification, transforms, and closest-point queries", () => {
    const p = new Polyline2D([
      { x: 0, y: 0 },
      { x: 2, y: 0.05 },
      { x: 4, y: 0 },
      { x: 4, y: 4 },
    ]);
    expect(p.getBounds().equals(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 4 }))).toBe(true);

    const sampledUniform = p.sample(4);
    expect(sampledUniform).toHaveLength(5);
    const sampledArc = p.sampleByArcLength(8);
    expect(sampledArc).toHaveLength(9);
    // Consecutive arc-length samples have uniform chord length on straight sections
    const total = p.length();
    expect(sampledArc[8].approxEquals({ x: 4, y: 4 })).toBe(true);
    expect(sampledArc[0].approxEquals({ x: 0, y: 0 })).toBe(true);
    expect(total).toBeGreaterThan(8);

    // RDP simplification removes nearly-collinear point (2, 0.05)
    const simplified = Polyline2D.simplify(p, 0.1);
    expect(simplified.pointCount()).toBe(3);
    expect(simplified.points[1].approxEquals({ x: 4, y: 0 })).toBe(true);

    // Closest point & distance
    const q = new Vec2(2, 2);
    const closest = simplified.closestPointToPoint(q);
    expect(closest.approxEquals({ x: 2, y: 0 })).toBe(true);
    expect(simplified.distanceToPoint(q)).toBeCloseTo(2, 9);
    expect(simplified.distanceToPointSq(q)).toBeCloseTo(4, 9);
    expect(simplified.closestPointToPointArcLength(q)).toBeCloseTo(2, 9);
    expect(simplified.at(simplified.closestPointToPointParameter(q)).approxEquals(closest)).toBe(
      true,
    );

    // Transforms & flip
    const flipped = Polyline2D.flip(simplified);
    expect(flipped.points[0].approxEquals({ x: 4, y: 4 })).toBe(true);
    expect(flipped.points[2].approxEquals({ x: 0, y: 0 })).toBe(true);

    const translated = Polyline2D.translate(simplified, { x: 10, y: -5 });
    expect(translated.length()).toBeCloseTo(simplified.length(), 9);
    expect(translated.points[0].approxEquals({ x: 10, y: -5 })).toBe(true);

    const scaled = Polyline2D.scale(simplified, 2);
    expect(scaled.length()).toBeCloseTo(simplified.length() * 2, 9);

    const rotated = Polyline2D.rotate(simplified, Math.PI / 2);
    expect(rotated.points[1].approxEquals({ x: 0, y: 4 }, 1e-6)).toBe(true);

    const trs = new Transform2D({ x: 1, y: 2 }, Math.PI / 2, { x: 2, y: 2 });
    const byTrs = Polyline2D.transformByTransform2D(simplified, trs);
    const byMat = Polyline2D.transformByMat3(simplified, trs.toMat3(new Mat3()));
    expect(byTrs.approxEquals(byMat, 1e-6)).toBe(true);

    // Plain ReadonlyPolyline2D static API works without class instance
    const plain = {
      points: [
        { x: 0, y: 0 },
        { x: 3, y: 4 },
      ],
      closed: false,
    };
    expect(Polyline2D.length(plain)).toBeCloseTo(5, 9);
    expect(Polyline2D.atArcLength(plain, 2.5).approxEquals({ x: 1.5, y: 2 })).toBe(true);
  });
});
