import { describe, expect, it } from "vitest";
import * as KaosMath from "../../src/index.js";

const {
  EPSILON,
  Vec2,
  Vec3,
  Mat4,
  Quat,
  Transform2D,
  Transform3D,
  AABB2D,
  Circle,
  OBB2D,
  Capsule2D,
  OrientedCapsule2D,
  Ellipse,
  Polygon,
  Triangle2D,
  Segment2D,
  Ray2D,
  Bezier2D,
  AABB3D,
  Sphere,
  OBB3D,
  Capsule3D,
  OrientedCapsule3D,
  Cylinder,
  Cone,
  Plane,
  Frustum,
  Triangle3D,
  Segment3D,
  Ray3D,
  Bezier3D,
  TriangleMesh,
  ConvexMesh,
  Intersect2D,
  Intersect3D,
} = KaosMath;

describe("P3 Convention Harmonization & Test Hardening", () => {
  it("exports all public modules from root barrel and shares EPSILON", () => {
    expect(Vec2.EPSILON).toBe(EPSILON);
    expect(Vec3.EPSILON).toBe(EPSILON);
    expect(Mat4.EPSILON).toBe(EPSILON);
    expect(Quat.EPSILON).toBe(EPSILON);
    expect(Plane.EPSILON).toBe(EPSILON);
    expect(Frustum.EPSILON).toBe(EPSILON);
    expect(TriangleMesh.EPSILON).toBe(EPSILON);
  });

  it("harmonizes Mat4.transformVector vs normalized Mat4.transformDirection", () => {
    const m = Mat4.fromTRS(
      new Vec3(10, 20, 30),
      Quat.fromAxisAngle(Vec3.UP, Math.PI / 2),
      new Vec3(3, 4, 5),
    );
    const v = new Vec3(1, 0, 0);
    // transformVector includes scale + rotation, ignores translation
    expect(m.transformVector(v).approxEquals({ x: 0, y: 0, z: -3 })).toBe(true);
    // transformDirection normalizes result
    expect(m.transformDirection(v).approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);
    // Zero vector safely produces zero vector (no NaN)
    expect(m.transformDirection(Vec3.ZERO).equals(Vec3.ZERO)).toBe(true);
  });

  it("harmonizes Plane unsigned distanceToPoint, signedDistanceToPoint, and distanceToPointSq", () => {
    const p = new Plane(Vec3.UP, -3); // y = 3
    expect(p.signedDistanceToPoint({ x: 0, y: 5, z: 0 })).toBe(2);
    expect(p.signedDistanceToPoint({ x: 0, y: 1, z: 0 })).toBe(-2);
    expect(p.distanceToPoint({ x: 0, y: 5, z: 0 })).toBe(2);
    expect(p.distanceToPoint({ x: 0, y: 1, z: 0 })).toBe(2);
    expect(p.distanceToPointSq({ x: 0, y: 1, z: 0 })).toBe(4);
  });

  it("enforces out-always-last on Transform2D.toMat4, Bezier2D/3D, Intersect3D.*IntersectBezier, and Polygon.fromArray", () => {
    const t2 = new Transform2D({ x: 3, y: 4 }, 0, { x: 2, y: 2 });
    const m4Out = new Mat4();
    expect(t2.toMat4(7, m4Out)).toBe(m4Out);
    expect(m4Out.m23).toBe(7);

    const b2 = new Bezier2D({ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 2, y: 0 }, { x: 3, y: 0 });
    const v2Out = new Vec2();
    expect(b2.atArcLength(1.5, 32, v2Out)).toBe(v2Out);
    expect(v2Out.x).toBeCloseTo(1.5, 4);
    expect(b2.closestPointToPoint({ x: 1.5, y: 2 }, 32, v2Out)).toBe(v2Out);
    expect(v2Out.approxEquals({ x: 1.5, y: 0 }, 1e-4)).toBe(true);

    const b3 = new Bezier3D(
      { x: 0, y: 0, z: 0 },
      { x: 1, y: 0, z: 0 },
      { x: 2, y: 0, z: 0 },
      { x: 3, y: 0, z: 0 },
    );
    const v3Out = new Vec3();
    expect(b3.atArcLength(1.5, 32, v3Out)).toBe(v3Out);
    expect(v3Out.x).toBeCloseTo(1.5, 4);
    expect(b3.closestPointToPoint({ x: 1.5, y: 2, z: 0 }, 32, v3Out)).toBe(v3Out);
    expect(v3Out.approxEquals({ x: 1.5, y: 0, z: 0 }, 1e-4)).toBe(true);

    const hit = Intersect3D.rayIntersectBezier(
      new Ray3D({ x: 1.5, y: 5, z: 0 }, { x: 0, y: -1, z: 0 }),
      b3,
      1e-3,
      v3Out,
    );
    expect(hit).toBe(v3Out);
    expect(v3Out.approxEquals({ x: 1.5, y: 0, z: 0 }, 1e-2)).toBe(true);

    // Polygon.fromArray(array, offset, count)
    const poly = Polygon.fromArray([99, 99, 0, 0, 2, 0, 2, 2, 88, 88], 2, 3);
    expect(poly.vertexCount()).toBe(3);
    expect(poly.vertices[0].equals({ x: 0, y: 0 })).toBe(true);
    expect(poly.vertices[2].equals({ x: 2, y: 2 })).toBe(true);
  });

  it("standardizes ray/segment starting inside solid shapes to return t = 0 (origin/start)", () => {
    // 2D
    const r2 = new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 });
    expect(
      Intersect2D.rayIntersectCircle(r2, new Circle({ x: 0, y: 0 }, 5))?.equals({ x: 0, y: 0 }),
    ).toBe(true);
    expect(
      Intersect2D.rayIntersectAABB(r2, new AABB2D({ x: -2, y: -2 }, { x: 2, y: 2 }))?.equals({
        x: 0,
        y: 0,
      }),
    ).toBe(true);
    expect(
      Intersect2D.rayIntersectOBB(r2, new OBB2D({ x: 0, y: 0 }, { x: 2, y: 2 }, 0.3))?.approxEquals(
        { x: 0, y: 0 },
      ),
    ).toBe(true);
    expect(
      Intersect2D.rayIntersectTriangle(
        new Ray2D({ x: 0.5, y: 0.5 }, { x: 1, y: 0 }),
        new Triangle2D({ x: 0, y: 0 }, { x: 3, y: 0 }, { x: 0, y: 3 }),
      )?.equals({ x: 0.5, y: 0.5 }),
    ).toBe(true);

    // 3D
    const r3 = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
    const segInside = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 0.5, y: 0, z: 0 });
    const segExiting = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 0, z: 0 });

    const sph = new Sphere({ x: 0, y: 0, z: 0 }, 5);
    expect(Intersect3D.rayIntersectSphere(r3, sph)?.equals({ x: 0, y: 0, z: 0 })).toBe(true);
    expect(Intersect3D.segmentIntersectSphere(segInside, sph)?.equals({ x: 0, y: 0, z: 0 })).toBe(
      true,
    );
    expect(Intersect3D.segmentIntersectSphere(segExiting, sph)?.equals({ x: 0, y: 0, z: 0 })).toBe(
      true,
    );

    const box = new AABB3D({ x: -2, y: -2, z: -2 }, { x: 2, y: 2, z: 2 });
    expect(Intersect3D.rayIntersectAABB(r3, box)?.equals({ x: 0, y: 0, z: 0 })).toBe(true);
    expect(Intersect3D.segmentIntersectAABB(segInside, box)?.equals({ x: 0, y: 0, z: 0 })).toBe(
      true,
    );
    expect(Intersect3D.segmentIntersectAABB(segExiting, box)?.equals({ x: 0, y: 0, z: 0 })).toBe(
      true,
    );

    const cyl = new Cylinder({ x: 0, y: 0, z: 0 }, 3, 6);
    expect(Intersect3D.rayIntersectCylinder(r3, cyl)?.equals({ x: 0, y: 0, z: 0 })).toBe(true);
    expect(Intersect3D.segmentIntersectCylinder(segInside, cyl)?.equals({ x: 0, y: 0, z: 0 })).toBe(
      true,
    );
    expect(
      Intersect3D.segmentIntersectCylinder(segExiting, cyl)?.equals({ x: 0, y: 0, z: 0 }),
    ).toBe(true);

    const obb = new OBB3D({ x: 0, y: 0, z: 0 }, { x: 3, y: 3, z: 3 });
    expect(Intersect3D.rayIntersectOBB(r3, obb)?.equals({ x: 0, y: 0, z: 0 })).toBe(true);
    expect(Intersect3D.segmentIntersectOBB(segExiting, obb)?.equals({ x: 0, y: 0, z: 0 })).toBe(
      true,
    );

    // Closed TriangleMesh: fully enclosed segment now returns seg.start (consistent with segmentIntersectsTriangleMesh === true)
    const boxMesh = TriangleMesh.fromAABB(box);
    expect(Intersect3D.segmentIntersectsTriangleMesh(segInside, boxMesh)).toBe(true);
    expect(
      Intersect3D.segmentIntersectTriangleMesh(segInside, boxMesh)?.equals({ x: 0, y: 0, z: 0 }),
    ).toBe(true);
    expect(Intersect3D.rayIntersectTriangleMesh(r3, boxMesh)?.equals({ x: 0, y: 0, z: 0 })).toBe(
      true,
    );
  });

  it("provides uniform getBounds and distanceToPointSq across all bounded and solid shapes", () => {
    // 2D getBounds
    expect(
      new Circle({ x: 1, y: 2 }, 3)
        .getBounds()
        .equals(new AABB2D({ x: -2, y: -1 }, { x: 4, y: 5 })),
    ).toBe(true);
    expect(
      new AABB2D({ x: 1, y: 2 }, { x: 3, y: 4 })
        .getBounds()
        .equals(new AABB2D({ x: 1, y: 2 }, { x: 3, y: 4 })),
    ).toBe(true);
    expect(
      new Triangle2D({ x: 0, y: 1 }, { x: 3, y: 0 }, { x: 1, y: 4 })
        .getBounds()
        .equals(new AABB2D({ x: 0, y: 0 }, { x: 3, y: 4 })),
    ).toBe(true);
    expect(
      new Segment2D({ x: 2, y: -1 }, { x: -3, y: 5 })
        .getBounds()
        .equals(new AABB2D({ x: -3, y: -1 }, { x: 2, y: 5 })),
    ).toBe(true);

    // 3D getBounds
    expect(
      new Sphere({ x: 1, y: 2, z: 3 }, 2)
        .getBounds()
        .equals(new AABB3D({ x: -1, y: 0, z: 1 }, { x: 3, y: 4, z: 5 })),
    ).toBe(true);
    expect(
      new AABB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 2, z: 3 })
        .getBounds()
        .equals(new AABB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 2, z: 3 })),
    ).toBe(true);
    expect(
      new Cylinder({ x: 0, y: 0, z: 0 }, 2, 6)
        .getBounds()
        .equals(new AABB3D({ x: -2, y: -3, z: -2 }, { x: 2, y: 3, z: 2 })),
    ).toBe(true);
    expect(
      new Triangle3D({ x: 0, y: 1, z: -2 }, { x: 3, y: 0, z: 4 }, { x: -1, y: 5, z: 0 })
        .getBounds()
        .equals(new AABB3D({ x: -1, y: 0, z: -2 }, { x: 3, y: 5, z: 4 })),
    ).toBe(true);
    expect(
      new Segment3D({ x: 1, y: 2, z: 3 }, { x: -1, y: 5, z: 0 })
        .getBounds()
        .equals(new AABB3D({ x: -1, y: 2, z: 0 }, { x: 1, y: 5, z: 3 })),
    ).toBe(true);

    // distanceToPointSq consistency
    const p2 = new Vec2(5, 0);
    expect(new AABB2D({ x: -1, y: -1 }, { x: 1, y: 1 }).distanceToPointSq(p2)).toBeCloseTo(16, 6);
    expect(new Circle({ x: 0, y: 0 }, 2).distanceToPointSq(p2)).toBeCloseTo(9, 6);
    expect(new OBB2D({ x: 0, y: 0 }, { x: 1, y: 1 }).distanceToPointSq(p2)).toBeCloseTo(16, 6);
    expect(new Capsule2D({ x: 0, y: -1 }, { x: 0, y: 1 }, 1).distanceToPointSq(p2)).toBeCloseTo(
      16,
      6,
    );
    expect(new OrientedCapsule2D({ x: 0, y: 0 }, 1, 1, 0).distanceToPointSq(p2)).toBeCloseTo(16, 6);
    expect(new Ellipse({ x: 0, y: 0 }, 2, 1, 0).distanceToPointSq(p2)).toBeCloseTo(9, 6);
    expect(
      Polygon.fromAABB(new AABB2D({ x: -1, y: -1 }, { x: 1, y: 1 })).distanceToPointSq(p2),
    ).toBeCloseTo(16, 6);
    expect(
      new Triangle2D({ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 0, y: 1 }).distanceToPointSq(p2),
    ).toBeCloseTo(16, 6);

    const p3 = new Vec3(5, 0, 0);
    expect(
      new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }).distanceToPointSq(p3),
    ).toBeCloseTo(16, 6);
    expect(new Sphere({ x: 0, y: 0, z: 0 }, 2).distanceToPointSq(p3)).toBeCloseTo(9, 6);
    expect(new OBB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }).distanceToPointSq(p3)).toBeCloseTo(
      16,
      6,
    );
    expect(
      new Capsule3D({ x: 0, y: -1, z: 0 }, { x: 0, y: 1, z: 0 }, 1).distanceToPointSq(p3),
    ).toBeCloseTo(16, 6);
    expect(new OrientedCapsule3D({ x: 0, y: 0, z: 0 }, 1, 1).distanceToPointSq(p3)).toBeCloseTo(
      16,
      6,
    );
    expect(new Cylinder({ x: 0, y: 0, z: 0 }, 1, 2).distanceToPointSq(p3)).toBeCloseTo(16, 6);
    expect(
      new Cone({ x: 0, y: 1, z: 0 }, { x: 0, y: -1, z: 0 }, 1, 1).distanceToPointSq(p3),
    ).toBeCloseTo(16, 6);
    expect(Frustum.distanceToPointSq(Frustum.UNIT, p3)).toBeCloseTo(16, 6);
    expect(
      new Triangle3D(
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 0, z: 0 },
        { x: 0, y: 1, z: 0 },
      ).distanceToPointSq(p3),
    ).toBeCloseTo(16, 6);
    expect(
      TriangleMesh.fromAABB(
        new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }),
      ).distanceToPointSq(p3),
    ).toBeCloseTo(16, 6);
    expect(
      ConvexMesh.fromAABB(
        new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }),
      ).distanceToPointSq(p3),
    ).toBeCloseTo(16, 6);
  });

  it("hardens extreme scales (1e-4 to 1e5), degenerate hulls/triangles, and Float32 round-trips", () => {
    // Extreme small & large scales
    for (const s of [1e-4, 1e5]) {
      const a = ConvexMesh.fromAABB(new AABB3D({ x: -s, y: -s, z: -s }, { x: s, y: s, z: s }));
      const bHit = ConvexMesh.fromAABB(
        new AABB3D({ x: 0.5 * s, y: -s, z: -s }, { x: 2.5 * s, y: s, z: s }),
      );
      const bMiss = ConvexMesh.fromAABB(
        new AABB3D({ x: 2 * s, y: -s, z: -s }, { x: 4 * s, y: s, z: s }),
      );
      expect(Intersect3D.convexMeshIntersectsConvexMesh(a, bHit)).toBe(true);
      expect(Intersect3D.convexMeshIntersectsConvexMesh(a, bMiss)).toBe(false);
    }

    // Degenerate coplanar / collinear points produce empty ConvexMesh safely (no NaN / throw)
    const coplanar = ConvexMesh.fromPoints([
      { x: 0, y: 0, z: 0 },
      { x: 1, y: 0, z: 0 },
      { x: 0, y: 1, z: 0 },
      { x: 1, y: 1, z: 0 },
    ]);
    expect(coplanar.isEmpty()).toBe(true);

    // Degenerate collapsed triangle distanceToPointSq has no NaN
    const collapsed = new Triangle3D(
      { x: 1, y: 2, z: 3 },
      { x: 1, y: 2, z: 3 },
      { x: 1, y: 2, z: 3 },
    );
    expect(collapsed.distanceToPointSq({ x: 4, y: 2, z: 3 })).toBeCloseTo(9, 6);

    // Float32 round-trip precision for Transform3D & Mat4
    const t = new Transform3D(
      { x: 12.5, y: -3.25, z: 7.75 },
      Quat.fromAxisAngle(new Vec3(1, 2, 3).normalize(), 0.9),
      { x: 1.5, y: 2, z: 0.5 },
    );
    const f32 = new Float32Array(Transform3D.STRIDE);
    t.toArray(f32);
    const tBack = Transform3D.fromArray(f32);
    expect(tBack.approxEquals(t, 1e-5)).toBe(true);
  });
});
