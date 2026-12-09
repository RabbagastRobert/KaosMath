import { describe, expect, it } from "vitest";
import * as GeometryBarrel from "../../src/geometry/index.js";
import * as KaosMath from "../../src/index.js";

const {
  EPSILON,
  Vec2,
  Vec3,
  Mat2,
  Mat3,
  Mat4,
  Quat,
  Transform2D,
  Transform3D,
  Bezier2D,
  Bezier3D,
  Geometry2D,
  Geometry3D,
  Intersect2D,
  Intersect3D,
} = KaosMath;

const {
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
} = Geometry2D;

const {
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
  TriangleMesh,
  ConvexMesh,
} = Geometry3D;

describe("P3 Convention Harmonization & Test Hardening", () => {
  it("exports all public modules from root barrel and shares EPSILON", () => {
    expect(GeometryBarrel.Geometry2D).toBe(Geometry2D);
    expect(GeometryBarrel.Geometry3D).toBe(Geometry3D);
    expect("AABB2D" in KaosMath).toBe(false);
    expect("AABB3D" in KaosMath).toBe(false);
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

    // ConvexMesh is a solid volume (t = 0 inside), while TriangleMesh ray/segment queries are surface-only
    const boxConvex = ConvexMesh.fromAABB(box);
    expect(
      Intersect3D.segmentIntersectConvexMesh(segInside, boxConvex)?.equals({ x: 0, y: 0, z: 0 }),
    ).toBe(true);
    expect(Intersect3D.rayIntersectConvexMesh(r3, boxConvex)?.equals({ x: 0, y: 0, z: 0 })).toBe(
      true,
    );

    const boxMesh = TriangleMesh.fromAABB(box);
    expect(Intersect3D.segmentIntersectsTriangleMesh(segInside, boxMesh)).toBe(true);
    expect(Intersect3D.segmentIntersectTriangleMesh(segInside, boxMesh)).toBeNull();
    expect(
      Intersect3D.rayIntersectTriangleMesh(r3, boxMesh)?.approxEquals({ x: 2, y: 0, z: 0 }),
    ).toBe(true);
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

  it("computes exact Euclidean Frustum.distanceToPoint and distanceToPointSq (finite & infinite-far)", () => {
    // Unit frustum [-1, 1]^3: inside, face, edge, and corner cases
    expect(Frustum.distanceToPoint(Frustum.UNIT, { x: 0, y: 0, z: 0 })).toBe(0);
    expect(Frustum.distanceToPointSq(Frustum.UNIT, { x: 1, y: 0, z: 0 })).toBe(0);
    expect(Frustum.distanceToPoint(Frustum.UNIT, { x: 3, y: 0, z: 0 })).toBeCloseTo(2, 6);
    expect(Frustum.distanceToPointSq(Frustum.UNIT, { x: 3, y: 0, z: 0 })).toBeCloseTo(4, 6);
    expect(Frustum.distanceToPoint(Frustum.UNIT, { x: 2, y: 2, z: 0 })).toBeCloseTo(Math.SQRT2, 6);
    expect(Frustum.distanceToPointSq(Frustum.UNIT, { x: 2, y: 2, z: 0 })).toBeCloseTo(2, 6);
    expect(Frustum.distanceToPoint(Frustum.UNIT, { x: 2, y: 2, z: 2 })).toBeCloseTo(
      Math.sqrt(3),
      6,
    );
    expect(Frustum.distanceToPointSq(Frustum.UNIT, { x: 2, y: 2, z: 2 })).toBeCloseTo(3, 6);

    // Infinite-far reversed-Z perspective frustum (fovY = 90°, aspect = 1, near = 1 -> near quad is [-1,1]^2 at z = -1)
    const infProj = Mat4.perspectiveReversedZO(Math.PI / 2, 1, 1, Number.POSITIVE_INFINITY);
    const infFrustum = Frustum.fromMat4ReversedZO(infProj);
    // Inside deep in frustum
    expect(infFrustum.distanceToPoint({ x: 0, y: 0, z: -100 })).toBe(0);
    // Directly behind near plane
    expect(infFrustum.distanceToPoint({ x: 0, y: 0, z: 1 })).toBeCloseTo(2, 6);
    // Closest point on the top-right edge ray (t, t, -t), t >= 1, from (2, 2, 0) is (4/3, 4/3, -4/3): distSq = 8/3
    expect(infFrustum.distanceToPointSq({ x: 2, y: 2, z: 0 })).toBeCloseTo(8 / 3, 6);
    expect(infFrustum.distanceToPoint({ x: 2, y: 2, z: 0 })).toBeCloseTo(Math.sqrt(8 / 3), 6);
    // Behind near top-right corner (1, 1, -1) from (2, 2, 2): distSq = 1 + 1 + 9 = 11
    expect(infFrustum.distanceToPointSq({ x: 2, y: 2, z: 2 })).toBeCloseTo(11, 6);
    expect(infFrustum.distanceToPoint({ x: 2, y: 2, z: 2 })).toBeCloseTo(Math.sqrt(11), 6);
    // Outside right 45° side plane (x + z = 0) at (12, 0, -10): perp distance = (12 - 10) / sqrt(2) = sqrt(2)
    expect(infFrustum.distanceToPointSq({ x: 12, y: 0, z: -10 })).toBeCloseTo(2, 5);
    expect(infFrustum.distanceToPoint({ x: 12, y: 0, z: -10 })).toBeCloseTo(Math.SQRT2, 5);
  });

  it("guards static Mat2/Mat3/Mat4.invert and Plane.transformByMat4 against near-singular and NaN matrices", () => {
    const tiny2 = new Mat2(1e-160, 0, 0, 1e-160);
    const nan2 = new Mat2(Number.NaN, 0, 0, 1);
    expect(Mat2.invert(tiny2).equals(Mat2.ZERO)).toBe(true);
    expect(Mat2.invert(nan2).equals(Mat2.ZERO)).toBe(true);

    const tiny3 = Mat3.fromScaling(1e-120, 1e-120, 1e-120);
    const nan3 = new Mat3(Number.NaN, 0, 0, 0, 1, 0, 0, 0, 1);
    expect(Mat3.invert(tiny3).equals(Mat3.ZERO)).toBe(true);
    expect(Mat3.invert(nan3).equals(Mat3.ZERO)).toBe(true);

    const tiny4 = Mat4.fromScaling(1e-100, 1e-100, 1e-100);
    const nan4 = new Mat4();
    nan4.m00 = Number.NaN;
    expect(Mat4.invert(tiny4).equals(Mat4.ZERO)).toBe(true);
    expect(Mat4.invert(nan4).equals(Mat4.ZERO)).toBe(true);

    const plane = new Plane({ x: 0, y: 1, z: 0 }, -2);
    const orig = plane.clone();
    plane.transformByMat4(tiny4);
    expect(plane.equals(orig)).toBe(true);
    plane.transformByMat4(nan4);
    expect(plane.equals(orig)).toBe(true);
  });

  it("avoids false t = 0 hits on open concave TriangleMesh ray/segment queries", () => {
    // 5-sided open room (missing +Z face) around [-2, 2]^3; origin (0,0,0) has high winding number (> 0.5)
    const fullBox = TriangleMesh.fromAABB(
      new AABB3D({ x: -2, y: -2, z: -2 }, { x: 2, y: 2, z: 2 }),
    );
    const keptIndices: number[] = [];
    const pos = fullBox.positions;
    const idx = fullBox.indices;
    for (let i = 0; i < idx.length; i += 3) {
      const i0 = idx[i];
      const i1 = idx[i + 1];
      const i2 = idx[i + 2];
      // Drop the two triangles on the +Z face (all 3 vertices have z === 2)
      if (pos[i0 * 3 + 2] === 2 && pos[i1 * 3 + 2] === 2 && pos[i2 * 3 + 2] === 2) {
        continue;
      }
      keptIndices.push(i0, i1, i2);
    }
    const openRoom = new TriangleMesh(pos, new Uint32Array(keptIndices));
    expect(openRoom.isClosed()).toBe(false);

    // Ray pointing out through the open +Z doorway must miss (null), not falsely hit at origin
    const rayOut = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    expect(Intersect3D.rayIntersectTriangleMesh(rayOut, openRoom)).toBeNull();
    expect(
      Intersect3D.segmentIntersectTriangleMesh(
        new Segment3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 5 }),
        openRoom,
      ),
    ).toBeNull();

    // Ray pointing at the back -Z wall hits the wall at (0, 0, -2), not at origin
    const rayBack = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -1 });
    expect(
      Intersect3D.rayIntersectTriangleMesh(rayBack, openRoom)?.approxEquals({ x: 0, y: 0, z: -2 }),
    ).toBe(true);
  });

  it("matches Transform2D instance and static lerp tie-breaking at +/-PI", () => {
    const a = new Transform2D({ x: 0, y: 0 }, 0);
    const bPos = new Transform2D({ x: 0, y: 0 }, Math.PI);
    const bNeg = new Transform2D({ x: 0, y: 0 }, -Math.PI);

    const staticPos = Transform2D.lerp(a, bPos, 0.5);
    const instPos = a.clone().lerp(bPos, 0.5);
    expect(instPos.rotation).toBeCloseTo(staticPos.rotation, 12);
    expect(instPos.rotation).toBeCloseTo(Math.PI / 2, 12);

    const staticNeg = Transform2D.lerp(a, bNeg, 0.5);
    const instNeg = a.clone().lerp(bNeg, 0.5);
    expect(instNeg.rotation).toBeCloseTo(staticNeg.rotation, 12);
    expect(instNeg.rotation).toBeCloseTo(-Math.PI / 2, 12);
  });

  it("enforces out-always-last on maxFarDistance methods (Frustum, ConvexMesh, TriangleMesh)", () => {
    const infFrustum = Frustum.fromMat4ReversedZO(
      Mat4.perspectiveReversedZO(Math.PI / 2, 1, 1, Number.POSITIVE_INFINITY),
    );

    const cornersOut: [
      KaosMath.Vec3,
      KaosMath.Vec3,
      KaosMath.Vec3,
      KaosMath.Vec3,
      KaosMath.Vec3,
      KaosMath.Vec3,
      KaosMath.Vec3,
      KaosMath.Vec3,
    ] = [
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
      new Vec3(),
    ];
    expect(infFrustum.getCorners(9, cornersOut)).toBe(cornersOut);
    expect(cornersOut[4].z).toBeCloseTo(-10, 5);

    const boundsOut = new AABB3D();
    expect(infFrustum.getBounds(9, boundsOut)).toBe(boundsOut);
    expect(boundsOut.min.z).toBeCloseTo(-10, 5);

    const supOut = new Vec3();
    expect(infFrustum.getSupport(new Vec3(1, 1, -1), 9, supOut)).toBe(supOut);
    expect(supOut.approxEquals({ x: 10, y: 10, z: -10 }, 1e-4)).toBe(true);

    const convexOut = new ConvexMesh();
    expect(ConvexMesh.fromFrustum(infFrustum, 9, convexOut)).toBe(convexOut);
    expect(convexOut.isEmpty()).toBe(false);

    const triOut = new TriangleMesh();
    expect(TriangleMesh.fromFrustum(infFrustum, 9, triOut)).toBe(triOut);
    expect(triOut.isEmpty()).toBe(false);
  });
});
