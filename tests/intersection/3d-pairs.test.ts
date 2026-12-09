import { describe, expect, it } from "vitest";
import {
  AABB3D,
  Capsule3D,
  Cone,
  ConvexMesh,
  Cylinder,
  Frustum,
  Line3D,
  OBB3D,
  OrientedCapsule3D,
  OrientedCylinder,
  Plane,
  Ray3D,
  Segment3D,
  Sphere,
  Triangle3D,
  TriangleMesh,
} from "../../src/geometry/3d/index.js";
import { Bezier3D, Intersect3D, Mat4, Quat, Vec3 } from "../../src/index.js";

describe("Intersect3D missing pairs, OrientedCylinder, and exact Frustum", () => {
  it("supports all 10 new Cone pairs and segmentIntersectCone", () => {
    // Cone with apex at (0, 2, 0), pointing -Y, height 2, radius 1 (base at y = 0)
    const cone = new Cone(new Vec3(0, 2, 0), new Vec3(0, -1, 0), 2, 1);

    expect(
      Intersect3D.coneIntersectsAABB(
        cone,
        new AABB3D(new Vec3(-0.5, 0, -0.5), new Vec3(0.5, 1, 0.5)),
      ),
    ).toBe(true);
    expect(
      Intersect3D.coneIntersectsAABB(cone, new AABB3D(new Vec3(3, 0, 0), new Vec3(4, 1, 1))),
    ).toBe(false);

    expect(
      Intersect3D.coneIntersectsOBB(cone, new OBB3D(new Vec3(0, 0.5, 0), new Vec3(0.5, 0.5, 0.5))),
    ).toBe(true);
    expect(
      Intersect3D.coneIntersectsOBB(cone, new OBB3D(new Vec3(5, 0.5, 0), new Vec3(0.5, 0.5, 0.5))),
    ).toBe(false);

    expect(
      Intersect3D.coneIntersectsCapsule(
        cone,
        new Capsule3D(new Vec3(0, 0, 0), new Vec3(0, 1, 0), 0.2),
      ),
    ).toBe(true);
    expect(
      Intersect3D.coneIntersectsCapsule(
        cone,
        new Capsule3D(new Vec3(4, 0, 0), new Vec3(4, 1, 0), 0.2),
      ),
    ).toBe(false);

    expect(
      Intersect3D.coneIntersectsOrientedCapsule(
        cone,
        new OrientedCapsule3D(new Vec3(0, 0.5, 0), 0.5, 0.2),
      ),
    ).toBe(true);
    expect(
      Intersect3D.coneIntersectsOrientedCapsule(
        cone,
        new OrientedCapsule3D(new Vec3(4, 0.5, 0), 0.5, 0.2),
      ),
    ).toBe(false);

    expect(
      Intersect3D.coneIntersectsCylinder(cone, new Cylinder(new Vec3(0, 0.5, 0), 0.5, 1)),
    ).toBe(true);
    expect(
      Intersect3D.coneIntersectsCylinder(cone, new Cylinder(new Vec3(5, 0.5, 0), 0.5, 1)),
    ).toBe(false);

    expect(
      Intersect3D.coneIntersectsCone(cone, new Cone(new Vec3(0.5, 2, 0), new Vec3(0, -1, 0), 2, 1)),
    ).toBe(true);
    expect(
      Intersect3D.coneIntersectsCone(cone, new Cone(new Vec3(5, 2, 0), new Vec3(0, -1, 0), 2, 1)),
    ).toBe(false);

    expect(Intersect3D.coneIntersectsPlane(cone, new Plane(Vec3.UNIT_Y, -1))).toBe(true);
    expect(Intersect3D.coneIntersectsPlane(cone, new Plane(Vec3.UNIT_Y, -5))).toBe(false);

    const triHit = new Triangle3D(new Vec3(-1, 0.5, -1), new Vec3(1, 0.5, -1), new Vec3(0, 0.5, 1));
    const triMiss = new Triangle3D(
      new Vec3(3, 0.5, -1),
      new Vec3(4, 0.5, -1),
      new Vec3(3.5, 0.5, 1),
    );
    expect(Intersect3D.coneIntersectsTriangle(cone, triHit)).toBe(true);
    expect(Intersect3D.coneIntersectsTriangle(cone, triMiss)).toBe(false);

    const segHit = new Segment3D(new Vec3(-3, 0.5, 0), new Vec3(3, 0.5, 0));
    const segMiss = new Segment3D(new Vec3(-3, 0.5, 0), new Vec3(-2, 0.5, 0));
    expect(Intersect3D.coneIntersectsSegment(cone, segHit)).toBe(true);
    expect(Intersect3D.coneIntersectsSegment(cone, segMiss)).toBe(false);
    const hitPt = Intersect3D.segmentIntersectCone(segHit, cone);
    expect(hitPt).not.toBeNull();
    // At y = 0.5, distance from apex is 1.5 => radius = 0.75
    expect(hitPt!.x).toBeCloseTo(-0.75, 5);
    expect(Intersect3D.segmentIntersectCone(segMiss, cone)).toBeNull();
  });

  it("supports all 6 new Cylinder pairs", () => {
    const cyl = new Cylinder(new Vec3(0, 0, 0), 1, 2);

    expect(
      Intersect3D.cylinderIntersectsOBB(cyl, new OBB3D(new Vec3(1.5, 0, 0), new Vec3(1, 1, 1))),
    ).toBe(true);
    expect(
      Intersect3D.cylinderIntersectsOBB(cyl, new OBB3D(new Vec3(5, 0, 0), new Vec3(1, 1, 1))),
    ).toBe(false);

    expect(
      Intersect3D.cylinderIntersectsCapsule(
        cyl,
        new Capsule3D(new Vec3(1.2, -1, 0), new Vec3(1.2, 1, 0), 0.5),
      ),
    ).toBe(true);
    expect(
      Intersect3D.cylinderIntersectsCapsule(
        cyl,
        new Capsule3D(new Vec3(4, -1, 0), new Vec3(4, 1, 0), 0.5),
      ),
    ).toBe(false);

    expect(
      Intersect3D.cylinderIntersectsOrientedCapsule(
        cyl,
        new OrientedCapsule3D(new Vec3(1.2, 0, 0), 1, 0.5),
      ),
    ).toBe(true);
    expect(
      Intersect3D.cylinderIntersectsOrientedCapsule(
        cyl,
        new OrientedCapsule3D(new Vec3(4, 0, 0), 1, 0.5),
      ),
    ).toBe(false);

    expect(
      Intersect3D.cylinderIntersectsCone(
        cyl,
        new Cone(new Vec3(0, 2, 0), new Vec3(0, -1, 0), 2, 1),
      ),
    ).toBe(true);

    const triHit = new Triangle3D(new Vec3(0, 0, 0), new Vec3(2, 0, 0), new Vec3(0, 0, 2));
    const triMiss = new Triangle3D(new Vec3(3, 0, 0), new Vec3(4, 0, 0), new Vec3(3, 0, 2));
    expect(Intersect3D.cylinderIntersectsTriangle(cyl, triHit)).toBe(true);
    expect(Intersect3D.cylinderIntersectsTriangle(cyl, triMiss)).toBe(false);
  });

  it("supports all new Frustum pairs and exact Frustum corner rejection", () => {
    // Standard perspective frustum looking down -Z: near = 1 (z = -1), far = 10 (z = -10), 90deg FOV
    const proj = Mat4.perspective(Math.PI / 2, 1, 1, 10);
    const f = Frustum.fromMat4(proj);

    // Exact corner rejection: at (1.5, 1.5, -1), distance to right and top planes is 0.5/sqrt(2) ≈ 0.3536,
    // so radius 0.38 passes all 6 plane tests, yet actual distance to the frustum edge (t, t, -t) is
    // sqrt(1/6) ≈ 0.4082 > 0.38 — exact GJK correctly rejects it!
    const cornerSphere = new Sphere(new Vec3(1.5, 1.5, -1), 0.38);
    expect(Intersect3D.frustumIntersectsSphere(f, cornerSphere)).toBe(false);

    expect(Intersect3D.frustumIntersectsCylinder(f, new Cylinder(new Vec3(0, 0, -5), 1, 2))).toBe(
      true,
    );
    expect(Intersect3D.frustumIntersectsCylinder(f, new Cylinder(new Vec3(0, 0, 5), 1, 2))).toBe(
      false,
    );

    expect(
      Intersect3D.frustumIntersectsCone(f, new Cone(new Vec3(0, 1, -5), new Vec3(0, -1, 0), 2, 1)),
    ).toBe(true);
    expect(
      Intersect3D.frustumIntersectsCone(f, new Cone(new Vec3(0, 1, 5), new Vec3(0, -1, 0), 2, 1)),
    ).toBe(false);

    expect(Intersect3D.frustumIntersectsPlane(f, new Plane(Vec3.UNIT_Z, 5))).toBe(true);
    expect(Intersect3D.frustumIntersectsPlane(f, new Plane(Vec3.UNIT_Z, -5))).toBe(false);

    expect(Intersect3D.frustumIntersectsFrustum(f, f)).toBe(true);
    const farProj = Mat4.mul(proj, Mat4.fromTranslation(0, 0, 100));
    const f2 = Frustum.fromMat4(farProj);
    expect(Intersect3D.frustumIntersectsFrustum(f, f2)).toBe(false);

    const triIn = new Triangle3D(new Vec3(-1, 0, -5), new Vec3(1, 0, -5), new Vec3(0, 1, -5));
    const triOut = new Triangle3D(new Vec3(-1, 0, 5), new Vec3(1, 0, 5), new Vec3(0, 1, 5));
    expect(Intersect3D.frustumIntersectsTriangle(f, triIn)).toBe(true);
    expect(Intersect3D.frustumIntersectsTriangle(f, triOut)).toBe(false);

    expect(
      Intersect3D.frustumIntersectsSegment(f, new Segment3D(new Vec3(0, 0, 0), new Vec3(0, 0, -5))),
    ).toBe(true);
    expect(
      Intersect3D.frustumIntersectsSegment(f, new Segment3D(new Vec3(0, 0, 5), new Vec3(0, 0, 2))),
    ).toBe(false);
    expect(
      Intersect3D.frustumIntersectsRay(f, new Ray3D(new Vec3(0, 0, 0), new Vec3(0, 0, -1))),
    ).toBe(true);
    expect(
      Intersect3D.frustumIntersectsRay(f, new Ray3D(new Vec3(0, 0, 0), new Vec3(0, 0, 1))),
    ).toBe(false);
    expect(
      Intersect3D.frustumIntersectsLine(f, new Line3D(new Vec3(0, 0, 0), new Vec3(0, 0, 1))),
    ).toBe(true);
    expect(
      Intersect3D.frustumIntersectsLine(f, new Line3D(new Vec3(50, 0, 0), new Vec3(0, 1, 0))),
    ).toBe(false);
  });

  it("supports 3D Segment↔Segment, Segment↔Ray, Ray↔Ray, and Bezier↔Mesh pairs", () => {
    const segA = new Segment3D(new Vec3(-1, 0, 0), new Vec3(1, 0, 0));
    const segB = new Segment3D(new Vec3(0, -1, 0), new Vec3(0, 1, 0));
    const segSkew = new Segment3D(new Vec3(0, -1, 1), new Vec3(0, 1, 1));
    expect(Intersect3D.segmentIntersectsSegment(segA, segB)).toBe(true);
    expect(Intersect3D.segmentIntersectSegment(segA, segB)).toEqual({ x: 0, y: 0, z: 0 });
    expect(Intersect3D.segmentIntersectsSegment(segA, segSkew)).toBe(false);

    const rayHit = new Ray3D(new Vec3(0, -2, 0), new Vec3(0, 1, 0));
    const rayAway = new Ray3D(new Vec3(0, -2, 0), new Vec3(0, -1, 0));
    expect(Intersect3D.segmentIntersectsRay(segA, rayHit)).toBe(true);
    expect(Intersect3D.segmentIntersectsRay(segA, rayAway)).toBe(false);

    const rayX = new Ray3D(new Vec3(-2, 0, 0), new Vec3(1, 0, 0));
    expect(Intersect3D.rayIntersectsRay(rayX, rayHit)).toBe(true);
    expect(Intersect3D.rayIntersectsRay(rayX, rayAway)).toBe(false);

    const box = new AABB3D(new Vec3(-1, -1, -1), new Vec3(1, 1, 1));
    const hull = ConvexMesh.fromAABB(box);
    const mesh = TriangleMesh.fromAABB(box);
    const bHit = new Bezier3D(
      new Vec3(-3, 0, 0),
      new Vec3(-1, 0.5, 0),
      new Vec3(1, -0.5, 0),
      new Vec3(3, 0, 0),
    );
    const bMiss = new Bezier3D(
      new Vec3(-3, 5, 0),
      new Vec3(-1, 5, 0),
      new Vec3(1, 5, 0),
      new Vec3(3, 5, 0),
    );
    expect(Intersect3D.bezierIntersectsConvexMesh(bHit, hull)).toBe(true);
    expect(Intersect3D.bezierIntersectsConvexMesh(bMiss, hull)).toBe(false);
    expect(Intersect3D.bezierIntersectsTriangleMesh(bHit, mesh)).toBe(true);
    expect(Intersect3D.bezierIntersectsTriangleMesh(bMiss, mesh)).toBe(false);
  });

  it("supports OrientedCylinder intersections and ray/segment/line queries", () => {
    // Cylinder lying along the X axis: x in [-2, 2], radius = 1
    const q = Quat.fromAxisAngle(Vec3.UNIT_Z, Math.PI / 2);
    const oc = new OrientedCylinder(new Vec3(0, 0, 0), 1, 4, q);

    expect(Intersect3D.orientedCylinderContainsPoint(oc, new Vec3(1.5, 0, 0))).toBe(true);
    expect(
      Intersect3D.orientedCylinderIntersectsSphere(oc, new Sphere(new Vec3(2.5, 0, 0), 0.6)),
    ).toBe(true);
    expect(
      Intersect3D.orientedCylinderIntersectsSphere(oc, new Sphere(new Vec3(4, 0, 0), 0.5)),
    ).toBe(false);
    expect(
      Intersect3D.orientedCylinderIntersectsAABB(
        oc,
        new AABB3D(new Vec3(1.5, -0.5, -0.5), new Vec3(3, 0.5, 0.5)),
      ),
    ).toBe(true);
    expect(
      Intersect3D.orientedCylinderIntersectsOBB(
        oc,
        new OBB3D(new Vec3(0, 1.5, 0), new Vec3(1, 0.6, 1)),
      ),
    ).toBe(true);
    expect(
      Intersect3D.orientedCylinderIntersectsOrientedCylinder(
        oc,
        new OrientedCylinder(new Vec3(0, 1.5, 0), 1, 2),
      ),
    ).toBe(true);

    // Ray from (-5, 0, 0) along +X hits cap at x = -2
    const ray = new Ray3D(new Vec3(-5, 0, 0), new Vec3(1, 0, 0));
    const hit = Intersect3D.rayIntersectOrientedCylinder(ray, oc);
    expect(hit).not.toBeNull();
    expect(hit!.x).toBeCloseTo(-2, 5);
    expect(hit!.y).toBeCloseTo(0, 5);

    // Segment from (0, 5, 0) to (0, -5, 0) hits side wall at y = 1
    const seg = new Segment3D(new Vec3(0, 5, 0), new Vec3(0, -5, 0));
    const segHit = Intersect3D.segmentIntersectOrientedCylinder(seg, oc);
    expect(segHit).not.toBeNull();
    expect(segHit!.y).toBeCloseTo(1, 5);
  });
});
