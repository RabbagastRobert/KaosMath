import { describe, expect, it } from "vitest";
import {
  AABB3D,
  Capsule3D,
  Cone,
  ConvexMesh,
  Cylinder,
  Frustum,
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
import { Intersect3D, Mat4, Quat, Vec3 } from "../../src/index.js";

describe("Intersect3D RayHit3D raycast* and segmentcast*", () => {
  it("computes t, point, normal, frontFace, and inside-solid t=0 hits for primitives and solids", () => {
    const ray = new Ray3D(new Vec3(-5, 0, 0), new Vec3(1, 0, 0));
    const hit = new Intersect3D.RayHit3D();

    // Plane (front & backface)
    const planeFront = new Plane(new Vec3(-1, 0, 0), 0);
    expect(Intersect3D.raycastPlane(ray, planeFront, hit)).toBe(hit);
    expect(hit.t).toBeCloseTo(5, 6);
    expect(hit.frontFace).toBe(true);
    expect(hit.normal).toEqual({ x: -1, y: 0, z: 0 });

    const planeBack = new Plane(new Vec3(1, 0, 0), 0);
    Intersect3D.raycastPlane(ray, planeBack, hit);
    expect(hit.frontFace).toBe(false);
    expect(hit.normal).toEqual({ x: -1, y: 0, z: 0 });

    // Sphere + inside-solid t = 0
    const sphere = new Sphere(new Vec3(0, 0, 0), 2);
    Intersect3D.raycastSphere(ray, sphere, hit);
    expect(hit.t).toBeCloseTo(3, 6);
    expect(hit.point.x).toBeCloseTo(-2, 6);
    expect(hit.normal.x).toBeCloseTo(-1, 6);
    expect(hit.frontFace).toBe(true);

    Intersect3D.raycastSphere(new Ray3D(new Vec3(0, 0, 0), new Vec3(0, 3, 0)), sphere, hit);
    expect(hit.t).toBe(0);
    expect(hit.frontFace).toBe(false);
    expect(hit.normal).toEqual({ x: 0, y: -1, z: 0 });

    // AABB & rotated OBB
    const box = new AABB3D(new Vec3(-1, -1, -1), new Vec3(1, 1, 1));
    Intersect3D.raycastAABB(ray, box, hit);
    expect(hit.t).toBeCloseTo(4, 6);
    expect(hit.normal).toEqual({ x: -1, y: 0, z: 0 });

    const obb = new OBB3D(
      new Vec3(0, 0, 0),
      new Vec3(1, 1, 1),
      Quat.fromAxisAngle(Vec3.UNIT_Z, Math.PI / 4),
    );
    Intersect3D.raycastOBB(new Ray3D(new Vec3(-5, 0.2, 0), new Vec3(1, 0, 0)), obb, hit);
    expect(hit.normal.x).toBeCloseTo(-Math.SQRT1_2, 5);
    expect(hit.normal.y).toBeCloseTo(Math.SQRT1_2, 5);

    // Capsule & OrientedCapsule
    const cap = new Capsule3D(new Vec3(0, -1, 0), new Vec3(0, 1, 0), 1);
    Intersect3D.raycastCapsule(ray, cap, hit);
    expect(hit.t).toBeCloseTo(4, 6);
    expect(hit.normal.x).toBeCloseTo(-1, 6);

    const ocap = new OrientedCapsule3D(new Vec3(0, 0, 0), 1, 1);
    Intersect3D.raycastOrientedCapsule(ray, ocap, hit);
    expect(hit.t).toBeCloseTo(4, 6);
    expect(hit.normal.x).toBeCloseTo(-1, 6);

    // Cylinder (side + cap) & OrientedCylinder
    const cyl = new Cylinder(new Vec3(0, 0, 0), 1, 4);
    Intersect3D.raycastCylinder(ray, cyl, hit);
    expect(hit.t).toBeCloseTo(4, 6);
    expect(hit.normal).toEqual({ x: -1, y: 0, z: 0 });

    Intersect3D.raycastCylinder(new Ray3D(new Vec3(0, 5, 0), new Vec3(0, -1, 0)), cyl, hit);
    expect(hit.t).toBeCloseTo(3, 6);
    expect(hit.normal).toEqual({ x: 0, y: 1, z: 0 });

    const oc = new OrientedCylinder(
      new Vec3(0, 0, 0),
      1,
      4,
      Quat.fromAxisAngle(Vec3.UNIT_Z, Math.PI / 2),
    );
    Intersect3D.raycastOrientedCylinder(ray, oc, hit);
    expect(hit.t).toBeCloseTo(3, 5);
    expect(hit.normal.x).toBeCloseTo(-1, 5);

    // Cone (side + base cap)
    const cone = new Cone(new Vec3(0, 2, 0), new Vec3(0, -1, 0), 2, 2);
    Intersect3D.raycastCone(new Ray3D(new Vec3(-5, 1, 0), new Vec3(1, 0, 0)), cone, hit);
    expect(hit.point.x).toBeCloseTo(-1, 5);
    // 45-degree cone slope -> normal (-sqrt(0.5), +sqrt(0.5), 0)
    expect(hit.normal.x).toBeCloseTo(-Math.SQRT1_2, 5);
    expect(hit.normal.y).toBeCloseTo(Math.SQRT1_2, 5);

    // Frustum
    const f = Frustum.fromMat4(Mat4.perspective(Math.PI / 2, 1, 1, 10));
    Intersect3D.raycastFrustum(new Ray3D(new Vec3(0, 0, 0), new Vec3(0, 0, -1)), f, hit);
    expect(hit.t).toBeCloseTo(1, 5);
    expect(hit.normal.z).toBeCloseTo(1, 5);
  });

  it("computes triangleIndex, barycentrics (u, v), and backfaceCulling for Triangle3D and meshes", () => {
    const tri = new Triangle3D(new Vec3(-1, -1, 0), new Vec3(1, -1, 0), new Vec3(0, 1, 0));
    // Front face has normal +Z; ray from +Z looking -Z hits front face
    const frontRay = new Ray3D(new Vec3(0, 0, 5), new Vec3(0, 0, -1));
    const hit = Intersect3D.raycastTriangle(frontRay, tri, true)!;
    expect(hit.t).toBeCloseTo(5, 6);
    expect(hit.frontFace).toBe(true);
    expect(hit.normal).toEqual({ x: 0, y: 0, z: 1 });
    expect(hit.u).toBeGreaterThan(0);
    expect(hit.v).toBeGreaterThan(0);

    // Backface ray culled when backfaceCulling = true, hits with frontFace = false when false
    const backRay = new Ray3D(new Vec3(0, 0, -5), new Vec3(0, 0, 1));
    expect(Intersect3D.raycastTriangle(backRay, tri, true)).toBeNull();
    const backHit = Intersect3D.raycastTriangle(backRay, tri, false)!;
    expect(backHit.frontFace).toBe(false);
    expect(backHit.normal).toEqual({ x: 0, y: 0, z: -1 });

    // ConvexMesh & TriangleMesh
    const box = new AABB3D(new Vec3(-1, -1, -1), new Vec3(1, 1, 1));
    const hull = ConvexMesh.fromAABB(box);
    const mesh = TriangleMesh.fromAABB(box);
    const ray = new Ray3D(new Vec3(-5, 0, 0), new Vec3(1, 0, 0));

    const cHit = Intersect3D.raycastConvexMesh(ray, hull)!;
    expect(cHit.t).toBeCloseTo(4, 5);
    expect(cHit.triangleIndex).toBeGreaterThanOrEqual(0);
    expect(cHit.normal.x).toBeCloseTo(-1, 5);

    const mHit = Intersect3D.raycastTriangleMesh(ray, mesh, false)!;
    expect(mHit.t).toBeCloseTo(4, 5);
    expect(mHit.triangleIndex).toBeGreaterThanOrEqual(0);
    expect(mHit.normal.x).toBeCloseTo(-1, 5);
  });

  it("supports 3D segmentcast* with normalized t in [0, 1] and miss rejection", () => {
    const seg = new Segment3D(new Vec3(-4, 0, 0), new Vec3(4, 0, 0));
    const shortSeg = new Segment3D(new Vec3(-4, 0, 0), new Vec3(-3, 0, 0));

    const sphere = new Sphere(new Vec3(0, 0, 0), 2);
    const hit = Intersect3D.segmentcastSphere(seg, sphere)!;
    expect(hit.t).toBeCloseTo(0.25, 6);
    expect(hit.point.x).toBeCloseTo(-2, 6);
    expect(hit.normal.x).toBeCloseTo(-1, 6);
    expect(Intersect3D.segmentcastSphere(shortSeg, sphere)).toBeNull();

    const box = new AABB3D(new Vec3(-2, -2, -2), new Vec3(2, 2, 2));
    expect(Intersect3D.segmentcastAABB(seg, box)!.t).toBeCloseTo(0.25, 6);
    expect(Intersect3D.segmentcastAABB(shortSeg, box)).toBeNull();

    const obb = new OBB3D(new Vec3(0, 0, 0), new Vec3(2, 2, 2));
    expect(Intersect3D.segmentcastOBB(seg, obb)!.t).toBeCloseTo(0.25, 6);

    const cap = new Capsule3D(new Vec3(0, -1, 0), new Vec3(0, 1, 0), 2);
    expect(Intersect3D.segmentcastCapsule(seg, cap)!.t).toBeCloseTo(0.25, 6);

    const ocap = new OrientedCapsule3D(new Vec3(0, 0, 0), 1, 2);
    expect(Intersect3D.segmentcastOrientedCapsule(seg, ocap)!.t).toBeCloseTo(0.25, 6);

    const cyl = new Cylinder(new Vec3(0, 0, 0), 2, 4);
    expect(Intersect3D.segmentcastCylinder(seg, cyl)!.t).toBeCloseTo(0.25, 6);

    const oc = new OrientedCylinder(new Vec3(0, 0, 0), 2, 4);
    expect(Intersect3D.segmentcastOrientedCylinder(seg, oc)!.t).toBeCloseTo(0.25, 6);

    const cone = new Cone(new Vec3(0, 2, 0), new Vec3(0, -1, 0), 4, 4);
    expect(Intersect3D.segmentcastCone(seg, cone)!.t).toBeCloseTo(0.25, 5);

    const hull = ConvexMesh.fromAABB(box);
    expect(Intersect3D.segmentcastConvexMesh(seg, hull)!.t).toBeCloseTo(0.25, 5);

    const mesh = TriangleMesh.fromAABB(box);
    expect(Intersect3D.segmentcastTriangleMesh(seg, mesh)!.t).toBeCloseTo(0.25, 5);
  });
});
