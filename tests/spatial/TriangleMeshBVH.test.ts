import { describe, expect, it } from "vitest";
import {
  AABB3D,
  Capsule3D,
  Cone,
  ConvexMesh,
  Cylinder,
  Frustum,
  OBB3D,
  Plane,
  Ray3D,
  Segment3D,
  Sphere,
  Triangle3D,
  TriangleMesh,
} from "../../src/geometry/3d/index.js";
import { Intersect3D, Mat4, Quat, Vec3 } from "../../src/index.js";

describe("TriangleMesh opt-in BVH3D acceleration", () => {
  it("manages lazy build, refit, clear, and automatic invalidation on mutation", () => {
    const mesh = TriangleMesh.fromSphere(new Sphere({ x: 0, y: 0, z: 0 }, 2), 16, 12);
    expect(mesh.hasBVH()).toBe(false);
    expect(mesh.bvh).toBeNull();

    const bvh = mesh.buildBVH({ maxLeafSize: 4 });
    expect(mesh.hasBVH()).toBe(true);
    expect(mesh.bvh).toBe(bvh);
    expect(bvh.primitiveCount).toBe(mesh.triangleCount());

    // flipWinding does not invalidate BVH (positions unchanged)
    mesh.flipWinding();
    expect(mesh.hasBVH()).toBe(true);
    mesh.flipWinding();

    // Direct position edit + refitBVH keeps same BVH instance
    mesh.positions[0] += 0.1;
    const refitted = mesh.refitBVH();
    expect(refitted).toBe(bvh);
    mesh.positions[0] -= 0.1;
    mesh.refitBVH();

    // Mutating mesh methods invalidate BVH
    mesh.translate({ x: 1, y: 0, z: 0 });
    expect(mesh.hasBVH()).toBe(false);
    expect(mesh.bvh).toBeNull();

    // refitBVH rebuilds automatically when invalidated
    const rebuilt = mesh.refitBVH();
    expect(mesh.hasBVH()).toBe(true);
    expect(rebuilt.getBounds().approxEquals(mesh.getBounds(), 1e-5)).toBe(true);

    // clearBVH releases cache
    mesh.clearBVH();
    expect(mesh.hasBVH()).toBe(false);
    expect(mesh.bvh).toBeNull();
  });

  it("matches brute-force TriangleMesh spatial queries, raycasts, and segmentcasts", () => {
    const plain = TriangleMesh.fromSphere(new Sphere({ x: 1, y: -2, z: 3 }, 2.5), 24, 16);
    const accel = plain.clone();
    accel.buildBVH({ maxLeafSize: 4 });

    // Closest point, distances, signed distance, containsPoint
    const points = [
      new Vec3(1, -2, 3), // center (inside)
      new Vec3(1, -2, 10), // outside
      new Vec3(3.5, -2, 3), // on surface
      new Vec3(-5, 4, -3), // far outside
      new Vec3(2.2, -1.1, 3.8), // inside near surface
    ];
    for (const p of points) {
      const cPlain = plain.closestPointOnSurface(p);
      const cAccel = accel.closestPointOnSurface(p);
      expect(cAccel.distanceTo(p)).toBeCloseTo(cPlain.distanceTo(p), 6);
      expect(accel.distanceToPoint(p)).toBeCloseTo(plain.distanceToPoint(p), 6);
      expect(accel.distanceToPointSq(p)).toBeCloseTo(plain.distanceToPointSq(p), 5);
      expect(accel.signedDistanceToPoint(p)).toBeCloseTo(plain.signedDistanceToPoint(p), 6);
      expect(accel.containsPoint(p)).toBe(plain.containsPoint(p));
    }

    // Raycasts & segmentcasts (with and without backface culling)
    const rays = [
      new Ray3D({ x: 1, y: -2, z: 10 }, { x: 0, y: 0, z: -1 }),
      new Ray3D({ x: 1, y: -2, z: 3 }, { x: 1, y: 0, z: 0 }), // from inside
      new Ray3D({ x: -4, y: -2, z: 3 }, { x: 1, y: 0.2, z: -0.1 }),
      new Ray3D({ x: 10, y: 10, z: 10 }, { x: 0, y: 1, z: 0 }), // miss
      new Ray3D({ x: 1, y: -2, z: 10 }, { x: 0, y: 0, z: 1 }), // pointing away
    ];

    const hitPlain = new Intersect3D.RayHit3D();
    const hitAccel = new Intersect3D.RayHit3D();
    for (const ray of rays) {
      for (const backface of [false, true]) {
        const hp = Intersect3D.raycastTriangleMesh(ray, plain, backface, hitPlain);
        const ha = Intersect3D.raycastTriangleMesh(ray, accel, backface, hitAccel);
        if (hp === null) {
          expect(ha).toBeNull();
        } else {
          expect(ha).not.toBeNull();
          expect(ha!.t).toBeCloseTo(hp.t, 6);
          expect(ha!.point.approxEquals(hp.point, 1e-5)).toBe(true);
          expect(ha!.frontFace).toBe(hp.frontFace);
        }
      }

      const ip = Intersect3D.rayIntersectTriangleMesh(ray, plain);
      const ia = Intersect3D.rayIntersectTriangleMesh(ray, accel);
      if (ip === null) {
        expect(ia).toBeNull();
      } else {
        expect(ia).not.toBeNull();
        expect(ia!.approxEquals(ip, 1e-5)).toBe(true);
      }
      expect(Intersect3D.rayIntersectsTriangleMesh(ray, accel)).toBe(
        Intersect3D.rayIntersectsTriangleMesh(ray, plain),
      );
    }

    // Segmentcasts
    const segments = [
      new Segment3D({ x: 1, y: -2, z: 10 }, { x: 1, y: -2, z: 0 }),
      new Segment3D({ x: 1, y: -2, z: 10 }, { x: 1, y: -2, z: 7 }), // short miss
      new Segment3D({ x: 1, y: -2, z: 3 }, { x: 6, y: -2, z: 3 }), // starts inside
    ];
    for (const seg of segments) {
      const hp = Intersect3D.segmentcastTriangleMesh(seg, plain, false, hitPlain);
      const ha = Intersect3D.segmentcastTriangleMesh(seg, accel, false, hitAccel);
      if (hp === null) {
        expect(ha).toBeNull();
      } else {
        expect(ha).not.toBeNull();
        expect(ha!.t).toBeCloseTo(hp.t, 6);
        expect(ha!.point.approxEquals(hp.point, 1e-5)).toBe(true);
      }
      expect(Intersect3D.segmentIntersectsTriangleMesh(seg, accel)).toBe(
        Intersect3D.segmentIntersectsTriangleMesh(seg, plain),
      );
    }
  });

  it("matches brute-force across all triangleMeshIntersects* queries including dual-BVH mesh-mesh", () => {
    const plain = TriangleMesh.fromSphere(new Sphere({ x: 0, y: 0, z: 0 }, 2), 16, 12);
    const accel = plain.clone();
    accel.buildBVH();

    const hitBox = new AABB3D({ x: 1.5, y: -0.5, z: -0.5 }, { x: 3, y: 0.5, z: 0.5 });
    const missBox = new AABB3D({ x: 5, y: 5, z: 5 }, { x: 6, y: 6, z: 6 });
    const insideBox = new AABB3D({ x: -0.2, y: -0.2, z: -0.2 }, { x: 0.2, y: 0.2, z: 0.2 });
    for (const box of [hitBox, missBox, insideBox]) {
      expect(Intersect3D.triangleMeshIntersectsAABB(accel, box)).toBe(
        Intersect3D.triangleMeshIntersectsAABB(plain, box),
      );
    }

    const hitObb = new OBB3D({ x: 2, y: 0, z: 0 }, { x: 0.5, y: 0.5, z: 0.5 }, Quat.IDENTITY);
    const missObb = new OBB3D({ x: 6, y: 0, z: 0 }, { x: 0.5, y: 0.5, z: 0.5 }, Quat.IDENTITY);
    expect(Intersect3D.triangleMeshIntersectsOBB(accel, hitObb)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsOBB(accel, missObb)).toBe(false);

    const hitPlane = new Plane({ x: 0, y: 1, z: 0 }, -1);
    const missPlane = new Plane({ x: 0, y: 1, z: 0 }, -5);
    expect(Intersect3D.triangleMeshIntersectsPlane(accel, hitPlane)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsPlane(accel, missPlane)).toBe(false);

    const hitTri = new Triangle3D(
      { x: 1.5, y: 0, z: 0 },
      { x: 3, y: 0, z: 0 },
      { x: 2, y: 1, z: 0 },
    );
    const missTri = new Triangle3D(
      { x: 5, y: 0, z: 0 },
      { x: 6, y: 0, z: 0 },
      { x: 5, y: 1, z: 0 },
    );
    expect(Intersect3D.triangleMeshIntersectsTriangle(accel, hitTri)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsTriangle(accel, missTri)).toBe(false);

    const hitCap = new Capsule3D({ x: 2.2, y: -1, z: 0 }, { x: 2.2, y: 1, z: 0 }, 0.5);
    const missCap = new Capsule3D({ x: 6, y: -1, z: 0 }, { x: 6, y: 1, z: 0 }, 0.5);
    expect(Intersect3D.triangleMeshIntersectsCapsule(accel, hitCap)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsCapsule(accel, missCap)).toBe(false);

    const hitCyl = new Cylinder({ x: 2.2, y: 0, z: 0 }, 0.5, 2);
    const missCyl = new Cylinder({ x: 6, y: 0, z: 0 }, 0.5, 2);
    expect(Intersect3D.triangleMeshIntersectsCylinder(accel, hitCyl)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsCylinder(accel, missCyl)).toBe(false);

    const hitCone = new Cone({ x: 2.2, y: 1, z: 0 }, { x: 0, y: -1, z: 0 }, 2, 0.5);
    const missCone = new Cone({ x: 6, y: 1, z: 0 }, { x: 0, y: -1, z: 0 }, 2, 0.5);
    expect(Intersect3D.triangleMeshIntersectsCone(accel, hitCone)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsCone(accel, missCone)).toBe(false);

    const view = Mat4.lookAt({ x: 0, y: 0, z: 6 }, { x: 0, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
    const proj = Mat4.perspectiveZO(Math.PI / 3, 1, 0.5, 10);
    const frustumHit = Frustum.fromMat4ZO(Mat4.mul(proj, view));
    const viewAway = Mat4.lookAt({ x: 0, y: 0, z: 6 }, { x: 0, y: 0, z: 12 }, { x: 0, y: 1, z: 0 });
    const frustumMiss = Frustum.fromMat4ZO(Mat4.mul(proj, viewAway));
    expect(Intersect3D.triangleMeshIntersectsFrustum(accel, frustumHit)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsFrustum(accel, frustumMiss)).toBe(false);

    const cmHit = ConvexMesh.fromAABB(hitBox);
    const cmMiss = ConvexMesh.fromAABB(missBox);
    expect(Intersect3D.triangleMeshIntersectsConvexMesh(accel, cmHit)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsConvexMesh(accel, cmMiss)).toBe(false);

    // Mesh-vs-mesh: dual BVH, left-only BVH, right-only BVH
    const otherPlainHit = TriangleMesh.fromSphere(new Sphere({ x: 3, y: 0, z: 0 }, 1.5), 12, 8);
    const otherAccelHit = otherPlainHit.clone();
    otherAccelHit.buildBVH();
    const otherPlainMiss = TriangleMesh.fromSphere(new Sphere({ x: 10, y: 0, z: 0 }, 1), 12, 8);
    const otherAccelMiss = otherPlainMiss.clone();
    otherAccelMiss.buildBVH();

    expect(Intersect3D.triangleMeshIntersectsTriangleMesh(accel, otherAccelHit)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsTriangleMesh(accel, otherPlainHit)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsTriangleMesh(plain, otherAccelHit)).toBe(true);
    expect(Intersect3D.triangleMeshIntersectsTriangleMesh(accel, otherAccelMiss)).toBe(false);
    expect(Intersect3D.triangleMeshIntersectsTriangleMesh(accel, otherPlainMiss)).toBe(false);
    expect(Intersect3D.triangleMeshIntersectsTriangleMesh(plain, otherAccelMiss)).toBe(false);
  });
});
