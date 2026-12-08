import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Cone } from "../../../src/geometry/3d/Cone.js";
import { ConvexMesh } from "../../../src/geometry/3d/ConvexMesh.js";
import { Cylinder } from "../../../src/geometry/3d/Cylinder.js";
import { Frustum } from "../../../src/geometry/3d/Frustum.js";
import { TriangleMesh } from "../../../src/geometry/3d/TriangleMesh.js";
import { OBB3D } from "../../../src/geometry/3d/OBB3D.js";
import { Sphere } from "../../../src/geometry/3d/Sphere.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";
import { Vec3 } from "../../../src/linear/Vec3.js";

describe("ConvexMesh", () => {
  it("constructs empty defaults, copies, clones, and converts to TriangleMesh", () => {
    const cm = new ConvexMesh();
    expect(cm.isEmpty()).toBe(true);
    expect(cm.equals(ConvexMesh.EMPTY)).toBe(true);
    expect(Object.isFrozen(ConvexMesh.EMPTY)).toBe(true);

    cm.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));
    expect(cm.vertexCount()).toBe(8);
    expect(cm.triangleCount()).toBe(12);
    expect(cm.isClosed()).toBe(true);
    expect(cm.isConvex()).toBe(true);
    expect(cm.signedVolume()).toBeCloseTo(8, 6);
    expect(cm.surfaceArea()).toBeCloseTo(24, 6);

    const cloned = cm.clone();
    expect(cloned.equals(cm)).toBe(true);
    const asMesh = cm.toTriangleMesh();
    expect(asMesh.equals(cm)).toBe(true);
    expect(TriangleMesh.volume(cm)).toBeCloseTo(8, 6); // structurally assignable to ReadonlyTriangleMesh
    expect(cm.toString()).toContain("ConvexMesh(");
  });

  it("computes 3D convex hulls via Quickhull for point clouds, cubes, spheres, and degenerate inputs", () => {
    // Degenerate: fewer than 4 points or coplanar points
    expect(
      ConvexMesh.fromPoints([
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 0, z: 0 },
      ]).isEmpty(),
    ).toBe(true);
    expect(
      ConvexMesh.fromPoints([
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 0, z: 0 },
        { x: 0, y: 1, z: 0 },
        { x: 1, y: 1, z: 0 },
      ]).isEmpty(),
    ).toBe(true);

    // Cube with many interior points
    const cubePts: Vec3[] = [
      new Vec3(-1, -1, -1),
      new Vec3(1, -1, -1),
      new Vec3(1, 1, -1),
      new Vec3(-1, 1, -1),
      new Vec3(-1, -1, 1),
      new Vec3(1, -1, 1),
      new Vec3(1, 1, 1),
      new Vec3(-1, 1, 1),
      // Interior points
      new Vec3(0, 0, 0),
      new Vec3(0.5, -0.5, 0.25),
      new Vec3(-0.7, 0.3, -0.4),
      new Vec3(0.1, 0.8, 0.9),
    ];
    const cubeHull = ConvexMesh.fromPoints(cubePts);
    expect(cubeHull.isClosed()).toBe(true);
    expect(cubeHull.isConvex()).toBe(true);
    expect(cubeHull.vertexCount()).toBe(8);
    expect(cubeHull.signedVolume()).toBeCloseTo(8, 5);
    for (const p of cubePts) {
      expect(cubeHull.containsPoint(p)).toBe(true);
    }

    // Deterministic spherical point cloud (Fibonacci lattice)
    const fibPts: Vec3[] = [];
    const n = 40;
    const goldenAngle = Math.PI * (3 - Math.sqrt(5));
    for (let i = 0; i < n; i++) {
      const y = 1 - (i / (n - 1)) * 2;
      const r = Math.sqrt(Math.max(0, 1 - y * y));
      const theta = goldenAngle * i;
      fibPts.push(new Vec3(Math.cos(theta) * r * 2, y * 2, Math.sin(theta) * r * 2));
    }
    const sphereHull = ConvexMesh.fromPoints(fibPts);
    expect(sphereHull.isClosed()).toBe(true);
    expect(sphereHull.isConvex(1e-4)).toBe(true);
    expect(sphereHull.vertexCount()).toBe(n);
    for (const p of fibPts) {
      expect(sphereHull.containsPoint(p, 1e-4)).toBe(true);
    }
  });

  it("computes getSupport, getFacePlanes, half-space containment, SDF, and clampPoint", () => {
    const box = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -2, z: -3 }, { x: 1, y: 2, z: 3 }));

    // Support point
    expect(box.getSupport({ x: 1, y: 1, z: 1 }).approxEquals({ x: 1, y: 2, z: 3 })).toBe(true);
    expect(box.getSupport({ x: -1, y: -1, z: -1 }).approxEquals({ x: -1, y: -2, z: -3 })).toBe(
      true,
    );

    // Deduplicated face planes: 6 faces for a box (from 12 triangles)
    const planes = box.getFacePlanes();
    expect(planes.length).toBe(6);
    for (const plane of planes) {
      expect(plane.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBeLessThan(0);
    }

    // Containment & exact SDF
    expect(box.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);
    expect(box.containsPoint({ x: 1, y: 2, z: 3 })).toBe(true);
    expect(box.containsPoint({ x: 1.01, y: 0, z: 0 })).toBe(false);

    expect(box.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBeCloseTo(-1, 6);
    expect(box.signedDistanceToPoint({ x: 0.5, y: 0, z: 0 })).toBeCloseTo(-0.5, 6);
    expect(box.signedDistanceToPoint({ x: 1, y: 0, z: 0 })).toBeCloseTo(0, 6);
    expect(box.signedDistanceToPoint({ x: 4, y: 0, z: 0 })).toBeCloseTo(3, 6);
    expect(box.signedDistanceToPoint({ x: 4, y: 6, z: 3 })).toBeCloseTo(5, 6); // 3-4-5 corner

    expect(box.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(0);
    expect(box.distanceToPoint({ x: 4, y: 6, z: 3 })).toBeCloseTo(5, 6);

    expect(
      box.clampPoint({ x: 0.2, y: 0.3, z: 0.4 }).approxEquals({ x: 0.2, y: 0.3, z: 0.4 }),
    ).toBe(true);
    expect(box.clampPoint({ x: 5, y: 0, z: 0 }).approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
  });

  it("preserves outward-CCW winding and convexity under negative-scale reflections", () => {
    const box = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));

    const negUniform = ConvexMesh.scale(box, -2);
    expect(negUniform.signedVolume()).toBeCloseTo(64, 5);
    expect(negUniform.isConvex()).toBe(true);
    expect(negUniform.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);

    const negAxis = ConvexMesh.scaleBy(box, { x: -1, y: 2, z: 3 });
    expect(negAxis.signedVolume()).toBeCloseTo(48, 5);
    expect(negAxis.isConvex()).toBe(true);

    const negTransform = ConvexMesh.transformByTransform3D(
      box,
      new Transform3D(new Vec3(5, 0, 0), Quat.IDENTITY, new Vec3(-1, 1, 1)),
    );
    expect(negTransform.signedVolume()).toBeCloseTo(8, 5);
    expect(negTransform.isConvex()).toBe(true);
    expect(negTransform.containsPoint({ x: 5, y: 0, z: 0 })).toBe(true);

    const negMat = ConvexMesh.transformByMat4(box, Mat4.fromScaling(-1, 1, 1));
    expect(negMat.signedVolume()).toBeCloseTo(8, 5);
    expect(negMat.isConvex()).toBe(true);

    // Other primitive builders
    expect(
      ConvexMesh.fromOBB(
        new OBB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }, Quat.IDENTITY),
      ).isConvex(),
    ).toBe(true);
    expect(
      ConvexMesh.fromFrustum(Frustum.fromMat4(Mat4.perspective(Math.PI / 3, 1, 1, 5))).isConvex(),
    ).toBe(true);
    expect(ConvexMesh.fromSphere(new Sphere({ x: 0, y: 0, z: 0 }, 1), 12, 8).isConvex(1e-4)).toBe(
      true,
    );
    expect(
      ConvexMesh.fromCylinder(new Cylinder({ x: 0, y: 0, z: 0 }, 1, 2), 16).isConvex(1e-4),
    ).toBe(true);
    expect(
      ConvexMesh.fromCone(new Cone({ x: 0, y: 1, z: 0 }, { x: 0, y: -1, z: 0 }, 2, 1), 16).isConvex(
        1e-4,
      ),
    ).toBe(true);
  });
});
