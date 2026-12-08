import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Cone } from "../../../src/geometry/3d/Cone.js";
import { Cylinder } from "../../../src/geometry/3d/Cylinder.js";
import { Frustum } from "../../../src/geometry/3d/Frustum.js";
import { TriangleMesh } from "../../../src/geometry/3d/TriangleMesh.js";
import { OBB3D } from "../../../src/geometry/3d/OBB3D.js";
import { Sphere } from "../../../src/geometry/3d/Sphere.js";
import { Triangle3D } from "../../../src/geometry/3d/Triangle3D.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";
import { Vec3 } from "../../../src/linear/Vec3.js";

/** Builds a non-convex L-shaped closed 3D mesh (two boxes joined in L-shape). */
function makeConcaveLMesh(): TriangleMesh {
  // L-shape extruded along Z in [0, 1]:
  // 2D L polygon in XY: (0,0), (2,0), (2,1), (1,1), (1,2), (0,2)
  const verts = [
    // z = 0 (indices 0..5)
    new Vec3(0, 0, 0),
    new Vec3(2, 0, 0),
    new Vec3(2, 1, 0),
    new Vec3(1, 1, 0),
    new Vec3(1, 2, 0),
    new Vec3(0, 2, 0),
    // z = 1 (indices 6..11)
    new Vec3(0, 0, 1),
    new Vec3(2, 0, 1),
    new Vec3(2, 1, 1),
    new Vec3(1, 1, 1),
    new Vec3(1, 2, 1),
    new Vec3(0, 2, 1),
  ];
  const indices = [
    // Front (+Z, outward +Z): split into 2 rects (0,1,2,3) and (0,3,4,5) -> shifted +6
    6, 7, 8, 6, 8, 9, 6, 9, 10, 6, 10, 11,
    // Back (-Z, outward -Z)
    0, 2, 1, 0, 3, 2, 0, 4, 3, 0, 5, 4,
    // Perimeter walls (6 quads, outward normals)
    // bottom (0->1)
    0, 1, 7, 0, 7, 6,
    // right lower (1->2)
    1, 2, 8, 1, 8, 7,
    // inner horizontal (2->3)
    2, 3, 9, 2, 9, 8,
    // inner vertical (3->4)
    3, 4, 10, 3, 10, 9,
    // top (4->5)
    4, 5, 11, 4, 11, 10,
    // left (5->0)
    5, 0, 6, 5, 6, 11,
  ];
  return TriangleMesh.fromVertices(verts, indices);
}

describe("TriangleMesh", () => {
  it("constructs empty defaults, constants, set, copy, clone, and array serialization", () => {
    const m = new TriangleMesh();
    expect(m.isEmpty()).toBe(true);
    expect(m.vertexCount()).toBe(0);
    expect(m.triangleCount()).toBe(0);
    expect(m.equals(TriangleMesh.EMPTY)).toBe(true);
    expect(Object.isFrozen(TriangleMesh.EMPTY)).toBe(true);

    m.set([0, 0, 0, 1, 0, 0, 0, 1, 0], [0, 1, 2]);
    expect(m.positions).toBeInstanceOf(Float32Array);
    expect(m.indices).toBeInstanceOf(Uint32Array);
    expect(m.isEmpty()).toBe(false);
    expect(m.vertexCount()).toBe(3);
    expect(m.triangleCount()).toBe(1);
    expect(m.surfaceArea()).toBeCloseTo(0.5);

    const cloned = m.clone();
    expect(cloned.equals(m)).toBe(true);
    cloned.positions[0] = 10;
    expect(m.positions[0]).toBe(0);
    expect(m.getVertex(1).equals({ x: 1, y: 0, z: 0 })).toBe(true);
    cloned.setVertex(0, { x: 0, y: 0, z: 0 });
    expect(cloned.equals(m)).toBe(true);

    // append offsets indices cleanly
    const combined = m.clone().append([0, 0, 1, 1, 0, 1, 0, 1, 1], [0, 1, 2]);
    expect(combined.vertexCount()).toBe(6);
    expect(combined.triangleCount()).toBe(2);
    expect(Array.from(combined.indices)).toEqual([0, 1, 2, 3, 4, 5]);

    const flat = m.toArray();
    expect(flat).toEqual([3, 3, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 2]);
    const fromArr = TriangleMesh.fromArray(flat);
    expect(fromArr.equals(m)).toBe(true);

    const fromTris = TriangleMesh.fromTriangles([
      new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, { x: 0, y: 1, z: 0 }),
    ]);
    expect(fromTris.equals(m)).toBe(true);
    expect(m.isFinite()).toBe(true);
    expect(m.toString()).toContain("TriangleMesh(");
  });

  it("builds primitive shapes with valid volume, area, bounds, and closed outward winding", () => {
    // Box
    const box = TriangleMesh.fromAABB(new AABB3D({ x: -1, y: -2, z: -3 }, { x: 1, y: 2, z: 3 }));
    expect(box.vertexCount()).toBe(8);
    expect(box.triangleCount()).toBe(12);
    expect(box.isClosed()).toBe(true);
    expect(box.isManifold()).toBe(true);
    expect(box.isConvex()).toBe(true);
    expect(box.signedVolume()).toBeCloseTo(2 * 4 * 6);
    expect(box.surfaceArea()).toBeCloseTo(2 * (2 * 4 + 4 * 6 + 6 * 2));
    expect(box.getCentroid().approxEquals({ x: 0, y: 0, z: 0 })).toBe(true);
    expect(box.getBounds().min.approxEquals({ x: -1, y: -2, z: -3 })).toBe(true);
    expect(box.getBounds().max.approxEquals({ x: 1, y: 2, z: 3 })).toBe(true);

    // OBB
    const obb = TriangleMesh.fromOBB(
      new OBB3D(
        { x: 2, y: 3, z: 4 },
        { x: 1, y: 2, z: 3 },
        Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 4),
      ),
    );
    expect(obb.isClosed()).toBe(true);
    expect(obb.isConvex()).toBe(true);
    expect(obb.signedVolume()).toBeCloseTo(2 * 4 * 6, 4);
    expect(obb.getCentroid().approxEquals({ x: 2, y: 3, z: 4 }, 1e-4)).toBe(true);

    // Frustum
    const proj = Mat4.perspective(Math.PI / 3, 1, 1, 10);
    const frustum = Frustum.fromMat4(proj);
    const frustumMesh = TriangleMesh.fromFrustum(frustum);
    expect(frustumMesh.isClosed()).toBe(true);
    expect(frustumMesh.isConvex()).toBe(true);
    expect(frustumMesh.signedVolume()).toBeGreaterThan(0);

    // Sphere
    const sphere = TriangleMesh.fromSphere(new Sphere({ x: 1, y: 2, z: 3 }, 2), 24, 16);
    expect(sphere.isClosed()).toBe(true);
    expect(sphere.isConvex(1e-4)).toBe(true);
    const exactSphereVol = (4 / 3) * Math.PI * 8;
    expect(sphere.signedVolume()).toBeGreaterThan(exactSphereVol * 0.94);
    expect(sphere.signedVolume()).toBeLessThanOrEqual(exactSphereVol + 1e-6);
    expect(sphere.getCentroid().approxEquals({ x: 1, y: 2, z: 3 }, 1e-3)).toBe(true);

    // Cylinder
    const cyl = TriangleMesh.fromCylinder(new Cylinder({ x: 0, y: 1, z: 0 }, 2, 5), 32);
    expect(cyl.isClosed()).toBe(true);
    expect(cyl.isConvex(1e-4)).toBe(true);
    const exactCylVol = Math.PI * 4 * 5;
    expect(cyl.signedVolume()).toBeGreaterThan(exactCylVol * 0.98);
    expect(cyl.signedVolume()).toBeLessThanOrEqual(exactCylVol + 1e-6);

    // Cone
    const cone = TriangleMesh.fromCone(
      new Cone({ x: 0, y: 3, z: 0 }, { x: 0, y: -1, z: 0 }, 3, 2),
      32,
    );
    expect(cone.isClosed()).toBe(true);
    expect(cone.isConvex(1e-4)).toBe(true);
    const exactConeVol = (Math.PI * 4 * 3) / 3;
    expect(cone.signedVolume()).toBeGreaterThan(exactConeVol * 0.98);
    expect(cone.signedVolume()).toBeLessThanOrEqual(exactConeVol + 1e-6);
  });

  it("handles concave meshes, winding numbers, containment, SDF, and clamping", () => {
    const lMesh = makeConcaveLMesh();
    expect(lMesh.isClosed()).toBe(true);
    expect(lMesh.isManifold()).toBe(true);
    expect(lMesh.isConvex()).toBe(false);
    // Area of L is 3, depth is 1 => volume = 3
    expect(lMesh.signedVolume()).toBeCloseTo(3, 6);

    // Inside bottom arm
    expect(lMesh.windingNumber({ x: 1.5, y: 0.5, z: 0.5 })).toBeCloseTo(1, 5);
    expect(lMesh.containsPoint({ x: 1.5, y: 0.5, z: 0.5 })).toBe(true);
    expect(lMesh.signedDistanceToPoint({ x: 1.5, y: 0.5, z: 0.5 })).toBeCloseTo(-0.5, 5);
    expect(lMesh.distanceToPoint({ x: 1.5, y: 0.5, z: 0.5 })).toBe(0);

    // Inside the concave notch (outside the L!)
    expect(lMesh.windingNumber({ x: 1.5, y: 1.5, z: 0.5 })).toBeCloseTo(0, 5);
    expect(lMesh.containsPoint({ x: 1.5, y: 1.5, z: 0.5 })).toBe(false);
    expect(lMesh.signedDistanceToPoint({ x: 1.5, y: 1.5, z: 0.5 })).toBeCloseTo(0.5, 5);
    expect(lMesh.distanceToPoint({ x: 1.5, y: 1.5, z: 0.5 })).toBeCloseTo(0.5, 5);

    // On surface
    expect(lMesh.containsPoint({ x: 1, y: 1, z: 0.5 })).toBe(true);
    expect(lMesh.signedDistanceToPoint({ x: 1, y: 1, z: 0.5 })).toBeCloseTo(0, 6);

    // Clamping outside point
    const clamped = lMesh.clampPoint({ x: 3, y: 0.5, z: 0.5 });
    expect(clamped.approxEquals({ x: 2, y: 0.5, z: 0.5 })).toBe(true);
    // Clamping inside point returns point unchanged
    const clampedIn = lMesh.clampPoint({ x: 0.5, y: 0.5, z: 0.5 });
    expect(clampedIn.approxEquals({ x: 0.5, y: 0.5, z: 0.5 })).toBe(true);
  });

  it("supports flipWinding, mergeVertices, normals, fromConvexHull, and transforms", () => {
    const box = TriangleMesh.fromAABB(new AABB3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 2, z: 2 }));
    const normals = box.getFaceNormals();
    expect(normals).toBeInstanceOf(Float32Array);
    expect(normals.length).toBe(12 * 3);
    for (let i = 0; i < normals.length; i += 3) {
      expect(Math.hypot(normals[i], normals[i + 1], normals[i + 2])).toBeCloseTo(1, 5);
    }
    const vNormals = box.getVertexNormals();
    expect(vNormals).toBeInstanceOf(Float32Array);
    expect(vNormals.length).toBe(8 * 3);
    for (let i = 0; i < vNormals.length; i += 3) {
      expect(Math.hypot(vNormals[i], vNormals[i + 1], vNormals[i + 2])).toBeCloseTo(1, 5);
    }

    // Flip winding negates signed volume
    box.flipWinding();
    expect(box.signedVolume()).toBeCloseTo(-8, 6);
    box.flipWinding();
    expect(box.signedVolume()).toBeCloseTo(8, 6);

    // mergeVertices welds duplicated triangle soup back into a closed mesh
    const soup = TriangleMesh.fromTriangles(box.getTriangles());
    expect(soup.vertexCount()).toBe(36);
    expect(soup.isClosed()).toBe(false);
    soup.mergeVertices(1e-6);
    expect(soup.vertexCount()).toBe(8);
    expect(soup.isClosed()).toBe(true);
    expect(soup.signedVolume()).toBeCloseTo(8, 6);

    // Transforms
    const t = new Transform3D(
      new Vec3(10, 0, 0),
      Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
      new Vec3(2, 2, 2),
    );
    const transformed = TriangleMesh.transformByTransform3D(box, t);
    expect(transformed.signedVolume()).toBeCloseTo(64, 4);

    const mat = Mat4.fromTranslation(1, 2, 3);
    const moved = TriangleMesh.transformByMat4(box, mat);
    expect(moved.getCentroid().approxEquals({ x: 2, y: 3, z: 4 })).toBe(true);

    // fromConvexHull
    const pts = [
      { x: 0, y: 0, z: 0 },
      { x: 2, y: 0, z: 0 },
      { x: 0, y: 2, z: 0 },
      { x: 0, y: 0, z: 2 },
      { x: 0.25, y: 0.25, z: 0.25 }, // interior point
    ];
    const hull = TriangleMesh.fromConvexHull(pts);
    expect(hull.isClosed()).toBe(true);
    expect(hull.isConvex()).toBe(true);
    expect(hull.vertexCount()).toBe(4);
    expect(hull.signedVolume()).toBeCloseTo(8 / 6, 5);
  });
});
