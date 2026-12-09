import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Cone } from "../../../src/geometry/3d/Cone.js";
import { ConvexMesh } from "../../../src/geometry/3d/ConvexMesh.js";
import { Cylinder } from "../../../src/geometry/3d/Cylinder.js";
import { Frustum } from "../../../src/geometry/3d/Frustum.js";
import { OBB3D } from "../../../src/geometry/3d/OBB3D.js";
import { Sphere } from "../../../src/geometry/3d/Sphere.js";
import { Triangle3D } from "../../../src/geometry/3d/Triangle3D.js";
import { TriangleMesh } from "../../../src/geometry/3d/TriangleMesh.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("ConvexMesh", () => {
  describe("construction, defaults, constants & immutability", () => {
    it("constructs empty defaults matching ConvexMesh.EMPTY and freezes EMPTY", () => {
      const cm = new ConvexMesh();
      expect(cm.isEmpty()).toBe(true);
      expect(ConvexMesh.isEmpty(cm)).toBe(true);
      expect(cm.equals(ConvexMesh.EMPTY)).toBe(true);
      expect(Object.isFrozen(ConvexMesh.EMPTY)).toBe(true);
      expect(ConvexMesh.EPSILON).toBeGreaterThan(0);
    });

    it("constructs from raw positions and indices, handling partial/empty arrays", () => {
      // Fewer than 3 floats -> empty positions
      const tooShort = new ConvexMesh([1, 2], [0, 1, 2]);
      expect(tooShort.vertexCount()).toBe(0);
      expect(tooShort.indices.length).toBe(3);

      // Trailing incomplete coordinates truncated to complete 3-float vertices
      const partial = new ConvexMesh([0, 0, 0, 1, 0, 0, 0, 1, 0, 99, 88]);
      expect(partial.vertexCount()).toBe(3);
      expect(partial.triangleCount()).toBe(0);

      // Full tetrahedron
      const tet = new ConvexMesh(
        [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1],
        [0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3],
      );
      expect(tet.vertexCount()).toBe(4);
      expect(tet.triangleCount()).toBe(4);
      expect(tet.isClosed()).toBe(true);
      expect(tet.isConvex()).toBe(true);
    });
  });

  describe("mutators, vertex access, copying, cloning & TriangleMesh conversion", () => {
    it("supports set (reallocation & reuse), fromVertices, getVertex, setVertex, clear, makeEmpty, copy, clone, from, and toTriangleMesh", () => {
      const cm = new ConvexMesh();
      const verts = [new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(0, 1, 0), new Vec3(0, 0, 1)];
      const idx = [0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3];

      expect(cm.fromVertices(verts, idx)).toBe(cm);
      expect(cm.vertexCount()).toBe(4);
      expect(cm.triangleCount()).toBe(4);

      // Reuse existing typed arrays when sizes match
      const origPos = cm.positions;
      const origIdx = cm.indices;
      cm.fromVertices(verts, idx);
      expect(cm.positions).toBe(origPos);
      expect(cm.indices).toBe(origIdx);

      cm.set(origPos, origIdx);
      expect(cm.positions).toBe(origPos);
      expect(cm.indices).toBe(origIdx);

      // Static fromVertices with out
      const out = new ConvexMesh();
      expect(ConvexMesh.fromVertices(verts, idx, out)).toBe(out);
      expect(out.equals(cm)).toBe(true);

      // getVertex & setVertex (including out-of-bounds no-op)
      const vOut = new Vec3();
      expect(cm.getVertex(1, vOut)).toBe(vOut);
      expect(vOut).toEqual({ x: 1, y: 0, z: 0 });
      expect(ConvexMesh.getVertex(cm, 2)).toEqual({ x: 0, y: 1, z: 0 });

      expect(cm.setVertex(1, { x: 2, y: 0, z: 0 })).toBe(cm);
      expect(cm.getVertex(1)).toEqual({ x: 2, y: 0, z: 0 });
      cm.setVertex(-1, { x: 9, y: 9, z: 9 });
      cm.setVertex(99, { x: 9, y: 9, z: 9 });
      expect(cm.vertexCount()).toBe(4);

      // copy, clone, static from, toTriangleMesh
      const cloned = cm.clone();
      expect(cloned).not.toBe(cm);
      expect(cloned.equals(cm)).toBe(true);

      const copied = new ConvexMesh();
      expect(copied.copy(cm)).toBe(copied);
      expect(copied.equals(cm)).toBe(true);

      const fromOut = new ConvexMesh();
      expect(ConvexMesh.from(cm, fromOut)).toBe(fromOut);
      expect(fromOut.equals(cm)).toBe(true);

      const triOut = new TriangleMesh();
      expect(cm.toTriangleMesh(triOut)).toBe(triOut);
      expect(triOut.equals(cm)).toBe(true);
      expect(cm.toTriangleMesh().equals(cm)).toBe(true);

      // clear & makeEmpty
      expect(cm.clear()).toBe(cm);
      expect(cm.isEmpty()).toBe(true);
      copied.makeEmpty();
      expect(copied.isEmpty()).toBe(true);
    });
  });

  describe("array serialization (toArray / fromArray)", () => {
    it("round-trips toArray and fromArray with default and non-zero offsets", () => {
      const box = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));
      const arr = box.toArray();
      expect(arr[0]).toBe(8);
      expect(arr[1]).toBe(36);
      expect(arr.length).toBe(2 + 8 * 3 + 36);

      const roundTrip = ConvexMesh.fromArray(arr);
      expect(roundTrip.equals(box)).toBe(true);

      // Non-zero offset into preallocated buffer
      const buf = new Float32Array(arr.length + 10);
      expect(box.toArray(buf, 5)).toBe(buf);
      const out = new ConvexMesh();
      expect(ConvexMesh.fromArray(buf, 5, out)).toBe(out);
      expect(out.equals(box)).toBe(true);

      // Reuse buffers on second fromArray of same size
      const posRef = out.positions;
      const idxRef = out.indices;
      out.fromArray(buf, 5);
      expect(out.positions).toBe(posRef);
      expect(out.indices).toBe(idxRef);

      // Short / truncated buffer clears or clamps gracefully
      const cleared = box.clone();
      cleared.fromArray([1], 0);
      expect(cleared.isEmpty()).toBe(true);

      const clamped = new ConvexMesh();
      clamped.fromArray([10, 30, 1, 2, 3, 4, 5, 6], 0);
      expect(clamped.vertexCount()).toBe(2);
      expect(clamped.indices.length).toBe(0);
    });
  });

  describe("Quickhull & primitive builders", () => {
    it("computes 3D convex hulls via fromPoints for degenerate, cube, and Fibonacci sphere clouds", () => {
      // Degenerate: < 4 points, collinear, coplanar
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

      // Cube with interior points
      const cubePts: Vec3[] = [
        new Vec3(-1, -1, -1),
        new Vec3(1, -1, -1),
        new Vec3(1, 1, -1),
        new Vec3(-1, 1, -1),
        new Vec3(-1, -1, 1),
        new Vec3(1, -1, 1),
        new Vec3(1, 1, 1),
        new Vec3(-1, 1, 1),
        new Vec3(0, 0, 0),
        new Vec3(0.5, -0.5, 0.25),
        new Vec3(-0.7, 0.3, -0.4),
        new Vec3(0.1, 0.8, 0.9),
      ];
      const out = new ConvexMesh();
      expect(ConvexMesh.fromPoints(cubePts, out)).toBe(out);
      expect(out.isClosed()).toBe(true);
      expect(out.isConvex()).toBe(true);
      expect(out.vertexCount()).toBe(8);
      expect(out.signedVolume()).toBeCloseTo(8, 5);
      for (const p of cubePts) {
        expect(out.containsPoint(p)).toBe(true);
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

    it("builds convex hulls via fromTriangleMesh and fromTriangles", () => {
      const boxMesh = TriangleMesh.fromAABB(
        new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }),
      );
      const fromMeshOut = new ConvexMesh();
      expect(ConvexMesh.fromTriangleMesh(boxMesh, fromMeshOut)).toBe(fromMeshOut);
      expect(fromMeshOut.isConvex()).toBe(true);
      expect(fromMeshOut.signedVolume()).toBeCloseTo(8, 5);

      const tris = [
        new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }, { x: 0, y: 2, z: 0 }),
        new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 2 }, { x: 2, y: 0, z: 0 }),
      ];
      const fromTrisOut = new ConvexMesh();
      expect(ConvexMesh.fromTriangles(tris, fromTrisOut)).toBe(fromTrisOut);
      expect(fromTrisOut.isConvex()).toBe(true);
      expect(fromTrisOut.signedVolume()).toBeCloseTo((2 * 2 * 2) / 6, 5);
    });

    it("builds convex meshes from AABB, OBB, Frustum, Sphere, Cylinder, and Cone", () => {
      const out = new ConvexMesh();

      expect(
        ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }), out),
      ).toBe(out);
      expect(out.vertexCount()).toBe(8);
      expect(out.triangleCount()).toBe(12);
      expect(out.isConvex()).toBe(true);

      expect(
        ConvexMesh.fromOBB(
          new OBB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 2, z: 3 }, Quat.IDENTITY),
          out,
        ),
      ).toBe(out);
      expect(out.isConvex()).toBe(true);
      expect(out.volume()).toBeCloseTo(48, 4);

      const frustum = Frustum.fromMat4(Mat4.perspective(Math.PI / 3, 1, 1, 5));
      expect(ConvexMesh.fromFrustum(frustum, undefined, out)).toBe(out);
      expect(out.isConvex()).toBe(true);

      expect(ConvexMesh.fromSphere(new Sphere({ x: 0, y: 0, z: 0 }, 1), 12, 8, out)).toBe(out);
      expect(out.isConvex(1e-4)).toBe(true);

      expect(ConvexMesh.fromCylinder(new Cylinder({ x: 0, y: 0, z: 0 }, 1, 2), 16, out)).toBe(out);
      expect(out.isConvex(1e-4)).toBe(true);

      expect(
        ConvexMesh.fromCone(new Cone({ x: 0, y: 1, z: 0 }, { x: 0, y: -1, z: 0 }, 2, 1), 16, out),
      ).toBe(out);
      expect(out.isConvex(1e-4)).toBe(true);
    });
  });

  describe("geometric properties, normals, planes & support", () => {
    it("computes counts, triangles, bounds, volume, area, centroid, face/vertex normals, isClosed, and isConvex", () => {
      const box = ConvexMesh.fromAABB(new AABB3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 4, z: 6 }));

      expect(ConvexMesh.vertexCount(box)).toBe(8);
      expect(ConvexMesh.triangleCount(box)).toBe(12);

      const triOut = new Triangle3D();
      expect(box.getTriangle(0, triOut)).toBe(triOut);
      expect(ConvexMesh.getTriangle(box, 0).equals(triOut)).toBe(true);
      expect(box.getTriangles()).toHaveLength(12);
      expect(ConvexMesh.getTriangles(box)).toHaveLength(12);

      const boundsOut = new AABB3D();
      expect(box.getBounds(boundsOut)).toBe(boundsOut);
      expect(boundsOut.min).toEqual({ x: 0, y: 0, z: 0 });
      expect(boundsOut.max).toEqual({ x: 2, y: 4, z: 6 });
      expect(ConvexMesh.getBounds(box).equals(boundsOut)).toBe(true);

      expect(box.signedVolume()).toBeCloseTo(48, 5);
      expect(ConvexMesh.signedVolume(box)).toBeCloseTo(48, 5);
      expect(box.volume()).toBeCloseTo(48, 5);
      expect(ConvexMesh.volume(box)).toBeCloseTo(48, 5);
      expect(box.surfaceArea()).toBeCloseTo(2 * (8 + 12 + 24), 5);
      expect(ConvexMesh.surfaceArea(box)).toBeCloseTo(88, 5);

      const centOut = new Vec3();
      expect(box.getCentroid(centOut)).toBe(centOut);
      expect(centOut.approxEquals({ x: 1, y: 2, z: 3 }, 1e-5)).toBe(true);
      expect(ConvexMesh.getCentroid(box).approxEquals({ x: 1, y: 2, z: 3 }, 1e-5)).toBe(true);

      // Face normal & face normals array
      const nOut = new Vec3();
      expect(box.getFaceNormal(0, nOut)).toBe(nOut);
      expect(nOut.length()).toBeCloseTo(1, 5);
      expect(ConvexMesh.getFaceNormal(box, 0).equals(nOut)).toBe(true);

      const faceNormals = box.getFaceNormals();
      expect(faceNormals.length).toBe(12 * 3);
      const faceNormalsBuf = new Float32Array(12 * 3);
      expect(ConvexMesh.getFaceNormals(box, faceNormalsBuf)).toBe(faceNormalsBuf);
      expect(faceNormalsBuf).toEqual(faceNormals);

      // Vertex normals array
      const vertNormals = box.getVertexNormals();
      expect(vertNormals.length).toBe(8 * 3);
      for (let i = 0; i < 8; i++) {
        const len = Math.hypot(vertNormals[i * 3], vertNormals[i * 3 + 1], vertNormals[i * 3 + 2]);
        expect(len).toBeCloseTo(1, 5);
      }
      const vertNormalsBuf = new Float32Array(8 * 3);
      expect(ConvexMesh.getVertexNormals(box, vertNormalsBuf)).toBe(vertNormalsBuf);

      expect(ConvexMesh.isClosed(box)).toBe(true);
      expect(ConvexMesh.isConvex(box)).toBe(true);
    });

    it("computes deduplicated face planes and skips degenerate/out-of-bounds triangles", () => {
      const box = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -2, z: -3 }, { x: 1, y: 2, z: 3 }));
      const planes = box.getFacePlanes();
      expect(planes).toHaveLength(6);
      for (const plane of planes) {
        expect(plane.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBeLessThan(0);
      }

      // Empty mesh -> []
      expect(new ConvexMesh().getFacePlanes()).toEqual([]);

      // Mesh with degenerate zero-area triangle & out-of-bounds index triangle
      const bad = new ConvexMesh([0, 0, 0, 1, 0, 0, 2, 0, 0], [0, 1, 2, 0, 1, 99]);
      expect(bad.getFacePlanes()).toEqual([]);
    });

    it("computes getSupportIndex and getSupport (normal and empty)", () => {
      const box = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -2, z: -3 }, { x: 1, y: 2, z: 3 }));
      const idx = box.getSupportIndex({ x: 1, y: 1, z: 1 });
      expect(idx).toBeGreaterThanOrEqual(0);
      expect(box.getVertex(idx).approxEquals({ x: 1, y: 2, z: 3 })).toBe(true);

      const supOut = new Vec3();
      expect(box.getSupport({ x: -1, y: -1, z: -1 }, supOut)).toBe(supOut);
      expect(supOut.approxEquals({ x: -1, y: -2, z: -3 })).toBe(true);

      // Empty mesh
      const empty = new ConvexMesh();
      expect(empty.getSupportIndex({ x: 1, y: 0, z: 0 })).toBe(-1);
      expect(empty.getSupport({ x: 1, y: 0, z: 0 })).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("transforms (preserving outward-CCW winding)", () => {
    it("translates and rotates around origin and custom pivot (mutating and static out)", () => {
      const box = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));
      const out = new ConvexMesh();

      expect(ConvexMesh.translate(box, { x: 3, y: 4, z: 5 }, out)).toBe(out);
      expect(out.getCentroid().approxEquals({ x: 3, y: 4, z: 5 }, 1e-5)).toBe(true);

      // Rotate 90 deg around Z with default origin pivot
      const q = Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2);
      const shifted = ConvexMesh.translate(box, { x: 2, y: 0, z: 0 });
      expect(ConvexMesh.rotate(shifted, q, undefined, out)).toBe(out);
      expect(out.getCentroid().approxEquals({ x: 0, y: 2, z: 0 }, 1e-5)).toBe(true);
      expect(out.isConvex()).toBe(true);

      // Rotate 90 deg around Z with custom pivot (2, 0, 0) -> centroid stays at (2, 0, 0)
      expect(ConvexMesh.rotate(shifted, q, { x: 2, y: 0, z: 0 }, out)).toBe(out);
      expect(out.getCentroid().approxEquals({ x: 2, y: 0, z: 0 }, 1e-5)).toBe(true);
    });

    it("scales uniformly & non-uniformly with custom pivot and flips winding on negative determinant", () => {
      const box = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));
      const out = new ConvexMesh();

      const negUniform = ConvexMesh.scale(box, -2, undefined, out);
      expect(negUniform).toBe(out);
      expect(negUniform.signedVolume()).toBeCloseTo(64, 5);
      expect(negUniform.isConvex()).toBe(true);
      expect(negUniform.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);

      // Positive scale around pivot (1, 0, 0)
      const pivoted = ConvexMesh.scale(box, 2, { x: 1, y: 0, z: 0 });
      expect(pivoted.getCentroid().approxEquals({ x: -1, y: 0, z: 0 }, 1e-5)).toBe(true);

      const negAxis = ConvexMesh.scaleBy(box, { x: -1, y: 2, z: 3 }, { x: 0, y: 0, z: 0 }, out);
      expect(negAxis).toBe(out);
      expect(negAxis.signedVolume()).toBeCloseTo(48, 5);
      expect(negAxis.isConvex()).toBe(true);

      // Positive scaleBy (two negative axes -> positive det, no flip)
      const doubleNeg = ConvexMesh.scaleBy(box, { x: -1, y: -2, z: 3 });
      expect(doubleNeg.signedVolume()).toBeCloseTo(48, 5);
      expect(doubleNeg.isConvex()).toBe(true);
    });

    it("transforms by Transform3D and Mat4 (positive and negative reflections)", () => {
      const box = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));
      const out = new ConvexMesh();

      const negTransform = ConvexMesh.transformByTransform3D(
        box,
        new Transform3D(new Vec3(5, 0, 0), Quat.IDENTITY, new Vec3(-1, 1, 1)),
        out,
      );
      expect(negTransform).toBe(out);
      expect(negTransform.signedVolume()).toBeCloseTo(8, 5);
      expect(negTransform.isConvex()).toBe(true);
      expect(negTransform.containsPoint({ x: 5, y: 0, z: 0 })).toBe(true);

      const negMat = ConvexMesh.transformByMat4(box, Mat4.fromScaling(-1, 1, 1), out);
      expect(negMat).toBe(out);
      expect(negMat.signedVolume()).toBeCloseTo(8, 5);
      expect(negMat.isConvex()).toBe(true);
    });
  });

  describe("spatial queries", () => {
    it("evaluates containsPoint, closestPointOnSurface, clampPoint, SDF, distance, and distanceSq", () => {
      const box = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -2, z: -3 }, { x: 1, y: 2, z: 3 }));

      // containsPoint
      expect(box.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);
      expect(box.containsPoint({ x: 1, y: 2, z: 3 })).toBe(true);
      expect(box.containsPoint({ x: 1.01, y: 0, z: 0 })).toBe(false);
      expect(box.containsPoint({ x: Number.NaN, y: 0, z: 0 })).toBe(false);
      expect(box.containsPoint({ x: Number.POSITIVE_INFINITY, y: 0, z: 0 })).toBe(false);

      // Exact SDF
      expect(box.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBeCloseTo(-1, 6);
      expect(box.signedDistanceToPoint({ x: 0.5, y: 0, z: 0 })).toBeCloseTo(-0.5, 6);
      expect(box.signedDistanceToPoint({ x: 1, y: 0, z: 0 })).toBeCloseTo(0, 6);
      expect(box.signedDistanceToPoint({ x: 4, y: 0, z: 0 })).toBeCloseTo(3, 6);
      expect(box.signedDistanceToPoint({ x: 4, y: 6, z: 3 })).toBeCloseTo(5, 6);

      // distanceToPoint & distanceToPointSq
      expect(box.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(0);
      expect(box.distanceToPoint({ x: 4, y: 6, z: 3 })).toBeCloseTo(5, 6);
      expect(box.distanceToPointSq({ x: 0, y: 0, z: 0 })).toBe(0);
      expect(box.distanceToPointSq({ x: 4, y: 6, z: 3 })).toBeCloseTo(25, 5);

      // closestPointOnSurface & clampPoint
      const surfOut = new Vec3();
      expect(box.closestPointOnSurface({ x: 5, y: 0, z: 0 }, surfOut)).toBe(surfOut);
      expect(surfOut.approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);

      const clampOut = new Vec3();
      expect(box.clampPoint({ x: 0.2, y: 0.3, z: 0.4 }, clampOut)).toBe(clampOut);
      expect(clampOut.approxEquals({ x: 0.2, y: 0.3, z: 0.4 })).toBe(true);
      expect(box.clampPoint({ x: 5, y: 0, z: 0 }).approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
    });

    it("handles empty and degenerate/out-of-bounds meshes in spatial queries", () => {
      const empty = new ConvexMesh();
      expect(empty.containsPoint({ x: 0, y: 0, z: 0 })).toBe(false);
      expect(empty.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPointSq({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.clampPoint({ x: 5, y: 5, z: 5 })).toEqual({ x: 0, y: 0, z: 0 });

      // Degenerate zero-area + OOB triangles only -> validFaces === 0
      const degenerate = new ConvexMesh([0, 0, 0, 1, 0, 0, 2, 0, 0], [0, 1, 2, 0, 1, 99]);
      expect(degenerate.containsPoint({ x: 0, y: 0, z: 0 })).toBe(false);
      expect(degenerate.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(degenerate.distanceToPointSq({ x: 0, y: 0, z: 0 })).toBe(Infinity);
    });
  });

  describe("validation, comparisons & diagnostics", () => {
    it("supports equals, approxEquals, isFinite, and toString (instance and static)", () => {
      const a = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));
      const b = a.clone();

      expect(a.equals(b)).toBe(true);
      expect(ConvexMesh.equals(a, b)).toBe(true);

      b.positions[0] += 1e-6;
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b, 1e-5)).toBe(true);
      expect(ConvexMesh.approxEquals(a, b, 1e-5)).toBe(true);
      expect(a.approxEquals(b, 1e-7)).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(ConvexMesh.isFinite(a)).toBe(true);

      b.positions[0] = Number.NaN;
      expect(b.isFinite()).toBe(false);

      const oob = new ConvexMesh([0, 0, 0, 1, 0, 0, 0, 1, 0], [0, 1, 99]);
      expect(oob.isFinite()).toBe(false);

      expect(a.toString()).toBe("ConvexMesh(vertices: 8, triangles: 12)");
    });
  });
});
