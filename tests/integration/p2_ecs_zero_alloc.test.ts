import { describe, expect, it } from "vitest";
import { Intersect2D } from "../../src/intersection/index.js";
import { Intersect3D } from "../../src/intersection/index.js";
import { Bezier2D } from "../../src/curves/Bezier2D.js";
import { AABB2D } from "../../src/geometry/2d/AABB2D.js";
import { Capsule2D } from "../../src/geometry/2d/Capsule2D.js";
import { Circle } from "../../src/geometry/2d/Circle.js";
import { Ellipse } from "../../src/geometry/2d/Ellipse.js";
import { Line2D } from "../../src/geometry/2d/Line2D.js";
import { OBB2D } from "../../src/geometry/2d/OBB2D.js";
import { OrientedCapsule2D } from "../../src/geometry/2d/OrientedCapsule2D.js";
import { Polygon } from "../../src/geometry/2d/Polygon.js";
import { Ray2D } from "../../src/geometry/2d/Ray2D.js";
import { Segment2D } from "../../src/geometry/2d/Segment2D.js";
import { Triangle2D } from "../../src/geometry/2d/Triangle2D.js";
import { Bezier3D } from "../../src/curves/Bezier3D.js";
import { AABB3D } from "../../src/geometry/3d/AABB3D.js";
import { Capsule3D } from "../../src/geometry/3d/Capsule3D.js";
import { Cone } from "../../src/geometry/3d/Cone.js";
import { ConvexMesh } from "../../src/geometry/3d/ConvexMesh.js";
import { Cylinder } from "../../src/geometry/3d/Cylinder.js";
import { Frustum } from "../../src/geometry/3d/Frustum.js";
import { Line3D } from "../../src/geometry/3d/Line3D.js";
import { TriangleMesh } from "../../src/geometry/3d/TriangleMesh.js";
import { OBB3D } from "../../src/geometry/3d/OBB3D.js";
import { OrientedCapsule3D } from "../../src/geometry/3d/OrientedCapsule3D.js";
import { Plane } from "../../src/geometry/3d/Plane.js";
import { Ray3D } from "../../src/geometry/3d/Ray3D.js";
import { Segment3D } from "../../src/geometry/3d/Segment3D.js";
import { Sphere } from "../../src/geometry/3d/Sphere.js";
import { Triangle3D } from "../../src/geometry/3d/Triangle3D.js";
import { Mat2 } from "../../src/linear/Mat2.js";
import { Mat3 } from "../../src/linear/Mat3.js";
import { Mat4 } from "../../src/linear/Mat4.js";
import { Quat } from "../../src/linear/Quat.js";
import { Transform2D } from "../../src/transform/Transform2D.js";
import { Transform3D } from "../../src/transform/Transform3D.js";
import { Vec2 } from "../../src/linear/Vec2.js";
import { Vec3 } from "../../src/linear/Vec3.js";
import { Vec4 } from "../../src/linear/Vec4.js";

describe("P2 ECS Buffer Interop & Zero-Allocation Cleanup", () => {
  describe("STRIDE constants match toArray() lengths across all 34 fixed-size classes", () => {
    it("verifies STRIDE === toArray().length for every fixed-size math & geometry type", () => {
      const pairs: Array<[number, number]> = [
        [Vec2.STRIDE, new Vec2().toArray().length],
        [Vec3.STRIDE, new Vec3().toArray().length],
        [Vec4.STRIDE, new Vec4().toArray().length],
        [Mat2.STRIDE, new Mat2().toArray().length],
        [Mat3.STRIDE, new Mat3().toArray().length],
        [Mat4.STRIDE, new Mat4().toArray().length],
        [Quat.STRIDE, new Quat().toArray().length],
        [Transform2D.STRIDE, new Transform2D().toArray().length],
        [Transform3D.STRIDE, new Transform3D().toArray().length],
        [AABB2D.STRIDE, new AABB2D().toArray().length],
        [Circle.STRIDE, new Circle().toArray().length],
        [OBB2D.STRIDE, new OBB2D().toArray().length],
        [Capsule2D.STRIDE, new Capsule2D().toArray().length],
        [OrientedCapsule2D.STRIDE, new OrientedCapsule2D().toArray().length],
        [Ellipse.STRIDE, new Ellipse().toArray().length],
        [Triangle2D.STRIDE, new Triangle2D().toArray().length],
        [Segment2D.STRIDE, new Segment2D().toArray().length],
        [Ray2D.STRIDE, new Ray2D().toArray().length],
        [Line2D.STRIDE, new Line2D().toArray().length],
        [Bezier2D.STRIDE, new Bezier2D().toArray().length],
        [AABB3D.STRIDE, new AABB3D().toArray().length],
        [Sphere.STRIDE, new Sphere().toArray().length],
        [OBB3D.STRIDE, new OBB3D().toArray().length],
        [Capsule3D.STRIDE, new Capsule3D().toArray().length],
        [OrientedCapsule3D.STRIDE, new OrientedCapsule3D().toArray().length],
        [Cylinder.STRIDE, new Cylinder().toArray().length],
        [Cone.STRIDE, new Cone().toArray().length],
        [Plane.STRIDE, new Plane().toArray().length],
        [Frustum.STRIDE, new Frustum().toArray().length],
        [Triangle3D.STRIDE, new Triangle3D().toArray().length],
        [Segment3D.STRIDE, new Segment3D().toArray().length],
        [Ray3D.STRIDE, new Ray3D().toArray().length],
        [Line3D.STRIDE, new Line3D().toArray().length],
        [Bezier3D.STRIDE, new Bezier3D().toArray().length],
      ];
      expect(pairs.length).toBe(34);
      for (const [stride, len] of pairs) {
        expect(stride).toBe(len);
      }
    });
  });

  describe("Cone & Frustum SoA buffer interop", () => {
    it("round-trips Cone via instance and static fromSoA/toSoA", () => {
      const n = 3;
      const ax = new Float32Array(n);
      const ay = new Float32Array(n);
      const az = new Float32Array(n);
      const dx = new Float32Array(n);
      const dy = new Float32Array(n);
      const dz = new Float32Array(n);
      const h = new Float32Array(n);
      const r = new Float32Array(n);

      const c1 = new Cone({ x: 1, y: 2, z: 3 }, { x: 0, y: -1, z: 0 }, 5, 2.5);
      c1.toSoA(ax, ay, az, dx, dy, dz, h, r, 1);
      const read1 = Cone.fromSoA(ax, ay, az, dx, dy, dz, h, r, 1);
      expect(read1.approxEquals(c1, 1e-6)).toBe(true);

      const c2 = new Cone({ x: -4, y: 0.5, z: 7 }, { x: 1, y: 0, z: 0 }, 3, 1.25);
      Cone.toSoA(c2, ax, ay, az, dx, dy, dz, h, r, 2);
      const read2 = new Cone().fromSoA(ax, ay, az, dx, dy, dz, h, r, 2);
      expect(read2.approxEquals(c2, 1e-6)).toBe(true);
    });

    it("round-trips Frustum via instance and static fromSoA/toSoA", () => {
      const n = 2;
      const lefts = new Float32Array(n * 4);
      const rights = new Float32Array(n * 4);
      const bottoms = new Float32Array(n * 4);
      const tops = new Float32Array(n * 4);
      const nears = new Float32Array(n * 4);
      const fars = new Float32Array(n * 4);

      const proj = Mat4.perspectiveZO(Math.PI / 3, 16 / 9, 0.1, 100);
      const f = Frustum.fromMat4ZO(proj);
      f.toSoA(lefts, rights, bottoms, tops, nears, fars, 1);

      const loaded = Frustum.fromSoA(lefts, rights, bottoms, tops, nears, fars, 1);
      expect(loaded.approxEquals(f, 1e-5)).toBe(true);

      Frustum.toSoA(Frustum.UNIT, lefts, rights, bottoms, tops, nears, fars, 0);
      const loadedUnit = new Frustum().fromSoA(lefts, rights, bottoms, tops, nears, fars, 0);
      expect(loadedUnit.approxEquals(Frustum.UNIT, 1e-6)).toBe(true);
    });
  });

  describe("TriangleMesh & ConvexMesh lossless toArray/fromArray index round-trip", () => {
    it("preserves both positions and non-trivial triangle indices across toArray/fromArray with offset", () => {
      const boxMesh = TriangleMesh.fromAABB(
        new AABB3D({ x: -1, y: -2, z: -3 }, { x: 4, y: 5, z: 6 }),
      );
      const raw = boxMesh.toArray();
      expect(raw[0]).toBe(boxMesh.vertexCount());
      expect(raw[1]).toBe(boxMesh.indices.length);
      expect(raw.length).toBe(2 + boxMesh.positions.length + boxMesh.indices.length);

      const restored = TriangleMesh.fromArray(raw);
      expect(restored.equals(boxMesh)).toBe(true);

      // Pack into Float32Array at non-zero offset
      const buf = new Float32Array(raw.length + 10);
      boxMesh.toArray(buf, 5);
      const fromOffset = new TriangleMesh().fromArray(buf, 5);
      expect(fromOffset.equals(boxMesh)).toBe(true);

      // ConvexMesh lossless round-trip
      const hull = ConvexMesh.fromAABB(new AABB3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 3, z: 4 }));
      const hullArr = hull.toArray();
      const restoredHull = ConvexMesh.fromArray(hullArr);
      expect(restoredHull.equals(hull)).toBe(true);

      // Truncated buffer safely clears without NaN
      expect(TriangleMesh.fromArray([1]).isEmpty()).toBe(true);
      expect(ConvexMesh.fromArray([]).isEmpty()).toBe(true);
    });
  });

  describe("Refactored zero-allocation geometry, transform, and intersection queries", () => {
    it("verifies Cone, Frustum.getBounds, Transform3D.lookAt, OBB3D.transformByMat4, Triangle*, Polygon, Ellipse, Bezier*", () => {
      // Cone
      const cone = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -2, z: 0 }, 4, 2);
      const coneBounds = cone.getBounds();
      expect(coneBounds.min.approxEquals({ x: -2, y: 0, z: -2 })).toBe(true);
      expect(coneBounds.max.approxEquals({ x: 2, y: 4, z: 2 })).toBe(true);
      expect(cone.signedDistanceToPoint({ x: 0, y: 5, z: 0 })).toBeCloseTo(1, 6);

      // Frustum.getBounds (finite and capped infinite)
      const unitBounds = Frustum.getBounds(Frustum.UNIT);
      expect(unitBounds.min.approxEquals({ x: -1, y: -1, z: -1 })).toBe(true);
      expect(unitBounds.max.approxEquals({ x: 1, y: 1, z: 1 })).toBe(true);
      const infFrustum = Frustum.fromMat4ReversedZO(
        Mat4.perspectiveReversedZO(Math.PI / 2, 1, 1, Infinity),
      );
      const capped = Frustum.getBounds(infFrustum, 9, new AABB3D());
      expect(capped.min.z).toBeCloseTo(-10, 5);
      expect(capped.max.z).toBeCloseTo(-1, 5);

      // Transform3D.lookAt matches Quat.lookRotation
      const t = new Transform3D({ x: 1, y: 2, z: 3 });
      t.lookAt({ x: 4, y: 6, z: -2 });
      const expectedRot = Quat.lookRotation({ x: 3, y: 4, z: -5 });
      expect(t.rotation.rotationEquals(expectedRot, 1e-6)).toBe(true);

      // OBB3D.transformByMat4
      const obb = new OBB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 2, z: 3 });
      const m = Mat4.fromTRS(
        new Vec3(10, 0, 0),
        Quat.fromAxisAngle(Vec3.UP, Math.PI / 2),
        new Vec3(2, 2, 2),
      );
      obb.transformByMat4(m);
      expect(obb.center.approxEquals({ x: 10, y: 0, z: 0 })).toBe(true);
      expect(obb.halfExtents.approxEquals({ x: 2, y: 4, z: 6 }, 1e-5)).toBe(true);

      // Triangle2D & Triangle3D distanceToPoint
      const tri2 = new Triangle2D({ x: 0, y: 0 }, { x: 2, y: 0 }, { x: 0, y: 2 });
      expect(tri2.distanceToPoint({ x: 0.5, y: 0.5 })).toBe(0);
      expect(tri2.distanceToPoint({ x: -3, y: 0 })).toBeCloseTo(3, 6);
      const tri3 = new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }, { x: 0, y: 2, z: 0 });
      expect(tri3.distanceToPoint({ x: 0.5, y: 0.5, z: 4 })).toBeCloseTo(4, 6);

      // Polygon signedDistanceToPoint
      const poly = new Polygon([
        { x: 0, y: 0 },
        { x: 4, y: 0 },
        { x: 4, y: 4 },
        { x: 0, y: 4 },
      ]);
      expect(poly.signedDistanceToPoint({ x: 2, y: 2 })).toBeCloseTo(-2, 6);
      expect(poly.signedDistanceToPoint({ x: 7, y: 2 })).toBeCloseTo(3, 6);

      // Ellipse clampPoint & signedDistanceToPoint
      const ell = new Ellipse({ x: 0, y: 0 }, 4, 2, 0);
      expect(ell.signedDistanceToPoint({ x: 6, y: 0 })).toBeCloseTo(2, 6);
      expect(ell.signedDistanceToPoint({ x: 0, y: 0 })).toBeCloseTo(-2, 6);
      expect(ell.clampPoint({ x: 6, y: 0 }).approxEquals({ x: 4, y: 0 }, 1e-5)).toBe(true);

      // Bezier2D & Bezier3D getBounds and closestPointToPointParameter
      const b2 = new Bezier2D({ x: 0, y: 0 }, { x: 0, y: 4 }, { x: 4, y: 4 }, { x: 4, y: 0 });
      const b2Bounds = b2.getBounds();
      expect(b2Bounds.min.approxEquals({ x: 0, y: 0 })).toBe(true);
      expect(b2Bounds.max.approxEquals({ x: 4, y: 3 })).toBe(true);
      expect(b2.closestPointToPointParameter({ x: 2, y: 3 })).toBeCloseTo(0.5, 4);

      const b3 = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 0, y: 4, z: 0 },
        { x: 4, y: 4, z: 0 },
        { x: 4, y: 0, z: 0 },
      );
      const b3Bounds = b3.getBounds();
      expect(b3Bounds.min.approxEquals({ x: 0, y: 0, z: 0 })).toBe(true);
      expect(b3Bounds.max.approxEquals({ x: 4, y: 3, z: 0 })).toBe(true);
      expect(b3.closestPointToPointParameter({ x: 2, y: 3, z: 5 })).toBeCloseTo(0.5, 4);
    });

    it("verifies Intersect2D and Intersect3D boolean wrappers and *ContainsOBB helpers", () => {
      const box2 = new AABB2D({ x: -1, y: -1 }, { x: 1, y: 1 });
      const cap2 = new Capsule2D({ x: 1.5, y: 0 }, { x: 1.5, y: 2 }, 0.6);
      expect(Intersect2D.capsuleIntersectsAABB(cap2, box2)).toBe(true);
      expect(Intersect2D.rayIntersectsAABB(new Ray2D({ x: -5, y: 0 }, { x: 1, y: 0 }), box2)).toBe(
        true,
      );
      expect(Intersect2D.rayIntersectsAABB(new Ray2D({ x: -5, y: 5 }, { x: 1, y: 0 }), box2)).toBe(
        false,
      );

      const bigBox = new AABB3D({ x: -5, y: -5, z: -5 }, { x: 5, y: 5, z: 5 });
      const smallOBB = new OBB3D(
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 1, z: 1 },
        Quat.fromAxisAngle(Vec3.UP, Math.PI / 4),
      );
      const farOBB = new OBB3D({ x: 10, y: 0, z: 0 }, { x: 1, y: 1, z: 1 });
      expect(Intersect3D.aabbContainsOBB(bigBox, smallOBB)).toBe(true);
      expect(Intersect3D.aabbContainsOBB(bigBox, farOBB)).toBe(false);
      expect(Intersect3D.sphereContainsOBB(new Sphere({ x: 0, y: 0, z: 0 }, 5), smallOBB)).toBe(
        true,
      );
      expect(
        Intersect3D.rayIntersectsAABB(
          new Ray3D({ x: -10, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }),
          bigBox,
        ),
      ).toBe(true);
    });
  });
});
