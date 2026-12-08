import { describe, expect, it } from "vitest";

import { Intersect2D } from "../../src/intersection/index.js";
import { Intersect3D } from "../../src/intersection/index.js";
import { Bezier2D } from "../../src/curves/Bezier2D.js";
import { AABB2D } from "../../src/geometry/2d/AABB2D.js";
import { Capsule2D } from "../../src/geometry/2d/Capsule2D.js";
import { Circle } from "../../src/geometry/2d/Circle.js";
import { OBB2D } from "../../src/geometry/2d/OBB2D.js";
import { OrientedCapsule2D } from "../../src/geometry/2d/OrientedCapsule2D.js";
import { Polygon } from "../../src/geometry/2d/Polygon.js";
import { Segment2D } from "../../src/geometry/2d/Segment2D.js";
import { Triangle2D } from "../../src/geometry/2d/Triangle2D.js";
import { Bezier3D } from "../../src/curves/Bezier3D.js";
import { AABB3D } from "../../src/geometry/3d/AABB3D.js";
import { Capsule3D } from "../../src/geometry/3d/Capsule3D.js";
import { Cone } from "../../src/geometry/3d/Cone.js";
import { ConvexMesh } from "../../src/geometry/3d/ConvexMesh.js";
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
import { Mat3 } from "../../src/linear/Mat3.js";
import { Mat4 } from "../../src/linear/Mat4.js";
import { Quat } from "../../src/linear/Quat.js";
import { Transform2D } from "../../src/transform/Transform2D.js";
import { Transform3D } from "../../src/transform/Transform3D.js";
import { Vec2 } from "../../src/linear/Vec2.js";
import { Vec3 } from "../../src/linear/Vec3.js";
import { Vec4 } from "../../src/linear/Vec4.js";

describe("P0 Regressions, Reversed-Z, Infinite Frustum, and TypedArray Meshes", () => {
  describe("Mat4 Reversed-Z & Frustum infinite far plane", () => {
    it("maps near -> 1 and far -> 0 in perspectiveReversedZO (finite and infinite) and orthoReversedZO", () => {
      const pFin = Mat4.perspectiveReversedZO(Math.PI / 2, 1, 0.1, 100);
      const nearPt = pFin.transformVec4(new Vec4(0, 0, -0.1, 1));
      const farPt = pFin.transformVec4(new Vec4(0, 0, -100, 1));
      const midPt = pFin.transformVec4(new Vec4(0, 0, -10, 1));
      expect(nearPt.z / nearPt.w).toBeCloseTo(1, 6);
      expect(farPt.z / farPt.w).toBeCloseTo(0, 6);
      expect(midPt.z / midPt.w).toBeGreaterThan(0);
      expect(midPt.z / midPt.w).toBeLessThan(1);

      const pInf = Mat4.perspectiveReversedZO(Math.PI / 2, 1, 0.1, Number.POSITIVE_INFINITY);
      expect(pInf.m22).toBe(0);
      expect(pInf.m23).toBeCloseTo(0.1, 12);
      const infNear = pInf.transformVec4(new Vec4(0, 0, -0.1, 1));
      const infFar = pInf.transformVec4(new Vec4(0, 0, -1000, 1));
      expect(infNear.z / infNear.w).toBeCloseTo(1, 6);
      expect(infFar.z / infFar.w).toBeCloseTo(0.1 / 1000, 10);

      const oRev = Mat4.orthoReversedZO(-2, 2, -2, 2, 1, 11);
      const oNear = oRev.transformVec4(new Vec4(0, 0, -1, 1));
      const oFar = oRev.transformVec4(new Vec4(0, 0, -11, 1));
      expect(oNear.z / oNear.w).toBeCloseTo(1, 6);
      expect(oFar.z / oFar.w).toBeCloseTo(0, 6);
    });

    it("extracts matching finite planes in Frustum.fromMat4ReversedZO and fromMat4ZO", () => {
      const view = Mat4.lookAt(new Vec3(1, 2, 5), new Vec3(0, 0, 0), Vec3.UP);
      const vpZO = Mat4.mul(Mat4.perspectiveZO(Math.PI / 3, 1.5, 0.5, 50), view);
      const vpRev = Mat4.mul(Mat4.perspectiveReversedZO(Math.PI / 3, 1.5, 0.5, 50), view);

      const fZO = Frustum.fromMat4ZO(vpZO);
      const fRev = Frustum.fromMat4ReversedZO(vpRev);
      expect(fRev.hasInfiniteFar()).toBe(false);
      expect(fRev.approxEquals(fZO, 1e-5)).toBe(true);
    });

    it("handles infinite far plane cleanly in Frustum and Intersect3D", () => {
      const matrices = [
        Mat4.perspective(Math.PI / 2, 1, 0.1, Number.POSITIVE_INFINITY),
        Mat4.perspectiveZO(Math.PI / 2, 1, 0.1, Number.POSITIVE_INFINITY),
        Mat4.perspectiveReversedZO(Math.PI / 2, 1, 0.1, Number.POSITIVE_INFINITY),
      ];
      const frustums = [
        Frustum.fromMat4(matrices[0]),
        Frustum.fromMat4ZO(matrices[1]),
        Frustum.fromMat4ReversedZO(matrices[2]),
      ];

      for (const f of frustums) {
        expect(f.hasInfiniteFar()).toBe(true);
        expect(f.far.constant).toBe(Number.NEGATIVE_INFINITY);

        // Sphere with radius 5 >> 2*near (0.2) deep inside frustum must be contained
        const bigSphere = new Sphere({ x: 0, y: 0, z: -20 }, 5);
        expect(Intersect3D.frustumContainsSphere(f, bigSphere)).toBe(true);
        expect(Intersect3D.frustumIntersectsSphere(f, bigSphere)).toBe(true);

        // signedDistanceToPoint must NOT clamp to -2*near
        expect(f.signedDistanceToPoint({ x: 0, y: 0, z: -20 })).toBeLessThan(-5);

        // Uncapped getCorners/getBounds project far corners to ±Infinity rather than collapsing to (0,0,0)
        const bounds = f.getBounds();
        expect(bounds.min.z).toBe(Number.NEGATIVE_INFINITY);
        expect(bounds.max.z).toBeCloseTo(-0.1, 5);

        // Capped getCorners/getBounds with maxFarDistance = 99.9 yields finite corners at z = -100
        const capped = f.getCorners(undefined, 99.9);
        for (let i = 4; i < 8; i++) {
          expect(capped[i].z).toBeCloseTo(-100, 4);
        }
        const cappedBounds = f.getBounds(undefined, 99.9);
        expect(cappedBounds.min.z).toBeCloseTo(-100, 4);
        expect(cappedBounds.max.z).toBeCloseTo(-0.1, 4);

        // ConvexMesh and TriangleMesh frustum tests work with infinite far plane
        const insideMesh = ConvexMesh.fromAABB(
          new AABB3D({ x: -1, y: -1, z: -30 }, { x: 1, y: 1, z: -28 }),
        );
        const behindMesh = ConvexMesh.fromAABB(
          new AABB3D({ x: -1, y: -1, z: 5 }, { x: 1, y: 1, z: 7 }),
        );
        expect(Intersect3D.convexMeshIntersectsFrustum(insideMesh, f)).toBe(true);
        expect(Intersect3D.convexMeshIntersectsFrustum(behindMesh, f)).toBe(false);
        expect(Intersect3D.triangleMeshIntersectsFrustum(insideMesh, f)).toBe(true);
        expect(Intersect3D.triangleMeshIntersectsFrustum(behindMesh, f)).toBe(false);
      }
    });
  });

  describe("Intersect3D GJK scale-invariance and degeneracies", () => {
    it("does not report false positives on small separated shapes (~1 cm and ~0.1 mm)", () => {
      for (const s of [0.005, 1e-4, 1e4]) {
        const a = ConvexMesh.fromAABB(new AABB3D({ x: 0, y: 0, z: 0 }, { x: s, y: s, z: s }));
        const bSep = ConvexMesh.fromAABB(
          new AABB3D({ x: s * 1.5, y: 0, z: 0 }, { x: s * 2.5, y: s, z: s }),
        );
        const bHit = ConvexMesh.fromAABB(
          new AABB3D({ x: s * 0.5, y: 0, z: 0 }, { x: s * 1.5, y: s, z: s }),
        );
        expect(Intersect3D.convexMeshIntersectsConvexMesh(a, bSep)).toBe(false);
        expect(Intersect3D.convexMeshIntersectsConvexMesh(a, bHit)).toBe(true);

        const triSep = new Triangle3D(
          { x: s * 2, y: 0, z: 0 },
          { x: s * 3, y: s, z: 0 },
          { x: s * 2, y: s, z: s },
        );
        const triHit = new Triangle3D(
          { x: s * 0.5, y: s * 0.5, z: -s },
          { x: s * 0.5, y: s * 0.5, z: s * 2 },
          { x: s * 2, y: s * 0.5, z: 0 },
        );
        expect(Intersect3D.convexMeshIntersectsTriangle(a, triSep)).toBe(false);
        expect(Intersect3D.convexMeshIntersectsTriangle(a, triHit)).toBe(true);
      }
    });

    it("handles collinear / degenerate triangles in GJK without false positives", () => {
      const box = ConvexMesh.fromAABB(new AABB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }));
      const collinearFar = new Triangle3D(
        { x: 5, y: 0, z: 0 },
        { x: 6, y: 0, z: 0 },
        { x: 7, y: 0, z: 0 },
      );
      expect(Intersect3D.convexMeshIntersectsTriangle(box, collinearFar)).toBe(false);
    });
  });

  describe("NaN safety across 2D & 3D intersection queries", () => {
    it("returns false for NaN inputs instead of phantom true", () => {
      const nanVec3 = { x: Number.NaN, y: 0, z: 0 };
      const nanVec2 = { x: Number.NaN, y: 0 };
      const unitFrustum = Frustum.UNIT;

      expect(
        OBB2D.intersects(
          new OBB2D(nanVec2, { x: 1, y: 1 }, 0),
          new OBB2D({ x: 0, y: 0 }, { x: 1, y: 1 }, 0),
        ),
      ).toBe(false);
      expect(
        OBB3D.intersects(
          new OBB3D(nanVec3, { x: 1, y: 1, z: 1 }, Quat.IDENTITY),
          new OBB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }, Quat.IDENTITY),
        ),
      ).toBe(false);

      expect(
        Intersect3D.planeIntersectsTriangle(
          new Plane({ x: 0, y: 1, z: 0 }, 0),
          new Triangle3D(nanVec3, { x: 1, y: 0, z: 0 }, { x: 0, y: 0, z: 1 }),
        ),
      ).toBe(false);
      expect(
        Intersect3D.frustumContainsAABB(unitFrustum, new AABB3D(nanVec3, { x: 1, y: 1, z: 1 })),
      ).toBe(false);
      expect(
        Intersect3D.frustumIntersectsAABB(unitFrustum, new AABB3D(nanVec3, { x: 1, y: 1, z: 1 })),
      ).toBe(false);
      expect(
        Intersect3D.frustumIntersectsCapsule(
          unitFrustum,
          new Capsule3D(nanVec3, { x: 0, y: 1, z: 0 }, 0.5),
        ),
      ).toBe(false);
      expect(
        Intersect3D.frustumContainsOBB(
          unitFrustum,
          new OBB3D(nanVec3, { x: 0.5, y: 0.5, z: 0.5 }, Quat.IDENTITY),
        ),
      ).toBe(false);
      expect(
        Intersect3D.frustumIntersectsOBB(
          unitFrustum,
          new OBB3D(nanVec3, { x: 0.5, y: 0.5, z: 0.5 }, Quat.IDENTITY),
        ),
      ).toBe(false);

      expect(
        Intersect2D.triangleContainsPoint(
          new Triangle2D({ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 0, y: 1 }),
          nanVec2,
        ),
      ).toBe(false);
      expect(
        Intersect2D.segmentIntersectsAABB(
          new Segment2D(nanVec2, { x: 1, y: 1 }),
          new AABB2D({ x: 0, y: 0 }, { x: 2, y: 2 }),
        ),
      ).toBe(false);
    });
  });

  describe("Shear bounding-radius enclosure (sigma_max)", () => {
    const phi = (1 + Math.sqrt(5)) / 2;

    it("encloses 2D sheared shapes accurately in Circle, Capsule2D, and OrientedCapsule2D", () => {
      const shear2D = new Mat3(1, 1, 0, 0, 1, 0, 0, 0, 1);
      const circle = new Circle({ x: 0, y: 0 }, 1).transformByMat3(shear2D);
      expect(circle.radius).toBeCloseTo(phi, 10);

      const cap2 = new Capsule2D({ x: 0, y: 0 }, { x: 0, y: 1 }, 1).transformByMat3(shear2D);
      expect(cap2.radius).toBeCloseTo(phi, 10);

      const ocap2 = new OrientedCapsule2D({ x: 0, y: 0 }, 0.5, 1, 0).transformByMat3(shear2D);
      expect(ocap2.radius).toBeCloseTo(phi, 10);
    });

    it("encloses 3D sheared shapes accurately in Sphere, Capsule3D, OrientedCapsule3D, and Cone", () => {
      const shear3D = new Mat4(1, 1, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1);
      const sphere = new Sphere({ x: 0, y: 0, z: 0 }, 1).transformByMat4(shear3D);
      expect(sphere.radius).toBeCloseTo(phi, 10);

      const cap3 = new Capsule3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 1, z: 0 }, 1).transformByMat4(
        shear3D,
      );
      expect(cap3.radius).toBeCloseTo(phi, 10);

      const ocap3 = new OrientedCapsule3D(
        { x: 0, y: 0, z: 0 },
        0.5,
        1,
        Quat.IDENTITY,
      ).transformByMat4(shear3D);
      expect(ocap3.radius).toBeCloseTo(phi, 10);

      const cone = new Cone({ x: 0, y: 1, z: 0 }, { x: 0, y: -1, z: 0 }, 1, 1).transformByMat4(
        shear3D,
      );
      expect(cone.radius).toBeCloseTo(phi, 10);
    });
  });

  describe("OBB3D reflection, OrientedCapsule3D roll, Cone flat rotation", () => {
    it("produces exact reflected OBB3D with zero volume bloat under scale = (-1, 1, 1)", () => {
      const obb = new OBB3D(
        { x: 0, y: 0, z: 0 },
        { x: 2, y: 1, z: 0.5 },
        Quat.fromAxisAngle(Vec3.UNIT_Z, Math.PI / 4),
      );
      const origCorners = obb.getCorners();
      const reflectT = new Transform3D(Vec3.ZERO, Quat.IDENTITY, new Vec3(-1, 1, 1));
      obb.transformByTransform3D(reflectT);

      // Volume unchanged (zero bloat) and quaternion is unit-length
      expect(obb.halfExtents.approxEquals({ x: 2, y: 1, z: 0.5 })).toBe(true);
      expect(obb.rotation.length()).toBeCloseTo(1, 6);

      // Every reflected original corner lies exactly on the transformed OBB boundary
      for (const c of origCorners) {
        const reflected = new Vec3(-c.x, c.y, c.z);
        expect(obb.signedDistanceToPoint(reflected)).toBeCloseTo(0, 6);
      }
    });

    it("preserves local roll/twist in OrientedCapsule3D.transformByMat4 on pure Y rotation", () => {
      const capMat = new OrientedCapsule3D({ x: 0, y: 0, z: 0 }, 1, 0.5, Quat.IDENTITY);
      const capTrs = capMat.clone();
      const rotY = Math.PI / 2;

      capMat.transformByMat4(Mat4.fromRotationY(rotY));
      capTrs.transformByTransform3D(
        new Transform3D(Vec3.ZERO, Quat.fromAxisAngle(Vec3.UNIT_Y, rotY), Vec3.ONE),
      );

      expect(capMat.getAxisX().approxEquals(capTrs.getAxisX())).toBe(true);
      expect(capMat.getAxisY().approxEquals(capTrs.getAxisY())).toBe(true);
      expect(capMat.getAxisZ().approxEquals(capTrs.getAxisZ())).toBe(true);
    });

    it("rotates flat Cone (height === 0) under transformByTransform3D and transformByMat4", () => {
      const c1 = new Cone({ x: 0, y: 0, z: 0 }, { x: 0, y: -1, z: 0 }, 0, 2);
      const c2 = c1.clone();
      const q = Quat.fromAxisAngle(Vec3.UNIT_Z, Math.PI / 2);

      c1.transformByTransform3D(new Transform3D(Vec3.ZERO, q, Vec3.ONE));
      c2.transformByMat4(Mat4.fromRotationZ(Math.PI / 2));

      expect(c1.height).toBe(0);
      expect(c1.direction.approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
      expect(c2.height).toBe(0);
      expect(c2.direction.approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
    });
  });

  describe("Aliasing safety (out === b and member self-aliasing)", () => {
    it("handles out === b cleanly in Transform2D.lerp, Transform3D.lerp/nlerp, and Cone.lerp", () => {
      const t2a = new Transform2D(new Vec2(0, 0), 0, new Vec2(1, 1));
      const t2b = new Transform2D(new Vec2(10, 20), 1, new Vec2(3, 5));
      Transform2D.lerp(t2a, t2b, 0.5, t2b);
      expect(t2b.position.approxEquals({ x: 5, y: 10 })).toBe(true);
      expect(t2b.rotation).toBeCloseTo(0.5, 6);
      expect(t2b.scale.approxEquals({ x: 2, y: 3 })).toBe(true);

      const t3a = new Transform3D(new Vec3(0, 0, 0), Quat.IDENTITY, new Vec3(1, 1, 1));
      const t3b = new Transform3D(
        new Vec3(10, 20, 30),
        Quat.fromAxisAngle(Vec3.UNIT_Y, Math.PI / 2),
        new Vec3(3, 5, 7),
      );
      Transform3D.lerp(t3a, t3b, 0.5, t3b);
      expect(t3b.position.approxEquals({ x: 5, y: 10, z: 15 })).toBe(true);
      expect(t3b.rotation.getAngle()).toBeCloseTo(Math.PI / 4, 5);

      const t3c = new Transform3D(
        new Vec3(10, 20, 30),
        Quat.fromAxisAngle(Vec3.UNIT_Y, Math.PI / 2),
        new Vec3(3, 5, 7),
      );
      Transform3D.nlerp(t3a, t3c, 0.5, t3c);
      expect(t3c.position.approxEquals({ x: 5, y: 10, z: 15 })).toBe(true);
      expect(t3c.rotation.getAngle()).toBeCloseTo(Math.PI / 4, 5);

      const ca = new Cone({ x: 0, y: 0, z: 0 }, { x: 0, y: -1, z: 0 }, 2, 1);
      const cb = new Cone({ x: 10, y: 0, z: 0 }, { x: 0, y: -1, z: 0 }, 6, 3);
      Cone.lerp(ca, cb, 0.5, cb);
      expect(cb.apex.approxEquals({ x: 5, y: 0, z: 0 })).toBe(true);
      expect(cb.height).toBeCloseTo(4, 6);
      expect(cb.radius).toBeCloseTo(2, 6);
    });

    it("handles member self-aliasing in Sphere, AABB3D, Capsule3D, Plane, and Bezier3D", () => {
      const s = new Sphere({ x: 0, y: 0, z: 0 }, 1);
      s.fromDiameter(s.center, { x: 4, y: 0, z: 0 });
      expect(s.center.approxEquals({ x: 2, y: 0, z: 0 })).toBe(true);
      expect(s.radius).toBeCloseTo(2, 6);

      const box = new AABB3D({ x: 2, y: 3, z: 4 }, { x: 10, y: 10, z: 10 });
      box.fromPositionSize(box.min, box.min);
      expect(box.min.approxEquals({ x: 2, y: 3, z: 4 })).toBe(true);
      expect(box.max.approxEquals({ x: 4, y: 6, z: 8 })).toBe(true);

      const cap = new Capsule3D({ x: 0, y: 5, z: 0 }, { x: 0, y: 6, z: 0 }, 1);
      cap.fromCenterHeight(cap.start, 4, 1);
      expect(cap.start.approxEquals({ x: 0, y: 4, z: 0 })).toBe(true);
      expect(cap.end.approxEquals({ x: 0, y: 6, z: 0 })).toBe(true);

      const plane = new Plane({ x: 0, y: 1, z: 0 }, 0);
      plane.fromNormalAndCoplanarPoint({ x: 0, y: 0, z: 1 }, plane.normal);
      expect(plane.constant).toBeCloseTo(0, 6);

      const bez = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 1, z: 1 },
        { x: 3, y: 0, z: 0 },
        { x: 9, y: 9, z: 9 },
      );
      bez.setFromLine(bez.p0, bez.p2);
      expect(bez.p3.approxEquals({ x: 3, y: 0, z: 0 })).toBe(true);
    });
  });

  describe("TriangleMesh, ConvexMesh & Triangle3D P0 fixes", () => {
    it("handles degenerate triangles (a === b !== c) without NaN in Triangle3D and TriangleMesh", () => {
      const degTri = new Triangle3D(
        { x: 0, y: 0, z: 0 },
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 0, z: 0 },
      );
      const p = { x: 0.5, y: 1, z: 0 };
      const cp = degTri.closestPointToPoint(p);
      expect(cp.approxEquals({ x: 0.5, y: 0, z: 0 })).toBe(true);

      const degMesh = new TriangleMesh([0, 0, 0, 0, 0, 0, 1, 0, 0], [0, 1, 2]);
      const mcp = degMesh.closestPointOnSurface(p);
      expect(mcp.isFinite()).toBe(true);
      expect(mcp.approxEquals({ x: 0.5, y: 0, z: 0 })).toBe(true);
    });

    it("flips TriangleMesh winding on negative-determinant transforms to preserve signedVolume and containsPoint", () => {
      const box = TriangleMesh.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));
      const s1 = TriangleMesh.scale(box, -1);
      expect(s1.signedVolume()).toBeCloseTo(8, 5);
      expect(s1.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);

      const s2 = TriangleMesh.scaleBy(box, { x: -1, y: 1, z: 1 });
      expect(s2.signedVolume()).toBeCloseTo(8, 5);
      expect(s2.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);

      const s3 = TriangleMesh.transformByTransform3D(
        box,
        new Transform3D(Vec3.ZERO, Quat.IDENTITY, new Vec3(-1, 1, 1)),
      );
      expect(s3.signedVolume()).toBeCloseTo(8, 5);
      expect(s3.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);

      const s4 = TriangleMesh.transformByMat4(box, Mat4.fromScaling(-1, 1, 1));
      expect(s4.signedVolume()).toBeCloseTo(8, 5);
      expect(s4.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);
    });

    it("preserves signedVolume and centroid accuracy far from origin", () => {
      const far = 1e5;
      const box = TriangleMesh.fromAABB(
        new AABB3D({ x: far, y: far, z: far }, { x: far + 2, y: far + 2, z: far + 2 }),
      );
      expect(box.signedVolume()).toBeCloseTo(8, 3);
      expect(box.getCentroid().approxEquals({ x: far + 1, y: far + 1, z: far + 1 }, 1e-2)).toBe(
        true,
      );
    });

    it("rejects non-manifold pinch/bowtie vertices in isClosed and isManifold", () => {
      // Two tetrahedra sharing ONLY vertex 0 (pinch vertex)
      const positions = new Float32Array([
        0,
        0,
        0, // 0: shared pinch vertex
        1,
        0,
        0, // 1
        0,
        1,
        0, // 2
        0,
        0,
        1, // 3
        -1,
        0,
        0, // 4
        0,
        -1,
        0, // 5
        0,
        0,
        -1, // 6
      ]);
      const indices = new Uint32Array([
        // Tet 1 (outward CCW)
        0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3,
        // Tet 2 (outward CCW)
        0, 4, 5, 0, 6, 4, 0, 5, 6, 4, 6, 5,
      ]);
      const bowtie = new TriangleMesh(positions, indices);
      expect(bowtie.isManifold()).toBe(false);
      expect(bowtie.isClosed()).toBe(false);
    });

    it("returns empty meshes for empty AABB3D/OBB3D and builds valid small-scale Quickhull", () => {
      const emptyBox = new AABB3D().makeEmpty();
      expect(TriangleMesh.fromAABB(emptyBox).isEmpty()).toBe(true);
      expect(TriangleMesh.fromOBB(new OBB3D().makeEmpty()).isEmpty()).toBe(true);

      // Small-scale 1e-4 cube must NOT collapse to an empty hull
      const s = 1e-4;
      const smallPts = [
        new Vec3(0, 0, 0),
        new Vec3(s, 0, 0),
        new Vec3(s, s, 0),
        new Vec3(0, s, 0),
        new Vec3(0, 0, s),
        new Vec3(s, 0, s),
        new Vec3(s, s, s),
        new Vec3(0, s, s),
      ];
      const smallHull = ConvexMesh.fromPoints(smallPts);
      expect(smallHull.isEmpty()).toBe(false);
      expect(smallHull.isClosed()).toBe(true);
      expect(smallHull.vertexCount()).toBe(8);
      expect(smallHull.signedVolume()).toBeCloseTo(s * s * s, 14);
    });

    it("detects multi-component mesh enclosure in Intersect3D.triangleMeshIntersectsTriangleMesh", () => {
      const outer = TriangleMesh.fromAABB(
        new AABB3D({ x: 10, y: 10, z: 10 }, { x: 20, y: 20, z: 20 }),
      );
      // Multi-component mesh: component 1 at origin (outside outer), component 2 at [14,16]^3 (strictly inside outer)
      const comp1 = TriangleMesh.fromAABB(new AABB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }));
      const comp2 = TriangleMesh.fromAABB(
        new AABB3D({ x: 14, y: 14, z: 14 }, { x: 16, y: 16, z: 16 }),
      );
      const multi = comp1.clone().appendTriangleMesh(comp2);

      expect(Intersect3D.triangleMeshIntersectsTriangleMesh(outer, multi)).toBe(true);
      expect(Intersect3D.triangleMeshIntersectsTriangleMesh(multi, outer)).toBe(true);
    });
  });

  describe("Polygon, Bezier, Box, Quat, and Intersect2D/3D edge fixes", () => {
    it("rejects self-intersecting star polygons in Polygon.isConvex and accepts small convex polygons", () => {
      // Regular 5-pointed star (pentagram): all turns have the same sign, total turn = 4*PI
      const starVerts: Vec2[] = [];
      for (let k = 0; k < 5; k++) {
        const angle = (k * 4 * Math.PI) / 5;
        starVerts.push(new Vec2(Math.cos(angle), Math.sin(angle)));
      }
      expect(new Polygon(starVerts).isConvex()).toBe(false);

      // Tiny 1e-7 convex square must still be convex
      const s = 1e-7;
      const tinySquare = new Polygon([
        new Vec2(0, 0),
        new Vec2(s, 0),
        new Vec2(s, s),
        new Vec2(0, s),
      ]);
      expect(tinySquare.isConvex()).toBe(true);

      // Exterior point 5e-7 outside square must have positive signed distance
      const sq = new Polygon([new Vec2(0, 0), new Vec2(1, 0), new Vec2(1, 1), new Vec2(0, 1)]);
      expect(sq.signedDistanceToPoint({ x: 1 + 5e-7, y: 0.5 })).toBeGreaterThan(0);
    });

    it("handles Bezier2D/3D.subCurve(b, 1, 0) without NaN and catches collinear overshoot", () => {
      const b2 = new Bezier2D({ x: 0, y: 0 }, { x: 1, y: 2 }, { x: 3, y: 2 }, { x: 4, y: 0 });
      const rev2 = Bezier2D.subCurve(b2, 1, 0);
      expect(rev2.isFinite()).toBe(true);
      expect(rev2.p0.approxEquals(b2.p3)).toBe(true);
      expect(rev2.p3.approxEquals(b2.p0)).toBe(true);

      const b3 = new Bezier3D(
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 2, z: 3 },
        { x: 3, y: 2, z: 1 },
        { x: 4, y: 0, z: 0 },
      );
      const rev3 = Bezier3D.subCurve(b3, 1, 0);
      expect(rev3.isFinite()).toBe(true);
      expect(rev3.p0.approxEquals(b3.p3)).toBe(true);
      expect(rev3.p3.approxEquals(b3.p0)).toBe(true);

      // Collinear cubic Bezier overshooting to x = 7.5 along y = 0
      const overshoot = new Bezier2D(
        { x: 0, y: 0 },
        { x: 10, y: 0 },
        { x: 10, y: 0 },
        { x: 0, y: 0 },
      );
      const seg = new Segment2D({ x: 5, y: 0 }, { x: 6, y: 0 });
      const hit = Intersect2D.segmentIntersectBezier(seg, overshoot);
      expect(hit).not.toBeNull();
      expect(hit!.approxEquals({ x: 5, y: 0 })).toBe(true);
    });

    it("handles empty AABB2D/AABB3D lerp without NaN", () => {
      const empty2 = new AABB2D().makeEmpty();
      const unit2 = new AABB2D({ x: 0, y: 0 }, { x: 1, y: 1 });
      expect(AABB2D.lerp(empty2, unit2, 0).isEmpty()).toBe(true);
      expect(AABB2D.lerp(empty2, unit2, 1).equals(unit2)).toBe(true);
      expect(AABB2D.lerp(empty2, unit2, 0.5).isEmpty()).toBe(true);

      const empty3 = new AABB3D().makeEmpty();
      const unit3 = new AABB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 });
      expect(AABB3D.lerp(empty3, unit3, 0).isEmpty()).toBe(true);
      expect(AABB3D.lerp(empty3, unit3, 1).equals(unit3)).toBe(true);
      expect(AABB3D.lerp(empty3, unit3, 0.5).isEmpty()).toBe(true);
    });

    it("handles Quat double-cover getAngle/getAxis and degenerate Mat3.ZERO", () => {
      const negId = new Quat(0, 0, 0, -1);
      expect(negId.getAngle()).toBe(0);

      const q = Quat.fromAxisAngle(new Vec3(0, 1, 0), 1.2).negate();
      expect(q.getAngle()).toBeCloseTo(1.2, 6);
      expect(q.getAxis().approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);

      const fromZero = new Quat().fromMat3(Mat3.ZERO);
      expect(fromZero.isFinite()).toBe(true);
      expect(fromZero.length()).toBeCloseTo(1, 6);
    });

    it("fixes linearIntersectConvexMesh3D behind-ray hits, segmentIntersectOrientedCapsule out-mutation, and unnormalized planes", () => {
      const cm = ConvexMesh.fromAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));
      // TriangleMesh ends at x = 1; ray starts at x = 1 + 5e-10 pointing +X (away from mesh)
      const rayAway = new Ray3D({ x: 1 + 5e-10, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
      expect(Intersect3D.rayIntersectConvexMesh(rayAway, cm)).toBeNull();

      // Zero-direction line starting inside convex mesh returns origin
      const zeroLine = new Line3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 });
      const lineHit = Intersect3D.lineIntersectConvexMesh(zeroLine, cm);
      expect(lineHit).not.toBeNull();
      expect(lineHit!.approxEquals({ x: 0, y: 0, z: 0 })).toBe(true);

      // segmentIntersectOrientedCapsule must NOT mutate out on miss
      const cap = new OrientedCapsule3D({ x: 10, y: 0, z: 0 }, 1, 1, Quat.IDENTITY);
      const out = new Vec3(42, 43, 44);
      const miss = Intersect3D.segmentIntersectOrientedCapsule(
        new Segment3D({ x: 0, y: 0, z: 0 }, { x: 5, y: 0, z: 0 }),
        cap,
        out,
      );
      expect(miss).toBeNull();
      expect(out.equals({ x: 42, y: 43, z: 44 })).toBe(true);

      // Unnormalized plane normal (|n| = 5) and zero-normal plane guard
      const unnormPlane = new Plane({ x: 0, y: 5, z: 0 }, 0);
      const capNear = new Capsule3D({ x: 0, y: 0.5, z: 0 }, { x: 0, y: 2, z: 0 }, 1);
      expect(Intersect3D.capsuleIntersectsPlane(capNear, unnormPlane)).toBe(true);
      const capFar = new Capsule3D({ x: 0, y: 1.5, z: 0 }, { x: 0, y: 3, z: 0 }, 1);
      expect(Intersect3D.capsuleIntersectsPlane(capFar, unnormPlane)).toBe(false);

      const zeroPlane = new Plane({ x: 0, y: 0, z: 0 }, 0);
      expect(Intersect3D.capsuleIntersectsPlane(capNear, zeroPlane)).toBe(false);
      expect(
        Intersect3D.obbIntersectsPlane(
          new OBB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }, Quat.IDENTITY),
          zeroPlane,
        ),
      ).toBe(false);
      expect(Intersect3D.convexMeshIntersectsPlane(cm, zeroPlane)).toBe(false);
    });
  });
});
