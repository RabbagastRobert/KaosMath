import { describe, expect, it } from "vitest";

import { Collision3D } from "../../src/collision/Collision3D.js";
import { Bezier3D } from "../../src/geometry/3d/Bezier3D.js";
import { Box3D } from "../../src/geometry/3d/Box3D.js";
import { Capsule3D } from "../../src/geometry/3d/Capsule3D.js";
import { Cone } from "../../src/geometry/3d/Cone.js";
import { ConvexMesh } from "../../src/geometry/3d/ConvexMesh.js";
import { Cylinder } from "../../src/geometry/3d/Cylinder.js";
import { Frustum } from "../../src/geometry/3d/Frustum.js";
import { Line3D } from "../../src/geometry/3d/Line3D.js";
import { Mesh } from "../../src/geometry/3d/Mesh.js";
import { OBB3D } from "../../src/geometry/3d/OBB3D.js";
import { OrientedCapsule3D } from "../../src/geometry/3d/OrientedCapsule3D.js";
import { Plane } from "../../src/geometry/3d/Plane.js";
import { Ray3D } from "../../src/geometry/3d/Ray3D.js";
import { Segment3D } from "../../src/geometry/3d/Segment3D.js";
import { Sphere } from "../../src/geometry/3d/Sphere.js";
import { Triangle3D } from "../../src/geometry/3d/Triangle3D.js";
import { Mat4 } from "../../src/matrix/Mat4.js";
import { Quat } from "../../src/transform/Quat.js";
import { Vec3 } from "../../src/vector/Vec3.js";

describe("Collision3D", () => {
  describe("containment", () => {
    it("tests sphereContainsPoint", () => {
      const s = new Sphere({ x: 1, y: 2, z: 3 }, 5);

      expect(Collision3D.sphereContainsPoint(s, { x: 1, y: 2, z: 3 })).toBe(true);
      expect(Collision3D.sphereContainsPoint(s, { x: 6, y: 2, z: 3 })).toBe(true); // on surface
      expect(Collision3D.sphereContainsPoint(s, { x: 1, y: 2, z: 8 })).toBe(true); // on surface (+Z)
      expect(Collision3D.sphereContainsPoint(s, { x: 6.01, y: 2, z: 3 })).toBe(false);
      expect(Collision3D.sphereContainsPoint(s, { x: 1, y: 2, z: 8.01 })).toBe(false);

      // Structural ReadonlySphere input
      expect(
        Collision3D.sphereContainsPoint(
          { center: { x: 0, y: 0, z: 0 }, radius: 2 },
          { x: 1, y: 0, z: 1 },
        ),
      ).toBe(true);

      const empty = new Sphere().makeEmpty();
      expect(Collision3D.sphereContainsPoint(empty, { x: 0, y: 0, z: 0 })).toBe(false);
    });

    it("tests sphereContainsSphere", () => {
      const s = new Sphere({ x: 1, y: 2, z: 3 }, 5);

      expect(Collision3D.sphereContainsSphere(s, new Sphere({ x: 2, y: 2, z: 3 }, 4))).toBe(true); // tangent inside
      expect(Collision3D.sphereContainsSphere(s, new Sphere({ x: 1, y: 2, z: 4 }, 4))).toBe(true); // tangent inside (+Z)
      expect(Collision3D.sphereContainsSphere(s, new Sphere({ x: 2, y: 2, z: 3 }, 4.1))).toBe(
        false,
      );
      expect(Collision3D.sphereContainsSphere(s, new Sphere({ x: 1, y: 2, z: 3 }, 6))).toBe(false);
      expect(
        Collision3D.sphereContainsSphere(
          { center: { x: 0, y: 0, z: 0 }, radius: 2 },
          { center: { x: 0, y: 0, z: 0 }, radius: 1 },
        ),
      ).toBe(true);

      const empty = new Sphere().makeEmpty();
      expect(Collision3D.sphereContainsSphere(empty, s)).toBe(false);
      expect(Collision3D.sphereContainsSphere(s, empty)).toBe(false);
    });

    it("tests sphereContainsBox", () => {
      const s = new Sphere({ x: 0, y: 0, z: 0 }, 7);

      // Strictly inside
      expect(
        Collision3D.sphereContainsBox(s, new Box3D({ x: -2, y: -2, z: -2 }, { x: 2, y: 2, z: 2 })),
      ).toBe(true);
      // All 8 corners on surface (2^2 + 3^2 + 6^2 = 4 + 9 + 36 = 49 = 7^2)
      expect(
        Collision3D.sphereContainsBox(s, new Box3D({ x: -2, y: -3, z: -6 }, { x: 2, y: 3, z: 6 })),
      ).toBe(true);
      // Off-center box with farthest corner on surface
      expect(
        Collision3D.sphereContainsBox(s, new Box3D({ x: 1, y: 1, z: 1 }, { x: 2, y: 3, z: 6 })),
      ).toBe(true);
      // One corner protrudes outside
      expect(
        Collision3D.sphereContainsBox(
          s,
          new Box3D({ x: -2, y: -3, z: -6 }, { x: 2, y: 3, z: 6.01 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.sphereContainsBox(s, new Box3D({ x: -3, y: -3, z: -6 }, { x: 2, y: 3, z: 6 })),
      ).toBe(false);
      // Zero-volume box (point) inside and outside
      expect(
        Collision3D.sphereContainsBox(s, new Box3D({ x: 0, y: 0, z: 7 }, { x: 0, y: 0, z: 7 })),
      ).toBe(true);
      expect(
        Collision3D.sphereContainsBox(s, new Box3D({ x: 0, y: 0, z: 7.1 }, { x: 0, y: 0, z: 7.1 })),
      ).toBe(false);

      // Structural inputs
      expect(
        Collision3D.sphereContainsBox(
          { center: { x: 10, y: 10, z: 10 }, radius: 7 },
          { min: { x: 8, y: 7, z: 4 }, max: { x: 12, y: 13, z: 16 } },
        ),
      ).toBe(true);

      const emptySphere = new Sphere().makeEmpty();
      const emptyCuboid = new Box3D().makeEmpty();
      expect(Collision3D.sphereContainsBox(emptySphere, Box3D.UNIT)).toBe(false);
      expect(Collision3D.sphereContainsBox(s, emptyCuboid)).toBe(false);
    });

    it("tests boxContainsPoint", () => {
      const c = new Box3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(Collision3D.boxContainsPoint(c, { x: 5, y: 5, z: 5 })).toBe(true);
      expect(Collision3D.boxContainsPoint(c, { x: 10, y: 10, z: 10 })).toBe(true);
      expect(Collision3D.boxContainsPoint(c, { x: 10.1, y: 5, z: 5 })).toBe(false);
      expect(Collision3D.boxContainsPoint(c, { x: 5, y: 5, z: -0.1 })).toBe(false);

      expect(
        Collision3D.boxContainsPoint(
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
          { x: 2, y: 2, z: 2 },
        ),
      ).toBe(true);

      const empty = new Box3D().makeEmpty();
      expect(Collision3D.boxContainsPoint(empty, { x: 0, y: 0, z: 0 })).toBe(false);
    });

    it("tests boxContainsBox", () => {
      const c = new Box3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(
        Collision3D.boxContainsBox(c, new Box3D({ x: 1, y: 1, z: 1 }, { x: 9, y: 9, z: 9 })),
      ).toBe(true);
      expect(
        Collision3D.boxContainsBox(c, new Box3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 })),
      ).toBe(true);
      expect(
        Collision3D.boxContainsBox(c, new Box3D({ x: -1, y: 0, z: 0 }, { x: 5, y: 5, z: 5 })),
      ).toBe(false);
      expect(
        Collision3D.boxContainsBox(c, new Box3D({ x: 0, y: 0, z: 0 }, { x: 5, y: 5, z: 10.1 })),
      ).toBe(false);
      expect(
        Collision3D.boxContainsBox(
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
          { min: { x: 1, y: 1, z: 1 }, max: { x: 3, y: 3, z: 3 } },
        ),
      ).toBe(true);

      const empty = new Box3D().makeEmpty();
      expect(Collision3D.boxContainsBox(empty, c)).toBe(false);
      expect(Collision3D.boxContainsBox(c, empty)).toBe(false);
    });

    it("tests boxContainsSphere", () => {
      const c = new Box3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(Collision3D.boxContainsSphere(c, new Sphere({ x: 5, y: 5, z: 5 }, 5))).toBe(true);
      expect(Collision3D.boxContainsSphere(c, new Sphere({ x: 5, y: 5, z: 5 }, 5.1))).toBe(false);
      expect(Collision3D.boxContainsSphere(c, new Sphere({ x: 5, y: 5, z: 6 }, 5))).toBe(false);
      expect(
        Collision3D.boxContainsSphere(
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
          { center: { x: 2, y: 2, z: 2 }, radius: 2 },
        ),
      ).toBe(true);

      const emptyCuboid = new Box3D().makeEmpty();
      const emptySphere = new Sphere().makeEmpty();
      expect(Collision3D.boxContainsSphere(emptyCuboid, Sphere.UNIT)).toBe(false);
      expect(Collision3D.boxContainsSphere(c, emptySphere)).toBe(false);
    });
  });

  describe("intersection", () => {
    it("tests sphereIntersectsSphere", () => {
      const s = new Sphere({ x: 1, y: 2, z: 3 }, 5);

      expect(Collision3D.sphereIntersectsSphere(s, new Sphere({ x: 9, y: 2, z: 3 }, 3))).toBe(true); // tangent outside
      expect(Collision3D.sphereIntersectsSphere(s, new Sphere({ x: 9, y: 2, z: 3 }, 2.99))).toBe(
        false,
      );
      expect(Collision3D.sphereIntersectsSphere(s, new Sphere({ x: 1, y: 2, z: 11 }, 3))).toBe(
        true,
      ); // tangent outside (+Z)
      expect(Collision3D.sphereIntersectsSphere(s, new Sphere({ x: 1, y: 2, z: 3 }, 1))).toBe(true);
      expect(
        Collision3D.sphereIntersectsSphere(
          { center: { x: 0, y: 0, z: 0 }, radius: 2 },
          { center: { x: 0, y: 0, z: 6 }, radius: 2 },
        ),
      ).toBe(false);

      const empty = new Sphere().makeEmpty();
      expect(Collision3D.sphereIntersectsSphere(empty, s)).toBe(false);
      expect(Collision3D.sphereIntersectsSphere(s, empty)).toBe(false);
    });

    it("tests sphereIntersectsBox", () => {
      const c = new Box3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(Collision3D.sphereIntersectsBox(new Sphere({ x: 13, y: 5, z: 5 }, 3), c)).toBe(true); // tangent on +X face
      expect(Collision3D.sphereIntersectsBox(new Sphere({ x: 13, y: 5, z: 5 }, 2.9), c)).toBe(
        false,
      );
      expect(Collision3D.sphereIntersectsBox(new Sphere({ x: 12, y: 13, z: 16 }, 7), c)).toBe(true); // tangent at corner (10,10,10) (2^2 + 3^2 + 6^2 = 7^2)
      expect(Collision3D.sphereIntersectsBox(new Sphere({ x: 12, y: 13, z: 16 }, 6.9), c)).toBe(
        false,
      );
      expect(
        Collision3D.sphereIntersectsBox(
          { center: { x: 5, y: 2, z: 2 }, radius: 1 },
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
        ),
      ).toBe(true);

      const emptyCuboid = new Box3D().makeEmpty();
      const emptySphere = new Sphere().makeEmpty();
      expect(Collision3D.sphereIntersectsBox(Sphere.UNIT, emptyCuboid)).toBe(false);
      expect(Collision3D.sphereIntersectsBox(emptySphere, c)).toBe(false);
    });

    it("tests boxIntersectsBox", () => {
      const c = new Box3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(
        Collision3D.boxIntersectsBox(
          c,
          new Box3D({ x: 10, y: 10, z: 10 }, { x: 12, y: 12, z: 12 }),
        ),
      ).toBe(true); // touching at corner
      expect(
        Collision3D.boxIntersectsBox(
          c,
          new Box3D({ x: 10.1, y: 0, z: 0 }, { x: 12, y: 10, z: 10 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.boxIntersectsBox(
          c,
          new Box3D({ x: 0, y: 0, z: 10.1 }, { x: 10, y: 10, z: 12 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.boxIntersectsBox(
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
          { min: { x: 2, y: 2, z: 2 }, max: { x: 6, y: 6, z: 6 } },
        ),
      ).toBe(true);

      const empty = new Box3D().makeEmpty();
      expect(Collision3D.boxIntersectsBox(empty, c)).toBe(false);
      expect(Collision3D.boxIntersectsBox(c, empty)).toBe(false);
    });

    it("tests cylinder, line, and triangle containment", () => {
      const s = new Sphere({ x: 0, y: 0, z: 0 }, 5);
      const c = new Box3D({ x: -5, y: -5, z: -5 }, { x: 5, y: 5, z: 5 });
      const cyl = new Cylinder({ x: 0, y: 0, z: 0 }, 4, 8);

      // Sphere contains cylinder (r=3, hh=4 -> 3^2 + 4^2 = 25 = 5^2)
      expect(Collision3D.sphereContainsCylinder(s, new Cylinder({ x: 0, y: 0, z: 0 }, 3, 8))).toBe(
        true,
      );
      expect(
        Collision3D.sphereContainsCylinder(s, new Cylinder({ x: 0, y: 0, z: 0 }, 3.1, 8)),
      ).toBe(false);

      expect(Collision3D.boxContainsCylinder(c, new Cylinder({ x: 0, y: 0, z: 0 }, 5, 10))).toBe(
        true,
      );
      expect(Collision3D.boxContainsCylinder(c, new Cylinder({ x: 0, y: 0, z: 0 }, 5.1, 10))).toBe(
        false,
      );

      expect(Collision3D.cylinderContainsPoint(cyl, { x: 3, y: 4, z: 0 })).toBe(true);
      expect(Collision3D.cylinderContainsPoint(cyl, { x: 4.1, y: 0, z: 0 })).toBe(false);
      expect(Collision3D.cylinderContainsPoint(cyl, { x: 0, y: 4.1, z: 0 })).toBe(false);

      expect(
        Collision3D.cylinderContainsCylinder(cyl, new Cylinder({ x: 1, y: 1, z: 0 }, 3, 6)),
      ).toBe(true);
      expect(Collision3D.cylinderContainsSphere(cyl, new Sphere({ x: 0, y: 0, z: 0 }, 4))).toBe(
        true,
      );
      expect(
        Collision3D.cylinderContainsBox(
          cyl,
          new Box3D({ x: -2, y: -4, z: -2 }, { x: 2, y: 4, z: 2 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.cylinderContainsSegment(
          cyl,
          new Segment3D({ x: -2, y: -2, z: 0 }, { x: 2, y: 2, z: 0 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.cylinderContainsTriangle(
          cyl,
          new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }, { x: 0, y: 2, z: 0 }),
        ),
      ).toBe(true);

      expect(
        Collision3D.sphereContainsSegment(
          s,
          new Segment3D({ x: -3, y: 0, z: 0 }, { x: 0, y: 4, z: 0 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.boxContainsTriangle(
          c,
          new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 5, y: 0, z: 0 }, { x: 0, y: 5, z: 0 }),
        ),
      ).toBe(true);
    });

    it("tests cylinder, plane, line, triangle, and ray intersections and hit points", () => {
      const s = new Sphere({ x: 0, y: 0, z: -5 }, 2);
      const c = new Box3D({ x: -2, y: -2, z: -7 }, { x: 2, y: 2, z: -3 });
      const cyl = new Cylinder({ x: 0, y: 0, z: -5 }, 2, 4);
      const plane = new Plane({ x: 0, y: 0, z: 1 }, 5); // z = -5
      const tri = new Triangle3D(
        { x: -2, y: -2, z: -5 },
        { x: 2, y: -2, z: -5 },
        { x: 0, y: 2, z: -5 },
      );

      // Cylinder intersections
      expect(
        Collision3D.cylinderIntersectsCylinder(cyl, new Cylinder({ x: 4, y: 0, z: -5 }, 2, 4)),
      ).toBe(true);
      expect(
        Collision3D.cylinderIntersectsCylinder(cyl, new Cylinder({ x: 4.1, y: 0, z: -5 }, 2, 4)),
      ).toBe(false);
      expect(Collision3D.cylinderIntersectsSphere(cyl, s)).toBe(true);
      expect(Collision3D.cylinderIntersectsBox(cyl, c)).toBe(true);

      // Plane intersections
      expect(Collision3D.planeIntersectsSphere(plane, s)).toBe(true);
      expect(Collision3D.planeIntersectsSphere(plane, new Sphere({ x: 0, y: 0, z: 0 }, 2))).toBe(
        false,
      );
      expect(Collision3D.planeIntersectsBox(plane, c)).toBe(true);
      expect(Collision3D.planeIntersectsCylinder(plane, cyl)).toBe(true);
      expect(
        Collision3D.planeIntersectsSegment(
          plane,
          new Segment3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -10 }),
        ),
      ).toBe(true);
      expect(Collision3D.planeIntersectsTriangle(plane, tri)).toBe(true);
      expect(Collision3D.planeIntersectsPlane(Plane.XY, Plane.XZ)).toBe(true);
      expect(
        Collision3D.planeIntersectsPlane(
          new Plane({ x: 0, y: 1, z: 0 }, 0),
          new Plane({ x: 0, y: 1, z: 0 }, -5),
        ),
      ).toBe(false);
      expect(
        Collision3D.planeIntersectsPlane(
          new Plane({ x: 0, y: 1, z: 0 }, -5),
          new Plane({ x: 0, y: -1, z: 0 }, 5),
        ),
      ).toBe(true);

      // Triangle intersections
      expect(Collision3D.triangleIntersectsSphere(tri, s)).toBe(true);
      expect(Collision3D.triangleIntersectsBox(tri, c)).toBe(true);
      expect(
        Collision3D.triangleIntersectsBox(
          tri,
          new Box3D({ x: 10, y: 10, z: 10 }, { x: 12, y: 12, z: 12 }),
        ),
      ).toBe(false);

      // Ray intersections and hit points
      const ray = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -1 });
      const out = new Vec3();

      expect(Collision3D.rayIntersectsPlane(ray, plane)).toBe(true);
      expect(Collision3D.rayIntersectPlane(ray, plane, out)).toBe(out);
      expect(out.approxEquals({ x: 0, y: 0, z: -5 })).toBe(true);

      expect(Collision3D.rayIntersectsSphere(ray, s)).toBe(true);
      expect(Collision3D.rayIntersectSphere(ray, s)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(
        true,
      );

      expect(Collision3D.rayIntersectsBox(ray, c)).toBe(true);
      expect(Collision3D.rayIntersectBox(ray, c)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(true);

      expect(Collision3D.rayIntersectsCylinder(ray, cyl)).toBe(true);
      expect(Collision3D.rayIntersectCylinder(ray, cyl)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(
        true,
      );
      // Ray hitting top cap of cylinder
      expect(
        Collision3D.rayIntersectCylinder(
          new Ray3D({ x: 0, y: 10, z: -5 }, { x: 0, y: -1, z: 0 }),
          cyl,
        )?.approxEquals({ x: 0, y: 2, z: -5 }),
      ).toBe(true);

      // Ray vs triangle (with and without backface culling)
      expect(Collision3D.rayIntersectsTriangle(ray, tri)).toBe(true);
      expect(Collision3D.rayIntersectTriangle(ray, tri)?.approxEquals({ x: 0, y: 0, z: -5 })).toBe(
        true,
      );
      // Front face normal of `tri` is +Z, ray points -Z -> front-facing!
      expect(Collision3D.rayIntersectsTriangle(ray, tri, true)).toBe(true);
      // Reversed triangle has normal -Z -> back-facing to ray pointing -Z
      const backTri = tri.clone().flip();
      expect(Collision3D.rayIntersectsTriangle(ray, backTri, false)).toBe(true);
      expect(Collision3D.rayIntersectsTriangle(ray, backTri, true)).toBe(false);

      // Line segment intersections and hit points
      const seg = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -10 });
      expect(Collision3D.segmentIntersectsSphere(seg, s)).toBe(true);
      expect(Collision3D.segmentIntersectSphere(seg, s)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(
        true,
      );
      expect(Collision3D.segmentIntersectsBox(seg, c)).toBe(true);
      expect(Collision3D.segmentIntersectBox(seg, c)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(
        true,
      );
      expect(Collision3D.segmentIntersectsCylinder(seg, cyl)).toBe(true);
      expect(
        Collision3D.segmentIntersectCylinder(seg, cyl)?.approxEquals({ x: 0, y: 0, z: -3 }),
      ).toBe(true);
      expect(
        Collision3D.segmentIntersectPlane(seg, plane)?.approxEquals({ x: 0, y: 0, z: -5 }),
      ).toBe(true);
      expect(Collision3D.segmentIntersectsTriangle(seg, tri)).toBe(true);
      expect(
        Collision3D.segmentIntersectTriangle(seg, tri)?.approxEquals({ x: 0, y: 0, z: -5 }),
      ).toBe(true);
    });

    it("tests Capsule3D, Cone, and Frustum containment, intersections, and raycasts", () => {
      // Capsule3D
      const cap = new Capsule3D({ x: 0, y: -2, z: 0 }, { x: 0, y: 2, z: 0 }, 1);
      expect(Collision3D.capsuleContainsPoint(cap, { x: 0.5, y: 0, z: 0 })).toBe(true);
      expect(Collision3D.capsuleContainsPoint(cap, { x: 1.5, y: 0, z: 0 })).toBe(false);
      expect(Collision3D.capsuleContainsSphere(cap, new Sphere({ x: 0, y: 0, z: 0 }, 0.5))).toBe(
        true,
      );
      expect(Collision3D.sphereContainsCapsule(new Sphere({ x: 0, y: 0, z: 0 }, 4), cap)).toBe(
        true,
      );
      expect(
        Collision3D.boxContainsCapsule(
          new Box3D({ x: -2, y: -4, z: -2 }, { x: 2, y: 4, z: 2 }),
          cap,
        ),
      ).toBe(true);
      expect(Collision3D.capsuleIntersectsSphere(cap, new Sphere({ x: 2, y: 0, z: 0 }, 1))).toBe(
        true,
      );
      expect(Collision3D.capsuleIntersectsSphere(cap, new Sphere({ x: 3, y: 0, z: 0 }, 1))).toBe(
        false,
      );
      expect(
        Collision3D.capsuleIntersectsCapsule(
          cap,
          new Capsule3D({ x: 2, y: 0, z: -2 }, { x: 2, y: 0, z: 2 }, 1),
        ),
      ).toBe(true);
      expect(
        Collision3D.capsuleIntersectsCapsule(
          cap,
          new Capsule3D({ x: 3, y: 0, z: -2 }, { x: 3, y: 0, z: 2 }, 1),
        ),
      ).toBe(false);
      expect(Collision3D.capsuleIntersectsPlane(cap, Plane.XZ)).toBe(true);
      expect(
        Collision3D.capsuleIntersectsSegment(
          cap,
          new Segment3D({ x: 0.5, y: -5, z: 0 }, { x: 0.5, y: 5, z: 0 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.rayIntersectCapsule(
          new Ray3D({ x: -5, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }),
          cap,
        )?.approxEquals({ x: -1, y: 0, z: 0 }),
      ).toBe(true);
      expect(
        Collision3D.rayIntersectCapsule(
          new Ray3D({ x: 0, y: 6, z: 0 }, { x: 0, y: -1, z: 0 }),
          cap,
        )?.approxEquals({ x: 0, y: 3, z: 0 }),
      ).toBe(true);

      // Cone: apex=(0,4,0), base at y=0, radius=2, height=4
      const cone = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 2);
      expect(Collision3D.coneContainsPoint(cone, { x: 0, y: 2, z: 0 })).toBe(true);
      expect(Collision3D.coneContainsPoint(cone, { x: 2, y: 2, z: 0 })).toBe(false);
      expect(Collision3D.coneContainsSphere(cone, new Sphere({ x: 0, y: 1, z: 0 }, 0.5))).toBe(
        true,
      );
      expect(Collision3D.coneIntersectsSphere(cone, new Sphere({ x: 3, y: 0, z: 0 }, 1))).toBe(
        true,
      );
      expect(Collision3D.coneIntersectsSphere(cone, new Sphere({ x: 4, y: 0, z: 0 }, 1))).toBe(
        false,
      );
      // Ray hitting side at y=2 (radius at y=2 is 1)
      expect(
        Collision3D.rayIntersectCone(
          new Ray3D({ x: -5, y: 2, z: 0 }, { x: 1, y: 0, z: 0 }),
          cone,
        )?.approxEquals({ x: -1, y: 2, z: 0 }),
      ).toBe(true);
      // Ray hitting base cap from below
      expect(
        Collision3D.rayIntersectCone(
          new Ray3D({ x: 0, y: -3, z: 0 }, { x: 0, y: 1, z: 0 }),
          cone,
        )?.approxEquals({ x: 0, y: 0, z: 0 }),
      ).toBe(true);

      // Frustum: perspective 90 deg FOV, aspect 1, near=1, far=10
      const frustum = Frustum.fromMat4(Mat4.perspective(Math.PI / 2, 1, 1, 10));
      expect(Collision3D.frustumContainsPoint(frustum, { x: 0, y: 0, z: -5 })).toBe(true);
      expect(Collision3D.frustumContainsPoint(frustum, { x: 0, y: 0, z: 0 })).toBe(false);
      expect(Collision3D.frustumContainsSphere(frustum, new Sphere({ x: 0, y: 0, z: -5 }, 1))).toBe(
        true,
      );
      expect(
        Collision3D.frustumContainsSphere(frustum, new Sphere({ x: 0, y: 0, z: -1.5 }, 1)),
      ).toBe(false);
      expect(
        Collision3D.frustumIntersectsSphere(frustum, new Sphere({ x: 0, y: 0, z: -0.5 }, 1)),
      ).toBe(true);
      expect(
        Collision3D.frustumIntersectsSphere(frustum, new Sphere({ x: 0, y: 0, z: 2 }, 1)),
      ).toBe(false);
      expect(
        Collision3D.frustumContainsBox(
          frustum,
          new Box3D({ x: -1, y: -1, z: -6 }, { x: 1, y: 1, z: -4 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.frustumIntersectsBox(
          frustum,
          new Box3D({ x: -1, y: -1, z: -2 }, { x: 1, y: 1, z: 2 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.frustumIntersectsBox(
          frustum,
          new Box3D({ x: 20, y: 20, z: -5 }, { x: 25, y: 25, z: -3 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.frustumIntersectsCapsule(
          frustum,
          new Capsule3D({ x: 0, y: -1, z: -5 }, { x: 0, y: 1, z: -5 }, 0.5),
        ),
      ).toBe(true);
    });

    it("tests infinite Line3D intersections and hit points", () => {
      // Origin at z = -10 pointing along -Z: targets at z = -5 are at negative t!
      const line = new Line3D({ x: 0, y: 0, z: -10 }, { x: 0, y: 0, z: -1 });
      const s = new Sphere({ x: 0, y: 0, z: -5 }, 2);
      const c = new Box3D({ x: -2, y: -2, z: -7 }, { x: 2, y: 2, z: -3 });
      const cyl = new Cylinder({ x: 0, y: 0, z: -5 }, 2, 4);
      const plane = new Plane({ x: 0, y: 0, z: 1 }, 5); // z = -5
      const tri = new Triangle3D(
        { x: -2, y: -2, z: -5 },
        { x: 2, y: -2, z: -5 },
        { x: 0, y: 2, z: -5 },
      );

      // Plane
      expect(Collision3D.lineIntersectsPlane(line, plane)).toBe(true);
      expect(Collision3D.lineIntersectPlane(line, plane)?.approxEquals({ x: 0, y: 0, z: -5 })).toBe(
        true,
      );
      expect(
        Collision3D.lineIntersectsPlane(
          new Line3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }),
          plane,
        ),
      ).toBe(false);

      // Sphere
      expect(Collision3D.lineIntersectsSphere(line, s)).toBe(true);
      expect(Collision3D.lineIntersectSphere(line, s)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(
        true,
      );
      expect(
        Collision3D.lineIntersectsSphere(
          new Line3D({ x: 5, y: 0, z: 0 }, { x: 0, y: 0, z: -1 }),
          s,
        ),
      ).toBe(false);

      // Box3D
      expect(Collision3D.lineIntersectsBox(line, c)).toBe(true);
      expect(Collision3D.lineIntersectBox(line, c)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(true);
      expect(
        Collision3D.lineIntersectsBox(new Line3D({ x: 5, y: 0, z: 0 }, { x: 0, y: 0, z: -1 }), c),
      ).toBe(false);

      // Cylinder
      expect(Collision3D.lineIntersectsCylinder(line, cyl)).toBe(true);
      expect(
        Collision3D.lineIntersectCylinder(line, cyl)?.approxEquals({ x: 0, y: 0, z: -3 }),
      ).toBe(true);

      // Triangle3D (with and without backface culling)
      expect(Collision3D.lineIntersectsTriangle(line, tri)).toBe(true);
      expect(
        Collision3D.lineIntersectTriangle(line, tri)?.approxEquals({ x: 0, y: 0, z: -5 }),
      ).toBe(true);
      const backTri = tri.clone().flip();
      expect(Collision3D.lineIntersectsTriangle(line, backTri, false)).toBe(true);
      expect(Collision3D.lineIntersectsTriangle(line, backTri, true)).toBe(false);

      // Capsule3D
      const cap = new Capsule3D({ x: 0, y: -2, z: 0 }, { x: 0, y: 2, z: 0 }, 1);
      const lCap = new Line3D({ x: 5, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
      expect(Collision3D.lineIntersectsCapsule(lCap, cap)).toBe(true);
      expect(Collision3D.lineIntersectCapsule(lCap, cap)?.approxEquals({ x: -1, y: 0, z: 0 })).toBe(
        true,
      );
      expect(
        Collision3D.lineIntersectsCapsule(
          new Line3D({ x: 0, y: 0, z: 3 }, { x: 1, y: 0, z: 0 }),
          cap,
        ),
      ).toBe(false);

      // Cone
      const cone = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 2);
      const lCone = new Line3D({ x: 5, y: 2, z: 0 }, { x: 1, y: 0, z: 0 });
      expect(Collision3D.lineIntersectsCone(lCone, cone)).toBe(true);
      expect(Collision3D.lineIntersectCone(lCone, cone)?.approxEquals({ x: -1, y: 2, z: 0 })).toBe(
        true,
      );
      expect(
        Collision3D.lineIntersectsCone(
          new Line3D({ x: 0, y: 6, z: 0 }, { x: 1, y: 0, z: 0 }),
          cone,
        ),
      ).toBe(false);

      // Line vs Line (intersecting, skew, parallel disjoint, coincident)
      const la = new Line3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
      const lb = new Line3D({ x: 3, y: 5, z: 0 }, { x: 0, y: 1, z: 0 });
      expect(Collision3D.lineIntersectsLine(la, lb)).toBe(true);
      expect(Collision3D.lineIntersectLine(la, lb)?.approxEquals({ x: 3, y: 0, z: 0 })).toBe(true);
      expect(
        Collision3D.lineIntersectsLine(la, new Line3D({ x: 3, y: 5, z: 1 }, { x: 0, y: 1, z: 0 })),
      ).toBe(false); // skew
      expect(
        Collision3D.lineIntersectsLine(la, new Line3D({ x: 0, y: 1, z: 0 }, { x: 1, y: 0, z: 0 })),
      ).toBe(false); // parallel disjoint
      expect(
        Collision3D.lineIntersectsLine(
          la,
          new Line3D({ x: -4, y: 0, z: 0 }, { x: -1, y: 0, z: 0 }),
        ),
      ).toBe(true); // coincident

      // Line vs Segment
      expect(
        Collision3D.lineIntersectSegment(
          la,
          new Segment3D({ x: -2, y: -3, z: 0 }, { x: -2, y: 3, z: 0 }),
        )?.approxEquals({ x: -2, y: 0, z: 0 }),
      ).toBe(true);
      expect(
        Collision3D.lineIntersectsSegment(
          la,
          new Segment3D({ x: -2, y: 1, z: 0 }, { x: -2, y: 3, z: 0 }),
        ),
      ).toBe(false);

      // Line vs Ray
      expect(
        Collision3D.lineIntersectRay(
          la,
          new Ray3D({ x: -5, y: -2, z: 0 }, { x: 0, y: 1, z: 0 }),
        )?.approxEquals({ x: -5, y: 0, z: 0 }),
      ).toBe(true);
      expect(
        Collision3D.lineIntersectsRay(la, new Ray3D({ x: -5, y: 2, z: 0 }, { x: 0, y: 1, z: 0 })),
      ).toBe(false);
    });

    it("tests OBB3D containment, intersections, raycasts, segment casts, and line casts", () => {
      const q45 = Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 4);
      const obb = new OBB3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 2, z: 2 }, q45);
      const emptyObb = new OBB3D().makeEmpty();

      // Containment
      expect(Collision3D.obbContainsPoint(obb, { x: 0, y: 0, z: 0 })).toBe(true);
      expect(Collision3D.obbContainsPoint(obb, { x: 2, y: 0, z: -2 })).toBe(true);
      expect(Collision3D.obbContainsPoint(obb, { x: 4, y: 0, z: 0 })).toBe(false);
      expect(Collision3D.obbContainsPoint(emptyObb, { x: 0, y: 0, z: 0 })).toBe(false);

      expect(
        Collision3D.obbContainsOBB(obb, new OBB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 })),
      ).toBe(true);
      expect(
        Collision3D.obbContainsOBB(obb, new OBB3D({ x: 0, y: 0, z: 0 }, { x: 5, y: 1, z: 1 }, q45)),
      ).toBe(false);
      expect(
        Collision3D.obbContainsBox(obb, new Box3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 })),
      ).toBe(true);
      expect(Collision3D.obbContainsSphere(obb, new Sphere({ x: 0, y: 0, z: 0 }, 1.5))).toBe(true);
      expect(Collision3D.obbContainsSphere(obb, new Sphere({ x: 0, y: 0, z: 0 }, 2.5))).toBe(false);
      expect(
        Collision3D.obbContainsSegment(
          obb,
          new Segment3D({ x: -1, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.obbContainsTriangle(
          obb,
          new Triangle3D({ x: -1, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, { x: 0, y: 1, z: 0 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.obbContainsCapsule(
          obb,
          new Capsule3D({ x: 0, y: -0.5, z: 0 }, { x: 0, y: 0.5, z: 0 }, 0.5),
        ),
      ).toBe(true);
      expect(
        Collision3D.obbContainsOrientedCapsule(
          obb,
          new OrientedCapsule3D({ x: 0, y: 0, z: 0 }, 0.5, 0.5),
        ),
      ).toBe(true);

      // Reverse containment
      const smallObb = new OBB3D({ x: 0, y: 0, z: -5 }, { x: 0.5, y: 0.5, z: 0.5 }, q45);
      expect(
        Collision3D.boxContainsOBB(
          new Box3D({ x: -2, y: -2, z: -7 }, { x: 2, y: 2, z: -3 }),
          smallObb,
        ),
      ).toBe(true);
      expect(Collision3D.sphereContainsOBB(new Sphere({ x: 0, y: 0, z: -5 }, 2), smallObb)).toBe(
        true,
      );
      expect(
        Collision3D.cylinderContainsOBB(new Cylinder({ x: 0, y: 0, z: -5 }, 2, 4), smallObb),
      ).toBe(true);
      expect(
        Collision3D.capsuleContainsOBB(
          new Capsule3D({ x: 0, y: -2, z: -5 }, { x: 0, y: 2, z: -5 }, 2),
          smallObb,
        ),
      ).toBe(true);
      expect(
        Collision3D.coneContainsOBB(
          new Cone({ x: 0, y: 5, z: -5 }, { x: 0, y: -1, z: 0 }, 10, 10),
          smallObb,
        ),
      ).toBe(true);
      const frustum = Frustum.fromMat4(Mat4.perspective(Math.PI / 2, 1, 1, 20));
      expect(Collision3D.frustumContainsOBB(frustum, smallObb)).toBe(true);
      expect(
        Collision3D.frustumContainsOBB(
          frustum,
          new OBB3D({ x: 0, y: 0, z: 5 }, { x: 1, y: 1, z: 1 }),
        ),
      ).toBe(false);

      // Intersections
      expect(
        Collision3D.obbIntersectsOBB(obb, new OBB3D({ x: 2, y: 0, z: -2 }, { x: 1, y: 1, z: 1 })),
      ).toBe(true);
      expect(
        Collision3D.obbIntersectsOBB(obb, new OBB3D({ x: 10, y: 0, z: 0 }, { x: 1, y: 1, z: 1 })),
      ).toBe(false);
      expect(
        Collision3D.obbIntersectsBox(obb, new Box3D({ x: 1, y: -1, z: -3 }, { x: 3, y: 1, z: -1 })),
      ).toBe(true);
      expect(Collision3D.obbIntersectsSphere(obb, new Sphere({ x: 3, y: 0, z: -3 }, 1))).toBe(true);
      expect(Collision3D.obbIntersectsSphere(obb, new Sphere({ x: 10, y: 0, z: 0 }, 1))).toBe(
        false,
      );
      expect(Collision3D.obbIntersectsPlane(obb, Plane.XY)).toBe(true);
      expect(Collision3D.obbIntersectsPlane(obb, new Plane({ x: 0, y: 1, z: 0 }, -10))).toBe(false);
      expect(
        Collision3D.obbIntersectsSegment(
          obb,
          new Segment3D({ x: -5, y: 0, z: 0 }, { x: 5, y: 0, z: 0 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.obbIntersectsTriangle(
          obb,
          new Triangle3D({ x: -1, y: 0, z: 0 }, { x: 5, y: 0, z: 0 }, { x: 0, y: 5, z: 0 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.obbIntersectsCapsule(
          obb,
          new Capsule3D({ x: 0, y: 2.5, z: 0 }, { x: 0, y: 5, z: 0 }, 0.6),
        ),
      ).toBe(true);
      expect(
        Collision3D.obbIntersectsCapsule(
          obb,
          new Capsule3D({ x: 0, y: 4, z: 0 }, { x: 0, y: 6, z: 0 }, 0.5),
        ),
      ).toBe(false);
      expect(
        Collision3D.obbIntersectsOrientedCapsule(
          obb,
          new OrientedCapsule3D({ x: 0, y: 3, z: 0 }, 0.5, 0.6),
        ),
      ).toBe(true);
      expect(Collision3D.frustumIntersectsOBB(frustum, smallObb)).toBe(true);
      expect(
        Collision3D.frustumIntersectsOBB(
          frustum,
          new OBB3D({ x: 0, y: 0, z: 5 }, { x: 1, y: 1, z: 1 }),
        ),
      ).toBe(false);

      // Ray, Segment, Line vs OBB3D
      const axisObb = new OBB3D({ x: 0, y: 0, z: -5 }, { x: 2, y: 2, z: 2 });
      expect(
        Collision3D.rayIntersectsOBB(
          new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -1 }),
          axisObb,
        ),
      ).toBe(true);
      expect(
        Collision3D.rayIntersectOBB(
          new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -1 }),
          axisObb,
        )?.approxEquals({ x: 0, y: 0, z: -3 }),
      ).toBe(true);
      expect(
        Collision3D.segmentIntersectOBB(
          new Segment3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -10 }),
          axisObb,
        )?.approxEquals({ x: 0, y: 0, z: -3 }),
      ).toBe(true);
      expect(
        Collision3D.lineIntersectsOBB(
          new Line3D({ x: 0, y: 0, z: -10 }, { x: 0, y: 0, z: -1 }),
          axisObb,
        ),
      ).toBe(true);
      expect(
        Collision3D.lineIntersectOBB(
          new Line3D({ x: 0, y: 0, z: -10 }, { x: 0, y: 0, z: -1 }),
          axisObb,
        )?.approxEquals({ x: 0, y: 0, z: -3 }),
      ).toBe(true);
    });

    it("tests OrientedCapsule3D containment, intersections, raycasts, segment casts, and line casts", () => {
      const cap = new OrientedCapsule3D({ x: 0, y: 0, z: -5 }, 2, 1);
      const emptyCap = new OrientedCapsule3D().makeEmpty();
      const frustum = Frustum.fromMat4(Mat4.perspective(Math.PI / 2, 1, 1, 20));

      expect(Collision3D.orientedCapsuleContainsPoint(cap, { x: 0.5, y: 1, z: -5 })).toBe(true);
      expect(Collision3D.orientedCapsuleContainsPoint(cap, { x: 1.5, y: 0, z: -5 })).toBe(false);
      expect(Collision3D.orientedCapsuleContainsPoint(emptyCap, { x: 0, y: 0, z: -5 })).toBe(false);
      expect(
        Collision3D.orientedCapsuleContainsSphere(cap, new Sphere({ x: 0, y: 0, z: -5 }, 0.5)),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleContainsBox(
          cap,
          new Box3D({ x: -0.5, y: -1, z: -5.5 }, { x: 0.5, y: 1, z: -4.5 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleContainsOBB(
          cap,
          new OBB3D({ x: 0, y: 0, z: -5 }, { x: 0.5, y: 1, z: 0.5 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleContainsSegment(
          cap,
          new Segment3D({ x: 0, y: -2, z: -5 }, { x: 0, y: 2, z: -5 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleContainsTriangle(
          cap,
          new Triangle3D({ x: -0.5, y: 0, z: -5 }, { x: 0.5, y: 0, z: -5 }, { x: 0, y: 1, z: -5 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleContainsCapsule(
          cap,
          new Capsule3D({ x: 0, y: -1, z: -5 }, { x: 0, y: 1, z: -5 }, 0.5),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleContainsOrientedCapsule(
          cap,
          new OrientedCapsule3D({ x: 0, y: 0, z: -5 }, 1, 0.5),
        ),
      ).toBe(true);
      expect(
        Collision3D.sphereContainsOrientedCapsule(new Sphere({ x: 0, y: 0, z: -5 }, 4), cap),
      ).toBe(true);
      expect(
        Collision3D.boxContainsOrientedCapsule(
          new Box3D({ x: -2, y: -4, z: -7 }, { x: 2, y: 4, z: -3 }),
          cap,
        ),
      ).toBe(true);
      expect(
        Collision3D.capsuleContainsOrientedCapsule(
          new Capsule3D({ x: 0, y: -3, z: -5 }, { x: 0, y: 3, z: -5 }, 2),
          cap,
        ),
      ).toBe(true);
      expect(Collision3D.frustumContainsOrientedCapsule(frustum, cap)).toBe(true);

      // Intersections
      expect(
        Collision3D.orientedCapsuleIntersectsOrientedCapsule(
          cap,
          new OrientedCapsule3D({ x: 1.5, y: 0, z: -5 }, 1, 1),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleIntersectsOrientedCapsule(
          cap,
          new OrientedCapsule3D({ x: 5, y: 0, z: -5 }, 1, 1),
        ),
      ).toBe(false);
      expect(
        Collision3D.orientedCapsuleIntersectsCapsule(
          cap,
          new Capsule3D({ x: 1.5, y: -1, z: -5 }, { x: 1.5, y: 1, z: -5 }, 1),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleIntersectsSphere(cap, new Sphere({ x: 2, y: 0, z: -5 }, 1)),
      ).toBe(true);
      expect(Collision3D.orientedCapsuleIntersectsPlane(cap, Plane.XZ)).toBe(true);
      expect(
        Collision3D.orientedCapsuleIntersectsSegment(
          cap,
          new Segment3D({ x: -3, y: 0, z: -5 }, { x: 3, y: 0, z: -5 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleIntersectsBox(
          cap,
          new Box3D({ x: 0.5, y: -1, z: -6 }, { x: 3, y: 1, z: -4 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleIntersectsBox(
          cap,
          new Box3D({ x: 3, y: -1, z: -6 }, { x: 5, y: 1, z: -4 }),
        ),
      ).toBe(false);
      expect(Collision3D.frustumIntersectsOrientedCapsule(frustum, cap)).toBe(true);

      // Ray, Segment, Line
      expect(
        Collision3D.rayIntersectsOrientedCapsule(
          new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -1 }),
          cap,
        ),
      ).toBe(true);
      expect(
        Collision3D.rayIntersectOrientedCapsule(
          new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -1 }),
          cap,
        )?.approxEquals({ x: 0, y: 0, z: -4 }),
      ).toBe(true);
      expect(
        Collision3D.segmentIntersectOrientedCapsule(
          new Segment3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -10 }),
          cap,
        )?.approxEquals({ x: 0, y: 0, z: -4 }),
      ).toBe(true);
      expect(
        Collision3D.lineIntersectsOrientedCapsule(
          new Line3D({ x: 0, y: 0, z: -10 }, { x: 0, y: 0, z: -1 }),
          cap,
        ),
      ).toBe(true);
      expect(
        Collision3D.lineIntersectOrientedCapsule(
          new Line3D({ x: 0, y: 0, z: -10 }, { x: 0, y: 0, z: -1 }),
          cap,
        )?.approxEquals({ x: 0, y: 0, z: -4 }),
      ).toBe(true);
    });

    it("tests Bezier3D containment, intersections, raycasts, segment casts, and line casts", () => {
      // Arch in XY plane at z = -5, from (-2, 0, -5) to (2, 0, -5), peaking at (0, 1.5, -5)
      const curve = new Bezier3D(
        { x: -2, y: 0, z: -5 },
        { x: -1, y: 2, z: -5 },
        { x: 1, y: 2, z: -5 },
        { x: 2, y: 0, z: -5 },
      );
      const frustum = Frustum.fromMat4(Mat4.perspective(Math.PI / 2, 1, 1, 20));

      expect(Collision3D.bezierContainsPoint(curve, { x: 0, y: 1.5, z: -5 })).toBe(true);
      expect(Collision3D.bezierContainsPoint(curve, { x: 0, y: 3, z: -5 })).toBe(false);

      expect(
        Collision3D.boxContainsBezier(
          new Box3D({ x: -2, y: 0, z: -6 }, { x: 2, y: 1.6, z: -4 }),
          curve,
        ),
      ).toBe(true);
      expect(
        Collision3D.boxContainsBezier(
          new Box3D({ x: -2, y: 0, z: -6 }, { x: 2, y: 1, z: -4 }),
          curve,
        ),
      ).toBe(false);
      expect(Collision3D.sphereContainsBezier(new Sphere({ x: 0, y: 0, z: -5 }, 2.5), curve)).toBe(
        true,
      );
      expect(
        Collision3D.obbContainsBezier(
          new OBB3D({ x: 0, y: 0.75, z: -5 }, { x: 2.5, y: 1, z: 1 }),
          curve,
        ),
      ).toBe(true);
      expect(
        Collision3D.cylinderContainsBezier(new Cylinder({ x: 0, y: 1, z: -5 }, 2.5, 4), curve),
      ).toBe(true);
      expect(
        Collision3D.capsuleContainsBezier(
          new Capsule3D({ x: -2, y: 0.75, z: -5 }, { x: 2, y: 0.75, z: -5 }, 1),
          curve,
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleContainsBezier(
          new OrientedCapsule3D({ x: 0, y: 0.75, z: -5 }, 2, 2.5),
          curve,
        ),
      ).toBe(true);
      expect(
        Collision3D.coneContainsBezier(
          new Cone({ x: 0, y: 5, z: -5 }, { x: 0, y: -1, z: 0 }, 10, 10),
          curve,
        ),
      ).toBe(true);
      expect(Collision3D.frustumContainsBezier(frustum, curve)).toBe(true);

      // Plane vs Bezier3D
      const planeX0 = new Plane({ x: 1, y: 0, z: 0 }, 0); // x = 0
      expect(Collision3D.planeIntersectsBezier(planeX0, curve)).toBe(true);
      expect(
        Collision3D.planeIntersectBezier(planeX0, curve)?.approxEquals(
          { x: 0, y: 1.5, z: -5 },
          1e-4,
        ),
      ).toBe(true);
      expect(Collision3D.planeIntersectsBezier(new Plane({ x: 0, y: 1, z: 0 }, -5), curve)).toBe(
        false,
      );

      // Shapes vs Bezier3D
      expect(
        Collision3D.bezierIntersectsSphere(curve, new Sphere({ x: 0, y: 2, z: -5 }, 0.6)),
      ).toBe(true);
      expect(
        Collision3D.bezierIntersectsSphere(curve, new Sphere({ x: 0, y: 5, z: -5 }, 0.5)),
      ).toBe(false);
      expect(
        Collision3D.bezierIntersectsBox(
          curve,
          new Box3D({ x: -0.5, y: 1, z: -6 }, { x: 0.5, y: 2, z: -4 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.obbIntersectsBezier(
          new OBB3D({ x: 0, y: 1.5, z: -5 }, { x: 0.5, y: 0.5, z: 0.5 }),
          curve,
        ),
      ).toBe(true);
      expect(
        Collision3D.bezierIntersectsCapsule(
          curve,
          new Capsule3D({ x: 0, y: 2, z: -5 }, { x: 0, y: 4, z: -5 }, 0.6),
        ),
      ).toBe(true);
      expect(
        Collision3D.orientedCapsuleIntersectsBezier(
          new OrientedCapsule3D({ x: 0, y: 2.5, z: -5 }, 0.5, 0.6),
          curve,
        ),
      ).toBe(true);
      expect(
        Collision3D.bezierIntersectsCylinder(curve, new Cylinder({ x: 0, y: 1.5, z: -5 }, 0.5, 2)),
      ).toBe(true);
      expect(
        Collision3D.bezierIntersectsCone(
          curve,
          new Cone({ x: 0, y: 2, z: -5 }, { x: 0, y: -1, z: 0 }, 2, 1),
        ),
      ).toBe(true);
      expect(
        Collision3D.bezierIntersectsTriangle(
          curve,
          new Triangle3D({ x: 0, y: 0, z: -7 }, { x: 0, y: 0, z: -3 }, { x: 0, y: 3, z: -5 }),
        ),
      ).toBe(true);
      expect(Collision3D.frustumIntersectsBezier(frustum, curve)).toBe(true);

      // Bezier3D vs Bezier3D
      const crossCurve = new Bezier3D(
        { x: 0, y: 1.5, z: -7 },
        { x: 0, y: 1.5, z: -6 },
        { x: 0, y: 1.5, z: -4 },
        { x: 0, y: 1.5, z: -3 },
      );
      expect(Collision3D.bezierIntersectsBezier(curve, crossCurve)).toBe(true);
      expect(
        Collision3D.bezierIntersectsBezier(
          curve,
          new Bezier3D(
            { x: 0, y: 5, z: -7 },
            { x: 0, y: 5, z: -6 },
            { x: 0, y: 5, z: -4 },
            { x: 0, y: 5, z: -3 },
          ),
        ),
      ).toBe(false);

      // Ray, Segment, Line vs Bezier3D
      expect(
        Collision3D.rayIntersectsBezier(
          new Ray3D({ x: 0, y: 1.5, z: 0 }, { x: 0, y: 0, z: -1 }),
          curve,
        ),
      ).toBe(true);
      expect(
        Collision3D.rayIntersectBezier(
          new Ray3D({ x: 0, y: 1.5, z: 0 }, { x: 0, y: 0, z: -1 }),
          curve,
        )?.approxEquals({ x: 0, y: 1.5, z: -5 }, 1e-3),
      ).toBe(true);
      expect(
        Collision3D.segmentIntersectsBezier(
          new Segment3D({ x: 0, y: 1.5, z: 0 }, { x: 0, y: 1.5, z: -10 }),
          curve,
        ),
      ).toBe(true);
      expect(
        Collision3D.segmentIntersectBezier(
          new Segment3D({ x: 0, y: 1.5, z: 0 }, { x: 0, y: 1.5, z: -10 }),
          curve,
        )?.approxEquals({ x: 0, y: 1.5, z: -5 }, 1e-3),
      ).toBe(true);
      expect(
        Collision3D.lineIntersectsBezier(
          new Line3D({ x: 0, y: 1.5, z: -10 }, { x: 0, y: 0, z: -1 }),
          curve,
        ),
      ).toBe(true);
      expect(
        Collision3D.lineIntersectBezier(
          new Line3D({ x: 0, y: 1.5, z: -10 }, { x: 0, y: 0, z: -1 }),
          curve,
        )?.approxEquals({ x: 0, y: 1.5, z: -5 }, 1e-3),
      ).toBe(true);
    });
  });

  describe("ConvexMesh", () => {
    const unitCube = ConvexMesh.fromBox(new Box3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }));

    it("tests containment queries", () => {
      expect(Collision3D.convexMeshContainsPoint(unitCube, { x: 0, y: 0, z: 0 })).toBe(true);
      expect(Collision3D.convexMeshContainsPoint(unitCube, { x: 1, y: 1, z: 1 })).toBe(true);
      expect(Collision3D.convexMeshContainsPoint(unitCube, { x: 1.1, y: 0, z: 0 })).toBe(false);

      expect(
        Collision3D.convexMeshContainsSphere(unitCube, new Sphere({ x: 0, y: 0, z: 0 }, 0.9)),
      ).toBe(true);
      expect(
        Collision3D.convexMeshContainsSphere(unitCube, new Sphere({ x: 0, y: 0, z: 0 }, 1.1)),
      ).toBe(false);

      expect(
        Collision3D.convexMeshContainsBox(
          unitCube,
          new Box3D({ x: -0.5, y: -0.5, z: -0.5 }, { x: 0.5, y: 0.5, z: 0.5 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.convexMeshContainsBox(
          unitCube,
          new Box3D({ x: -0.5, y: -0.5, z: -0.5 }, { x: 1.5, y: 0.5, z: 0.5 }),
        ),
      ).toBe(false);

      const smallCube = ConvexMesh.fromBox(
        new Box3D({ x: -0.5, y: -0.5, z: -0.5 }, { x: 0.5, y: 0.5, z: 0.5 }),
      );
      expect(Collision3D.convexMeshContainsConvexMesh(unitCube, smallCube)).toBe(true);
      expect(Collision3D.convexMeshContainsConvexMesh(smallCube, unitCube)).toBe(false);

      expect(
        Collision3D.boxContainsConvexMesh(
          new Box3D({ x: -2, y: -2, z: -2 }, { x: 2, y: 2, z: 2 }),
          unitCube,
        ),
      ).toBe(true);
      expect(
        Collision3D.sphereContainsConvexMesh(new Sphere({ x: 0, y: 0, z: 0 }, 2), unitCube),
      ).toBe(true);
      expect(
        Collision3D.sphereContainsConvexMesh(new Sphere({ x: 0, y: 0, z: 0 }, 1), unitCube),
      ).toBe(false);
    });

    it("tests GJK intersections and plane/ray/segment/line hit queries", () => {
      const shiftedHit = ConvexMesh.translate(unitCube, { x: 1.5, y: 0, z: 0 });
      const shiftedTouch = ConvexMesh.translate(unitCube, { x: 2, y: 0, z: 0 });
      const shiftedMiss = ConvexMesh.translate(unitCube, { x: 2.1, y: 0, z: 0 });
      expect(Collision3D.convexMeshIntersectsConvexMesh(unitCube, shiftedHit)).toBe(true);
      expect(Collision3D.convexMeshIntersectsConvexMesh(unitCube, shiftedTouch)).toBe(true);
      expect(Collision3D.convexMeshIntersectsConvexMesh(unitCube, shiftedMiss)).toBe(false);

      // Rotated convex hull vs box/OBB/sphere/capsule/cylinder/cone/triangle/frustum
      const rotated = ConvexMesh.rotate(
        unitCube,
        Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 4),
      );
      expect(
        Collision3D.convexMeshIntersectsSphere(rotated, new Sphere({ x: 1.8, y: 0, z: 0 }, 0.5)),
      ).toBe(true);
      expect(
        Collision3D.convexMeshIntersectsSphere(rotated, new Sphere({ x: 3, y: 0, z: 0 }, 0.5)),
      ).toBe(false);
      expect(
        Collision3D.convexMeshIntersectsBox(
          rotated,
          new Box3D({ x: 1, y: -0.5, z: -0.5 }, { x: 2, y: 0.5, z: 0.5 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.convexMeshIntersectsOBB(
          rotated,
          new OBB3D({ x: 0, y: 1.5, z: 0 }, { x: 0.6, y: 0.6, z: 0.6 }, Quat.IDENTITY),
        ),
      ).toBe(true);
      expect(
        Collision3D.convexMeshIntersectsPlane(
          unitCube,
          Plane.fromNormalAndCoplanarPoint({ x: 0, y: 1, z: 0 }, { x: 0, y: 0.5, z: 0 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.convexMeshIntersectsPlane(
          unitCube,
          Plane.fromNormalAndCoplanarPoint({ x: 0, y: 1, z: 0 }, { x: 0, y: 2, z: 0 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.convexMeshIntersectsCapsule(
          unitCube,
          new Capsule3D({ x: 0, y: 1.2, z: 0 }, { x: 0, y: 3, z: 0 }, 0.3),
        ),
      ).toBe(true);
      expect(
        Collision3D.convexMeshIntersectsOrientedCapsule(
          unitCube,
          new OrientedCapsule3D({ x: 5, y: 0, z: 0 }, 0.5, 1, Quat.IDENTITY),
        ),
      ).toBe(false);
      expect(
        Collision3D.convexMeshIntersectsCylinder(
          unitCube,
          new Cylinder({ x: 1.4, y: 0, z: 0 }, 0.5, 1),
        ),
      ).toBe(true);
      expect(
        Collision3D.convexMeshIntersectsCone(
          unitCube,
          new Cone({ x: 0, y: 2, z: 0 }, { x: 0, y: -1, z: 0 }, 1.5, 0.5),
        ),
      ).toBe(true);
      expect(
        Collision3D.convexMeshIntersectsTriangle(
          unitCube,
          new Triangle3D({ x: -2, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }, { x: 0, y: 2, z: 0 }),
        ),
      ).toBe(true);
      const frustum = Frustum.fromMat4(Mat4.perspective(Math.PI / 3, 1, 1, 10));
      expect(
        Collision3D.convexMeshIntersectsFrustum(
          ConvexMesh.translate(unitCube, { x: 0, y: 0, z: -5 }),
          frustum,
        ),
      ).toBe(true);

      // Ray / segment / line clipping
      const rayHit = Collision3D.rayIntersectConvexMesh(
        new Ray3D({ x: -5, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }),
        unitCube,
      );
      expect(rayHit?.approxEquals({ x: -1, y: 0, z: 0 })).toBe(true);
      expect(
        Collision3D.rayIntersectsConvexMesh(
          new Ray3D({ x: -5, y: 2, z: 0 }, { x: 1, y: 0, z: 0 }),
          unitCube,
        ),
      ).toBe(false);

      const segHit = Collision3D.segmentIntersectConvexMesh(
        new Segment3D({ x: 0, y: -3, z: 0 }, { x: 0, y: 3, z: 0 }),
        unitCube,
      );
      expect(segHit?.approxEquals({ x: 0, y: -1, z: 0 })).toBe(true);
      // Segment fully inside returns start point
      const segInside = Collision3D.segmentIntersectConvexMesh(
        new Segment3D({ x: 0, y: 0, z: 0 }, { x: 0.5, y: 0, z: 0 }),
        unitCube,
      );
      expect(segInside?.approxEquals({ x: 0, y: 0, z: 0 })).toBe(true);

      const lineHit = Collision3D.lineIntersectConvexMesh(
        new Line3D({ x: 5, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }),
        unitCube,
      );
      expect(lineHit?.approxEquals({ x: -1, y: 0, z: 0 })).toBe(true);
    });
  });

  describe("Mesh", () => {
    // Closed concave L-shaped mesh in [0,2]x[0,2]x[0,1] with notch at (1,2)x(1,2)
    const verts = [
      new Vec3(0, 0, 0),
      new Vec3(2, 0, 0),
      new Vec3(2, 1, 0),
      new Vec3(1, 1, 0),
      new Vec3(1, 2, 0),
      new Vec3(0, 2, 0),
      new Vec3(0, 0, 1),
      new Vec3(2, 0, 1),
      new Vec3(2, 1, 1),
      new Vec3(1, 1, 1),
      new Vec3(1, 2, 1),
      new Vec3(0, 2, 1),
    ];
    const indices = [
      6, 7, 8, 6, 8, 9, 6, 9, 10, 6, 10, 11, 0, 2, 1, 0, 3, 2, 0, 4, 3, 0, 5, 4, 0, 1, 7, 0, 7, 6,
      1, 2, 8, 1, 8, 7, 2, 3, 9, 2, 9, 8, 3, 4, 10, 3, 10, 9, 4, 5, 11, 4, 11, 10, 5, 0, 6, 5, 6,
      11,
    ];
    const lMesh = Mesh.fromVertices(verts, indices);

    it("tests containment and intersections including concave notch", () => {
      expect(Collision3D.meshContainsPoint(lMesh, { x: 0.5, y: 0.5, z: 0.5 })).toBe(true);
      expect(Collision3D.meshContainsPoint(lMesh, { x: 1.5, y: 1.5, z: 0.5 })).toBe(false);

      expect(
        Collision3D.boxContainsMesh(new Box3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 2, z: 1 }), lMesh),
      ).toBe(true);

      // Sphere sitting inside the concave notch (radius 0.4 at (1.5, 1.5, 0.5)) does NOT intersect L!
      expect(
        Collision3D.meshIntersectsSphere(lMesh, new Sphere({ x: 1.5, y: 1.5, z: 0.5 }, 0.4)),
      ).toBe(false);
      // Larger sphere in the notch (radius 0.6) DOES intersect L!
      expect(
        Collision3D.meshIntersectsSphere(lMesh, new Sphere({ x: 1.5, y: 1.5, z: 0.5 }, 0.6)),
      ).toBe(true);

      // Box inside the notch does not intersect L
      expect(
        Collision3D.meshIntersectsBox(
          lMesh,
          new Box3D({ x: 1.2, y: 1.2, z: 0.2 }, { x: 1.8, y: 1.8, z: 0.8 }),
        ),
      ).toBe(false);
      // Box inside bottom arm intersects L (via containment fallback)
      expect(
        Collision3D.meshIntersectsBox(
          lMesh,
          new Box3D({ x: 0.2, y: 0.2, z: 0.2 }, { x: 0.4, y: 0.4, z: 0.4 }),
        ),
      ).toBe(true);

      // ConvexMesh in notch vs overlapping arm
      const notchCube = ConvexMesh.fromBox(
        new Box3D({ x: 1.2, y: 1.2, z: 0.2 }, { x: 1.8, y: 1.8, z: 0.8 }),
      );
      const armCube = ConvexMesh.fromBox(
        new Box3D({ x: 0.2, y: 0.2, z: 0.2 }, { x: 0.8, y: 0.8, z: 0.8 }),
      );
      expect(Collision3D.meshIntersectsConvexMesh(lMesh, notchCube)).toBe(false);
      expect(Collision3D.meshIntersectsConvexMesh(lMesh, armCube)).toBe(true);

      // Mesh vs Mesh
      const shiftedL = Mesh.translate(lMesh, { x: 1.5, y: 1.5, z: 0 });
      expect(Collision3D.meshIntersectsMesh(lMesh, shiftedL)).toBe(false);
      const overlapL = Mesh.translate(lMesh, { x: 0.5, y: 0.5, z: 0 });
      expect(Collision3D.meshIntersectsMesh(lMesh, overlapL)).toBe(true);

      // Ray / Segment / Line hits
      const rayHit = Collision3D.rayIntersectMesh(
        new Ray3D({ x: 3, y: 1.5, z: 0.5 }, { x: -1, y: 0, z: 0 }),
        lMesh,
      );
      // Passes through the empty notch and hits the inner vertical wall at x = 1
      expect(rayHit?.approxEquals({ x: 1, y: 1.5, z: 0.5 })).toBe(true);

      const segHit = Collision3D.segmentIntersectMesh(
        new Segment3D({ x: 1.5, y: 1.5, z: 0.5 }, { x: 0.5, y: 1.5, z: 0.5 }),
        lMesh,
      );
      expect(segHit?.approxEquals({ x: 1, y: 1.5, z: 0.5 })).toBe(true);

      // Segment completely inside bottom arm still returns true for segmentIntersectsMesh
      expect(
        Collision3D.segmentIntersectsMesh(
          new Segment3D({ x: 0.2, y: 0.2, z: 0.5 }, { x: 0.8, y: 0.2, z: 0.5 }),
          lMesh,
        ),
      ).toBe(true);

      const lineHit = Collision3D.lineIntersectMesh(
        new Line3D({ x: 3, y: 1.5, z: 0.5 }, { x: -1, y: 0, z: 0 }),
        lMesh,
      );
      expect(lineHit?.approxEquals({ x: 1, y: 1.5, z: 0.5 })).toBe(true);
    });
  });
});
