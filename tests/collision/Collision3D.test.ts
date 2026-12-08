import { describe, expect, it } from "vitest";

import { Collision3D } from "../../src/collision/Collision3D.js";
import { Capsule3D } from "../../src/geometry/Capsule3D.js";
import { Cone } from "../../src/geometry/Cone.js";
import { Cuboid } from "../../src/geometry/Cuboid.js";
import { Cylinder } from "../../src/geometry/Cylinder.js";
import { Frustum } from "../../src/geometry/Frustum.js";
import { Line3D } from "../../src/geometry/Line3D.js";
import { Plane } from "../../src/geometry/Plane.js";
import { Ray3D } from "../../src/geometry/Ray3D.js";
import { Sphere } from "../../src/geometry/Sphere.js";
import { Triangle3D } from "../../src/geometry/Triangle3D.js";
import { Mat4 } from "../../src/matrix/Mat4.js";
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

    it("tests sphereContainsCuboid", () => {
      const s = new Sphere({ x: 0, y: 0, z: 0 }, 7);

      // Strictly inside
      expect(
        Collision3D.sphereContainsCuboid(
          s,
          new Cuboid({ x: -2, y: -2, z: -2 }, { x: 2, y: 2, z: 2 }),
        ),
      ).toBe(true);
      // All 8 corners on surface (2^2 + 3^2 + 6^2 = 4 + 9 + 36 = 49 = 7^2)
      expect(
        Collision3D.sphereContainsCuboid(
          s,
          new Cuboid({ x: -2, y: -3, z: -6 }, { x: 2, y: 3, z: 6 }),
        ),
      ).toBe(true);
      // Off-center cuboid with farthest corner on surface
      expect(
        Collision3D.sphereContainsCuboid(s, new Cuboid({ x: 1, y: 1, z: 1 }, { x: 2, y: 3, z: 6 })),
      ).toBe(true);
      // One corner protrudes outside
      expect(
        Collision3D.sphereContainsCuboid(
          s,
          new Cuboid({ x: -2, y: -3, z: -6 }, { x: 2, y: 3, z: 6.01 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.sphereContainsCuboid(
          s,
          new Cuboid({ x: -3, y: -3, z: -6 }, { x: 2, y: 3, z: 6 }),
        ),
      ).toBe(false);
      // Zero-volume cuboid (point) inside and outside
      expect(
        Collision3D.sphereContainsCuboid(s, new Cuboid({ x: 0, y: 0, z: 7 }, { x: 0, y: 0, z: 7 })),
      ).toBe(true);
      expect(
        Collision3D.sphereContainsCuboid(
          s,
          new Cuboid({ x: 0, y: 0, z: 7.1 }, { x: 0, y: 0, z: 7.1 }),
        ),
      ).toBe(false);

      // Structural inputs
      expect(
        Collision3D.sphereContainsCuboid(
          { center: { x: 10, y: 10, z: 10 }, radius: 7 },
          { min: { x: 8, y: 7, z: 4 }, max: { x: 12, y: 13, z: 16 } },
        ),
      ).toBe(true);

      const emptySphere = new Sphere().makeEmpty();
      const emptyCuboid = new Cuboid().makeEmpty();
      expect(Collision3D.sphereContainsCuboid(emptySphere, Cuboid.UNIT)).toBe(false);
      expect(Collision3D.sphereContainsCuboid(s, emptyCuboid)).toBe(false);
    });

    it("tests cuboidContainsPoint", () => {
      const c = new Cuboid({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(Collision3D.cuboidContainsPoint(c, { x: 5, y: 5, z: 5 })).toBe(true);
      expect(Collision3D.cuboidContainsPoint(c, { x: 10, y: 10, z: 10 })).toBe(true);
      expect(Collision3D.cuboidContainsPoint(c, { x: 10.1, y: 5, z: 5 })).toBe(false);
      expect(Collision3D.cuboidContainsPoint(c, { x: 5, y: 5, z: -0.1 })).toBe(false);

      expect(
        Collision3D.cuboidContainsPoint(
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
          { x: 2, y: 2, z: 2 },
        ),
      ).toBe(true);

      const empty = new Cuboid().makeEmpty();
      expect(Collision3D.cuboidContainsPoint(empty, { x: 0, y: 0, z: 0 })).toBe(false);
    });

    it("tests cuboidContainsCuboid", () => {
      const c = new Cuboid({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(
        Collision3D.cuboidContainsCuboid(c, new Cuboid({ x: 1, y: 1, z: 1 }, { x: 9, y: 9, z: 9 })),
      ).toBe(true);
      expect(
        Collision3D.cuboidContainsCuboid(
          c,
          new Cuboid({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.cuboidContainsCuboid(
          c,
          new Cuboid({ x: -1, y: 0, z: 0 }, { x: 5, y: 5, z: 5 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.cuboidContainsCuboid(
          c,
          new Cuboid({ x: 0, y: 0, z: 0 }, { x: 5, y: 5, z: 10.1 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.cuboidContainsCuboid(
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
          { min: { x: 1, y: 1, z: 1 }, max: { x: 3, y: 3, z: 3 } },
        ),
      ).toBe(true);

      const empty = new Cuboid().makeEmpty();
      expect(Collision3D.cuboidContainsCuboid(empty, c)).toBe(false);
      expect(Collision3D.cuboidContainsCuboid(c, empty)).toBe(false);
    });

    it("tests cuboidContainsSphere", () => {
      const c = new Cuboid({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(Collision3D.cuboidContainsSphere(c, new Sphere({ x: 5, y: 5, z: 5 }, 5))).toBe(true);
      expect(Collision3D.cuboidContainsSphere(c, new Sphere({ x: 5, y: 5, z: 5 }, 5.1))).toBe(
        false,
      );
      expect(Collision3D.cuboidContainsSphere(c, new Sphere({ x: 5, y: 5, z: 6 }, 5))).toBe(false);
      expect(
        Collision3D.cuboidContainsSphere(
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
          { center: { x: 2, y: 2, z: 2 }, radius: 2 },
        ),
      ).toBe(true);

      const emptyCuboid = new Cuboid().makeEmpty();
      const emptySphere = new Sphere().makeEmpty();
      expect(Collision3D.cuboidContainsSphere(emptyCuboid, Sphere.UNIT)).toBe(false);
      expect(Collision3D.cuboidContainsSphere(c, emptySphere)).toBe(false);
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

    it("tests sphereIntersectsCuboid", () => {
      const c = new Cuboid({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(Collision3D.sphereIntersectsCuboid(new Sphere({ x: 13, y: 5, z: 5 }, 3), c)).toBe(
        true,
      ); // tangent on +X face
      expect(Collision3D.sphereIntersectsCuboid(new Sphere({ x: 13, y: 5, z: 5 }, 2.9), c)).toBe(
        false,
      );
      expect(Collision3D.sphereIntersectsCuboid(new Sphere({ x: 12, y: 13, z: 16 }, 7), c)).toBe(
        true,
      ); // tangent at corner (10,10,10) (2^2 + 3^2 + 6^2 = 7^2)
      expect(Collision3D.sphereIntersectsCuboid(new Sphere({ x: 12, y: 13, z: 16 }, 6.9), c)).toBe(
        false,
      );
      expect(
        Collision3D.sphereIntersectsCuboid(
          { center: { x: 5, y: 2, z: 2 }, radius: 1 },
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
        ),
      ).toBe(true);

      const emptyCuboid = new Cuboid().makeEmpty();
      const emptySphere = new Sphere().makeEmpty();
      expect(Collision3D.sphereIntersectsCuboid(Sphere.UNIT, emptyCuboid)).toBe(false);
      expect(Collision3D.sphereIntersectsCuboid(emptySphere, c)).toBe(false);
    });

    it("tests cuboidIntersectsCuboid", () => {
      const c = new Cuboid({ x: 0, y: 0, z: 0 }, { x: 10, y: 10, z: 10 });

      expect(
        Collision3D.cuboidIntersectsCuboid(
          c,
          new Cuboid({ x: 10, y: 10, z: 10 }, { x: 12, y: 12, z: 12 }),
        ),
      ).toBe(true); // touching at corner
      expect(
        Collision3D.cuboidIntersectsCuboid(
          c,
          new Cuboid({ x: 10.1, y: 0, z: 0 }, { x: 12, y: 10, z: 10 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.cuboidIntersectsCuboid(
          c,
          new Cuboid({ x: 0, y: 0, z: 10.1 }, { x: 10, y: 10, z: 12 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.cuboidIntersectsCuboid(
          { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 4, z: 4 } },
          { min: { x: 2, y: 2, z: 2 }, max: { x: 6, y: 6, z: 6 } },
        ),
      ).toBe(true);

      const empty = new Cuboid().makeEmpty();
      expect(Collision3D.cuboidIntersectsCuboid(empty, c)).toBe(false);
      expect(Collision3D.cuboidIntersectsCuboid(c, empty)).toBe(false);
    });

    it("tests cylinder, line, and triangle containment", () => {
      const s = new Sphere({ x: 0, y: 0, z: 0 }, 5);
      const c = new Cuboid({ x: -5, y: -5, z: -5 }, { x: 5, y: 5, z: 5 });
      const cyl = new Cylinder({ x: 0, y: 0, z: 0 }, 4, 8);

      // Sphere contains cylinder (r=3, hh=4 -> 3^2 + 4^2 = 25 = 5^2)
      expect(Collision3D.sphereContainsCylinder(s, new Cylinder({ x: 0, y: 0, z: 0 }, 3, 8))).toBe(
        true,
      );
      expect(
        Collision3D.sphereContainsCylinder(s, new Cylinder({ x: 0, y: 0, z: 0 }, 3.1, 8)),
      ).toBe(false);

      expect(Collision3D.cuboidContainsCylinder(c, new Cylinder({ x: 0, y: 0, z: 0 }, 5, 10))).toBe(
        true,
      );
      expect(
        Collision3D.cuboidContainsCylinder(c, new Cylinder({ x: 0, y: 0, z: 0 }, 5.1, 10)),
      ).toBe(false);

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
        Collision3D.cylinderContainsCuboid(
          cyl,
          new Cuboid({ x: -2, y: -4, z: -2 }, { x: 2, y: 4, z: 2 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.cylinderContainsLine(
          cyl,
          new Line3D({ x: -2, y: -2, z: 0 }, { x: 2, y: 2, z: 0 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.cylinderContainsTriangle(
          cyl,
          new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }, { x: 0, y: 2, z: 0 }),
        ),
      ).toBe(true);

      expect(
        Collision3D.sphereContainsLine(s, new Line3D({ x: -3, y: 0, z: 0 }, { x: 0, y: 4, z: 0 })),
      ).toBe(true);
      expect(
        Collision3D.cuboidContainsTriangle(
          c,
          new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 5, y: 0, z: 0 }, { x: 0, y: 5, z: 0 }),
        ),
      ).toBe(true);
    });

    it("tests cylinder, plane, line, triangle, and ray intersections and hit points", () => {
      const s = new Sphere({ x: 0, y: 0, z: -5 }, 2);
      const c = new Cuboid({ x: -2, y: -2, z: -7 }, { x: 2, y: 2, z: -3 });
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
      expect(Collision3D.cylinderIntersectsCuboid(cyl, c)).toBe(true);

      // Plane intersections
      expect(Collision3D.planeIntersectsSphere(plane, s)).toBe(true);
      expect(Collision3D.planeIntersectsSphere(plane, new Sphere({ x: 0, y: 0, z: 0 }, 2))).toBe(
        false,
      );
      expect(Collision3D.planeIntersectsCuboid(plane, c)).toBe(true);
      expect(Collision3D.planeIntersectsCylinder(plane, cyl)).toBe(true);
      expect(
        Collision3D.planeIntersectsLine(
          plane,
          new Line3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -10 }),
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
      expect(Collision3D.triangleIntersectsCuboid(tri, c)).toBe(true);
      expect(
        Collision3D.triangleIntersectsCuboid(
          tri,
          new Cuboid({ x: 10, y: 10, z: 10 }, { x: 12, y: 12, z: 12 }),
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

      expect(Collision3D.rayIntersectsCuboid(ray, c)).toBe(true);
      expect(Collision3D.rayIntersectCuboid(ray, c)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(
        true,
      );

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
      const seg = new Line3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: -10 });
      expect(Collision3D.lineIntersectsSphere(seg, s)).toBe(true);
      expect(Collision3D.lineIntersectSphere(seg, s)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(
        true,
      );
      expect(Collision3D.lineIntersectsCuboid(seg, c)).toBe(true);
      expect(Collision3D.lineIntersectCuboid(seg, c)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(
        true,
      );
      expect(Collision3D.lineIntersectsCylinder(seg, cyl)).toBe(true);
      expect(Collision3D.lineIntersectCylinder(seg, cyl)?.approxEquals({ x: 0, y: 0, z: -3 })).toBe(
        true,
      );
      expect(Collision3D.lineIntersectPlane(seg, plane)?.approxEquals({ x: 0, y: 0, z: -5 })).toBe(
        true,
      );
      expect(Collision3D.lineIntersectsTriangle(seg, tri)).toBe(true);
      expect(Collision3D.lineIntersectTriangle(seg, tri)?.approxEquals({ x: 0, y: 0, z: -5 })).toBe(
        true,
      );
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
        Collision3D.cuboidContainsCapsule(
          new Cuboid({ x: -2, y: -4, z: -2 }, { x: 2, y: 4, z: 2 }),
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
        Collision3D.capsuleIntersectsLine(
          cap,
          new Line3D({ x: 0.5, y: -5, z: 0 }, { x: 0.5, y: 5, z: 0 }),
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
        Collision3D.frustumContainsCuboid(
          frustum,
          new Cuboid({ x: -1, y: -1, z: -6 }, { x: 1, y: 1, z: -4 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.frustumIntersectsCuboid(
          frustum,
          new Cuboid({ x: -1, y: -1, z: -2 }, { x: 1, y: 1, z: 2 }),
        ),
      ).toBe(true);
      expect(
        Collision3D.frustumIntersectsCuboid(
          frustum,
          new Cuboid({ x: 20, y: 20, z: -5 }, { x: 25, y: 25, z: -3 }),
        ),
      ).toBe(false);
      expect(
        Collision3D.frustumIntersectsCapsule(
          frustum,
          new Capsule3D({ x: 0, y: -1, z: -5 }, { x: 0, y: 1, z: -5 }, 0.5),
        ),
      ).toBe(true);
    });
  });
});
