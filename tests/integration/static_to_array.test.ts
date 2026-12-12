import { describe, expect, it } from "vitest";
import { Bezier2D } from "../../src/curves/Bezier2D.js";
import { Bezier3D } from "../../src/curves/Bezier3D.js";
import { CatmullRom2D } from "../../src/curves/CatmullRom2D.js";
import { CatmullRom3D } from "../../src/curves/CatmullRom3D.js";
import { Polyline2D } from "../../src/curves/Polyline2D.js";
import { Polyline3D } from "../../src/curves/Polyline3D.js";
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
import { AABB3D } from "../../src/geometry/3d/AABB3D.js";
import { Capsule3D } from "../../src/geometry/3d/Capsule3D.js";
import { Cone } from "../../src/geometry/3d/Cone.js";
import { ConvexMesh } from "../../src/geometry/3d/ConvexMesh.js";
import { Cylinder } from "../../src/geometry/3d/Cylinder.js";
import { Frustum } from "../../src/geometry/3d/Frustum.js";
import { Line3D } from "../../src/geometry/3d/Line3D.js";
import { OBB3D } from "../../src/geometry/3d/OBB3D.js";
import { OrientedCapsule3D } from "../../src/geometry/3d/OrientedCapsule3D.js";
import { OrientedCylinder } from "../../src/geometry/3d/OrientedCylinder.js";
import { Plane } from "../../src/geometry/3d/Plane.js";
import { Ray3D } from "../../src/geometry/3d/Ray3D.js";
import { Segment3D } from "../../src/geometry/3d/Segment3D.js";
import { Sphere } from "../../src/geometry/3d/Sphere.js";
import { Triangle3D } from "../../src/geometry/3d/Triangle3D.js";
import { TriangleMesh } from "../../src/geometry/3d/TriangleMesh.js";
import { Mat2 } from "../../src/linear/Mat2.js";
import { Mat3 } from "../../src/linear/Mat3.js";
import { Mat4 } from "../../src/linear/Mat4.js";
import { Quat } from "../../src/linear/Quat.js";
import { Vec2 } from "../../src/linear/Vec2.js";
import { Vec3 } from "../../src/linear/Vec3.js";
import { Vec4 } from "../../src/linear/Vec4.js";
import { Transform2D } from "../../src/transform/Transform2D.js";
import { Transform3D } from "../../src/transform/Transform3D.js";
import type { MutableArrayLike } from "../../src/core/types.js";

interface StaticToArrayCase<T> {
  name: string;
  instance: T & { toArray(): number[] };
  staticToArray: {
    (value: T): number[];
    <A extends MutableArrayLike<number>>(value: T, out: A, offset?: number): A;
  };
}

describe("Static zero-allocation toArray() helpers", () => {
  const cases: StaticToArrayCase<any>[] = [
    // Linear
    { name: "Vec2", instance: new Vec2(1, 2), staticToArray: Vec2.toArray },
    { name: "Vec3", instance: new Vec3(1, 2, 3), staticToArray: Vec3.toArray },
    { name: "Vec4", instance: new Vec4(1, 2, 3, 4), staticToArray: Vec4.toArray },
    { name: "Quat", instance: new Quat(0.1, 0.2, 0.3, 0.9), staticToArray: Quat.toArray },
    { name: "Mat2", instance: new Mat2(1, 2, 3, 4), staticToArray: Mat2.toArray },
    { name: "Mat3", instance: new Mat3(1, 2, 3, 4, 5, 6, 7, 8, 9), staticToArray: Mat3.toArray },
    {
      name: "Mat4",
      instance: new Mat4(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16),
      staticToArray: Mat4.toArray,
    },

    // Transform
    {
      name: "Transform2D",
      instance: new Transform2D(new Vec2(1, 2), 0.5, new Vec2(3, 4)),
      staticToArray: Transform2D.toArray,
    },
    {
      name: "Transform3D",
      instance: new Transform3D(new Vec3(1, 2, 3), new Quat(0, 0, 0, 1), new Vec3(4, 5, 6)),
      staticToArray: Transform3D.toArray,
    },

    // Curves
    {
      name: "Bezier2D",
      instance: new Bezier2D(new Vec2(0, 1), new Vec2(2, 3), new Vec2(4, 5), new Vec2(6, 7)),
      staticToArray: Bezier2D.toArray,
    },
    {
      name: "Bezier3D",
      instance: new Bezier3D(
        new Vec3(0, 1, 2),
        new Vec3(3, 4, 5),
        new Vec3(6, 7, 8),
        new Vec3(9, 10, 11),
      ),
      staticToArray: Bezier3D.toArray,
    },
    {
      name: "CatmullRom2D",
      instance: new CatmullRom2D([new Vec2(1, 2), new Vec2(3, 4), new Vec2(5, 6)]),
      staticToArray: CatmullRom2D.toArray,
    },
    {
      name: "CatmullRom3D",
      instance: new CatmullRom3D([new Vec3(1, 2, 3), new Vec3(4, 5, 6)]),
      staticToArray: CatmullRom3D.toArray,
    },
    {
      name: "Polyline2D",
      instance: new Polyline2D([new Vec2(1, 2), new Vec2(3, 4), new Vec2(5, 6)]),
      staticToArray: Polyline2D.toArray,
    },
    {
      name: "Polyline3D",
      instance: new Polyline3D([new Vec3(1, 2, 3), new Vec3(4, 5, 6)]),
      staticToArray: Polyline3D.toArray,
    },

    // 2D Geometry
    {
      name: "AABB2D",
      instance: new AABB2D(new Vec2(-1, -2), new Vec2(3, 4)),
      staticToArray: AABB2D.toArray,
    },
    {
      name: "Capsule2D",
      instance: new Capsule2D(new Vec2(1, 2), new Vec2(3, 4), 0.5),
      staticToArray: Capsule2D.toArray,
    },
    { name: "Circle", instance: new Circle(new Vec2(1, 2), 3), staticToArray: Circle.toArray },
    {
      name: "Ellipse",
      instance: new Ellipse(new Vec2(1, 2), 3, 4, 0.5),
      staticToArray: Ellipse.toArray,
    },
    {
      name: "Line2D",
      instance: new Line2D(new Vec2(1, 2), new Vec2(0, 1)),
      staticToArray: Line2D.toArray,
    },
    {
      name: "OBB2D",
      instance: new OBB2D(new Vec2(1, 2), new Vec2(3, 4), 0.5),
      staticToArray: OBB2D.toArray,
    },
    {
      name: "OrientedCapsule2D",
      instance: new OrientedCapsule2D(new Vec2(1, 2), 3, 0.5, 0.25),
      staticToArray: OrientedCapsule2D.toArray,
    },
    {
      name: "Polygon",
      instance: new Polygon([new Vec2(0, 0), new Vec2(2, 0), new Vec2(1, 2)]),
      staticToArray: Polygon.toArray,
    },
    {
      name: "Ray2D",
      instance: new Ray2D(new Vec2(1, 2), new Vec2(1, 0)),
      staticToArray: Ray2D.toArray,
    },
    {
      name: "Segment2D",
      instance: new Segment2D(new Vec2(1, 2), new Vec2(3, 4)),
      staticToArray: Segment2D.toArray,
    },
    {
      name: "Triangle2D",
      instance: new Triangle2D(new Vec2(0, 0), new Vec2(2, 0), new Vec2(1, 2)),
      staticToArray: Triangle2D.toArray,
    },

    // 3D Geometry
    {
      name: "AABB3D",
      instance: new AABB3D(new Vec3(-1, -2, -3), new Vec3(4, 5, 6)),
      staticToArray: AABB3D.toArray,
    },
    {
      name: "Capsule3D",
      instance: new Capsule3D(new Vec3(1, 2, 3), new Vec3(4, 5, 6), 0.5),
      staticToArray: Capsule3D.toArray,
    },
    {
      name: "Cone",
      instance: new Cone(new Vec3(1, 2, 3), new Vec3(0, -1, 0), 5, 2),
      staticToArray: Cone.toArray,
    },
    {
      name: "ConvexMesh",
      instance: ConvexMesh.fromAABB(new AABB3D(new Vec3(-1, -1, -1), new Vec3(1, 1, 1))),
      staticToArray: ConvexMesh.toArray,
    },
    {
      name: "Cylinder",
      instance: new Cylinder(new Vec3(1, 2, 3), 2, 5),
      staticToArray: Cylinder.toArray,
    },
    {
      name: "Frustum",
      instance: Frustum.fromMat4(Mat4.perspective(Math.PI / 3, 16 / 9, 0.1, 100)),
      staticToArray: Frustum.toArray,
    },
    {
      name: "Line3D",
      instance: new Line3D(new Vec3(1, 2, 3), new Vec3(0, 1, 0)),
      staticToArray: Line3D.toArray,
    },
    {
      name: "OBB3D",
      instance: new OBB3D(new Vec3(1, 2, 3), new Vec3(4, 5, 6), new Quat(0, 0, 0, 1)),
      staticToArray: OBB3D.toArray,
    },
    {
      name: "OrientedCapsule3D",
      instance: new OrientedCapsule3D(new Vec3(1, 2, 3), 4, 0.5, new Quat(0, 0, 0, 1)),
      staticToArray: OrientedCapsule3D.toArray,
    },
    {
      name: "OrientedCylinder",
      instance: new OrientedCylinder(new Vec3(1, 2, 3), 2, 5, new Quat(0, 0, 0, 1)),
      staticToArray: OrientedCylinder.toArray,
    },
    {
      name: "Plane",
      instance: new Plane(new Vec3(0, 1, 0), -5),
      staticToArray: Plane.toArray,
    },
    {
      name: "Ray3D",
      instance: new Ray3D(new Vec3(1, 2, 3), new Vec3(0, 0, -1)),
      staticToArray: Ray3D.toArray,
    },
    {
      name: "Segment3D",
      instance: new Segment3D(new Vec3(1, 2, 3), new Vec3(4, 5, 6)),
      staticToArray: Segment3D.toArray,
    },
    {
      name: "Sphere",
      instance: new Sphere(new Vec3(1, 2, 3), 4),
      staticToArray: Sphere.toArray,
    },
    {
      name: "Triangle3D",
      instance: new Triangle3D(new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(0, 1, 0)),
      staticToArray: Triangle3D.toArray,
    },
    {
      name: "TriangleMesh",
      instance: TriangleMesh.fromAABB(new AABB3D(new Vec3(-1, -1, -1), new Vec3(1, 1, 1))),
      staticToArray: TriangleMesh.toArray,
    },
  ];

  it("matches instance toArray() and writes zero-alloc into TypedArray with offset for all 42 classes", () => {
    expect(cases).toHaveLength(42);

    for (const { instance, staticToArray } of cases) {
      const expected = instance.toArray();

      // Default allocation path
      expect(staticToArray(instance)).toEqual(expected);

      // Zero-allocation TypedArray path with offset and sentinel guards
      const offset = 3;
      const buf = new Float64Array(expected.length + offset + 2).fill(-999);
      const returned = staticToArray(instance, buf, offset);

      expect(returned).toBe(buf);
      for (let i = 0; i < offset; i++) {
        expect(buf[i]).toBe(-999);
      }
      for (let i = 0; i < expected.length; i++) {
        expect(buf[offset + i]).toBe(expected[i]);
      }
      expect(buf[offset + expected.length]).toBe(-999);
      expect(buf[offset + expected.length + 1]).toBe(-999);
    }
  });

  it("works on plain structural Readonly* objects without class instances", () => {
    const out4 = new Float32Array(4);
    expect(Mat2.toArray({ m00: 1, m10: 2, m01: 3, m11: 4 }, out4)).toBe(out4);
    expect(Array.from(out4)).toEqual([1, 2, 3, 4]);

    const out16 = new Float32Array(16);
    const plainMat4 = {
      m00: 1,
      m10: 2,
      m20: 3,
      m30: 4,
      m01: 5,
      m11: 6,
      m21: 7,
      m31: 8,
      m02: 9,
      m12: 10,
      m22: 11,
      m32: 12,
      m03: 13,
      m13: 14,
      m23: 15,
      m33: 16,
    };
    expect(Mat4.toArray(plainMat4, out16)).toBe(out16);
    expect(Array.from(out16)).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]);

    const out3 = new Float32Array(3);
    expect(Vec3.toArray({ x: 7, y: 8, z: 9 }, out3)).toBe(out3);
    expect(Array.from(out3)).toEqual([7, 8, 9]);

    const out24 = new Float32Array(24);
    const p = { normal: { x: 0, y: 1, z: 0 }, constant: -2 };
    const plainFrustum = { left: p, right: p, bottom: p, top: p, near: p, far: p };
    expect(Frustum.toArray(plainFrustum, out24)).toBe(out24);
    expect(Array.from(out24.slice(0, 4))).toEqual([0, 1, 0, -2]);
    expect(Array.from(out24.slice(20, 24))).toEqual([0, 1, 0, -2]);
  });
});
