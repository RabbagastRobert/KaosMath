import { describe, expect, it } from "vitest";
import {
  AABB2D,
  Capsule2D,
  Circle,
  Ellipse,
  OBB2D,
  Polygon,
  Triangle2D,
} from "../../src/geometry/2d/index.js";
import {
  AABB3D,
  Capsule3D,
  Cone,
  ConvexMesh,
  Cylinder,
  OBB3D,
  Sphere,
  Triangle3D,
} from "../../src/geometry/3d/index.js";
import { Intersect2D, Intersect3D, Quat, Vec2, Vec3 } from "../../src/index.js";

const customCircleSupport2D: Intersect2D.SupportFn2D = (dir, out) => {
  const len = Math.hypot(dir.x, dir.y);
  if (len === 0) return out.set(10, 0);
  return out.set(10 + (dir.x / len) * 2, (dir.y / len) * 2);
};

const shiftedBoxSupport3D: Intersect3D.SupportFn3D = (dir, out) =>
  out.set(dir.x >= 0 ? 6 : 4, dir.y >= 0 ? 1 : -1, dir.z >= 0 ? 1 : -1);

describe("Public GJK (2D & 3D)", () => {
  describe("Intersect2D GJK", () => {
    it("tests overlap and distance for Supportable2D shapes directly", () => {
      const c1 = new Circle(new Vec2(0, 0), 1);
      const c2 = new Circle(new Vec2(5, 0), 1);
      expect(Intersect2D.gjkIntersects2D(c1, c2)).toBe(false);

      const res = Intersect2D.gjkDistance2D(c1, c2);
      expect(res.intersecting).toBe(false);
      expect(res.distance).toBeCloseTo(3, 6);
      expect(res.pointA.x).toBeCloseTo(1, 6);
      expect(res.pointA.y).toBeCloseTo(0, 6);
      expect(res.pointB.x).toBeCloseTo(4, 6);
      expect(res.pointB.y).toBeCloseTo(0, 6);
      expect(res.normal.x).toBeCloseTo(1, 6);
      expect(res.normal.y).toBeCloseTo(0, 6);

      // Overlapping circles
      const c3 = new Circle(new Vec2(1.5, 0), 1);
      expect(Intersect2D.gjkIntersects2D(c1, c3)).toBe(true);
      const out = new Intersect2D.GjkDistanceResult2D();
      expect(Intersect2D.gjkDistance2D(c1, c3, out)).toBe(out);
      expect(out.intersecting).toBe(true);
      expect(out.distance).toBe(0);
    });

    it("handles rotated OBB2D, Ellipse, Capsule2D, Triangle2D, and Polygon", () => {
      const box = new AABB2D(new Vec2(0, 0), new Vec2(2, 2));
      const obb = new OBB2D(new Vec2(5, 1), new Vec2(1, 1), Math.PI / 4);
      const dist = Intersect2D.gjkDistance2D(box, obb);
      // Closest corner of 45deg-rotated unit half-extent OBB is at x = 5 - sqrt(2)
      const expected = 5 - Math.SQRT2 - 2;
      expect(dist.intersecting).toBe(false);
      expect(dist.distance).toBeCloseTo(expected, 6);
      expect(dist.pointA.x).toBeCloseTo(2, 6);
      expect(dist.pointB.x).toBeCloseTo(5 - Math.SQRT2, 6);

      const ellipse = new Ellipse(new Vec2(0, 0), 2, 1, 0);
      const cap = new Capsule2D(new Vec2(0, 3), new Vec2(0, 5), 0.5);
      expect(Intersect2D.gjkIntersects2D(ellipse, cap)).toBe(false);
      const eDist = Intersect2D.gjkDistance2D(ellipse, cap);
      expect(eDist.distance).toBeCloseTo(1.5, 5);
      expect(eDist.normal.x).toBeCloseTo(0, 5);
      expect(eDist.normal.y).toBeCloseTo(1, 5);

      const tri = new Triangle2D(new Vec2(0, 0), new Vec2(2, 0), new Vec2(1, 2));
      const poly = Polygon.fromRegular(new Vec2(1, 1), 1, 4);
      expect(Intersect2D.gjkIntersects2D(tri, poly)).toBe(true);
    });

    it("supports custom SupportFn2D callbacks and empty shapes", () => {
      const a = new Circle(new Vec2(0, 0), 1);
      const res = Intersect2D.gjkDistance2D(a, customCircleSupport2D);
      expect(res.intersecting).toBe(false);
      expect(res.distance).toBeCloseTo(7, 6);

      const empty = new Circle(new Vec2(0, 0), -1);
      expect(Intersect2D.gjkIntersects2D(empty, a)).toBe(false);
      expect(Number.isNaN(Intersect2D.gjkDistance2D(empty, a).distance)).toBe(true);
    });

    it("supports GjkDistanceResult2D copy, clone, and reset", () => {
      const r = Intersect2D.gjkDistance2D(
        new Circle(new Vec2(0, 0), 1),
        new Circle(new Vec2(4, 0), 1),
      );
      const c = r.clone();
      expect(c.distance).toBeCloseTo(2, 6);
      expect(c.pointA.equals(r.pointA)).toBe(true);
      c.reset();
      expect(c.distance).toBe(0);
      expect(c.intersecting).toBe(false);
      expect(c.pointA).toEqual({ x: 0, y: 0 });
    });
  });

  describe("Intersect3D GJK", () => {
    it("tests overlap and distance for Supportable3D shapes directly", () => {
      const s1 = new Sphere(new Vec3(0, 0, 0), 1);
      const s2 = new Sphere(new Vec3(0, 6, 0), 1.5);
      expect(Intersect3D.gjkIntersects3D(s1, s2)).toBe(false);

      const res = Intersect3D.gjkDistance3D(s1, s2);
      expect(res.intersecting).toBe(false);
      expect(res.distance).toBeCloseTo(3.5, 6);
      expect(res.pointA.x).toBeCloseTo(0, 6);
      expect(res.pointA.y).toBeCloseTo(1, 6);
      expect(res.pointB.y).toBeCloseTo(4.5, 6);
      expect(res.normal.y).toBeCloseTo(1, 6);

      const s3 = new Sphere(new Vec3(0, 2, 0), 1.5);
      expect(Intersect3D.gjkIntersects3D(s1, s3)).toBe(true);
      const out = new Intersect3D.GjkDistanceResult3D();
      expect(Intersect3D.gjkDistance3D(s1, s3, out)).toBe(out);
      expect(out.intersecting).toBe(true);
      expect(out.distance).toBe(0);
    });

    it("handles AABB3D, OBB3D, Capsule3D, Cylinder, Cone, Triangle3D, and ConvexMesh", () => {
      const box = new AABB3D(new Vec3(-1, -1, -1), new Vec3(1, 1, 1));
      const cyl = new Cylinder(new Vec3(4, 0, 0), 1, 2);
      const d1 = Intersect3D.gjkDistance3D(box, cyl);
      expect(d1.intersecting).toBe(false);
      expect(d1.distance).toBeCloseTo(2, 6);
      expect(d1.normal.x).toBeCloseTo(1, 6);

      const obb = new OBB3D(
        new Vec3(0, 4, 0),
        new Vec3(1, 1, 1),
        Quat.fromAxisAngle(Vec3.UNIT_Z, Math.PI / 4),
      );
      const cap = new Capsule3D(new Vec3(0, 0, 0), new Vec3(0, 1, 0), 0.5);
      const d2 = Intersect3D.gjkDistance3D(cap, obb);
      // Lowest point of rotated OBB is y = 4 - sqrt(2), highest point of capsule is y = 1.5
      expect(d2.intersecting).toBe(false);
      expect(d2.distance).toBeCloseTo(4 - Math.SQRT2 - 1.5, 5);

      const cone = new Cone(new Vec3(0, 2, 0), new Vec3(0, -1, 0), 2, 1);
      const tri = new Triangle3D(new Vec3(-1, 0.5, -1), new Vec3(1, 0.5, -1), new Vec3(0, 0.5, 1));
      expect(Intersect3D.gjkIntersects3D(cone, tri)).toBe(true);

      const hull = ConvexMesh.fromAABB(box);
      const farSphere = new Sphere(new Vec3(5, 0, 0), 1);
      const d3 = Intersect3D.gjkDistance3D(hull, farSphere);
      expect(d3.intersecting).toBe(false);
      expect(d3.distance).toBeCloseTo(3, 6);
    });

    it("supports custom SupportFn3D callbacks and empty shapes", () => {
      const a = new Sphere(new Vec3(0, 0, 0), 1);
      const res = Intersect3D.gjkDistance3D(a, shiftedBoxSupport3D);
      expect(res.intersecting).toBe(false);
      expect(res.distance).toBeCloseTo(3, 6);
      expect(res.pointA.x).toBeCloseTo(1, 6);
      expect(res.pointB.x).toBeCloseTo(4, 6);

      const empty = new Sphere(new Vec3(0, 0, 0), -1);
      expect(Intersect3D.gjkIntersects3D(empty, a)).toBe(false);
      expect(Number.isNaN(Intersect3D.gjkDistance3D(empty, a).distance)).toBe(true);
    });
  });
});
