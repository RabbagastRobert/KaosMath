import { describe, expect, it } from "vitest";
import {
  AABB2D,
  Capsule2D,
  Circle,
  Ellipse,
  Line2D,
  OBB2D,
  OrientedCapsule2D,
  Polygon,
  Ray2D,
  Segment2D,
  Triangle2D,
} from "../../src/geometry/2d/index.js";
import { Bezier2D, Intersect2D, Vec2 } from "../../src/index.js";

describe("Intersect2D RayHit2D raycast* and segmentcast*", () => {
  it("computes t, point, normal, frontFace, and inside-solid t=0 hits for solids", () => {
    const ray = new Ray2D(new Vec2(-5, 0), new Vec2(1, 0));
    const hit = new Intersect2D.RayHit2D();

    // Circle
    const circle = new Circle(new Vec2(0, 0), 2);
    expect(Intersect2D.raycastCircle(ray, circle, hit)).toBe(hit);
    expect(hit.t).toBeCloseTo(3, 6);
    expect(hit.point.x).toBeCloseTo(-2, 6);
    expect(hit.normal.x).toBeCloseTo(-1, 6);
    expect(hit.normal.y).toBeCloseTo(0, 6);
    expect(hit.frontFace).toBe(true);

    // Inside-solid t = 0: frontFace = false, normal = -normalize(dir)
    const insideRay = new Ray2D(new Vec2(0, 0), new Vec2(2, 0));
    Intersect2D.raycastCircle(insideRay, circle, hit);
    expect(hit.t).toBe(0);
    expect(hit.frontFace).toBe(false);
    expect(hit.normal.x).toBeCloseTo(-1, 6);
    expect(hit.normal.y).toBeCloseTo(0, 6);

    // AABB
    const box = new AABB2D(new Vec2(-1, -1), new Vec2(1, 1));
    Intersect2D.raycastAABB(ray, box, hit);
    expect(hit.t).toBeCloseTo(4, 6);
    expect(hit.normal).toEqual({ x: -1, y: 0 });
    expect(hit.frontFace).toBe(true);

    // Rotated OBB (45 degrees)
    const obb = new OBB2D(new Vec2(0, 0), new Vec2(1, 1), Math.PI / 4);
    Intersect2D.raycastOBB(new Ray2D(new Vec2(-5, 0.2), new Vec2(1, 0)), obb, hit);
    expect(hit.frontFace).toBe(true);
    expect(hit.normal.x).toBeCloseTo(-Math.SQRT1_2, 5);
    expect(hit.normal.y).toBeCloseTo(Math.SQRT1_2, 5);

    // Capsule & OrientedCapsule
    const cap = new Capsule2D(new Vec2(0, -1), new Vec2(0, 1), 1);
    Intersect2D.raycastCapsule(ray, cap, hit);
    expect(hit.t).toBeCloseTo(4, 6);
    expect(hit.normal.x).toBeCloseTo(-1, 6);

    const ocap = new OrientedCapsule2D(new Vec2(0, 0), 1, 1, 0);
    Intersect2D.raycastOrientedCapsule(ray, ocap, hit);
    expect(hit.t).toBeCloseTo(4, 6);
    expect(hit.normal.x).toBeCloseTo(-1, 6);

    // Ellipse
    const ell = new Ellipse(new Vec2(0, 0), 2, 1, 0);
    Intersect2D.raycastEllipse(ray, ell, hit);
    expect(hit.t).toBeCloseTo(3, 6);
    expect(hit.point.x).toBeCloseTo(-2, 6);
    expect(hit.normal.x).toBeCloseTo(-1, 6);
  });

  it("computes edgeIndex and normals for Triangle2D, Polygon, Segment2D, Line2D, and Bezier2D", () => {
    const ray = new Ray2D(new Vec2(-5, 0), new Vec2(1, 0));
    const tri = new Triangle2D(new Vec2(-1, -1), new Vec2(1, 0), new Vec2(-1, 1));
    const hit = Intersect2D.raycastTriangle(ray, tri)!;
    expect(hit.t).toBeCloseTo(4, 6);
    expect(hit.edgeIndex).toBe(2);
    expect(hit.normal.x).toBeCloseTo(-1, 6);

    const poly = Polygon.fromAABB(new AABB2D(new Vec2(-1, -1), new Vec2(1, 1)));
    const pHit = Intersect2D.raycastPolygon(ray, poly)!;
    expect(pHit.t).toBeCloseTo(4, 6);
    expect(pHit.edgeIndex).toBeGreaterThanOrEqual(0);
    expect(pHit.normal.x).toBeCloseTo(-1, 6);

    const sHit = Intersect2D.raycastSegment(ray, new Segment2D(new Vec2(0, -2), new Vec2(0, 2)))!;
    expect(sHit.t).toBeCloseTo(5, 6);
    expect(sHit.normal.x).toBeCloseTo(-1, 6);

    const lHit = Intersect2D.raycastLine(ray, new Line2D(new Vec2(0, 0), new Vec2(0, 1)))!;
    expect(lHit.t).toBeCloseTo(5, 6);
    expect(lHit.normal.x).toBeCloseTo(-1, 6);

    const bez = new Bezier2D(new Vec2(0, -2), new Vec2(0, -1), new Vec2(0, 1), new Vec2(0, 2));
    const bHit = Intersect2D.raycastBezier(ray, bez)!;
    expect(bHit.t).toBeCloseTo(5, 5);
    expect(bHit.normal.x).toBeCloseTo(-1, 5);
  });

  it("supports segmentcast* with normalized t in [0, 1] and miss rejection", () => {
    const seg = new Segment2D(new Vec2(-4, 0), new Vec2(4, 0));
    const shortSeg = new Segment2D(new Vec2(-4, 0), new Vec2(-3, 0));

    const circle = new Circle(new Vec2(0, 0), 2);
    const hit = Intersect2D.segmentcastCircle(seg, circle)!;
    // Distance 2 out of total length 8 => t = 0.25
    expect(hit.t).toBeCloseTo(0.25, 6);
    expect(hit.point.x).toBeCloseTo(-2, 6);
    expect(hit.normal.x).toBeCloseTo(-1, 6);
    expect(Intersect2D.segmentcastCircle(shortSeg, circle)).toBeNull();

    const box = new AABB2D(new Vec2(-2, -2), new Vec2(2, 2));
    expect(Intersect2D.segmentcastAABB(seg, box)!.t).toBeCloseTo(0.25, 6);
    expect(Intersect2D.segmentcastAABB(shortSeg, box)).toBeNull();

    const obb = new OBB2D(new Vec2(0, 0), new Vec2(2, 2), 0);
    expect(Intersect2D.segmentcastOBB(seg, obb)!.t).toBeCloseTo(0.25, 6);

    const cap = new Capsule2D(new Vec2(0, -1), new Vec2(0, 1), 2);
    expect(Intersect2D.segmentcastCapsule(seg, cap)!.t).toBeCloseTo(0.25, 6);

    const ocap = new OrientedCapsule2D(new Vec2(0, 0), 1, 2, 0);
    expect(Intersect2D.segmentcastOrientedCapsule(seg, ocap)!.t).toBeCloseTo(0.25, 6);

    const ell = new Ellipse(new Vec2(0, 0), 2, 1, 0);
    expect(Intersect2D.segmentcastEllipse(seg, ell)!.t).toBeCloseTo(0.25, 6);

    const tri = new Triangle2D(new Vec2(-2, -2), new Vec2(2, 0), new Vec2(-2, 2));
    expect(Intersect2D.segmentcastTriangle(seg, tri)!.t).toBeCloseTo(0.25, 6);

    const poly = Polygon.fromAABB(box);
    expect(Intersect2D.segmentcastPolygon(seg, poly)!.t).toBeCloseTo(0.25, 6);

    const vSeg = new Segment2D(new Vec2(0, -2), new Vec2(0, 2));
    expect(Intersect2D.segmentcastSegment(seg, vSeg)!.t).toBeCloseTo(0.5, 6);
    expect(
      Intersect2D.segmentcastLine(seg, new Line2D(new Vec2(0, 0), new Vec2(0, 1)))!.t,
    ).toBeCloseTo(0.5, 6);
    const bez = new Bezier2D(new Vec2(0, -2), new Vec2(0, -1), new Vec2(0, 1), new Vec2(0, 2));
    expect(Intersect2D.segmentcastBezier(seg, bez)!.t).toBeCloseTo(0.5, 5);
  });
});
