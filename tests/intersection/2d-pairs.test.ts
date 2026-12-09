import { describe, expect, it } from "vitest";
import {
  AABB2D,
  Capsule2D,
  Circle,
  Ellipse,
  OBB2D,
  OrientedCapsule2D,
  Polygon,
  Segment2D,
  Triangle2D,
} from "../../src/geometry/2d/index.js";
import { Intersect2D, Vec2 } from "../../src/index.js";

describe("Intersect2D missing pairs and segmentIntersect*", () => {
  it("supports capsuleIntersectsTriangle, capsuleIntersectsPolygon, and triangleIntersectsPolygon", () => {
    const cap = new Capsule2D(new Vec2(0, 0), new Vec2(0, 2), 0.5);
    const triHit = new Triangle2D(new Vec2(0.4, 1), new Vec2(2, 0), new Vec2(2, 2));
    const triMiss = new Triangle2D(new Vec2(1, 1), new Vec2(3, 0), new Vec2(3, 2));
    expect(Intersect2D.capsuleIntersectsTriangle(cap, triHit)).toBe(true);
    expect(Intersect2D.capsuleIntersectsTriangle(cap, triMiss)).toBe(false);

    // Concave L-shaped polygon
    const concave = new Polygon([
      new Vec2(0, 0),
      new Vec2(4, 0),
      new Vec2(4, 1),
      new Vec2(1, 1),
      new Vec2(1, 4),
      new Vec2(0, 4),
    ]);
    const capInNotch = new Capsule2D(new Vec2(2.5, 2.5), new Vec2(3.5, 3.5), 0.25);
    expect(Intersect2D.capsuleIntersectsPolygon(capInNotch, concave)).toBe(false);
    expect(Intersect2D.capsuleIntersectsPolygon(cap, concave)).toBe(true);

    const triInNotch = new Triangle2D(new Vec2(2, 2), new Vec2(3, 2), new Vec2(2.5, 3));
    expect(Intersect2D.triangleIntersectsPolygon(triInNotch, concave)).toBe(false);
    expect(Intersect2D.triangleIntersectsPolygon(triHit, concave)).toBe(true);
  });

  it("supports all 5 new Ellipse intersection pairs", () => {
    const e1 = new Ellipse(new Vec2(0, 0), 2, 1, 0);
    const e2Hit = new Ellipse(new Vec2(3, 0), 1.5, 1, 0);
    const e2Miss = new Ellipse(new Vec2(5, 0), 1, 1, 0);
    expect(Intersect2D.ellipseIntersectsEllipse(e1, e2Hit)).toBe(true);
    expect(Intersect2D.ellipseIntersectsEllipse(e1, e2Miss)).toBe(false);

    const capHit = new Capsule2D(new Vec2(2.4, -1), new Vec2(2.4, 1), 0.5);
    const capMiss = new Capsule2D(new Vec2(3, -1), new Vec2(3, 1), 0.5);
    expect(Intersect2D.ellipseIntersectsCapsule(e1, capHit)).toBe(true);
    expect(Intersect2D.ellipseIntersectsCapsule(e1, capMiss)).toBe(false);

    const ocapHit = new OrientedCapsule2D(new Vec2(2.4, 0), 1, 0.5, 0);
    const ocapMiss = new OrientedCapsule2D(new Vec2(3, 0), 1, 0.5, 0);
    expect(Intersect2D.ellipseIntersectsOrientedCapsule(e1, ocapHit)).toBe(true);
    expect(Intersect2D.ellipseIntersectsOrientedCapsule(e1, ocapMiss)).toBe(false);

    const triHit = new Triangle2D(new Vec2(1.5, 0), new Vec2(4, -1), new Vec2(4, 1));
    const triMiss = new Triangle2D(new Vec2(3, 0), new Vec2(5, -1), new Vec2(5, 1));
    expect(Intersect2D.ellipseIntersectsTriangle(e1, triHit)).toBe(true);
    expect(Intersect2D.ellipseIntersectsTriangle(e1, triMiss)).toBe(false);

    const polyHit = Polygon.fromRegular(new Vec2(2.5, 0), 1, 4);
    const polyMiss = Polygon.fromRegular(new Vec2(5, 0), 1, 4);
    expect(Intersect2D.ellipseIntersectsPolygon(e1, polyHit)).toBe(true);
    expect(Intersect2D.ellipseIntersectsPolygon(e1, polyMiss)).toBe(false);
  });

  it("supports all 8 new 2D segmentIntersect* point queries", () => {
    const seg = new Segment2D(new Vec2(-5, 0), new Vec2(5, 0));
    const shortMiss = new Segment2D(new Vec2(-5, 0), new Vec2(-3, 0));
    const out = new Vec2();

    // Circle
    const circle = new Circle(new Vec2(0, 0), 1);
    expect(Intersect2D.segmentIntersectCircle(seg, circle, out)).toBe(out);
    expect(out.x).toBeCloseTo(-1, 6);
    expect(Intersect2D.segmentIntersectCircle(shortMiss, circle)).toBeNull();

    // AABB
    const box = new AABB2D(new Vec2(-1, -1), new Vec2(1, 1));
    expect(Intersect2D.segmentIntersectAABB(seg, box)!.x).toBeCloseTo(-1, 6);
    expect(Intersect2D.segmentIntersectAABB(shortMiss, box)).toBeNull();

    // OBB
    const obb = new OBB2D(new Vec2(0, 0), new Vec2(1, 1), 0);
    expect(Intersect2D.segmentIntersectOBB(seg, obb)!.x).toBeCloseTo(-1, 6);
    expect(Intersect2D.segmentIntersectOBB(shortMiss, obb)).toBeNull();

    // Triangle
    const tri = new Triangle2D(new Vec2(-1, -1), new Vec2(1, 0), new Vec2(-1, 1));
    expect(Intersect2D.segmentIntersectTriangle(seg, tri)!.x).toBeCloseTo(-1, 6);
    expect(Intersect2D.segmentIntersectTriangle(shortMiss, tri)).toBeNull();

    // Capsule
    const cap = new Capsule2D(new Vec2(0, -1), new Vec2(0, 1), 1);
    expect(Intersect2D.segmentIntersectCapsule(seg, cap)!.x).toBeCloseTo(-1, 6);
    expect(Intersect2D.segmentIntersectCapsule(shortMiss, cap)).toBeNull();

    // OrientedCapsule
    const ocap = new OrientedCapsule2D(new Vec2(0, 0), 1, 1, 0);
    expect(Intersect2D.segmentIntersectOrientedCapsule(seg, ocap)!.x).toBeCloseTo(-1, 6);
    expect(Intersect2D.segmentIntersectOrientedCapsule(shortMiss, ocap)).toBeNull();

    // Ellipse
    const ell = new Ellipse(new Vec2(0, 0), 2, 1, 0);
    expect(Intersect2D.segmentIntersectEllipse(seg, ell)!.x).toBeCloseTo(-2, 6);
    expect(Intersect2D.segmentIntersectEllipse(shortMiss, ell)).toBeNull();

    // Polygon
    const poly = Polygon.fromAABB(box);
    expect(Intersect2D.segmentIntersectPolygon(seg, poly)!.x).toBeCloseTo(-1, 6);
    expect(Intersect2D.segmentIntersectPolygon(shortMiss, poly)).toBeNull();
  });
});
