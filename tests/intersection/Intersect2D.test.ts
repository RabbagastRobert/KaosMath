import { describe, expect, it } from "vitest";

import { Intersect2D } from "../../src/intersection/index.js";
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
import { Vec2 } from "../../src/linear/Vec2.js";

describe("Intersect2D", () => {
  describe("containment", () => {
    it("tests circleContainsPoint", () => {
      const c = new Circle({ x: 1, y: 2 }, 5);

      expect(Intersect2D.circleContainsPoint(c, { x: 1, y: 2 })).toBe(true);
      expect(Intersect2D.circleContainsPoint(c, { x: 6, y: 2 })).toBe(true); // on boundary
      expect(Intersect2D.circleContainsPoint(c, { x: 6.01, y: 2 })).toBe(false);

      // Structural ReadonlyCircle input
      expect(
        Intersect2D.circleContainsPoint({ center: { x: 0, y: 0 }, radius: 2 }, { x: 1, y: 0 }),
      ).toBe(true);

      const empty = new Circle().makeEmpty();
      expect(Intersect2D.circleContainsPoint(empty, { x: 0, y: 0 })).toBe(false);
    });

    it("tests circleContainsCircle", () => {
      const c = new Circle({ x: 1, y: 2 }, 5);

      expect(Intersect2D.circleContainsCircle(c, new Circle({ x: 2, y: 2 }, 4))).toBe(true); // tangent inside
      expect(Intersect2D.circleContainsCircle(c, new Circle({ x: 2, y: 2 }, 4.1))).toBe(false);
      expect(Intersect2D.circleContainsCircle(c, new Circle({ x: 1, y: 2 }, 6))).toBe(false);
      expect(
        Intersect2D.circleContainsCircle(
          { center: { x: 0, y: 0 }, radius: 2 },
          { center: { x: 0, y: 0 }, radius: 1 },
        ),
      ).toBe(true);

      const empty = new Circle().makeEmpty();
      expect(Intersect2D.circleContainsCircle(empty, c)).toBe(false);
      expect(Intersect2D.circleContainsCircle(c, empty)).toBe(false);
    });

    it("tests circleContainsAABB", () => {
      const c = new Circle({ x: 0, y: 0 }, 5);

      // Strictly inside
      expect(Intersect2D.circleContainsAABB(c, new AABB2D({ x: -2, y: -2 }, { x: 2, y: 2 }))).toBe(
        true,
      );
      // All 4 corners on perimeter (3^2 + 4^2 = 5^2)
      expect(Intersect2D.circleContainsAABB(c, new AABB2D({ x: -3, y: -4 }, { x: 3, y: 4 }))).toBe(
        true,
      );
      // Off-center rect with farthest corner on perimeter
      expect(Intersect2D.circleContainsAABB(c, new AABB2D({ x: 1, y: 1 }, { x: 3, y: 4 }))).toBe(
        true,
      );
      // One corner protrudes outside
      expect(
        Intersect2D.circleContainsAABB(c, new AABB2D({ x: -3, y: -4 }, { x: 3.01, y: 4 })),
      ).toBe(false);
      expect(Intersect2D.circleContainsAABB(c, new AABB2D({ x: -4, y: -4 }, { x: 3, y: 4 }))).toBe(
        false,
      );
      // Zero-area rect (point) inside and outside
      expect(Intersect2D.circleContainsAABB(c, new AABB2D({ x: 5, y: 0 }, { x: 5, y: 0 }))).toBe(
        true,
      );
      expect(
        Intersect2D.circleContainsAABB(c, new AABB2D({ x: 5.1, y: 0 }, { x: 5.1, y: 0 })),
      ).toBe(false);

      // Structural inputs
      expect(
        Intersect2D.circleContainsAABB(
          { center: { x: 10, y: 10 }, radius: 5 },
          { min: { x: 7, y: 6 }, max: { x: 13, y: 14 } },
        ),
      ).toBe(true);

      const emptyCircle = new Circle().makeEmpty();
      const emptyRect = new AABB2D().makeEmpty();
      expect(Intersect2D.circleContainsAABB(emptyCircle, AABB2D.UNIT)).toBe(false);
      expect(Intersect2D.circleContainsAABB(c, emptyRect)).toBe(false);
    });

    it("tests aabbContainsPoint", () => {
      const r = new AABB2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Intersect2D.aabbContainsPoint(r, { x: 5, y: 5 })).toBe(true);
      expect(Intersect2D.aabbContainsPoint(r, { x: 10, y: 10 })).toBe(true);
      expect(Intersect2D.aabbContainsPoint(r, { x: 10.1, y: 5 })).toBe(false);

      expect(
        Intersect2D.aabbContainsPoint({ min: { x: 0, y: 0 }, max: { x: 4, y: 4 } }, { x: 2, y: 2 }),
      ).toBe(true);

      const empty = new AABB2D().makeEmpty();
      expect(Intersect2D.aabbContainsPoint(empty, { x: 0, y: 0 })).toBe(false);
    });

    it("tests aabbContainsAABB", () => {
      const r = new AABB2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Intersect2D.aabbContainsAABB(r, new AABB2D({ x: 1, y: 1 }, { x: 9, y: 9 }))).toBe(
        true,
      );
      expect(Intersect2D.aabbContainsAABB(r, new AABB2D({ x: 0, y: 0 }, { x: 10, y: 10 }))).toBe(
        true,
      );
      expect(Intersect2D.aabbContainsAABB(r, new AABB2D({ x: -1, y: 0 }, { x: 5, y: 5 }))).toBe(
        false,
      );
      expect(
        Intersect2D.aabbContainsAABB(
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
          { min: { x: 1, y: 1 }, max: { x: 3, y: 3 } },
        ),
      ).toBe(true);

      const empty = new AABB2D().makeEmpty();
      expect(Intersect2D.aabbContainsAABB(empty, r)).toBe(false);
      expect(Intersect2D.aabbContainsAABB(r, empty)).toBe(false);
    });

    it("tests aabbContainsCircle", () => {
      const r = new AABB2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Intersect2D.aabbContainsCircle(r, new Circle({ x: 5, y: 5 }, 5))).toBe(true);
      expect(Intersect2D.aabbContainsCircle(r, new Circle({ x: 5, y: 5 }, 5.1))).toBe(false);
      expect(
        Intersect2D.aabbContainsCircle(
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
          { center: { x: 2, y: 2 }, radius: 2 },
        ),
      ).toBe(true);

      const emptyRect = new AABB2D().makeEmpty();
      const emptyCircle = new Circle().makeEmpty();
      expect(Intersect2D.aabbContainsCircle(emptyRect, Circle.UNIT)).toBe(false);
      expect(Intersect2D.aabbContainsCircle(r, emptyCircle)).toBe(false);
    });
  });

  describe("intersection", () => {
    it("tests circleIntersectsCircle", () => {
      const c = new Circle({ x: 1, y: 2 }, 5);

      expect(Intersect2D.circleIntersectsCircle(c, new Circle({ x: 9, y: 2 }, 3))).toBe(true); // tangent outside
      expect(Intersect2D.circleIntersectsCircle(c, new Circle({ x: 9, y: 2 }, 2.99))).toBe(false);
      expect(Intersect2D.circleIntersectsCircle(c, new Circle({ x: 1, y: 2 }, 1))).toBe(true);
      expect(
        Intersect2D.circleIntersectsCircle(
          { center: { x: 0, y: 0 }, radius: 2 },
          { center: { x: 6, y: 0 }, radius: 2 },
        ),
      ).toBe(false);

      const empty = new Circle().makeEmpty();
      expect(Intersect2D.circleIntersectsCircle(empty, c)).toBe(false);
      expect(Intersect2D.circleIntersectsCircle(c, empty)).toBe(false);
    });

    it("tests circleIntersectsAABB", () => {
      const r = new AABB2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Intersect2D.circleIntersectsAABB(new Circle({ x: 13, y: 5 }, 3), r)).toBe(true); // tangent on right edge
      expect(Intersect2D.circleIntersectsAABB(new Circle({ x: 13, y: 5 }, 2.9), r)).toBe(false);
      expect(Intersect2D.circleIntersectsAABB(new Circle({ x: 13, y: 14 }, 5), r)).toBe(true); // tangent at corner (10,10)
      expect(Intersect2D.circleIntersectsAABB(new Circle({ x: 13, y: 14 }, 4.9), r)).toBe(false);
      expect(
        Intersect2D.circleIntersectsAABB(
          { center: { x: 5, y: 2 }, radius: 1 },
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
        ),
      ).toBe(true);

      const emptyRect = new AABB2D().makeEmpty();
      const emptyCircle = new Circle().makeEmpty();
      expect(Intersect2D.circleIntersectsAABB(Circle.UNIT, emptyRect)).toBe(false);
      expect(Intersect2D.circleIntersectsAABB(emptyCircle, r)).toBe(false);
    });

    it("tests aabbIntersectsAABB", () => {
      const r = new AABB2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(
        Intersect2D.aabbIntersectsAABB(r, new AABB2D({ x: 10, y: 10 }, { x: 12, y: 12 })),
      ).toBe(true);
      expect(
        Intersect2D.aabbIntersectsAABB(r, new AABB2D({ x: 10.1, y: 0 }, { x: 12, y: 10 })),
      ).toBe(false);
      expect(
        Intersect2D.aabbIntersectsAABB(
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
          { min: { x: 2, y: 2 }, max: { x: 6, y: 6 } },
        ),
      ).toBe(true);

      const empty = new AABB2D().makeEmpty();
      expect(Intersect2D.aabbIntersectsAABB(empty, r)).toBe(false);
      expect(Intersect2D.aabbIntersectsAABB(r, empty)).toBe(false);
    });

    it("tests line, triangle, and ray containment", () => {
      const c = new Circle({ x: 0, y: 0 }, 5);
      const r = new AABB2D({ x: -5, y: -5 }, { x: 5, y: 5 });
      const tri = new Triangle2D({ x: 0, y: 0 }, { x: 10, y: 0 }, { x: 0, y: 10 });
      const cwTri = tri.clone().flip();

      expect(
        Intersect2D.circleContainsSegment(c, new Segment2D({ x: -3, y: 0 }, { x: 3, y: 4 })),
      ).toBe(true);
      expect(
        Intersect2D.circleContainsSegment(c, new Segment2D({ x: 0, y: 0 }, { x: 6, y: 0 })),
      ).toBe(false);
      expect(
        Intersect2D.circleContainsTriangle(
          c,
          new Triangle2D({ x: 0, y: 0 }, { x: 3, y: 0 }, { x: 0, y: 4 }),
        ),
      ).toBe(true);

      expect(
        Intersect2D.aabbContainsSegment(r, new Segment2D({ x: -5, y: 0 }, { x: 5, y: 5 })),
      ).toBe(true);
      expect(
        Intersect2D.aabbContainsTriangle(
          r,
          new Triangle2D({ x: -1, y: -1 }, { x: 4, y: 0 }, { x: 0, y: 5 }),
        ),
      ).toBe(true);

      expect(Intersect2D.triangleContainsPoint(tri, { x: 2, y: 2 })).toBe(true);
      expect(Intersect2D.triangleContainsPoint(cwTri, { x: 2, y: 2 })).toBe(true);
      expect(Intersect2D.triangleContainsPoint(tri, { x: 5, y: 5 })).toBe(true); // on hypotenuse
      expect(Intersect2D.triangleContainsPoint(tri, { x: 6, y: 6 })).toBe(false);

      expect(
        Intersect2D.triangleContainsSegment(tri, new Segment2D({ x: 1, y: 1 }, { x: 4, y: 4 })),
      ).toBe(true);
      expect(
        Intersect2D.triangleContainsTriangle(
          tri,
          new Triangle2D({ x: 1, y: 1 }, { x: 4, y: 1 }, { x: 1, y: 4 }),
        ),
      ).toBe(true);
      expect(Intersect2D.triangleContainsCircle(tri, new Circle({ x: 2, y: 2 }, 1))).toBe(true);
      expect(Intersect2D.triangleContainsCircle(tri, new Circle({ x: 2, y: 2 }, 2.5))).toBe(false);
      expect(
        Intersect2D.triangleContainsAABB(tri, new AABB2D({ x: 1, y: 1 }, { x: 3, y: 3 })),
      ).toBe(true);
      expect(
        Intersect2D.triangleContainsAABB(tri, new AABB2D({ x: 1, y: 1 }, { x: 6, y: 6 })),
      ).toBe(false);
    });

    it("tests segment, triangle, and ray intersections and hit points", () => {
      const s1 = new Segment2D({ x: 0, y: 0 }, { x: 4, y: 4 });
      const s2 = new Segment2D({ x: 0, y: 4 }, { x: 4, y: 0 });
      expect(Intersect2D.segmentIntersectsSegment(s1, s2)).toBe(true);
      expect(Intersect2D.segmentIntersectSegment(s1, s2)?.approxEquals({ x: 2, y: 2 })).toBe(true);
      expect(
        Intersect2D.segmentIntersectsSegment(s1, new Segment2D({ x: 0, y: 1 }, { x: 3, y: 4 })),
      ).toBe(false);

      const c = new Circle({ x: 5, y: 0 }, 2);
      expect(
        Intersect2D.segmentIntersectsCircle(new Segment2D({ x: 0, y: 0 }, { x: 4, y: 0 }), c),
      ).toBe(true);
      expect(
        Intersect2D.segmentIntersectsCircle(new Segment2D({ x: 0, y: 3 }, { x: 10, y: 3 }), c),
      ).toBe(false);

      const r = new AABB2D({ x: 2, y: -2 }, { x: 6, y: 2 });
      expect(
        Intersect2D.segmentIntersectsAABB(new Segment2D({ x: 0, y: 0 }, { x: 3, y: 0 }), r),
      ).toBe(true);
      expect(
        Intersect2D.segmentIntersectsAABB(new Segment2D({ x: 0, y: 3 }, { x: 10, y: 3 }), r),
      ).toBe(false);

      const tri = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 2, y: 4 });
      expect(
        Intersect2D.segmentIntersectsTriangle(new Segment2D({ x: -1, y: 2 }, { x: 5, y: 2 }), tri),
      ).toBe(true);
      expect(Intersect2D.triangleIntersectsCircle(tri, new Circle({ x: 5, y: 0 }, 1))).toBe(true);
      expect(Intersect2D.triangleIntersectsCircle(tri, new Circle({ x: 6, y: 0 }, 1))).toBe(false);
      expect(
        Intersect2D.triangleIntersectsAABB(tri, new AABB2D({ x: 1, y: 1 }, { x: 3, y: 3 })),
      ).toBe(true);
      expect(
        Intersect2D.triangleIntersectsTriangle(
          tri,
          new Triangle2D({ x: 2, y: 2 }, { x: 6, y: 2 }, { x: 4, y: 6 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.triangleIntersectsTriangle(
          tri,
          new Triangle2D({ x: 10, y: 0 }, { x: 12, y: 0 }, { x: 11, y: 2 }),
        ),
      ).toBe(false);

      // Ray hit-point queries
      const ray = new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 });
      const out = new Vec2();
      expect(Intersect2D.rayIntersectsCircle(ray, c)).toBe(true);
      expect(Intersect2D.rayIntersectCircle(ray, c, out)).toBe(out);
      expect(out.approxEquals({ x: 3, y: 0 })).toBe(true);

      // Ray starting inside circle returns ray.origin (t = 0)
      expect(
        Intersect2D.rayIntersectCircle(new Ray2D({ x: 5, y: 0 }, { x: 1, y: 0 }), c)?.approxEquals({
          x: 5,
          y: 0,
        }),
      ).toBe(true);

      expect(Intersect2D.rayIntersectsAABB(ray, r)).toBe(true);
      expect(Intersect2D.rayIntersectAABB(ray, r)?.approxEquals({ x: 2, y: 0 })).toBe(true);

      expect(
        Intersect2D.rayIntersectSegment(
          ray,
          new Segment2D({ x: 4, y: -2 }, { x: 4, y: 2 }),
        )?.approxEquals({ x: 4, y: 0 }),
      ).toBe(true);

      expect(
        Intersect2D.rayIntersectTriangle(
          new Ray2D({ x: -2, y: 2 }, { x: 1, y: 0 }),
          tri,
        )?.approxEquals({ x: 1, y: 2 }),
      ).toBe(true);

      expect(
        Intersect2D.rayIntersectRay(
          new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 }),
          new Ray2D({ x: 3, y: -2 }, { x: 0, y: 1 }),
        )?.approxEquals({ x: 3, y: 0 }),
      ).toBe(true);
      expect(
        Intersect2D.rayIntersectsRay(
          new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 }),
          new Ray2D({ x: 3, y: 2 }, { x: 0, y: 1 }),
        ),
      ).toBe(false);
    });

    it("tests Capsule2D, Ellipse, and Polygon containment, intersections, and raycasts", () => {
      // Capsule2D
      const cap = new Capsule2D({ x: 0, y: 0 }, { x: 4, y: 0 }, 1);
      expect(Intersect2D.capsuleContainsPoint(cap, { x: 2, y: 0.5 })).toBe(true);
      expect(Intersect2D.capsuleContainsPoint(cap, { x: 2, y: 1.5 })).toBe(false);
      expect(Intersect2D.capsuleContainsCircle(cap, new Circle({ x: 2, y: 0 }, 0.5))).toBe(true);
      expect(Intersect2D.capsuleContainsCircle(cap, new Circle({ x: 2, y: 0 }, 1.5))).toBe(false);
      expect(Intersect2D.circleContainsCapsule(new Circle({ x: 2, y: 0 }, 4), cap)).toBe(true);
      expect(
        Intersect2D.aabbContainsCapsule(new AABB2D({ x: -2, y: -2 }, { x: 6, y: 2 }), cap),
      ).toBe(true);
      expect(Intersect2D.capsuleIntersectsCircle(cap, new Circle({ x: 6, y: 0 }, 1))).toBe(true);
      expect(Intersect2D.capsuleIntersectsCircle(cap, new Circle({ x: 7, y: 0 }, 1))).toBe(false);
      expect(
        Intersect2D.capsuleIntersectsCapsule(cap, new Capsule2D({ x: 2, y: 2 }, { x: 2, y: 5 }, 1)),
      ).toBe(true);
      expect(
        Intersect2D.capsuleIntersectsCapsule(cap, new Capsule2D({ x: 2, y: 3 }, { x: 2, y: 5 }, 1)),
      ).toBe(false);
      expect(
        Intersect2D.capsuleIntersectsSegment(cap, new Segment2D({ x: 2, y: 0.5 }, { x: 2, y: 4 })),
      ).toBe(true);
      expect(
        Intersect2D.capsuleIntersectsAABB(cap, new AABB2D({ x: 4.5, y: -1 }, { x: 6, y: 1 })),
      ).toBe(true);
      expect(
        Intersect2D.rayIntersectCapsule(
          new Ray2D({ x: -3, y: 0 }, { x: 1, y: 0 }),
          cap,
        )?.approxEquals({ x: -1, y: 0 }),
      ).toBe(true);
      expect(
        Intersect2D.rayIntersectCapsule(
          new Ray2D({ x: 2, y: 3 }, { x: 0, y: -1 }),
          cap,
        )?.approxEquals({ x: 2, y: 1 }),
      ).toBe(true);

      // Ellipse
      const ell = new Ellipse({ x: 0, y: 0 }, 4, 2, 0);
      expect(Intersect2D.ellipseContainsPoint(ell, { x: 2, y: 1 })).toBe(true);
      expect(Intersect2D.ellipseContainsPoint(ell, { x: 4, y: 1 })).toBe(false);
      expect(
        Intersect2D.aabbContainsEllipse(new AABB2D({ x: -4, y: -2 }, { x: 4, y: 2 }), ell),
      ).toBe(true);
      expect(Intersect2D.ellipseIntersectsCircle(ell, new Circle({ x: 5, y: 0 }, 1))).toBe(true);
      expect(Intersect2D.ellipseIntersectsCircle(ell, new Circle({ x: 6, y: 0 }, 1))).toBe(false);
      expect(
        Intersect2D.ellipseIntersectsSegment(ell, new Segment2D({ x: -5, y: 1 }, { x: 5, y: 1 })),
      ).toBe(true);
      expect(
        Intersect2D.ellipseIntersectsAABB(ell, new AABB2D({ x: 3, y: 0 }, { x: 6, y: 2 })),
      ).toBe(true);
      expect(
        Intersect2D.rayIntersectEllipse(
          new Ray2D({ x: -6, y: 0 }, { x: 1, y: 0 }),
          ell,
        )?.approxEquals({ x: -4, y: 0 }),
      ).toBe(true);

      // Polygon
      const poly = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 4 }));
      expect(Intersect2D.polygonContainsPoint(poly, { x: 2, y: 2 })).toBe(true);
      expect(Intersect2D.polygonContainsPoint(poly, { x: 5, y: 2 })).toBe(false);
      expect(Intersect2D.polygonContainsCircle(poly, new Circle({ x: 2, y: 2 }, 1))).toBe(true);
      expect(
        Intersect2D.aabbContainsPolygon(new AABB2D({ x: -1, y: -1 }, { x: 5, y: 5 }), poly),
      ).toBe(true);
      expect(Intersect2D.circleContainsPolygon(new Circle({ x: 2, y: 2 }, 4), poly)).toBe(true);
      expect(Intersect2D.polygonIntersectsCircle(poly, new Circle({ x: 5, y: 2 }, 1))).toBe(true);
      expect(
        Intersect2D.polygonIntersectsSegment(poly, new Segment2D({ x: -1, y: 2 }, { x: 5, y: 2 })),
      ).toBe(true);
      expect(
        Intersect2D.polygonIntersectsAABB(poly, new AABB2D({ x: 3, y: 3 }, { x: 6, y: 6 })),
      ).toBe(true);
      expect(
        Intersect2D.polygonIntersectsPolygon(
          poly,
          Polygon.fromAABB(new AABB2D({ x: 3, y: 1 }, { x: 6, y: 3 })),
        ),
      ).toBe(true);
      expect(
        Intersect2D.polygonIntersectsPolygon(
          poly,
          Polygon.fromAABB(new AABB2D({ x: 5, y: 1 }, { x: 6, y: 3 })),
        ),
      ).toBe(false);
      expect(
        Intersect2D.rayIntersectPolygon(
          new Ray2D({ x: -2, y: 2 }, { x: 1, y: 0 }),
          poly,
        )?.approxEquals({ x: 0, y: 2 }),
      ).toBe(true);
    });

    it("tests infinite Line2D intersections and hit points", () => {
      // Line vs Line (intersecting, parallel disjoint, coincident)
      const lx = new Line2D({ x: 10, y: 0 }, { x: 1, y: 0 });
      const ly = new Line2D({ x: 3, y: 10 }, { x: 0, y: 1 });
      expect(Intersect2D.lineIntersectsLine(lx, ly)).toBe(true);
      expect(Intersect2D.lineIntersectLine(lx, ly)?.approxEquals({ x: 3, y: 0 })).toBe(true);
      expect(Intersect2D.lineIntersectsLine(lx, new Line2D({ x: 0, y: 2 }, { x: 1, y: 0 }))).toBe(
        false,
      );
      expect(Intersect2D.lineIntersectsLine(lx, new Line2D({ x: -5, y: 0 }, { x: -1, y: 0 }))).toBe(
        true,
      );

      // Line vs Segment (hit at negative t and miss)
      expect(
        Intersect2D.lineIntersectSegment(
          lx,
          new Segment2D({ x: -4, y: -2 }, { x: -4, y: 2 }),
        )?.approxEquals({ x: -4, y: 0 }),
      ).toBe(true);
      expect(
        Intersect2D.lineIntersectsSegment(lx, new Segment2D({ x: -4, y: 1 }, { x: -4, y: 3 })),
      ).toBe(false);

      // Line vs Ray
      expect(
        Intersect2D.lineIntersectRay(lx, new Ray2D({ x: -2, y: -5 }, { x: 0, y: 1 }))?.approxEquals(
          { x: -2, y: 0 },
        ),
      ).toBe(true);
      expect(Intersect2D.lineIntersectsRay(lx, new Ray2D({ x: -2, y: 5 }, { x: 0, y: 1 }))).toBe(
        false,
      );

      // Line vs Circle (origin past circle -> negative t still hits!)
      const c = new Circle({ x: 5, y: 0 }, 2);
      expect(Intersect2D.lineIntersectsCircle(lx, c)).toBe(true);
      expect(Intersect2D.lineIntersectCircle(lx, c)?.approxEquals({ x: 3, y: 0 })).toBe(true);
      expect(Intersect2D.lineIntersectsCircle(new Line2D({ x: 0, y: 3 }, { x: 1, y: 0 }), c)).toBe(
        false,
      );

      // Line vs Box (origin past box -> negative t still hits!)
      const r = new AABB2D({ x: 2, y: -2 }, { x: 6, y: 2 });
      expect(Intersect2D.lineIntersectsAABB(lx, r)).toBe(true);
      expect(Intersect2D.lineIntersectAABB(lx, r)?.approxEquals({ x: 2, y: 0 })).toBe(true);
      expect(Intersect2D.lineIntersectsAABB(new Line2D({ x: 0, y: 3 }, { x: 1, y: 0 }), r)).toBe(
        false,
      );

      // Line vs Triangle
      const tri = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 2, y: 4 });
      const lTri = new Line2D({ x: 10, y: 2 }, { x: 1, y: 0 });
      expect(Intersect2D.lineIntersectsTriangle(lTri, tri)).toBe(true);
      expect(Intersect2D.lineIntersectTriangle(lTri, tri)?.approxEquals({ x: 1, y: 2 })).toBe(true);
      expect(
        Intersect2D.lineIntersectsTriangle(new Line2D({ x: 0, y: 5 }, { x: 1, y: 0 }), tri),
      ).toBe(false);

      // Line vs Capsule2D
      const cap = new Capsule2D({ x: 0, y: 0 }, { x: 4, y: 0 }, 1);
      expect(Intersect2D.lineIntersectsCapsule(lx, cap)).toBe(true);
      expect(Intersect2D.lineIntersectCapsule(lx, cap)?.approxEquals({ x: -1, y: 0 })).toBe(true);
      expect(
        Intersect2D.lineIntersectsCapsule(new Line2D({ x: 0, y: 2 }, { x: 1, y: 0 }), cap),
      ).toBe(false);

      // Line vs Ellipse
      const ell = new Ellipse({ x: 0, y: 0 }, 4, 2, 0);
      expect(Intersect2D.lineIntersectsEllipse(lx, ell)).toBe(true);
      expect(Intersect2D.lineIntersectEllipse(lx, ell)?.approxEquals({ x: -4, y: 0 })).toBe(true);
      expect(
        Intersect2D.lineIntersectsEllipse(new Line2D({ x: 0, y: 3 }, { x: 1, y: 0 }), ell),
      ).toBe(false);

      // Line vs Polygon
      const poly = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 4 }));
      const lPoly = new Line2D({ x: 10, y: 2 }, { x: 1, y: 0 });
      expect(Intersect2D.lineIntersectsPolygon(lPoly, poly)).toBe(true);
      expect(Intersect2D.lineIntersectPolygon(lPoly, poly)?.approxEquals({ x: 0, y: 2 })).toBe(
        true,
      );
      expect(
        Intersect2D.lineIntersectsPolygon(new Line2D({ x: 0, y: 5 }, { x: 1, y: 0 }), poly),
      ).toBe(false);
    });

    it("tests OBB2D containment, intersections, raycasts, and line casts", () => {
      const obb = new OBB2D({ x: 0, y: 0 }, { x: 4, y: 2 }, Math.PI / 4);
      const emptyObb = new OBB2D().makeEmpty();

      // Containment
      expect(Intersect2D.obbContainsPoint(obb, { x: 0, y: 0 })).toBe(true);
      expect(Intersect2D.obbContainsPoint(obb, { x: 2, y: 2 })).toBe(true);
      expect(Intersect2D.obbContainsPoint(obb, { x: 4, y: 0 })).toBe(false);
      expect(Intersect2D.obbContainsPoint(emptyObb, { x: 0, y: 0 })).toBe(false);

      expect(Intersect2D.obbContainsOBB(obb, new OBB2D({ x: 0, y: 0 }, { x: 1, y: 1 }, 0))).toBe(
        true,
      );
      expect(
        Intersect2D.obbContainsOBB(obb, new OBB2D({ x: 0, y: 0 }, { x: 5, y: 1 }, Math.PI / 4)),
      ).toBe(false);
      expect(Intersect2D.obbContainsAABB(obb, new AABB2D({ x: -1, y: -1 }, { x: 1, y: 1 }))).toBe(
        true,
      );
      expect(Intersect2D.obbContainsAABB(obb, new AABB2D({ x: -3, y: -3 }, { x: 3, y: 3 }))).toBe(
        false,
      );
      expect(Intersect2D.obbContainsCircle(obb, new Circle({ x: 0, y: 0 }, 1.5))).toBe(true);
      expect(Intersect2D.obbContainsCircle(obb, new Circle({ x: 0, y: 0 }, 2.5))).toBe(false);
      expect(
        Intersect2D.obbContainsSegment(obb, new Segment2D({ x: -1, y: -1 }, { x: 1, y: 1 })),
      ).toBe(true);
      expect(
        Intersect2D.obbContainsTriangle(
          obb,
          new Triangle2D({ x: -0.5, y: -0.5 }, { x: 0.5, y: -0.5 }, { x: 0, y: 0.5 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.obbContainsCapsule(obb, new Capsule2D({ x: -1, y: -1 }, { x: 1, y: 1 }, 0.5)),
      ).toBe(true);
      expect(
        Intersect2D.obbContainsOrientedCapsule(
          obb,
          new OrientedCapsule2D({ x: 0, y: 0 }, 0.5, 0.5, 0),
        ),
      ).toBe(true);
      expect(
        Intersect2D.obbContainsPolygon(
          obb,
          Polygon.fromAABB(new AABB2D({ x: -0.5, y: -0.5 }, { x: 0.5, y: 0.5 })),
        ),
      ).toBe(true);
      expect(
        Intersect2D.obbContainsBezier(
          obb,
          new Bezier2D({ x: -1, y: -1 }, { x: 0, y: 0.5 }, { x: 0.5, y: 0 }, { x: 1, y: 1 }),
        ),
      ).toBe(true);

      // Reverse containment
      const smallObb = new OBB2D({ x: 0, y: 0 }, { x: 1, y: 1 }, Math.PI / 4);
      expect(
        Intersect2D.aabbContainsOBB(new AABB2D({ x: -2, y: -2 }, { x: 2, y: 2 }), smallObb),
      ).toBe(true);
      expect(
        Intersect2D.aabbContainsOBB(new AABB2D({ x: -1, y: -1 }, { x: 1, y: 1 }), smallObb),
      ).toBe(false);
      expect(Intersect2D.circleContainsOBB(new Circle({ x: 0, y: 0 }, 2), smallObb)).toBe(true);
      expect(
        Intersect2D.triangleContainsOBB(
          new Triangle2D({ x: -5, y: -5 }, { x: 5, y: -5 }, { x: 0, y: 5 }),
          smallObb,
        ),
      ).toBe(true);
      expect(
        Intersect2D.capsuleContainsOBB(new Capsule2D({ x: -2, y: 0 }, { x: 2, y: 0 }, 2), smallObb),
      ).toBe(true);
      expect(Intersect2D.ellipseContainsOBB(new Ellipse({ x: 0, y: 0 }, 3, 3, 0), smallObb)).toBe(
        true,
      );

      // Intersections
      expect(Intersect2D.obbIntersectsOBB(obb, new OBB2D({ x: 3, y: 3 }, { x: 1, y: 1 }, 0))).toBe(
        true,
      );
      expect(Intersect2D.obbIntersectsOBB(obb, new OBB2D({ x: 10, y: 0 }, { x: 1, y: 1 }, 0))).toBe(
        false,
      );
      expect(Intersect2D.obbIntersectsAABB(obb, new AABB2D({ x: 2, y: 2 }, { x: 4, y: 4 }))).toBe(
        true,
      );
      expect(
        Intersect2D.obbIntersectsAABB(obb, new AABB2D({ x: 10, y: 10 }, { x: 12, y: 12 })),
      ).toBe(false);
      expect(Intersect2D.obbIntersectsCircle(obb, new Circle({ x: 3, y: 3 }, 1))).toBe(true);
      expect(Intersect2D.obbIntersectsCircle(obb, new Circle({ x: 10, y: 0 }, 1))).toBe(false);
      expect(
        Intersect2D.obbIntersectsSegment(obb, new Segment2D({ x: -5, y: 0 }, { x: 5, y: 0 })),
      ).toBe(true);
      expect(
        Intersect2D.obbIntersectsTriangle(
          obb,
          new Triangle2D({ x: 0, y: 0 }, { x: 6, y: 0 }, { x: 3, y: 6 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.obbIntersectsCapsule(obb, new Capsule2D({ x: 3, y: 3 }, { x: 5, y: 5 }, 1)),
      ).toBe(true);
      expect(
        Intersect2D.obbIntersectsOrientedCapsule(
          obb,
          new OrientedCapsule2D({ x: 3, y: 3 }, 1, 1, 0),
        ),
      ).toBe(true);
      expect(Intersect2D.obbIntersectsEllipse(obb, new Ellipse({ x: 3, y: 3 }, 2, 1, 0))).toBe(
        true,
      );
      expect(Intersect2D.obbIntersectsEllipse(obb, new Ellipse({ x: 10, y: 10 }, 1, 1, 0))).toBe(
        false,
      );
      expect(
        Intersect2D.obbIntersectsPolygon(
          obb,
          Polygon.fromAABB(new AABB2D({ x: 2, y: 2 }, { x: 4, y: 4 })),
        ),
      ).toBe(true);

      // Ray & Line vs OBB2D
      const axisObb = new OBB2D({ x: 5, y: 0 }, { x: 2, y: 1 }, 0);
      expect(Intersect2D.rayIntersectsOBB(new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 }), axisObb)).toBe(
        true,
      );
      expect(
        Intersect2D.rayIntersectOBB(
          new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 }),
          axisObb,
        )?.approxEquals({ x: 3, y: 0 }),
      ).toBe(true);
      expect(Intersect2D.rayIntersectsOBB(new Ray2D({ x: 0, y: 5 }, { x: 1, y: 0 }), axisObb)).toBe(
        false,
      );
      expect(
        Intersect2D.lineIntersectsOBB(new Line2D({ x: 10, y: 0 }, { x: 1, y: 0 }), axisObb),
      ).toBe(true);
      expect(
        Intersect2D.lineIntersectOBB(
          new Line2D({ x: 10, y: 0 }, { x: 1, y: 0 }),
          axisObb,
        )?.approxEquals({ x: 3, y: 0 }),
      ).toBe(true);
    });

    it("tests OrientedCapsule2D containment, intersections, raycasts, and line casts", () => {
      // Horizontal capsule via rotation = PI/2: inner segment from (-2, 0) to (2, 0), radius 1
      const cap = new OrientedCapsule2D({ x: 0, y: 0 }, 2, 1, Math.PI / 2);
      const emptyCap = new OrientedCapsule2D().makeEmpty();

      expect(Intersect2D.orientedCapsuleContainsPoint(cap, { x: 2, y: 0.5 })).toBe(true);
      expect(Intersect2D.orientedCapsuleContainsPoint(cap, { x: 0, y: 1.5 })).toBe(false);
      expect(Intersect2D.orientedCapsuleContainsPoint(emptyCap, { x: 0, y: 0 })).toBe(false);
      expect(Intersect2D.orientedCapsuleContainsCircle(cap, new Circle({ x: 0, y: 0 }, 0.5))).toBe(
        true,
      );
      expect(
        Intersect2D.orientedCapsuleContainsAABB(
          cap,
          new AABB2D({ x: -1, y: -0.5 }, { x: 1, y: 0.5 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleContainsOBB(cap, new OBB2D({ x: 0, y: 0 }, { x: 1, y: 0.5 }, 0)),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleContainsSegment(
          cap,
          new Segment2D({ x: -2, y: 0 }, { x: 2, y: 0 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleContainsTriangle(
          cap,
          new Triangle2D({ x: -1, y: -0.5 }, { x: 1, y: -0.5 }, { x: 0, y: 0.5 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleContainsCapsule(
          cap,
          new Capsule2D({ x: -1, y: 0 }, { x: 1, y: 0 }, 0.5),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleContainsOrientedCapsule(
          cap,
          new OrientedCapsule2D({ x: 0, y: 0 }, 1, 0.5, Math.PI / 2),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleContainsPolygon(
          cap,
          Polygon.fromAABB(new AABB2D({ x: -1, y: -0.5 }, { x: 1, y: 0.5 })),
        ),
      ).toBe(true);
      expect(Intersect2D.circleContainsOrientedCapsule(new Circle({ x: 0, y: 0 }, 4), cap)).toBe(
        true,
      );
      expect(
        Intersect2D.aabbContainsOrientedCapsule(new AABB2D({ x: -4, y: -2 }, { x: 4, y: 2 }), cap),
      ).toBe(true);
      expect(
        Intersect2D.capsuleContainsOrientedCapsule(
          new Capsule2D({ x: -3, y: 0 }, { x: 3, y: 0 }, 2),
          cap,
        ),
      ).toBe(true);

      // Intersections
      expect(
        Intersect2D.orientedCapsuleIntersectsOrientedCapsule(
          cap,
          new OrientedCapsule2D({ x: 0, y: 2 }, 1, 1, 0),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleIntersectsOrientedCapsule(
          cap,
          new OrientedCapsule2D({ x: 0, y: 5 }, 1, 1, 0),
        ),
      ).toBe(false);
      expect(
        Intersect2D.orientedCapsuleIntersectsCapsule(
          cap,
          new Capsule2D({ x: 0, y: 1.5 }, { x: 0, y: 4 }, 0.6),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleIntersectsCircle(cap, new Circle({ x: 3.5, y: 0 }, 1)),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleIntersectsSegment(
          cap,
          new Segment2D({ x: 0, y: -3 }, { x: 0, y: 3 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleIntersectsAABB(
          cap,
          new AABB2D({ x: 2.5, y: -1 }, { x: 4, y: 1 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleIntersectsTriangle(
          cap,
          new Triangle2D({ x: 2.5, y: -1 }, { x: 5, y: -1 }, { x: 3, y: 2 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleIntersectsPolygon(
          cap,
          Polygon.fromAABB(new AABB2D({ x: 2.5, y: -1 }, { x: 4, y: 1 })),
        ),
      ).toBe(true);

      // Ray & Line
      expect(
        Intersect2D.rayIntersectsOrientedCapsule(new Ray2D({ x: -5, y: 0 }, { x: 1, y: 0 }), cap),
      ).toBe(true);
      expect(
        Intersect2D.rayIntersectOrientedCapsule(
          new Ray2D({ x: -5, y: 0 }, { x: 1, y: 0 }),
          cap,
        )?.approxEquals({ x: -3, y: 0 }),
      ).toBe(true);
      expect(
        Intersect2D.lineIntersectsOrientedCapsule(new Line2D({ x: 5, y: 0 }, { x: 1, y: 0 }), cap),
      ).toBe(true);
      expect(
        Intersect2D.lineIntersectOrientedCapsule(
          new Line2D({ x: 5, y: 0 }, { x: 1, y: 0 }),
          cap,
        )?.approxEquals({ x: -3, y: 0 }),
      ).toBe(true);
    });

    it("tests Bezier2D containment, intersections, raycasts, and line casts", () => {
      // Symmetric arch from (0,0) to (4,0) peaking at (2, 1.5)
      const curve = new Bezier2D({ x: 0, y: 0 }, { x: 1, y: 2 }, { x: 3, y: 2 }, { x: 4, y: 0 });

      expect(Intersect2D.bezierContainsPoint(curve, { x: 2, y: 1.5 })).toBe(true);
      expect(Intersect2D.bezierContainsPoint(curve, { x: 2, y: 3 })).toBe(false);

      expect(
        Intersect2D.aabbContainsBezier(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 1.6 }), curve),
      ).toBe(true);
      expect(
        Intersect2D.aabbContainsBezier(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 1 }), curve),
      ).toBe(false);
      expect(Intersect2D.circleContainsBezier(new Circle({ x: 2, y: 0 }, 2.5), curve)).toBe(true);
      expect(Intersect2D.circleContainsBezier(new Circle({ x: 2, y: 0 }, 1.5), curve)).toBe(false);
      expect(
        Intersect2D.triangleContainsBezier(
          new Triangle2D({ x: -1, y: -0.5 }, { x: 5, y: -0.5 }, { x: 2, y: 3 }),
          curve,
        ),
      ).toBe(true);
      expect(
        Intersect2D.capsuleContainsBezier(
          new Capsule2D({ x: 0, y: 0.75 }, { x: 4, y: 0.75 }, 1),
          curve,
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleContainsBezier(
          new OrientedCapsule2D({ x: 2, y: 0.75 }, 2, 1, Math.PI / 2),
          curve,
        ),
      ).toBe(true);
      expect(Intersect2D.ellipseContainsBezier(new Ellipse({ x: 2, y: 0.5 }, 3, 2, 0), curve)).toBe(
        true,
      );
      expect(
        Intersect2D.polygonContainsBezier(
          Polygon.fromAABB(new AABB2D({ x: -1, y: -1 }, { x: 5, y: 3 })),
          curve,
        ),
      ).toBe(true);
      expect(
        Intersect2D.polygonContainsBezier(
          Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 1 })),
          curve,
        ),
      ).toBe(false);

      // Intersections
      const crossCurve = new Bezier2D(
        { x: 2, y: -1 },
        { x: 2, y: 0 },
        { x: 2, y: 2 },
        { x: 2, y: 3 },
      );
      expect(Intersect2D.bezierIntersectsBezier(curve, crossCurve)).toBe(true);
      expect(
        Intersect2D.bezierIntersectsBezier(
          curve,
          new Bezier2D({ x: 0, y: 5 }, { x: 1, y: 6 }, { x: 3, y: 6 }, { x: 4, y: 5 }),
        ),
      ).toBe(false);
      expect(
        Intersect2D.bezierIntersectsSegment(curve, new Segment2D({ x: 2, y: 0 }, { x: 2, y: 3 })),
      ).toBe(true);
      expect(
        Intersect2D.segmentIntersectBezier(
          new Segment2D({ x: 2, y: 0 }, { x: 2, y: 3 }),
          curve,
        )?.approxEquals({ x: 2, y: 1.5 }, 1e-4),
      ).toBe(true);
      expect(Intersect2D.bezierIntersectsCircle(curve, new Circle({ x: 2, y: 2 }, 0.6))).toBe(true);
      expect(Intersect2D.bezierIntersectsCircle(curve, new Circle({ x: 2, y: 5 }, 0.5))).toBe(
        false,
      );
      expect(
        Intersect2D.bezierIntersectsAABB(curve, new AABB2D({ x: 1.5, y: 1 }, { x: 2.5, y: 2 })),
      ).toBe(true);
      expect(
        Intersect2D.bezierIntersectsAABB(curve, new AABB2D({ x: 1.5, y: 2 }, { x: 2.5, y: 3 })),
      ).toBe(false);
      expect(
        Intersect2D.obbIntersectsBezier(
          new OBB2D({ x: 2, y: 1.5 }, { x: 0.5, y: 0.5 }, 0.5),
          curve,
        ),
      ).toBe(true);
      expect(
        Intersect2D.bezierIntersectsTriangle(
          curve,
          new Triangle2D({ x: 1, y: 1 }, { x: 3, y: 1 }, { x: 2, y: 3 }),
        ),
      ).toBe(true);
      expect(
        Intersect2D.bezierIntersectsCapsule(
          curve,
          new Capsule2D({ x: 2, y: 2 }, { x: 2, y: 4 }, 0.6),
        ),
      ).toBe(true);
      expect(
        Intersect2D.orientedCapsuleIntersectsBezier(
          new OrientedCapsule2D({ x: 2, y: 2.5 }, 0.5, 0.6, 0),
          curve,
        ),
      ).toBe(true);
      expect(
        Intersect2D.bezierIntersectsEllipse(curve, new Ellipse({ x: 2, y: 2 }, 1, 0.6, 0)),
      ).toBe(true);
      expect(
        Intersect2D.bezierIntersectsPolygon(
          curve,
          Polygon.fromAABB(new AABB2D({ x: 1.5, y: 1 }, { x: 2.5, y: 2 })),
        ),
      ).toBe(true);

      // Ray & Line vs Bezier2D
      expect(
        Intersect2D.rayIntersectsBezier(new Ray2D({ x: 2, y: 0 }, { x: 0, y: 1 }), curve),
      ).toBe(true);
      expect(
        Intersect2D.rayIntersectBezier(
          new Ray2D({ x: 2, y: 0 }, { x: 0, y: 1 }),
          curve,
        )?.approxEquals({ x: 2, y: 1.5 }, 1e-4),
      ).toBe(true);
      expect(
        Intersect2D.rayIntersectsBezier(new Ray2D({ x: 2, y: 3 }, { x: 0, y: 1 }), curve),
      ).toBe(false);
      expect(
        Intersect2D.lineIntersectsBezier(new Line2D({ x: 2, y: 5 }, { x: 0, y: 1 }), curve),
      ).toBe(true);
      expect(
        Intersect2D.lineIntersectBezier(
          new Line2D({ x: 2, y: 5 }, { x: 0, y: 1 }),
          curve,
        )?.approxEquals({ x: 2, y: 1.5 }, 1e-4),
      ).toBe(true);
    });
  });
});
