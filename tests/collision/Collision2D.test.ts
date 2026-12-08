import { describe, expect, it } from "vitest";

import { Collision2D } from "../../src/collision/Collision2D.js";
import { Capsule2D } from "../../src/geometry/2d/Capsule2D.js";
import { Circle } from "../../src/geometry/2d/Circle.js";
import { Ellipse } from "../../src/geometry/2d/Ellipse.js";
import { Line2D } from "../../src/geometry/2d/Line2D.js";
import { Polygon } from "../../src/geometry/2d/Polygon.js";
import { Ray2D } from "../../src/geometry/2d/Ray2D.js";
import { Segment2D } from "../../src/geometry/2d/Segment2D.js";
import { Box2D } from "../../src/geometry/2d/Box2D.js";
import { Triangle2D } from "../../src/geometry/2d/Triangle2D.js";
import { Vec2 } from "../../src/vector/Vec2.js";

describe("Collision2D", () => {
  describe("containment", () => {
    it("tests circleContainsPoint", () => {
      const c = new Circle({ x: 1, y: 2 }, 5);

      expect(Collision2D.circleContainsPoint(c, { x: 1, y: 2 })).toBe(true);
      expect(Collision2D.circleContainsPoint(c, { x: 6, y: 2 })).toBe(true); // on boundary
      expect(Collision2D.circleContainsPoint(c, { x: 6.01, y: 2 })).toBe(false);

      // Structural ReadonlyCircle input
      expect(
        Collision2D.circleContainsPoint({ center: { x: 0, y: 0 }, radius: 2 }, { x: 1, y: 0 }),
      ).toBe(true);

      const empty = new Circle().makeEmpty();
      expect(Collision2D.circleContainsPoint(empty, { x: 0, y: 0 })).toBe(false);
    });

    it("tests circleContainsCircle", () => {
      const c = new Circle({ x: 1, y: 2 }, 5);

      expect(Collision2D.circleContainsCircle(c, new Circle({ x: 2, y: 2 }, 4))).toBe(true); // tangent inside
      expect(Collision2D.circleContainsCircle(c, new Circle({ x: 2, y: 2 }, 4.1))).toBe(false);
      expect(Collision2D.circleContainsCircle(c, new Circle({ x: 1, y: 2 }, 6))).toBe(false);
      expect(
        Collision2D.circleContainsCircle(
          { center: { x: 0, y: 0 }, radius: 2 },
          { center: { x: 0, y: 0 }, radius: 1 },
        ),
      ).toBe(true);

      const empty = new Circle().makeEmpty();
      expect(Collision2D.circleContainsCircle(empty, c)).toBe(false);
      expect(Collision2D.circleContainsCircle(c, empty)).toBe(false);
    });

    it("tests circleContainsBox", () => {
      const c = new Circle({ x: 0, y: 0 }, 5);

      // Strictly inside
      expect(Collision2D.circleContainsBox(c, new Box2D({ x: -2, y: -2 }, { x: 2, y: 2 }))).toBe(
        true,
      );
      // All 4 corners on perimeter (3^2 + 4^2 = 5^2)
      expect(Collision2D.circleContainsBox(c, new Box2D({ x: -3, y: -4 }, { x: 3, y: 4 }))).toBe(
        true,
      );
      // Off-center rect with farthest corner on perimeter
      expect(Collision2D.circleContainsBox(c, new Box2D({ x: 1, y: 1 }, { x: 3, y: 4 }))).toBe(
        true,
      );
      // One corner protrudes outside
      expect(Collision2D.circleContainsBox(c, new Box2D({ x: -3, y: -4 }, { x: 3.01, y: 4 }))).toBe(
        false,
      );
      expect(Collision2D.circleContainsBox(c, new Box2D({ x: -4, y: -4 }, { x: 3, y: 4 }))).toBe(
        false,
      );
      // Zero-area rect (point) inside and outside
      expect(Collision2D.circleContainsBox(c, new Box2D({ x: 5, y: 0 }, { x: 5, y: 0 }))).toBe(
        true,
      );
      expect(Collision2D.circleContainsBox(c, new Box2D({ x: 5.1, y: 0 }, { x: 5.1, y: 0 }))).toBe(
        false,
      );

      // Structural inputs
      expect(
        Collision2D.circleContainsBox(
          { center: { x: 10, y: 10 }, radius: 5 },
          { min: { x: 7, y: 6 }, max: { x: 13, y: 14 } },
        ),
      ).toBe(true);

      const emptyCircle = new Circle().makeEmpty();
      const emptyRect = new Box2D().makeEmpty();
      expect(Collision2D.circleContainsBox(emptyCircle, Box2D.UNIT)).toBe(false);
      expect(Collision2D.circleContainsBox(c, emptyRect)).toBe(false);
    });

    it("tests boxContainsPoint", () => {
      const r = new Box2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.boxContainsPoint(r, { x: 5, y: 5 })).toBe(true);
      expect(Collision2D.boxContainsPoint(r, { x: 10, y: 10 })).toBe(true);
      expect(Collision2D.boxContainsPoint(r, { x: 10.1, y: 5 })).toBe(false);

      expect(
        Collision2D.boxContainsPoint({ min: { x: 0, y: 0 }, max: { x: 4, y: 4 } }, { x: 2, y: 2 }),
      ).toBe(true);

      const empty = new Box2D().makeEmpty();
      expect(Collision2D.boxContainsPoint(empty, { x: 0, y: 0 })).toBe(false);
    });

    it("tests boxContainsBox", () => {
      const r = new Box2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.boxContainsBox(r, new Box2D({ x: 1, y: 1 }, { x: 9, y: 9 }))).toBe(true);
      expect(Collision2D.boxContainsBox(r, new Box2D({ x: 0, y: 0 }, { x: 10, y: 10 }))).toBe(true);
      expect(Collision2D.boxContainsBox(r, new Box2D({ x: -1, y: 0 }, { x: 5, y: 5 }))).toBe(false);
      expect(
        Collision2D.boxContainsBox(
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
          { min: { x: 1, y: 1 }, max: { x: 3, y: 3 } },
        ),
      ).toBe(true);

      const empty = new Box2D().makeEmpty();
      expect(Collision2D.boxContainsBox(empty, r)).toBe(false);
      expect(Collision2D.boxContainsBox(r, empty)).toBe(false);
    });

    it("tests boxContainsCircle", () => {
      const r = new Box2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.boxContainsCircle(r, new Circle({ x: 5, y: 5 }, 5))).toBe(true);
      expect(Collision2D.boxContainsCircle(r, new Circle({ x: 5, y: 5 }, 5.1))).toBe(false);
      expect(
        Collision2D.boxContainsCircle(
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
          { center: { x: 2, y: 2 }, radius: 2 },
        ),
      ).toBe(true);

      const emptyRect = new Box2D().makeEmpty();
      const emptyCircle = new Circle().makeEmpty();
      expect(Collision2D.boxContainsCircle(emptyRect, Circle.UNIT)).toBe(false);
      expect(Collision2D.boxContainsCircle(r, emptyCircle)).toBe(false);
    });
  });

  describe("intersection", () => {
    it("tests circleIntersectsCircle", () => {
      const c = new Circle({ x: 1, y: 2 }, 5);

      expect(Collision2D.circleIntersectsCircle(c, new Circle({ x: 9, y: 2 }, 3))).toBe(true); // tangent outside
      expect(Collision2D.circleIntersectsCircle(c, new Circle({ x: 9, y: 2 }, 2.99))).toBe(false);
      expect(Collision2D.circleIntersectsCircle(c, new Circle({ x: 1, y: 2 }, 1))).toBe(true);
      expect(
        Collision2D.circleIntersectsCircle(
          { center: { x: 0, y: 0 }, radius: 2 },
          { center: { x: 6, y: 0 }, radius: 2 },
        ),
      ).toBe(false);

      const empty = new Circle().makeEmpty();
      expect(Collision2D.circleIntersectsCircle(empty, c)).toBe(false);
      expect(Collision2D.circleIntersectsCircle(c, empty)).toBe(false);
    });

    it("tests circleIntersectsBox", () => {
      const r = new Box2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.circleIntersectsBox(new Circle({ x: 13, y: 5 }, 3), r)).toBe(true); // tangent on right edge
      expect(Collision2D.circleIntersectsBox(new Circle({ x: 13, y: 5 }, 2.9), r)).toBe(false);
      expect(Collision2D.circleIntersectsBox(new Circle({ x: 13, y: 14 }, 5), r)).toBe(true); // tangent at corner (10,10)
      expect(Collision2D.circleIntersectsBox(new Circle({ x: 13, y: 14 }, 4.9), r)).toBe(false);
      expect(
        Collision2D.circleIntersectsBox(
          { center: { x: 5, y: 2 }, radius: 1 },
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
        ),
      ).toBe(true);

      const emptyRect = new Box2D().makeEmpty();
      const emptyCircle = new Circle().makeEmpty();
      expect(Collision2D.circleIntersectsBox(Circle.UNIT, emptyRect)).toBe(false);
      expect(Collision2D.circleIntersectsBox(emptyCircle, r)).toBe(false);
    });

    it("tests boxIntersectsBox", () => {
      const r = new Box2D({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.boxIntersectsBox(r, new Box2D({ x: 10, y: 10 }, { x: 12, y: 12 }))).toBe(
        true,
      );
      expect(Collision2D.boxIntersectsBox(r, new Box2D({ x: 10.1, y: 0 }, { x: 12, y: 10 }))).toBe(
        false,
      );
      expect(
        Collision2D.boxIntersectsBox(
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
          { min: { x: 2, y: 2 }, max: { x: 6, y: 6 } },
        ),
      ).toBe(true);

      const empty = new Box2D().makeEmpty();
      expect(Collision2D.boxIntersectsBox(empty, r)).toBe(false);
      expect(Collision2D.boxIntersectsBox(r, empty)).toBe(false);
    });

    it("tests line, triangle, and ray containment", () => {
      const c = new Circle({ x: 0, y: 0 }, 5);
      const r = new Box2D({ x: -5, y: -5 }, { x: 5, y: 5 });
      const tri = new Triangle2D({ x: 0, y: 0 }, { x: 10, y: 0 }, { x: 0, y: 10 });
      const cwTri = tri.clone().flip();

      expect(
        Collision2D.circleContainsSegment(c, new Segment2D({ x: -3, y: 0 }, { x: 3, y: 4 })),
      ).toBe(true);
      expect(
        Collision2D.circleContainsSegment(c, new Segment2D({ x: 0, y: 0 }, { x: 6, y: 0 })),
      ).toBe(false);
      expect(
        Collision2D.circleContainsTriangle(
          c,
          new Triangle2D({ x: 0, y: 0 }, { x: 3, y: 0 }, { x: 0, y: 4 }),
        ),
      ).toBe(true);

      expect(
        Collision2D.boxContainsSegment(r, new Segment2D({ x: -5, y: 0 }, { x: 5, y: 5 })),
      ).toBe(true);
      expect(
        Collision2D.boxContainsTriangle(
          r,
          new Triangle2D({ x: -1, y: -1 }, { x: 4, y: 0 }, { x: 0, y: 5 }),
        ),
      ).toBe(true);

      expect(Collision2D.triangleContainsPoint(tri, { x: 2, y: 2 })).toBe(true);
      expect(Collision2D.triangleContainsPoint(cwTri, { x: 2, y: 2 })).toBe(true);
      expect(Collision2D.triangleContainsPoint(tri, { x: 5, y: 5 })).toBe(true); // on hypotenuse
      expect(Collision2D.triangleContainsPoint(tri, { x: 6, y: 6 })).toBe(false);

      expect(
        Collision2D.triangleContainsSegment(tri, new Segment2D({ x: 1, y: 1 }, { x: 4, y: 4 })),
      ).toBe(true);
      expect(
        Collision2D.triangleContainsTriangle(
          tri,
          new Triangle2D({ x: 1, y: 1 }, { x: 4, y: 1 }, { x: 1, y: 4 }),
        ),
      ).toBe(true);
      expect(Collision2D.triangleContainsCircle(tri, new Circle({ x: 2, y: 2 }, 1))).toBe(true);
      expect(Collision2D.triangleContainsCircle(tri, new Circle({ x: 2, y: 2 }, 2.5))).toBe(false);
      expect(Collision2D.triangleContainsBox(tri, new Box2D({ x: 1, y: 1 }, { x: 3, y: 3 }))).toBe(
        true,
      );
      expect(Collision2D.triangleContainsBox(tri, new Box2D({ x: 1, y: 1 }, { x: 6, y: 6 }))).toBe(
        false,
      );
    });

    it("tests segment, triangle, and ray intersections and hit points", () => {
      const s1 = new Segment2D({ x: 0, y: 0 }, { x: 4, y: 4 });
      const s2 = new Segment2D({ x: 0, y: 4 }, { x: 4, y: 0 });
      expect(Collision2D.segmentIntersectsSegment(s1, s2)).toBe(true);
      expect(Collision2D.segmentIntersectSegment(s1, s2)?.approxEquals({ x: 2, y: 2 })).toBe(true);
      expect(
        Collision2D.segmentIntersectsSegment(s1, new Segment2D({ x: 0, y: 1 }, { x: 3, y: 4 })),
      ).toBe(false);

      const c = new Circle({ x: 5, y: 0 }, 2);
      expect(
        Collision2D.segmentIntersectsCircle(new Segment2D({ x: 0, y: 0 }, { x: 4, y: 0 }), c),
      ).toBe(true);
      expect(
        Collision2D.segmentIntersectsCircle(new Segment2D({ x: 0, y: 3 }, { x: 10, y: 3 }), c),
      ).toBe(false);

      const r = new Box2D({ x: 2, y: -2 }, { x: 6, y: 2 });
      expect(
        Collision2D.segmentIntersectsBox(new Segment2D({ x: 0, y: 0 }, { x: 3, y: 0 }), r),
      ).toBe(true);
      expect(
        Collision2D.segmentIntersectsBox(new Segment2D({ x: 0, y: 3 }, { x: 10, y: 3 }), r),
      ).toBe(false);

      const tri = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 2, y: 4 });
      expect(
        Collision2D.segmentIntersectsTriangle(new Segment2D({ x: -1, y: 2 }, { x: 5, y: 2 }), tri),
      ).toBe(true);
      expect(Collision2D.triangleIntersectsCircle(tri, new Circle({ x: 5, y: 0 }, 1))).toBe(true);
      expect(Collision2D.triangleIntersectsCircle(tri, new Circle({ x: 6, y: 0 }, 1))).toBe(false);
      expect(
        Collision2D.triangleIntersectsBox(tri, new Box2D({ x: 1, y: 1 }, { x: 3, y: 3 })),
      ).toBe(true);
      expect(
        Collision2D.triangleIntersectsTriangle(
          tri,
          new Triangle2D({ x: 2, y: 2 }, { x: 6, y: 2 }, { x: 4, y: 6 }),
        ),
      ).toBe(true);
      expect(
        Collision2D.triangleIntersectsTriangle(
          tri,
          new Triangle2D({ x: 10, y: 0 }, { x: 12, y: 0 }, { x: 11, y: 2 }),
        ),
      ).toBe(false);

      // Ray hit-point queries
      const ray = new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 });
      const out = new Vec2();
      expect(Collision2D.rayIntersectsCircle(ray, c)).toBe(true);
      expect(Collision2D.rayIntersectCircle(ray, c, out)).toBe(out);
      expect(out.approxEquals({ x: 3, y: 0 })).toBe(true);

      // Ray starting inside circle returns exit point
      expect(
        Collision2D.rayIntersectCircle(new Ray2D({ x: 5, y: 0 }, { x: 1, y: 0 }), c)?.approxEquals({
          x: 7,
          y: 0,
        }),
      ).toBe(true);

      expect(Collision2D.rayIntersectsBox(ray, r)).toBe(true);
      expect(Collision2D.rayIntersectBox(ray, r)?.approxEquals({ x: 2, y: 0 })).toBe(true);

      expect(
        Collision2D.rayIntersectSegment(
          ray,
          new Segment2D({ x: 4, y: -2 }, { x: 4, y: 2 }),
        )?.approxEquals({ x: 4, y: 0 }),
      ).toBe(true);

      expect(
        Collision2D.rayIntersectTriangle(
          new Ray2D({ x: -2, y: 2 }, { x: 1, y: 0 }),
          tri,
        )?.approxEquals({ x: 1, y: 2 }),
      ).toBe(true);

      expect(
        Collision2D.rayIntersectRay(
          new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 }),
          new Ray2D({ x: 3, y: -2 }, { x: 0, y: 1 }),
        )?.approxEquals({ x: 3, y: 0 }),
      ).toBe(true);
      expect(
        Collision2D.rayIntersectsRay(
          new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 }),
          new Ray2D({ x: 3, y: 2 }, { x: 0, y: 1 }),
        ),
      ).toBe(false);
    });

    it("tests Capsule2D, Ellipse, and Polygon containment, intersections, and raycasts", () => {
      // Capsule2D
      const cap = new Capsule2D({ x: 0, y: 0 }, { x: 4, y: 0 }, 1);
      expect(Collision2D.capsuleContainsPoint(cap, { x: 2, y: 0.5 })).toBe(true);
      expect(Collision2D.capsuleContainsPoint(cap, { x: 2, y: 1.5 })).toBe(false);
      expect(Collision2D.capsuleContainsCircle(cap, new Circle({ x: 2, y: 0 }, 0.5))).toBe(true);
      expect(Collision2D.capsuleContainsCircle(cap, new Circle({ x: 2, y: 0 }, 1.5))).toBe(false);
      expect(Collision2D.circleContainsCapsule(new Circle({ x: 2, y: 0 }, 4), cap)).toBe(true);
      expect(Collision2D.boxContainsCapsule(new Box2D({ x: -2, y: -2 }, { x: 6, y: 2 }), cap)).toBe(
        true,
      );
      expect(Collision2D.capsuleIntersectsCircle(cap, new Circle({ x: 6, y: 0 }, 1))).toBe(true);
      expect(Collision2D.capsuleIntersectsCircle(cap, new Circle({ x: 7, y: 0 }, 1))).toBe(false);
      expect(
        Collision2D.capsuleIntersectsCapsule(cap, new Capsule2D({ x: 2, y: 2 }, { x: 2, y: 5 }, 1)),
      ).toBe(true);
      expect(
        Collision2D.capsuleIntersectsCapsule(cap, new Capsule2D({ x: 2, y: 3 }, { x: 2, y: 5 }, 1)),
      ).toBe(false);
      expect(
        Collision2D.capsuleIntersectsSegment(cap, new Segment2D({ x: 2, y: 0.5 }, { x: 2, y: 4 })),
      ).toBe(true);
      expect(
        Collision2D.capsuleIntersectsBox(cap, new Box2D({ x: 4.5, y: -1 }, { x: 6, y: 1 })),
      ).toBe(true);
      expect(
        Collision2D.rayIntersectCapsule(
          new Ray2D({ x: -3, y: 0 }, { x: 1, y: 0 }),
          cap,
        )?.approxEquals({ x: -1, y: 0 }),
      ).toBe(true);
      expect(
        Collision2D.rayIntersectCapsule(
          new Ray2D({ x: 2, y: 3 }, { x: 0, y: -1 }),
          cap,
        )?.approxEquals({ x: 2, y: 1 }),
      ).toBe(true);

      // Ellipse
      const ell = new Ellipse({ x: 0, y: 0 }, 4, 2, 0);
      expect(Collision2D.ellipseContainsPoint(ell, { x: 2, y: 1 })).toBe(true);
      expect(Collision2D.ellipseContainsPoint(ell, { x: 4, y: 1 })).toBe(false);
      expect(Collision2D.boxContainsEllipse(new Box2D({ x: -4, y: -2 }, { x: 4, y: 2 }), ell)).toBe(
        true,
      );
      expect(Collision2D.ellipseIntersectsCircle(ell, new Circle({ x: 5, y: 0 }, 1))).toBe(true);
      expect(Collision2D.ellipseIntersectsCircle(ell, new Circle({ x: 6, y: 0 }, 1))).toBe(false);
      expect(
        Collision2D.ellipseIntersectsSegment(ell, new Segment2D({ x: -5, y: 1 }, { x: 5, y: 1 })),
      ).toBe(true);
      expect(Collision2D.ellipseIntersectsBox(ell, new Box2D({ x: 3, y: 0 }, { x: 6, y: 2 }))).toBe(
        true,
      );
      expect(
        Collision2D.rayIntersectEllipse(
          new Ray2D({ x: -6, y: 0 }, { x: 1, y: 0 }),
          ell,
        )?.approxEquals({ x: -4, y: 0 }),
      ).toBe(true);

      // Polygon
      const poly = Polygon.fromBox(new Box2D({ x: 0, y: 0 }, { x: 4, y: 4 }));
      expect(Collision2D.polygonContainsPoint(poly, { x: 2, y: 2 })).toBe(true);
      expect(Collision2D.polygonContainsPoint(poly, { x: 5, y: 2 })).toBe(false);
      expect(Collision2D.polygonContainsCircle(poly, new Circle({ x: 2, y: 2 }, 1))).toBe(true);
      expect(
        Collision2D.boxContainsPolygon(new Box2D({ x: -1, y: -1 }, { x: 5, y: 5 }), poly),
      ).toBe(true);
      expect(Collision2D.circleContainsPolygon(new Circle({ x: 2, y: 2 }, 4), poly)).toBe(true);
      expect(Collision2D.polygonIntersectsCircle(poly, new Circle({ x: 5, y: 2 }, 1))).toBe(true);
      expect(
        Collision2D.polygonIntersectsSegment(poly, new Segment2D({ x: -1, y: 2 }, { x: 5, y: 2 })),
      ).toBe(true);
      expect(
        Collision2D.polygonIntersectsBox(poly, new Box2D({ x: 3, y: 3 }, { x: 6, y: 6 })),
      ).toBe(true);
      expect(
        Collision2D.polygonIntersectsPolygon(
          poly,
          Polygon.fromBox(new Box2D({ x: 3, y: 1 }, { x: 6, y: 3 })),
        ),
      ).toBe(true);
      expect(
        Collision2D.polygonIntersectsPolygon(
          poly,
          Polygon.fromBox(new Box2D({ x: 5, y: 1 }, { x: 6, y: 3 })),
        ),
      ).toBe(false);
      expect(
        Collision2D.rayIntersectPolygon(
          new Ray2D({ x: -2, y: 2 }, { x: 1, y: 0 }),
          poly,
        )?.approxEquals({ x: 0, y: 2 }),
      ).toBe(true);
    });

    it("tests infinite Line2D intersections and hit points", () => {
      // Line vs Line (intersecting, parallel disjoint, coincident)
      const lx = new Line2D({ x: 10, y: 0 }, { x: 1, y: 0 });
      const ly = new Line2D({ x: 3, y: 10 }, { x: 0, y: 1 });
      expect(Collision2D.lineIntersectsLine(lx, ly)).toBe(true);
      expect(Collision2D.lineIntersectLine(lx, ly)?.approxEquals({ x: 3, y: 0 })).toBe(true);
      expect(Collision2D.lineIntersectsLine(lx, new Line2D({ x: 0, y: 2 }, { x: 1, y: 0 }))).toBe(
        false,
      );
      expect(Collision2D.lineIntersectsLine(lx, new Line2D({ x: -5, y: 0 }, { x: -1, y: 0 }))).toBe(
        true,
      );

      // Line vs Segment (hit at negative t and miss)
      expect(
        Collision2D.lineIntersectSegment(
          lx,
          new Segment2D({ x: -4, y: -2 }, { x: -4, y: 2 }),
        )?.approxEquals({ x: -4, y: 0 }),
      ).toBe(true);
      expect(
        Collision2D.lineIntersectsSegment(lx, new Segment2D({ x: -4, y: 1 }, { x: -4, y: 3 })),
      ).toBe(false);

      // Line vs Ray
      expect(
        Collision2D.lineIntersectRay(lx, new Ray2D({ x: -2, y: -5 }, { x: 0, y: 1 }))?.approxEquals(
          { x: -2, y: 0 },
        ),
      ).toBe(true);
      expect(Collision2D.lineIntersectsRay(lx, new Ray2D({ x: -2, y: 5 }, { x: 0, y: 1 }))).toBe(
        false,
      );

      // Line vs Circle (origin past circle -> negative t still hits!)
      const c = new Circle({ x: 5, y: 0 }, 2);
      expect(Collision2D.lineIntersectsCircle(lx, c)).toBe(true);
      expect(Collision2D.lineIntersectCircle(lx, c)?.approxEquals({ x: 3, y: 0 })).toBe(true);
      expect(Collision2D.lineIntersectsCircle(new Line2D({ x: 0, y: 3 }, { x: 1, y: 0 }), c)).toBe(
        false,
      );

      // Line vs Box (origin past box -> negative t still hits!)
      const r = new Box2D({ x: 2, y: -2 }, { x: 6, y: 2 });
      expect(Collision2D.lineIntersectsBox(lx, r)).toBe(true);
      expect(Collision2D.lineIntersectBox(lx, r)?.approxEquals({ x: 2, y: 0 })).toBe(true);
      expect(Collision2D.lineIntersectsBox(new Line2D({ x: 0, y: 3 }, { x: 1, y: 0 }), r)).toBe(
        false,
      );

      // Line vs Triangle
      const tri = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 2, y: 4 });
      const lTri = new Line2D({ x: 10, y: 2 }, { x: 1, y: 0 });
      expect(Collision2D.lineIntersectsTriangle(lTri, tri)).toBe(true);
      expect(Collision2D.lineIntersectTriangle(lTri, tri)?.approxEquals({ x: 1, y: 2 })).toBe(true);
      expect(
        Collision2D.lineIntersectsTriangle(new Line2D({ x: 0, y: 5 }, { x: 1, y: 0 }), tri),
      ).toBe(false);

      // Line vs Capsule2D
      const cap = new Capsule2D({ x: 0, y: 0 }, { x: 4, y: 0 }, 1);
      expect(Collision2D.lineIntersectsCapsule(lx, cap)).toBe(true);
      expect(Collision2D.lineIntersectCapsule(lx, cap)?.approxEquals({ x: -1, y: 0 })).toBe(true);
      expect(
        Collision2D.lineIntersectsCapsule(new Line2D({ x: 0, y: 2 }, { x: 1, y: 0 }), cap),
      ).toBe(false);

      // Line vs Ellipse
      const ell = new Ellipse({ x: 0, y: 0 }, 4, 2, 0);
      expect(Collision2D.lineIntersectsEllipse(lx, ell)).toBe(true);
      expect(Collision2D.lineIntersectEllipse(lx, ell)?.approxEquals({ x: -4, y: 0 })).toBe(true);
      expect(
        Collision2D.lineIntersectsEllipse(new Line2D({ x: 0, y: 3 }, { x: 1, y: 0 }), ell),
      ).toBe(false);

      // Line vs Polygon
      const poly = Polygon.fromBox(new Box2D({ x: 0, y: 0 }, { x: 4, y: 4 }));
      const lPoly = new Line2D({ x: 10, y: 2 }, { x: 1, y: 0 });
      expect(Collision2D.lineIntersectsPolygon(lPoly, poly)).toBe(true);
      expect(Collision2D.lineIntersectPolygon(lPoly, poly)?.approxEquals({ x: 0, y: 2 })).toBe(
        true,
      );
      expect(
        Collision2D.lineIntersectsPolygon(new Line2D({ x: 0, y: 5 }, { x: 1, y: 0 }), poly),
      ).toBe(false);
    });
  });
});
