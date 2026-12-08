import { describe, expect, it } from "vitest";

import { Collision2D } from "../../src/collision/Collision2D.js";
import { Capsule2D } from "../../src/geometry/Capsule2D.js";
import { Circle } from "../../src/geometry/Circle.js";
import { Ellipse } from "../../src/geometry/Ellipse.js";
import { Line2D } from "../../src/geometry/Line2D.js";
import { Polygon2D } from "../../src/geometry/Polygon2D.js";
import { Ray2D } from "../../src/geometry/Ray2D.js";
import { Rect } from "../../src/geometry/Rect.js";
import { Triangle2D } from "../../src/geometry/Triangle2D.js";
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

    it("tests circleContainsRect", () => {
      const c = new Circle({ x: 0, y: 0 }, 5);

      // Strictly inside
      expect(Collision2D.circleContainsRect(c, new Rect({ x: -2, y: -2 }, { x: 2, y: 2 }))).toBe(
        true,
      );
      // All 4 corners on perimeter (3^2 + 4^2 = 5^2)
      expect(Collision2D.circleContainsRect(c, new Rect({ x: -3, y: -4 }, { x: 3, y: 4 }))).toBe(
        true,
      );
      // Off-center rect with farthest corner on perimeter
      expect(Collision2D.circleContainsRect(c, new Rect({ x: 1, y: 1 }, { x: 3, y: 4 }))).toBe(
        true,
      );
      // One corner protrudes outside
      expect(Collision2D.circleContainsRect(c, new Rect({ x: -3, y: -4 }, { x: 3.01, y: 4 }))).toBe(
        false,
      );
      expect(Collision2D.circleContainsRect(c, new Rect({ x: -4, y: -4 }, { x: 3, y: 4 }))).toBe(
        false,
      );
      // Zero-area rect (point) inside and outside
      expect(Collision2D.circleContainsRect(c, new Rect({ x: 5, y: 0 }, { x: 5, y: 0 }))).toBe(
        true,
      );
      expect(Collision2D.circleContainsRect(c, new Rect({ x: 5.1, y: 0 }, { x: 5.1, y: 0 }))).toBe(
        false,
      );

      // Structural inputs
      expect(
        Collision2D.circleContainsRect(
          { center: { x: 10, y: 10 }, radius: 5 },
          { min: { x: 7, y: 6 }, max: { x: 13, y: 14 } },
        ),
      ).toBe(true);

      const emptyCircle = new Circle().makeEmpty();
      const emptyRect = new Rect().makeEmpty();
      expect(Collision2D.circleContainsRect(emptyCircle, Rect.UNIT)).toBe(false);
      expect(Collision2D.circleContainsRect(c, emptyRect)).toBe(false);
    });

    it("tests rectContainsPoint", () => {
      const r = new Rect({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.rectContainsPoint(r, { x: 5, y: 5 })).toBe(true);
      expect(Collision2D.rectContainsPoint(r, { x: 10, y: 10 })).toBe(true);
      expect(Collision2D.rectContainsPoint(r, { x: 10.1, y: 5 })).toBe(false);

      expect(
        Collision2D.rectContainsPoint({ min: { x: 0, y: 0 }, max: { x: 4, y: 4 } }, { x: 2, y: 2 }),
      ).toBe(true);

      const empty = new Rect().makeEmpty();
      expect(Collision2D.rectContainsPoint(empty, { x: 0, y: 0 })).toBe(false);
    });

    it("tests rectContainsRect", () => {
      const r = new Rect({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.rectContainsRect(r, new Rect({ x: 1, y: 1 }, { x: 9, y: 9 }))).toBe(true);
      expect(Collision2D.rectContainsRect(r, new Rect({ x: 0, y: 0 }, { x: 10, y: 10 }))).toBe(
        true,
      );
      expect(Collision2D.rectContainsRect(r, new Rect({ x: -1, y: 0 }, { x: 5, y: 5 }))).toBe(
        false,
      );
      expect(
        Collision2D.rectContainsRect(
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
          { min: { x: 1, y: 1 }, max: { x: 3, y: 3 } },
        ),
      ).toBe(true);

      const empty = new Rect().makeEmpty();
      expect(Collision2D.rectContainsRect(empty, r)).toBe(false);
      expect(Collision2D.rectContainsRect(r, empty)).toBe(false);
    });

    it("tests rectContainsCircle", () => {
      const r = new Rect({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.rectContainsCircle(r, new Circle({ x: 5, y: 5 }, 5))).toBe(true);
      expect(Collision2D.rectContainsCircle(r, new Circle({ x: 5, y: 5 }, 5.1))).toBe(false);
      expect(
        Collision2D.rectContainsCircle(
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
          { center: { x: 2, y: 2 }, radius: 2 },
        ),
      ).toBe(true);

      const emptyRect = new Rect().makeEmpty();
      const emptyCircle = new Circle().makeEmpty();
      expect(Collision2D.rectContainsCircle(emptyRect, Circle.UNIT)).toBe(false);
      expect(Collision2D.rectContainsCircle(r, emptyCircle)).toBe(false);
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

    it("tests circleIntersectsRect", () => {
      const r = new Rect({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.circleIntersectsRect(new Circle({ x: 13, y: 5 }, 3), r)).toBe(true); // tangent on right edge
      expect(Collision2D.circleIntersectsRect(new Circle({ x: 13, y: 5 }, 2.9), r)).toBe(false);
      expect(Collision2D.circleIntersectsRect(new Circle({ x: 13, y: 14 }, 5), r)).toBe(true); // tangent at corner (10,10)
      expect(Collision2D.circleIntersectsRect(new Circle({ x: 13, y: 14 }, 4.9), r)).toBe(false);
      expect(
        Collision2D.circleIntersectsRect(
          { center: { x: 5, y: 2 }, radius: 1 },
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
        ),
      ).toBe(true);

      const emptyRect = new Rect().makeEmpty();
      const emptyCircle = new Circle().makeEmpty();
      expect(Collision2D.circleIntersectsRect(Circle.UNIT, emptyRect)).toBe(false);
      expect(Collision2D.circleIntersectsRect(emptyCircle, r)).toBe(false);
    });

    it("tests rectIntersectsRect", () => {
      const r = new Rect({ x: 0, y: 0 }, { x: 10, y: 10 });

      expect(Collision2D.rectIntersectsRect(r, new Rect({ x: 10, y: 10 }, { x: 12, y: 12 }))).toBe(
        true,
      );
      expect(Collision2D.rectIntersectsRect(r, new Rect({ x: 10.1, y: 0 }, { x: 12, y: 10 }))).toBe(
        false,
      );
      expect(
        Collision2D.rectIntersectsRect(
          { min: { x: 0, y: 0 }, max: { x: 4, y: 4 } },
          { min: { x: 2, y: 2 }, max: { x: 6, y: 6 } },
        ),
      ).toBe(true);

      const empty = new Rect().makeEmpty();
      expect(Collision2D.rectIntersectsRect(empty, r)).toBe(false);
      expect(Collision2D.rectIntersectsRect(r, empty)).toBe(false);
    });

    it("tests line, triangle, and ray containment", () => {
      const c = new Circle({ x: 0, y: 0 }, 5);
      const r = new Rect({ x: -5, y: -5 }, { x: 5, y: 5 });
      const tri = new Triangle2D({ x: 0, y: 0 }, { x: 10, y: 0 }, { x: 0, y: 10 });
      const cwTri = tri.clone().flip();

      expect(Collision2D.circleContainsLine(c, new Line2D({ x: -3, y: 0 }, { x: 3, y: 4 }))).toBe(
        true,
      );
      expect(Collision2D.circleContainsLine(c, new Line2D({ x: 0, y: 0 }, { x: 6, y: 0 }))).toBe(
        false,
      );
      expect(
        Collision2D.circleContainsTriangle(
          c,
          new Triangle2D({ x: 0, y: 0 }, { x: 3, y: 0 }, { x: 0, y: 4 }),
        ),
      ).toBe(true);

      expect(Collision2D.rectContainsLine(r, new Line2D({ x: -5, y: 0 }, { x: 5, y: 5 }))).toBe(
        true,
      );
      expect(
        Collision2D.rectContainsTriangle(
          r,
          new Triangle2D({ x: -1, y: -1 }, { x: 4, y: 0 }, { x: 0, y: 5 }),
        ),
      ).toBe(true);

      expect(Collision2D.triangleContainsPoint(tri, { x: 2, y: 2 })).toBe(true);
      expect(Collision2D.triangleContainsPoint(cwTri, { x: 2, y: 2 })).toBe(true);
      expect(Collision2D.triangleContainsPoint(tri, { x: 5, y: 5 })).toBe(true); // on hypotenuse
      expect(Collision2D.triangleContainsPoint(tri, { x: 6, y: 6 })).toBe(false);

      expect(
        Collision2D.triangleContainsLine(tri, new Line2D({ x: 1, y: 1 }, { x: 4, y: 4 })),
      ).toBe(true);
      expect(
        Collision2D.triangleContainsTriangle(
          tri,
          new Triangle2D({ x: 1, y: 1 }, { x: 4, y: 1 }, { x: 1, y: 4 }),
        ),
      ).toBe(true);
      expect(Collision2D.triangleContainsCircle(tri, new Circle({ x: 2, y: 2 }, 1))).toBe(true);
      expect(Collision2D.triangleContainsCircle(tri, new Circle({ x: 2, y: 2 }, 2.5))).toBe(false);
      expect(Collision2D.triangleContainsRect(tri, new Rect({ x: 1, y: 1 }, { x: 3, y: 3 }))).toBe(
        true,
      );
      expect(Collision2D.triangleContainsRect(tri, new Rect({ x: 1, y: 1 }, { x: 6, y: 6 }))).toBe(
        false,
      );
    });

    it("tests line, triangle, and ray intersections and hit points", () => {
      const l1 = new Line2D({ x: 0, y: 0 }, { x: 4, y: 4 });
      const l2 = new Line2D({ x: 0, y: 4 }, { x: 4, y: 0 });
      expect(Collision2D.lineIntersectsLine(l1, l2)).toBe(true);
      expect(Collision2D.lineIntersectLine(l1, l2)?.approxEquals({ x: 2, y: 2 })).toBe(true);
      expect(Collision2D.lineIntersectsLine(l1, new Line2D({ x: 0, y: 1 }, { x: 3, y: 4 }))).toBe(
        false,
      );

      const c = new Circle({ x: 5, y: 0 }, 2);
      expect(Collision2D.lineIntersectsCircle(new Line2D({ x: 0, y: 0 }, { x: 4, y: 0 }), c)).toBe(
        true,
      );
      expect(Collision2D.lineIntersectsCircle(new Line2D({ x: 0, y: 3 }, { x: 10, y: 3 }), c)).toBe(
        false,
      );

      const r = new Rect({ x: 2, y: -2 }, { x: 6, y: 2 });
      expect(Collision2D.lineIntersectsRect(new Line2D({ x: 0, y: 0 }, { x: 3, y: 0 }), r)).toBe(
        true,
      );
      expect(Collision2D.lineIntersectsRect(new Line2D({ x: 0, y: 3 }, { x: 10, y: 3 }), r)).toBe(
        false,
      );

      const tri = new Triangle2D({ x: 0, y: 0 }, { x: 4, y: 0 }, { x: 2, y: 4 });
      expect(
        Collision2D.lineIntersectsTriangle(new Line2D({ x: -1, y: 2 }, { x: 5, y: 2 }), tri),
      ).toBe(true);
      expect(Collision2D.triangleIntersectsCircle(tri, new Circle({ x: 5, y: 0 }, 1))).toBe(true);
      expect(Collision2D.triangleIntersectsCircle(tri, new Circle({ x: 6, y: 0 }, 1))).toBe(false);
      expect(
        Collision2D.triangleIntersectsRect(tri, new Rect({ x: 1, y: 1 }, { x: 3, y: 3 })),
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

      expect(Collision2D.rayIntersectsRect(ray, r)).toBe(true);
      expect(Collision2D.rayIntersectRect(ray, r)?.approxEquals({ x: 2, y: 0 })).toBe(true);

      expect(
        Collision2D.rayIntersectLine(
          ray,
          new Line2D({ x: 4, y: -2 }, { x: 4, y: 2 }),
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

    it("tests Capsule2D, Ellipse, and Polygon2D containment, intersections, and raycasts", () => {
      // Capsule2D
      const cap = new Capsule2D({ x: 0, y: 0 }, { x: 4, y: 0 }, 1);
      expect(Collision2D.capsuleContainsPoint(cap, { x: 2, y: 0.5 })).toBe(true);
      expect(Collision2D.capsuleContainsPoint(cap, { x: 2, y: 1.5 })).toBe(false);
      expect(Collision2D.capsuleContainsCircle(cap, new Circle({ x: 2, y: 0 }, 0.5))).toBe(true);
      expect(Collision2D.capsuleContainsCircle(cap, new Circle({ x: 2, y: 0 }, 1.5))).toBe(false);
      expect(Collision2D.circleContainsCapsule(new Circle({ x: 2, y: 0 }, 4), cap)).toBe(true);
      expect(Collision2D.rectContainsCapsule(new Rect({ x: -2, y: -2 }, { x: 6, y: 2 }), cap)).toBe(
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
        Collision2D.capsuleIntersectsLine(cap, new Line2D({ x: 2, y: 0.5 }, { x: 2, y: 4 })),
      ).toBe(true);
      expect(
        Collision2D.capsuleIntersectsRect(cap, new Rect({ x: 4.5, y: -1 }, { x: 6, y: 1 })),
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
      expect(Collision2D.rectContainsEllipse(new Rect({ x: -4, y: -2 }, { x: 4, y: 2 }), ell)).toBe(
        true,
      );
      expect(Collision2D.ellipseIntersectsCircle(ell, new Circle({ x: 5, y: 0 }, 1))).toBe(true);
      expect(Collision2D.ellipseIntersectsCircle(ell, new Circle({ x: 6, y: 0 }, 1))).toBe(false);
      expect(
        Collision2D.ellipseIntersectsLine(ell, new Line2D({ x: -5, y: 1 }, { x: 5, y: 1 })),
      ).toBe(true);
      expect(Collision2D.ellipseIntersectsRect(ell, new Rect({ x: 3, y: 0 }, { x: 6, y: 2 }))).toBe(
        true,
      );
      expect(
        Collision2D.rayIntersectEllipse(
          new Ray2D({ x: -6, y: 0 }, { x: 1, y: 0 }),
          ell,
        )?.approxEquals({ x: -4, y: 0 }),
      ).toBe(true);

      // Polygon2D
      const poly = Polygon2D.fromRect(new Rect({ x: 0, y: 0 }, { x: 4, y: 4 }));
      expect(Collision2D.polygonContainsPoint(poly, { x: 2, y: 2 })).toBe(true);
      expect(Collision2D.polygonContainsPoint(poly, { x: 5, y: 2 })).toBe(false);
      expect(Collision2D.polygonContainsCircle(poly, new Circle({ x: 2, y: 2 }, 1))).toBe(true);
      expect(
        Collision2D.rectContainsPolygon(new Rect({ x: -1, y: -1 }, { x: 5, y: 5 }), poly),
      ).toBe(true);
      expect(Collision2D.circleContainsPolygon(new Circle({ x: 2, y: 2 }, 4), poly)).toBe(true);
      expect(Collision2D.polygonIntersectsCircle(poly, new Circle({ x: 5, y: 2 }, 1))).toBe(true);
      expect(
        Collision2D.polygonIntersectsLine(poly, new Line2D({ x: -1, y: 2 }, { x: 5, y: 2 })),
      ).toBe(true);
      expect(
        Collision2D.polygonIntersectsRect(poly, new Rect({ x: 3, y: 3 }, { x: 6, y: 6 })),
      ).toBe(true);
      expect(
        Collision2D.polygonIntersectsPolygon(
          poly,
          Polygon2D.fromRect(new Rect({ x: 3, y: 1 }, { x: 6, y: 3 })),
        ),
      ).toBe(true);
      expect(
        Collision2D.polygonIntersectsPolygon(
          poly,
          Polygon2D.fromRect(new Rect({ x: 5, y: 1 }, { x: 6, y: 3 })),
        ),
      ).toBe(false);
      expect(
        Collision2D.rayIntersectPolygon(
          new Ray2D({ x: -2, y: 2 }, { x: 1, y: 0 }),
          poly,
        )?.approxEquals({ x: 0, y: 2 }),
      ).toBe(true);
    });
  });
});
