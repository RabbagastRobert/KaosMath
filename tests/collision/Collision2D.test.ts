import { describe, expect, it } from "vitest";

import { Collision2D } from "../../src/collision/Collision2D.js";
import { Circle } from "../../src/geometry/Circle.js";
import { Rect } from "../../src/geometry/Rect.js";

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
  });
});
