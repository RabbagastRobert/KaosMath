import { describe, expect, it } from "vitest";

import { Collision3D } from "../../src/collision/Collision3D.js";
import { Cuboid } from "../../src/geometry/Cuboid.js";
import { Sphere } from "../../src/geometry/Sphere.js";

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
  });
});
