import { describe, expect, it } from "vitest";

import { Polygon2D } from "../../src/geometry/Polygon2D.js";
import { Rect } from "../../src/geometry/Rect.js";
import { Mat3 } from "../../src/matrix/Mat3.js";
import { Transform2D } from "../../src/transform/Transform2D.js";

describe("Polygon2D", () => {
  it("constructs, computes metrics, winding, bounds, and buffer interop", () => {
    const empty = new Polygon2D();
    expect(empty.isEmpty()).toBe(true);
    expect(empty.equals(Polygon2D.EMPTY)).toBe(true);
    expect(Object.isFrozen(Polygon2D.EMPTY)).toBe(true);
    expect(empty.area()).toBe(0);
    expect(empty.perimeter()).toBe(0);
    expect(empty.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);

    const rectPoly = Polygon2D.fromRect(new Rect({ x: 0, y: 0 }, { x: 4, y: 2 }));
    expect(rectPoly.vertexCount()).toBe(4);
    expect(rectPoly.isCounterClockwise()).toBe(true);
    expect(rectPoly.isClockwise()).toBe(false);
    expect(rectPoly.isConvex()).toBe(true);
    expect(rectPoly.signedArea()).toBeCloseTo(8);
    expect(rectPoly.area()).toBeCloseTo(8);
    expect(rectPoly.perimeter()).toBeCloseTo(12);
    expect(rectPoly.getCentroid()).toEqual({ x: 2, y: 1 });

    const bounds = rectPoly.getBounds();
    expect(bounds.min).toEqual({ x: 0, y: 0 });
    expect(bounds.max).toEqual({ x: 4, y: 2 });

    rectPoly.makeCW();
    expect(rectPoly.isClockwise()).toBe(true);
    expect(rectPoly.signedArea()).toBeCloseTo(-8);
    rectPoly.makeCCW();
    expect(rectPoly.isCounterClockwise()).toBe(true);

    const arr = rectPoly.toArray();
    expect(arr).toEqual([0, 0, 4, 0, 4, 2, 0, 2]);
    expect(Polygon2D.fromArray(arr).equals(rectPoly)).toBe(true);

    const hex = Polygon2D.fromRegular({ x: 0, y: 0 }, 2, 6);
    expect(hex.vertexCount()).toBe(6);
    expect(hex.isConvex()).toBe(true);
    expect(hex.area()).toBeCloseTo(((3 * Math.sqrt(3)) / 2) * 4);
  });

  it("supports convex hull, concave ear-clipping triangulation, transforms, and spatial queries", () => {
    // Convex hull with interior and collinear points
    const hull = Polygon2D.fromConvexHull([
      { x: 0, y: 0 },
      { x: 2, y: 0 },
      { x: 4, y: 0 },
      { x: 4, y: 4 },
      { x: 2, y: 2 },
      { x: 1, y: 3 },
      { x: 0, y: 4 },
    ]);
    expect(hull.vertexCount()).toBe(4);
    expect(hull.isConvex()).toBe(true);
    expect(hull.isCounterClockwise()).toBe(true);
    expect(hull.area()).toBeCloseTo(16);

    // Concave L-shaped polygon: area = 4*4 - 2*2 = 12
    const lShape = new Polygon2D([
      { x: 0, y: 0 },
      { x: 4, y: 0 },
      { x: 4, y: 2 },
      { x: 2, y: 2 },
      { x: 2, y: 4 },
      { x: 0, y: 4 },
    ]);
    expect(lShape.isConvex()).toBe(false);
    expect(lShape.area()).toBeCloseTo(12);

    const tris = lShape.triangulate();
    expect(tris.length).toBe(4);
    const triAreaSum = tris.reduce((acc, t) => acc + t.area(), 0);
    expect(triAreaSum).toBeCloseTo(12);

    // Concave spatial queries
    expect(lShape.signedDistanceToPoint({ x: 1, y: 1 })).toBeCloseTo(-1);
    expect(lShape.signedDistanceToPoint({ x: 3, y: 3 })).toBeCloseTo(1); // outside in concave notch
    expect(lShape.distanceToPoint({ x: 1, y: 1 })).toBe(0);
    expect(lShape.distanceToPoint({ x: 3, y: 3 })).toBeCloseTo(1);
    expect(lShape.clampPoint({ x: 1, y: 1 })).toEqual({ x: 1, y: 1 });
    expect(lShape.clampPoint({ x: 5, y: 1 })).toEqual({ x: 4, y: 1 });

    // Transforms
    const moved = Polygon2D.transformByTransform2D(
      Polygon2D.fromRect(new Rect({ x: 0, y: 0 }, { x: 2, y: 2 })),
      new Transform2D({ x: 10, y: 5 }, 0, { x: 2, y: 2 }),
    );
    expect(moved.area()).toBeCloseTo(16);
    expect(moved.getBounds().min).toEqual({ x: 10, y: 5 });

    const matMoved = Polygon2D.transformByMat3(lShape, Mat3.fromTranslation(1, 2));
    expect(matMoved.vertices[0]).toEqual({ x: 1, y: 2 });

    expect(lShape.isFinite()).toBe(true);
    expect(lShape.toString()).toContain("Polygon2D(");
  });
});
