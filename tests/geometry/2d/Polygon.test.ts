import { describe, expect, it } from "vitest";

import { AABB2D } from "../../../src/geometry/2d/AABB2D.js";
import { Polygon } from "../../../src/geometry/2d/Polygon.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Vec2 } from "../../../src/linear/Vec2.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";

describe("Polygon", () => {
  describe("construction and constants", () => {
    it("defaults to empty and exposes deeply frozen EMPTY constant", () => {
      const p = new Polygon();
      expect(p.isEmpty()).toBe(true);
      expect(Polygon.isEmpty(p)).toBe(true);
      expect(p.vertexCount()).toBe(0);
      expect(p.equals(Polygon.EMPTY)).toBe(true);
      expect(Polygon.EPSILON).toBeGreaterThan(0);

      expect(Object.isFrozen(Polygon.EMPTY)).toBe(true);
      expect(Object.isFrozen(Polygon.EMPTY.vertices)).toBe(true);
    });

    it("deep-copies constructor vertices", () => {
      const v0 = new Vec2(0, 0);
      const v1 = new Vec2(2, 0);
      const v2 = new Vec2(0, 2);
      const p = new Polygon([v0, v1, v2]);
      v0.set(99, 99);
      expect(p.vertices[0]).toEqual({ x: 0, y: 0 });
      expect(p.vertexCount()).toBe(3);
    });
  });

  describe("setters, clearing, copying, cloning, and builders", () => {
    it("supports set (reusing/growing/shrinking slots), clear, makeEmpty, copy, clone, and static from", () => {
      const p = new Polygon([
        { x: 0, y: 0 },
        { x: 1, y: 0 },
        { x: 1, y: 1 },
      ]);
      // Reuse existing Vec2 slots when shrinking and growing
      expect(p.set([{ x: 5, y: 6 }])).toBe(p);
      expect(p.vertexCount()).toBe(1);
      expect(p.vertices[0]).toEqual({ x: 5, y: 6 });

      p.set([
        { x: 0, y: 0 },
        { x: 2, y: 0 },
        { x: 2, y: 2 },
        { x: 0, y: 2 },
      ]);
      expect(p.vertexCount()).toBe(4);

      const cloned = p.clone();
      expect(cloned).not.toBe(p);
      expect(cloned.equals(p)).toBe(true);
      cloned.vertices[0].set(99, 99);
      expect(p.vertices[0]).toEqual({ x: 0, y: 0 });

      expect(p.clear()).toBe(p);
      expect(p.isEmpty()).toBe(true);

      expect(p.copy(cloned)).toBe(p);
      expect(p.equals(cloned)).toBe(true);
      expect(p.makeEmpty()).toBe(p);
      expect(p.isEmpty()).toBe(true);

      const out = new Polygon();
      expect(Polygon.from(cloned, out)).toBe(out);
      expect(out.equals(cloned)).toBe(true);
      expect(Polygon.from(cloned).equals(cloned)).toBe(true);
    });

    it("supports fromRegular and fromAABB including invalid/empty inputs and slot reuse", () => {
      const hex = Polygon.fromRegular({ x: 0, y: 0 }, 2, 6);
      expect(hex.vertexCount()).toBe(6);
      expect(hex.isConvex()).toBe(true);
      expect(hex.isCounterClockwise()).toBe(true);
      expect(hex.area()).toBeCloseTo(((3 * Math.sqrt(3)) / 2) * 4);

      // Reusing existing vertex slots and custom startAngle
      hex.fromRegular({ x: 1, y: 2 }, 1, 4.9, Math.PI / 4);
      expect(hex.vertexCount()).toBe(4);
      expect(hex.getCentroid().approxEquals({ x: 1, y: 2 })).toBe(true);

      // Invalid sides or negative radius -> empty
      expect(Polygon.fromRegular({ x: 0, y: 0 }, 2, 2).isEmpty()).toBe(true);
      expect(Polygon.fromRegular({ x: 0, y: 0 }, -1, 5).isEmpty()).toBe(true);

      // fromAABB normal, slot reuse, and empty
      const rect = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 2 }));
      expect(rect.vertexCount()).toBe(4);
      expect(rect.isCounterClockwise()).toBe(true);
      expect(rect.area()).toBeCloseTo(8);
      // Reuse existing 4 slots
      rect.fromAABB(new AABB2D({ x: 1, y: 1 }, { x: 3, y: 5 }));
      expect(rect.vertices[0]).toEqual({ x: 1, y: 1 });
      expect(rect.vertices[2]).toEqual({ x: 3, y: 5 });

      expect(Polygon.fromAABB(new AABB2D().makeEmpty()).isEmpty()).toBe(true);
    });

    it("supports fromConvexHull for empty, 1, 2, duplicate, collinear, and general point sets", () => {
      expect(Polygon.fromConvexHull([]).isEmpty()).toBe(true);

      const one = Polygon.fromConvexHull([
        { x: 2, y: 3 },
        { x: 2, y: 3 },
      ]);
      expect(one.vertexCount()).toBe(1);
      expect(one.vertices[0]).toEqual({ x: 2, y: 3 });

      const two = Polygon.fromConvexHull([
        { x: 4, y: 0 },
        { x: 0, y: 0 },
        { x: 0, y: 0 },
      ]);
      expect(two.vertexCount()).toBe(2);

      const hull = Polygon.fromConvexHull([
        { x: 0, y: 0 },
        { x: 2, y: 0 },
        { x: 4, y: 0 },
        { x: 4, y: 4 },
        { x: 2, y: 2 },
        { x: 1, y: 3 },
        { x: 0, y: 4 },
        { x: 4, y: 0 },
      ]);
      expect(hull.vertexCount()).toBe(4);
      expect(hull.isConvex()).toBe(true);
      expect(hull.isCounterClockwise()).toBe(true);
      expect(hull.area()).toBeCloseTo(16);
    });
  });

  describe("array serialization", () => {
    it("round-trips toArray and fromArray with default, non-zero offset, and explicit count", () => {
      const rect = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 2 }));
      expect(rect.toArray()).toEqual([0, 0, 4, 0, 4, 2, 0, 2]);

      const buf = new Float32Array(12);
      expect(rect.toArray(buf, 2)).toBe(buf);
      expect(Array.from(buf.slice(2, 10))).toEqual([0, 0, 4, 0, 4, 2, 0, 2]);

      // Read back full count with non-zero offset
      const restored = Polygon.fromArray(buf, 2, 4);
      expect(restored.equals(rect)).toBe(true);

      // Read subset count and reuse existing slots
      restored.fromArray(buf, 2, 2);
      expect(restored.vertexCount()).toBe(2);
      expect(restored.vertices[1]).toEqual({ x: 4, y: 0 });

      // Default count ignores trailing odd element
      const odd = Polygon.fromArray([1, 2, 3, 4, 99]);
      expect(odd.vertexCount()).toBe(2);
      expect(odd.vertices[0]).toEqual({ x: 1, y: 2 });
      expect(odd.vertices[1]).toEqual({ x: 3, y: 4 });
    });
  });

  describe("metrics, winding, and convexity", () => {
    it("computes signedArea, area, perimeter, centroid, and bounds across edge cases", () => {
      const empty = new Polygon();
      expect(empty.signedArea()).toBe(0);
      expect(empty.area()).toBe(0);
      expect(empty.perimeter()).toBe(0);
      expect(empty.getCentroid()).toEqual({ x: 0, y: 0 });
      expect(empty.getBounds().isEmpty()).toBe(true);
      expect(empty.isCounterClockwise()).toBe(false);
      expect(empty.isClockwise()).toBe(false);

      // 1-vertex and 2-vertex degenerate polygons
      const one = new Polygon([{ x: 3, y: 4 }]);
      expect(one.perimeter()).toBe(0);
      expect(one.getCentroid()).toEqual({ x: 3, y: 4 });

      const seg = new Polygon([
        { x: 0, y: 0 },
        { x: 3, y: 4 },
      ]);
      expect(seg.perimeter()).toBe(5);
      expect(seg.signedArea()).toBe(0);
      expect(seg.getCentroid()).toEqual({ x: 1.5, y: 2 });

      // Collinear 3-vertex polygon -> zero area, centroid falls back to vertex average
      const col = new Polygon([
        { x: 0, y: 0 },
        { x: 3, y: 0 },
        { x: 6, y: 0 },
      ]);
      expect(col.signedArea()).toBe(0);
      expect(col.getCentroid()).toEqual({ x: 3, y: 0 });

      // Rectangle
      const rect = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 2 }));
      expect(rect.signedArea()).toBeCloseTo(8);
      expect(Polygon.area(rect)).toBeCloseTo(8);
      expect(rect.perimeter()).toBeCloseTo(12);
      const outV = new Vec2();
      expect(rect.getCentroid(outV)).toBe(outV);
      expect(outV).toEqual({ x: 2, y: 1 });
      const outB = new AABB2D();
      expect(rect.getBounds(outB)).toBe(outB);
      expect(outB.min).toEqual({ x: 0, y: 0 });
      expect(outB.max).toEqual({ x: 4, y: 2 });
    });

    it("supports reverse, makeCCW, and makeCW", () => {
      const p = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 4, y: 2 }));
      expect(p.isCounterClockwise()).toBe(true);
      expect(p.makeCCW()).toBe(p); // already CCW -> no-op
      expect(p.isCounterClockwise()).toBe(true);

      expect(p.makeCW()).toBe(p);
      expect(p.isClockwise()).toBe(true);
      expect(p.signedArea()).toBeCloseTo(-8);
      expect(p.makeCW()).toBe(p); // already CW -> no-op
      expect(p.isClockwise()).toBe(true);

      // oxlint-disable-next-line unicorn/no-array-reverse
      expect(p.reverse()).toBe(p);
      expect(p.isCounterClockwise()).toBe(true);
    });

    it("detects convexity accurately for convex, CW convex, concave, collinear, duplicate-vertex, backtrack, and star polygons", () => {
      expect(new Polygon().isConvex()).toBe(false);
      expect(
        new Polygon([
          { x: 0, y: 0 },
          { x: 1, y: 0 },
        ]).isConvex(),
      ).toBe(false);

      // CCW and CW convex squares
      const sq = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 2, y: 2 }));
      expect(sq.isConvex()).toBe(true);
      sq.makeCW();
      expect(sq.isConvex()).toBe(true);

      // Concave L-shape
      const lShape = new Polygon([
        { x: 0, y: 0 },
        { x: 4, y: 0 },
        { x: 4, y: 2 },
        { x: 2, y: 2 },
        { x: 2, y: 4 },
        { x: 0, y: 4 },
      ]);
      expect(lShape.isConvex()).toBe(false);

      // Duplicate consecutive vertex in convex triangle -> still convex
      const dupVert = new Polygon([
        { x: 0, y: 0 },
        { x: 2, y: 0 },
        { x: 2, y: 0 },
        { x: 0, y: 2 },
      ]);
      expect(dupVert.isConvex()).toBe(true);

      // Too few non-zero edges after skipping duplicates
      const tooFew = new Polygon([
        { x: 0, y: 0 },
        { x: 0, y: 0 },
        { x: 1, y: 0 },
      ]);
      expect(tooFew.isConvex()).toBe(false);

      // 180-degree backtrack along a line -> not convex
      const backtrack = new Polygon([
        { x: 0, y: 0 },
        { x: 2, y: 0 },
        { x: 4, y: 0 },
        { x: 2, y: 0 },
      ]);
      expect(backtrack.isConvex()).toBe(false);

      // Self-intersecting 5-point star (pentagram): all turns same sign, but |totalTurn| = 4*PI
      const starVerts: Vec2[] = [];
      for (let i = 0; i < 5; i++) {
        const angle = (i * 4 * Math.PI) / 5;
        starVerts.push(new Vec2(Math.cos(angle), Math.sin(angle)));
      }
      expect(new Polygon(starVerts).isConvex()).toBe(false);
    });
  });

  describe("triangulation", () => {
    it("handles <3 vertices, CCW/CW triangles, concave L-shapes, and collinear vertices", () => {
      expect(new Polygon().triangulateIndices()).toEqual([]);
      expect(new Polygon().triangulate()).toEqual([]);

      const triCCW = new Polygon([
        { x: 0, y: 0 },
        { x: 2, y: 0 },
        { x: 0, y: 2 },
      ]);
      expect(triCCW.triangulateIndices()).toEqual([0, 1, 2]);
      // oxlint-disable-next-line unicorn/no-array-reverse
      expect(triCCW.clone().reverse().triangulateIndices()).toEqual([0, 2, 1]);

      // Concave L-shape (both CCW and CW)
      const lShape = new Polygon([
        { x: 0, y: 0 },
        { x: 4, y: 0 },
        { x: 4, y: 2 },
        { x: 2, y: 2 },
        { x: 2, y: 4 },
        { x: 0, y: 4 },
      ]);
      for (const poly of [lShape, lShape.clone().makeCW()]) {
        const tris = poly.triangulate();
        expect(tris.length).toBe(4);
        const areaSum = tris.reduce((acc, t) => acc + t.area(), 0);
        expect(areaSum).toBeCloseTo(12);
        for (const t of tris) {
          expect(t.isCCW()).toBe(true);
        }
      }

      // Deep arrow/dart where a candidate ear contains the reflex vertex
      const dart = new Polygon([
        { x: 0, y: 0 },
        { x: 4, y: 2 },
        { x: 1, y: 2 },
        { x: 4, y: 4 },
        { x: 0, y: 4 },
      ]);
      const dartTris = dart.triangulate();
      expect(dartTris.length).toBe(3);
      expect(dartTris.reduce((a, t) => a + t.area(), 0)).toBeCloseTo(dart.area());

      // Degenerate collinear 4-vertex polygon triggers ear-clipping fallback
      const col4 = new Polygon([
        { x: 0, y: 0 },
        { x: 1, y: 0 },
        { x: 2, y: 0 },
        { x: 3, y: 0 },
      ]);
      const colIndices = col4.triangulateIndices();
      expect(colIndices.length % 3).toBe(0);
    });
  });

  describe("transformations", () => {
    it("supports translate, rotate, scale, scaleBy (with and without pivot, in-place and static)", () => {
      const sq = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 2, y: 2 }));
      const out = new Polygon();

      expect(Polygon.translate(sq, { x: 3, y: 4 }, out)).toBe(out);
      expect(out.vertices[0]).toEqual({ x: 3, y: 4 });
      expect(sq.vertices[0]).toEqual({ x: 0, y: 0 });

      // rotate around origin and around custom pivot
      expect(Polygon.rotate(sq, Math.PI / 2, undefined, out)).toBe(out);
      expect(out.vertices[1].approxEquals({ x: 0, y: 2 })).toBe(true);
      expect(Polygon.rotate(sq, Math.PI / 2, { x: 1, y: 1 }, out)).toBe(out);
      expect(out.getCentroid().approxEquals({ x: 1, y: 1 })).toBe(true);

      // scale around origin and around custom pivot
      expect(Polygon.scale(sq, 2, undefined, out)).toBe(out);
      expect(out.area()).toBeCloseTo(16);
      expect(Polygon.scale(sq, 2, { x: 1, y: 1 }, out)).toBe(out);
      expect(out.getCentroid().approxEquals({ x: 1, y: 1 })).toBe(true);
      expect(out.area()).toBeCloseTo(16);

      // scaleBy around origin and around custom pivot
      expect(Polygon.scaleBy(sq, { x: 2, y: 3 }, undefined, out)).toBe(out);
      expect(out.area()).toBeCloseTo(24);
      expect(Polygon.scaleBy(sq, { x: 2, y: 3 }, { x: 1, y: 1 }, out)).toBe(out);
      expect(out.getCentroid().approxEquals({ x: 1, y: 1 })).toBe(true);
    });

    it("supports transformByTransform2D and transformByMat3 (in-place and static)", () => {
      const sq = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 2, y: 2 }));
      const out = new Polygon();

      const trs = new Transform2D({ x: 10, y: 5 }, Math.PI / 2, { x: 2, y: 2 });
      expect(Polygon.transformByTransform2D(sq, trs, out)).toBe(out);
      expect(out.area()).toBeCloseTo(16);
      expect(out.vertices[0].approxEquals({ x: 10, y: 5 })).toBe(true);

      const m = new Mat3(3, 0, 0, 0, 2, 0, 1, 2, 1);
      expect(Polygon.transformByMat3(sq, m, out)).toBe(out);
      expect(out.vertices[0]).toEqual({ x: 1, y: 2 });
      expect(out.vertices[2]).toEqual({ x: 7, y: 6 });

      const inPlace = sq.clone();
      expect(inPlace.transformByMat3(m)).toBe(inPlace);
      expect(inPlace.equals(out)).toBe(true);
    });
  });

  describe("spatial queries", () => {
    it("computes signedDistanceToPoint, distanceToPoint, distanceToPointSq, clampPoint, and getSupport", () => {
      const lShape = new Polygon([
        { x: 0, y: 0 },
        { x: 4, y: 0 },
        { x: 4, y: 2 },
        { x: 2, y: 2 },
        { x: 2, y: 4 },
        { x: 0, y: 4 },
      ]);

      // Inside, on boundary, outside in concave notch, outside right
      expect(lShape.signedDistanceToPoint({ x: 1, y: 1 })).toBeCloseTo(-1);
      expect(lShape.signedDistanceToPoint({ x: 2, y: 0 })).toBe(0);
      expect(lShape.signedDistanceToPoint({ x: 3, y: 3 })).toBeCloseTo(1);
      expect(lShape.distanceToPoint({ x: 1, y: 1 })).toBe(0);
      expect(lShape.distanceToPoint({ x: 3, y: 3 })).toBeCloseTo(1);
      expect(lShape.distanceToPointSq({ x: 1, y: 1 })).toBe(0);
      expect(lShape.distanceToPointSq({ x: 3, y: 3 })).toBeCloseTo(1);
      expect(lShape.distanceToPointSq({ x: 2, y: 0 })).toBe(0);

      const out = new Vec2();
      expect(lShape.clampPoint({ x: 1, y: 1 }, out)).toBe(out);
      expect(out).toEqual({ x: 1, y: 1 });
      expect(lShape.clampPoint({ x: 5, y: 1 })).toEqual({ x: 4, y: 1 });
      expect(lShape.clampPoint({ x: 3, y: 3 }).approxEquals({ x: 3, y: 2 })).toBe(true);

      // getSupport
      expect(lShape.getSupport({ x: 1, y: 0 }, out)).toBe(out);
      expect(out.x).toBe(4);
      expect(lShape.getSupport({ x: 0, y: 1 }).y).toBe(4);
      expect(lShape.getSupport({ x: -1, y: -1 })).toEqual({ x: 0, y: 0 });
    });

    it("handles empty, 1-vertex, 2-vertex, and duplicate-vertex polygons in spatial queries", () => {
      const empty = new Polygon();
      expect(empty.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.distanceToPointSq({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.clampPoint({ x: 5, y: 5 })).toEqual({ x: 0, y: 0 });
      expect(empty.getSupport({ x: 1, y: 0 })).toEqual({ x: 0, y: 0 });

      const one = new Polygon([{ x: 1, y: 2 }]);
      expect(one.signedDistanceToPoint({ x: 4, y: 6 })).toBe(5);
      expect(one.signedDistanceToPoint({ x: 1, y: 2 })).toBe(0);
      expect(one.distanceToPointSq({ x: 4, y: 6 })).toBe(25);
      expect(one.clampPoint({ x: 9, y: 9 })).toEqual({ x: 1, y: 2 });

      const seg = new Polygon([
        { x: 0, y: 0 },
        { x: 4, y: 0 },
      ]);
      expect(seg.signedDistanceToPoint({ x: 2, y: 3 })).toBe(3);
      expect(seg.signedDistanceToPoint({ x: 2, y: 0 })).toBe(0);
      expect(seg.distanceToPointSq({ x: 2, y: 0 })).toBe(0);
      expect(seg.clampPoint({ x: 2, y: 3 })).toEqual({ x: 2, y: 0 });

      // Polygon with duplicate consecutive vertex
      const dup = new Polygon([
        { x: 0, y: 0 },
        { x: 0, y: 0 },
        { x: 4, y: 0 },
        { x: 0, y: 4 },
      ]);
      expect(dup.signedDistanceToPoint({ x: 0, y: 0 })).toBe(0);
      expect(dup.clampPoint({ x: 0, y: 0 })).toEqual({ x: 0, y: 0 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals (instance and static)", () => {
      const a = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 2, y: 2 }));
      const b = Polygon.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 2, y: 2 }));
      expect(a.equals(b)).toBe(true);
      expect(Polygon.equals(a, b)).toBe(true);

      // Different length
      expect(a.equals(Polygon.EMPTY)).toBe(false);
      expect(a.approxEquals(Polygon.EMPTY)).toBe(false);

      // Different vertex coordinate
      const diff = a.clone();
      diff.vertices[2].x = 99;
      expect(a.equals(diff)).toBe(false);

      const near = a.clone();
      near.vertices[1].x += 1e-7;
      near.vertices[3].y -= 1e-7;
      expect(a.approxEquals(near)).toBe(true);
      expect(Polygon.approxEquals(a, near)).toBe(true);
      expect(a.approxEquals(near, 1e-9)).toBe(false);
      expect(Polygon.approxEquals(a, near, 1e-9)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const p = new Polygon([
        { x: 1, y: 2 },
        { x: 3, y: 4 },
      ]);
      expect(p.isFinite()).toBe(true);
      expect(new Polygon().isFinite()).toBe(true);
      expect(
        new Polygon([
          { x: 1, y: 2 },
          { x: Number.NaN, y: 4 },
        ]).isFinite(),
      ).toBe(false);
      expect(
        new Polygon([
          { x: 1, y: Infinity },
          { x: 3, y: 4 },
        ]).isFinite(),
      ).toBe(false);

      expect(p.toString()).toBe("Polygon([(1, 2), (3, 4)])");
      expect(Polygon.EMPTY.toString()).toBe("Polygon([])");
    });
  });
});
