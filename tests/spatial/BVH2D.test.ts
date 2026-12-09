import { describe, expect, it } from "vitest";
import { AABB2D, Circle, Ray2D, Segment2D, Triangle2D } from "../../src/geometry/2d/index.js";
import { BVH2D, BVHClosestHit, BVHRayHit, Intersect2D, Vec2 } from "../../src/index.js";

function makeGridBoxes(cols: number, rows: number, spacing = 3, size = 1): AABB2D[] {
  const boxes: AABB2D[] = [];
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const x = c * spacing;
      const y = r * spacing;
      boxes.push(new AABB2D({ x, y }, { x: x + size, y: y + size }));
    }
  }
  return boxes;
}

describe("BVH2D", () => {
  it("handles empty and degenerate inputs cleanly", () => {
    const empty = new BVH2D();
    expect(empty.isEmpty()).toBe(true);
    expect(empty.primitiveCount).toBe(0);
    expect(empty.nodeCount).toBe(0);
    expect(empty.leafCount).toBe(0);
    expect(empty.maxDepth).toBe(0);
    expect(empty.getBounds().isEmpty()).toBe(true);
    expect(empty.toString()).toContain("BVH2D");

    const visited: number[] = [];
    empty.queryPoint(new Vec2(0, 0), (i) => {
      visited.push(i);
    });
    empty.queryAABB(new AABB2D({ x: -10, y: -10 }, { x: 10, y: 10 }), (i) => {
      visited.push(i);
    });
    empty.queryCircle(new Circle({ x: 0, y: 0 }, 10), (i) => {
      visited.push(i);
    });
    empty.queryBounds(
      () => true,
      (i) => {
        visited.push(i);
      },
    );
    empty.queryRay(new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 }), (i) => {
      visited.push(i);
    });
    empty.querySegment(new Segment2D({ x: 0, y: 0 }, { x: 1, y: 0 }), (i) => {
      visited.push(i);
    });
    empty.traverse(() => {
      visited.push(1);
    });
    expect(visited).toEqual([]);
    expect(empty.raycast(new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 }), () => 0)).toBeNull();
    expect(empty.raycastAny(new Ray2D({ x: 0, y: 0 }, { x: 1, y: 0 }), () => true)).toBe(false);
    expect(empty.closest(new Vec2(0, 0), () => 0)).toBeNull();

    // All invalid/empty boxes produce an empty BVH
    const invalid = BVH2D.fromFlatBounds([5, 5, 1, 1, NaN, 0, 1, 1]);
    expect(invalid.isEmpty()).toBe(true);

    // Single box
    const single = BVH2D.fromAABBs([new AABB2D({ x: 1, y: 2 }, { x: 3, y: 4 })]);
    expect(single.isEmpty()).toBe(false);
    expect(single.primitiveCount).toBe(1);
    expect(single.nodeCount).toBe(1);
    expect(single.leafCount).toBe(1);
    expect(single.maxDepth).toBe(1);
    expect(single.getBounds().equals(new AABB2D({ x: 1, y: 2 }, { x: 3, y: 4 }))).toBe(true);

    single.clear();
    expect(single.isEmpty()).toBe(true);
  });

  it("handles coincident primitives and skips invalid boxes while preserving indices", () => {
    const boxes: AABB2D[] = [];
    for (let i = 0; i < 20; i++) {
      boxes.push(new AABB2D({ x: 1, y: 1 }, { x: 2, y: 2 }));
    }
    const bvh = BVH2D.fromAABBs(boxes, { maxLeafSize: 2 });
    expect(bvh.primitiveCount).toBe(20);
    expect(bvh.leafCount).toBeGreaterThan(1);

    const hits: number[] = [];
    bvh.queryPoint(new Vec2(1.5, 1.5), (idx) => {
      hits.push(idx);
    });
    expect(hits.toSorted((a, b) => a - b)).toEqual(Array.from({ length: 20 }, (_, i) => i));

    // Filter out invalid box at index 1 while keeping indices 0 and 2
    const mixed = BVH2D.fromFlatBounds([0, 0, 1, 1, 5, 5, 2, 2, 10, 10, 11, 11]);
    expect(mixed.primitiveCount).toBe(2);
    const out: number[] = [];
    mixed.queryAABB(new AABB2D({ x: -1, y: -1 }, { x: 20, y: 20 }), (idx) => {
      out.push(idx);
    });
    expect(out.toSorted((a, b) => a - b)).toEqual([0, 2]);
  });

  it("supports SAH and midpoint strategies and builds from segments & triangles", () => {
    const boxes = makeGridBoxes(8, 8);
    const sah = BVH2D.fromAABBs(boxes, { strategy: "sah", maxLeafSize: 2, sahBins: 8 });
    const mid = BVH2D.fromAABBs(boxes, { strategy: "midpoint", maxLeafSize: 2 });

    expect(sah.primitiveCount).toBe(64);
    expect(mid.primitiveCount).toBe(64);
    expect(sah.getBounds().equals(mid.getBounds())).toBe(true);

    const segs = [
      new Segment2D({ x: 0, y: 0 }, { x: 2, y: 1 }),
      new Segment2D({ x: 5, y: 5 }, { x: 6, y: 8 }),
    ];
    const segBvh = BVH2D.fromSegments(segs);
    expect(segBvh.primitiveCount).toBe(2);
    expect(segBvh.getBounds().equals(new AABB2D({ x: 0, y: 0 }, { x: 6, y: 8 }))).toBe(true);

    const tris = [
      new Triangle2D({ x: 0, y: 0 }, { x: 2, y: 0 }, { x: 1, y: 2 }),
      new Triangle2D({ x: 4, y: 4 }, { x: 6, y: 4 }, { x: 5, y: 7 }),
    ];
    const triBvh = BVH2D.fromTriangles(tris);
    expect(triBvh.primitiveCount).toBe(2);
    expect(triBvh.getBounds().equals(new AABB2D({ x: 0, y: 0 }, { x: 6, y: 7 }))).toBe(true);
  });

  it("matches brute-force for queryPoint, queryAABB, queryCircle, queryBounds, and supports early exit & re-entrancy", () => {
    const boxes = makeGridBoxes(10, 10, 2, 1.5);
    const bvh = BVH2D.fromAABBs(boxes, { maxLeafSize: 2 });

    // queryPoint
    const p = new Vec2(4.5, 6.5);
    const expectedPt = boxes
      .map((b, i) => (Intersect2D.aabbContainsPoint(b, p) ? i : -1))
      .filter((i) => i >= 0);
    const actualPt: number[] = [];
    bvh.queryPoint(p, (i) => {
      if (Intersect2D.aabbContainsPoint(boxes[i], p)) actualPt.push(i);
    });
    expect(actualPt.toSorted((a, b) => a - b)).toEqual(expectedPt);

    // queryAABB
    const qBox = new AABB2D({ x: 3.2, y: 5.1 }, { x: 11.4, y: 12.8 });
    const expectedBox = boxes
      .map((b, i) => (Intersect2D.aabbIntersectsAABB(b, qBox) ? i : -1))
      .filter((i) => i >= 0);
    const actualBox: number[] = [];
    bvh.queryAABB(qBox, (i) => {
      if (Intersect2D.aabbIntersectsAABB(boxes[i], qBox)) actualBox.push(i);
    });
    expect(actualBox.toSorted((a, b) => a - b)).toEqual(expectedBox);

    // queryCircle
    const circle = new Circle({ x: 7, y: 9 }, 4.2);
    const expectedCircle = boxes
      .map((b, i) => (Intersect2D.circleIntersectsAABB(circle, b) ? i : -1))
      .filter((i) => i >= 0);
    const actualCircle: number[] = [];
    bvh.queryCircle(circle, (i) => {
      if (Intersect2D.circleIntersectsAABB(circle, boxes[i])) actualCircle.push(i);
    });
    expect(actualCircle.toSorted((a, b) => a - b)).toEqual(expectedCircle);

    // queryBounds custom filter (x >= 15)
    const customHits: number[] = [];
    bvh.queryBounds(
      (_minX, _minY, maxX) => maxX >= 15,
      (i) => {
        if (boxes[i].max.x >= 15) customHits.push(i);
      },
    );
    const expectedCustom = boxes.map((b, i) => (b.max.x >= 15 ? i : -1)).filter((i) => i >= 0);
    expect(customHits.toSorted((a, b) => a - b)).toEqual(expectedCustom);

    // Early exit
    let count = 0;
    bvh.queryAABB(qBox, () => {
      count++;
      return false;
    });
    expect(count).toBe(1);

    // Re-entrant query from inside a visitor callback
    let nestedHits = 0;
    bvh.queryPoint(p, () => {
      bvh.queryCircle(circle, () => {
        nestedHits++;
      });
    });
    expect(nestedHits).toBeGreaterThan(0);
  });

  it("matches brute-force for raycast, raycastAny, segmentcast, segmentcastAny, and prunes branches", () => {
    const boxes = makeGridBoxes(10, 10, 3, 1);
    const bvh = BVH2D.fromAABBs(boxes, { maxLeafSize: 2 });
    const rayHit = new Intersect2D.RayHit2D();
    const bvhHit = new BVHRayHit();

    const rays = [
      new Ray2D({ x: -2, y: 0.5 }, { x: 1, y: 0 }),
      new Ray2D({ x: 0.5, y: -2 }, { x: 0, y: 1 }),
      new Ray2D({ x: -1, y: -1 }, { x: 1, y: 1 }),
      new Ray2D({ x: 35, y: 35 }, { x: -1, y: -0.9 }),
      new Ray2D({ x: 0.5, y: 0.5 }, { x: 1, y: 0 }), // starts inside box 0
      new Ray2D({ x: -5, y: -5 }, { x: -1, y: 0 }), // miss
    ];

    let totalBvhTests = 0;
    for (const ray of rays) {
      let brutePrim = -1;
      let bruteT = Infinity;
      for (let i = 0; i < boxes.length; i++) {
        const h = Intersect2D.raycastAABB(ray, boxes[i], rayHit);
        if (h && h.t < bruteT) {
          bruteT = h.t;
          brutePrim = i;
        }
      }

      const res = bvh.raycast(
        ray,
        (idx, bestT) => {
          totalBvhTests++;
          const h = Intersect2D.raycastAABB(ray, boxes[idx], rayHit);
          return h && h.t <= bestT ? h.t : -1;
        },
        Infinity,
        bvhHit,
      );

      if (brutePrim < 0) {
        expect(res).toBeNull();
        expect(
          bvh.raycastAny(ray, (idx) => Intersect2D.raycastAABB(ray, boxes[idx], rayHit) !== null),
        ).toBe(false);
      } else {
        expect(res).toBe(bvhHit);
        expect(res!.primitiveIndex).toBe(brutePrim);
        expect(res!.t).toBeCloseTo(bruteT, 9);
        expect(
          bvh.raycastAny(ray, (idx) => Intersect2D.raycastAABB(ray, boxes[idx], rayHit) !== null),
        ).toBe(true);
      }
    }

    // BVH should test far fewer than 6 * 100 = 600 primitives
    expect(totalBvhTests).toBeLessThan(200);

    // Segmentcast
    const seg = new Segment2D({ x: -1, y: 0.5 }, { x: 5, y: 0.5 });
    const segHit = bvh.segmentcast(seg, (idx, bestT) => {
      const h = Intersect2D.segmentcastAABB(seg, boxes[idx], rayHit);
      return h && h.t <= bestT ? h.t : -1;
    });
    expect(segHit).not.toBeNull();
    expect(segHit!.primitiveIndex).toBe(0);
    expect(
      bvh.segmentcastAny(
        seg,
        (idx) => Intersect2D.segmentcastAABB(seg, boxes[idx], rayHit) !== null,
      ),
    ).toBe(true);

    // queryRay and querySegment
    const rayVisited: number[] = [];
    bvh.queryRay(rays[0], (idx) => {
      rayVisited.push(idx);
    });
    expect(rayVisited).toContain(0);

    const segVisited: number[] = [];
    bvh.querySegment(seg, (idx) => {
      segVisited.push(idx);
    });
    expect(segVisited).toContain(0);
  });

  it("matches brute-force for closest queries and prunes distant subtrees", () => {
    const boxes = makeGridBoxes(10, 10, 3, 1);
    const bvh = BVH2D.fromAABBs(boxes, { maxLeafSize: 2 });
    const out = new BVHClosestHit();

    const queries = [
      new Vec2(12.2, 15.8),
      new Vec2(-5, -5),
      new Vec2(6.5, 6.5), // inside box
      new Vec2(40, 2.2),
    ];

    let tests = 0;
    for (const q of queries) {
      let brutePrim = -1;
      let bruteDistSq = Infinity;
      for (let i = 0; i < boxes.length; i++) {
        const dSq = boxes[i].distanceToPointSq(q);
        if (dSq < bruteDistSq) {
          bruteDistSq = dSq;
          brutePrim = i;
        }
      }

      const hit = bvh.closest(
        q,
        (idx) => {
          tests++;
          return boxes[idx].distanceToPointSq(q);
        },
        Infinity,
        out,
      );

      expect(hit).toBe(out);
      expect(hit!.primitiveIndex).toBe(brutePrim);
      expect(hit!.distanceSq).toBeCloseTo(bruteDistSq, 9);
    }

    expect(tests).toBeLessThan(200);

    // maxDistSq cutoff
    expect(
      bvh.closest(new Vec2(-10, -10), (idx) => boxes[idx].distanceToPointSq(new Vec2(-10, -10)), 1),
    ).toBeNull();
  });

  it("supports dual-tree queryBVH, refitting, traverse, and hit struct utilities", () => {
    const boxesA = makeGridBoxes(5, 5, 2, 1.2);
    const boxesB = makeGridBoxes(5, 5, 2, 1.2).map((b) => b.clone().translate({ x: 3.5, y: 3.5 }));
    const bvhA = BVH2D.fromAABBs(boxesA, { maxLeafSize: 2 });
    const bvhB = BVH2D.fromAABBs(boxesB, { maxLeafSize: 2 });

    const expectedPairs = new Set<string>();
    for (let i = 0; i < boxesA.length; i++) {
      for (let j = 0; j < boxesB.length; j++) {
        if (Intersect2D.aabbIntersectsAABB(boxesA[i], boxesB[j])) {
          expectedPairs.add(`${i}:${j}`);
        }
      }
    }

    const actualPairs = new Set<string>();
    bvhA.queryBVH(bvhB, (i, j) => {
      if (Intersect2D.aabbIntersectsAABB(boxesA[i], boxesB[j])) {
        actualPairs.add(`${i}:${j}`);
      }
    });
    expect(actualPairs).toEqual(expectedPairs);

    // Refit after shifting all boxes
    for (const b of boxesA) {
      b.translate({ x: 100, y: -50 });
    }
    bvhA.refitFromAABBs(boxesA);
    expect(bvhA.getBounds().min.x).toBeCloseTo(100, 9);
    expect(bvhA.getBounds().min.y).toBeCloseTo(-50, 9);

    // Refit from flat bounds
    const flat = new Float64Array(boxesA.length * 4);
    for (let i = 0; i < boxesA.length; i++) {
      flat[i * 4] = boxesA[i].min.x + 10;
      flat[i * 4 + 1] = boxesA[i].min.y + 10;
      flat[i * 4 + 2] = boxesA[i].max.x + 10;
      flat[i * 4 + 3] = boxesA[i].max.y + 10;
    }
    bvhA.refitFromFlatBounds(flat);
    expect(bvhA.getBounds().min.x).toBeCloseTo(110, 9);

    // traverse
    let visitedNodes = 0;
    let visitedLeaves = 0;
    bvhA.traverse((_bounds, isLeaf) => {
      visitedNodes++;
      if (isLeaf) visitedLeaves++;
    });
    expect(visitedNodes).toBe(bvhA.nodeCount);
    expect(visitedLeaves).toBe(bvhA.leafCount);

    // BVHRayHit & BVHClosestHit helpers
    const rh = new BVHRayHit();
    rh.primitiveIndex = 7;
    rh.t = 2.5;
    const rhClone = rh.clone();
    expect(rhClone.primitiveIndex).toBe(7);
    expect(rhClone.t).toBe(2.5);
    rh.reset();
    expect(rh.primitiveIndex).toBe(-1);
    expect(rh.t).toBe(Infinity);

    const ch = new BVHClosestHit();
    ch.primitiveIndex = 3;
    ch.distanceSq = 4;
    const chClone = ch.clone();
    expect(chClone.primitiveIndex).toBe(3);
    expect(chClone.distanceSq).toBe(4);
    ch.reset();
    expect(ch.primitiveIndex).toBe(-1);
    expect(ch.distanceSq).toBe(Infinity);
  });
});
