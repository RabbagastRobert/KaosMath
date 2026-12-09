import { describe, expect, it } from "vitest";
import {
  AABB3D,
  Frustum,
  Ray3D,
  Segment3D,
  Sphere,
  Triangle3D,
  TriangleMesh,
} from "../../src/geometry/3d/index.js";
import { BVH3D, BVHClosestHit, BVHRayHit, Intersect3D, Mat4, Vec3 } from "../../src/index.js";

function makeGridBoxes3D(nx: number, ny: number, nz: number, spacing = 3, size = 1): AABB3D[] {
  const boxes: AABB3D[] = [];
  for (let z = 0; z < nz; z++) {
    for (let y = 0; y < ny; y++) {
      for (let x = 0; x < nx; x++) {
        const bx = x * spacing;
        const by = y * spacing;
        const bz = z * spacing;
        boxes.push(
          new AABB3D({ x: bx, y: by, z: bz }, { x: bx + size, y: by + size, z: bz + size }),
        );
      }
    }
  }
  return boxes;
}

describe("BVH3D", () => {
  it("handles empty, invalid, single, and coincident inputs cleanly", () => {
    const empty = new BVH3D();
    expect(empty.isEmpty()).toBe(true);
    expect(empty.primitiveCount).toBe(0);
    expect(empty.nodeCount).toBe(0);
    expect(empty.leafCount).toBe(0);
    expect(empty.maxDepth).toBe(0);
    expect(empty.getBounds().isEmpty()).toBe(true);
    expect(empty.toString()).toContain("BVH3D");

    const visited: number[] = [];
    empty.queryPoint(new Vec3(0, 0, 0), (i) => {
      visited.push(i);
    });
    empty.queryAABB(new AABB3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }), (i) => {
      visited.push(i);
    });
    empty.querySphere(new Sphere({ x: 0, y: 0, z: 0 }, 5), (i) => {
      visited.push(i);
    });
    empty.queryRay(new Ray3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }), (i) => {
      visited.push(i);
    });
    empty.querySegment(new Segment3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }), (i) => {
      visited.push(i);
    });
    empty.queryBounds(
      () => true,
      (i) => {
        visited.push(i);
      },
    );
    expect(visited).toEqual([]);
    expect(
      empty.raycast(new Ray3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }), () => 0),
    ).toBeNull();
    expect(
      empty.raycastAny(new Ray3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }), () => true),
    ).toBe(false);
    expect(empty.closest(new Vec3(0, 0, 0), () => 0)).toBeNull();

    // Invalid flat bounds
    expect(BVH3D.fromFlatBounds([2, 2, 2, 1, 1, 1]).isEmpty()).toBe(true);

    // Coincident boxes
    const dupes = Array.from(
      { length: 16 },
      () => new AABB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }),
    );
    const dupeBvh = BVH3D.fromAABBs(dupes, { maxLeafSize: 2 });
    expect(dupeBvh.primitiveCount).toBe(16);
    expect(dupeBvh.leafCount).toBeGreaterThan(1);

    dupeBvh.clear();
    expect(dupeBvh.isEmpty()).toBe(true);
  });

  it("builds from AABBs, flat bounds, triangles, and TriangleMesh with SAH & midpoint", () => {
    const boxes = makeGridBoxes3D(4, 4, 4);
    const sah = BVH3D.fromAABBs(boxes, { strategy: "sah", maxLeafSize: 2, sahBins: 10 });
    const mid = BVH3D.fromAABBs(boxes, { strategy: "midpoint", maxLeafSize: 2 });
    expect(sah.primitiveCount).toBe(64);
    expect(mid.primitiveCount).toBe(64);
    expect(sah.getBounds().equals(mid.getBounds())).toBe(true);

    const tris = [
      new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, { x: 0, y: 1, z: 0 }),
      new Triangle3D({ x: 3, y: 3, z: 3 }, { x: 4, y: 3, z: 3 }, { x: 3, y: 4, z: 5 }),
    ];
    const triBvh = BVH3D.fromTriangles(tris);
    expect(triBvh.primitiveCount).toBe(2);
    expect(triBvh.getBounds().equals(new AABB3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 4, z: 5 }))).toBe(
      true,
    );

    const sphereMesh = TriangleMesh.fromSphere(new Sphere({ x: 0, y: 0, z: 0 }, 2), 16, 12);
    const meshBvh = BVH3D.fromTriangleMesh(sphereMesh);
    expect(meshBvh.primitiveCount).toBe(sphereMesh.triangleCount());
    expect(meshBvh.getBounds().approxEquals(sphereMesh.getBounds(), 1e-5)).toBe(true);
  });

  it("matches brute-force for queryPoint, queryAABB, querySphere, queryFrustum, and queryBounds", () => {
    const boxes = makeGridBoxes3D(5, 5, 5, 2, 1.2);
    const bvh = BVH3D.fromAABBs(boxes, { maxLeafSize: 2 });

    // queryPoint
    const pt = new Vec3(4.5, 4.5, 4.5);
    const expectedPt = boxes
      .map((b, i) => (Intersect3D.aabbContainsPoint(b, pt) ? i : -1))
      .filter((i) => i >= 0);
    const actualPt: number[] = [];
    bvh.queryPoint(pt, (i) => {
      if (Intersect3D.aabbContainsPoint(boxes[i], pt)) actualPt.push(i);
    });
    expect(actualPt.toSorted((a, b) => a - b)).toEqual(expectedPt);

    // queryAABB
    const qBox = new AABB3D({ x: 1.5, y: 1.5, z: 1.5 }, { x: 6.5, y: 6.5, z: 6.5 });
    const expectedBox = boxes
      .map((b, i) => (Intersect3D.aabbIntersectsAABB(b, qBox) ? i : -1))
      .filter((i) => i >= 0);
    const actualBox: number[] = [];
    bvh.queryAABB(qBox, (i) => {
      if (Intersect3D.aabbIntersectsAABB(boxes[i], qBox)) actualBox.push(i);
    });
    expect(actualBox.toSorted((a, b) => a - b)).toEqual(expectedBox);

    // querySphere
    const qSphere = new Sphere({ x: 4, y: 4, z: 4 }, 3.1);
    const expectedSphere = boxes
      .map((b, i) => (Intersect3D.sphereIntersectsAABB(qSphere, b) ? i : -1))
      .filter((i) => i >= 0);
    const actualSphere: number[] = [];
    bvh.querySphere(qSphere, (i) => {
      if (Intersect3D.sphereIntersectsAABB(qSphere, boxes[i])) actualSphere.push(i);
    });
    expect(actualSphere.toSorted((a, b) => a - b)).toEqual(expectedSphere);

    // queryFrustum (both finite and infinite far plane)
    const view = Mat4.lookAt({ x: 4, y: 4, z: 20 }, { x: 4, y: 4, z: 4 }, { x: 0, y: 1, z: 0 });
    const projFinite = Mat4.perspectiveZO(Math.PI / 6, 1, 1, 15);
    const frustumFinite = Frustum.fromMat4ZO(Mat4.mul(projFinite, view));

    const frustumHits = new Set<number>();
    bvh.queryFrustum(frustumFinite, (i) => {
      frustumHits.add(i);
    });
    // Every box truly intersecting the frustum MUST be reported (conservative superset)
    for (let i = 0; i < boxes.length; i++) {
      if (Intersect3D.frustumIntersectsAABB(frustumFinite, boxes[i])) {
        expect(frustumHits.has(i)).toBe(true);
      }
    }
    expect(frustumHits.size).toBeGreaterThan(0);
    expect(frustumHits.size).toBeLessThan(boxes.length);

    // Infinite-far frustum containing the whole grid
    const projInf = Mat4.perspectiveReversedZO(Math.PI / 2, 1, 0.5, Infinity);
    const frustumInf = Frustum.fromMat4ReversedZO(Mat4.mul(projInf, view));
    const infHits = new Set<number>();
    bvh.queryFrustum(frustumInf, (i) => {
      infHits.add(i);
    });
    expect(infHits.size).toBe(boxes.length);
  });

  it("matches brute-force for raycast, raycastAny, segmentcast, segmentcastAny, and closest", () => {
    const boxes = makeGridBoxes3D(6, 6, 6, 3, 1);
    const bvh = BVH3D.fromAABBs(boxes, { maxLeafSize: 2 });
    const rayHit = new Intersect3D.RayHit3D();
    const bvhHit = new BVHRayHit();

    const rays = [
      new Ray3D({ x: -2, y: 0.5, z: 0.5 }, { x: 1, y: 0, z: 0 }),
      new Ray3D({ x: -1, y: -1, z: -1 }, { x: 1, y: 1, z: 1 }),
      new Ray3D({ x: 20, y: 20, z: 20 }, { x: -1, y: -1, z: -0.95 }),
      new Ray3D({ x: 0.5, y: 0.5, z: 0.5 }, { x: 0, y: 1, z: 0 }), // starts inside
      new Ray3D({ x: -5, y: -5, z: -5 }, { x: -1, y: 0, z: 0 }), // miss
    ];

    let rayTests = 0;
    for (const ray of rays) {
      let brutePrim = -1;
      let bruteT = Infinity;
      for (let i = 0; i < boxes.length; i++) {
        const h = Intersect3D.raycastAABB(ray, boxes[i], rayHit);
        if (h && h.t < bruteT) {
          bruteT = h.t;
          brutePrim = i;
        }
      }

      const hit = bvh.raycast(
        ray,
        (idx, bestT) => {
          rayTests++;
          const h = Intersect3D.raycastAABB(ray, boxes[idx], rayHit);
          return h && h.t <= bestT ? h.t : -1;
        },
        Infinity,
        bvhHit,
      );

      if (brutePrim < 0) {
        expect(hit).toBeNull();
        expect(
          bvh.raycastAny(ray, (idx) => Intersect3D.raycastAABB(ray, boxes[idx], rayHit) !== null),
        ).toBe(false);
      } else {
        expect(hit).toBe(bvhHit);
        expect(hit!.primitiveIndex).toBe(brutePrim);
        expect(hit!.t).toBeCloseTo(bruteT, 9);
        expect(
          bvh.raycastAny(ray, (idx) => Intersect3D.raycastAABB(ray, boxes[idx], rayHit) !== null),
        ).toBe(true);
      }
    }
    expect(rayTests).toBeLessThan(300);

    // Segmentcast
    const seg = new Segment3D({ x: -2, y: 0.5, z: 0.5 }, { x: 4, y: 0.5, z: 0.5 });
    const segHit = bvh.segmentcast(seg, (idx, bestT) => {
      const h = Intersect3D.segmentcastAABB(seg, boxes[idx], rayHit);
      return h && h.t <= bestT ? h.t : -1;
    });
    expect(segHit).not.toBeNull();
    expect(segHit!.primitiveIndex).toBe(0);
    expect(
      bvh.segmentcastAny(
        seg,
        (idx) => Intersect3D.segmentcastAABB(seg, boxes[idx], rayHit) !== null,
      ),
    ).toBe(true);

    // Closest queries
    const closeOut = new BVHClosestHit();
    const points = [
      new Vec3(7.2, 8.8, 10.1),
      new Vec3(-4, -4, -4),
      new Vec3(3.5, 3.5, 3.5),
      new Vec3(25, 1, 2),
    ];

    let closeTests = 0;
    for (const q of points) {
      let brutePrim = -1;
      let bruteDistSq = Infinity;
      for (let i = 0; i < boxes.length; i++) {
        const dSq = boxes[i].distanceToPointSq(q);
        if (dSq < bruteDistSq) {
          bruteDistSq = dSq;
          brutePrim = i;
        }
      }
      const res = bvh.closest(
        q,
        (idx) => {
          closeTests++;
          return boxes[idx].distanceToPointSq(q);
        },
        Infinity,
        closeOut,
      );
      expect(res).toBe(closeOut);
      expect(res!.primitiveIndex).toBe(brutePrim);
      expect(res!.distanceSq).toBeCloseTo(bruteDistSq, 9);
    }
    expect(closeTests).toBeLessThan(300);
  });

  it("supports dual-tree queryBVH, refitting (AABBs, flat bounds, TriangleMesh), and traverse", () => {
    const boxesA = makeGridBoxes3D(3, 3, 3, 2, 1.3);
    const boxesB = makeGridBoxes3D(3, 3, 3, 2, 1.3).map((b) =>
      b.clone().translate({ x: 2.5, y: 2.5, z: 2.5 }),
    );
    const bvhA = BVH3D.fromAABBs(boxesA, { maxLeafSize: 2 });
    const bvhB = BVH3D.fromAABBs(boxesB, { maxLeafSize: 2 });

    const expected = new Set<string>();
    for (let i = 0; i < boxesA.length; i++) {
      for (let j = 0; j < boxesB.length; j++) {
        if (Intersect3D.aabbIntersectsAABB(boxesA[i], boxesB[j])) {
          expected.add(`${i}:${j}`);
        }
      }
    }
    const actual = new Set<string>();
    bvhA.queryBVH(bvhB, (i, j) => {
      if (Intersect3D.aabbIntersectsAABB(boxesA[i], boxesB[j])) {
        actual.add(`${i}:${j}`);
      }
    });
    expect(actual).toEqual(expected);

    // Refit AABBs
    for (const b of boxesA) {
      b.translate({ x: 10, y: 20, z: 30 });
    }
    bvhA.refitFromAABBs(boxesA);
    expect(bvhA.getBounds().min.equals(new Vec3(10, 20, 30))).toBe(true);

    // Refit flat bounds
    const flat = new Float64Array(boxesA.length * 6);
    for (let i = 0; i < boxesA.length; i++) {
      flat[i * 6] = boxesA[i].min.x + 1;
      flat[i * 6 + 1] = boxesA[i].min.y + 2;
      flat[i * 6 + 2] = boxesA[i].min.z + 3;
      flat[i * 6 + 3] = boxesA[i].max.x + 1;
      flat[i * 6 + 4] = boxesA[i].max.y + 2;
      flat[i * 6 + 5] = boxesA[i].max.z + 3;
    }
    bvhA.refitFromFlatBounds(flat);
    expect(bvhA.getBounds().min.equals(new Vec3(11, 22, 33))).toBe(true);

    // Refit TriangleMesh
    const mesh = TriangleMesh.fromAABB(new AABB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }));
    const meshBvh = BVH3D.fromTriangleMesh(mesh);
    mesh.translate({ x: 5, y: 6, z: 7 });
    meshBvh.refitFromTriangleMesh(mesh);
    expect(meshBvh.getBounds().min.approxEquals(new Vec3(5, 6, 7), 1e-5)).toBe(true);
    expect(meshBvh.getBounds().max.approxEquals(new Vec3(6, 7, 8), 1e-5)).toBe(true);

    // traverse
    let nodes = 0;
    let leaves = 0;
    meshBvh.traverse((_bounds, isLeaf) => {
      nodes++;
      if (isLeaf) leaves++;
    });
    expect(nodes).toBe(meshBvh.nodeCount);
    expect(leaves).toBe(meshBvh.leafCount);
  });
});
