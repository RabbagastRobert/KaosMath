import { describe, expect, it } from "vitest";

import { AABB2D } from "../../../src/geometry/2d/AABB2D.js";
import { OBB2D } from "../../../src/geometry/2d/OBB2D.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";
import { Vec2 } from "../../../src/linear/Vec2.js";

describe("OBB2D", () => {
  describe("construction and constants", () => {
    it("defaults to center (0, 0), halfExtents (0, 0), and rotation 0", () => {
      const b = new OBB2D();
      expect(b.center).toEqual({ x: 0, y: 0 });
      expect(b.halfExtents).toEqual({ x: 0, y: 0 });
      expect(b.rotation).toBe(0);
      expect(b.isEmpty()).toBe(false);
    });

    it("initializes with cloned center and halfExtents vectors", () => {
      const center = new Vec2(1, 2);
      const halfExtents = new Vec2(3, 4);
      const b = new OBB2D(center, halfExtents, Math.PI / 4);
      expect(b.center).toEqual({ x: 1, y: 2 });
      expect(b.halfExtents).toEqual({ x: 3, y: 4 });
      expect(b.rotation).toBeCloseTo(Math.PI / 4);

      center.set(99, 99);
      halfExtents.set(99, 99);
      expect(b.center).toEqual({ x: 1, y: 2 });
      expect(b.halfExtents).toEqual({ x: 3, y: 4 });
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(OBB2D.ZERO.center).toEqual({ x: 0, y: 0 });
      expect(OBB2D.ZERO.halfExtents).toEqual({ x: 0, y: 0 });
      expect(OBB2D.ZERO.rotation).toBe(0);
      expect(Object.isFrozen(OBB2D.ZERO)).toBe(true);
      expect(Object.isFrozen(OBB2D.ZERO.center)).toBe(true);
      expect(Object.isFrozen(OBB2D.ZERO.halfExtents)).toBe(true);

      expect(OBB2D.UNIT.center).toEqual({ x: 0, y: 0 });
      expect(OBB2D.UNIT.halfExtents).toEqual({ x: 0.5, y: 0.5 });
      expect(OBB2D.UNIT.rotation).toBe(0);
      expect(OBB2D.area(OBB2D.UNIT)).toBe(1);
      expect(Object.isFrozen(OBB2D.UNIT)).toBe(true);
      expect(Object.isFrozen(OBB2D.UNIT.center)).toBe(true);
      expect(Object.isFrozen(OBB2D.UNIT.halfExtents)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, makeEmpty, copy, and clone", () => {
      const b = new OBB2D();
      expect(b.set({ x: 1, y: 2 }, { x: 3, y: 4 }, 0.5)).toBe(b);
      expect(b.center).toEqual({ x: 1, y: 2 });
      expect(b.halfExtents).toEqual({ x: 3, y: 4 });
      expect(b.rotation).toBe(0.5);

      expect(b.setCenter(5, 6)).toBe(b);
      expect(b.center).toEqual({ x: 5, y: 6 });

      expect(b.setCenterVec({ x: 2, y: 3 })).toBe(b);
      expect(b.center).toEqual({ x: 2, y: 3 });

      expect(b.setHalfExtents(7, 8)).toBe(b);
      expect(b.halfExtents).toEqual({ x: 7, y: 8 });

      expect(b.setHalfExtentsVec({ x: 4, y: 5 })).toBe(b);
      expect(b.halfExtents).toEqual({ x: 4, y: 5 });

      expect(b.setSize(10, 6)).toBe(b);
      expect(b.halfExtents).toEqual({ x: 5, y: 3 });

      expect(b.setRotation(1.25)).toBe(b);
      expect(b.rotation).toBe(1.25);

      const cloned = b.clone();
      expect(cloned).not.toBe(b);
      expect(cloned.center).not.toBe(b.center);
      expect(cloned.halfExtents).not.toBe(b.halfExtents);
      expect(cloned.equals(b)).toBe(true);

      expect(b.makeEmpty()).toBe(b);
      expect(b.isEmpty()).toBe(true);

      expect(b.zero()).toBe(b);
      expect(b.isEmpty()).toBe(false);
      expect(b.equals(OBB2D.ZERO)).toBe(true);

      expect(b.copy(cloned)).toBe(b);
      expect(b.equals(cloned)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 1, 2, 3, 4, 0.5, 0]);
      const b = new OBB2D();

      expect(b.fromArray(buf, 1)).toBe(b);
      expect(b.center).toEqual({ x: 1, y: 2 });
      expect(b.halfExtents).toEqual({ x: 3, y: 4 });
      expect(b.rotation).toBeCloseTo(0.5);

      b.set({ x: 5, y: 6 }, { x: 7, y: 8 }, 1.0);
      expect(b.toArray()).toEqual([5, 6, 7, 8, 1.0]);
      expect(b.toArray(buf, 2)).toBe(buf);
      expect(Array.from(buf.slice(2, 7))).toEqual([5, 6, 7, 8, 1.0]);
      expect(OBB2D.fromArray(buf, 2).equals(b)).toBe(true);

      const cxs = new Float32Array([0, 2]);
      const cys = new Float32Array([0, 3]);
      const hxs = new Float32Array([0, 4]);
      const hys = new Float32Array([0, 5]);
      const rots = new Float32Array([0, 0.25]);

      expect(b.fromSoA(cxs, cys, hxs, hys, rots, 1)).toBe(b);
      expect(b.center).toEqual({ x: 2, y: 3 });
      expect(b.halfExtents).toEqual({ x: 4, y: 5 });
      expect(b.rotation).toBeCloseTo(0.25);

      b.set({ x: 1, y: 2 }, { x: 3, y: 4 }, 0.5);
      expect(b.toSoA(cxs, cys, hxs, hys, rots, 0)).toBe(b);
      expect([cxs[0], cys[0], hxs[0], hys[0], rots[0]]).toEqual([1, 2, 3, 4, 0.5]);
      expect(OBB2D.fromSoA(cxs, cys, hxs, hys, rots, 0).equals(b)).toBe(true);
    });
  });

  describe("construction helpers and metrics", () => {
    it("constructs from center+size, AABB2D, and points", () => {
      const b = new OBB2D();

      expect(b.fromCenterSize({ x: 2, y: 3 }, { x: 6, y: 10 }, Math.PI / 6)).toBe(b);
      expect(b.center).toEqual({ x: 2, y: 3 });
      expect(b.halfExtents).toEqual({ x: 3, y: 5 });
      expect(b.rotation).toBeCloseTo(Math.PI / 6);

      const aabb = new AABB2D({ x: 1, y: 2 }, { x: 5, y: 8 });
      expect(b.fromAABB(aabb, 0.5)).toBe(b);
      expect(b.center).toEqual({ x: 3, y: 5 });
      expect(b.halfExtents).toEqual({ x: 2, y: 3 });
      expect(b.rotation).toBe(0.5);

      expect(b.fromAABB(new AABB2D().makeEmpty()).isEmpty()).toBe(true);

      // Fit rotated points along 45 degrees
      const angle = Math.PI / 4;
      const src = new OBB2D({ x: 4, y: -2 }, { x: 3, y: 1 }, angle);
      const corners = src.getCorners();
      expect(b.fromPoints(corners, angle)).toBe(b);
      expect(b.approxEquals(src, 1e-6)).toBe(true);

      expect(b.fromPoints([]).isEmpty()).toBe(true);
    });

    it("computes metrics, axes, corners, and tight AABB bounds", () => {
      const b = new OBB2D({ x: 1, y: 2 }, { x: 3, y: 5 }, Math.PI / 2);
      expect(b.width()).toBe(6);
      expect(b.height()).toBe(10);
      expect(b.area()).toBe(60);
      expect(b.perimeter()).toBe(32);
      expect(b.getSize()).toEqual({ x: 6, y: 10 });

      const [ax, ay] = b.getAxes();
      expect(ax.x).toBeCloseTo(0);
      expect(ax.y).toBeCloseTo(1);
      expect(ay.x).toBeCloseTo(-1);
      expect(ay.y).toBeCloseTo(0);

      // Rotated 90 deg CCW: local width 6 becomes Y span, local height 10 becomes X span
      const bounds = b.getBounds();
      expect(bounds.min.x).toBeCloseTo(-4);
      expect(bounds.max.x).toBeCloseTo(6);
      expect(bounds.min.y).toBeCloseTo(-1);
      expect(bounds.max.y).toBeCloseTo(5);

      // Rotated 45 deg unit square => AABB half-extents = sqrt(2)/2
      const rot45 = new OBB2D({ x: 0, y: 0 }, { x: 0.5, y: 0.5 }, Math.PI / 4);
      const b45 = rot45.getBounds();
      const expectedHalf = Math.SQRT1_2;
      expect(b45.min.x).toBeCloseTo(-expectedHalf);
      expect(b45.max.x).toBeCloseTo(expectedHalf);
      expect(b45.min.y).toBeCloseTo(-expectedHalf);
      expect(b45.max.y).toBeCloseTo(expectedHalf);

      // Corners round-trip to local +/- halfExtents
      const corners = rot45.getCorners();
      for (const corner of corners) {
        const local = rot45.worldToLocal(corner);
        expect(Math.abs(local.x)).toBeCloseTo(0.5);
        expect(Math.abs(local.y)).toBeCloseTo(0.5);
      }

      // Empty metrics
      const empty = new OBB2D().makeEmpty();
      expect(empty.width()).toBe(0);
      expect(empty.height()).toBe(0);
      expect(empty.area()).toBe(0);
      expect(empty.perimeter()).toBe(0);
      expect(empty.getSize()).toEqual({ x: 0, y: 0 });
      expect(empty.getBounds().isEmpty()).toBe(true);
    });
  });

  describe("transformations and bounding operations", () => {
    it("supports translate, rotate, scale, scaleBy, expandByScalar, expandByVec, expandByPoint", () => {
      const b = new OBB2D({ x: 1, y: 2 }, { x: 2, y: 3 }, 0);
      expect(b.translate({ x: 3, y: -1 })).toBe(b);
      expect(b.center).toEqual({ x: 4, y: 1 });

      expect(b.rotate(Math.PI / 2)).toBe(b);
      expect(b.rotation).toBeCloseTo(Math.PI / 2);

      expect(b.scale(-2)).toBe(b);
      expect(b.halfExtents).toEqual({ x: 4, y: 6 });

      expect(b.scaleBy({ x: 0.5, y: -0.5 })).toBe(b);
      expect(b.halfExtents).toEqual({ x: 2, y: 3 });

      expect(b.expandByScalar(1)).toBe(b);
      expect(b.halfExtents).toEqual({ x: 3, y: 4 });

      expect(b.expandByScalar(-10)).toBe(b);
      expect(b.halfExtents).toEqual({ x: 0, y: 0 });
      expect(b.isEmpty()).toBe(false);

      expect(b.expandByVec({ x: 2, y: 1 })).toBe(b);
      expect(b.halfExtents).toEqual({ x: 2, y: 1 });

      // expandByPoint keeps rotation and contains the new point
      const rot = new OBB2D({ x: 0, y: 0 }, { x: 1, y: 1 }, Math.PI / 4);
      const pt = new Vec2(5, 5);
      rot.expandByPoint(pt);
      expect(rot.rotation).toBeCloseTo(Math.PI / 4);
      expect(rot.containsPoint(pt)).toBe(true);
      expect(rot.containsPoint({ x: 0, y: 0 })).toBe(true);

      // expandByPoint on empty initializes at point
      const empty = new OBB2D().makeEmpty();
      empty.expandByPoint({ x: 3, y: 4 });
      expect(empty.isEmpty()).toBe(false);
      expect(empty.center).toEqual({ x: 3, y: 4 });
      expect(empty.halfExtents).toEqual({ x: 0, y: 0 });
    });

    it("transforms by Transform2D and Mat3", () => {
      const b = new OBB2D({ x: 1, y: 0 }, { x: 2, y: 1 }, Math.PI / 4);
      const t = new Transform2D({ x: 10, y: 5 }, Math.PI / 4, { x: 2, y: 2 });
      const cornersBefore = b.getCorners().map((c) => t.transformPoint(c));

      b.transformByTransform2D(t);
      expect(b.rotation).toBeCloseTo(Math.PI / 2);
      expect(b.halfExtents.x).toBeCloseTo(4);
      expect(b.halfExtents.y).toBeCloseTo(2);
      for (const c of cornersBefore) {
        expect(b.distanceToPoint(c)).toBeCloseTo(0, 5);
      }

      // Non-uniform scale on rotated box still encloses all transformed corners
      const b2 = new OBB2D({ x: 0, y: 0 }, { x: 2, y: 1 }, Math.PI / 6);
      const tNonUniform = new Transform2D({ x: 3, y: -2 }, Math.PI / 3, { x: 3, y: 0.5 });
      const transformedCorners = b2.getCorners().map((c) => tNonUniform.transformPoint(c));
      b2.transformByTransform2D(tNonUniform);
      for (const c of transformedCorners) {
        expect(b2.distanceToPoint(c)).toBeCloseTo(0, 5);
      }

      // Mat3 transform encloses all transformed corners
      const b3 = new OBB2D({ x: 1, y: 2 }, { x: 2, y: 3 }, Math.PI / 5);
      const m = tNonUniform.toMat3(new Mat3());
      const matCorners = b3.getCorners().map((c) => m.transformPoint2D(c));
      b3.transformByMat3(m);
      for (const c of matCorners) {
        expect(b3.distanceToPoint(c)).toBeCloseTo(0, 5);
      }
    });

    it("supports lerp", () => {
      const a = new OBB2D({ x: 0, y: 0 }, { x: 1, y: 2 }, 0);
      const b = new OBB2D({ x: 10, y: 20 }, { x: 5, y: 6 }, Math.PI);
      const mid = OBB2D.lerp(a, b, 0.5);
      expect(mid.center).toEqual({ x: 5, y: 10 });
      expect(mid.halfExtents).toEqual({ x: 3, y: 4 });
      expect(mid.rotation).toBeCloseTo(Math.PI / 2);
    });
  });

  describe("spatial queries and SAT intersection", () => {
    it("computes containsPoint, signedDistanceToPoint, distanceToPoint, clampPoint, and getParameter", () => {
      const b = new OBB2D({ x: 2, y: 3 }, { x: 2, y: 1 }, Math.PI / 2);
      // Local X is world +Y (span 4: y in [1, 5]), local Y is world -X (span 2: x in [1, 3])
      expect(b.containsPoint({ x: 2, y: 3 })).toBe(true);
      expect(b.containsPoint({ x: 3, y: 5 })).toBe(true);
      expect(b.containsPoint({ x: 3.1, y: 3 })).toBe(false);

      expect(b.signedDistanceToPoint({ x: 2, y: 3 })).toBeCloseTo(-1);
      expect(b.signedDistanceToPoint({ x: 3, y: 3 })).toBeCloseTo(0);
      expect(b.signedDistanceToPoint({ x: 5, y: 3 })).toBeCloseTo(2);
      expect(b.distanceToPoint({ x: 2, y: 3 })).toBe(0);
      expect(b.distanceToPoint({ x: 6, y: 9 })).toBeCloseTo(5);

      const clamped = b.clampPoint({ x: 6, y: 9 });
      expect(clamped.x).toBeCloseTo(3);
      expect(clamped.y).toBeCloseTo(5);

      const paramCenter = b.getParameter({ x: 2, y: 3 });
      expect(paramCenter.x).toBeCloseTo(0.5);
      expect(paramCenter.y).toBeCloseTo(0.5);

      const empty = new OBB2D().makeEmpty();
      expect(empty.containsPoint({ x: 0, y: 0 })).toBe(false);
      expect(empty.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
    });

    it("tests 2D OBB-OBB intersection via SAT", () => {
      const a = new OBB2D({ x: 0, y: 0 }, { x: 2, y: 1 }, 0);
      const overlapping = new OBB2D({ x: 2.5, y: 0.5 }, { x: 1, y: 1 }, Math.PI / 4);
      const separated = new OBB2D({ x: 5, y: 0 }, { x: 1, y: 1 }, Math.PI / 4);

      expect(a.intersects(overlapping)).toBe(true);
      expect(a.intersects(separated)).toBe(false);

      // Diagonal separation where AABBs overlap but rotated OBBs do not
      const d1 = new OBB2D({ x: 0, y: 0 }, { x: 2, y: 0.5 }, Math.PI / 4);
      const d2 = new OBB2D({ x: -1.5, y: 1.5 }, { x: 2, y: 0.5 }, Math.PI / 4);
      expect(d1.getBounds().min.x < d2.getBounds().max.x).toBe(true);
      expect(d1.intersects(d2)).toBe(false);

      // Touching boundary
      const touch = new OBB2D({ x: 4, y: 0 }, { x: 2, y: 1 }, 0);
      expect(a.intersects(touch)).toBe(true);

      // Empty box never intersects
      expect(a.intersects(new OBB2D().makeEmpty())).toBe(false);
    });
  });

  describe("comparisons and diagnostics", () => {
    it("supports equals, approxEquals, isFinite, and toString", () => {
      const a = new OBB2D({ x: 1, y: 2 }, { x: 3, y: 4 }, 0.5);
      const b = new OBB2D({ x: 1, y: 2 }, { x: 3, y: 4 }, 0.5);
      const c = new OBB2D({ x: 1 + 1e-7, y: 2 }, { x: 3, y: 4 }, 0.5);

      expect(a.equals(b)).toBe(true);
      expect(a.equals(c)).toBe(false);
      expect(a.approxEquals(c)).toBe(true);
      expect(a.isFinite()).toBe(true);
      expect(new OBB2D({ x: Infinity, y: 0 }).isFinite()).toBe(false);
      expect(a.toString()).toContain("OBB2D(");
    });
  });
});
