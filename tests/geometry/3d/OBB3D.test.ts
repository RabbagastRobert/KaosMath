import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { OBB3D } from "../../../src/geometry/3d/OBB3D.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";
import { Vec3 } from "../../../src/linear/Vec3.js";

describe("OBB3D", () => {
  describe("construction and constants", () => {
    it("defaults to center (0, 0, 0), halfExtents (0, 0, 0), and identity rotation", () => {
      const b = new OBB3D();
      expect(b.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(b.halfExtents).toEqual({ x: 0, y: 0, z: 0 });
      expect(b.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(b.isEmpty()).toBe(false);
    });

    it("initializes with cloned vectors and quaternion", () => {
      const center = new Vec3(1, 2, 3);
      const halfExtents = new Vec3(4, 5, 6);
      const rot = Quat.fromAxisAngle(Vec3.UP, Math.PI / 2);
      const b = new OBB3D(center, halfExtents, rot);

      center.set(99, 99, 99);
      halfExtents.set(99, 99, 99);
      rot.identity();

      expect(b.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(b.halfExtents).toEqual({ x: 4, y: 5, z: 6 });
      expect(b.rotation.approxEquals(Quat.fromAxisAngle(Vec3.UP, Math.PI / 2))).toBe(true);
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(OBB3D.ZERO.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(OBB3D.ZERO.halfExtents).toEqual({ x: 0, y: 0, z: 0 });
      expect(OBB3D.ZERO.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(Object.isFrozen(OBB3D.ZERO)).toBe(true);
      expect(Object.isFrozen(OBB3D.ZERO.center)).toBe(true);
      expect(Object.isFrozen(OBB3D.ZERO.halfExtents)).toBe(true);
      expect(Object.isFrozen(OBB3D.ZERO.rotation)).toBe(true);

      expect(OBB3D.UNIT.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(OBB3D.UNIT.halfExtents).toEqual({ x: 0.5, y: 0.5, z: 0.5 });
      expect(OBB3D.UNIT.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(OBB3D.volume(OBB3D.UNIT)).toBe(1);
      expect(OBB3D.surfaceArea(OBB3D.UNIT)).toBe(6);
      expect(Object.isFrozen(OBB3D.UNIT)).toBe(true);
      expect(Object.isFrozen(OBB3D.UNIT.center)).toBe(true);
      expect(Object.isFrozen(OBB3D.UNIT.halfExtents)).toBe(true);
      expect(Object.isFrozen(OBB3D.UNIT.rotation)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, makeEmpty, copy, and clone", () => {
      const b = new OBB3D();
      const q = Quat.fromAxisAngle(Vec3.UP, Math.PI / 3);
      expect(b.set({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, q)).toBe(b);
      expect(b.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(b.halfExtents).toEqual({ x: 4, y: 5, z: 6 });
      expect(b.rotation.equals(q)).toBe(true);

      expect(b.setCenter(7, 8, 9)).toBe(b);
      expect(b.center).toEqual({ x: 7, y: 8, z: 9 });

      expect(b.setCenterVec({ x: 1, y: 2, z: 3 })).toBe(b);
      expect(b.setHalfExtents(2, 3, 4)).toBe(b);
      expect(b.setHalfExtentsVec({ x: 3, y: 4, z: 5 })).toBe(b);
      expect(b.setSize(4, 6, 8)).toBe(b);
      expect(b.halfExtents).toEqual({ x: 2, y: 3, z: 4 });

      expect(b.setRotationEuler(0, Math.PI / 2, 0)).toBe(b);
      expect(b.getAxisX().approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);

      expect(b.setRotationAxisAngle(Vec3.RIGHT, Math.PI / 2)).toBe(b);
      expect(b.getAxisY().approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);

      const mat = b.getRotationMatrix(new Mat3());
      const bMat = new OBB3D().setRotationMat3(mat);
      expect(Quat.rotationEquals(bMat.rotation, b.rotation)).toBe(true);

      const cloned = b.clone();
      expect(cloned).not.toBe(b);
      expect(cloned.center).not.toBe(b.center);
      expect(cloned.halfExtents).not.toBe(b.halfExtents);
      expect(cloned.rotation).not.toBe(b.rotation);
      expect(cloned.equals(b)).toBe(true);

      expect(b.makeEmpty()).toBe(b);
      expect(b.isEmpty()).toBe(true);

      expect(b.zero()).toBe(b);
      expect(b.isEmpty()).toBe(false);
      expect(b.equals(OBB3D.ZERO)).toBe(true);

      expect(b.copy(cloned)).toBe(b);
      expect(b.equals(cloned)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 1, 2, 3, 4, 5, 6, 0, 0, 0, 1, 0]);
      const b = new OBB3D();

      expect(b.fromArray(buf, 1)).toBe(b);
      expect(b.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(b.halfExtents).toEqual({ x: 4, y: 5, z: 6 });
      expect(b.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });

      b.set({ x: 2, y: 3, z: 4 }, { x: 5, y: 6, z: 7 }, { x: 0, y: 1, z: 0, w: 0 });
      expect(b.toArray()).toEqual([2, 3, 4, 5, 6, 7, 0, 1, 0, 0]);
      expect(b.toArray(buf, 2)).toBe(buf);
      expect(OBB3D.fromArray(buf, 2).equals(b)).toBe(true);

      const cxs = new Float32Array([0, 1]);
      const cys = new Float32Array([0, 2]);
      const czs = new Float32Array([0, 3]);
      const hxs = new Float32Array([0, 4]);
      const hys = new Float32Array([0, 5]);
      const hzs = new Float32Array([0, 6]);
      const qxs = new Float32Array([0, 0]);
      const qys = new Float32Array([0, 0]);
      const qzs = new Float32Array([0, 0]);
      const qws = new Float32Array([0, 1]);

      expect(b.fromSoA(cxs, cys, czs, hxs, hys, hzs, qxs, qys, qzs, qws, 1)).toBe(b);
      expect(b.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(b.halfExtents).toEqual({ x: 4, y: 5, z: 6 });

      expect(b.toSoA(cxs, cys, czs, hxs, hys, hzs, qxs, qys, qzs, qws, 0)).toBe(b);
      expect(OBB3D.fromSoA(cxs, cys, czs, hxs, hys, hzs, qxs, qys, qzs, qws, 0).equals(b)).toBe(
        true,
      );
    });
  });

  describe("construction helpers and metrics", () => {
    it("constructs from center+size, AABB3D, and points", () => {
      const q = Quat.fromEuler(0.3, 0.5, -0.2);
      const b = OBB3D.fromCenterSize({ x: 1, y: 2, z: 3 }, { x: 4, y: 6, z: 8 }, q);
      expect(b.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(b.halfExtents).toEqual({ x: 2, y: 3, z: 4 });
      expect(b.rotation.approxEquals(q)).toBe(true);

      const aabb = new AABB3D({ x: 0, y: 2, z: 4 }, { x: 6, y: 10, z: 12 });
      const fromAABB = OBB3D.fromAABB(aabb, q);
      expect(fromAABB.center).toEqual({ x: 3, y: 6, z: 8 });
      expect(fromAABB.halfExtents).toEqual({ x: 3, y: 4, z: 4 });
      expect(OBB3D.fromAABB(new AABB3D().makeEmpty()).isEmpty()).toBe(true);

      // Fit points generated from rotated OBB corners
      const corners = b.getCorners();
      const fitted = OBB3D.fromPoints(corners, q);
      expect(fitted.approxEquals(b, 1e-5)).toBe(true);
      expect(OBB3D.fromPoints([]).isEmpty()).toBe(true);
    });

    it("computes metrics, axes, corners, and tight AABB bounds", () => {
      const q = Quat.fromAxisAngle(Vec3.UP, Math.PI / 2);
      const b = new OBB3D({ x: 1, y: 2, z: 3 }, { x: 2, y: 3, z: 4 }, q);

      expect(b.width()).toBe(4);
      expect(b.height()).toBe(6);
      expect(b.depth()).toBe(8);
      expect(b.volume()).toBe(192);
      expect(b.surfaceArea()).toBe(2 * (4 * 6 + 6 * 8 + 8 * 4));
      expect(b.getSize()).toEqual({ x: 4, y: 6, z: 8 });

      const [ax, ay, az] = b.getAxes();
      expect(ax.approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);
      expect(ay.approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);
      expect(az.approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);

      // 90 deg around Y swaps X and Z extents: X half=4, Y half=3, Z half=2
      const bounds = b.getBounds();
      expect(bounds.min.approxEquals({ x: -3, y: -1, z: 1 })).toBe(true);
      expect(bounds.max.approxEquals({ x: 5, y: 5, z: 5 })).toBe(true);

      // All 8 corners round-trip to +/- halfExtents in local space
      const corners = b.getCorners();
      expect(corners).toHaveLength(8);
      for (const c of corners) {
        const local = b.worldToLocal(c);
        expect(Math.abs(local.x)).toBeCloseTo(2);
        expect(Math.abs(local.y)).toBeCloseTo(3);
        expect(Math.abs(local.z)).toBeCloseTo(4);
      }

      const empty = new OBB3D().makeEmpty();
      expect(empty.width()).toBe(0);
      expect(empty.height()).toBe(0);
      expect(empty.depth()).toBe(0);
      expect(empty.surfaceArea()).toBe(0);
      expect(empty.volume()).toBe(0);
      expect(empty.getSize()).toEqual({ x: 0, y: 0, z: 0 });
      expect(empty.getBounds().isEmpty()).toBe(true);
    });
  });

  describe("transformations and bounding operations", () => {
    it("supports translate, rotate, scale, expand, and expandByPoint", () => {
      const b = new OBB3D({ x: 1, y: 2, z: 3 }, { x: 1, y: 2, z: 3 });
      b.translate({ x: 2, y: -1, z: 4 });
      expect(b.center).toEqual({ x: 3, y: 1, z: 7 });

      b.rotateY(Math.PI / 2);
      expect(b.getAxisX().approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);

      b.scale(-2);
      expect(b.halfExtents).toEqual({ x: 2, y: 4, z: 6 });

      b.scaleBy({ x: 0.5, y: 0.25, z: -0.5 });
      expect(b.halfExtents).toEqual({ x: 1, y: 1, z: 3 });

      b.expandByScalar(1);
      expect(b.halfExtents).toEqual({ x: 2, y: 2, z: 4 });

      b.expandByVec({ x: -10, y: 1, z: -2 });
      expect(b.halfExtents).toEqual({ x: 0, y: 3, z: 2 });

      // expandByPoint keeps rotation and includes new point
      const rot = new OBB3D(
        { x: 0, y: 0, z: 0 },
        { x: 1, y: 1, z: 1 },
        Quat.fromEuler(0.4, 0.7, 0.2),
      );
      const qBefore = rot.rotation.clone();
      const pt = new Vec3(4, -5, 6);
      rot.expandByPoint(pt);
      expect(rot.rotation.equals(qBefore)).toBe(true);
      expect(rot.containsPoint(pt)).toBe(true);
      expect(rot.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);

      // expandByPoint on empty initializes at point
      const empty = new OBB3D().makeEmpty();
      empty.expandByPoint({ x: 2, y: 3, z: 4 });
      expect(empty.isEmpty()).toBe(false);
      expect(empty.center).toEqual({ x: 2, y: 3, z: 4 });
      expect(empty.halfExtents).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("transforms by Transform3D and Mat4", () => {
      const b = new OBB3D(
        { x: 1, y: 2, z: 3 },
        { x: 2, y: 1, z: 3 },
        Quat.fromAxisAngle(Vec3.UP, Math.PI / 4),
      );
      const t = new Transform3D(
        { x: 10, y: -5, z: 2 },
        Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 3),
        { x: 2, y: 2, z: 2 },
      );
      const cornersBefore = b.getCorners().map((c) => t.transformPoint(c));
      b.transformByTransform3D(t);

      expect(b.halfExtents.approxEquals({ x: 4, y: 2, z: 6 })).toBe(true);
      for (const c of cornersBefore) {
        expect(b.distanceToPoint(c)).toBeCloseTo(0, 5);
      }

      // Non-uniform scale on rotated OBB encloses all transformed corners
      const b2 = new OBB3D(
        { x: 0, y: 0, z: 0 },
        { x: 2, y: 1, z: 3 },
        Quat.fromEuler(0.3, 0.5, 0.7),
      );
      const tNonUniform = new Transform3D(
        { x: 3, y: 4, z: -2 },
        Quat.fromAxisAngle(Vec3.UP, Math.PI / 6),
        { x: 2, y: 0.5, z: 3 },
      );
      const corners2 = b2.getCorners().map((c) => tNonUniform.transformPoint(c));
      b2.transformByTransform3D(tNonUniform);
      for (const c of corners2) {
        expect(b2.distanceToPoint(c)).toBeCloseTo(0, 5);
      }

      // Mat4 transform encloses all transformed corners
      const b3 = new OBB3D(
        { x: 1, y: -1, z: 2 },
        { x: 1, y: 2, z: 3 },
        Quat.fromEuler(0.2, 0.4, 0.6),
      );
      const m = tNonUniform.toMat4(new Mat4());
      const matCorners = b3.getCorners().map((c) => m.transformPoint(c));
      b3.transformByMat4(m);
      for (const c of matCorners) {
        expect(b3.distanceToPoint(c)).toBeCloseTo(0, 5);
      }
    });

    it("supports lerp with slerp for rotation", () => {
      const a = new OBB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 2, z: 3 }, Quat.IDENTITY);
      const b = new OBB3D(
        { x: 10, y: 20, z: 30 },
        { x: 5, y: 6, z: 7 },
        Quat.fromAxisAngle(Vec3.UP, Math.PI / 2),
      );
      const mid = OBB3D.lerp(a, b, 0.5);
      expect(mid.center).toEqual({ x: 5, y: 10, z: 15 });
      expect(mid.halfExtents).toEqual({ x: 3, y: 4, z: 5 });
      expect(mid.rotation.approxEquals(Quat.fromAxisAngle(Vec3.UP, Math.PI / 4))).toBe(true);
    });
  });

  describe("spatial queries and 15-axis SAT intersection", () => {
    it("computes worldToLocal, localToWorld, containsPoint, distances, clampPoint, and getParameter", () => {
      const q = Quat.fromAxisAngle(Vec3.UP, Math.PI / 2);
      const b = new OBB3D({ x: 1, y: 2, z: 3 }, { x: 2, y: 1, z: 3 }, q);
      // Local X -> -Z (span 4: z in [1, 5]), Local Y -> +Y (span 2: y in [1, 3]), Local Z -> +X (span 6: x in [-2, 4])

      const worldPt = new Vec3(4, 3, 5);
      const localPt = b.worldToLocal(worldPt);
      expect(b.localToWorld(localPt).approxEquals(worldPt)).toBe(true);

      expect(b.containsPoint({ x: 1, y: 2, z: 3 })).toBe(true);
      expect(b.containsPoint({ x: 3.99, y: 2.99, z: 4.99 })).toBe(true);
      expect(b.containsPoint({ x: 4.1, y: 2, z: 3 })).toBe(false);

      expect(b.signedDistanceToPoint({ x: 1, y: 2, z: 3 })).toBeCloseTo(-1);
      expect(b.signedDistanceToPoint({ x: 4, y: 2, z: 3 })).toBeCloseTo(0);
      expect(b.signedDistanceToPoint({ x: 7, y: 2, z: 3 })).toBeCloseTo(3);
      expect(b.distanceToPoint({ x: 1, y: 2, z: 3 })).toBe(0);
      expect(b.distanceToPoint({ x: 7, y: 7, z: 3 })).toBeCloseTo(5);

      const clamped = b.clampPoint({ x: 10, y: 10, z: 10 });
      expect(clamped.approxEquals({ x: 4, y: 3, z: 5 })).toBe(true);

      const param = b.getParameter({ x: 1, y: 2, z: 3 });
      expect(param.approxEquals({ x: 0.5, y: 0.5, z: 0.5 })).toBe(true);

      const empty = new OBB3D().makeEmpty();
      expect(empty.containsPoint({ x: 0, y: 0, z: 0 })).toBe(false);
      expect(empty.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(empty.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
    });

    it("tests 3D OBB-OBB intersection via 15-axis SAT", () => {
      const a = new OBB3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 1 }, Quat.IDENTITY);
      const overlapping = new OBB3D(
        { x: 1.5, y: 0, z: 0 },
        { x: 1, y: 1, z: 1 },
        Quat.fromAxisAngle(Vec3.UP, Math.PI / 4),
      );
      const separated = new OBB3D(
        { x: 3, y: 0, z: 0 },
        { x: 1, y: 1, z: 1 },
        Quat.fromAxisAngle(Vec3.UP, Math.PI / 4),
      );

      expect(a.intersects(overlapping)).toBe(true);
      expect(a.intersects(separated)).toBe(false);

      // Edge-edge cross-product separating axis test:
      // Two thin tilted bars that overlap in all 6 face-normal projections but miss in 3D
      const bar1 = new OBB3D(
        { x: 0, y: 0, z: 0 },
        { x: 3, y: 0.2, z: 0.2 },
        Quat.fromAxisAngle(Vec3.BACK, Math.PI / 4),
      );
      const bar2 = new OBB3D(
        { x: 0, y: 0, z: 0.6 },
        { x: 3, y: 0.2, z: 0.2 },
        Quat.fromAxisAngle(Vec3.BACK, -Math.PI / 4),
      );
      expect(bar1.intersects(bar2)).toBe(false);

      // Moving bar2 closer along Z causes intersection
      bar2.center.z = 0.2;
      expect(bar1.intersects(bar2)).toBe(true);

      // Empty box never intersects
      expect(a.intersects(new OBB3D().makeEmpty())).toBe(false);
    });
  });

  describe("comparisons and diagnostics", () => {
    it("handles equals, approxEquals (including quaternion double-cover), isFinite, and toString", () => {
      const q = Quat.fromAxisAngle(Vec3.UP, Math.PI / 3);
      const negQ = new Quat(-q.x, -q.y, -q.z, -q.w);

      const a = new OBB3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, q);
      const b = new OBB3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, negQ);

      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b)).toBe(true);
      expect(OBB3D.approxEquals(a, b)).toBe(true);

      expect(a.isFinite()).toBe(true);
      expect(new OBB3D({ x: NaN, y: 0, z: 0 }).isFinite()).toBe(false);
      expect(a.toString()).toContain("OBB3D(");
    });
  });
});
