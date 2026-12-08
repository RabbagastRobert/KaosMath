import { describe, expect, it } from "vitest";

import { Capsule3D } from "../../../src/geometry/3d/Capsule3D.js";
import { OrientedCapsule3D } from "../../../src/geometry/3d/OrientedCapsule3D.js";
import { Mat3 } from "../../../src/matrix/Mat3.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";
import { Vec3 } from "../../../src/vector/Vec3.js";

describe("OrientedCapsule3D", () => {
  describe("construction and constants", () => {
    it("defaults to center (0, 0, 0), halfHeight 0, radius 0, and identity rotation", () => {
      const c = new OrientedCapsule3D();
      expect(c.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(c.halfHeight).toBe(0);
      expect(c.radius).toBe(0);
      expect(c.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(c.isEmpty()).toBe(false);
    });

    it("initializes with cloned center vector and rotation quaternion", () => {
      const center = new Vec3(1, 2, 3);
      const rot = Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 2);
      const c = new OrientedCapsule3D(center, 2.5, 1, rot);

      center.set(99, 99, 99);
      rot.identity();

      expect(c.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.halfHeight).toBe(2.5);
      expect(c.radius).toBe(1);
      expect(c.rotation.approxEquals(Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 2))).toBe(true);
    });

    it("provides deeply frozen ZERO and UNIT constants", () => {
      expect(OrientedCapsule3D.ZERO.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(OrientedCapsule3D.ZERO.halfHeight).toBe(0);
      expect(OrientedCapsule3D.ZERO.radius).toBe(0);
      expect(OrientedCapsule3D.ZERO.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(Object.isFrozen(OrientedCapsule3D.ZERO)).toBe(true);
      expect(Object.isFrozen(OrientedCapsule3D.ZERO.center)).toBe(true);
      expect(Object.isFrozen(OrientedCapsule3D.ZERO.rotation)).toBe(true);

      expect(OrientedCapsule3D.UNIT.center).toEqual({ x: 0, y: 0, z: 0 });
      expect(OrientedCapsule3D.UNIT.halfHeight).toBe(0.5);
      expect(OrientedCapsule3D.UNIT.radius).toBe(1);
      expect(OrientedCapsule3D.UNIT.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(OrientedCapsule3D.segmentLength(OrientedCapsule3D.UNIT)).toBe(1);
      expect(OrientedCapsule3D.totalLength(OrientedCapsule3D.UNIT)).toBe(3);
      expect(Object.isFrozen(OrientedCapsule3D.UNIT)).toBe(true);
      expect(Object.isFrozen(OrientedCapsule3D.UNIT.center)).toBe(true);
      expect(Object.isFrozen(OrientedCapsule3D.UNIT.rotation)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, zero, makeEmpty, copy, and clone", () => {
      const c = new OrientedCapsule3D();
      const q = Quat.fromAxisAngle(Vec3.UP, Math.PI / 3);
      expect(c.set({ x: 1, y: 2, z: 3 }, 4, 1.5, q)).toBe(c);
      expect(c.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.halfHeight).toBe(4);
      expect(c.radius).toBe(1.5);
      expect(c.rotation.equals(q)).toBe(true);

      expect(c.setCenter(7, 8, 9)).toBe(c);
      expect(c.center).toEqual({ x: 7, y: 8, z: 9 });

      expect(c.setCenterVec({ x: 1, y: 2, z: 3 })).toBe(c);
      expect(c.setHalfHeight(5)).toBe(c);
      expect(c.halfHeight).toBe(5);

      expect(c.setSegmentLength(12)).toBe(c);
      expect(c.halfHeight).toBe(6);

      expect(c.setRadius(2)).toBe(c);
      expect(c.radius).toBe(2);

      expect(c.setRotationEuler(Math.PI / 2, 0, 0)).toBe(c);
      expect(c.getAxisY().approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);

      expect(c.setRotationAxisAngle(Vec3.BACK, Math.PI / 2)).toBe(c);
      expect(c.getAxisY().approxEquals({ x: -1, y: 0, z: 0 })).toBe(true);

      const mat = c.getRotationMatrix(new Mat3());
      const cMat = new OrientedCapsule3D().setRotationMat3(mat);
      expect(Quat.rotationEquals(cMat.rotation, c.rotation)).toBe(true);

      const cloned = c.clone();
      expect(cloned).not.toBe(c);
      expect(cloned.center).not.toBe(c.center);
      expect(cloned.rotation).not.toBe(c.rotation);
      expect(cloned.equals(c)).toBe(true);

      expect(c.makeEmpty()).toBe(c);
      expect(c.isEmpty()).toBe(true);
      expect(OrientedCapsule3D.isEmpty(c)).toBe(true);

      expect(c.zero()).toBe(c);
      expect(c.isEmpty()).toBe(false);
      expect(c.equals(OrientedCapsule3D.ZERO)).toBe(true);

      expect(c.copy(cloned)).toBe(c);
      expect(c.equals(cloned)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 1, 2, 3, 4, 1.5, 0, 0, 0, 1, 0]);
      const c = new OrientedCapsule3D();

      expect(c.fromArray(buf, 1)).toBe(c);
      expect(c.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.halfHeight).toBe(4);
      expect(c.radius).toBe(1.5);
      expect(c.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });

      c.set({ x: 2, y: 3, z: 4 }, 5, 2, { x: 0, y: 1, z: 0, w: 0 });
      expect(c.toArray()).toEqual([2, 3, 4, 5, 2, 0, 1, 0, 0]);
      expect(c.toArray(buf, 2)).toBe(buf);
      expect(OrientedCapsule3D.fromArray(buf, 2).equals(c)).toBe(true);

      const cxs = new Float32Array([0, 1]);
      const cys = new Float32Array([0, 2]);
      const czs = new Float32Array([0, 3]);
      const hhs = new Float32Array([0, 4]);
      const rs = new Float32Array([0, 1.5]);
      const qxs = new Float32Array([0, 0]);
      const qys = new Float32Array([0, 0]);
      const qzs = new Float32Array([0, 0]);
      const qws = new Float32Array([0, 1]);

      expect(c.fromSoA(cxs, cys, czs, hhs, rs, qxs, qys, qzs, qws, 1)).toBe(c);
      expect(c.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.halfHeight).toBe(4);
      expect(c.radius).toBe(1.5);
      expect(c.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });

      c.set({ x: 5, y: 6, z: 7 }, 2, 0.5, { x: 0, y: 0, z: 1, w: 0 });
      expect(c.toSoA(cxs, cys, czs, hhs, rs, qxs, qys, qzs, qws, 0)).toBe(c);
      expect(
        OrientedCapsule3D.fromSoA(cxs, cys, czs, hhs, rs, qxs, qys, qzs, qws, 0).equals(c),
      ).toBe(true);
    });
  });

  describe("construction and Capsule3D conversion helpers", () => {
    it("constructs from center/height, endpoints, and converts to/from Capsule3D", () => {
      const rot = Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 2);
      const c = OrientedCapsule3D.fromCenterHeight({ x: 1, y: 2, z: 3 }, 10, 2, rot);
      expect(c.center).toEqual({ x: 1, y: 2, z: 3 });
      expect(c.halfHeight).toBe(3);
      expect(c.radius).toBe(2);
      expect(c.rotation.approxEquals(rot)).toBe(true);

      // Collapsed height <= 2 * radius
      const collapsed = OrientedCapsule3D.fromCenterHeight({ x: 0, y: 0, z: 0 }, 2, 2);
      expect(collapsed.halfHeight).toBe(0);
      expect(collapsed.radius).toBe(2);

      // Segment along X axis from (-2, 1, 3) to (4, 1, 3)
      const fromEp = OrientedCapsule3D.fromEndpoints(
        { x: -2, y: 1, z: 3 },
        { x: 4, y: 1, z: 3 },
        1.5,
      );
      expect(fromEp.center).toEqual({ x: 1, y: 1, z: 3 });
      expect(fromEp.halfHeight).toBeCloseTo(3);
      expect(fromEp.radius).toBe(1.5);
      expect(fromEp.getStart().approxEquals({ x: -2, y: 1, z: 3 })).toBe(true);
      expect(fromEp.getEnd().approxEquals({ x: 4, y: 1, z: 3 })).toBe(true);

      // Opposite to +Y (-Y direction)
      const down = OrientedCapsule3D.fromEndpoints({ x: 0, y: 2, z: 0 }, { x: 0, y: -2, z: 0 }, 1);
      expect(down.getStart().approxEquals({ x: 0, y: 2, z: 0 })).toBe(true);
      expect(down.getEnd().approxEquals({ x: 0, y: -2, z: 0 })).toBe(true);

      // Degenerate zero-length endpoints
      const degen = OrientedCapsule3D.fromEndpoints({ x: 1, y: 2, z: 3 }, { x: 1, y: 2, z: 3 }, 1);
      expect(degen.halfHeight).toBe(0);
      expect(degen.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });

      // Roundtrip with Capsule3D
      const segCap = fromEp.toCapsule();
      expect(segCap.start.approxEquals({ x: -2, y: 1, z: 3 })).toBe(true);
      expect(segCap.end.approxEquals({ x: 4, y: 1, z: 3 })).toBe(true);
      expect(segCap.radius).toBe(1.5);

      const roundtrip = OrientedCapsule3D.fromCapsule(segCap);
      expect(roundtrip.getStart().approxEquals(segCap.start)).toBe(true);
      expect(roundtrip.getEnd().approxEquals(segCap.end)).toBe(true);
      expect(roundtrip.radius).toBe(1.5);

      // Empty conversion
      const emptySeg = new Capsule3D().makeEmpty();
      expect(OrientedCapsule3D.fromCapsule(emptySeg).isEmpty()).toBe(true);
      expect(new OrientedCapsule3D().makeEmpty().toCapsule().isEmpty()).toBe(true);
    });
  });

  describe("metrics, axes, endpoints, and bounds", () => {
    it("computes segmentLength, totalLength, diameter, surfaceArea, volume, axes, and bounds", () => {
      const c = new OrientedCapsule3D({ x: 1, y: 2, z: 3 }, 3, 2, Quat.IDENTITY);
      expect(c.segmentLength()).toBe(6);
      expect(c.totalLength()).toBe(10);
      expect(c.diameter()).toBe(4);
      expect(c.surfaceArea()).toBeCloseTo(2 * Math.PI * 2 * (6 + 4));
      expect(c.volume()).toBeCloseTo(Math.PI * 4 * 6 + (4 / 3) * Math.PI * 8);

      expect(OrientedCapsule3D.segmentLength(c)).toBe(6);
      expect(OrientedCapsule3D.totalLength(c)).toBe(10);
      expect(OrientedCapsule3D.diameter(c)).toBe(4);
      expect(OrientedCapsule3D.surfaceArea(c)).toBeCloseTo(c.surfaceArea());
      expect(OrientedCapsule3D.volume(c)).toBeCloseTo(c.volume());

      const [ax, ay, az] = c.getAxes();
      expect(ax.approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
      expect(ay.approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);
      expect(az.approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);

      const [start, end] = c.getEndpoints();
      expect(start.approxEquals({ x: 1, y: -1, z: 3 })).toBe(true);
      expect(end.approxEquals({ x: 1, y: 5, z: 3 })).toBe(true);

      const bounds = c.getBounds();
      expect(bounds.min.approxEquals({ x: -1, y: -3, z: 1 })).toBe(true);
      expect(bounds.max.approxEquals({ x: 3, y: 7, z: 5 })).toBe(true);

      // Rotate +90 deg around X: local +Y moves to +Z
      c.rotateX(Math.PI / 2);
      expect(c.getAxisY().approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);
      const rotBounds = c.getBounds();
      expect(rotBounds.min.approxEquals({ x: -1, y: 0, z: -2 })).toBe(true);
      expect(rotBounds.max.approxEquals({ x: 3, y: 4, z: 8 })).toBe(true);
    });

    it("handles empty capsule metrics and bounds", () => {
      const e = new OrientedCapsule3D().makeEmpty();
      expect(e.segmentLength()).toBe(0);
      expect(e.totalLength()).toBe(0);
      expect(e.diameter()).toBe(0);
      expect(e.surfaceArea()).toBe(0);
      expect(e.volume()).toBe(0);
      expect(e.getBounds().isEmpty()).toBe(true);
      expect(e.getStart()).toEqual({ x: 0, y: 0, z: 0 });
      expect(e.getEnd()).toEqual({ x: 0, y: 0, z: 0 });
      expect(e.containsPoint({ x: 0, y: 0, z: 0 })).toBe(false);
      expect(e.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
      expect(e.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
    });
  });

  describe("transformations", () => {
    it("supports translate, rotate variants, scale, expandByScalar, and lerp", () => {
      const c = new OrientedCapsule3D({ x: 1, y: 2, z: 3 }, 2, 1, Quat.IDENTITY);
      c.translate({ x: 4, y: -1, z: 2 });
      expect(c.center).toEqual({ x: 5, y: 1, z: 5 });

      c.rotateZ(Math.PI / 2);
      expect(c.getAxisY().approxEquals({ x: -1, y: 0, z: 0 })).toBe(true);

      c.rotateWorld(Quat.fromAxisAngle(Vec3.UP, Math.PI / 2));
      expect(c.getAxisY().approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);

      c.rotate(Quat.fromAxisAngle(Vec3.RIGHT, -Math.PI / 2));
      expect(c.getAxisY().approxEquals({ x: 0, y: 0, z: 1 })).toBe(false);

      const c2 = new OrientedCapsule3D({ x: 0, y: 0, z: 0 }, 2, 1, Quat.IDENTITY);
      c2.rotateAxisAngle(Vec3.RIGHT, Math.PI / 2);
      expect(c2.getAxisY().approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);

      c2.scale(-3);
      expect(c2.halfHeight).toBe(6);
      expect(c2.radius).toBe(3);

      c2.expandByScalar(1);
      expect(c2.radius).toBe(4);
      c2.expandByScalar(-10);
      expect(c2.radius).toBe(0);

      const lerped = OrientedCapsule3D.lerp(
        new OrientedCapsule3D({ x: 0, y: 0, z: 0 }, 2, 1, Quat.IDENTITY),
        new OrientedCapsule3D(
          { x: 4, y: 6, z: 8 },
          6,
          3,
          Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 2),
        ),
        0.5,
      );
      expect(lerped.center).toEqual({ x: 2, y: 3, z: 4 });
      expect(lerped.halfHeight).toBe(4);
      expect(lerped.radius).toBe(2);
      expect(
        Quat.rotationEquals(lerped.rotation, Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 4)),
      ).toBe(true);

      // No-op on empty
      const empty = new OrientedCapsule3D().makeEmpty();
      empty
        .translate({ x: 1, y: 2, z: 3 })
        .rotateX(1)
        .rotateY(1)
        .rotateZ(1)
        .scale(2)
        .expandByScalar(3);
      expect(empty.isEmpty()).toBe(true);
    });

    it("transforms by Transform3D and Mat4 consistently with Capsule3D", () => {
      const c = new OrientedCapsule3D(
        { x: 1, y: -2, z: 3 },
        3,
        1,
        Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 6),
      );
      const t = new Transform3D({ x: 5, y: -3, z: 2 }, Quat.fromAxisAngle(Vec3.UP, Math.PI / 3), {
        x: 2,
        y: 2,
        z: 2,
      });

      const transformed = OrientedCapsule3D.transformByTransform3D(c, t);
      const expected = Capsule3D.transformByTransform3D(c.toCapsule(), t);
      const actualAsCap = transformed.toCapsule();

      expect(actualAsCap.start.approxEquals(expected.start, 1e-5)).toBe(true);
      expect(actualAsCap.end.approxEquals(expected.end, 1e-5)).toBe(true);
      expect(actualAsCap.radius).toBeCloseTo(expected.radius);

      // Non-uniform scale
      const nonUniform = new Transform3D(
        { x: 1, y: 2, z: -1 },
        Quat.fromAxisAngle(Vec3.BACK, Math.PI / 4),
        { x: 3, y: 1.5, z: 2 },
      );
      const nuTransformed = OrientedCapsule3D.transformByTransform3D(c, nonUniform);
      const nuExpected = Capsule3D.transformByTransform3D(c.toCapsule(), nonUniform);
      const nuActualCap = nuTransformed.toCapsule();
      expect(nuActualCap.start.approxEquals(nuExpected.start, 1e-5)).toBe(true);
      expect(nuActualCap.end.approxEquals(nuExpected.end, 1e-5)).toBe(true);
      expect(nuActualCap.radius).toBeCloseTo(nuExpected.radius);

      // Mat4 affine transform
      const m = Mat4.fromTranslation(3, 4, -2)
        .mul(Mat4.fromRotationY(Math.PI / 2))
        .mul(Mat4.fromScaling(2, 1, 3));
      const mTransformed = OrientedCapsule3D.transformByMat4(c, m);
      const mExpected = Capsule3D.transformByMat4(c.toCapsule(), m);
      const mActualCap = mTransformed.toCapsule();
      expect(mActualCap.start.approxEquals(mExpected.start, 1e-5)).toBe(true);
      expect(mActualCap.end.approxEquals(mExpected.end, 1e-5)).toBe(true);
      expect(mActualCap.radius).toBeCloseTo(mExpected.radius);
    });
  });

  describe("spatial queries and intersection", () => {
    it("transforms points between world and local space", () => {
      const c = new OrientedCapsule3D(
        { x: 1, y: 2, z: 3 },
        4,
        1,
        Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 2),
      );
      const worldPt = c.localToWorld({ x: 1, y: 2, z: 3 });
      expect(worldPt.approxEquals({ x: 2, y: -1, z: 5 })).toBe(true);
      expect(c.worldToLocal(worldPt).approxEquals({ x: 1, y: 2, z: 3 })).toBe(true);
    });

    it("computes containsPoint, signedDistanceToPoint, distanceToPoint, closestPointOnSegment, and clampPoint", () => {
      // Capsule aligned along Z axis centered at origin, halfHeight 2, radius 1
      const c = new OrientedCapsule3D(
        { x: 0, y: 0, z: 0 },
        2,
        1,
        Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 2),
      );

      expect(c.containsPoint({ x: 0, y: 0, z: 0 })).toBe(true);
      expect(c.containsPoint({ x: 0, y: 0, z: 3 })).toBe(true);
      expect(c.containsPoint({ x: 1, y: 0, z: 0 })).toBe(true);
      expect(c.containsPoint({ x: 0, y: 0, z: 3.1 })).toBe(false);
      expect(c.containsPoint({ x: 1.1, y: 0, z: 0 })).toBe(false);

      expect(c.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBeCloseTo(-1);
      expect(c.signedDistanceToPoint({ x: 1, y: 0, z: 0 })).toBeCloseTo(0);
      expect(c.signedDistanceToPoint({ x: 4, y: 0, z: 0 })).toBeCloseTo(3);
      expect(c.signedDistanceToPoint({ x: 0, y: 0, z: 5 })).toBeCloseTo(2);

      expect(c.distanceToPoint({ x: 0.5, y: 0, z: 1 })).toBe(0);
      expect(c.distanceToPoint({ x: 0, y: 0, z: 5 })).toBeCloseTo(2);

      expect(c.closestPointOnSegment({ x: 3, y: 4, z: 5 }).approxEquals({ x: 0, y: 0, z: 2 })).toBe(
        true,
      );
      expect(c.clampPoint({ x: 0.5, y: 0, z: 1 }).approxEquals({ x: 0.5, y: 0, z: 1 })).toBe(true);
      expect(c.clampPoint({ x: 0, y: 0, z: 5 }).approxEquals({ x: 0, y: 0, z: 3 })).toBe(true);
      expect(c.clampPoint({ x: 4, y: 0, z: 0 }).approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
    });

    it("detects capsule-capsule intersection in 3D", () => {
      const a = new OrientedCapsule3D({ x: 0, y: 0, z: 0 }, 2, 1, Quat.IDENTITY);
      const b = new OrientedCapsule3D(
        { x: 1.5, y: 0, z: 0 },
        2,
        1,
        Quat.fromAxisAngle(Vec3.RIGHT, Math.PI / 2),
      );
      const far = new OrientedCapsule3D({ x: 10, y: 0, z: 0 }, 2, 1, Quat.IDENTITY);
      const touching = new OrientedCapsule3D({ x: 2, y: 0, z: 0 }, 2, 1, Quat.IDENTITY);
      const empty = new OrientedCapsule3D().makeEmpty();

      expect(a.intersects(b)).toBe(true);
      expect(a.intersects(touching)).toBe(true);
      expect(a.intersects(far)).toBe(false);
      expect(a.intersects(empty)).toBe(false);
      expect(empty.intersects(a)).toBe(false);

      // Skew capsules separated in Z
      const skewClose = new OrientedCapsule3D(
        { x: 0, y: 0, z: 1.9 },
        2,
        1,
        Quat.fromAxisAngle(Vec3.BACK, Math.PI / 2),
      );
      const skewFar = new OrientedCapsule3D(
        { x: 0, y: 0, z: 2.1 },
        2,
        1,
        Quat.fromAxisAngle(Vec3.BACK, Math.PI / 2),
      );
      expect(a.intersects(skewClose)).toBe(true);
      expect(a.intersects(skewFar)).toBe(false);

      // Degenerate spheres
      const s1 = new OrientedCapsule3D({ x: 0, y: 0, z: 0 }, 0, 1, Quat.IDENTITY);
      const s2 = new OrientedCapsule3D({ x: 1.9, y: 0, z: 0 }, 0, 1, Quat.IDENTITY);
      const s3 = new OrientedCapsule3D({ x: 2.1, y: 0, z: 0 }, 0, 1, Quat.IDENTITY);
      expect(s1.intersects(s2)).toBe(true);
      expect(s1.intersects(s3)).toBe(false);
    });

    it("supports equals, approxEquals with quaternion double-cover, isFinite, and toString", () => {
      const q = Quat.fromAxisAngle(Vec3.UP, Math.PI / 3);
      const negQ = new Quat(-q.x, -q.y, -q.z, -q.w);
      const a = new OrientedCapsule3D({ x: 1, y: 2, z: 3 }, 4, 1.5, q);
      const b = new OrientedCapsule3D({ x: 1, y: 2, z: 3 }, 4, 1.5, negQ);

      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b)).toBe(true);
      expect(OrientedCapsule3D.approxEquals(a, b)).toBe(true);
      expect(a.isFinite()).toBe(true);
      expect(new OrientedCapsule3D({ x: NaN, y: 0, z: 0 }, 1, 1).isFinite()).toBe(false);
      expect(a.toString()).toContain("OrientedCapsule3D(");
    });
  });
});
