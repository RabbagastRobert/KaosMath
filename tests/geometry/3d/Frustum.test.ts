import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Frustum } from "../../../src/geometry/3d/Frustum.js";
import { Plane } from "../../../src/geometry/3d/Plane.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Frustum", () => {
  describe("construction, defaults, constants & immutability", () => {
    it("constructs default unit frustum matching Frustum.UNIT", () => {
      const f = new Frustum();
      expect(f.equals(Frustum.UNIT)).toBe(true);
      expect(Frustum.STRIDE).toBe(24);
      expect(Frustum.EPSILON).toBeGreaterThan(0);
    });

    it("deeply freezes Frustum.UNIT", () => {
      expect(Object.isFrozen(Frustum.UNIT)).toBe(true);
      for (const plane of [
        Frustum.UNIT.left,
        Frustum.UNIT.right,
        Frustum.UNIT.bottom,
        Frustum.UNIT.top,
        Frustum.UNIT.near,
        Frustum.UNIT.far,
      ]) {
        expect(Object.isFrozen(plane)).toBe(true);
        expect(Object.isFrozen(plane.normal)).toBe(true);
      }
    });

    it("constructs from custom planes with deep copy", () => {
      const left = new Plane({ x: -1, y: 0, z: 0 }, -2);
      const right = new Plane({ x: 1, y: 0, z: 0 }, -3);
      const bottom = new Plane({ x: 0, y: -1, z: 0 }, -4);
      const top = new Plane({ x: 0, y: 1, z: 0 }, -5);
      const near = new Plane({ x: 0, y: 0, z: 1 }, -6);
      const far = new Plane({ x: 0, y: 0, z: -1 }, -7);

      const f = new Frustum(left, right, bottom, top, near, far);
      left.constant = -99;
      left.normal.x = 0;

      expect(f.left.constant).toBe(-2);
      expect(f.left.normal.x).toBe(-1);
      expect(f.right.constant).toBe(-3);
      expect(f.bottom.constant).toBe(-4);
      expect(f.top.constant).toBe(-5);
      expect(f.near.constant).toBe(-6);
      expect(f.far.constant).toBe(-7);
    });

    it("supports partial constructor arguments defaulting unspecified planes", () => {
      const f = new Frustum(new Plane({ x: -1, y: 0, z: 0 }, -5));
      expect(f.left.constant).toBe(-5);
      expect(f.right.equals(Frustum.UNIT.right)).toBe(true);
      expect(f.far.equals(Frustum.UNIT.far)).toBe(true);
    });
  });

  describe("set, copy, clone, from, getPlanes & normalize", () => {
    it("sets, copies, clones, and constructs via static from", () => {
      const src = new Frustum(
        new Plane({ x: -1, y: 0, z: 0 }, -2),
        new Plane({ x: 1, y: 0, z: 0 }, -3),
        new Plane({ x: 0, y: -1, z: 0 }, -4),
        new Plane({ x: 0, y: 1, z: 0 }, -5),
        new Plane({ x: 0, y: 0, z: 1 }, -6),
        new Plane({ x: 0, y: 0, z: -1 }, -7),
      );

      const f = new Frustum();
      expect(f.set(src.left, src.right, src.bottom, src.top, src.near, src.far)).toBe(f);
      expect(f.equals(src)).toBe(true);

      const copied = new Frustum();
      expect(copied.copy(src)).toBe(copied);
      expect(copied.equals(src)).toBe(true);
      copied.left.constant = -100;
      expect(src.left.constant).toBe(-2);

      const cloned = src.clone();
      expect(cloned).not.toBe(src);
      expect(cloned.equals(src)).toBe(true);

      const fromDefault = Frustum.from(src);
      expect(fromDefault.equals(src)).toBe(true);

      const out = new Frustum();
      expect(Frustum.from(src, out)).toBe(out);
      expect(out.equals(src)).toBe(true);
    });

    it("returns live plane references from getPlanes", () => {
      const f = new Frustum();
      const planes = f.getPlanes();
      expect(planes).toHaveLength(6);
      expect(planes[0]).toBe(f.left);
      expect(planes[1]).toBe(f.right);
      expect(planes[2]).toBe(f.bottom);
      expect(planes[3]).toBe(f.top);
      expect(planes[4]).toBe(f.near);
      expect(planes[5]).toBe(f.far);
    });

    it("normalizes all 6 planes to unit length", () => {
      const f = new Frustum(
        new Plane({ x: -2, y: 0, z: 0 }, -4),
        new Plane({ x: 3, y: 0, z: 0 }, -9),
        new Plane({ x: 0, y: -5, z: 0 }, -10),
        new Plane({ x: 0, y: 4, z: 0 }, -8),
        new Plane({ x: 0, y: 0, z: 2 }, -6),
        new Plane({ x: 0, y: 0, z: -10 }, -20),
      );
      expect(f.normalize()).toBe(f);
      expect(f.left.normal).toEqual({ x: -1, y: 0, z: 0 });
      expect(f.left.constant).toBeCloseTo(-2);
      expect(f.right.normal).toEqual({ x: 1, y: 0, z: 0 });
      expect(f.right.constant).toBeCloseTo(-3);
      expect(f.bottom.constant).toBeCloseTo(-2);
      expect(f.top.constant).toBeCloseTo(-2);
      expect(f.near.constant).toBeCloseTo(-3);
      expect(f.far.constant).toBeCloseTo(-2);
    });
  });

  describe("array & SoA serialization", () => {
    it("round-trips toArray and fromArray with default and non-zero offsets", () => {
      const f = Frustum.fromMat4(Mat4.ortho(-2, 4, -3, 5, 1, 11));

      const arr = f.toArray();
      expect(arr).toHaveLength(Frustum.STRIDE);
      expect(Frustum.fromArray(arr).equals(f)).toBe(true);

      const buf = new Float32Array(30);
      expect(f.toArray(buf, 5)).toBe(buf);
      const out = new Frustum();
      expect(Frustum.fromArray(buf, 5, out)).toBe(out);
      expect(out.approxEquals(f, 1e-6)).toBe(true);

      const inst = new Frustum();
      expect(inst.fromArray(buf, 5)).toBe(inst);
      expect(inst.approxEquals(f, 1e-6)).toBe(true);
    });

    it("round-trips toSoA and fromSoA (instance and static) at non-zero index", () => {
      const f = Frustum.fromMat4(Mat4.ortho(-2, 4, -3, 5, 1, 11));
      const count = 4;
      const lefts = new Float32Array(count * 4);
      const rights = new Float32Array(count * 4);
      const bottoms = new Float32Array(count * 4);
      const tops = new Float32Array(count * 4);
      const nears = new Float32Array(count * 4);
      const fars = new Float32Array(count * 4);

      expect(f.toSoA(lefts, rights, bottoms, tops, nears, fars, 2)).toBe(f);
      const readInst = new Frustum();
      expect(readInst.fromSoA(lefts, rights, bottoms, tops, nears, fars, 2)).toBe(readInst);
      expect(readInst.approxEquals(f, 1e-6)).toBe(true);

      Frustum.toSoA(Frustum.UNIT, lefts, rights, bottoms, tops, nears, fars, 3);
      const out = new Frustum();
      expect(Frustum.fromSoA(lefts, rights, bottoms, tops, nears, fars, 3, out)).toBe(out);
      expect(out.equals(Frustum.UNIT)).toBe(true);
    });
  });

  describe("projection matrix extraction (GL, ZO, ReversedZO & infinite far)", () => {
    it("extracts equivalent planes from ortho, orthoZO, and orthoReversedZO", () => {
      const fGL = Frustum.fromMat4(Mat4.ortho(-2, 4, -3, 5, 1, 11));
      const fZO = Frustum.fromMat4ZO(Mat4.orthoZO(-2, 4, -3, 5, 1, 11));
      const fRev = Frustum.fromMat4ReversedZO(Mat4.orthoReversedZO(-2, 4, -3, 5, 1, 11));

      expect(fZO.approxEquals(fGL, 1e-5)).toBe(true);
      expect(fRev.approxEquals(fGL, 1e-5)).toBe(true);
      expect(fGL.hasInfiniteFar()).toBe(false);

      const bounds = fGL.getBounds();
      expect(bounds.min.x).toBeCloseTo(-2);
      expect(bounds.max.x).toBeCloseTo(4);
      expect(bounds.min.y).toBeCloseTo(-3);
      expect(bounds.max.y).toBeCloseTo(5);
      expect(bounds.min.z).toBeCloseTo(-11);
      expect(bounds.max.z).toBeCloseTo(-1);
    });

    it("extracts equivalent planes from perspective, perspectiveZO, and perspectiveReversedZO", () => {
      const fGL = Frustum.fromMat4(Mat4.perspective(Math.PI / 2, 1, 1, 10));
      const fZO = Frustum.fromMat4ZO(Mat4.perspectiveZO(Math.PI / 2, 1, 1, 10));
      const fRev = Frustum.fromMat4ReversedZO(Mat4.perspectiveReversedZO(Math.PI / 2, 1, 1, 10));

      expect(fZO.approxEquals(fGL, 1e-5)).toBe(true);
      expect(fRev.approxEquals(fGL, 1e-5)).toBe(true);

      // Static out-parameter variants
      const outGL = new Frustum();
      const outZO = new Frustum();
      const outRev = new Frustum();
      expect(Frustum.fromMat4(Mat4.perspective(Math.PI / 2, 1, 1, 10), outGL)).toBe(outGL);
      expect(Frustum.fromMat4ZO(Mat4.perspectiveZO(Math.PI / 2, 1, 1, 10), outZO)).toBe(outZO);
      expect(
        Frustum.fromMat4ReversedZO(Mat4.perspectiveReversedZO(Math.PI / 2, 1, 1, 10), outRev),
      ).toBe(outRev);
      expect(outGL.equals(fGL)).toBe(true);
      expect(outZO.equals(fZO)).toBe(true);
      expect(outRev.equals(fRev)).toBe(true);

      expect(fGL.signedDistanceToPoint({ x: 0, y: 0, z: -5 })).toBeLessThan(0);
      expect(fGL.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBeGreaterThan(0);
      expect(fGL.signedDistanceToPoint({ x: 0, y: 0, z: -12 })).toBeGreaterThan(0);
      expect(fGL.signedDistanceToPoint({ x: 6, y: 0, z: -5 })).toBeGreaterThan(0);
    });

    it("handles infinite far plane from perspectiveReversedZO(..., Infinity)", () => {
      const m = Mat4.perspectiveReversedZO(Math.PI / 2, 1, 1, Number.POSITIVE_INFINITY);
      const f = Frustum.fromMat4ReversedZO(m);

      expect(f.hasInfiniteFar()).toBe(true);
      expect(Frustum.hasInfiniteFar(f)).toBe(true);
      expect(f.far.normal).toEqual({ x: 0, y: 0, z: 0 });
      expect(f.far.constant).toBe(Number.NEGATIVE_INFINITY);
      expect(f.isFinite()).toBe(false);

      // Inside arbitrarily deep
      expect(f.signedDistanceToPoint({ x: 0, y: 0, z: -10000 })).toBeLessThan(0);
      expect(f.distanceToPoint({ x: 0, y: 0, z: -10000 })).toBe(0);
      expect(f.distanceToPointSq({ x: 0, y: 0, z: -10000 })).toBe(0);

      // Behind near plane
      expect(f.signedDistanceToPoint({ x: 0, y: 0, z: 2 })).toBeCloseTo(3);
      expect(f.distanceToPoint({ x: 0, y: 0, z: 2 })).toBeCloseTo(3);

      // Outside right plane at z = -5 (right plane x = -z = 5, outward normal (1, 0, 1)/sqrt(2))
      expect(f.distanceToPoint({ x: 7, y: 0, z: -5 })).toBeCloseTo(2 / Math.SQRT2, 5);

      // Outside near-top-right edge ray (t, t, -t): closest point is (10/3, 10/3, -10/3), dist = sqrt(78)/3
      expect(f.distanceToPoint({ x: 4, y: 5, z: -1 })).toBeCloseTo(Math.sqrt(78) / 3, 5);
      expect(f.distanceToPointSq({ x: 4, y: 5, z: -1 })).toBeCloseTo(78 / 9, 4);

      // Behind near plane and outside corner: nearest point is nearTR = (1, 1, -1), dist = sqrt(9+16+144) = 13
      expect(f.distanceToPoint({ x: 4, y: 5, z: 11 })).toBeCloseTo(13, 5);
      expect(f.distanceToPointSq({ x: 4, y: 5, z: 11 })).toBeCloseTo(169, 4);

      // Capped corners with maxFarDistance = 9 => cap at z = -10
      const cappedCorners = f.getCorners(9);
      expect(cappedCorners[2].x).toBeCloseTo(1);
      expect(cappedCorners[2].y).toBeCloseTo(1);
      expect(cappedCorners[2].z).toBeCloseTo(-1);
      expect(cappedCorners[6].x).toBeCloseTo(10);
      expect(cappedCorners[6].y).toBeCloseTo(10);
      expect(cappedCorners[6].z).toBeCloseTo(-10);

      // Uncapped corners project to ±Infinity
      const infCorners = f.getCorners();
      expect(infCorners[4].x).toBe(Number.NEGATIVE_INFINITY);
      expect(infCorners[4].y).toBe(Number.NEGATIVE_INFINITY);
      expect(infCorners[4].z).toBe(Number.NEGATIVE_INFINITY);
      expect(infCorners[6].x).toBe(Number.POSITIVE_INFINITY);
      expect(infCorners[6].y).toBe(Number.POSITIVE_INFINITY);
      expect(infCorners[6].z).toBe(Number.NEGATIVE_INFINITY);

      // Capped bounds
      const cappedBounds = f.getBounds(9);
      expect(cappedBounds.min.x).toBeCloseTo(-10);
      expect(cappedBounds.max.x).toBeCloseTo(10);
      expect(cappedBounds.min.y).toBeCloseTo(-10);
      expect(cappedBounds.max.y).toBeCloseTo(10);
      expect(cappedBounds.min.z).toBeCloseTo(-10);
      expect(cappedBounds.max.z).toBeCloseTo(-1);

      // Uncapped bounds expand to ±Infinity
      const infBounds = f.getBounds();
      expect(infBounds.min.x).toBe(Number.NEGATIVE_INFINITY);
      expect(infBounds.max.x).toBe(Number.POSITIVE_INFINITY);
      expect(infBounds.min.y).toBe(Number.NEGATIVE_INFINITY);
      expect(infBounds.max.y).toBe(Number.POSITIVE_INFINITY);
      expect(infBounds.min.z).toBe(Number.NEGATIVE_INFINITY);
      expect(infBounds.max.z).toBeCloseTo(-1);

      // Support with finite maxFarDistance
      const sup = f.getSupport({ x: 1, y: 1, z: -1 }, 9);
      expect(sup.x).toBeCloseTo(10);
      expect(sup.y).toBeCloseTo(10);
      expect(sup.z).toBeCloseTo(-10);
    });

    it("handles infinite far plane with parallel side planes (degenerate infinite corner projection)", () => {
      const f = new Frustum();
      f.far.normal.set(0, 0, 0);
      f.far.constant = Number.NEGATIVE_INFINITY;
      // Parallel left & bottom -> cross product is 0 in projectInfiniteCorner / expandBoxByInfiniteCorner
      f.bottom.copy(f.left);
      const corners = f.getCorners();
      expect(corners[4].equals(corners[0])).toBe(true);
      const bounds = f.getBounds();
      expect(bounds.min.z).toBe(Number.NEGATIVE_INFINITY);
    });
  });

  describe("getCorners, getBounds & getSupport", () => {
    it("computes all 8 corners in [nearBL, nearBR, nearTR, nearTL, farBL, farBR, farTR, farTL] order", () => {
      const fp = Frustum.fromMat4(Mat4.perspective(Math.PI / 2, 1, 1, 10));
      const outTuple: [Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3, Vec3] = [
        new Vec3(),
        new Vec3(),
        new Vec3(),
        new Vec3(),
        new Vec3(),
        new Vec3(),
        new Vec3(),
        new Vec3(),
      ];
      const corners = fp.getCorners(undefined, outTuple);
      expect(corners).toBe(outTuple);
      // Near plane z = -1, half-extents = 1
      expect(corners[0].approxEquals({ x: -1, y: -1, z: -1 })).toBe(true);
      expect(corners[1].approxEquals({ x: 1, y: -1, z: -1 })).toBe(true);
      expect(corners[2].approxEquals({ x: 1, y: 1, z: -1 })).toBe(true);
      expect(corners[3].approxEquals({ x: -1, y: 1, z: -1 })).toBe(true);
      // Far plane z = -10, half-extents = 10
      expect(corners[4].approxEquals({ x: -10, y: -10, z: -10 })).toBe(true);
      expect(corners[5].approxEquals({ x: 10, y: -10, z: -10 })).toBe(true);
      expect(corners[6].approxEquals({ x: 10, y: 10, z: -10 })).toBe(true);
      expect(corners[7].approxEquals({ x: -10, y: 10, z: -10 })).toBe(true);
    });

    it("falls back to origin for degenerate parallel triple-plane intersections", () => {
      const p = new Plane({ x: 1, y: 0, z: 0 }, -1);
      const deg = new Frustum(p, p, p, p, p, p);
      const corners = deg.getCorners();
      for (const c of corners) {
        expect(c).toEqual({ x: 0, y: 0, z: 0 });
      }
      const bounds = deg.getBounds();
      expect(bounds.min).toEqual({ x: 0, y: 0, z: 0 });
      expect(bounds.max).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("computes tight AABB via getBounds with custom out target", () => {
      const out = new AABB3D();
      const b = Frustum.getBounds(Frustum.UNIT, undefined, out);
      expect(b).toBe(out);
      expect(b.min).toEqual({ x: -1, y: -1, z: -1 });
      expect(b.max).toEqual({ x: 1, y: 1, z: 1 });
    });

    it("computes convex support points via getSupport (instance and static)", () => {
      const unit = Frustum.from(Frustum.UNIT);
      const out = new Vec3();
      expect(unit.getSupport({ x: 1, y: 1, z: 1 }, undefined, out)).toBe(out);
      expect(out).toEqual({ x: 1, y: 1, z: 1 });

      const neg = Frustum.getSupport(Frustum.UNIT, { x: -1, y: -2, z: -3 });
      expect(neg).toEqual({ x: -1, y: -1, z: -1 });

      const fp = Frustum.fromMat4(Mat4.perspective(Math.PI / 2, 1, 1, 10));
      expect(fp.getSupport({ x: 0, y: 0, z: 1 }).z).toBeCloseTo(-1);
      expect(fp.getSupport({ x: 1, y: -1, z: -1 }).approxEquals({ x: 10, y: -10, z: -10 })).toBe(
        true,
      );
    });
  });

  describe("transforms (translate, transformByTransform3D, transformByMat4)", () => {
    it("translates mutably and non-mutably", () => {
      const f = Frustum.from(Frustum.UNIT);
      expect(f.translate({ x: 5, y: -3, z: 2 })).toBe(f);
      expect(f.signedDistanceToPoint({ x: 5, y: -3, z: 2 })).toBeCloseTo(-1);
      const b = f.getBounds();
      expect(b.min).toEqual({ x: 4, y: -4, z: 1 });
      expect(b.max).toEqual({ x: 6, y: -2, z: 3 });

      const out = new Frustum();
      const t = Frustum.translate(Frustum.UNIT, { x: 10, y: 0, z: 0 }, out);
      expect(t).toBe(out);
      expect(t.signedDistanceToPoint({ x: 10, y: 0, z: 0 })).toBeCloseTo(-1);
    });

    it("transforms by Transform3D (mutating and static out)", () => {
      const t = new Transform3D(
        { x: 10, y: 20, z: 30 },
        Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
        { x: 2, y: 3, z: 4 },
      );

      const out = new Frustum();
      const res = Frustum.transformByTransform3D(Frustum.UNIT, t, out);
      expect(res).toBe(out);

      // Rotated 90 deg around Y: local X (scaled by 2) -> -Z, local Z (scaled by 4) -> +X
      const b = res.getBounds();
      expect(b.min.x).toBeCloseTo(10 - 4);
      expect(b.max.x).toBeCloseTo(10 + 4);
      expect(b.min.y).toBeCloseTo(20 - 3);
      expect(b.max.y).toBeCloseTo(20 + 3);
      expect(b.min.z).toBeCloseTo(30 - 2);
      expect(b.max.z).toBeCloseTo(30 + 2);

      const mut = new Frustum();
      expect(mut.transformByTransform3D(t)).toBe(mut);
      expect(mut.approxEquals(res, 1e-6)).toBe(true);
    });

    it("transforms by Mat4 (mutating and static out)", () => {
      const m = Mat4.fromTranslation(2, 3, 4).mul(Mat4.fromScaling(2, 3, 5));
      const out = new Frustum();
      const res = Frustum.transformByMat4(Frustum.UNIT, m, out);
      expect(res).toBe(out);

      const b = res.getBounds();
      expect(b.min.x).toBeCloseTo(0);
      expect(b.max.x).toBeCloseTo(4);
      expect(b.min.y).toBeCloseTo(0);
      expect(b.max.y).toBeCloseTo(6);
      expect(b.min.z).toBeCloseTo(-1);
      expect(b.max.z).toBeCloseTo(9);

      const mut = new Frustum();
      expect(mut.transformByMat4(m)).toBe(mut);
      expect(mut.approxEquals(res, 1e-6)).toBe(true);
    });
  });

  describe("spatial queries (signedDistanceToPoint, distanceToPoint, distanceToPointSq)", () => {
    it("computes signed and unsigned distances inside, on boundary, and outside all 6 faces", () => {
      const f = new Frustum(); // [-1, 1]^3

      // Inside
      expect(f.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBeCloseTo(-1);
      expect(f.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(0);
      expect(f.distanceToPointSq({ x: 0, y: 0, z: 0 })).toBe(0);

      // On face
      expect(f.signedDistanceToPoint({ x: 1, y: 0, z: 0 })).toBeCloseTo(0);
      expect(f.distanceToPoint({ x: 1, y: 0, z: 0 })).toBe(0);
      expect(f.distanceToPointSq({ x: 1, y: 0, z: 0 })).toBe(0);

      // Outside each of the 6 faces
      expect(f.distanceToPoint({ x: -4, y: 0, z: 0 })).toBeCloseTo(3); // left
      expect(f.distanceToPoint({ x: 4, y: 0, z: 0 })).toBeCloseTo(3); // right
      expect(f.distanceToPoint({ x: 0, y: -5, z: 0 })).toBeCloseTo(4); // bottom
      expect(f.distanceToPoint({ x: 0, y: 5, z: 0 })).toBeCloseTo(4); // top
      expect(f.distanceToPoint({ x: 0, y: 0, z: 6 })).toBeCloseTo(5); // near (+z)
      expect(f.distanceToPoint({ x: 0, y: 0, z: -6 })).toBeCloseTo(5); // far (-z)
    });

    it("computes exact Euclidean distance outside edges and corners (all Voronoi regions)", () => {
      const f = new Frustum(); // [-1, 1]^3

      // Outside edge (right + top): (4, 5, 0) -> dist to (1, 1, 0) = 5
      expect(f.distanceToPoint({ x: 4, y: 5, z: 0 })).toBeCloseTo(5);
      expect(f.distanceToPointSq({ x: 4, y: 5, z: 0 })).toBeCloseTo(25);

      // Outside edge (left + bottom): (-4, -5, 0) -> dist to (-1, -1, 0) = 5
      expect(f.distanceToPoint({ x: -4, y: -5, z: 0 })).toBeCloseTo(5);

      // Outside edge (near + top): (0, 4, 5) -> dist to (0, 1, 1) = 5
      expect(f.distanceToPoint({ x: 0, y: 4, z: 5 })).toBeCloseTo(5);

      // Outside edge (far + left): (-4, 0, -5) -> dist to (-1, 0, -1) = 5
      expect(f.distanceToPoint({ x: -4, y: 0, z: -5 })).toBeCloseTo(5);

      // Outside 3D corner (right + top + near): (3, 4, 7) -> dist to (1, 1, 1) = sqrt(4+9+36) = 7
      expect(f.distanceToPoint({ x: 3, y: 4, z: 7 })).toBeCloseTo(7);
      expect(f.distanceToPointSq({ x: 3, y: 4, z: 7 })).toBeCloseTo(49);

      // Outside 3D corner (left + bottom + far): (-3, -4, -7) -> dist to (-1, -1, -1) = 7
      expect(Frustum.distanceToPoint(f, { x: -3, y: -4, z: -7 })).toBeCloseTo(7);
      expect(Frustum.distanceToPointSq(f, { x: -3, y: -4, z: -7 })).toBeCloseTo(49);
    });
  });

  describe("comparisons & diagnostics", () => {
    it("supports equals and approxEquals (instance and static)", () => {
      const a = new Frustum();
      const b = new Frustum();
      expect(a.equals(b)).toBe(true);
      expect(Frustum.equals(a, b)).toBe(true);

      b.far.constant = -1 + 1e-7;
      expect(a.equals(b)).toBe(false);
      expect(a.approxEquals(b, 1e-6)).toBe(true);
      expect(Frustum.approxEquals(a, b, 1e-6)).toBe(true);
      expect(a.approxEquals(b, 1e-8)).toBe(false);
    });

    it("checks isFinite for finite, NaN, and Infinity components", () => {
      const f = new Frustum();
      expect(f.isFinite()).toBe(true);

      f.top.constant = Number.NaN;
      expect(f.isFinite()).toBe(false);

      f.top.constant = -1;
      f.left.normal.x = Number.POSITIVE_INFINITY;
      expect(f.isFinite()).toBe(false);
    });

    it("formats toString with all 6 planes", () => {
      const s = new Frustum().toString();
      expect(s).toContain("Frustum(");
      expect(s).toContain("left=");
      expect(s).toContain("right=");
      expect(s).toContain("bottom=");
      expect(s).toContain("top=");
      expect(s).toContain("near=");
      expect(s).toContain("far=");
    });
  });
});
