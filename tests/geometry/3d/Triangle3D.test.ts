import { describe, expect, it } from "vitest";

import { AABB3D } from "../../../src/geometry/3d/AABB3D.js";
import { Plane } from "../../../src/geometry/3d/Plane.js";
import { Triangle3D } from "../../../src/geometry/3d/Triangle3D.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Vec3 } from "../../../src/linear/Vec3.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Triangle3D", () => {
  describe("construction and constants", () => {
    it("defaults to a = b = c = (0, 0, 0)", () => {
      const t = new Triangle3D();
      expect(t.a).toEqual({ x: 0, y: 0, z: 0 });
      expect(t.b).toEqual({ x: 0, y: 0, z: 0 });
      expect(t.c).toEqual({ x: 0, y: 0, z: 0 });
      expect(t.equals(Triangle3D.ZERO)).toBe(true);
    });

    it("initializes with cloned vertices and supports partial arguments", () => {
      const a = new Vec3(1, 2, 3);
      const b = new Vec3(4, 5, 6);
      const c = new Vec3(7, 8, 9);
      const t = new Triangle3D(a, b, c);
      expect(t.a).toEqual({ x: 1, y: 2, z: 3 });
      expect(t.b).toEqual({ x: 4, y: 5, z: 6 });
      expect(t.c).toEqual({ x: 7, y: 8, z: 9 });

      a.set(99, 99, 99);
      b.set(99, 99, 99);
      c.set(99, 99, 99);
      expect(t.a).toEqual({ x: 1, y: 2, z: 3 });
      expect(t.b).toEqual({ x: 4, y: 5, z: 6 });
      expect(t.c).toEqual({ x: 7, y: 8, z: 9 });

      const partial = new Triangle3D({ x: 1, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
      expect(partial.c).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("provides deeply frozen ZERO and UNIT constants and STRIDE = 9", () => {
      expect(Triangle3D.STRIDE).toBe(9);
      expect(Triangle3D.EPSILON).toBeGreaterThan(0);

      expect(Triangle3D.ZERO.a).toEqual({ x: 0, y: 0, z: 0 });
      expect(Triangle3D.ZERO.b).toEqual({ x: 0, y: 0, z: 0 });
      expect(Triangle3D.ZERO.c).toEqual({ x: 0, y: 0, z: 0 });
      expect(Object.isFrozen(Triangle3D.ZERO)).toBe(true);
      expect(Object.isFrozen(Triangle3D.ZERO.a)).toBe(true);
      expect(Object.isFrozen(Triangle3D.ZERO.b)).toBe(true);
      expect(Object.isFrozen(Triangle3D.ZERO.c)).toBe(true);

      expect(Triangle3D.UNIT.a).toEqual({ x: 0, y: 0, z: 0 });
      expect(Triangle3D.UNIT.b).toEqual({ x: 1, y: 0, z: 0 });
      expect(Triangle3D.UNIT.c).toEqual({ x: 0, y: 1, z: 0 });
      expect(Object.isFrozen(Triangle3D.UNIT)).toBe(true);
      expect(Object.isFrozen(Triangle3D.UNIT.a)).toBe(true);
      expect(Object.isFrozen(Triangle3D.UNIT.b)).toBe(true);
      expect(Object.isFrozen(Triangle3D.UNIT.c)).toBe(true);
    });
  });

  describe("setters, zero, copying, and cloning", () => {
    it("supports all setters, zero, copy, clone, and static from", () => {
      const t = new Triangle3D();
      expect(t.set({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, { x: 7, y: 8, z: 9 })).toBe(t);
      expect(t.a).toEqual({ x: 1, y: 2, z: 3 });
      expect(t.b).toEqual({ x: 4, y: 5, z: 6 });
      expect(t.c).toEqual({ x: 7, y: 8, z: 9 });

      expect(t.setA(10, 11, 12)).toBe(t);
      expect(t.a).toEqual({ x: 10, y: 11, z: 12 });
      expect(t.setAVec({ x: 0, y: 0, z: 0 })).toBe(t);
      expect(t.a).toEqual({ x: 0, y: 0, z: 0 });

      expect(t.setB(13, 14, 15)).toBe(t);
      expect(t.b).toEqual({ x: 13, y: 14, z: 15 });
      expect(t.setBVec({ x: 4, y: 0, z: 0 })).toBe(t);
      expect(t.b).toEqual({ x: 4, y: 0, z: 0 });

      expect(t.setC(16, 17, 18)).toBe(t);
      expect(t.c).toEqual({ x: 16, y: 17, z: 18 });
      expect(t.setCVec({ x: 0, y: 3, z: 0 })).toBe(t);
      expect(t.c).toEqual({ x: 0, y: 3, z: 0 });

      const cloned = t.clone();
      expect(cloned).not.toBe(t);
      expect(cloned.a).not.toBe(t.a);
      expect(cloned.b).not.toBe(t.b);
      expect(cloned.c).not.toBe(t.c);
      expect(cloned.equals(t)).toBe(true);

      expect(t.zero()).toBe(t);
      expect(t.equals(Triangle3D.ZERO)).toBe(true);

      expect(t.copy(cloned)).toBe(t);
      expect(t.equals(cloned)).toBe(true);

      const fromDefault = Triangle3D.from(t);
      expect(fromDefault).not.toBe(t);
      expect(fromDefault.equals(t)).toBe(true);

      const out = new Triangle3D();
      expect(Triangle3D.from(t, out)).toBe(out);
      expect(out.equals(t)).toBe(true);
    });
  });

  describe("array and SoA serialization", () => {
    it("round-trips through toArray and fromArray with default and non-zero offsets", () => {
      const t = new Triangle3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, { x: 7, y: 8, z: 9 });
      expect(t.toArray()).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9]);

      const buf = new Float32Array(14);
      expect(t.toArray(buf, 3)).toBe(buf);
      expect(buf[0]).toBe(0);
      expect(buf[12]).toBe(0);

      const loaded = new Triangle3D();
      expect(loaded.fromArray(buf, 3)).toBe(loaded);
      expect(loaded.equals(t)).toBe(true);

      expect(Triangle3D.fromArray(buf, 3).equals(t)).toBe(true);

      const out = new Triangle3D();
      expect(Triangle3D.fromArray([1, 2, 3, 4, 5, 6, 7, 8, 9], 0, out)).toBe(out);
      expect(out.equals(t)).toBe(true);
    });

    it("round-trips through toSoA and fromSoA at non-zero indices", () => {
      const aXs = new Float64Array(4);
      const aYs = new Float64Array(4);
      const aZs = new Float64Array(4);
      const bXs = new Float64Array(4);
      const bYs = new Float64Array(4);
      const bZs = new Float64Array(4);
      const cXs = new Float64Array(4);
      const cYs = new Float64Array(4);
      const cZs = new Float64Array(4);

      const t = new Triangle3D(
        { x: -1, y: 2, z: -3 },
        { x: 4.5, y: -5, z: 6 },
        { x: 7, y: 8.5, z: -9 },
      );
      expect(t.toSoA(aXs, aYs, aZs, bXs, bYs, bZs, cXs, cYs, cZs, 2)).toBe(t);
      expect(aXs[0]).toBe(0);
      expect(aXs[2]).toBe(-1);

      const loaded = new Triangle3D();
      expect(loaded.fromSoA(aXs, aYs, aZs, bXs, bYs, bZs, cXs, cYs, cZs, 2)).toBe(loaded);
      expect(loaded.equals(t)).toBe(true);

      expect(Triangle3D.fromSoA(aXs, aYs, aZs, bXs, bYs, bZs, cXs, cYs, cZs, 2).equals(t)).toBe(
        true,
      );

      const out = new Triangle3D();
      expect(Triangle3D.fromSoA(aXs, aYs, aZs, bXs, bYs, bZs, cXs, cYs, cZs, 2, out)).toBe(out);
      expect(out.equals(t)).toBe(true);
    });
  });

  describe("metrics, normal, plane, and barycentric coordinates", () => {
    it("computes area, perimeter, midpoint, normal, and plane (instance and static)", () => {
      const t = new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 0, z: 0 }, { x: 0, y: 3, z: 0 });
      expect(t.area()).toBe(6);
      expect(Triangle3D.area(t)).toBe(6);
      expect(t.perimeter()).toBe(12);
      expect(Triangle3D.perimeter(t)).toBe(12);

      const out = new Vec3();
      expect(t.getMidpoint().approxEquals({ x: 4 / 3, y: 1, z: 0 })).toBe(true);
      expect(Triangle3D.getMidpoint(t, out)).toBe(out);
      expect(out.approxEquals({ x: 4 / 3, y: 1, z: 0 })).toBe(true);

      expect(t.getNormal().approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);
      expect(Triangle3D.getNormal(t, out)).toBe(out);
      expect(out.approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);

      const plane = t.getPlane();
      expect(plane.normal.approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);
      expect(plane.constant).toBeCloseTo(0);

      const outPlane = new Plane();
      expect(Triangle3D.getPlane(t, outPlane)).toBe(outPlane);
      expect(outPlane.approxEquals(plane)).toBe(true);
    });

    it("computes barycentric coordinates for vertices, midpoint, edges, exterior, and off-plane points", () => {
      const t = new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 0, z: 0 }, { x: 0, y: 4, z: 0 });

      expect(t.getBarycoord(t.a).approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);
      expect(t.getBarycoord(t.b).approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);
      expect(t.getBarycoord(t.c).approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);
      expect(t.getBarycoord(t.getMidpoint()).approxEquals({ x: 1 / 3, y: 1 / 3, z: 1 / 3 })).toBe(
        true,
      );

      // Edge midpoint on BC
      expect(t.getBarycoord({ x: 2, y: 2, z: 0 }).approxEquals({ x: 0, y: 0.5, z: 0.5 })).toBe(
        true,
      );

      // Off-plane point projects onto triangle plane
      const out = new Vec3();
      expect(Triangle3D.getBarycoord(t, { x: 1, y: 1, z: 10 }, out)).toBe(out);
      expect(out.approxEquals({ x: 0.5, y: 0.25, z: 0.25 })).toBe(true);
      expect(out.x + out.y + out.z).toBeCloseTo(1);

      // Exterior point has negative weight but still sums to 1
      const ext = t.getBarycoord({ x: 4, y: 4, z: 0 });
      expect(ext.approxEquals({ x: -1, y: 1, z: 1 })).toBe(true);
      expect(ext.x + ext.y + ext.z).toBeCloseTo(1);
    });

    it("handles degenerate (collinear and coincident) triangles cleanly", () => {
      const collinear = new Triangle3D(
        { x: 0, y: 0, z: 0 },
        { x: 2, y: 0, z: 0 },
        { x: 5, y: 0, z: 0 },
      );
      expect(collinear.area()).toBe(0);
      expect(collinear.perimeter()).toBe(10);
      expect(collinear.getNormal()).toEqual({ x: 0, y: 0, z: 0 });
      expect(collinear.getPlane().normal).toEqual({ x: 0, y: 0, z: 0 });
      expect(collinear.getBarycoord({ x: 1, y: 0, z: 0 })).toEqual({ x: 0, y: 0, z: 0 });

      expect(Triangle3D.area(Triangle3D.ZERO)).toBe(0);
      expect(Triangle3D.perimeter(Triangle3D.ZERO)).toBe(0);
      expect(Triangle3D.getNormal(Triangle3D.ZERO)).toEqual({ x: 0, y: 0, z: 0 });
      expect(Triangle3D.getBarycoord(Triangle3D.ZERO, { x: 1, y: 2, z: 3 })).toEqual({
        x: 0,
        y: 0,
        z: 0,
      });
    });
  });

  describe("transformations", () => {
    it("supports flip, translate, scale, and lerp (instance and static)", () => {
      const t = new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 3, y: 0, z: 0 }, { x: 0, y: 3, z: 0 });

      // flip
      const flipStatic = Triangle3D.flip(t);
      expect(flipStatic.getNormal().approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);
      expect(t.getNormal().approxEquals({ x: 0, y: 0, z: 1 })).toBe(true); // non-mutating
      expect(t.flip()).toBe(t);
      expect(t.getNormal().approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);
      t.flip();

      // translate
      const transStatic = Triangle3D.translate(t, { x: 1, y: 2, z: 3 });
      expect(transStatic.a).toEqual({ x: 1, y: 2, z: 3 });
      expect(transStatic.b).toEqual({ x: 4, y: 2, z: 3 });
      expect(transStatic.c).toEqual({ x: 1, y: 5, z: 3 });
      expect(t.translate({ x: 1, y: 2, z: 3 })).toBe(t);
      expect(t.equals(transStatic)).toBe(true);

      // scale around centroid preserves centroid and scales area by factor^2
      const centroidBefore = t.getMidpoint();
      const areaBefore = t.area();
      const scaledStatic = Triangle3D.scale(t, 2);
      expect(scaledStatic.getMidpoint().approxEquals(centroidBefore)).toBe(true);
      expect(scaledStatic.area()).toBeCloseTo(areaBefore * 4, 6);

      expect(t.scale(0.5)).toBe(t);
      expect(t.getMidpoint().approxEquals(centroidBefore)).toBe(true);
      expect(t.area()).toBeCloseTo(areaBefore * 0.25, 6);

      // lerp
      const t1 = new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }, { x: 0, y: 2, z: 0 });
      const t2 = new Triangle3D(
        { x: 10, y: 10, z: 10 },
        { x: 12, y: 10, z: 10 },
        { x: 10, y: 12, z: 10 },
      );
      const lerped = Triangle3D.lerp(t1, t2, 0.5);
      expect(lerped.a).toEqual({ x: 5, y: 5, z: 5 });
      expect(lerped.b).toEqual({ x: 7, y: 5, z: 5 });
      expect(lerped.c).toEqual({ x: 5, y: 7, z: 5 });

      // Static lerp with aliasing (out === t1)
      const alias = t1.clone();
      expect(Triangle3D.lerp(alias, t2, 0.5, alias)).toBe(alias);
      expect(alias.equals(lerped)).toBe(true);

      expect(t1.lerp(t2, 0.5)).toBe(t1);
      expect(t1.equals(lerped)).toBe(true);
    });

    it("transforms triangles by Transform3D and Mat4", () => {
      const tr = new Transform3D(
        { x: 1, y: 2, z: 3 },
        Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
        { x: 2, y: 3, z: 1 },
      );
      // UNIT: a=(0,0,0), b=(1,0,0), c=(0,1,0)
      // after scale: (0,0,0), (2,0,0), (0,3,0)
      // after rotY(90): (0,0,0), (0,0,-2), (0,3,0)
      // after pos: (1,2,3), (1,2,1), (1,5,3)
      const expected = {
        a: { x: 1, y: 2, z: 3 },
        b: { x: 1, y: 2, z: 1 },
        c: { x: 1, y: 5, z: 3 },
      };

      const staticTr = Triangle3D.transformByTransform3D(Triangle3D.UNIT, tr);
      const outTr = new Triangle3D();
      expect(Triangle3D.transformByTransform3D(Triangle3D.UNIT, tr, outTr)).toBe(outTr);
      const instTr = Triangle3D.from(Triangle3D.UNIT);
      expect(instTr.transformByTransform3D(tr)).toBe(instTr);
      for (const res of [staticTr, outTr, instTr]) {
        expect(res.approxEquals(expected)).toBe(true);
        expect(res.area()).toBeCloseTo(3, 6);
      }

      const m = tr.toMat4();
      const staticMat = Triangle3D.transformByMat4(Triangle3D.UNIT, m);
      const outMat = new Triangle3D();
      expect(Triangle3D.transformByMat4(Triangle3D.UNIT, m, outMat)).toBe(outMat);
      const instMat = Triangle3D.from(Triangle3D.UNIT);
      expect(instMat.transformByMat4(m)).toBe(instMat);
      for (const res of [staticMat, outMat, instMat]) {
        expect(res.approxEquals(expected)).toBe(true);
      }

      // Reflection flips normal
      const refl = Mat4.fromScaling(-1, 1, 1);
      expect(Triangle3D.transformByMat4(Triangle3D.UNIT, refl).getNormal().z).toBeCloseTo(-1);
    });
  });

  describe("spatial queries", () => {
    it("computes closestPointToPoint, distanceToPoint, and distanceToPointSq across all 7 Voronoi regions", () => {
      const t = new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 0, z: 0 }, { x: 0, y: 4, z: 0 });
      const out = new Vec3();

      // 1. Interior (above face)
      expect(t.closestPointToPoint({ x: 1, y: 1, z: 5 }, out)).toBe(out);
      expect(out.approxEquals({ x: 1, y: 1, z: 0 })).toBe(true);
      expect(t.distanceToPoint({ x: 1, y: 1, z: 5 })).toBeCloseTo(5);
      expect(t.distanceToPointSq({ x: 1, y: 1, z: 5 })).toBeCloseTo(25);
      expect(Triangle3D.distanceToPoint(t, { x: 1, y: 1, z: 5 })).toBeCloseTo(5);
      expect(Triangle3D.distanceToPointSq(t, { x: 1, y: 1, z: 5 })).toBeCloseTo(25);

      // 2. Vertex A region
      expect(t.closestPointToPoint({ x: -1, y: -1, z: 2 })).toEqual({ x: 0, y: 0, z: 0 });
      expect(t.distanceToPointSq({ x: -1, y: -1, z: 2 })).toBeCloseTo(6);

      // 3. Vertex B region
      expect(t.closestPointToPoint({ x: 6, y: -1, z: 0 })).toEqual({ x: 4, y: 0, z: 0 });
      expect(t.distanceToPointSq({ x: 6, y: -1, z: 0 })).toBeCloseTo(5);

      // 4. Vertex C region
      expect(t.closestPointToPoint({ x: -1, y: 6, z: 0 })).toEqual({ x: 0, y: 4, z: 0 });
      expect(t.distanceToPointSq({ x: -1, y: 6, z: 0 })).toBeCloseTo(5);

      // 5. Edge AB region
      expect(t.closestPointToPoint({ x: 2, y: -3, z: 0 })).toEqual({ x: 2, y: 0, z: 0 });
      expect(t.distanceToPoint({ x: 2, y: -3, z: 0 })).toBeCloseTo(3);

      // 6. Edge BC region
      expect(
        Triangle3D.closestPointToPoint(t, { x: 3, y: 3, z: 0 }).approxEquals({ x: 2, y: 2, z: 0 }),
      ).toBe(true);
      expect(t.distanceToPointSq({ x: 3, y: 3, z: 0 })).toBeCloseTo(2);

      // 7. Edge CA region
      expect(t.closestPointToPoint({ x: -3, y: 2, z: 0 })).toEqual({ x: 0, y: 2, z: 0 });
      expect(t.distanceToPoint({ x: -3, y: 2, z: 0 })).toBeCloseTo(3);

      // Point on triangle -> distance 0
      expect(t.distanceToPoint({ x: 1, y: 1, z: 0 })).toBe(0);

      // Degenerate zero-area triangle (all vertices equal)
      const ptTri = new Triangle3D(
        { x: 1, y: 2, z: 3 },
        { x: 1, y: 2, z: 3 },
        { x: 1, y: 2, z: 3 },
      );
      expect(ptTri.closestPointToPoint({ x: 4, y: 6, z: 3 })).toEqual({ x: 1, y: 2, z: 3 });
      expect(ptTri.distanceToPoint({ x: 4, y: 6, z: 3 })).toBeCloseTo(5);
    });

    it("computes getSupport and getBounds (instance and static)", () => {
      const t = new Triangle3D({ x: -2, y: 1, z: 5 }, { x: 4, y: -3, z: 0 }, { x: 1, y: 6, z: -2 });
      const out = new Vec3();

      // Vertex A wins along +Z
      expect(t.getSupport({ x: 0, y: 0, z: 1 }, out)).toBe(out);
      expect(out).toEqual({ x: -2, y: 1, z: 5 });

      // Vertex B wins along +X
      expect(t.getSupport({ x: 1, y: 0, z: 0 })).toEqual({ x: 4, y: -3, z: 0 });

      // Vertex C wins along +Y
      expect(Triangle3D.getSupport(t, { x: 0, y: 1, z: 0 })).toEqual({ x: 1, y: 6, z: -2 });

      // Tie / zero direction returns vertex A
      expect(t.getSupport({ x: 0, y: 0, z: 0 })).toEqual({ x: -2, y: 1, z: 5 });

      // Bounds
      const bounds = t.getBounds();
      expect(bounds.min).toEqual({ x: -2, y: -3, z: -2 });
      expect(bounds.max).toEqual({ x: 4, y: 6, z: 5 });

      const outBox = new AABB3D();
      expect(Triangle3D.getBounds(t, outBox)).toBe(outBox);
      expect(outBox.min).toEqual({ x: -2, y: -3, z: -2 });
      expect(outBox.max).toEqual({ x: 4, y: 6, z: 5 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals and approxEquals across all 9 components", () => {
      const a = new Triangle3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, { x: 7, y: 8, z: 9 });
      const b = a.clone();
      expect(a.equals(b)).toBe(true);
      expect(Triangle3D.equals(a, b)).toBe(true);

      const coords = [1, 2, 3, 4, 5, 6, 7, 8, 9];
      for (let i = 0; i < 9; i++) {
        const mutated = coords.slice();
        mutated[i] += 1;
        const d = Triangle3D.fromArray(mutated);
        expect(a.equals(d)).toBe(false);
        expect(Triangle3D.equals(a, d)).toBe(false);
        expect(a.approxEquals(d)).toBe(false);
        expect(Triangle3D.approxEquals(a, d)).toBe(false);
      }

      const near = new Triangle3D(
        { x: 1 + 1e-4, y: 2, z: 3 },
        { x: 4, y: 5 - 1e-4, z: 6 },
        { x: 7, y: 8, z: 9 + 1e-4 },
      );
      expect(a.approxEquals(near, 1e-3)).toBe(true);
      expect(Triangle3D.approxEquals(a, near, 1e-3)).toBe(true);
      expect(a.approxEquals(near, 1e-5)).toBe(false);
      expect(Triangle3D.approxEquals(a, near, 1e-5)).toBe(false);
    });

    it("checks isFinite and toString", () => {
      const t = new Triangle3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 }, { x: 7, y: 8, z: 9 });
      expect(t.isFinite()).toBe(true);
      expect(t.toString()).toBe("Triangle3D(a=(1, 2, 3), b=(4, 5, 6), c=(7, 8, 9))");

      expect(
        new Triangle3D(
          { x: Number.NaN, y: 0, z: 0 },
          { x: 1, y: 0, z: 0 },
          { x: 0, y: 1, z: 0 },
        ).isFinite(),
      ).toBe(false);
      expect(
        new Triangle3D(
          { x: 0, y: 0, z: 0 },
          { x: 1, y: Number.POSITIVE_INFINITY, z: 0 },
          { x: 0, y: 1, z: 0 },
        ).isFinite(),
      ).toBe(false);
      expect(
        new Triangle3D(
          { x: 0, y: 0, z: 0 },
          { x: 1, y: 0, z: 0 },
          { x: 0, y: 1, z: Number.NEGATIVE_INFINITY },
        ).isFinite(),
      ).toBe(false);
    });
  });
});
