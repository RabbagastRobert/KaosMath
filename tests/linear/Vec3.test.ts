import { describe, expect, it } from "vitest";
import { Vec3 } from "../../src/linear/Vec3.js";

describe("Vec3", () => {
  describe("construction and constants", () => {
    it("defaults to (0, 0, 0)", () => {
      const v = new Vec3();
      expect(v.x).toBe(0);
      expect(v.y).toBe(0);
      expect(v.z).toBe(0);
    });

    it("initializes with given coordinates", () => {
      const v = new Vec3(3, -4, 5);
      expect(v.x).toBe(3);
      expect(v.y).toBe(-4);
      expect(v.z).toBe(5);
    });

    it("provides frozen right-handed Y-up directional and unit constants", () => {
      expect(Vec3.ZERO).toEqual({ x: 0, y: 0, z: 0 });
      expect(Vec3.ONE).toEqual({ x: 1, y: 1, z: 1 });
      expect(Vec3.UNIT_X).toEqual({ x: 1, y: 0, z: 0 });
      expect(Vec3.UNIT_Y).toEqual({ x: 0, y: 1, z: 0 });
      expect(Vec3.UNIT_Z).toEqual({ x: 0, y: 0, z: 1 });
      expect(Vec3.UP).toEqual({ x: 0, y: 1, z: 0 });
      expect(Vec3.DOWN).toEqual({ x: 0, y: -1, z: 0 });
      expect(Vec3.LEFT).toEqual({ x: -1, y: 0, z: 0 });
      expect(Vec3.RIGHT).toEqual({ x: 1, y: 0, z: 0 });
      expect(Vec3.FORWARD).toEqual({ x: 0, y: 0, z: -1 });
      expect(Vec3.BACK).toEqual({ x: 0, y: 0, z: 1 });

      expect(Object.isFrozen(Vec3.ZERO)).toBe(true);
      expect(Object.isFrozen(Vec3.UP)).toBe(true);
      expect(Object.isFrozen(Vec3.FORWARD)).toBe(true);
    });
  });

  describe("assignment, cloning, and ECS buffer interop", () => {
    it("supports set, setScalar, zero, copy, and clone", () => {
      const v = new Vec3(1, 2, 3);
      expect(v.set(5, 6, 7)).toBe(v);
      expect(v).toEqual({ x: 5, y: 6, z: 7 });

      expect(v.setScalar(9)).toBe(v);
      expect(v).toEqual({ x: 9, y: 9, z: 9 });

      expect(v.zero()).toBe(v);
      expect(v).toEqual({ x: 0, y: 0, z: 0 });

      expect(v.copy({ x: 3, y: 4, z: 5 })).toBe(v);
      expect(v).toEqual({ x: 3, y: 4, z: 5 });

      const c = v.clone();
      expect(c).not.toBe(v);
      expect(c).toEqual({ x: 3, y: 4, z: 5 });
    });

    it("reads and writes interleaved AoS TypedArrays and plain arrays", () => {
      const buf = new Float32Array([10, 20, 30, 40, 50, 60, 70, 80, 90]);
      const v = new Vec3();

      expect(v.fromArray(buf, 3)).toBe(v);
      expect(v).toEqual({ x: 40, y: 50, z: 60 });

      v.set(7, 8, 9);
      expect(v.toArray(buf, 6)).toBe(buf);
      expect(buf[6]).toBe(7);
      expect(buf[7]).toBe(8);
      expect(buf[8]).toBe(9);

      expect(v.toArray()).toEqual([7, 8, 9]);

      const staticVec = Vec3.fromArray(buf, 0);
      expect(staticVec).toEqual({ x: 10, y: 20, z: 30 });

      const reused = new Vec3();
      expect(Vec3.fromArray(buf, 3, reused)).toBe(reused);
      expect(reused).toEqual({ x: 40, y: 50, z: 60 });
    });

    it("reads and writes split SoA TypedArrays", () => {
      const xs = new Float64Array([1, 2, 3]);
      const ys = new Float64Array([10, 20, 30]);
      const zs = new Float64Array([100, 200, 300]);
      const v = new Vec3();

      expect(v.fromSoA(xs, ys, zs, 1)).toBe(v);
      expect(v).toEqual({ x: 2, y: 20, z: 200 });

      v.set(99, -42, 7);
      expect(v.toSoA(xs, ys, zs, 2)).toBe(v);
      expect(xs[2]).toBe(99);
      expect(ys[2]).toBe(-42);
      expect(zs[2]).toBe(7);

      const out = new Vec3();
      expect(Vec3.fromSoA(xs, ys, zs, 0, out)).toBe(out);
      expect(out).toEqual({ x: 1, y: 10, z: 100 });
    });

    it("supports zero-allocation ECS physics integration loop", () => {
      const posX = new Float32Array([0, 10]);
      const posY = new Float32Array([0, 20]);
      const posZ = new Float32Array([0, 30]);
      const vel = new Float32Array([2, 3, 4, -4, 5, -6]);
      const dt = 0.5;

      const p = new Vec3();
      const v = new Vec3();

      for (let i = 0; i < 2; i++) {
        p.fromSoA(posX, posY, posZ, i)
          .addScaled(v.fromArray(vel, i * 3), dt)
          .toSoA(posX, posY, posZ, i);
      }

      expect(Array.from(posX)).toEqual([1, 8]);
      expect(Array.from(posY)).toEqual([1.5, 22.5]);
      expect(Array.from(posZ)).toEqual([2, 27]);
    });
  });

  describe("in-place arithmetic", () => {
    it("supports add, addScalar, addScaled, sub, subScalar", () => {
      const v = new Vec3(1, 2, 3);
      expect(v.add({ x: 3, y: 4, z: 5 })).toBe(v);
      expect(v).toEqual({ x: 4, y: 6, z: 8 });

      v.addScalar(2);
      expect(v).toEqual({ x: 6, y: 8, z: 10 });

      v.addScaled({ x: 1, y: -2, z: 3 }, 3);
      expect(v).toEqual({ x: 9, y: 2, z: 19 });

      v.sub({ x: 4, y: 1, z: 9 });
      expect(v).toEqual({ x: 5, y: 1, z: 10 });

      v.subScalar(1);
      expect(v).toEqual({ x: 4, y: 0, z: 9 });
    });

    it("supports mul, scale, div, divScalar, and IEEE 754 division by zero", () => {
      const v = new Vec3(2, 6, 8);
      v.mul({ x: 3, y: 0.5, z: 0.25 });
      expect(v).toEqual({ x: 6, y: 3, z: 2 });

      v.scale(2);
      expect(v).toEqual({ x: 12, y: 6, z: 4 });

      v.div({ x: 4, y: 2, z: 4 });
      expect(v).toEqual({ x: 3, y: 3, z: 1 });

      v.divScalar(3);
      expect(v.approxEquals({ x: 1, y: 1, z: 1 / 3 })).toBe(true);

      const inf = new Vec3(1, 0, -1).divScalar(0);
      expect(inf.x).toBe(Number.POSITIVE_INFINITY);
      expect(Number.isNaN(inf.y)).toBe(true);
      expect(inf.z).toBe(Number.NEGATIVE_INFINITY);

      const infVec = new Vec3(1, -1, 0).div({ x: 0, y: 0, z: 0 });
      expect(infVec.x).toBe(Number.POSITIVE_INFINITY);
      expect(infVec.y).toBe(Number.NEGATIVE_INFINITY);
      expect(Number.isNaN(infVec.z)).toBe(true);
    });

    it("supports negate, abs, floor, ceil, round, min, max, clamp, clampScalar", () => {
      expect(new Vec3(3, -4, 5).negate()).toEqual({ x: -3, y: 4, z: -5 });
      expect(new Vec3(-3, -4, -5).abs()).toEqual({ x: 3, y: 4, z: 5 });
      expect(new Vec3(1.9, -1.1, 2.5).floor()).toEqual({ x: 1, y: -2, z: 2 });
      expect(new Vec3(1.1, -1.9, 2.5).ceil()).toEqual({ x: 2, y: -1, z: 3 });
      expect(new Vec3(1.4, 1.6, -1.6).round()).toEqual({ x: 1, y: 2, z: -2 });

      expect(new Vec3(5, 2, 7).min({ x: 3, y: 4, z: 6 })).toEqual({ x: 3, y: 2, z: 6 });
      expect(new Vec3(5, 2, 7).max({ x: 3, y: 4, z: 6 })).toEqual({ x: 5, y: 4, z: 7 });
      expect(new Vec3(-5, 10, 3).clamp({ x: 0, y: 1, z: 2 }, { x: 4, y: 5, z: 6 })).toEqual({
        x: 0,
        y: 5,
        z: 3,
      });
      expect(new Vec3(-5, 10, 2).clampScalar(0, 3)).toEqual({ x: 0, y: 3, z: 2 });
    });
  });

  describe("length, normalization, and distance", () => {
    it("computes lengthSq, length, manhattanLength", () => {
      const v = new Vec3(2, -3, 6);
      expect(v.lengthSq()).toBe(49);
      expect(v.length()).toBe(7);
      expect(v.manhattanLength()).toBe(11);
    });

    it("normalizes non-zero vectors and safely preserves zero vectors", () => {
      const v = new Vec3(2, 3, 6).normalize();
      expect(v.approxEquals({ x: 2 / 7, y: 3 / 7, z: 6 / 7 })).toBe(true);

      const z = new Vec3(0, 0, 0).normalize();
      expect(z).toEqual({ x: 0, y: 0, z: 0 });
      expect(z.isFinite()).toBe(true);
    });

    it("supports setLength and clampLength with safe zero handling", () => {
      const v = new Vec3(2, 3, 6).setLength(14);
      expect(v.approxEquals({ x: 4, y: 6, z: 12 })).toBe(true);

      expect(new Vec3(0, 0, 0).setLength(10)).toEqual({ x: 0, y: 0, z: 0 });

      expect(new Vec3(2, 3, 6).clampLength(1, 3.5).approxEquals({ x: 1, y: 1.5, z: 3 })).toBe(true);
      expect(new Vec3(2, 3, 6).clampLength(14, 20).approxEquals({ x: 4, y: 6, z: 12 })).toBe(true);
      expect(new Vec3(2, 3, 6).clampLength(1, 10)).toEqual({ x: 2, y: 3, z: 6 });
      expect(new Vec3(0, 0, 0).clampLength(1, 10)).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("computes dot, cross, and distances", () => {
      const a = new Vec3(1, 2, 3);
      const b = new Vec3(3, 5, 9);

      expect(a.dot(b)).toBe(40);
      expect(a.distanceToSq(b)).toBe(49);
      expect(a.distanceTo(b)).toBe(7);
      expect(a.manhattanDistanceTo(b)).toBe(11);

      expect(new Vec3(1, 0, 0).cross(Vec3.UNIT_Y)).toEqual({ x: 0, y: 0, z: 1 });
      expect(new Vec3(0, 1, 0).cross(Vec3.UNIT_X)).toEqual({ x: 0, y: 0, z: -1 });
      const selfCross = new Vec3(1, 2, 3);
      expect(selfCross.cross(selfCross)).toEqual({ x: 0, y: 0, z: 0 });
    });
  });

  describe("interpolation and movement", () => {
    it("lerps between two vectors", () => {
      const v = new Vec3(0, 10, 20).lerp({ x: 10, y: 20, z: 40 }, 0.25);
      expect(v).toEqual({ x: 2.5, y: 12.5, z: 25 });
    });

    it("moves toward a target without overshooting", () => {
      const a = new Vec3(0, 0, 0).moveTowards({ x: 2, y: 3, z: 6 }, 3.5);
      expect(a.approxEquals({ x: 1, y: 1.5, z: 3 })).toBe(true);

      const snapped = new Vec3(0, 0, 0).moveTowards({ x: 2, y: 3, z: 6 }, 10);
      expect(snapped).toEqual({ x: 2, y: 3, z: 6 });

      const stationary = new Vec3(2, 3, 6).moveTowards({ x: 2, y: 3, z: 6 }, 5);
      expect(stationary).toEqual({ x: 2, y: 3, z: 6 });
    });
  });

  describe("angles, rotation, and geometry", () => {
    it("computes angleTo and signedAngleTo", () => {
      expect(new Vec3(1, 0, 0).angleTo(Vec3.UP)).toBeCloseTo(Math.PI / 2);
      expect(new Vec3(0, 0, 0).angleTo(Vec3.UP)).toBe(0);

      expect(new Vec3(1, 0, 0).signedAngleTo(Vec3.UP, Vec3.UNIT_Z)).toBeCloseTo(Math.PI / 2);
      expect(new Vec3(0, 1, 0).signedAngleTo(Vec3.RIGHT, Vec3.UNIT_Z)).toBeCloseTo(-Math.PI / 2);
      expect(new Vec3(1, 0, 0).signedAngleTo(Vec3.FORWARD, Vec3.UP)).toBeCloseTo(Math.PI / 2);
    });

    it("rotates around X, Y, Z, and arbitrary axes", () => {
      expect(new Vec3(0, 1, 0).rotateX(Math.PI / 2).approxEquals(Vec3.UNIT_Z)).toBe(true);
      expect(new Vec3(0, 0, 1).rotateY(Math.PI / 2).approxEquals(Vec3.UNIT_X)).toBe(true);
      expect(new Vec3(1, 0, 0).rotateZ(Math.PI / 2).approxEquals(Vec3.UNIT_Y)).toBe(true);

      const aroundAxis = new Vec3(1, 0, 0).rotateAroundAxis({ x: 0, y: 0, z: 2 }, Math.PI / 2);
      expect(aroundAxis.approxEquals(Vec3.UNIT_Y)).toBe(true);

      const zeroAxis = new Vec3(1, 2, 3).rotateAroundAxis(Vec3.ZERO, Math.PI / 2);
      expect(zeroAxis).toEqual({ x: 1, y: 2, z: 3 });
    });

    it("computes reflect, project, and projectOnPlane", () => {
      const reflected = new Vec3(1, -1, 0).reflect(Vec3.UP);
      expect(reflected.approxEquals({ x: 1, y: 1, z: 0 })).toBe(true);

      const projected = new Vec3(3, 4, 5).project({ x: 2, y: 0, z: 0 });
      expect(projected.approxEquals({ x: 3, y: 0, z: 0 })).toBe(true);

      const zeroProj = new Vec3(3, 4, 5).project(Vec3.ZERO);
      expect(zeroProj).toEqual({ x: 0, y: 0, z: 0 });

      const onPlane = new Vec3(3, 4, 5).projectOnPlane(Vec3.UP);
      expect(onPlane.approxEquals({ x: 3, y: 0, z: 5 })).toBe(true);

      const zeroPlane = new Vec3(3, 4, 5).projectOnPlane(Vec3.ZERO);
      expect(zeroPlane).toEqual({ x: 3, y: 4, z: 5 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals, approxEquals, isZero, isFinite, toString", () => {
      const a = new Vec3(1, 2, 3);
      expect(a.equals({ x: 1, y: 2, z: 3 })).toBe(true);
      expect(a.equals({ x: 1, y: 2, z: 3.0000001 })).toBe(false);
      expect(a.approxEquals({ x: 1, y: 2, z: 3 + 5e-7 })).toBe(true);
      expect(a.approxEquals({ x: 1, y: 2, z: 3 + 5e-6 })).toBe(false);

      expect(new Vec3(0, 0, 0).isZero()).toBe(true);
      expect(new Vec3(1e-7, -1e-7, 1e-7).isZero(1e-6)).toBe(true);
      expect(new Vec3(1, 2, Number.NaN).isFinite()).toBe(false);
      expect(a.toString()).toBe("Vec3(1, 2, 3)");
    });
  });

  describe("static out-parameter methods and aliasing safety", () => {
    it("writes into provided out vector without mutating inputs", () => {
      const a = new Vec3(2, 3, 4);
      const b = new Vec3(4, 5, 6);
      const out = new Vec3();

      expect(Vec3.add(a, b, out)).toBe(out);
      expect(out).toEqual({ x: 6, y: 8, z: 10 });
      expect(a).toEqual({ x: 2, y: 3, z: 4 });
      expect(b).toEqual({ x: 4, y: 5, z: 6 });

      expect(Vec3.sub(a, b, out)).toEqual({ x: -2, y: -2, z: -2 });
      expect(Vec3.addScaled(a, b, 2, out)).toEqual({ x: 10, y: 13, z: 16 });
      expect(Vec3.mul(a, b, out)).toEqual({ x: 8, y: 15, z: 24 });
      expect(Vec3.scale(a, 3, out)).toEqual({ x: 6, y: 9, z: 12 });
      expect(Vec3.lerp(a, b, 0.5, out)).toEqual({ x: 3, y: 4, z: 5 });
      expect(Vec3.normalize(Vec3.ZERO, out)).toEqual({ x: 0, y: 0, z: 0 });
      expect(Vec3.cross(Vec3.UNIT_X, Vec3.UNIT_Y, out)).toEqual({ x: 0, y: 0, z: 1 });
    });

    it("is safe when out aliases an input operand", () => {
      const v = new Vec3(1, 0, 0);
      expect(Vec3.rotateZ(v, Math.PI / 2, v)).toBe(v);
      expect(v.approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);

      expect(Vec3.rotateX(v, Math.PI / 2, v)).toBe(v);
      expect(v.approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);

      expect(Vec3.rotateY(v, Math.PI / 2, v)).toBe(v);
      expect(v.approxEquals({ x: 1, y: 0, z: 0 })).toBe(true);

      expect(Vec3.cross(v, Vec3.UNIT_Y, v)).toBe(v);
      expect(v.approxEquals(Vec3.UNIT_Z)).toBe(true);

      const p = new Vec3(3, 4, 5);
      expect(Vec3.project(p, p, p)).toBe(p);
      expect(p.approxEquals({ x: 3, y: 4, z: 5 })).toBe(true);

      expect(Vec3.projectOnPlane(p, Vec3.UP, p)).toBe(p);
      expect(p.approxEquals({ x: 3, y: 0, z: 5 })).toBe(true);
    });

    it("provides static scalar helpers for ReadonlyVec3 inputs", () => {
      expect(Vec3.dot({ x: 1, y: 2, z: 3 }, { x: 4, y: 5, z: 6 })).toBe(32);
      expect(Vec3.lengthSq({ x: 2, y: 3, z: 6 })).toBe(49);
      expect(Vec3.length({ x: 2, y: 3, z: 6 })).toBe(7);
      expect(Vec3.distanceSq({ x: 1, y: 1, z: 1 }, { x: 3, y: 4, z: 7 })).toBe(49);
      expect(Vec3.distance({ x: 1, y: 1, z: 1 }, { x: 3, y: 4, z: 7 })).toBe(7);
      expect(Vec3.angleBetween(Vec3.RIGHT, Vec3.UP)).toBeCloseTo(Math.PI / 2);
      expect(Vec3.signedAngleBetween(Vec3.RIGHT, Vec3.UP, Vec3.UNIT_Z)).toBeCloseTo(Math.PI / 2);
      expect(Vec3.equals({ x: 1, y: 2, z: 3 }, { x: 1, y: 2, z: 3 })).toBe(true);
      expect(Vec3.approxEquals({ x: 1, y: 2, z: 3 }, { x: 1, y: 2, z: 3 + 1e-7 })).toBe(true);
    });

    it("computes refract (Snell's law & total internal reflection)", () => {
      const straight = Vec3.refract(new Vec3(0, -1, 0), Vec3.UP, 1 / 1.5);
      expect(straight.approxEquals({ x: 0, y: -1, z: 0 })).toBe(true);

      const inc = new Vec3(Math.SQRT1_2, -Math.SQRT1_2, 0);
      const eta = 1 / 1.5;
      const refracted = Vec3.refract(inc, Vec3.UP, eta);
      const sinT = Math.SQRT1_2 * eta;
      const cosT = Math.sqrt(1 - sinT * sinT);
      expect(refracted.x).toBeCloseTo(sinT, 6);
      expect(refracted.y).toBeCloseTo(-cosT, 6);
      expect(refracted.z).toBeCloseTo(0, 6);
      expect(refracted.length()).toBeCloseTo(1, 6);

      expect(inc.clone().refract(Vec3.UP, eta).approxEquals(refracted)).toBe(true);
      const aliased = inc.clone();
      Vec3.refract(aliased, Vec3.UP, eta, aliased);
      expect(aliased.approxEquals(refracted)).toBe(true);

      const tir = new Vec3(Math.sin(Math.PI / 3), -Math.cos(Math.PI / 3), 0);
      expect(Vec3.refract(tir, Vec3.UP, 1.5).equals(Vec3.ZERO)).toBe(true);
      expect(tir.refract(Vec3.UP, 1.5).equals(Vec3.ZERO)).toBe(true);
    });

    it("computes slerp across orthogonal, parallel, antipodal, non-unit, and zero vectors", () => {
      // Orthogonal unit vectors: midpoint is 45° with unit length
      const mid = Vec3.slerp(Vec3.UNIT_X, Vec3.UNIT_Y, 0.5);
      expect(mid.approxEquals({ x: Math.SQRT1_2, y: Math.SQRT1_2, z: 0 })).toBe(true);
      expect(mid.length()).toBeCloseTo(1, 6);

      // Instance matches static & supports aliasing
      expect(new Vec3(1, 0, 0).slerp(Vec3.UNIT_Y, 0.5).approxEquals(mid)).toBe(true);

      // Non-unit vectors linearly interpolate length while slerping direction
      const scaled = Vec3.slerp(new Vec3(2, 0, 0), new Vec3(0, 4, 0), 0.5);
      expect(scaled.length()).toBeCloseTo(3, 6);
      expect(scaled.x).toBeCloseTo(3 * Math.SQRT1_2, 6);
      expect(scaled.y).toBeCloseTo(3 * Math.SQRT1_2, 6);

      // Nearly parallel
      const almostSame = Vec3.slerp(Vec3.UNIT_X, new Vec3(1, 1e-8, 0).normalize(), 0.5);
      expect(almostSame.length()).toBeCloseTo(1, 6);
      expect(almostSame.x).toBeCloseTo(1, 6);

      // Antipodal (180°): midpoint is unit-length and orthogonal to both
      const anti = Vec3.slerp(Vec3.UNIT_X, new Vec3(-1, 0, 0), 0.5);
      expect(anti.length()).toBeCloseTo(1, 6);
      expect(Vec3.dot(anti, Vec3.UNIT_X)).toBeCloseTo(0, 6);

      // Zero vector falls back to lerp
      expect(
        Vec3.slerp(Vec3.ZERO, new Vec3(0, 4, 0), 0.25).approxEquals({ x: 0, y: 1, z: 0 }),
      ).toBe(true);
    });
  });
});
