import { describe, expect, it } from "vitest";
import { Vec2 } from "../../src/linear/Vec2.js";

describe("Vec2", () => {
  describe("construction and constants", () => {
    it("defaults to (0, 0)", () => {
      const v = new Vec2();
      expect(v.x).toBe(0);
      expect(v.y).toBe(0);
    });

    it("initializes with given coordinates", () => {
      const v = new Vec2(3, -4);
      expect(v.x).toBe(3);
      expect(v.y).toBe(-4);
    });

    it("provides frozen Y-up directional and unit constants", () => {
      expect(Vec2.ZERO).toEqual({ x: 0, y: 0 });
      expect(Vec2.ONE).toEqual({ x: 1, y: 1 });
      expect(Vec2.UNIT_X).toEqual({ x: 1, y: 0 });
      expect(Vec2.UNIT_Y).toEqual({ x: 0, y: 1 });
      expect(Vec2.UP).toEqual({ x: 0, y: 1 });
      expect(Vec2.DOWN).toEqual({ x: 0, y: -1 });
      expect(Vec2.LEFT).toEqual({ x: -1, y: 0 });
      expect(Vec2.RIGHT).toEqual({ x: 1, y: 0 });

      expect(Object.isFrozen(Vec2.ZERO)).toBe(true);
      expect(Object.isFrozen(Vec2.UP)).toBe(true);
    });
  });

  describe("assignment, cloning, and ECS buffer interop", () => {
    it("supports set, setScalar, zero, copy, and clone", () => {
      const v = new Vec2(1, 2);
      expect(v.set(5, 6)).toBe(v);
      expect(v).toEqual({ x: 5, y: 6 });

      expect(v.setScalar(9)).toBe(v);
      expect(v).toEqual({ x: 9, y: 9 });

      expect(v.zero()).toBe(v);
      expect(v).toEqual({ x: 0, y: 0 });

      expect(v.copy({ x: 3, y: 4 })).toBe(v);
      expect(v).toEqual({ x: 3, y: 4 });

      const c = v.clone();
      expect(c).not.toBe(v);
      expect(c).toEqual({ x: 3, y: 4 });
    });

    it("reads and writes interleaved AoS TypedArrays and plain arrays", () => {
      const buf = new Float32Array([10, 20, 30, 40, 50, 60]);
      const v = new Vec2();

      expect(v.fromArray(buf, 2)).toBe(v);
      expect(v).toEqual({ x: 30, y: 40 });

      v.set(7, 8);
      expect(v.toArray(buf, 4)).toBe(buf);
      expect(buf[4]).toBe(7);
      expect(buf[5]).toBe(8);

      expect(v.toArray()).toEqual([7, 8]);

      const staticVec = Vec2.fromArray(buf, 0);
      expect(staticVec).toEqual({ x: 10, y: 20 });

      const reused = new Vec2();
      expect(Vec2.fromArray(buf, 2, reused)).toBe(reused);
      expect(reused).toEqual({ x: 30, y: 40 });
    });

    it("reads and writes split SoA TypedArrays", () => {
      const xs = new Float64Array([1, 2, 3]);
      const ys = new Float64Array([10, 20, 30]);
      const v = new Vec2();

      expect(v.fromSoA(xs, ys, 1)).toBe(v);
      expect(v).toEqual({ x: 2, y: 20 });

      v.set(99, -42);
      expect(v.toSoA(xs, ys, 2)).toBe(v);
      expect(xs[2]).toBe(99);
      expect(ys[2]).toBe(-42);

      const out = new Vec2();
      expect(Vec2.fromSoA(xs, ys, 0, out)).toBe(out);
      expect(out).toEqual({ x: 1, y: 10 });
    });

    it("supports zero-allocation ECS physics integration loop", () => {
      const posX = new Float32Array([0, 10]);
      const posY = new Float32Array([0, 20]);
      const vel = new Float32Array([2, 3, -4, 5]);
      const dt = 0.5;

      const p = new Vec2();
      const v = new Vec2();

      for (let i = 0; i < 2; i++) {
        p.fromSoA(posX, posY, i)
          .addScaled(v.fromArray(vel, i * 2), dt)
          .toSoA(posX, posY, i);
      }

      expect(Array.from(posX)).toEqual([1, 8]);
      expect(Array.from(posY)).toEqual([1.5, 22.5]);
    });
  });

  describe("in-place arithmetic", () => {
    it("supports add, addScalar, addScaled, sub, subScalar", () => {
      const v = new Vec2(1, 2);
      expect(v.add({ x: 3, y: 4 })).toBe(v);
      expect(v).toEqual({ x: 4, y: 6 });

      v.addScalar(2);
      expect(v).toEqual({ x: 6, y: 8 });

      v.addScaled({ x: 1, y: -2 }, 3);
      expect(v).toEqual({ x: 9, y: 2 });

      v.sub({ x: 4, y: 1 });
      expect(v).toEqual({ x: 5, y: 1 });

      v.subScalar(1);
      expect(v).toEqual({ x: 4, y: 0 });
    });

    it("supports mul, scale, div, divScalar, and IEEE 754 division by zero", () => {
      const v = new Vec2(2, 6);
      v.mul({ x: 3, y: 0.5 });
      expect(v).toEqual({ x: 6, y: 3 });

      v.scale(2);
      expect(v).toEqual({ x: 12, y: 6 });

      v.div({ x: 4, y: 2 });
      expect(v).toEqual({ x: 3, y: 3 });

      v.divScalar(3);
      expect(v).toEqual({ x: 1, y: 1 });

      const inf = new Vec2(1, 0).divScalar(0);
      expect(inf.x).toBe(Number.POSITIVE_INFINITY);
      expect(Number.isNaN(inf.y)).toBe(true);

      const infVec = new Vec2(1, -1).div({ x: 0, y: 0 });
      expect(infVec.x).toBe(Number.POSITIVE_INFINITY);
      expect(infVec.y).toBe(Number.NEGATIVE_INFINITY);
    });

    it("supports negate, abs, floor, ceil, round, min, max, clamp, clampScalar", () => {
      expect(new Vec2(3, -4).negate()).toEqual({ x: -3, y: 4 });
      expect(new Vec2(-3, -4).abs()).toEqual({ x: 3, y: 4 });
      expect(new Vec2(1.9, -1.1).floor()).toEqual({ x: 1, y: -2 });
      expect(new Vec2(1.1, -1.9).ceil()).toEqual({ x: 2, y: -1 });
      expect(new Vec2(1.4, 1.6).round()).toEqual({ x: 1, y: 2 });

      expect(new Vec2(5, 2).min({ x: 3, y: 4 })).toEqual({ x: 3, y: 2 });
      expect(new Vec2(5, 2).max({ x: 3, y: 4 })).toEqual({ x: 5, y: 4 });
      expect(new Vec2(-5, 10).clamp({ x: 0, y: 1 }, { x: 4, y: 5 })).toEqual({ x: 0, y: 5 });
      expect(new Vec2(-5, 10).clampScalar(0, 3)).toEqual({ x: 0, y: 3 });
    });
  });

  describe("length, normalization, and distance", () => {
    it("computes lengthSq, length, manhattanLength", () => {
      const v = new Vec2(3, -4);
      expect(v.lengthSq()).toBe(25);
      expect(v.length()).toBe(5);
      expect(v.manhattanLength()).toBe(7);
    });

    it("normalizes non-zero vectors and safely preserves zero vectors", () => {
      const v = new Vec2(3, 4).normalize();
      expect(v.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);

      const z = new Vec2(0, 0).normalize();
      expect(z).toEqual({ x: 0, y: 0 });
      expect(z.isFinite()).toBe(true);
    });

    it("supports setLength and clampLength with safe zero handling", () => {
      const v = new Vec2(3, 4).setLength(10);
      expect(v.approxEquals({ x: 6, y: 8 })).toBe(true);

      expect(new Vec2(0, 0).setLength(10)).toEqual({ x: 0, y: 0 });

      expect(new Vec2(3, 4).clampLength(1, 2).approxEquals({ x: 1.2, y: 1.6 })).toBe(true);
      expect(new Vec2(3, 4).clampLength(10, 20).approxEquals({ x: 6, y: 8 })).toBe(true);
      expect(new Vec2(3, 4).clampLength(1, 10)).toEqual({ x: 3, y: 4 });
      expect(new Vec2(0, 0).clampLength(1, 10)).toEqual({ x: 0, y: 0 });
    });

    it("computes dot, cross, and distances", () => {
      const a = new Vec2(1, 2);
      const b = new Vec2(4, 6);

      expect(a.dot(b)).toBe(16);
      expect(a.cross(b)).toBe(-2);
      expect(a.distanceToSq(b)).toBe(25);
      expect(a.distanceTo(b)).toBe(5);
      expect(a.manhattanDistanceTo(b)).toBe(7);
    });
  });

  describe("interpolation and movement", () => {
    it("lerps between two vectors", () => {
      const v = new Vec2(0, 10).lerp({ x: 10, y: 20 }, 0.25);
      expect(v).toEqual({ x: 2.5, y: 12.5 });
    });

    it("moves toward a target without overshooting", () => {
      const a = new Vec2(0, 0).moveTowards({ x: 3, y: 4 }, 2);
      expect(a.approxEquals({ x: 1.2, y: 1.6 })).toBe(true);

      const snapped = new Vec2(0, 0).moveTowards({ x: 3, y: 4 }, 10);
      expect(snapped).toEqual({ x: 3, y: 4 });

      const stationary = new Vec2(3, 4).moveTowards({ x: 3, y: 4 }, 5);
      expect(stationary).toEqual({ x: 3, y: 4 });
    });
  });

  describe("angles, rotation, and geometry", () => {
    it("computes angle, angleTo, signedAngleTo, and fromAngle", () => {
      expect(new Vec2(0, 1).angle()).toBeCloseTo(Math.PI / 2);
      expect(new Vec2(1, 0).angleTo(Vec2.UP)).toBeCloseTo(Math.PI / 2);
      expect(new Vec2(0, 0).angleTo(Vec2.UP)).toBe(0);

      expect(new Vec2(1, 0).signedAngleTo(Vec2.UP)).toBeCloseTo(Math.PI / 2);
      expect(new Vec2(0, 1).signedAngleTo(Vec2.RIGHT)).toBeCloseTo(-Math.PI / 2);

      const fromAngle = Vec2.fromAngle(Math.PI / 2, 5);
      expect(fromAngle.approxEquals({ x: 0, y: 5 })).toBe(true);
    });

    it("rotates CCW around origin and arbitrary center", () => {
      const v = new Vec2(1, 0).rotate(Math.PI / 2);
      expect(v.approxEquals(Vec2.UP)).toBe(true);

      const around = new Vec2(2, 1).rotateAround({ x: 1, y: 1 }, Math.PI / 2);
      expect(around.approxEquals({ x: 1, y: 2 })).toBe(true);
    });

    it("computes perp (CCW), perpCW, reflect, and project", () => {
      expect(new Vec2(1, 0).perp()).toEqual({ x: -0, y: 1 });
      expect(new Vec2(1, 0).perpCW()).toEqual({ x: 0, y: -1 });

      const reflected = new Vec2(1, -1).reflect(Vec2.UP);
      expect(reflected.approxEquals({ x: 1, y: 1 })).toBe(true);

      const projected = new Vec2(3, 4).project({ x: 2, y: 0 });
      expect(projected.approxEquals({ x: 3, y: 0 })).toBe(true);

      const zeroProj = new Vec2(3, 4).project(Vec2.ZERO);
      expect(zeroProj).toEqual({ x: 0, y: 0 });
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals, approxEquals, isZero, isFinite, toString", () => {
      const a = new Vec2(1, 2);
      expect(a.equals({ x: 1, y: 2 })).toBe(true);
      expect(a.equals({ x: 1, y: 2.0000001 })).toBe(false);
      expect(a.approxEquals({ x: 1, y: 2 + 5e-7 })).toBe(true);
      expect(a.approxEquals({ x: 1, y: 2 + 5e-6 })).toBe(false);

      expect(new Vec2(0, 0).isZero()).toBe(true);
      expect(new Vec2(1e-7, -1e-7).isZero(1e-6)).toBe(true);
      expect(new Vec2(1, Number.NaN).isFinite()).toBe(false);
      expect(a.toString()).toBe("Vec2(1, 2)");
    });
  });

  describe("static out-parameter methods and aliasing safety", () => {
    it("writes into provided out vector without mutating inputs", () => {
      const a = new Vec2(2, 3);
      const b = new Vec2(4, 5);
      const out = new Vec2();

      expect(Vec2.add(a, b, out)).toBe(out);
      expect(out).toEqual({ x: 6, y: 8 });
      expect(a).toEqual({ x: 2, y: 3 });
      expect(b).toEqual({ x: 4, y: 5 });

      expect(Vec2.sub(a, b, out)).toEqual({ x: -2, y: -2 });
      expect(Vec2.addScaled(a, b, 2, out)).toEqual({ x: 10, y: 13 });
      expect(Vec2.mul(a, b, out)).toEqual({ x: 8, y: 15 });
      expect(Vec2.scale(a, 3, out)).toEqual({ x: 6, y: 9 });
      expect(Vec2.lerp(a, b, 0.5, out)).toEqual({ x: 3, y: 4 });
      expect(Vec2.normalize(Vec2.ZERO, out)).toEqual({ x: 0, y: 0 });
    });

    it("is safe when out aliases an input operand", () => {
      const v = new Vec2(1, 0);
      expect(Vec2.rotate(v, Math.PI / 2, v)).toBe(v);
      expect(v.approxEquals({ x: 0, y: 1 })).toBe(true);

      expect(Vec2.perp(v, v)).toBe(v);
      expect(v.approxEquals({ x: -1, y: 0 })).toBe(true);

      const p = new Vec2(3, 4);
      expect(Vec2.project(p, p, p)).toBe(p);
      expect(p.approxEquals({ x: 3, y: 4 })).toBe(true);
    });

    it("provides static scalar helpers for ReadonlyVec2 inputs", () => {
      expect(Vec2.dot({ x: 1, y: 2 }, { x: 3, y: 4 })).toBe(11);
      expect(Vec2.cross({ x: 1, y: 0 }, { x: 0, y: 1 })).toBe(1);
      expect(Vec2.lengthSq({ x: 3, y: 4 })).toBe(25);
      expect(Vec2.length({ x: 3, y: 4 })).toBe(5);
      expect(Vec2.distanceSq({ x: 1, y: 1 }, { x: 4, y: 5 })).toBe(25);
      expect(Vec2.distance({ x: 1, y: 1 }, { x: 4, y: 5 })).toBe(5);
      expect(Vec2.angle(Vec2.UP)).toBeCloseTo(Math.PI / 2);
      expect(Vec2.angleBetween(Vec2.RIGHT, Vec2.UP)).toBeCloseTo(Math.PI / 2);
      expect(Vec2.signedAngleBetween(Vec2.RIGHT, Vec2.UP)).toBeCloseTo(Math.PI / 2);
      expect(Vec2.equals({ x: 1, y: 2 }, { x: 1, y: 2 })).toBe(true);
      expect(Vec2.approxEquals({ x: 1, y: 2 }, { x: 1, y: 2 + 1e-7 })).toBe(true);
    });

    it("computes refract (Snell's law & total internal reflection)", () => {
      // Normal incidence passes straight through
      const straight = Vec2.refract(new Vec2(0, -1), Vec2.UP, 1 / 1.5);
      expect(straight.approxEquals({ x: 0, y: -1 })).toBe(true);

      // 45° incidence from air (n=1) into glass (n=1.5): sin(theta2) = sin(45°)/1.5
      const inc = new Vec2(Math.SQRT1_2, -Math.SQRT1_2);
      const eta = 1 / 1.5;
      const refracted = Vec2.refract(inc, Vec2.UP, eta);
      const sinT = Math.SQRT1_2 * eta;
      const cosT = Math.sqrt(1 - sinT * sinT);
      expect(refracted.x).toBeCloseTo(sinT, 6);
      expect(refracted.y).toBeCloseTo(-cosT, 6);
      expect(refracted.length()).toBeCloseTo(1, 6);

      // Instance matches static & supports aliasing
      expect(inc.clone().refract(Vec2.UP, eta).approxEquals(refracted)).toBe(true);
      const aliased = inc.clone();
      Vec2.refract(aliased, Vec2.UP, eta, aliased);
      expect(aliased.approxEquals(refracted)).toBe(true);

      // Total internal reflection (glass -> air at 60° > critical angle ~41.8°)
      const tir = new Vec2(Math.sin(Math.PI / 3), -Math.cos(Math.PI / 3));
      expect(Vec2.refract(tir, Vec2.UP, 1.5).equals(Vec2.ZERO)).toBe(true);
      expect(tir.refract(Vec2.UP, 1.5).equals(Vec2.ZERO)).toBe(true);
    });
  });
});
