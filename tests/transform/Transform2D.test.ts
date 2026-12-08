import { describe, expect, it } from "vitest";

import { Mat3 } from "../../src/linear/Mat3.js";
import { Mat4 } from "../../src/linear/Mat4.js";
import { Transform2D } from "../../src/transform/Transform2D.js";
import { Vec2 } from "../../src/linear/Vec2.js";

describe("Transform2D", () => {
  describe("construction and constants", () => {
    it("defaults to the identity transform", () => {
      const t = new Transform2D();
      expect(t.position).toEqual({ x: 0, y: 0 });
      expect(t.rotation).toBe(0);
      expect(t.scale).toEqual({ x: 1, y: 1 });
      expect(t.isIdentity()).toBe(true);
    });

    it("initializes with cloned position and scale vectors", () => {
      const pos = new Vec2(3, 4);
      const scl = new Vec2(2, 5);
      const t = new Transform2D(pos, Math.PI / 4, scl);

      expect(t.position).toEqual({ x: 3, y: 4 });
      expect(t.rotation).toBeCloseTo(Math.PI / 4);
      expect(t.scale).toEqual({ x: 2, y: 5 });

      pos.set(99, 99);
      scl.set(99, 99);
      expect(t.position).toEqual({ x: 3, y: 4 });
      expect(t.scale).toEqual({ x: 2, y: 5 });
    });

    it("provides a deeply frozen IDENTITY constant", () => {
      expect(Transform2D.IDENTITY.position).toEqual({ x: 0, y: 0 });
      expect(Transform2D.IDENTITY.rotation).toBe(0);
      expect(Transform2D.IDENTITY.scale).toEqual({ x: 1, y: 1 });
      expect(Object.isFrozen(Transform2D.IDENTITY)).toBe(true);
      expect(Object.isFrozen(Transform2D.IDENTITY.position)).toBe(true);
      expect(Object.isFrozen(Transform2D.IDENTITY.scale)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, identity, copy, and clone", () => {
      const t = new Transform2D();
      expect(t.set(new Vec2(1, 2), 0.5, new Vec2(3, 4))).toBe(t);
      expect(t.position).toEqual({ x: 1, y: 2 });
      expect(t.rotation).toBe(0.5);
      expect(t.scale).toEqual({ x: 3, y: 4 });

      expect(t.setPosition(5, 6)).toBe(t);
      expect(t.position).toEqual({ x: 5, y: 6 });

      expect(t.setPositionVec({ x: 7, y: 8 })).toBe(t);
      expect(t.position).toEqual({ x: 7, y: 8 });

      expect(t.setRotation(1.25)).toBe(t);
      expect(t.rotation).toBe(1.25);

      expect(t.setScale(2, 3)).toBe(t);
      expect(t.scale).toEqual({ x: 2, y: 3 });

      expect(t.setScaleScalar(4)).toBe(t);
      expect(t.scale).toEqual({ x: 4, y: 4 });

      expect(t.setScaleVec({ x: 5, y: 6 })).toBe(t);
      expect(t.scale).toEqual({ x: 5, y: 6 });

      const c = t.clone();
      expect(c).not.toBe(t);
      expect(c.position).not.toBe(t.position);
      expect(c.scale).not.toBe(t.scale);
      expect(c.equals(t)).toBe(true);

      expect(t.identity()).toBe(t);
      expect(t.isIdentity()).toBe(true);

      expect(t.copy(c)).toBe(t);
      expect(t.equals(c)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 0, 10, 20, 1.5, 2, 3, 0]);
      const t = new Transform2D();

      expect(t.fromArray(buf, 2)).toBe(t);
      expect(t.position).toEqual({ x: 10, y: 20 });
      expect(t.rotation).toBe(1.5);
      expect(t.scale).toEqual({ x: 2, y: 3 });

      t.set({ x: 1, y: 2 }, 0.5, { x: 3, y: 4 });
      expect(t.toArray()).toEqual([1, 2, 0.5, 3, 4]);
      expect(t.toArray(buf, 1)).toBe(buf);
      expect(Array.from(buf.slice(1, 6))).toEqual([1, 2, 0.5, 3, 4]);

      const fromStatic = Transform2D.fromArray(buf, 1);
      expect(fromStatic.equals(t)).toBe(true);

      const pxs = new Float32Array([0, 7]);
      const pys = new Float32Array([0, 8]);
      const rots = new Float32Array([0, 0.25]);
      const sxs = new Float32Array([0, 9]);
      const sys = new Float32Array([0, 10]);

      expect(t.fromSoA(pxs, pys, rots, sxs, sys, 1)).toBe(t);
      expect(t.position).toEqual({ x: 7, y: 8 });
      expect(t.rotation).toBe(0.25);
      expect(t.scale).toEqual({ x: 9, y: 10 });

      t.set({ x: 1, y: 2 }, 0.5, { x: 3, y: 4 });
      expect(t.toSoA(pxs, pys, rots, sxs, sys, 0)).toBe(t);
      expect([pxs[0], pys[0], rots[0], sxs[0], sys[0]]).toEqual([1, 2, 0.5, 3, 4]);
      expect(Transform2D.fromSoA(pxs, pys, rots, sxs, sys, 0).equals(t)).toBe(true);
    });
  });

  describe("transform mutations, composition, and inversion", () => {
    it("supports translate, translateLocal, rotate, scaleBy, scaleByScalar, and lookAt", () => {
      const t = new Transform2D();

      expect(t.translate({ x: 3, y: 4 })).toBe(t);
      expect(t.position).toEqual({ x: 3, y: 4 });

      expect(t.rotate(Math.PI / 2)).toBe(t);
      expect(t.rotation).toBeCloseTo(Math.PI / 2);

      // Local +X is now world +Y
      expect(t.translateLocal({ x: 5, y: 0 })).toBe(t);
      expect(t.position.approxEquals({ x: 3, y: 9 })).toBe(true);

      expect(t.scaleBy({ x: 2, y: 3 })).toBe(t);
      expect(t.scale).toEqual({ x: 2, y: 3 });

      expect(t.scaleByScalar(0.5)).toBe(t);
      expect(t.scale).toEqual({ x: 1, y: 1.5 });

      // lookAt points local +X toward target
      t.setPosition(1, 1).setRotation(0);
      expect(t.lookAt({ x: 1, y: 5 })).toBe(t);
      expect(t.rotation).toBeCloseTo(Math.PI / 2);

      // lookAt coinciding with position leaves rotation unchanged
      expect(t.lookAt({ x: 1, y: 1 })).toBe(t);
      expect(t.rotation).toBeCloseTo(Math.PI / 2);
    });

    it("composes with mul and premul matching Mat3.mul for uniform parent scale", () => {
      const parent = new Transform2D({ x: 10, y: -5 }, 0.7, { x: 2, y: 2 });
      const child = new Transform2D({ x: 3, y: 4 }, -0.4, { x: 1.5, y: 0.5 });

      const expectedMat = Mat3.mul(parent.toMat3(), child.toMat3());
      const composed = parent.clone().mul(child);
      expect(composed.toMat3().approxEquals(expectedMat)).toBe(true);

      const premulled = child.clone().premul(parent);
      expect(premulled.approxEquals(composed)).toBe(true);

      const staticMul = Transform2D.mul(parent, child);
      expect(staticMul.approxEquals(composed)).toBe(true);

      // Self-multiplication
      const self = new Transform2D({ x: 2, y: 0 }, Math.PI / 2, { x: 2, y: 2 });
      const selfExpected = Transform2D.mul(self, self);
      expect(self.mul(self)).toBe(self);
      expect(self.approxEquals(selfExpected)).toBe(true);

      const selfPre = new Transform2D({ x: 2, y: 0 }, Math.PI / 2, { x: 2, y: 2 });
      expect(selfPre.premul(selfPre)).toBe(selfPre);
      expect(selfPre.approxEquals(selfExpected)).toBe(true);
    });

    it("inverts uniform-scale transforms accurately and handles zero scale safely", () => {
      const t = new Transform2D({ x: 5, y: -3 }, 1.1, { x: 2, y: 2 });
      const inv = Transform2D.invert(t);

      expect(Transform2D.mul(t, inv).isIdentity(1e-6)).toBe(true);
      expect(Transform2D.mul(inv, t).isIdentity(1e-6)).toBe(true);
      expect(inv.toMat3().approxEquals(t.toMat3().invert())).toBe(true);

      // Safe zero scale
      const zeroScale = new Transform2D({ x: 4, y: 5 }, 0.5, { x: 0, y: 2 });
      zeroScale.invert();
      expect(zeroScale.isFinite()).toBe(true);
      expect(zeroScale.scale.x).toBe(0);
      expect(zeroScale.scale.y).toBeCloseTo(0.5);
    });

    it("interpolates with lerp using shortest-arc rotation", () => {
      const a = new Transform2D({ x: 0, y: 10 }, 0.1, { x: 1, y: 2 });
      const b = new Transform2D({ x: 10, y: 20 }, Math.PI * 2 - 0.1, { x: 3, y: 6 });

      const mid = Transform2D.lerp(a, b, 0.5);
      expect(mid.position.approxEquals({ x: 5, y: 15 })).toBe(true);
      expect(mid.rotation).toBeCloseTo(0);
      expect(mid.scale.approxEquals({ x: 2, y: 4 })).toBe(true);

      // Also check negative wrap-around
      const c = new Transform2D({ x: 0, y: 0 }, -Math.PI + 0.1, { x: 1, y: 1 });
      const d = new Transform2D({ x: 0, y: 0 }, Math.PI - 0.1, { x: 1, y: 1 });
      const midNeg = c.clone().lerp(d, 0.5);
      expect(Math.abs(midNeg.rotation)).toBeCloseTo(Math.PI);
    });
  });

  describe("matrix conversions", () => {
    it("converts to Mat3 and Mat4 matching T * R * S", () => {
      const t = new Transform2D({ x: 7, y: -2 }, 0.6, { x: 3, y: 0.5 });

      const expectedMat3 = Mat3.fromTranslation(7, -2).rotate(0.6).scaleBy2D({ x: 3, y: 0.5 });
      expect(t.toMat3().approxEquals(expectedMat3)).toBe(true);
      expect(Transform2D.toMat3(t).approxEquals(expectedMat3)).toBe(true);

      const expectedMat4 = Mat4.fromTranslation(7, -2, 5)
        .rotateZ(0.6)
        .scaleBy({ x: 3, y: 0.5, z: 1 });
      expect(t.toMat4(5, new Mat4()).approxEquals(expectedMat4)).toBe(true);
      expect(Transform2D.toMat4(t, 5, new Mat4()).approxEquals(expectedMat4)).toBe(true);
    });

    it("decomposes Mat3 via fromMat3 including reflections and zero scale", () => {
      const original = new Transform2D({ x: -4, y: 9 }, 1.2, { x: 2.5, y: 1.5 });
      const decomposed = Transform2D.fromMat3(original.toMat3());
      expect(decomposed.approxEquals(original)).toBe(true);

      // Reflected transform (negative scale.y)
      const reflected = new Transform2D({ x: 3, y: -1 }, -0.8, { x: 2, y: -3 });
      const decomposedReflected = Transform2D.fromMat3(reflected.toMat3());
      expect(decomposedReflected.approxEquals(reflected)).toBe(true);

      // Zero scale on X, non-zero on Y
      const zeroX = new Transform2D({ x: 1, y: 2 }, 0.5, { x: 0, y: 4 });
      const decomposedZeroX = Transform2D.fromMat3(zeroX.toMat3());
      expect(decomposedZeroX.approxEquals(zeroX)).toBe(true);

      // Zero scale on both axes
      const zeroBoth = new Transform2D({ x: 1, y: 2 }, 0.9, { x: 0, y: 0 });
      const decomposedZeroBoth = Transform2D.fromMat3(zeroBoth.toMat3());
      expect(decomposedZeroBoth.position).toEqual({ x: 1, y: 2 });
      expect(decomposedZeroBoth.rotation).toBe(0);
      expect(decomposedZeroBoth.scale).toEqual({ x: 0, y: 0 });
    });
  });

  describe("point, vector, direction transforms and basis axes", () => {
    it("transforms points, vectors, and directions matching Mat3 and handles aliasing", () => {
      const t = new Transform2D({ x: 10, y: -4 }, Math.PI / 3, { x: 2, y: 3 });
      const m = t.toMat3();
      const p = new Vec2(3, -5);

      const tp = t.transformPoint(p);
      expect(tp.approxEquals(m.transformPoint2D(p))).toBe(true);
      expect(Transform2D.transformPoint(t, p).approxEquals(tp)).toBe(true);

      // Exact round-trip even with non-uniform scale
      const invTp = t.inverseTransformPoint(tp);
      expect(invTp.approxEquals(p)).toBe(true);
      expect(Transform2D.inverseTransformPoint(t, tp).approxEquals(p)).toBe(true);

      // Vector (scale + rotation, no translation)
      const tv = t.transformVector(p);
      expect(tv.approxEquals(m.transformVector2D(p))).toBe(true);
      expect(Transform2D.transformVector(t, p).approxEquals(tv)).toBe(true);
      expect(t.inverseTransformVector(tv).approxEquals(p)).toBe(true);
      expect(Transform2D.inverseTransformVector(t, tv).approxEquals(p)).toBe(true);

      // Direction (rotation only)
      const dir = new Vec2(1, 0);
      const td = t.transformDirection(dir);
      expect(td.approxEquals({ x: Math.cos(Math.PI / 3), y: Math.sin(Math.PI / 3) })).toBe(true);
      expect(Transform2D.transformDirection(t, dir).approxEquals(td)).toBe(true);
      expect(t.inverseTransformDirection(td).approxEquals(dir)).toBe(true);
      expect(Transform2D.inverseTransformDirection(t, td).approxEquals(dir)).toBe(true);

      // Aliasing: out === v
      const aliased = p.clone();
      expect(t.transformPoint(aliased, aliased)).toBe(aliased);
      expect(aliased.approxEquals(tp)).toBe(true);
      expect(t.inverseTransformPoint(aliased, aliased)).toBe(aliased);
      expect(aliased.approxEquals(p)).toBe(true);

      // Safe zero scale on inverse transforms
      const zeroScale = new Transform2D({ x: 1, y: 2 }, 0.5, { x: 0, y: 0 });
      expect(zeroScale.inverseTransformPoint({ x: 5, y: 6 })).toEqual({ x: 0, y: 0 });
      expect(zeroScale.inverseTransformVector({ x: 5, y: 6 })).toEqual({ x: 0, y: 0 });
    });

    it("computes unit local basis axes right, left, up, and down", () => {
      const t = new Transform2D({ x: 10, y: 20 }, Math.PI / 2, { x: 5, y: 5 });

      expect(t.right().approxEquals(Vec2.UP)).toBe(true);
      expect(t.left().approxEquals(Vec2.DOWN)).toBe(true);
      expect(t.up().approxEquals(Vec2.LEFT)).toBe(true);
      expect(t.down().approxEquals(Vec2.RIGHT)).toBe(true);
    });
  });

  describe("comparisons, diagnostics, and static constructors", () => {
    it("supports equals, approxEquals, isIdentity, isFinite, and toString", () => {
      const a = new Transform2D({ x: 1, y: 2 }, 0.5, { x: 3, y: 4 });
      const b = new Transform2D({ x: 1, y: 2 }, 0.5, { x: 3, y: 4 });
      const c = new Transform2D({ x: 1 + 1e-7, y: 2 }, 0.5, { x: 3, y: 4 });

      expect(a.equals(b)).toBe(true);
      expect(Transform2D.equals(a, b)).toBe(true);
      expect(a.equals(c)).toBe(false);
      expect(a.approxEquals(c)).toBe(true);
      expect(Transform2D.approxEquals(a, c)).toBe(true);
      expect(a.approxEquals(c, 1e-9)).toBe(false);

      expect(new Transform2D().isIdentity()).toBe(true);
      expect(new Transform2D({ x: 1e-7, y: 0 }, 0, { x: 1, y: 1 }).isIdentity(1e-6)).toBe(true);
      expect(a.isIdentity()).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(new Transform2D({ x: Number.NaN, y: 0 }).isFinite()).toBe(false);
      expect(new Transform2D({ x: 0, y: 0 }, Number.POSITIVE_INFINITY).isFinite()).toBe(false);

      expect(a.toString()).toBe("Transform2D(position=(1, 2), rotation=0.5, scale=(3, 4))");
    });

    it("provides static factory helpers", () => {
      const src = new Transform2D({ x: 1, y: 2 }, 0.5, { x: 3, y: 4 });
      expect(Transform2D.from(src).equals(src)).toBe(true);
      expect(Transform2D.fromPosition(3, 4).position).toEqual({ x: 3, y: 4 });
      expect(Transform2D.fromPositionVec({ x: 5, y: 6 }).position).toEqual({ x: 5, y: 6 });
      expect(Transform2D.fromRotation(1.2).rotation).toBe(1.2);
      expect(Transform2D.fromScale(2, 3).scale).toEqual({ x: 2, y: 3 });
      expect(Transform2D.fromScaleVec({ x: 4, y: 5 }).scale).toEqual({ x: 4, y: 5 });
    });
  });
});
