import { describe, expect, it } from "vitest";

import { Mat3 } from "../../src/matrix/Mat3.js";
import { Mat4 } from "../../src/matrix/Mat4.js";
import { Quat } from "../../src/transform/Quat.js";
import type { EulerOrder } from "../../src/transform/Quat.js";
import { Vec3 } from "../../src/vector/Vec3.js";
import { Vec4 } from "../../src/vector/Vec4.js";

describe("Quat", () => {
  describe("construction and constants", () => {
    it("defaults to the identity quaternion", () => {
      const q = new Quat();
      expect(q).toEqual({ x: 0, y: 0, z: 0, w: 1 });
    });

    it("initializes with given components", () => {
      const q = new Quat(1, 2, 3, 4);
      expect(q.x).toBe(1);
      expect(q.y).toBe(2);
      expect(q.z).toBe(3);
      expect(q.w).toBe(4);
    });

    it("provides a frozen identity constant", () => {
      expect(Quat.IDENTITY).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(Object.isFrozen(Quat.IDENTITY)).toBe(true);
    });
  });

  describe("assignment, cloning, Vec4, and buffer interop", () => {
    it("supports set, identity, copy, clone, fromVec4, and toVec4", () => {
      const q = new Quat();
      expect(q.set(1, 2, 3, 4)).toBe(q);
      expect(q).toEqual({ x: 1, y: 2, z: 3, w: 4 });

      expect(q.identity()).toBe(q);
      expect(q).toEqual({ x: 0, y: 0, z: 0, w: 1 });

      expect(q.copy({ x: 5, y: 6, z: 7, w: 8 })).toBe(q);
      expect(q).toEqual({ x: 5, y: 6, z: 7, w: 8 });

      const c = q.clone();
      expect(c).not.toBe(q);
      expect(c).toEqual({ x: 5, y: 6, z: 7, w: 8 });

      const v4 = new Vec4(0.1, 0.2, 0.3, 0.9);
      expect(q.fromVec4(v4)).toBe(q);
      expect(q).toEqual({ x: 0.1, y: 0.2, z: 0.3, w: 0.9 });

      const outV4 = new Vec4();
      expect(q.toVec4(outV4)).toBe(outV4);
      expect(outV4).toEqual({ x: 0.1, y: 0.2, z: 0.3, w: 0.9 });
      expect(q.toVec4()).toEqual({ x: 0.1, y: 0.2, z: 0.3, w: 0.9 });
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([10, 20, 30, 40, 50, 60, 70, 80]);
      const q = new Quat();

      expect(q.fromArray(buf, 4)).toBe(q);
      expect(q).toEqual({ x: 50, y: 60, z: 70, w: 80 });

      q.set(1, 2, 3, 4);
      expect(q.toArray(buf, 2)).toBe(buf);
      expect(Array.from(buf.slice(2, 6))).toEqual([1, 2, 3, 4]);
      expect(q.toArray()).toEqual([1, 2, 3, 4]);

      const staticQ = Quat.fromArray(buf, 0);
      expect(staticQ).toEqual({ x: 10, y: 20, z: 1, w: 2 });

      const xs = new Float32Array([0, 7]);
      const ys = new Float32Array([0, 8]);
      const zs = new Float32Array([0, 9]);
      const ws = new Float32Array([0, 10]);

      expect(q.fromSoA(xs, ys, zs, ws, 1)).toBe(q);
      expect(q).toEqual({ x: 7, y: 8, z: 9, w: 10 });

      q.set(1, 2, 3, 4);
      expect(q.toSoA(xs, ys, zs, ws, 0)).toBe(q);
      expect([xs[0], ys[0], zs[0], ws[0]]).toEqual([1, 2, 3, 4]);
      expect(Quat.fromSoA(xs, ys, zs, ws, 0)).toEqual({ x: 1, y: 2, z: 3, w: 4 });
    });
  });

  describe("quaternion algebra", () => {
    it("supports mul, premul, and self-multiplication matching Mat3 composition", () => {
      const a = Quat.fromAxisAngle(Vec3.UNIT_X, 0.7);
      const b = Quat.fromAxisAngle(Vec3.UNIT_Y, 1.1);

      const expectedMat = Mat3.mul(a.toMat3(), b.toMat3());
      const prod = a.clone().mul(b);
      expect(prod.toMat3().approxEquals(expectedMat)).toBe(true);

      const pre = b.clone().premul(a);
      expect(pre.approxEquals(prod)).toBe(true);

      // Self-multiplication: q * q doubles the rotation angle
      const halfTurn = Quat.fromRotationZ(Math.PI / 4);
      expect(halfTurn.mul(halfTurn)).toBe(halfTurn);
      expect(halfTurn.rotationEquals(Quat.fromRotationZ(Math.PI / 2))).toBe(true);
    });

    it("supports post-multiplying rotateX, rotateY, and rotateZ", () => {
      const base = Quat.fromAxisAngle(new Vec3(1, 2, 3), 0.6);

      expect(
        base
          .clone()
          .rotateX(0.4)
          .approxEquals(Quat.mul(base, Quat.fromRotationX(0.4))),
      ).toBe(true);
      expect(
        base
          .clone()
          .rotateY(-0.5)
          .approxEquals(Quat.mul(base, Quat.fromRotationY(-0.5))),
      ).toBe(true);
      expect(
        base
          .clone()
          .rotateZ(0.9)
          .approxEquals(Quat.mul(base, Quat.fromRotationZ(0.9))),
      ).toBe(true);
    });

    it("computes conjugate, invert, negate, length, normalize, dot, and angleTo", () => {
      const q = new Quat(1, 2, 3, 4);
      expect(q.lengthSq()).toBe(30);
      expect(q.length()).toBeCloseTo(Math.sqrt(30));

      const conj = q.clone().conjugate();
      expect(conj).toEqual({ x: -1, y: -2, z: -3, w: 4 });

      const inv = q.clone().invert();
      const identityCheck = Quat.mul(q, inv);
      expect(identityCheck.isIdentity(1e-6)).toBe(true);

      // Safe zero quaternion handling
      const zeroInv = new Quat(0, 0, 0, 0).invert();
      expect(zeroInv).toEqual({ x: 0, y: 0, z: 0, w: 0 });
      expect(zeroInv.isFinite()).toBe(true);

      const zeroNorm = new Quat(0, 0, 0, 0).normalize();
      expect(zeroNorm.isIdentity()).toBe(true);

      const unit = q.clone().normalize();
      expect(unit.length()).toBeCloseTo(1);
      expect(unit.dot(unit)).toBeCloseTo(1);

      const neg = unit.clone().negate();
      expect(neg.approxEquals({ x: -unit.x, y: -unit.y, z: -unit.z, w: -unit.w })).toBe(true);
      expect(unit.angleTo(neg)).toBeCloseTo(0);

      const rot90 = Quat.fromRotationY(Math.PI / 2);
      expect(new Quat().angleTo(rot90)).toBeCloseTo(Math.PI / 2);
      expect(new Quat().angleTo(rot90.clone().negate())).toBeCloseTo(Math.PI / 2);
    });
  });

  describe("axis-angle, Euler, and matrix conversions", () => {
    it("builds from axis-angle and extracts axis and angle", () => {
      const axis = new Vec3(1, 2, 3).normalize();
      const angle = 1.23;
      const q = Quat.fromAxisAngle(new Vec3(2, 4, 6), angle); // unnormalized axis

      expect(q.getAxis().approxEquals(axis)).toBe(true);
      expect(q.getAngle()).toBeCloseTo(angle);

      const expectedMat3 = Mat3.fromAxisAngle(axis, angle);
      expect(q.toMat3().approxEquals(expectedMat3)).toBe(true);

      const expectedMat4 = Mat4.fromAxisAngle(axis, angle);
      expect(q.toMat4().approxEquals(expectedMat4)).toBe(true);

      // Zero axis falls back to identity
      expect(Quat.fromAxisAngle(Vec3.ZERO, 1.5).isIdentity()).toBe(true);
      expect(new Quat().getAxis()).toEqual({ x: 1, y: 0, z: 0 });
      expect(new Quat().getAngle()).toBe(0);
    });

    it("converts to and from Euler angles for all six intrinsic orders", () => {
      const orders: EulerOrder[] = ["XYZ", "YXZ", "ZXY", "ZYX", "YZX", "XZY"];
      const angles = new Vec3(0.35, -0.5, 0.7);

      const axisMat = (ch: string): Mat3 => {
        if (ch === "X") return Mat3.fromRotationX(angles.x);
        if (ch === "Y") return Mat3.fromRotationY(angles.y);
        return Mat3.fromRotationZ(angles.z);
      };

      for (const order of orders) {
        const expectedMat = axisMat(order[0]).mul(axisMat(order[1])).mul(axisMat(order[2]));
        const q = Quat.fromEulerVec(angles, order);
        expect(q.toMat3().approxEquals(expectedMat, 1e-5)).toBe(true);

        const extracted = q.toEuler(order);
        const roundTrip = Quat.fromEulerVec(extracted, order);
        expect(roundTrip.rotationEquals(q, 1e-5)).toBe(true);
      }
    });

    it("handles Euler gimbal lock gracefully across orders", () => {
      const orders: EulerOrder[] = ["XYZ", "YXZ", "ZXY", "ZYX", "YZX", "XZY"];
      const halfPi = Math.PI / 2;

      for (const order of orders) {
        for (const sign of [1, -1]) {
          const x = order[1] === "X" ? sign * halfPi : 0.4;
          const y = order[1] === "Y" ? sign * halfPi : -0.3;
          const z = order[1] === "Z" ? sign * halfPi : 0.6;

          const q = Quat.fromEuler(x, y, z, order);
          const euler = q.toEuler(order);
          const reconstructed = Quat.fromEulerVec(euler, order);
          expect(reconstructed.rotationEquals(q, 1e-5)).toBe(true);
        }
      }
    });

    it("converts to and from Mat3 across all Shepperd branches", () => {
      const testQuats = [
        new Quat(), // trace > 0 (identity)
        Quat.fromAxisAngle(new Vec3(1, 2, 3), 0.8), // trace > 0 (general)
        Quat.fromRotationX(Math.PI), // m00 largest
        Quat.fromRotationY(Math.PI), // m11 largest
        Quat.fromRotationZ(Math.PI), // m22 largest
        Quat.fromAxisAngle(new Vec3(1, 0.2, -0.3), Math.PI * 0.95),
        Quat.fromAxisAngle(new Vec3(-0.2, 1, 0.3), Math.PI * 0.95),
        Quat.fromAxisAngle(new Vec3(0.2, -0.3, 1), Math.PI * 0.95),
      ];

      for (const q of testQuats) {
        const m3 = q.toMat3();
        const recovered = Quat.fromMat3(m3);
        expect(recovered.rotationEquals(q, 1e-5)).toBe(true);
      }
    });

    it("converts from Mat4 with translation and scale, and handles zero scale safely", () => {
      const q = Quat.fromEuler(0.4, -0.7, 1.1, "YXZ");
      const m4 = Mat4.fromTranslation(10, -20, 30)
        .mul(q.toMat4())
        .scaleBy(new Vec3(2, 3, 4));

      const recovered = Quat.fromMat4(m4);
      expect(recovered.rotationEquals(q, 1e-5)).toBe(true);

      // Zero scale falls back to identity
      const zeroScale = Mat4.fromScaling(0, 1, 1);
      expect(Quat.fromMat4(zeroScale).isIdentity()).toBe(true);
    });
  });

  describe("vector rotation, fromUnitVectors, and lookRotation", () => {
    it("rotates Vec3 matching Mat3.transformVec3 and supports aliasing", () => {
      const q = Quat.fromAxisAngle(new Vec3(1, 1, 1), (2 * Math.PI) / 3);
      const v = new Vec3(1, 0, 0);

      // Rotating (1, 0, 0) by 120 deg around (1, 1, 1) yields (0, 1, 0)
      expect(q.transformVec3(v).approxEquals(Vec3.UNIT_Y)).toBe(true);
      expect(q.transformVec3(v).approxEquals(q.toMat3().transformVec3(v))).toBe(true);

      // Aliasing: out === v
      expect(q.transformVec3(v, v)).toBe(v);
      expect(v.approxEquals(Vec3.UNIT_Y)).toBe(true);
    });

    it("computes shortest-arc rotation with fromUnitVectors", () => {
      const q90 = Quat.fromUnitVectors(Vec3.RIGHT, Vec3.UP);
      expect(q90.transformVec3(Vec3.RIGHT).approxEquals(Vec3.UP)).toBe(true);

      // Parallel
      const qSame = Quat.fromUnitVectors(Vec3.UP, Vec3.UP);
      expect(qSame.isIdentity(1e-6)).toBe(true);

      // Anti-parallel along X
      const qOppX = Quat.fromUnitVectors(Vec3.RIGHT, Vec3.LEFT);
      expect(qOppX.transformVec3(Vec3.RIGHT).approxEquals(Vec3.LEFT)).toBe(true);

      // Anti-parallel along Z
      const qOppZ = Quat.fromUnitVectors(Vec3.FORWARD, Vec3.BACK);
      expect(qOppZ.transformVec3(Vec3.FORWARD).approxEquals(Vec3.BACK)).toBe(true);
    });

    it("computes right-handed Y-up lookRotation and handles degenerate inputs", () => {
      // Looking along Vec3.FORWARD = (0, 0, -1) with Vec3.UP = (0, 1, 0) is identity
      expect(Quat.lookRotation(Vec3.FORWARD).isIdentity(1e-6)).toBe(true);

      // Looking along +X
      const qRight = Quat.lookRotation(Vec3.RIGHT, Vec3.UP);
      expect(qRight.transformVec3(Vec3.FORWARD).approxEquals(Vec3.RIGHT)).toBe(true);
      expect(qRight.transformVec3(Vec3.UP).approxEquals(Vec3.UP)).toBe(true);

      // Arbitrary forward direction
      const dir = new Vec3(1, 2, -3).normalize();
      const qLook = Quat.lookRotation(dir, Vec3.UP);
      expect(qLook.transformVec3(Vec3.FORWARD).approxEquals(dir, 1e-5)).toBe(true);

      // Degenerate: zero forward or collinear with up
      expect(Quat.lookRotation(Vec3.ZERO).isIdentity()).toBe(true);
      expect(Quat.lookRotation(Vec3.UP, Vec3.UP).isIdentity()).toBe(true);
    });
  });

  describe("interpolation and rotateTowards", () => {
    it("supports lerp, nlerp, and slerp (including shortest-path double cover)", () => {
      const a = new Quat();
      const b = Quat.fromRotationY(Math.PI / 2);

      // Raw lerp
      const l = a.clone().lerp(b, 0.5);
      expect(l.approxEquals({ x: 0, y: b.y * 0.5, z: 0, w: (1 + b.w) * 0.5 })).toBe(true);

      // nlerp & slerp at t = 0.5 should both give 45 deg around Y
      const expectedMid = Quat.fromRotationY(Math.PI / 4);
      expect(a.clone().nlerp(b, 0.5).rotationEquals(expectedMid, 1e-5)).toBe(true);
      expect(a.clone().slerp(b, 0.5).rotationEquals(expectedMid, 1e-5)).toBe(true);

      // Shortest path when dot < 0 (b negated represents the same rotation)
      const bNeg = b.clone().negate();
      expect(a.clone().nlerp(bNeg, 0.5).rotationEquals(expectedMid, 1e-5)).toBe(true);
      expect(a.clone().slerp(bNeg, 0.5).rotationEquals(expectedMid, 1e-5)).toBe(true);

      // Slerp at t = 0.25 gives exact 22.5 deg
      expect(
        a
          .clone()
          .slerp(b, 0.25)
          .rotationEquals(Quat.fromRotationY(Math.PI / 8), 1e-5),
      ).toBe(true);

      // Nearly identical quaternions (small-angle fallback)
      const near = Quat.fromRotationY(1e-7);
      expect(a.clone().slerp(near, 0.5).rotationEquals(Quat.fromRotationY(0.5e-7), 1e-6)).toBe(
        true,
      );
    });

    it("rotates toward a target quaternion with rotateTowards", () => {
      const start = new Quat();
      const target = Quat.fromRotationZ(Math.PI / 2);

      const step = start.clone().rotateTowards(target, Math.PI / 6);
      expect(step.rotationEquals(Quat.fromRotationZ(Math.PI / 6), 1e-5)).toBe(true);

      // Clamps at target when maxRadians >= remaining angle
      const clamped = start.clone().rotateTowards(target, Math.PI);
      expect(clamped.rotationEquals(target, 1e-5)).toBe(true);

      // Already at target
      expect(target.clone().rotateTowards(target, 0.1).rotationEquals(target)).toBe(true);
    });
  });

  describe("comparisons and diagnostics", () => {
    it("checks equals, approxEquals, rotationEquals, isIdentity, isFinite, and toString", () => {
      const q = new Quat(0, 0, 0, 1);
      expect(q.equals({ x: 0, y: 0, z: 0, w: 1 })).toBe(true);
      expect(q.equals({ x: 0, y: 0, z: 0, w: 1.0000001 })).toBe(false);
      expect(q.approxEquals({ x: 0, y: 0, z: 0, w: 1 + 5e-7 })).toBe(true);
      expect(q.approxEquals({ x: 0, y: 0, z: 0, w: 1 + 5e-6 })).toBe(false);

      const neg = new Quat(0, 0, 0, -1);
      expect(q.approxEquals(neg)).toBe(false);
      expect(q.rotationEquals(neg)).toBe(true);
      expect(Quat.rotationEquals(q, neg)).toBe(true);

      expect(q.isIdentity()).toBe(true);
      expect(new Quat(1e-7, 0, 0, 1 - 1e-7).isIdentity(1e-6)).toBe(true);
      expect(new Quat(0, Number.NaN, 0, 1).isFinite()).toBe(false);
      expect(new Quat(1, 2, 3, 4).toString()).toBe("Quat(1, 2, 3, 4)");
    });
  });

  describe("static out-parameter methods and aliasing safety", () => {
    it("writes into provided out objects without mutating inputs", () => {
      const a = Quat.fromRotationX(0.5);
      const b = Quat.fromRotationY(0.8);
      const out = new Quat();

      expect(Quat.mul(a, b, out)).toBe(out);
      expect(out.approxEquals(a.clone().mul(b))).toBe(true);
      expect(a.approxEquals(Quat.fromRotationX(0.5))).toBe(true);
      expect(b.approxEquals(Quat.fromRotationY(0.8))).toBe(true);

      expect(Quat.conjugate(a, out)).toBe(out);
      expect(out.approxEquals(a.clone().conjugate())).toBe(true);

      expect(Quat.invert(a, out)).toBe(out);
      expect(out.approxEquals(a.clone().invert())).toBe(true);

      expect(Quat.slerp(a, b, 0.3, out)).toBe(out);
      expect(out.approxEquals(a.clone().slerp(b, 0.3))).toBe(true);

      expect(Quat.nlerp(a, b, 0.3, out)).toBe(out);
      expect(out.approxEquals(a.clone().nlerp(b, 0.3))).toBe(true);

      expect(Quat.rotateTowards(a, b, 0.2, out)).toBe(out);
      expect(out.approxEquals(a.clone().rotateTowards(b, 0.2))).toBe(true);

      const outM3 = new Mat3();
      expect(Quat.toMat3(a, outM3)).toBe(outM3);
      expect(outM3.approxEquals(a.toMat3())).toBe(true);

      const outM4 = new Mat4();
      expect(Quat.toMat4(a, outM4)).toBe(outM4);
      expect(outM4.approxEquals(a.toMat4())).toBe(true);

      const outV3 = new Vec3();
      expect(Quat.toEuler(a, "XYZ", outV3)).toBe(outV3);
      expect(outV3.approxEquals(a.toEuler("XYZ"))).toBe(true);

      const outV4 = new Vec4();
      expect(Quat.toVec4(a, outV4)).toBe(outV4);
      expect(outV4).toEqual({ x: a.x, y: a.y, z: a.z, w: a.w });
    });

    it("is safe when out aliases an input operand", () => {
      const a = Quat.fromRotationZ(Math.PI / 4);
      expect(Quat.mul(a, a, a)).toBe(a);
      expect(a.rotationEquals(Quat.fromRotationZ(Math.PI / 2))).toBe(true);

      const b = Quat.fromRotationY(0.6);
      const expected = Quat.slerp(a, b, 0.5);
      expect(Quat.slerp(a, b, 0.5, a)).toBe(a);
      expect(a.approxEquals(expected)).toBe(true);

      const v = new Vec3(1, 0, 0);
      const rot = Quat.fromRotationZ(Math.PI / 2);
      expect(Quat.transformVec3(rot, v, v)).toBe(v);
      expect(v.approxEquals(Vec3.UNIT_Y)).toBe(true);
    });
  });
});
