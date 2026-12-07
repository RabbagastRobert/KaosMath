import { describe, expect, it } from "vitest";

import { Mat4 } from "../../src/matrix/Mat4.js";
import { Quat } from "../../src/transform/Quat.js";
import { Transform3D } from "../../src/transform/Transform3D.js";
import { Vec3 } from "../../src/vector/Vec3.js";

describe("Transform3D", () => {
  describe("construction and constants", () => {
    it("defaults to the identity transform", () => {
      const t = new Transform3D();
      expect(t.position).toEqual({ x: 0, y: 0, z: 0 });
      expect(t.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(t.scale).toEqual({ x: 1, y: 1, z: 1 });
      expect(t.isIdentity()).toBe(true);
    });

    it("initializes with cloned position, rotation, and scale", () => {
      const pos = new Vec3(1, 2, 3);
      const rot = Quat.fromRotationY(Math.PI / 2);
      const scl = new Vec3(2, 3, 4);
      const t = new Transform3D(pos, rot, scl);

      expect(t.position).toEqual({ x: 1, y: 2, z: 3 });
      expect(t.rotation.approxEquals(rot)).toBe(true);
      expect(t.scale).toEqual({ x: 2, y: 3, z: 4 });

      pos.set(99, 99, 99);
      rot.identity();
      scl.set(99, 99, 99);
      expect(t.position).toEqual({ x: 1, y: 2, z: 3 });
      expect(t.rotation.rotationEquals(Quat.fromRotationY(Math.PI / 2))).toBe(true);
      expect(t.scale).toEqual({ x: 2, y: 3, z: 4 });
    });

    it("provides a deeply frozen IDENTITY constant", () => {
      expect(Transform3D.IDENTITY.position).toEqual({ x: 0, y: 0, z: 0 });
      expect(Transform3D.IDENTITY.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(Transform3D.IDENTITY.scale).toEqual({ x: 1, y: 1, z: 1 });
      expect(Object.isFrozen(Transform3D.IDENTITY)).toBe(true);
      expect(Object.isFrozen(Transform3D.IDENTITY.position)).toBe(true);
      expect(Object.isFrozen(Transform3D.IDENTITY.rotation)).toBe(true);
      expect(Object.isFrozen(Transform3D.IDENTITY.scale)).toBe(true);
    });
  });

  describe("assignment, cloning, and buffer interop", () => {
    it("supports setters, identity, copy, and clone", () => {
      const q = Quat.fromRotationX(0.5);
      const t = new Transform3D();

      expect(t.set({ x: 1, y: 2, z: 3 }, q, { x: 4, y: 5, z: 6 })).toBe(t);
      expect(t.position).toEqual({ x: 1, y: 2, z: 3 });
      expect(t.rotation.approxEquals(q)).toBe(true);
      expect(t.scale).toEqual({ x: 4, y: 5, z: 6 });

      expect(t.setPosition(7, 8, 9)).toBe(t);
      expect(t.position).toEqual({ x: 7, y: 8, z: 9 });

      expect(t.setPositionVec({ x: 10, y: 11, z: 12 })).toBe(t);
      expect(t.position).toEqual({ x: 10, y: 11, z: 12 });

      expect(t.setRotation(0, 0, 0, 1)).toBe(t);
      expect(t.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });

      expect(t.setRotationQuat(q)).toBe(t);
      expect(t.rotation.approxEquals(q)).toBe(true);

      expect(t.setRotationEuler(0.3, 0.4, 0.5, "YXZ")).toBe(t);
      expect(t.rotation.approxEquals(Quat.fromEuler(0.3, 0.4, 0.5, "YXZ"))).toBe(true);

      expect(t.setRotationAxisAngle(Vec3.UNIT_Y, 1.1)).toBe(t);
      expect(t.rotation.approxEquals(Quat.fromAxisAngle(Vec3.UNIT_Y, 1.1))).toBe(true);

      expect(t.setScale(2, 3, 4)).toBe(t);
      expect(t.scale).toEqual({ x: 2, y: 3, z: 4 });

      expect(t.setScaleScalar(5)).toBe(t);
      expect(t.scale).toEqual({ x: 5, y: 5, z: 5 });

      expect(t.setScaleVec({ x: 6, y: 7, z: 8 })).toBe(t);
      expect(t.scale).toEqual({ x: 6, y: 7, z: 8 });

      const c = t.clone();
      expect(c).not.toBe(t);
      expect(c.position).not.toBe(t.position);
      expect(c.rotation).not.toBe(t.rotation);
      expect(c.scale).not.toBe(t.scale);
      expect(c.equals(t)).toBe(true);

      expect(t.identity()).toBe(t);
      expect(t.isIdentity()).toBe(true);

      expect(t.copy(c)).toBe(t);
      expect(t.equals(c)).toBe(true);
    });

    it("reads and writes interleaved arrays/TypedArrays and SoA buffers", () => {
      const buf = new Float32Array([0, 1, 2, 3, 0, 0, 0, 1, 4, 5, 6, 0]);
      const t = new Transform3D();

      expect(t.fromArray(buf, 1)).toBe(t);
      expect(t.position).toEqual({ x: 1, y: 2, z: 3 });
      expect(t.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(t.scale).toEqual({ x: 4, y: 5, z: 6 });

      t.set({ x: 10, y: 20, z: 30 }, { x: 0.1, y: 0.2, z: 0.3, w: 0.9 }, { x: 2, y: 3, z: 4 });
      expect(t.toArray()).toEqual([10, 20, 30, 0.1, 0.2, 0.3, 0.9, 2, 3, 4]);
      expect(t.toArray(buf, 2)).toBe(buf);
      expect(Array.from(buf.slice(2, 12)).map((v) => Math.round(v * 10) / 10)).toEqual([
        10, 20, 30, 0.1, 0.2, 0.3, 0.9, 2, 3, 4,
      ]);

      const fromStatic = Transform3D.fromArray(buf, 2);
      expect(fromStatic.approxEquals(t, 1e-5)).toBe(true);

      const pxs = new Float32Array([0, 1]);
      const pys = new Float32Array([0, 2]);
      const pzs = new Float32Array([0, 3]);
      const qxs = new Float32Array([0, 0]);
      const qys = new Float32Array([0, 0]);
      const qzs = new Float32Array([0, 0]);
      const qws = new Float32Array([0, 1]);
      const sxs = new Float32Array([0, 4]);
      const sys = new Float32Array([0, 5]);
      const szs = new Float32Array([0, 6]);

      expect(t.fromSoA(pxs, pys, pzs, qxs, qys, qzs, qws, sxs, sys, szs, 1)).toBe(t);
      expect(t.position).toEqual({ x: 1, y: 2, z: 3 });
      expect(t.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
      expect(t.scale).toEqual({ x: 4, y: 5, z: 6 });

      t.set({ x: 7, y: 8, z: 9 }, { x: 0, y: 0, z: 0, w: 1 }, { x: 2, y: 2, z: 2 });
      expect(t.toSoA(pxs, pys, pzs, qxs, qys, qzs, qws, sxs, sys, szs, 0)).toBe(t);
      expect(
        Transform3D.fromSoA(pxs, pys, pzs, qxs, qys, qzs, qws, sxs, sys, szs, 0).equals(t),
      ).toBe(true);
    });
  });

  describe("transform mutations, composition, and inversion", () => {
    it("supports translate, translateLocal, rotate variants, scaleBy, and lookAt", () => {
      const t = new Transform3D();

      expect(t.translate({ x: 1, y: 2, z: 3 })).toBe(t);
      expect(t.position).toEqual({ x: 1, y: 2, z: 3 });

      expect(t.rotateY(Math.PI / 2)).toBe(t);
      // Local forward (-Z) rotated +90 deg around Y points along -X
      expect(t.translateLocal(Vec3.FORWARD)).toBe(t);
      expect(t.position.approxEquals({ x: 0, y: 2, z: 3 })).toBe(true);

      const qx = Quat.fromRotationX(0.4);
      const qz = Quat.fromRotationZ(0.3);
      expect(t.rotate(qx)).toBe(t);
      expect(t.rotateWorld(qz)).toBe(t);
      expect(
        t.rotation.rotationEquals(Quat.mul(qz, Quat.mul(Quat.fromRotationY(Math.PI / 2), qx))),
      ).toBe(true);

      const axisT = new Transform3D();
      expect(axisT.rotateX(0.2).rotateY(0.3).rotateZ(0.4)).toBe(axisT);
      expect(axisT.rotation.approxEquals(new Quat().rotateX(0.2).rotateY(0.3).rotateZ(0.4))).toBe(
        true,
      );

      const axisAngleT = new Transform3D();
      expect(axisAngleT.rotateAxisAngle(new Vec3(1, 2, 3), 0.7)).toBe(axisAngleT);
      expect(axisAngleT.rotation.approxEquals(Quat.fromAxisAngle(new Vec3(1, 2, 3), 0.7))).toBe(
        true,
      );
      // Zero axis is a no-op
      expect(axisAngleT.rotateAxisAngle(Vec3.ZERO, 1.5)).toBe(axisAngleT);
      expect(axisAngleT.rotation.approxEquals(Quat.fromAxisAngle(new Vec3(1, 2, 3), 0.7))).toBe(
        true,
      );

      expect(t.scaleBy({ x: 2, y: 3, z: 4 })).toBe(t);
      expect(t.scale).toEqual({ x: 2, y: 3, z: 4 });
      expect(t.scaleByScalar(0.5)).toBe(t);
      expect(t.scale).toEqual({ x: 1, y: 1.5, z: 2 });

      // lookAt orients local forward (-Z) toward target
      const cam = new Transform3D({ x: 0, y: 0, z: 5 });
      expect(cam.lookAt({ x: 5, y: 0, z: 5 })).toBe(cam);
      expect(cam.forward().approxEquals(Vec3.RIGHT)).toBe(true);

      // Coinciding target leaves rotation unchanged
      const prevRot = cam.rotation.clone();
      expect(cam.lookAt({ x: 0, y: 0, z: 5 })).toBe(cam);
      expect(cam.rotation.equals(prevRot)).toBe(true);
    });

    it("composes with mul and premul matching Mat4.mul for uniform parent scale", () => {
      const parent = new Transform3D({ x: 10, y: -5, z: 3 }, Quat.fromEuler(0.3, 0.7, -0.2), {
        x: 2,
        y: 2,
        z: 2,
      });
      const child = new Transform3D({ x: 3, y: 4, z: -2 }, Quat.fromEuler(-0.4, 0.5, 0.8), {
        x: 1.5,
        y: 0.5,
        z: 2.5,
      });

      const expectedMat = Mat4.mul(parent.toMat4(), child.toMat4());
      const composed = parent.clone().mul(child);
      expect(composed.toMat4().approxEquals(expectedMat)).toBe(true);

      const premulled = child.clone().premul(parent);
      expect(premulled.approxEquals(composed)).toBe(true);

      const staticMul = Transform3D.mul(parent, child);
      expect(staticMul.approxEquals(composed)).toBe(true);

      // Self-multiplication
      const self = new Transform3D({ x: 2, y: 1, z: -1 }, Quat.fromRotationY(Math.PI / 2), {
        x: 2,
        y: 2,
        z: 2,
      });
      const selfExpected = Transform3D.mul(self, self);
      expect(self.mul(self)).toBe(self);
      expect(self.approxEquals(selfExpected)).toBe(true);

      const selfPre = new Transform3D({ x: 2, y: 1, z: -1 }, Quat.fromRotationY(Math.PI / 2), {
        x: 2,
        y: 2,
        z: 2,
      });
      expect(selfPre.premul(selfPre)).toBe(selfPre);
      expect(selfPre.approxEquals(selfExpected)).toBe(true);
    });

    it("inverts uniform-scale transforms accurately and handles zero scale safely", () => {
      const t = new Transform3D({ x: 5, y: -3, z: 7 }, Quat.fromEuler(0.6, -0.9, 0.4), {
        x: 2,
        y: 2,
        z: 2,
      });
      const inv = Transform3D.invert(t);

      expect(Transform3D.mul(t, inv).isIdentity(1e-6)).toBe(true);
      expect(Transform3D.mul(inv, t).isIdentity(1e-6)).toBe(true);
      expect(inv.toMat4().approxEquals(t.toMat4().invert())).toBe(true);

      // Safe zero scale
      const zeroScale = new Transform3D({ x: 4, y: 5, z: 6 }, Quat.fromRotationZ(0.5), {
        x: 0,
        y: 2,
        z: 0,
      });
      zeroScale.invert();
      expect(zeroScale.isFinite()).toBe(true);
      expect(zeroScale.scale.x).toBe(0);
      expect(zeroScale.scale.y).toBeCloseTo(0.5);
      expect(zeroScale.scale.z).toBe(0);
    });

    it("interpolates with lerp (slerp) and nlerp", () => {
      const a = new Transform3D({ x: 0, y: 10, z: -5 }, Quat.fromRotationY(0), {
        x: 1,
        y: 2,
        z: 3,
      });
      const b = new Transform3D({ x: 10, y: 20, z: 5 }, Quat.fromRotationY(Math.PI / 2), {
        x: 3,
        y: 6,
        z: 9,
      });

      const mid = Transform3D.lerp(a, b, 0.5);
      expect(mid.position.approxEquals({ x: 5, y: 15, z: 0 })).toBe(true);
      expect(mid.rotation.rotationEquals(Quat.fromRotationY(Math.PI / 4))).toBe(true);
      expect(mid.scale.approxEquals({ x: 2, y: 4, z: 6 })).toBe(true);

      const midN = Transform3D.nlerp(a, b, 0.5);
      expect(midN.position.approxEquals({ x: 5, y: 15, z: 0 })).toBe(true);
      expect(midN.rotation.rotationEquals(Quat.fromRotationY(Math.PI / 4))).toBe(true);
      expect(midN.scale.approxEquals({ x: 2, y: 4, z: 6 })).toBe(true);
    });
  });

  describe("matrix conversions", () => {
    it("converts to Mat4 matching T * R * S and round-trips via fromMat4", () => {
      const original = new Transform3D({ x: 7, y: -2, z: 4 }, Quat.fromEuler(0.4, -0.7, 0.9), {
        x: 3,
        y: 0.5,
        z: 2,
      });

      const expectedMat4 = Mat4.fromTranslation(7, -2, 4)
        .mul(original.rotation.toMat4())
        .scaleBy({ x: 3, y: 0.5, z: 2 });

      expect(original.toMat4().approxEquals(expectedMat4)).toBe(true);
      expect(Transform3D.toMat4(original).approxEquals(expectedMat4)).toBe(true);

      const decomposed = Transform3D.fromMat4(original.toMat4());
      expect(decomposed.approxEquals(original)).toBe(true);

      // Reflected transform (negative scale.x)
      const reflected = new Transform3D({ x: 3, y: -1, z: 2 }, Quat.fromEuler(0.3, 0.5, -0.4), {
        x: -2,
        y: 3,
        z: 1.5,
      });
      const decomposedReflected = Transform3D.fromMat4(reflected.toMat4());
      expect(decomposedReflected.approxEquals(reflected)).toBe(true);
      expect(decomposedReflected.toMat4().approxEquals(reflected.toMat4())).toBe(true);

      // Zero scale safely resets rotation to identity
      const zeroScale = new Transform3D({ x: 1, y: 2, z: 3 }, Quat.fromRotationX(0.5), {
        x: 0,
        y: 2,
        z: 3,
      });
      const decomposedZero = Transform3D.fromMat4(zeroScale.toMat4());
      expect(decomposedZero.position).toEqual({ x: 1, y: 2, z: 3 });
      expect(decomposedZero.rotation.isIdentity()).toBe(true);
      expect(decomposedZero.scale).toEqual({ x: 0, y: 2, z: 3 });
    });
  });

  describe("point, vector, direction transforms and basis axes", () => {
    it("transforms points, vectors, and directions matching Mat4 and handles aliasing", () => {
      const t = new Transform3D({ x: 10, y: -4, z: 7 }, Quat.fromEuler(0.5, -0.8, 0.3), {
        x: 2,
        y: 3,
        z: 0.5,
      });
      const m = t.toMat4();
      const p = new Vec3(3, -5, 2);

      const tp = t.transformPoint(p);
      expect(tp.approxEquals(m.transformPoint(p))).toBe(true);
      expect(Transform3D.transformPoint(t, p).approxEquals(tp)).toBe(true);

      // Exact round-trip even with non-uniform scale
      expect(t.inverseTransformPoint(tp).approxEquals(p)).toBe(true);
      expect(Transform3D.inverseTransformPoint(t, tp).approxEquals(p)).toBe(true);

      // Vector (scale + rotation, no translation)
      const tv = t.transformVector(p);
      expect(tv.approxEquals(m.transformDirection(p))).toBe(true);
      expect(Transform3D.transformVector(t, p).approxEquals(tv)).toBe(true);
      expect(t.inverseTransformVector(tv).approxEquals(p)).toBe(true);
      expect(Transform3D.inverseTransformVector(t, tv).approxEquals(p)).toBe(true);

      // Direction (rotation only)
      const dir = new Vec3(1, 0, 0);
      const td = t.transformDirection(dir);
      expect(td.approxEquals(t.rotation.transformVec3(dir))).toBe(true);
      expect(Transform3D.transformDirection(t, dir).approxEquals(td)).toBe(true);
      expect(t.inverseTransformDirection(td).approxEquals(dir)).toBe(true);
      expect(Transform3D.inverseTransformDirection(t, td).approxEquals(dir)).toBe(true);

      // Aliasing: out === v
      const aliased = p.clone();
      expect(t.transformPoint(aliased, aliased)).toBe(aliased);
      expect(aliased.approxEquals(tp)).toBe(true);
      expect(t.inverseTransformPoint(aliased, aliased)).toBe(aliased);
      expect(aliased.approxEquals(p)).toBe(true);

      // Safe zero scale on inverse transforms
      const zeroScale = new Transform3D({ x: 1, y: 2, z: 3 }, Quat.IDENTITY, { x: 0, y: 0, z: 0 });
      expect(zeroScale.inverseTransformPoint({ x: 5, y: 6, z: 7 })).toEqual({ x: 0, y: 0, z: 0 });
      expect(zeroScale.inverseTransformVector({ x: 5, y: 6, z: 7 })).toEqual({ x: 0, y: 0, z: 0 });
    });

    it("computes unit local basis axes right, left, up, down, forward, and back", () => {
      const t = new Transform3D({ x: 10, y: 20, z: 30 }, Quat.fromRotationY(Math.PI / 2), {
        x: 5,
        y: 5,
        z: 5,
      });

      // +90 deg around Y (right-handed): +X -> -Z, +Y -> +Y, -Z -> -X, +Z -> +X
      expect(t.right().approxEquals(Vec3.FORWARD)).toBe(true);
      expect(t.left().approxEquals(Vec3.BACK)).toBe(true);
      expect(t.up().approxEquals(Vec3.UP)).toBe(true);
      expect(t.down().approxEquals(Vec3.DOWN)).toBe(true);
      expect(t.forward().approxEquals(Vec3.LEFT)).toBe(true);
      expect(t.back().approxEquals(Vec3.RIGHT)).toBe(true);
    });
  });

  describe("comparisons, diagnostics, and static constructors", () => {
    it("supports equals, approxEquals (including quaternion double-cover), isIdentity, isFinite, and toString", () => {
      const a = new Transform3D({ x: 1, y: 2, z: 3 }, Quat.fromRotationY(0.5), {
        x: 2,
        y: 3,
        z: 4,
      });
      const b = a.clone();
      const negatedQuat = a.clone();
      negatedQuat.rotation.negate();

      expect(a.equals(b)).toBe(true);
      expect(Transform3D.equals(a, b)).toBe(true);
      expect(a.equals(negatedQuat)).toBe(false);
      expect(a.approxEquals(negatedQuat)).toBe(true);
      expect(Transform3D.approxEquals(a, negatedQuat)).toBe(true);

      const negIdentity = new Transform3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0, w: -1 });
      expect(negIdentity.isIdentity()).toBe(true);
      expect(a.isIdentity()).toBe(false);

      expect(a.isFinite()).toBe(true);
      expect(new Transform3D({ x: Number.NaN, y: 0, z: 0 }).isFinite()).toBe(false);
      expect(
        new Transform3D(
          { x: 0, y: 0, z: 0 },
          { x: 0, y: 0, z: 0, w: Number.POSITIVE_INFINITY },
        ).isFinite(),
      ).toBe(false);

      const id = new Transform3D();
      expect(id.toString()).toBe(
        "Transform3D(position=(0, 0, 0), rotation=(0, 0, 0, 1), scale=(1, 1, 1))",
      );
    });

    it("provides static factory helpers", () => {
      const src = new Transform3D({ x: 1, y: 2, z: 3 }, Quat.fromRotationX(0.4), {
        x: 2,
        y: 3,
        z: 4,
      });
      expect(Transform3D.from(src).equals(src)).toBe(true);
      expect(Transform3D.fromPosition(3, 4, 5).position).toEqual({ x: 3, y: 4, z: 5 });
      expect(Transform3D.fromPositionVec({ x: 5, y: 6, z: 7 }).position).toEqual({
        x: 5,
        y: 6,
        z: 7,
      });
      expect(
        Transform3D.fromRotation(Quat.fromRotationZ(0.6)).rotation.approxEquals(
          Quat.fromRotationZ(0.6),
        ),
      ).toBe(true);
      expect(
        Transform3D.fromEuler(0.1, 0.2, 0.3, "YXZ").rotation.approxEquals(
          Quat.fromEuler(0.1, 0.2, 0.3, "YXZ"),
        ),
      ).toBe(true);
      expect(
        Transform3D.fromAxisAngle(Vec3.UNIT_Z, 0.8).rotation.approxEquals(
          Quat.fromAxisAngle(Vec3.UNIT_Z, 0.8),
        ),
      ).toBe(true);
      expect(Transform3D.fromScale(2, 3, 4).scale).toEqual({ x: 2, y: 3, z: 4 });
      expect(Transform3D.fromScaleVec({ x: 4, y: 5, z: 6 }).scale).toEqual({ x: 4, y: 5, z: 6 });
    });
  });
});
