import { describe, expect, it } from "vitest";

import { Ray3D } from "../../../src/geometry/3d/Ray3D.js";
import { Mat4 } from "../../../src/linear/Mat4.js";
import { Quat } from "../../../src/linear/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Ray3D", () => {
  it("constructs with defaults, constants, fromPoints, and array/SoA interop", () => {
    const r = new Ray3D();
    expect(r.equals(Ray3D.FORWARD)).toBe(true);
    expect(Object.isFrozen(Ray3D.FORWARD)).toBe(true);
    expect(Object.isFrozen(Ray3D.UNIT_X)).toBe(true);
    expect(Object.isFrozen(Ray3D.UNIT_Y)).toBe(true);
    expect(Object.isFrozen(Ray3D.UNIT_Z)).toBe(true);

    r.fromPoints({ x: 0, y: 0, z: 0 }, { x: 0, y: 3, z: 4 });
    expect(r.direction.approxEquals({ x: 0, y: 0.6, z: 0.8 })).toBe(true);

    const buf = new Float32Array(6);
    r.toArray(buf);
    expect(Ray3D.fromArray(buf).approxEquals(r)).toBe(true);
  });

  it("supports normalize, recast, lookAt, translate, transform, at, closestPoint, and distance", () => {
    const r = new Ray3D({ x: 0, y: 0, z: 0 }, { x: 0, y: 3, z: 4 });
    r.normalize();
    expect(r.at(5).approxEquals({ x: 0, y: 3, z: 4 })).toBe(true);

    r.recast(5);
    expect(r.origin.approxEquals({ x: 0, y: 3, z: 4 })).toBe(true);

    r.set({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
    expect(r.closestPointToPoint({ x: 4, y: 3, z: 4 })).toEqual({ x: 4, y: 0, z: 0 });
    expect(r.closestPointToPoint({ x: -2, y: 3, z: 4 })).toEqual({ x: 0, y: 0, z: 0 });
    expect(r.distanceToPoint({ x: 4, y: 3, z: 4 })).toBe(5);

    const t = new Transform3D(
      { x: 1, y: 2, z: 3 },
      Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
      { x: 1, y: 1, z: 1 },
    );
    const tr = Ray3D.transformByTransform3D(Ray3D.UNIT_X, t);
    expect(tr.origin.approxEquals({ x: 1, y: 2, z: 3 })).toBe(true);
    expect(tr.direction.approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);

    const m = Mat4.fromTranslation(2, 3, 4);
    expect(Ray3D.transformByMat4(Ray3D.FORWARD, m).origin).toEqual({ x: 2, y: 3, z: 4 });
    expect(r.isFinite()).toBe(true);
    expect(r.toString()).toContain("Ray3D(");
  });

  it("constructs picking rays via fromScreen, fromScreenZO, and fromScreenReversedZO (including infinite far)", () => {
    const vp = { x: 10, y: 20, width: 800, height: 600 };
    const eye = { x: 0, y: 0, z: 10 };
    const view = Mat4.lookAt(eye, { x: 0, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
    const worldTarget = { x: 2, y: -1.5, z: -5 };

    // WebGL [-1, 1]
    const vpGL = Mat4.mul(Mat4.perspective(Math.PI / 3, 800 / 600, 1, 100), view);
    const invGL = Mat4.invert(vpGL);
    const scrGL = vpGL.project(worldTarget, vp);
    const rayGL = Ray3D.fromScreen(scrGL.x, scrGL.y, vp, invGL);
    expect(rayGL.origin.z).toBeCloseTo(9, 4); // eye.z - near
    expect(rayGL.direction.length()).toBeCloseTo(1, 6);
    expect(rayGL.distanceToPoint(worldTarget)).toBeCloseTo(0, 4);

    // WebGPU [0, 1]
    const vpZO = Mat4.mul(Mat4.perspectiveZO(Math.PI / 3, 800 / 600, 1, 100), view);
    const invZO = Mat4.invert(vpZO);
    const scrZO = vpZO.projectZO(worldTarget, vp);
    const rayZO = new Ray3D().fromScreenZO(scrZO.x, scrZO.y, vp, invZO);
    expect(rayZO.origin.approxEquals(rayGL.origin, 1e-4)).toBe(true);
    expect(rayZO.direction.approxEquals(rayGL.direction, 1e-4)).toBe(true);
    expect(rayZO.distanceToPoint(worldTarget)).toBeCloseTo(0, 4);

    // WebGPU Reversed-Z [1, 0] with far = Infinity
    const vpRev = Mat4.mul(
      Mat4.perspectiveReversedZO(Math.PI / 3, 800 / 600, 1, Number.POSITIVE_INFINITY),
      view,
    );
    const invRev = Mat4.invert(vpRev);
    const scrRev = vpRev.projectZO(worldTarget, vp);
    const rayRev = Ray3D.fromScreenReversedZO(scrRev.x, scrRev.y, vp, invRev);
    expect(rayRev.origin.approxEquals(rayGL.origin, 1e-4)).toBe(true);
    expect(rayRev.direction.approxEquals(rayGL.direction, 1e-4)).toBe(true);
    expect(rayRev.distanceToPoint(worldTarget)).toBeCloseTo(0, 4);

    // Orthographic picking ray at viewport center points straight along -Z
    const vpOrtho = Mat4.mul(Mat4.orthoZO(-10, 10, -10, 10, 1, 50), view);
    const rayOrtho = Ray3D.fromScreenZO(
      vp.x + vp.width / 2,
      vp.y + vp.height / 2,
      vp,
      Mat4.invert(vpOrtho),
    );
    expect(rayOrtho.origin.approxEquals({ x: 0, y: 0, z: 9 }, 1e-4)).toBe(true);
    expect(rayOrtho.direction.approxEquals({ x: 0, y: 0, z: -1 }, 1e-4)).toBe(true);
  });
});
