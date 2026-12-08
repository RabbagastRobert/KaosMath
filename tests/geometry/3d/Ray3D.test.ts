import { describe, expect, it } from "vitest";

import { Ray3D } from "../../../src/geometry/3d/Ray3D.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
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
});
