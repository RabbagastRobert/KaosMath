import { describe, expect, it } from "vitest";

import { Plane } from "../../../src/geometry/3d/Plane.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Plane", () => {
  it("constructs with defaults, constants, coplanar constructors, and buffer interop", () => {
    const p = new Plane();
    expect(p.equals(Plane.XZ)).toBe(true);
    expect(Object.isFrozen(Plane.XY)).toBe(true);
    expect(Object.isFrozen(Plane.XZ)).toBe(true);
    expect(Object.isFrozen(Plane.YZ)).toBe(true);

    p.fromNormalAndCoplanarPoint({ x: 0, y: 1, z: 0 }, { x: 5, y: 3, z: -2 });
    expect(p.normal).toEqual({ x: 0, y: 1, z: 0 });
    expect(p.constant).toBe(-3);

    const p2 = Plane.fromCoplanarPoints(
      { x: 0, y: 2, z: 0 },
      { x: 0, y: 2, z: 1 },
      { x: 1, y: 2, z: 0 },
    );
    expect(p2.normal.approxEquals({ x: 0, y: 1, z: 0 })).toBe(true);
    expect(p2.constant).toBeCloseTo(-2);

    const buf = new Float32Array(4);
    p2.toArray(buf);
    expect(Plane.fromArray(buf).approxEquals(p2)).toBe(true);
  });

  it("supports normalize, negate, translate, distanceToPoint, projectPoint, coplanarPoint, and transforms", () => {
    const p = new Plane({ x: 0, y: 2, z: 0 }, -6);
    p.normalize();
    expect(p.normal).toEqual({ x: 0, y: 1, z: 0 });
    expect(p.constant).toBe(-3);

    expect(p.distanceToPoint({ x: 10, y: 5, z: -4 })).toBe(2);
    expect(p.distanceToPoint({ x: 0, y: 1, z: 0 })).toBe(2);
    expect(p.signedDistanceToPoint({ x: 10, y: 5, z: -4 })).toBe(2);
    expect(p.signedDistanceToPoint({ x: 0, y: 1, z: 0 })).toBe(-2);
    expect(p.projectPoint({ x: 10, y: 5, z: -4 })).toEqual({ x: 10, y: 3, z: -4 });
    expect(p.coplanarPoint()).toEqual({ x: 0, y: 3, z: 0 });

    p.translate({ x: 0, y: 2, z: 0 });
    expect(p.constant).toBe(-5);

    p.negate();
    expect(p.normal).toEqual({ x: -0, y: -1, z: -0 });
    expect(p.constant).toBe(5);

    // Transform3D: rotate XZ ground plane by 90 deg around Z -> normal becomes (-1, 0, 0), shift by (4, 0, 0)
    const t = new Transform3D(
      { x: 4, y: 0, z: 0 },
      Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2),
      { x: 1, y: 1, z: 1 },
    );
    const tp = Plane.transformByTransform3D(Plane.XZ, t);
    expect(tp.normal.approxEquals({ x: -1, y: 0, z: 0 })).toBe(true);
    expect(tp.constant).toBeCloseTo(4);

    // Reflection matrix via Mat4
    const refl = Mat4.fromScaling(-1, 1, 1);
    const planeX1 = new Plane({ x: 1, y: 0, z: 0 }, -1); // x = 1, positive side x > 1
    const reflPlane = Plane.transformByMat4(planeX1, refl);
    expect(reflPlane.normal.approxEquals({ x: -1, y: 0, z: 0 })).toBe(true);
    expect(reflPlane.constant).toBeCloseTo(-1); // x = -1, positive side x < -1
    expect(reflPlane.distanceToPoint({ x: -2, y: 0, z: 0 })).toBeGreaterThan(0);

    expect(p.isFinite()).toBe(true);
    expect(p.toString()).toContain("Plane(");
  });
});
