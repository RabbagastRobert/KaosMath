import { describe, expect, it } from "vitest";

import { Triangle3D } from "../../../src/geometry/3d/Triangle3D.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Triangle3D", () => {
  it("constructs with defaults, constants, metrics, normal, plane, and barycoords", () => {
    const t = new Triangle3D();
    expect(t.equals(Triangle3D.ZERO)).toBe(true);
    expect(Object.isFrozen(Triangle3D.UNIT)).toBe(true);

    t.set({ x: 0, y: 0, z: 0 }, { x: 4, y: 0, z: 0 }, { x: 0, y: 3, z: 0 });
    expect(t.area()).toBe(6);
    expect(t.perimeter()).toBe(12);
    expect(t.getNormal().approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);
    expect(t.getMidpoint().approxEquals({ x: 4 / 3, y: 1, z: 0 })).toBe(true);

    const plane = t.getPlane();
    expect(plane.normal.approxEquals({ x: 0, y: 0, z: 1 })).toBe(true);
    expect(plane.constant).toBeCloseTo(0);

    expect(t.getBarycoord(t.getMidpoint()).approxEquals({ x: 1 / 3, y: 1 / 3, z: 1 / 3 })).toBe(
      true,
    );

    const buf = new Float32Array(9);
    t.toArray(buf);
    expect(Triangle3D.fromArray(buf).equals(t)).toBe(true);
  });

  it("supports closestPointToPoint, distanceToPoint, and transformations", () => {
    const t = new Triangle3D({ x: 0, y: 0, z: 0 }, { x: 4, y: 0, z: 0 }, { x: 0, y: 4, z: 0 });
    // Above interior
    expect(t.closestPointToPoint({ x: 1, y: 1, z: 5 }).approxEquals({ x: 1, y: 1, z: 0 })).toBe(
      true,
    );
    expect(t.distanceToPoint({ x: 1, y: 1, z: 5 })).toBeCloseTo(5);
    // Outside vertex A
    expect(t.closestPointToPoint({ x: -1, y: -1, z: 2 })).toEqual({ x: 0, y: 0, z: 0 });
    // Outside edge AB
    expect(t.closestPointToPoint({ x: 2, y: -3, z: 0 })).toEqual({ x: 2, y: 0, z: 0 });
    // Outside edge BC
    expect(t.closestPointToPoint({ x: 3, y: 3, z: 0 }).approxEquals({ x: 2, y: 2, z: 0 })).toBe(
      true,
    );

    t.flip();
    expect(t.getNormal().approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);

    const tr = new Transform3D({ x: 1, y: 2, z: 3 }, Quat.IDENTITY, { x: 2, y: 2, z: 2 });
    const moved = Triangle3D.transformByTransform3D(Triangle3D.UNIT, tr);
    expect(moved.area()).toBeCloseTo(2);

    const m = Mat4.fromTranslation(5, 6, 7);
    expect(Triangle3D.transformByMat4(Triangle3D.UNIT, m).a).toEqual({ x: 5, y: 6, z: 7 });
    expect(t.isFinite()).toBe(true);
    expect(t.toString()).toContain("Triangle3D(");
  });
});
