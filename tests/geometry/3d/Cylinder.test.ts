import { describe, expect, it } from "vitest";

import { Cylinder } from "../../../src/geometry/3d/Cylinder.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Cylinder", () => {
  it("constructs with defaults, constants, empty state, and buffer interop", () => {
    const c = new Cylinder();
    expect(c.equals(Cylinder.ZERO)).toBe(true);
    expect(c.isEmpty()).toBe(false);
    expect(Object.isFrozen(Cylinder.UNIT)).toBe(true);
    expect(Object.isFrozen(Cylinder.UNIT.center)).toBe(true);

    c.makeEmpty();
    expect(c.isEmpty()).toBe(true);
    expect(c.volume()).toBe(0);
    expect(c.surfaceArea()).toBe(0);
    expect(c.lateralArea()).toBe(0);

    c.set({ x: 1, y: 2, z: 3 }, 4, 10);
    expect(c.diameter()).toBe(8);
    expect(c.halfHeight()).toBe(5);
    expect(c.minY()).toBe(-3);
    expect(c.maxY()).toBe(7);
    expect(c.getTopCenter()).toEqual({ x: 1, y: 7, z: 3 });
    expect(c.getBottomCenter()).toEqual({ x: 1, y: -3, z: 3 });
    expect(c.lateralArea()).toBeCloseTo(2 * Math.PI * 4 * 10);
    expect(c.surfaceArea()).toBeCloseTo(2 * Math.PI * 4 * 14);
    expect(c.volume()).toBeCloseTo(Math.PI * 16 * 10);

    const buf = new Float32Array(5);
    c.toArray(buf);
    expect(Cylinder.fromArray(buf).equals(c)).toBe(true);
  });

  it("supports bounding operations, transforms, and spatial queries", () => {
    const c = new Cylinder().makeEmpty();
    c.expandByPoint({ x: 0, y: 0, z: 0 });
    c.expandByPoint({ x: 4, y: 6, z: 0 });
    expect(c.center).toEqual({ x: 2, y: 3, z: 0 });
    expect(c.radius).toBe(2);
    expect(c.height).toBe(6);

    const u = Cylinder.union(
      new Cylinder({ x: 0, y: 0, z: 0 }, 1, 2),
      new Cylinder({ x: 4, y: 2, z: 0 }, 1, 2),
    );
    expect(u.center).toEqual({ x: 2, y: 1, z: 0 });
    expect(u.radius).toBe(3);
    expect(u.height).toBe(4);

    // Spatial queries on unit-like cylinder: center=(0,0,0), r=2, h=4 (y in [-2, 2])
    const cyl = new Cylinder({ x: 0, y: 0, z: 0 }, 2, 4);
    expect(cyl.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(-2);
    expect(cyl.signedDistanceToPoint({ x: 2, y: 0, z: 0 })).toBe(0);
    expect(cyl.signedDistanceToPoint({ x: 5, y: 0, z: 0 })).toBe(3);
    expect(cyl.signedDistanceToPoint({ x: 0, y: 5, z: 0 })).toBe(3);
    expect(cyl.signedDistanceToPoint({ x: 5, y: 6, z: 0 })).toBe(5); // dr=3, dy=4 -> 5
    expect(cyl.distanceToPoint({ x: 0, y: 0, z: 0 })).toBe(0);
    expect(cyl.distanceToPoint({ x: 5, y: 6, z: 0 })).toBe(5);
    expect(cyl.clampPoint({ x: 1, y: 1, z: 0 })).toEqual({ x: 1, y: 1, z: 0 });
    expect(cyl.clampPoint({ x: 4, y: 5, z: 0 })).toEqual({ x: 2, y: 2, z: 0 });

    // Transform3D: 90 deg rotation around X lays cylinder flat -> height = 2*r = 4, radius = r + h/2 = 4
    const t = new Transform3D(
      { x: 0, y: 0, z: 0 },
      Quat.fromAxisAngle({ x: 1, y: 0, z: 0 }, Math.PI / 2),
      { x: 1, y: 1, z: 1 },
    );
    const rotated = Cylinder.transformByTransform3D(cyl, t);
    expect(rotated.height).toBeCloseTo(4);
    expect(rotated.radius).toBeCloseTo(4);

    const scaled = Cylinder.transformByMat4(cyl, Mat4.fromScaling(2, 3, 2));
    expect(scaled.radius).toBeCloseTo(4);
    expect(scaled.height).toBeCloseTo(12);

    expect(cyl.isFinite()).toBe(true);
    expect(cyl.toString()).toContain("Cylinder(");
  });
});
