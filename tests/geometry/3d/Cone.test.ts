import { describe, expect, it } from "vitest";

import { Cone } from "../../../src/geometry/3d/Cone.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Cone", () => {
  it("constructs with defaults, constants, empty state, and buffer interop", () => {
    const c = new Cone();
    expect(c.equals(Cone.ZERO)).toBe(true);
    expect(c.isEmpty()).toBe(false);
    expect(Object.isFrozen(Cone.UNIT)).toBe(true);
    expect(Object.isFrozen(Cone.UNIT.apex)).toBe(true);
    expect(Object.isFrozen(Cone.UNIT.direction)).toBe(true);

    c.makeEmpty();
    expect(c.isEmpty()).toBe(true);
    expect(c.volume()).toBe(0);
    expect(c.surfaceArea()).toBe(0);
    expect(c.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
    expect(c.getBounds().isEmpty()).toBe(true);

    // 3-4-5 right cone: apex=(0,4,0), base at (0,0,0), radius=3, height=4, slant=5
    c.fromApexBaseCenter({ x: 0, y: 4, z: 0 }, { x: 0, y: 0, z: 0 }, 3);
    expect(c.direction).toEqual({ x: 0, y: -1, z: 0 });
    expect(c.height).toBe(4);
    expect(c.radius).toBe(3);
    expect(c.slantHeight()).toBe(5);
    expect(c.halfAngle()).toBeCloseTo(Math.atan2(3, 4));
    expect(c.baseArea()).toBeCloseTo(9 * Math.PI);
    expect(c.lateralArea()).toBeCloseTo(15 * Math.PI);
    expect(c.surfaceArea()).toBeCloseTo(24 * Math.PI);
    expect(c.volume()).toBeCloseTo(12 * Math.PI);
    expect(c.getBaseCenter()).toEqual({ x: 0, y: 0, z: 0 });
    expect(c.getCentroid()).toEqual({ x: 0, y: 1, z: 0 });

    const bounds = c.getBounds();
    expect(bounds.min).toEqual({ x: -3, y: 0, z: -3 });
    expect(bounds.max).toEqual({ x: 3, y: 4, z: 3 });

    const buf = new Float32Array(8);
    c.toArray(buf);
    expect(Cone.fromArray(buf).equals(c)).toBe(true);

    const fromAngle = Cone.fromHalfAngle(
      { x: 0, y: 0, z: 0 },
      { x: 0, y: 0, z: -2 },
      4,
      Math.PI / 4,
    );
    expect(fromAngle.direction).toEqual({ x: 0, y: 0, z: -1 });
    expect(fromAngle.radius).toBeCloseTo(4);
  });

  it("supports spatial queries and transforms", () => {
    // 3-4-5 cone: apex=(0,4,0), dir=(0,-1,0), h=4, r=3
    const c = new Cone({ x: 0, y: 4, z: 0 }, { x: 0, y: -1, z: 0 }, 4, 3);

    expect(c.signedDistanceToPoint({ x: 0, y: 4, z: 0 })).toBeCloseTo(0); // apex
    expect(c.signedDistanceToPoint({ x: 0, y: 7, z: 0 })).toBeCloseTo(3); // above apex
    expect(c.signedDistanceToPoint({ x: 0, y: -2, z: 0 })).toBeCloseTo(2); // below base center
    expect(c.signedDistanceToPoint({ x: 3, y: 0, z: 0 })).toBeCloseTo(0); // base rim
    expect(c.signedDistanceToPoint({ x: 0, y: 1, z: 0 })).toBeCloseTo(-1); // inside (dist to base=1, slant=1.8)
    expect(c.distanceToPoint({ x: 0, y: 1, z: 0 })).toBe(0);
    expect(c.distanceToPoint({ x: 0, y: 7, z: 0 })).toBeCloseTo(3);

    expect(c.clampPoint({ x: 0, y: 1, z: 0 })).toEqual({ x: 0, y: 1, z: 0 });
    expect(c.clampPoint({ x: 0, y: 7, z: 0 })).toEqual({ x: 0, y: 4, z: 0 });
    expect(c.clampPoint({ x: 0, y: -2, z: 0 })).toEqual({ x: 0, y: 0, z: 0 });

    const rotated = Cone.transformByTransform3D(
      c,
      new Transform3D({ x: 1, y: 0, z: 0 }, Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2), {
        x: 2,
        y: 2,
        z: 2,
      }),
    );
    expect(rotated.direction.x).toBeCloseTo(1);
    expect(rotated.direction.y).toBeCloseTo(0);
    expect(rotated.height).toBeCloseTo(8);
    expect(rotated.radius).toBeCloseTo(6);

    const moved = Cone.transformByMat4(c, Mat4.fromTranslation(2, 3, 4));
    expect(moved.apex).toEqual({ x: 2, y: 7, z: 4 });

    expect(c.isFinite()).toBe(true);
    expect(c.toString()).toContain("Cone(");
  });
});
