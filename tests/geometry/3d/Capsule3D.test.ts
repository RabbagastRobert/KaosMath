import { describe, expect, it } from "vitest";

import { Capsule3D } from "../../../src/geometry/3d/Capsule3D.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Capsule3D", () => {
  it("constructs with defaults, constants, empty state, and buffer interop", () => {
    const c = new Capsule3D();
    expect(c.equals(Capsule3D.ZERO)).toBe(true);
    expect(c.isEmpty()).toBe(false);
    expect(Object.isFrozen(Capsule3D.UNIT)).toBe(true);
    expect(Object.isFrozen(Capsule3D.UNIT.start)).toBe(true);
    expect(Object.isFrozen(Capsule3D.UNIT.end)).toBe(true);

    c.makeEmpty();
    expect(c.isEmpty()).toBe(true);
    expect(c.volume()).toBe(0);
    expect(c.surfaceArea()).toBe(0);
    expect(c.segmentLength()).toBe(0);
    expect(c.totalLength()).toBe(0);
    expect(c.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(Infinity);
    expect(c.getBounds().isEmpty()).toBe(true);

    c.fromCenterHeight({ x: 1, y: 2, z: 3 }, 10, 2);
    expect(c.start).toEqual({ x: 1, y: -1, z: 3 });
    expect(c.end).toEqual({ x: 1, y: 5, z: 3 });
    expect(c.radius).toBe(2);
    expect(c.segmentLength()).toBe(6);
    expect(c.totalLength()).toBe(10);
    expect(c.diameter()).toBe(4);
    expect(c.surfaceArea()).toBeCloseTo(2 * Math.PI * 2 * (6 + 4));
    expect(c.volume()).toBeCloseTo(Math.PI * 4 * 6 + (4 / 3) * Math.PI * 8);
    expect(c.getCenter()).toEqual({ x: 1, y: 2, z: 3 });
    expect(c.getDirection()).toEqual({ x: 0, y: 1, z: 0 });

    const bounds = c.getBounds();
    expect(bounds.min).toEqual({ x: -1, y: -3, z: 1 });
    expect(bounds.max).toEqual({ x: 3, y: 7, z: 5 });

    const buf = new Float32Array(7);
    c.toArray(buf);
    expect(Capsule3D.fromArray(buf).equals(c)).toBe(true);
  });

  it("supports transforms, spatial queries, and helpers", () => {
    const c = Capsule3D.fromCenterAxis({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, 4, 1);
    expect(c.start).toEqual({ x: -2, y: 0, z: 0 });
    expect(c.end).toEqual({ x: 2, y: 0, z: 0 });

    expect(c.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBe(-1);
    expect(c.signedDistanceToPoint({ x: 0, y: 1, z: 0 })).toBe(0);
    expect(c.signedDistanceToPoint({ x: 0, y: 0, z: 4 })).toBe(3);
    expect(c.signedDistanceToPoint({ x: 5, y: 0, z: 0 })).toBe(2);
    expect(c.distanceToPoint({ x: 1, y: 0.5, z: 0 })).toBe(0);
    expect(c.distanceToPoint({ x: 5, y: 0, z: 0 })).toBe(2);

    expect(c.closestPointOnSegment({ x: 5, y: 3, z: -2 })).toEqual({ x: 2, y: 0, z: 0 });
    expect(c.clampPoint({ x: 1, y: 0.5, z: 0 })).toEqual({ x: 1, y: 0.5, z: 0 });
    expect(c.clampPoint({ x: 5, y: 0, z: 0 })).toEqual({ x: 3, y: 0, z: 0 });

    const rotated = Capsule3D.transformByTransform3D(
      c,
      new Transform3D({ x: 1, y: 2, z: 3 }, Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2), {
        x: 2,
        y: 2,
        z: 2,
      }),
    );
    expect(rotated.start.x).toBeCloseTo(1);
    expect(rotated.start.y).toBeCloseTo(-2);
    expect(rotated.start.z).toBeCloseTo(3);
    expect(rotated.end.x).toBeCloseTo(1);
    expect(rotated.end.y).toBeCloseTo(6);
    expect(rotated.end.z).toBeCloseTo(3);
    expect(rotated.radius).toBeCloseTo(2);

    const matMoved = Capsule3D.transformByMat4(c, Mat4.fromTranslation(3, 4, 5));
    expect(matMoved.start).toEqual({ x: 1, y: 4, z: 5 });
    expect(matMoved.end).toEqual({ x: 5, y: 4, z: 5 });

    expect(c.isFinite()).toBe(true);
    expect(c.toString()).toContain("Capsule3D(");
  });
});
