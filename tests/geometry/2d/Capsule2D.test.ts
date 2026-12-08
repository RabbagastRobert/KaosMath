import { describe, expect, it } from "vitest";

import { Capsule2D } from "../../../src/geometry/2d/Capsule2D.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";

describe("Capsule2D", () => {
  it("constructs with defaults, constants, empty state, and buffer interop", () => {
    const c = new Capsule2D();
    expect(c.equals(Capsule2D.ZERO)).toBe(true);
    expect(c.isEmpty()).toBe(false);
    expect(Object.isFrozen(Capsule2D.UNIT)).toBe(true);
    expect(Object.isFrozen(Capsule2D.UNIT.start)).toBe(true);
    expect(Object.isFrozen(Capsule2D.UNIT.end)).toBe(true);

    c.makeEmpty();
    expect(c.isEmpty()).toBe(true);
    expect(c.area()).toBe(0);
    expect(c.perimeter()).toBe(0);
    expect(c.segmentLength()).toBe(0);
    expect(c.totalLength()).toBe(0);
    expect(c.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
    expect(c.getBounds().isEmpty()).toBe(true);

    c.fromCenterHeight({ x: 1, y: 2 }, 10, 2);
    expect(c.start).toEqual({ x: 1, y: -1 });
    expect(c.end).toEqual({ x: 1, y: 5 });
    expect(c.radius).toBe(2);
    expect(c.segmentLength()).toBe(6);
    expect(c.totalLength()).toBe(10);
    expect(c.diameter()).toBe(4);
    expect(c.perimeter()).toBeCloseTo(12 + 4 * Math.PI);
    expect(c.area()).toBeCloseTo(24 + 4 * Math.PI);
    expect(c.getCenter()).toEqual({ x: 1, y: 2 });
    expect(c.getDirection()).toEqual({ x: 0, y: 1 });

    const bounds = c.getBounds();
    expect(bounds.min).toEqual({ x: -1, y: -3 });
    expect(bounds.max).toEqual({ x: 3, y: 7 });

    const buf = new Float32Array(5);
    c.toArray(buf);
    expect(Capsule2D.fromArray(buf).equals(c)).toBe(true);

    const sxs = [0];
    const sys = [0];
    const exs = [0];
    const eys = [0];
    const rs = [0];
    c.toSoA(sxs, sys, exs, eys, rs, 0);
    expect(Capsule2D.fromSoA(sxs, sys, exs, eys, rs, 0).equals(c)).toBe(true);
  });

  it("supports transforms, spatial queries, and helpers", () => {
    const c = Capsule2D.fromCenterAxis({ x: 0, y: 0 }, { x: 1, y: 0 }, 4, 1);
    expect(c.start).toEqual({ x: -2, y: 0 });
    expect(c.end).toEqual({ x: 2, y: 0 });

    expect(c.signedDistanceToPoint({ x: 0, y: 0 })).toBe(-1);
    expect(c.signedDistanceToPoint({ x: 0, y: 1 })).toBe(0);
    expect(c.signedDistanceToPoint({ x: 0, y: 4 })).toBe(3);
    expect(c.signedDistanceToPoint({ x: 5, y: 0 })).toBe(2);
    expect(c.distanceToPoint({ x: 1, y: 0.5 })).toBe(0);
    expect(c.distanceToPoint({ x: 5, y: 0 })).toBe(2);

    expect(c.closestPointOnSegment({ x: 5, y: 3 })).toEqual({ x: 2, y: 0 });
    expect(c.clampPoint({ x: 1, y: 0.5 })).toEqual({ x: 1, y: 0.5 });
    expect(c.clampPoint({ x: 5, y: 0 })).toEqual({ x: 3, y: 0 });
    expect(c.clampPoint({ x: 0, y: 4 })).toEqual({ x: 0, y: 1 });

    const rotated = Capsule2D.transformByTransform2D(
      c,
      new Transform2D({ x: 1, y: 2 }, Math.PI / 2, { x: 2, y: 2 }),
    );
    expect(rotated.start.x).toBeCloseTo(1);
    expect(rotated.start.y).toBeCloseTo(-2);
    expect(rotated.end.x).toBeCloseTo(1);
    expect(rotated.end.y).toBeCloseTo(6);
    expect(rotated.radius).toBeCloseTo(2);

    const matTransformed = Capsule2D.transformByMat3(c, Mat3.fromTranslation(3, 4));
    expect(matTransformed.start).toEqual({ x: 1, y: 4 });
    expect(matTransformed.end).toEqual({ x: 5, y: 4 });

    const lerped = Capsule2D.lerp(c, Capsule2D.ZERO, 0.5);
    expect(lerped.start).toEqual({ x: -1, y: 0 });
    expect(lerped.end).toEqual({ x: 1, y: 0 });
    expect(lerped.radius).toBe(0.5);

    expect(c.isFinite()).toBe(true);
    expect(c.toString()).toContain("Capsule2D(");
  });
});
