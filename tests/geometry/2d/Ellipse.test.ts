import { describe, expect, it } from "vitest";

import { Circle } from "../../../src/geometry/2d/Circle.js";
import { Ellipse } from "../../../src/geometry/2d/Ellipse.js";
import { AABB2D } from "../../../src/geometry/2d/AABB2D.js";
import { Mat3 } from "../../../src/linear/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";

describe("Ellipse", () => {
  it("constructs with defaults, constants, empty state, and buffer interop", () => {
    const e = new Ellipse();
    expect(e.equals(Ellipse.ZERO)).toBe(true);
    expect(e.isEmpty()).toBe(false);
    expect(Object.isFrozen(Ellipse.UNIT)).toBe(true);
    expect(Object.isFrozen(Ellipse.UNIT.center)).toBe(true);

    e.makeEmpty();
    expect(e.isEmpty()).toBe(true);
    expect(e.area()).toBe(0);
    expect(e.circumference()).toBe(0);
    expect(e.eccentricity()).toBe(0);
    expect(e.signedDistanceToPoint({ x: 0, y: 0 })).toBe(Infinity);
    expect(e.getBounds().isEmpty()).toBe(true);

    e.set({ x: 1, y: 2 }, 5, 3, 0);
    expect(e.majorRadius()).toBe(5);
    expect(e.minorRadius()).toBe(3);
    expect(e.area()).toBeCloseTo(Math.PI * 15);
    expect(e.eccentricity()).toBeCloseTo(0.8);
    expect(e.circumference()).toBeCloseTo(25.52699886, 5);

    const [f1, f2] = e.getFoci();
    expect(f1.x).toBeCloseTo(-3);
    expect(f1.y).toBeCloseTo(2);
    expect(f2.x).toBeCloseTo(5);
    expect(f2.y).toBeCloseTo(2);

    const buf = new Float32Array(5);
    e.toArray(buf);
    expect(Ellipse.fromArray(buf).equals(e)).toBe(true);

    expect(Ellipse.fromCircle(new Circle({ x: 2, y: 3 }, 4)).area()).toBeCloseTo(Math.PI * 16);
    const fromAABB = Ellipse.fromAABB(new AABB2D({ x: 0, y: 0 }, { x: 10, y: 4 }));
    expect(fromAABB.center).toEqual({ x: 5, y: 2 });
    expect(fromAABB.radiusX).toBe(5);
    expect(fromAABB.radiusY).toBe(2);
  });

  it("supports bounds, pointAtAngle, transforms, and exact distance/clamp queries", () => {
    const e = new Ellipse({ x: 0, y: 0 }, 4, 2, 0);
    expect(e.signedDistanceToPoint({ x: 0, y: 0 })).toBeCloseTo(-2);
    expect(e.signedDistanceToPoint({ x: 4, y: 0 })).toBeCloseTo(0);
    expect(e.signedDistanceToPoint({ x: 0, y: 2 })).toBeCloseTo(0);
    expect(e.signedDistanceToPoint({ x: 7, y: 0 })).toBeCloseTo(3);
    expect(e.signedDistanceToPoint({ x: 0, y: 5 })).toBeCloseTo(3);
    expect(e.distanceToPoint({ x: 1, y: 1 })).toBe(0);
    expect(e.clampPoint({ x: 1, y: 0.5 })).toEqual({ x: 1, y: 0.5 });

    const clamped = e.clampPoint({ x: 10, y: 0 });
    expect(clamped.x).toBeCloseTo(4);
    expect(clamped.y).toBeCloseTo(0);

    // Rotated 90 degrees: semi-axes swap in world space
    const rot = new Ellipse({ x: 1, y: 2 }, 4, 2, Math.PI / 2);
    const bounds = rot.getBounds();
    expect(bounds.min.x).toBeCloseTo(-1);
    expect(bounds.max.x).toBeCloseTo(3);
    expect(bounds.min.y).toBeCloseTo(-2);
    expect(bounds.max.y).toBeCloseTo(6);

    const p0 = rot.pointAtAngle(0);
    expect(p0.x).toBeCloseTo(1);
    expect(p0.y).toBeCloseTo(6);

    expect(rot.signedDistanceToPoint({ x: 1, y: 6 })).toBeCloseTo(0);
    expect(rot.signedDistanceToPoint({ x: 1, y: 9 })).toBeCloseTo(3);
    expect(rot.signedDistanceToPoint({ x: 4, y: 2 })).toBeCloseTo(1);

    // Non-uniform transform via Mat3
    const scaled = Ellipse.transformByMat3(Ellipse.UNIT, Mat3.fromScaling(3, 5));
    expect(scaled.majorRadius()).toBeCloseTo(5);
    expect(scaled.minorRadius()).toBeCloseTo(3);

    // Transform2D with rotation and uniform scale
    const trs = Ellipse.transformByTransform2D(
      e,
      new Transform2D({ x: 2, y: 3 }, Math.PI / 2, { x: 2, y: 2 }),
    );
    expect(trs.center).toEqual({ x: 2, y: 3 });
    expect(trs.radiusX).toBeCloseTo(8);
    expect(trs.radiusY).toBeCloseTo(4);
    expect(trs.rotation).toBeCloseTo(Math.PI / 2);

    expect(e.isFinite()).toBe(true);
    expect(e.toString()).toContain("Ellipse(");
  });
});
