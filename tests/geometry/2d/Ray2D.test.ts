import { describe, expect, it } from "vitest";

import { Ray2D } from "../../../src/geometry/2d/Ray2D.js";
import { Mat3 } from "../../../src/matrix/Mat3.js";
import { Transform2D } from "../../../src/transform/Transform2D.js";

describe("Ray2D", () => {
  it("constructs with defaults, constants, fromPoints, and array/SoA interop", () => {
    const r = new Ray2D();
    expect(r.equals(Ray2D.UNIT_X)).toBe(true);
    expect(Object.isFrozen(Ray2D.UNIT_X)).toBe(true);
    expect(Object.isFrozen(Ray2D.UNIT_Y)).toBe(true);

    r.fromPoints({ x: 1, y: 1 }, { x: 4, y: 5 });
    expect(r.origin).toEqual({ x: 1, y: 1 });
    expect(r.direction.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);

    const buf = new Float32Array(4);
    r.toArray(buf);
    expect(Ray2D.fromArray(buf).approxEquals(r)).toBe(true);
  });

  it("supports normalize, recast, lookAt, translate, transform, at, closestPoint, and distance", () => {
    const r = new Ray2D({ x: 0, y: 0 }, { x: 3, y: 4 });
    r.normalize();
    expect(r.direction.approxEquals({ x: 0.6, y: 0.8 })).toBe(true);

    expect(r.at(5).approxEquals({ x: 3, y: 4 })).toBe(true);
    r.recast(5);
    expect(r.origin.approxEquals({ x: 3, y: 4 })).toBe(true);

    r.set({ x: 0, y: 0 }, { x: 1, y: 0 });
    expect(r.closestPointToPoint({ x: 5, y: 3 })).toEqual({ x: 5, y: 0 });
    expect(r.closestPointToPoint({ x: -5, y: 3 })).toEqual({ x: 0, y: 0 });
    expect(r.distanceToPoint({ x: 5, y: 3 })).toBe(3);
    expect(r.distanceToPointSq({ x: -3, y: 4 })).toBe(25);

    r.lookAt({ x: 0, y: 10 });
    expect(r.direction.approxEquals({ x: 0, y: 1 })).toBe(true);

    const t = new Transform2D({ x: 2, y: 3 }, Math.PI / 2, { x: 2, y: 2 });
    const tr = Ray2D.transformByTransform2D(Ray2D.UNIT_X, t);
    expect(tr.origin.approxEquals({ x: 2, y: 3 })).toBe(true);
    expect(tr.direction.approxEquals({ x: 0, y: 1 })).toBe(true);

    const m = Mat3.fromTranslation(4, 5);
    expect(Ray2D.transformByMat3(Ray2D.UNIT_X, m).origin).toEqual({ x: 4, y: 5 });
    expect(r.isFinite()).toBe(true);
    expect(r.toString()).toContain("Ray2D(");
  });
});
