import { describe, expect, it } from "vitest";

import { Line3D } from "../../../src/geometry/3d/Line3D.js";
import { Segment3D } from "../../../src/geometry/3d/Segment3D.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Line3D", () => {
  it("constructs with defaults, constants, Segment3D interop, and array/SoA interop", () => {
    const l = new Line3D();
    expect(l.equals(Line3D.UNIT_X)).toBe(true);
    expect(Object.isFrozen(Line3D.UNIT_X)).toBe(true);
    expect(Object.isFrozen(Line3D.UNIT_Y)).toBe(true);
    expect(Object.isFrozen(Line3D.UNIT_Z)).toBe(true);

    const seg = new Segment3D({ x: 1, y: 2, z: 3 }, { x: 4, y: 6, z: 3 });
    const fromSeg = Line3D.fromSegment(seg);
    expect(fromSeg.origin).toEqual({ x: 1, y: 2, z: 3 });
    expect(fromSeg.direction.approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);
    expect(fromSeg.toSegment(0, 5).approxEquals(seg)).toBe(true);
    expect(
      Line3D.toSegment(fromSeg, -5, 0).approxEquals({
        start: { x: -2, y: -2, z: 3 },
        end: { x: 1, y: 2, z: 3 },
      }),
    ).toBe(true);

    const buf = new Float32Array(6);
    fromSeg.toArray(buf);
    expect(Line3D.fromArray(buf).approxEquals(fromSeg)).toBe(true);

    const ox = new Float32Array(1);
    const oy = new Float32Array(1);
    const oz = new Float32Array(1);
    const dx = new Float32Array(1);
    const dy = new Float32Array(1);
    const dz = new Float32Array(1);
    fromSeg.toSoA(ox, oy, oz, dx, dy, dz, 0);
    expect(Line3D.fromSoA(ox, oy, oz, dx, dy, dz, 0).approxEquals(fromSeg)).toBe(true);
  });

  it("supports transformations and unclamped spatial queries", () => {
    const l = new Line3D({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 });
    expect(l.closestPointToPointParameter({ x: -5, y: 3, z: 4 })).toBe(-5);
    expect(l.closestPointToPoint({ x: -5, y: 3, z: 4 })).toEqual({ x: -5, y: 0, z: 0 });
    expect(l.distanceToPoint({ x: -5, y: 3, z: 4 })).toBe(5);
    expect(l.at(-3)).toEqual({ x: -3, y: 0, z: 0 });

    l.recast(2);
    expect(l.origin).toEqual({ x: 2, y: 0, z: 0 });
    l.flip();
    expect(l.direction).toEqual({ x: -1, y: 0, z: 0 });

    const t = new Transform3D(
      { x: 1, y: 2, z: 3 },
      Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
      { x: 1, y: 1, z: 1 },
    );
    const transformed = Line3D.transformByTransform3D(Line3D.UNIT_X, t);
    expect(transformed.origin.approxEquals({ x: 1, y: 2, z: 3 })).toBe(true);
    expect(transformed.direction.approxEquals({ x: 0, y: 0, z: -1 })).toBe(true);

    const m = Mat4.fromTranslation(2, 3, 4);
    expect(Line3D.transformByMat4(Line3D.UNIT_X, m).origin).toEqual({ x: 2, y: 3, z: 4 });
    expect(l.isFinite()).toBe(true);
    expect(l.toString()).toContain("Line3D(");
  });
});
