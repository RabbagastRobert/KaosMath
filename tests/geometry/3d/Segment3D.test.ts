import { describe, expect, it } from "vitest";

import { Segment3D } from "../../../src/geometry/3d/Segment3D.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";
import { Quat } from "../../../src/transform/Quat.js";
import { Transform3D } from "../../../src/transform/Transform3D.js";

describe("Segment3D", () => {
  it("constructs with defaults, constants, setters, and array/SoA interop", () => {
    const s = new Segment3D();
    expect(s.equals(Segment3D.ZERO)).toBe(true);
    expect(Object.isFrozen(Segment3D.ZERO)).toBe(true);
    expect(Object.isFrozen(Segment3D.UNIT)).toBe(true);

    s.set({ x: 1, y: 2, z: 3 }, { x: 4, y: 6, z: 3 });
    expect(s.length()).toBe(5);
    expect(s.lengthSq()).toBe(25);
    expect(s.delta()).toEqual({ x: 3, y: 4, z: 0 });
    expect(s.getCenter()).toEqual({ x: 2.5, y: 4, z: 3 });
    expect(s.getDirection().approxEquals({ x: 0.6, y: 0.8, z: 0 })).toBe(true);
    expect(s.at(0.5)).toEqual({ x: 2.5, y: 4, z: 3 });

    const buf = new Float32Array(6);
    s.toArray(buf);
    expect(Segment3D.fromArray(buf).equals(s)).toBe(true);

    const sx = new Float32Array(1);
    const sy = new Float32Array(1);
    const sz = new Float32Array(1);
    const ex = new Float32Array(1);
    const ey = new Float32Array(1);
    const ez = new Float32Array(1);
    s.toSoA(sx, sy, sz, ex, ey, ez, 0);
    expect(Segment3D.fromSoA(sx, sy, sz, ex, ey, ez, 0).equals(s)).toBe(true);
  });

  it("supports transformations and spatial queries", () => {
    const s = new Segment3D({ x: 0, y: 0, z: 0 }, { x: 10, y: 0, z: 0 });
    expect(s.closestPointToPointParameter({ x: 5, y: 3, z: 4 })).toBe(0.5);
    expect(s.closestPointToPointParameter({ x: 20, y: 0, z: 0 }, true)).toBe(1);
    expect(s.closestPointToPointParameter({ x: 20, y: 0, z: 0 }, false)).toBe(2);
    expect(s.closestPointToPoint({ x: 5, y: 3, z: 4 })).toEqual({ x: 5, y: 0, z: 0 });
    expect(s.distanceToPoint({ x: 5, y: 3, z: 4 })).toBe(5);

    const t = new Transform3D(
      { x: 1, y: 2, z: 3 },
      Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2),
      { x: 1, y: 1, z: 1 },
    );
    const transformed = Segment3D.transformByTransform3D(Segment3D.UNIT, t);
    expect(
      transformed.approxEquals({ start: { x: 1, y: 2, z: 3 }, end: { x: 1, y: 2, z: 2 } }),
    ).toBe(true);

    const m = Mat4.fromTranslation(2, 3, 4);
    expect(
      Segment3D.transformByMat4(Segment3D.UNIT, m).equals({
        start: { x: 2, y: 3, z: 4 },
        end: { x: 3, y: 3, z: 4 },
      }),
    ).toBe(true);

    expect(s.flip().start).toEqual({ x: 10, y: 0, z: 0 });
    expect(s.isFinite()).toBe(true);
    expect(s.toString()).toContain("Segment3D(");
  });
});
