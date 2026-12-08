import { describe, expect, it } from "vitest";

import { Frustum } from "../../../src/geometry/3d/Frustum.js";
import { Mat4 } from "../../../src/matrix/Mat4.js";

describe("Frustum", () => {
  it("constructs default unit frustum, freezes UNIT, and supports buffer interop", () => {
    const f = new Frustum();
    expect(f.equals(Frustum.UNIT)).toBe(true);
    expect(Object.isFrozen(Frustum.UNIT)).toBe(true);
    expect(Object.isFrozen(Frustum.UNIT.left)).toBe(true);
    expect(Object.isFrozen(Frustum.UNIT.left.normal)).toBe(true);

    // Outward normals: inside <= 0, outside > 0
    expect(f.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBeCloseTo(-1);
    expect(f.signedDistanceToPoint({ x: 1, y: 0, z: 0 })).toBeCloseTo(0);
    expect(f.signedDistanceToPoint({ x: 3, y: 0, z: 0 })).toBeCloseTo(2);

    const bounds = f.getBounds();
    expect(bounds.min).toEqual({ x: -1, y: -1, z: -1 });
    expect(bounds.max).toEqual({ x: 1, y: 1, z: 1 });

    const buf = new Float32Array(24);
    f.toArray(buf);
    expect(Frustum.fromArray(buf).equals(f)).toBe(true);
  });

  it("extracts outward-facing planes from perspective and ortho Mat4 (GL and ZO)", () => {
    // Orthographic [-2, 4] x [-3, 5] x near=1..far=11 (right-handed camera looking down -Z => z in [-11, -1])
    const orthoGL = Mat4.ortho(-2, 4, -3, 5, 1, 11);
    const fGL = Frustum.fromMat4(orthoGL);
    const bGL = fGL.getBounds();
    expect(bGL.min.x).toBeCloseTo(-2);
    expect(bGL.max.x).toBeCloseTo(4);
    expect(bGL.min.y).toBeCloseTo(-3);
    expect(bGL.max.y).toBeCloseTo(5);
    expect(bGL.min.z).toBeCloseTo(-11);
    expect(bGL.max.z).toBeCloseTo(-1);

    const orthoZO = Mat4.orthoZO(-2, 4, -3, 5, 1, 11);
    const fZO = Frustum.fromMat4ZO(orthoZO);
    expect(fZO.approxEquals(fGL, 1e-5)).toBe(true);

    // Perspective 90 deg FOV, aspect 1, near=1, far=10 => at z=-1: [-1, 1]^2; at z=-10: [-10, 10]^2
    const perspGL = Mat4.perspective(Math.PI / 2, 1, 1, 10);
    const fpGL = Frustum.fromMat4(perspGL);
    const perspZO = Mat4.perspectiveZO(Math.PI / 2, 1, 1, 10);
    const fpZO = Frustum.fromMat4ZO(perspZO);
    expect(fpZO.approxEquals(fpGL, 1e-5)).toBe(true);

    expect(fpGL.signedDistanceToPoint({ x: 0, y: 0, z: -5 })).toBeLessThan(0); // inside
    expect(fpGL.signedDistanceToPoint({ x: 0, y: 0, z: 0 })).toBeGreaterThan(0); // behind near
    expect(fpGL.signedDistanceToPoint({ x: 0, y: 0, z: -12 })).toBeGreaterThan(0); // beyond far
    expect(fpGL.signedDistanceToPoint({ x: 6, y: 0, z: -5 })).toBeGreaterThan(0); // outside right

    const corners = fpGL.getCorners();
    // nearTR = (1, 1, -1), farTR = (10, 10, -10)
    expect(corners[2].x).toBeCloseTo(1);
    expect(corners[2].y).toBeCloseTo(1);
    expect(corners[2].z).toBeCloseTo(-1);
    expect(corners[6].x).toBeCloseTo(10);
    expect(corners[6].y).toBeCloseTo(10);
    expect(corners[6].z).toBeCloseTo(-10);

    const translated = Frustum.translate(Frustum.UNIT, { x: 5, y: 0, z: 0 });
    expect(translated.signedDistanceToPoint({ x: 5, y: 0, z: 0 })).toBeCloseTo(-1);
    expect(fpGL.isFinite()).toBe(true);
    expect(fpGL.toString()).toContain("Frustum(");
  });
});
