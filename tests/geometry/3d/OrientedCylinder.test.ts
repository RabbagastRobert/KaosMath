import { describe, expect, it } from "vitest";
import { Cylinder, OrientedCylinder, Sphere } from "../../../src/geometry/3d/index.js";
import { Intersect3D, Mat4, Quat, Transform3D, Vec3 } from "../../../src/index.js";

describe("OrientedCylinder", () => {
  it("constructs defaults, constants, fromCylinder, and STRIDE/array/SoA interop", () => {
    const c = new OrientedCylinder();
    expect(c.center).toEqual({ x: 0, y: 0, z: 0 });
    expect(c.radius).toBe(0);
    expect(c.height).toBe(0);
    expect(c.rotation).toEqual({ x: 0, y: 0, z: 0, w: 1 });
    expect(OrientedCylinder.STRIDE).toBe(9);
    expect(Object.isFrozen(OrientedCylinder.UNIT)).toBe(true);

    const cyl = new Cylinder(new Vec3(1, 2, 3), 2, 6);
    const oc = OrientedCylinder.fromCylinder(cyl);
    expect(oc.center).toEqual({ x: 1, y: 2, z: 3 });
    expect(oc.radius).toBe(2);
    expect(oc.height).toBe(6);

    const arr = oc.toArray();
    expect(arr.length).toBe(OrientedCylinder.STRIDE);
    const restored = OrientedCylinder.fromArray(arr);
    expect(restored.equals(oc)).toBe(true);

    const cxs = [0];
    const cys = [0];
    const czs = [0];
    const rs = [0];
    const hs = [0];
    const qxs = [0];
    const qys = [0];
    const qzs = [0];
    const qws = [0];
    oc.toSoA(cxs, cys, czs, rs, hs, qxs, qys, qzs, qws, 0);
    const fromSoA = new OrientedCylinder().fromSoA(cxs, cys, czs, rs, hs, qxs, qys, qzs, qws, 0);
    expect(fromSoA.equals(oc)).toBe(true);
  });

  it("computes axis, cap centers, bounds, support, containment, and distance when rotated", () => {
    // Rotate +Y axis 90 deg around Z -> axis points along -X
    const q = Quat.fromAxisAngle(Vec3.UNIT_Z, Math.PI / 2);
    const oc = new OrientedCylinder(new Vec3(0, 0, 0), 1, 4, q);

    const axis = oc.getAxis();
    expect(axis.x).toBeCloseTo(-1, 6);
    expect(axis.y).toBeCloseTo(0, 6);
    expect(axis.z).toBeCloseTo(0, 6);

    const top = oc.getTopCenter();
    const bot = oc.getBottomCenter();
    expect(top.x).toBeCloseTo(-2, 6);
    expect(bot.x).toBeCloseTo(2, 6);

    // Bounds: X in [-2, 2], Y in [-1, 1], Z in [-1, 1]
    const bounds = oc.getBounds();
    expect(bounds.min.x).toBeCloseTo(-2, 6);
    expect(bounds.max.x).toBeCloseTo(2, 6);
    expect(bounds.min.y).toBeCloseTo(-1, 6);
    expect(bounds.max.y).toBeCloseTo(1, 6);
    expect(bounds.min.z).toBeCloseTo(-1, 6);
    expect(bounds.max.z).toBeCloseTo(1, 6);

    // Containment and distance
    expect(oc.containsPoint(new Vec3(1.5, 0.5, 0))).toBe(true);
    expect(oc.containsPoint(new Vec3(0, 1.5, 0))).toBe(false);
    expect(oc.distanceToPoint(new Vec3(0, 3, 0))).toBeCloseTo(2, 6);
    expect(oc.distanceToPointSq(new Vec3(0, 3, 0))).toBeCloseTo(4, 6);
    expect(oc.signedDistanceToPoint(new Vec3(0, 0, 0))).toBeCloseTo(-1, 6);

    // Closest point
    const cp = oc.closestPointToPoint(new Vec3(5, 2, 0));
    expect(cp.x).toBeCloseTo(2, 6);
    expect(cp.y).toBeCloseTo(1, 6);
    expect(cp.z).toBeCloseTo(0, 6);

    // Support & GJK compatibility
    const sup = oc.getSupport(new Vec3(1, 1, 0));
    expect(sup.x).toBeCloseTo(2, 6);
    expect(sup.y).toBeCloseTo(1, 6);

    const sphere = new Sphere(new Vec3(4, 0, 0), 1);
    const gjk = Intersect3D.gjkDistance3D(oc, sphere);
    expect(gjk.intersecting).toBe(false);
    expect(gjk.distance).toBeCloseTo(1, 6);
  });

  it("supports transform, transformMat4, empty state, and scalar metrics", () => {
    const oc = new OrientedCylinder(new Vec3(0, 0, 0), 2, 5);
    expect(oc.volume()).toBeCloseTo(Math.PI * 4 * 5, 6);
    expect(oc.surfaceArea()).toBeCloseTo(2 * Math.PI * 2 * 7, 6);
    expect(oc.lateralArea()).toBeCloseTo(2 * Math.PI * 2 * 5, 6);

    const t = new Transform3D(
      new Vec3(10, 0, 0),
      Quat.fromAxisAngle(Vec3.UNIT_X, Math.PI / 2),
      new Vec3(2, 2, 2),
    );
    const transformed = OrientedCylinder.transform(oc, t);
    expect(transformed.center.x).toBeCloseTo(10, 6);
    expect(transformed.radius).toBeCloseTo(4, 6);
    expect(transformed.height).toBeCloseTo(10, 6);
    expect(transformed.getAxis().z).toBeCloseTo(1, 6);

    const m = Mat4.fromTranslation(0, 5, 0);
    const viaMat4 = OrientedCylinder.transformMat4(oc, m);
    expect(viaMat4.center.y).toBeCloseTo(5, 6);
    expect(viaMat4.radius).toBeCloseTo(2, 6);
    expect(viaMat4.height).toBeCloseTo(5, 6);

    oc.makeEmpty();
    expect(oc.isEmpty()).toBe(true);
    expect(oc.volume()).toBe(0);
    expect(oc.distanceToPoint(Vec3.ZERO)).toBe(Infinity);
  });
});
