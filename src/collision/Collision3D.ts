import type { ReadonlyCuboid } from "../geometry/Cuboid.js";
import type { ReadonlySphere } from "../geometry/Sphere.js";
import type { ReadonlyVec3 } from "../vector/Vec3.js";

/**
 * 3D collision detection utilities for containment and intersection queries.
 *
 * All queries treat boundaries inclusively (touching shapes return `true`) and
 * return `false` whenever any participating shape is empty.
 */
export class Collision3D {
  private constructor() {}

  //////// Containment

  /** Returns `true` if `p` is inside or on the boundary of sphere `s` (`false` if empty). */
  static sphereContainsPoint(s: ReadonlySphere, p: ReadonlyVec3): boolean {
    if (s.radius < 0) {
      return false;
    }
    const dx = p.x - s.center.x;
    const dy = p.y - s.center.y;
    const dz = p.z - s.center.z;
    return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
  }

  /** Returns `true` if sphere `b` is completely contained within sphere `a` (`false` if either is empty). */
  static sphereContainsSphere(a: ReadonlySphere, b: ReadonlySphere): boolean {
    if (a.radius < 0 || b.radius < 0 || b.radius > a.radius) {
      return false;
    }
    const diff = a.radius - b.radius;
    const dx = b.center.x - a.center.x;
    const dy = b.center.y - a.center.y;
    const dz = b.center.z - a.center.z;
    return dx * dx + dy * dy + dz * dz <= diff * diff;
  }

  /** Returns `true` if cuboid `c` is completely contained within sphere `s` (`false` if either is empty). */
  static sphereContainsCuboid(s: ReadonlySphere, c: ReadonlyCuboid): boolean {
    if (s.radius < 0 || c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return false;
    }
    const dx = Math.max(Math.abs(c.min.x - s.center.x), Math.abs(c.max.x - s.center.x));
    const dy = Math.max(Math.abs(c.min.y - s.center.y), Math.abs(c.max.y - s.center.y));
    const dz = Math.max(Math.abs(c.min.z - s.center.z), Math.abs(c.max.z - s.center.z));
    return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
  }

  /** Returns `true` if `p` is inside or on the boundary of cuboid `c` (`false` if empty). */
  static cuboidContainsPoint(c: ReadonlyCuboid, p: ReadonlyVec3): boolean {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return false;
    }
    return (
      p.x >= c.min.x &&
      p.x <= c.max.x &&
      p.y >= c.min.y &&
      p.y <= c.max.y &&
      p.z >= c.min.z &&
      p.z <= c.max.z
    );
  }

  /** Returns `true` if cuboid `b` is completely contained within cuboid `a` (`false` if either is empty). */
  static cuboidContainsCuboid(a: ReadonlyCuboid, b: ReadonlyCuboid): boolean {
    if (
      a.max.x < a.min.x ||
      a.max.y < a.min.y ||
      a.max.z < a.min.z ||
      b.max.x < b.min.x ||
      b.max.y < b.min.y ||
      b.max.z < b.min.z
    ) {
      return false;
    }
    return (
      b.min.x >= a.min.x &&
      b.max.x <= a.max.x &&
      b.min.y >= a.min.y &&
      b.max.y <= a.max.y &&
      b.min.z >= a.min.z &&
      b.max.z <= a.max.z
    );
  }

  /** Returns `true` if sphere `s` is completely contained within cuboid `c` (`false` if either is empty). */
  static cuboidContainsSphere(c: ReadonlyCuboid, s: ReadonlySphere): boolean {
    if (c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z || s.radius < 0) {
      return false;
    }
    return (
      s.center.x - s.radius >= c.min.x &&
      s.center.x + s.radius <= c.max.x &&
      s.center.y - s.radius >= c.min.y &&
      s.center.y + s.radius <= c.max.y &&
      s.center.z - s.radius >= c.min.z &&
      s.center.z + s.radius <= c.max.z
    );
  }

  //////// Intersection

  /** Returns `true` if spheres `a` and `b` overlap or touch (`false` if either is empty). */
  static sphereIntersectsSphere(a: ReadonlySphere, b: ReadonlySphere): boolean {
    if (a.radius < 0 || b.radius < 0) {
      return false;
    }
    const rSum = a.radius + b.radius;
    const dx = b.center.x - a.center.x;
    const dy = b.center.y - a.center.y;
    const dz = b.center.z - a.center.z;
    return dx * dx + dy * dy + dz * dz <= rSum * rSum;
  }

  /** Returns `true` if sphere `s` and cuboid `c` overlap or touch (`false` if either is empty). */
  static sphereIntersectsCuboid(s: ReadonlySphere, c: ReadonlyCuboid): boolean {
    if (s.radius < 0 || c.max.x < c.min.x || c.max.y < c.min.y || c.max.z < c.min.z) {
      return false;
    }
    const clampedX = Math.max(c.min.x, Math.min(c.max.x, s.center.x));
    const clampedY = Math.max(c.min.y, Math.min(c.max.y, s.center.y));
    const clampedZ = Math.max(c.min.z, Math.min(c.max.z, s.center.z));
    const dx = s.center.x - clampedX;
    const dy = s.center.y - clampedY;
    const dz = s.center.z - clampedZ;
    return dx * dx + dy * dy + dz * dz <= s.radius * s.radius;
  }

  /** Returns `true` if cuboids `a` and `b` overlap or touch (`false` if either is empty). */
  static cuboidIntersectsCuboid(a: ReadonlyCuboid, b: ReadonlyCuboid): boolean {
    if (
      a.max.x < a.min.x ||
      a.max.y < a.min.y ||
      a.max.z < a.min.z ||
      b.max.x < b.min.x ||
      b.max.y < b.min.y ||
      b.max.z < b.min.z
    ) {
      return false;
    }
    return (
      b.max.x >= a.min.x &&
      b.min.x <= a.max.x &&
      b.max.y >= a.min.y &&
      b.min.y <= a.max.y &&
      b.max.z >= a.min.z &&
      b.min.z <= a.max.z
    );
  }
}
