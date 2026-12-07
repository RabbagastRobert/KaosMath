import type { ReadonlyCircle } from "../geometry/Circle.js";
import type { ReadonlyRect } from "../geometry/Rect.js";
import type { ReadonlyVec2 } from "../vector/Vec2.js";

/**
 * 2D collision detection utilities for containment and intersection queries.
 *
 * All queries treat boundaries inclusively (touching shapes return `true`) and
 * return `false` whenever any participating shape is empty.
 */
export class Collision2D {
  private constructor() {}

  //////// Containment

  /** Returns `true` if `p` is inside or on the boundary of circle `c` (`false` if empty). */
  static circleContainsPoint(c: ReadonlyCircle, p: ReadonlyVec2): boolean {
    if (c.radius < 0) {
      return false;
    }
    const dx = p.x - c.center.x;
    const dy = p.y - c.center.y;
    return dx * dx + dy * dy <= c.radius * c.radius;
  }

  /** Returns `true` if circle `b` is completely contained within circle `a` (`false` if either is empty). */
  static circleContainsCircle(a: ReadonlyCircle, b: ReadonlyCircle): boolean {
    if (a.radius < 0 || b.radius < 0 || b.radius > a.radius) {
      return false;
    }
    const diff = a.radius - b.radius;
    const dx = b.center.x - a.center.x;
    const dy = b.center.y - a.center.y;
    return dx * dx + dy * dy <= diff * diff;
  }

  /** Returns `true` if rectangle `r` is completely contained within circle `c` (`false` if either is empty). */
  static circleContainsRect(c: ReadonlyCircle, r: ReadonlyRect): boolean {
    if (c.radius < 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    const dx = Math.max(Math.abs(r.min.x - c.center.x), Math.abs(r.max.x - c.center.x));
    const dy = Math.max(Math.abs(r.min.y - c.center.y), Math.abs(r.max.y - c.center.y));
    return dx * dx + dy * dy <= c.radius * c.radius;
  }

  /** Returns `true` if `p` is inside or on the boundary of rectangle `r` (`false` if empty). */
  static rectContainsPoint(r: ReadonlyRect, p: ReadonlyVec2): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    return p.x >= r.min.x && p.x <= r.max.x && p.y >= r.min.y && p.y <= r.max.y;
  }

  /** Returns `true` if rectangle `b` is completely contained within rectangle `a` (`false` if either is empty). */
  static rectContainsRect(a: ReadonlyRect, b: ReadonlyRect): boolean {
    if (a.max.x < a.min.x || a.max.y < a.min.y || b.max.x < b.min.x || b.max.y < b.min.y) {
      return false;
    }
    return b.min.x >= a.min.x && b.max.x <= a.max.x && b.min.y >= a.min.y && b.max.y <= a.max.y;
  }

  /** Returns `true` if circle `c` is completely contained within rectangle `r` (`false` if either is empty). */
  static rectContainsCircle(r: ReadonlyRect, c: ReadonlyCircle): boolean {
    if (r.max.x < r.min.x || r.max.y < r.min.y || c.radius < 0) {
      return false;
    }
    return (
      c.center.x - c.radius >= r.min.x &&
      c.center.x + c.radius <= r.max.x &&
      c.center.y - c.radius >= r.min.y &&
      c.center.y + c.radius <= r.max.y
    );
  }

  //////// Intersection

  /** Returns `true` if circles `a` and `b` overlap or touch (`false` if either is empty). */
  static circleIntersectsCircle(a: ReadonlyCircle, b: ReadonlyCircle): boolean {
    if (a.radius < 0 || b.radius < 0) {
      return false;
    }
    const rSum = a.radius + b.radius;
    const dx = b.center.x - a.center.x;
    const dy = b.center.y - a.center.y;
    return dx * dx + dy * dy <= rSum * rSum;
  }

  /** Returns `true` if circle `c` and rectangle `r` overlap or touch (`false` if either is empty). */
  static circleIntersectsRect(c: ReadonlyCircle, r: ReadonlyRect): boolean {
    if (c.radius < 0 || r.max.x < r.min.x || r.max.y < r.min.y) {
      return false;
    }
    const clampedX = Math.max(r.min.x, Math.min(r.max.x, c.center.x));
    const clampedY = Math.max(r.min.y, Math.min(r.max.y, c.center.y));
    const dx = c.center.x - clampedX;
    const dy = c.center.y - clampedY;
    return dx * dx + dy * dy <= c.radius * c.radius;
  }

  /** Returns `true` if rectangles `a` and `b` overlap or touch (`false` if either is empty). */
  static rectIntersectsRect(a: ReadonlyRect, b: ReadonlyRect): boolean {
    if (a.max.x < a.min.x || a.max.y < a.min.y || b.max.x < b.min.x || b.max.y < b.min.y) {
      return false;
    }
    return b.max.x >= a.min.x && b.min.x <= a.max.x && b.max.y >= a.min.y && b.min.y <= a.max.y;
  }
}
