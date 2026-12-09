import { describe, expect, it } from "vitest";
import {
  EPSILON,
  approxEquals,
  clamp,
  damp,
  degToRad,
  deltaAngle,
  fract,
  inverseLerp,
  isPowerOfTwo,
  lerp,
  lerpAngle,
  map,
  mod,
  moveTowards,
  nextPowerOfTwo,
  radToDeg,
  saturate,
  smootherstep,
  smoothstep,
  step,
  wrapAngle,
} from "../../src/core/scalar.js";

describe("scalar", () => {
  it("exports shared EPSILON constant", () => {
    expect(EPSILON).toBe(1e-6);
  });

  it("converts between degrees and radians", () => {
    expect(degToRad(0)).toBe(0);
    expect(degToRad(180)).toBeCloseTo(Math.PI, 12);
    expect(degToRad(90)).toBeCloseTo(Math.PI / 2, 12);
    expect(radToDeg(Math.PI)).toBeCloseTo(180, 12);
    expect(radToDeg(degToRad(37.5))).toBeCloseTo(37.5, 12);
  });

  it("clamps, maps, lerps, and inverseLerps values", () => {
    expect(clamp(-5, 0, 10)).toBe(0);
    expect(clamp(5, 0, 10)).toBe(5);
    expect(clamp(15, 0, 10)).toBe(10);

    expect(map(5, 0, 10, 100, 200)).toBe(150);
    expect(map(0, -1, 1, 0, 100)).toBe(50);

    expect(lerp(10, 20, 0)).toBe(10);
    expect(lerp(10, 20, 0.25)).toBe(12.5);
    expect(lerp(10, 20, 1)).toBe(20);

    expect(inverseLerp(10, 20, 12.5)).toBe(0.25);
    expect(inverseLerp(10, 20, 10)).toBe(0);
    expect(inverseLerp(10, 20, 20)).toBe(1);
  });

  it("evaluates smoothstep including degenerate equal edges", () => {
    expect(smoothstep(0, 1, -0.5)).toBe(0);
    expect(smoothstep(0, 1, 0)).toBe(0);
    expect(smoothstep(0, 1, 0.5)).toBe(0.5);
    expect(smoothstep(0, 1, 1)).toBe(1);
    expect(smoothstep(0, 1, 2)).toBe(1);
    expect(smoothstep(2, 2, 1.9)).toBe(0);
    expect(smoothstep(2, 2, 2)).toBe(1);
    expect(smoothstep(2, 2, 2.1)).toBe(1);
  });

  it("evaluates step(edge, x) matching GLSL/WGSL convention", () => {
    expect(step(0.5, 0.2)).toBe(0);
    expect(step(0.5, 0.5)).toBe(1);
    expect(step(0.5, 0.8)).toBe(1);
    expect(step(-2, -3)).toBe(0);
    expect(step(-2, -1)).toBe(1);
  });

  it("evaluates fract and Euclidean mod", () => {
    expect(fract(3.25)).toBeCloseTo(0.25, 12);
    expect(fract(-0.25)).toBeCloseTo(0.75, 12);
    expect(mod(7, 5)).toBe(2);
    expect(mod(-1, 5)).toBe(4);
    expect(mod(12, 5)).toBe(2);
  });

  it("evaluates saturate and smootherstep", () => {
    expect(saturate(-0.5)).toBe(0);
    expect(saturate(0)).toBe(0);
    expect(saturate(0.42)).toBe(0.42);
    expect(saturate(1)).toBe(1);
    expect(saturate(2.5)).toBe(1);

    expect(smootherstep(0, 1, -0.5)).toBe(0);
    expect(smootherstep(0, 1, 0)).toBe(0);
    expect(smootherstep(0, 1, 0.25)).toBeCloseTo(0.103515625, 12);
    expect(smootherstep(0, 1, 0.5)).toBe(0.5);
    expect(smootherstep(0, 1, 1)).toBe(1);
    expect(smootherstep(0, 1, 2)).toBe(1);
    expect(smootherstep(3, 3, 2.9)).toBe(0);
    expect(smootherstep(3, 3, 3)).toBe(1);
    expect(smootherstep(3, 3, 3.1)).toBe(1);
  });

  it("checks approximate equality with default and custom epsilons", () => {
    expect(approxEquals(1, 1 + 5e-7)).toBe(true);
    expect(approxEquals(1, 1 + 2e-6)).toBe(false);
    expect(approxEquals(1, 1.05, 0.1)).toBe(true);
    expect(approxEquals(1, 1.2, 0.1)).toBe(false);
    expect(approxEquals(Number.NaN, 0)).toBe(false);
  });

  it("performs framerate-independent exponential damping", () => {
    expect(damp(0, 10, 5, 0)).toBe(0);
    expect(damp(0, 10, 0, 1)).toBe(0);
    // Two half-steps equal one full step
    const full = damp(0, 10, 4, 0.5);
    const half1 = damp(0, 10, 4, 0.25);
    const half2 = damp(half1, 10, 4, 0.25);
    expect(half2).toBeCloseTo(full, 12);
    expect(damp(0, 10, 10, 100)).toBeCloseTo(10, 12);
  });

  it("wraps angles, computes shortest deltaAngle, and interpolates with lerpAngle", () => {
    expect(wrapAngle(0)).toBe(0);
    expect(wrapAngle(Math.PI)).toBeCloseTo(Math.PI, 12);
    expect(wrapAngle(-Math.PI)).toBeCloseTo(-Math.PI, 12);
    expect(wrapAngle(Math.PI * 2)).toBe(0);
    expect(wrapAngle(Math.PI * 1.5)).toBeCloseTo(-Math.PI / 2, 12);
    expect(wrapAngle(-Math.PI * 1.5)).toBeCloseTo(Math.PI / 2, 12);

    expect(deltaAngle(0.1, Math.PI * 2 - 0.1)).toBeCloseTo(-0.2, 12);
    expect(deltaAngle(Math.PI * 2 - 0.1, 0.1)).toBeCloseTo(0.2, 12);
    expect(deltaAngle(-Math.PI + 0.1, Math.PI - 0.1)).toBeCloseTo(-0.2, 12);

    expect(lerpAngle(0.1, Math.PI * 2 - 0.1, 0.5)).toBeCloseTo(0, 12);
    expect(lerpAngle(0, Math.PI / 2, 0.5)).toBeCloseTo(Math.PI / 4, 12);
    expect(lerpAngle(-Math.PI + 0.1, Math.PI - 0.1, 0.5)).toBeCloseTo(-Math.PI, 12);
  });

  it("moves scalar values toward a target without overshooting", () => {
    expect(moveTowards(0, 10, 3)).toBe(3);
    expect(moveTowards(8, 10, 5)).toBe(10);
    expect(moveTowards(10, 0, 3)).toBe(7);
    expect(moveTowards(2, 0, 5)).toBe(0);
    expect(moveTowards(5, 5, 2)).toBe(5);
    expect(moveTowards(5, 10, 0)).toBe(5);
    expect(moveTowards(5, 10, -2)).toBe(3);
  });

  it("tests isPowerOfTwo and computes nextPowerOfTwo", () => {
    expect(isPowerOfTwo(-4)).toBe(false);
    expect(isPowerOfTwo(0)).toBe(false);
    expect(isPowerOfTwo(1)).toBe(true);
    expect(isPowerOfTwo(2)).toBe(true);
    expect(isPowerOfTwo(3)).toBe(false);
    expect(isPowerOfTwo(1024)).toBe(true);
    expect(isPowerOfTwo(1.5)).toBe(false);
    expect(isPowerOfTwo(2 ** 31)).toBe(true);
    expect(isPowerOfTwo(2 ** 32)).toBe(true);
    expect(isPowerOfTwo(3 * 2 ** 32)).toBe(false);

    expect(nextPowerOfTwo(-5)).toBe(1);
    expect(nextPowerOfTwo(0)).toBe(1);
    expect(nextPowerOfTwo(1)).toBe(1);
    expect(nextPowerOfTwo(1.1)).toBe(2);
    expect(nextPowerOfTwo(2)).toBe(2);
    expect(nextPowerOfTwo(3)).toBe(4);
    expect(nextPowerOfTwo(513)).toBe(1024);
    expect(nextPowerOfTwo(1024)).toBe(1024);
    expect(nextPowerOfTwo(2 ** 30)).toBe(2 ** 30);
    expect(nextPowerOfTwo(2 ** 30 + 1)).toBe(2 ** 31);
  });
});
