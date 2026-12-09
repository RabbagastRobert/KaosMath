import { describe, expect, it } from "vitest";
import {
  EPSILON,
  clamp,
  degToRad,
  fract,
  inverseLerp,
  lerp,
  map,
  mod,
  radToDeg,
  saturate,
  smootherstep,
  smoothstep,
  step,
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
});
