/** Shared default epsilon for approximate floating-point comparisons across KaosMath. */
export const EPSILON = 1e-6;

/** Converts degrees to radians. */
export function degToRad(deg: number): number {
  return deg * (Math.PI / 180);
}

/** Converts radians to degrees. */
export function radToDeg(rad: number): number {
  return rad * (180 / Math.PI);
}

/** Clamps `n` between `min` and `max`. */
export function clamp(n: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, n));
}

/** Clamps `x` to the `[0, 1]` range (matches GLSL/WGSL/HLSL `saturate`). */
export function saturate(x: number): number {
  return clamp(x, 0, 1);
}

/** Maps `n` from range `[a1, a2]` to `[b1, b2]`. */
export function map(n: number, a1: number, a2: number, b1: number, b2: number): number {
  return ((n - a1) / (a2 - a1)) * (b2 - b1) + b1;
}

/** Linearly interpolates between `n1` and `n2` by `t`. */
export function lerp(n1: number, n2: number, t: number): number {
  return n1 + (n2 - n1) * t;
}

/** Returns the interpolation factor `t` for `n` between `n1` and `n2`. */
export function inverseLerp(n1: number, n2: number, n: number): number {
  return (n - n1) / (n2 - n1);
}

/** Performs Hermite interpolation between 0 and 1 for `t` in `[n1, n2]`. */
export function smoothstep(n1: number, n2: number, t: number): number {
  if (n1 === n2) {
    return t < n1 ? 0 : 1;
  }
  const x = clamp((t - n1) / (n2 - n1), 0, 1);
  return x * x * (3 - 2 * x);
}

/** Performs C² quintic Hermite interpolation (Ken Perlin's smootherstep) between 0 and 1 for `x` in `[edge0, edge1]`. */
export function smootherstep(edge0: number, edge1: number, x: number): number {
  if (edge0 === edge1) {
    return x < edge0 ? 0 : 1;
  }
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * t * (t * (t * 6 - 15) + 10);
}

/** Returns the fractional part of `n`. */
export function fract(n: number): number {
  return n - Math.floor(n);
}

/** Returns the Euclidean modulo of `n` and `m`. */
export function mod(n: number, m: number): number {
  return ((n % m) + m) % m;
}

/**
 * Step function matching GLSL/WGSL `step(edge, x)`: returns `0` if `x < edge`, otherwise `1`.
 */
export function step(edge: number, x: number): number {
  return x < edge ? 0 : 1;
}
