/** Shared default epsilon for approximate floating-point comparisons across KaosMath. */
export const EPSILON = 1e-6;

const TWO_PI = Math.PI * 2;

/** Returns `true` if `a` and `b` are within `epsilon` of each other. */
export function approxEquals(a: number, b: number, epsilon = EPSILON): boolean {
  return Math.abs(a - b) <= epsilon;
}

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

/**
 * Framerate-independent exponential smoothing from `current` toward `target`.
 * `lambda` is the decay rate (higher = faster convergence, `0` = no movement) and `dt` is elapsed time.
 */
export function damp(current: number, target: number, lambda: number, dt: number): number {
  return lerp(current, target, 1 - Math.exp(-lambda * dt));
}

/** Wraps an angle in radians into `[-π, π]` (preserving `±π`). */
export function wrapAngle(rad: number): number {
  let a = rad % TWO_PI;
  if (a > Math.PI) {
    a -= TWO_PI;
  } else if (a < -Math.PI) {
    a += TWO_PI;
  }
  return a === 0 ? 0 : a;
}

/** Returns the shortest signed angular difference from `from` to `to` in radians, in `[-π, π]`. */
export function deltaAngle(from: number, to: number): number {
  return wrapAngle(to - from);
}

/** Linearly interpolates between angles `from` and `to` (radians) along the shortest arc by `t`. */
export function lerpAngle(from: number, to: number, t: number): number {
  return from + deltaAngle(from, to) * t;
}

/** Moves `current` toward `target` by at most `maxDelta` without overshooting. */
export function moveTowards(current: number, target: number, maxDelta: number): number {
  const diff = target - current;
  if (Math.abs(diff) <= maxDelta) {
    return target;
  }
  return current + Math.sign(diff) * maxDelta;
}

/** Returns `true` if `n` is a positive integer power of two (`1, 2, 4, 8, ...`). */
export function isPowerOfTwo(n: number): boolean {
  if (!Number.isInteger(n) || n <= 0) {
    return false;
  }
  if (n <= 0x80000000) {
    return (n & (n - 1)) === 0;
  }
  return Math.log2(n) % 1 === 0;
}

/**
 * Returns the smallest power of two greater than or equal to `n` (`1` for `n <= 1`).
 * Useful for WebGL/WebGPU texture and buffer sizing.
 */
export function nextPowerOfTwo(n: number): number {
  if (n <= 1) {
    return 1;
  }
  const c = Math.ceil(n);
  if (c <= 0x40000000) {
    let v = c - 1;
    v |= v >> 1;
    v |= v >> 2;
    v |= v >> 4;
    v |= v >> 8;
    v |= v >> 16;
    return v + 1;
  }
  return 2 ** Math.ceil(Math.log2(c));
}
