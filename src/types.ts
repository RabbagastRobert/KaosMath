/** A mutable indexed numeric buffer (e.g. `Float32Array`, `Float64Array`, or `number[]`). */
export interface MutableArrayLike<T> {
  [index: number]: T;
  readonly length: number;
}
