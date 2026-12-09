# KaosMath

Zero-dependency TypeScript math library for 2D/3D game development, WebGL/WebGPU rendering, physics, and ECS architectures.

- **Linear algebra:** `Vec2`, `Vec3`, `Vec4`, `Mat2`, `Mat3`, `Mat4`, `Quat`
- **Transforms:** `Transform2D`, `Transform3D` (TRS composition, inversion, interpolation, point/vector/direction transforms)
- **2D & 3D geometry:** Namespaced `Geometry2D` / `Geometry3D` and direct subpath primitives (`AABB`, `OBB`, `Circle`, `Sphere`, `Capsule`, `OrientedCapsule`, `Ellipse`, `Cylinder`, `OrientedCylinder`, `Cone`, `Plane`, `Frustum`, `Ray`, `Segment`, `Line`, `Triangle`, `Polygon`) plus indexed `TriangleMesh` and 3D Quickhull `ConvexMesh`
- **Intersection queries:** Namespaced `Intersect2D` / `Intersect3D` and tree-shakable subpath functions for containment, overlap, ray, and segment tests
- **Curves & scalars:** Cubic Bézier curves (`Bezier2D`, `Bezier3D`) and GLSL/WGSL-friendly scalar helpers
- **Zero-allocation & ECS ready:** Mutating instance methods, non-mutating static `out`-parameter methods, `STRIDE` constants, interleaved `fromArray`/`toArray`, `fromSoA`/`toSoA`, and structural `Readonly*` / `*Like` interfaces

## Installation

```bash
pnpm add kaosmath
# or
npm install kaosmath
```

KaosMath ships as pure ES modules (`"type": "module"`) with full TypeScript declarations and no runtime dependencies.

## Quick Start

```ts
import { Geometry3D, Intersect3D, Mat4, Vec3, degToRad } from "kaosmath";

// Build a WebGPU reversed-Z camera matrix (near -> 1, far -> 0, infinite far plane)
const view = Mat4.lookAt(new Vec3(0, 3, 8), Vec3.ZERO, Vec3.UP);
const proj = Mat4.perspectiveReversedZO(degToRad(60), 16 / 9, 0.1, Number.POSITIVE_INFINITY);
const viewProj = Mat4.mul(proj, view);

// Extract view frustum and cull a world-space bounding box
const frustum = Geometry3D.Frustum.fromMat4ReversedZO(viewProj);
const box = new Geometry3D.AABB3D(new Vec3(-1, 0, -1), new Vec3(1, 2, 1));
const visible = Intersect3D.frustumIntersectsAABB(frustum, box);

// Zero-allocation raycast into an output vector
const ray = new Geometry3D.Ray3D(new Vec3(0, 1, 5), Vec3.FORWARD);
const hit = new Vec3();
if (Intersect3D.rayIntersectAABB(ray, box, hit)) {
  console.log("Visible:", visible, "Hit:", hit.x, hit.y, hit.z);
}
```

## Subpath Exports

Import from the root package or pull in only the subpaths you need:

| Entrypoint                 | Exports                                                                                                                                                                                               |
| -------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `kaosmath`                 | Full library (`Geometry2D`, `Geometry3D`, `Intersect2D`, and `Intersect3D` exported as namespaces)                                                                                                    |
| `kaosmath/core`            | `EPSILON`, `clamp`, `lerp`, `inverseLerp`, `smoothstep`, `map`, `fract`, `mod`, `step`, `degToRad`, `radToDeg`, `MutableArrayLike`                                                                    |
| `kaosmath/linear`          | `Vec2`, `Vec3`, `Vec4`, `Mat2`, `Mat3`, `Mat4`, `Quat`                                                                                                                                                |
| `kaosmath/transform`       | `Transform2D`, `Transform3D`                                                                                                                                                                          |
| `kaosmath/geometry`        | Namespaced `Geometry2D` and `Geometry3D`                                                                                                                                                              |
| `kaosmath/geometry/2d`     | `AABB2D`, `Capsule2D`, `Circle`, `Ellipse`, `Line2D`, `OBB2D`, `OrientedCapsule2D`, `Polygon`, `Ray2D`, `Segment2D`, `Triangle2D`                                                                     |
| `kaosmath/geometry/3d`     | `AABB3D`, `Capsule3D`, `Cone`, `ConvexMesh`, `Cylinder`, `Frustum`, `Line3D`, `OBB3D`, `OrientedCapsule3D`, `OrientedCylinder`, `Plane`, `Ray3D`, `Segment3D`, `Sphere`, `Triangle3D`, `TriangleMesh` |
| `kaosmath/intersection`    | Namespaced `Intersect2D` and `Intersect3D`                                                                                                                                                            |
| `kaosmath/intersection/2d` | Direct 2D containment, overlap, and ray intersection functions                                                                                                                                        |
| `kaosmath/intersection/3d` | Direct 3D containment, overlap, ray, and segment intersection functions                                                                                                                               |
| `kaosmath/curves`          | `Bezier2D`, `Bezier3D` (cubic Bézier curves)                                                                                                                                                          |

## Coordinate & Math Conventions

All modules follow one consistent set of conventions:

| Convention            | Rule                                                                                                                      |
| --------------------- | ------------------------------------------------------------------------------------------------------------------------- |
| **Coordinate system** | Right-handed, Y-up (`RIGHT = +X`, `UP = +Y`, `FORWARD = -Z` via `Vec3.FORWARD`)                                           |
| **Matrix layout**     | Column-major (`Mat2`, `Mat3`, `Mat4`), post-multiplied column vectors (`M * v`), matching GLSL and WGSL directly          |
| **TRS order**         | `M = T(position) * R(rotation) * S(scale)` in `Transform2D` and `Transform3D`                                             |
| **Angles**            | Radians everywhere (counter-clockwise positive in 2D, right-hand rule in 3D); convert with `degToRad` / `radToDeg`        |
| **Winding order**     | Counter-clockwise (CCW) front-facing triangles (`Triangle2D`, `Triangle3D`, `TriangleMesh`, `ConvexMesh`) and 2D polygons |
| **Planes**            | Hessian normal form `normal · p + constant = 0` (`signedDistance > 0` on the normal side)                                 |
| **Frustums**          | Six outward-facing planes (`signedDistance <= 0` inside); supports infinite far planes (`Frustum.hasInfiniteFar`)         |
| **Inside-solid hits** | Rays and segments starting inside a solid shape return an immediate hit at `t = 0` (`ray.origin` / `segment.start`)       |

## WebGL & WebGPU Rendering

KaosMath provides matching projection matrices and Gribb–Hartmann frustum extractors for all three NDC depth conventions:

| Target API                       | NDC Depth Range                       | Projection Methods                                                             | Frustum Extraction           |
| -------------------------------- | ------------------------------------- | ------------------------------------------------------------------------------ | ---------------------------- |
| **WebGL / OpenGL**               | `[-1, 1]`                             | `Mat4.perspective`, `Mat4.ortho`, `Mat4.frustum`                               | `Frustum.fromMat4`           |
| **WebGPU / Vulkan (standard-Z)** | `[0, 1]`                              | `Mat4.perspectiveZO`, `Mat4.orthoZO`, `Mat4.frustumZO`                         | `Frustum.fromMat4ZO`         |
| **WebGPU / Vulkan (reversed-Z)** | `[1, 0]` (`far = Infinity` supported) | `Mat4.perspectiveReversedZO`, `Mat4.orthoReversedZO`, `Mat4.frustumReversedZO` | `Frustum.fromMat4ReversedZO` |

Additional GPU utilities:

- **Uniform buffer alignment (`std140` / WGSL):** `Vec3.toPaddedArray(out, offset, w)` writes 4 floats (16 bytes), and `Mat3.toPaddedArray` / `Mat3.fromPaddedArray` handle 12-float (48-byte) column-padded 3×3 matrices.
- **Lighting & camera helpers:** `Mat3.normalFromMat4` computes the inverse-transpose normal matrix; `Mat4.lookAt` and `Mat4.targetTo` build camera and object-orientation matrices.
- **Mesh buffers:** `TriangleMesh` and `ConvexMesh` store packed `Float32Array` vertex positions and `Uint32Array` triangle indices, with `getFaceNormals()` and `getVertexNormals()` helpers.

## Zero-Allocation & ECS Patterns

KaosMath is built to run inside frame loops without creating garbage:

- **Dual API:** Instance methods mutate `this` and return `this` for chaining (`a.add(b).normalize()`). Static methods accept an optional `out` parameter so callers can reuse scratch instances (`Vec3.add(a, b, out)`).
- **Interleaved & SoA buffers:** Fixed-size types expose `static readonly STRIDE`, `fromArray(buf, offset)` / `toArray(buf, offset)`, and `fromSoA(...)` / `toSoA(...)`.
- **Structural typing:** All APIs accept `Readonly*` interfaces (`ReadonlyVec3`, `ReadonlyQuat`, `ReadonlyAABB3D`, etc.), so plain objects or third-party math structs can be passed directly without copying.

```ts
import { Vec3 } from "kaosmath/linear";

// Example: integrate positions in a Structure-of-Arrays (SoA) ECS store with zero allocations
function integratePositions(
  count: number,
  px: Float32Array,
  py: Float32Array,
  pz: Float32Array,
  vx: Float32Array,
  vy: Float32Array,
  vz: Float32Array,
  dt: number,
): void {
  const pos = new Vec3();
  const vel = new Vec3();

  for (let i = 0; i < count; i++) {
    pos.fromSoA(px, py, pz, i);
    vel.fromSoA(vx, vy, vz, i);
    pos.addScaled(vel, dt).toSoA(px, py, pz, i);
  }
}
```

## Physics Primitives

Beyond standard vector/matrix math, KaosMath includes lower-level primitives tailored for 2D/3D physics engines:

- **Orientation & joints:** `Quat.integrate` / `Quat.integrateLocal` (exact exponential map with small-angle handling), `Quat.swingTwist` (ragdoll / joint angular limits), `Quat.canonicalize`
- **Inertia & linear systems:** `Mat3.fromSkewSymmetric`, `Mat3.outerProduct`, `Mat3.mulTranspose` (`R * I * R^T`), `Mat3.orthonormalize`, `Mat3.solve`, `Mat4.invertRigid` / `Mat4.invertAffine`
- **Contact frames & convex geometry:** `Vec3.orthonormalBasis`, `Vec3.tripleProduct`, `Vec2.crossScalar` / `Vec2.scalarCross`, `getSupport()` on bounded convex shapes, and `ConvexMesh.fromPoints()` (3D Quickhull)

## Scope & Design Boundaries

KaosMath focuses on math, geometry, and low-level queries rather than full engine subsystems:

- **Boolean & point queries, not full collision resolution:** `Intersect2D` and `Intersect3D` return boolean overlap/containment results and ray/segment hit points (`Vec2 | null`, `Vec3 | null`). Contact manifolds, EPA penetration resolution, and broadphase acceleration structures (BVH, spatial hash, sweep-and-prune) belong in downstream physics or scene packages.
- **Conservative vs exact frustum culling:** `frustumIntersectsSphere`, `frustumIntersectsAABB`, `frustumIntersectsOBB`, `frustumIntersectsCapsule`, and `frustumIntersectsOrientedCapsule` use fast 6-plane conservative culling (zero false negatives, rare false positives outside frustum edges/corners), ideal for rendering. `convexMeshIntersectsFrustum` uses exact 3D GJK.

## Development

```bash
pnpm install
pnpm test          # Run Vitest suite
pnpm typecheck     # Type-check with tsc --noEmit
pnpm lint          # Lint with oxlint
pnpm format:check  # Check formatting with oxfmt
pnpm build         # Emit dist/ (.js and .d.ts)
```

## License

[MIT](LICENSE.md)
