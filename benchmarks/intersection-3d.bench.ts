import { describe, test } from "vitest";

import { AABB3D } from "../src/geometry/3d/AABB3D.js";
import { Capsule3D } from "../src/geometry/3d/Capsule3D.js";
import { ConvexMesh } from "../src/geometry/3d/ConvexMesh.js";
import { Frustum } from "../src/geometry/3d/Frustum.js";
import { OBB3D } from "../src/geometry/3d/OBB3D.js";
import { Ray3D } from "../src/geometry/3d/Ray3D.js";
import { Sphere } from "../src/geometry/3d/Sphere.js";
import { TriangleMesh } from "../src/geometry/3d/TriangleMesh.js";
import { Intersect3D } from "../src/intersection/index.js";
import { GjkDistanceResult3D } from "../src/intersection/3d/gjk.js";
import { RayHit3D } from "../src/intersection/3d/raycast.js";
import { Mat4 } from "../src/linear/Mat4.js";
import { Quat } from "../src/linear/Quat.js";
import { Vec3 } from "../src/linear/Vec3.js";

// Shared test geometries
const obbA = new OBB3D(new Vec3(0, 0, 0), new Vec3(1, 1.5, 2), Quat.fromEuler(0.3, 0.7, -0.2));
const obbBHit = new OBB3D(
  new Vec3(1.2, 0.4, -0.5),
  new Vec3(1, 1, 1),
  Quat.fromEuler(-0.4, 0.2, 0.6),
);
const obbBMiss = new OBB3D(
  new Vec3(5, 0.4, -0.5),
  new Vec3(1, 1, 1),
  Quat.fromEuler(-0.4, 0.2, 0.6),
);

const capsule = new Capsule3D(new Vec3(0.5, -1, 0), new Vec3(0.5, 2, 0), 0.75);
const aabb = new AABB3D(new Vec3(-1, -1, -1), new Vec3(1, 1, 1));
const sphere = new Sphere(new Vec3(0, 0, 0), 1.5);

const convexA = ConvexMesh.fromAABB(aabb);
const convexB = ConvexMesh.fromSphere(new Sphere(new Vec3(3.5, 0.5, 0), 1.0), 12, 8);
const triMesh = TriangleMesh.fromAABB(aabb);

const viewProj = Mat4.mul(
  Mat4.perspectiveReversedZO(Math.PI / 3, 16 / 9, 0.1, Number.POSITIVE_INFINITY),
  Mat4.lookAt(new Vec3(0, 2, 8), Vec3.ZERO, Vec3.UP),
);
const frustum = Frustum.fromMat4ReversedZO(viewProj);

const rayHit = new Ray3D(new Vec3(-5, 0.2, 0.1), new Vec3(1, 0, 0));
const rayMiss = new Ray3D(new Vec3(-5, 10, 0.1), new Vec3(1, 0, 0));

const gjkOut = new GjkDistanceResult3D();
const hitOut = new RayHit3D();

describe("Intersect3D — GJK overlap & distance (zero-alloc)", () => {
  test("GJK overlap & distance queries", async ({ bench }) => {
    await bench.compare(
      bench("gjkIntersects3D (OBB vs OBB, hit)", () => {
        Intersect3D.gjkIntersects3D(obbA, obbBHit);
      }),
      bench("gjkIntersects3D (OBB vs OBB, miss)", () => {
        Intersect3D.gjkIntersects3D(obbA, obbBMiss);
      }),
      bench("gjkDistance3D (OBB vs OBB, separated)", () => {
        Intersect3D.gjkDistance3D(obbA, obbBMiss, gjkOut);
      }),
      bench("gjkDistance3D (ConvexMesh vs ConvexMesh, separated)", () => {
        Intersect3D.gjkDistance3D(convexA, convexB, gjkOut);
      }),
    );
  });
});

describe("Intersect3D — SAT & culling (zero-alloc)", () => {
  test("SAT & frustum culling queries", async ({ bench }) => {
    await bench.compare(
      bench("obbIntersectsOBB (SAT, hit)", () => {
        Intersect3D.obbIntersectsOBB(obbA, obbBHit);
      }),
      bench("obbIntersectsOBB (SAT, miss)", () => {
        Intersect3D.obbIntersectsOBB(obbA, obbBMiss);
      }),
      bench("obbIntersectsCapsule", () => {
        Intersect3D.obbIntersectsCapsule(obbA, capsule);
      }),
      bench("frustumIntersectsAABB (6-plane)", () => {
        Intersect3D.frustumIntersectsAABB(frustum, aabb);
      }),
    );
  });
});

describe("Intersect3D — Raycasts (zero-alloc RayHit3D)", () => {
  test("3D raycast queries", async ({ bench }) => {
    await bench.compare(
      bench("raycastAABB (hit)", () => {
        Intersect3D.raycastAABB(rayHit, aabb, hitOut);
      }),
      bench("raycastAABB (miss)", () => {
        Intersect3D.raycastAABB(rayMiss, aabb, hitOut);
      }),
      bench("raycastSphere (hit)", () => {
        Intersect3D.raycastSphere(rayHit, sphere, hitOut);
      }),
      bench("raycastOBB (hit)", () => {
        Intersect3D.raycastOBB(rayHit, obbA, hitOut);
      }),
      bench("raycastConvexMesh (hit)", () => {
        Intersect3D.raycastConvexMesh(rayHit, convexA, hitOut);
      }),
      bench("raycastTriangleMesh (box, 12 tris, hit)", () => {
        Intersect3D.raycastTriangleMesh(rayHit, triMesh, true, hitOut);
      }),
    );
  });
});
