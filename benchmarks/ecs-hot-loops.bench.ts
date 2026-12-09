import { describe, test } from "vitest";

import { Mat4 } from "../src/linear/Mat4.js";
import { Quat } from "../src/linear/Quat.js";
import { Vec3 } from "../src/linear/Vec3.js";
import { Transform3D } from "../src/transform/Transform3D.js";

const ENTITY_COUNT = 1000;

// Pre-allocated ECS buffers and scratch objects for zero-allocation hot loops
const matABuf = new Float32Array(ENTITY_COUNT * Mat4.STRIDE);
const matBBuf = new Float32Array(ENTITY_COUNT * Mat4.STRIDE);
const matOutBuf = new Float32Array(ENTITY_COUNT * Mat4.STRIDE);
const transformBuf = new Float32Array(ENTITY_COUNT * Transform3D.STRIDE);
const quatABuf = new Float32Array(ENTITY_COUNT * Quat.STRIDE);
const quatBBuf = new Float32Array(ENTITY_COUNT * Quat.STRIDE);
const quatOutBuf = new Float32Array(ENTITY_COUNT * Quat.STRIDE);
const angVelBuf = new Float32Array(ENTITY_COUNT * Vec3.STRIDE);

const scratchMatA = new Mat4();
const scratchMatB = new Mat4();
const scratchMatOut = new Mat4();
const scratchTransform = new Transform3D();
const scratchQuatA = new Quat();
const scratchQuatB = new Quat();
const scratchQuatOut = new Quat();
const scratchAngVel = new Vec3();

// Seed deterministic non-trivial transforms & quaternions
for (let i = 0; i < ENTITY_COUNT; i++) {
  const angle = (i * 0.037) % (Math.PI * 2);
  const qA = Quat.fromAxisAngle(Vec3.UP, angle);
  const qB = Quat.fromAxisAngle(Vec3.RIGHT, angle * 0.5 + 0.3);

  scratchTransform.position.set(i * 0.1, (i % 17) - 8, -i * 0.05);
  scratchTransform.rotation.copy(qA);
  scratchTransform.scale.set(1 + (i % 3) * 0.25, 1, 1);
  scratchTransform.toArray(transformBuf, i * Transform3D.STRIDE);

  scratchTransform.toMat4(scratchMatA);
  scratchMatA.toArray(matABuf, i * Mat4.STRIDE);

  scratchTransform.position.set(-i * 0.02, 1.5, 3);
  scratchTransform.rotation.copy(qB);
  scratchTransform.scale.set(1, 1, 1);
  scratchTransform.toMat4(scratchMatB);
  scratchMatB.toArray(matBBuf, i * Mat4.STRIDE);

  qA.toArray(quatABuf, i * Quat.STRIDE);
  qB.toArray(quatBBuf, i * Quat.STRIDE);

  scratchAngVel.set(0.5, 1.2, -0.3);
  scratchAngVel.toArray(angVelBuf, i * Vec3.STRIDE);
}

const singleMatA = Mat4.fromArray(matABuf, 0);
const singleMatB = Mat4.fromArray(matBBuf, 0);
const singleTransform = Transform3D.fromArray(transformBuf, 0);
const singleQuatA = Quat.fromArray(quatABuf, 0);
const singleQuatB = Quat.fromArray(quatBBuf, 0);
const singleAngVel = new Vec3(0.5, 1.2, -0.3);

describe("ECS hot loops — Mat4.mul", () => {
  test("single and batched ECS Mat4.mul", async ({ bench }) => {
    await bench.compare(
      bench("Mat4.mul (single, zero-alloc out)", () => {
        Mat4.mul(singleMatA, singleMatB, scratchMatOut);
      }),
      bench(`Mat4.mul (${ENTITY_COUNT} entities, Float32Array ECS buffer)`, () => {
        for (let i = 0; i < ENTITY_COUNT; i++) {
          const off = i * Mat4.STRIDE;
          Mat4.fromArray(matABuf, off, scratchMatA);
          Mat4.fromArray(matBBuf, off, scratchMatB);
          Mat4.mul(scratchMatA, scratchMatB, scratchMatOut);
          scratchMatOut.toArray(matOutBuf, off);
        }
      }),
    );
  });
});

describe("ECS hot loops — Transform3D.toMat4", () => {
  test("single and batched ECS Transform3D.toMat4", async ({ bench }) => {
    await bench.compare(
      bench("Transform3D.toMat4 (single, zero-alloc out)", () => {
        singleTransform.toMat4(scratchMatOut);
      }),
      bench(`Transform3D.toMat4 (${ENTITY_COUNT} entities, packed ECS → GPU buffer)`, () => {
        for (let i = 0; i < ENTITY_COUNT; i++) {
          Transform3D.fromArray(transformBuf, i * Transform3D.STRIDE, scratchTransform);
          scratchTransform.toMat4(scratchMatOut);
          scratchMatOut.toArray(matOutBuf, i * Mat4.STRIDE);
        }
      }),
    );
  });
});

describe("ECS hot loops — Quat.slerp & Quat.integrate", () => {
  test("single and batched ECS Quat.slerp & Quat.integrate", async ({ bench }) => {
    await bench.compare(
      bench("Quat.slerp (single, zero-alloc out)", () => {
        Quat.slerp(singleQuatA, singleQuatB, 0.35, scratchQuatOut);
      }),
      bench(`Quat.slerp (${ENTITY_COUNT} entities, Float32Array ECS buffer)`, () => {
        for (let i = 0; i < ENTITY_COUNT; i++) {
          const off = i * Quat.STRIDE;
          Quat.fromArray(quatABuf, off, scratchQuatA);
          Quat.fromArray(quatBBuf, off, scratchQuatB);
          Quat.slerp(scratchQuatA, scratchQuatB, 0.35, scratchQuatOut);
          scratchQuatOut.toArray(quatOutBuf, off);
        }
      }),
      bench("Quat.integrate (single, zero-alloc out)", () => {
        Quat.integrate(singleQuatA, singleAngVel, 1 / 60, scratchQuatOut);
      }),
      bench(`Quat.integrate (${ENTITY_COUNT} entities, physics step)`, () => {
        const dt = 1 / 60;
        for (let i = 0; i < ENTITY_COUNT; i++) {
          const qOff = i * Quat.STRIDE;
          const vOff = i * Vec3.STRIDE;
          Quat.fromArray(quatABuf, qOff, scratchQuatA);
          Vec3.fromArray(angVelBuf, vOff, scratchAngVel);
          Quat.integrate(scratchQuatA, scratchAngVel, dt, scratchQuatOut);
          scratchQuatOut.toArray(quatOutBuf, qOff);
        }
      }),
    );
  });
});
