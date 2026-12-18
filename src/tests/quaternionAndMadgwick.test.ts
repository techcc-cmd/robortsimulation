import { describe, expect, it } from 'vitest';
import {
  MadgwickFilter,
  computeMadgwickGradient,
} from '../algorithms/madgwick';
import {
  DEG_TO_RAD,
  RAD_TO_DEG,
  quatAngularDistance,
  quatFromEuler,
  quatInvRotateVec,
  quatNorm,
  quatToEuler,
} from '../algorithms/quaternion';

describe('Quaternion & Madgwick AHRS Filter', () => {
  it('performs accurate Euler <-> Quaternion round trips', () => {
    const cases = [
      { r: 0, p: 0, y: 0 },
      { r: 0.25, p: -0.18, y: 0.9 },
      { r: -0.4, p: 0.35, y: -2.1 },
    ];
    for (const c of cases) {
      const q = quatFromEuler(c.r, c.p, c.y);
      const e = quatToEuler(q);
      expect(e.roll).toBeCloseTo(c.r, 5);
      expect(e.pitch).toBeCloseTo(c.p, 5);
      expect(e.yaw).toBeCloseTo(c.y, 5);
    }
  });

  it('matches analytical Madgwick objective gradient against numerical finite differences', () => {
    const q = quatFromEuler(0.15, -0.22, 0.65);
    const aHat = { x: 0.12, y: 0.95, z: -0.28 };
    const aLen = Math.hypot(aHat.x, aHat.y, aHat.z);
    aHat.x /= aLen;
    aHat.y /= aLen;
    aHat.z /= aLen;

    const mHat = { x: -0.4, y: -0.75, z: 0.52 };
    const mLen = Math.hypot(mHat.x, mHat.y, mHat.z);
    mHat.x /= mLen;
    mHat.y /= mLen;
    mHat.z /= mLen;

    const bRef = { x: 0.1, y: -0.82, z: 0.56 };

    const { grad } = computeMadgwickGradient(q, aHat, mHat, bRef);

    // Note: cost(q) = 0.5 * costSq, so d(cost)/dq = J^T * f = grad!
    const eps = 1e-6;
    const keys = ['w', 'x', 'y', 'z'] as const;
    for (const k of keys) {
      const qPlus = { ...q, [k]: q[k] + eps };
      const qMinus = { ...q, [k]: q[k] - eps };
      const cPlus = 0.5 * computeMadgwickGradient(qPlus, aHat, mHat, bRef).costSq;
      const cMinus = 0.5 * computeMadgwickGradient(qMinus, aHat, mHat, bRef).costSq;
      const numDeriv = (cPlus - cMinus) / (2 * eps);
      expect(grad[k]).toBeCloseTo(numDeriv, 5);
    }
  });

  it('maintains stationary level orientation and unit quaternion norm', () => {
    const earthMag = { x: 0, y: -38, z: 22 };
    const filter = new MadgwickFilter(earthMag, { beta: 0.08 });

    for (let i = 0; i < 500; i++) {
      const out = filter.update({ x: 0, y: 0, z: 0 }, { x: 0, y: 9.80665, z: 0 }, earthMag, 0.01);
      expect(quatNorm(out.quaternion)).toBeCloseTo(1.0, 6);
      expect(out.magReliable).toBe(true);
    }

    const final = filter.getQuaternion();
    expect(quatAngularDistance(final, { w: 1, x: 0, y: 0, z: 0 })).toBeLessThan(1e-4);
  });

  it('converges to tilted stationary orientation from identity using gravity + mag', () => {
    const earthMag = { x: 0, y: -38, z: 22 };
    const trueQ = quatFromEuler(8 * DEG_TO_RAD, 14 * DEG_TO_RAD, 30 * DEG_TO_RAD);
    const accelBody = quatInvRotateVec(trueQ, { x: 0, y: 9.80665, z: 0 });
    const magBody = quatInvRotateVec(trueQ, earthMag);

    const filter = new MadgwickFilter(earthMag, { beta: 0.25 });
    for (let i = 0; i < 1500; i++) {
      filter.update({ x: 0, y: 0, z: 0 }, accelBody, magBody, 0.01);
    }

    const errDeg = quatAngularDistance(filter.getQuaternion(), trueQ) * RAD_TO_DEG;
    expect(errDeg).toBeLessThan(1.0);
  });

  it('tracks constant angular velocity and a known 90-degree yaw rotation', () => {
    const earthMag = { x: 0, y: -38, z: 22 };
    const filter = new MadgwickFilter(earthMag, { beta: 0.06 });

    const yawRate = Math.PI / 2; // 90 deg/s
    const dt = 0.01;
    let trueYaw = 0;

    for (let i = 0; i < 100; i++) {
      // Mid-step reference orientation so accel/mag match continuous integration over [t, t+dt]
      const qTrue = quatFromEuler(0, 0, trueYaw + 0.5 * yawRate * dt);
      const accelBody = quatInvRotateVec(qTrue, { x: 0, y: 9.80665, z: 0 });
      const magBody = quatInvRotateVec(qTrue, earthMag);
      filter.update({ x: 0, y: yawRate, z: 0 }, accelBody, magBody, dt);
      trueYaw += yawRate * dt;
    }

    const euler = quatToEuler(filter.getQuaternion());
    expect(Math.abs(euler.yaw * RAD_TO_DEG - 90)).toBeLessThan(1.0);
    expect(Math.abs(euler.roll * RAD_TO_DEG)).toBeLessThan(1.0);
    expect(Math.abs(euler.pitch * RAD_TO_DEG)).toBeLessThan(1.0);
  });

  it('handles NaN, Infinity, and zero-length sensor vectors without corrupting state', () => {
    const earthMag = { x: 0, y: -38, z: 22 };
    const filter = new MadgwickFilter(earthMag);

    filter.update({ x: NaN, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, 0.01);
    const out1 = filter.update(
      { x: 0, y: Infinity, z: 0 },
      { x: 0, y: 9.81, z: 0 },
      { x: NaN, y: 0, z: 0 },
      0.01,
    );

    expect(Number.isFinite(out1.quaternion.w)).toBe(true);
    expect(quatNorm(out1.quaternion)).toBeCloseTo(1.0, 6);
    expect(out1.magReliable).toBe(false);
  });

  it('detects magnetic disturbance and falls back to 6-DOF IMU mode without corrupting heading', () => {
    const earthMag = { x: 0, y: -38, z: 22 };
    const filter = new MadgwickFilter(earthMag, {
      beta: 0.1,
      magDisturbanceNormTolerance: 0.2,
    });

    // Apply severe magnetic spike in body frame while stationary
    const disturbedMag = { x: 180, y: -40, z: -110 };
    for (let i = 0; i < 200; i++) {
      const out = filter.update({ x: 0, y: 0, z: 0 }, { x: 0, y: 9.80665, z: 0 }, disturbedMag, 0.01);
      expect(out.magReliable).toBe(false);
    }

    const euler = quatToEuler(filter.getQuaternion());
    expect(Math.abs(euler.yaw * RAD_TO_DEG)).toBeLessThan(0.5);
  });
});
