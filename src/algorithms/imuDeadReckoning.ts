import type { Quat, TrackState, Vec3 } from '../types';
import { GRAVITY_WORLD } from './extendedKalmanFilter';
import { quatIdentity, quatIntegrateGyro, quatRotateVec, quatToEuler } from './quaternion';

/**
 * Pure IMU-only dead reckoning (no encoder aiding, no ZUPT, no magnetometer stabilization).
 * Demonstrates classic quadratic/cubic position drift under gyro bias/noise and gravity leakage.
 */
export class ImuDeadReckoning {
  private position: Vec3 = { x: 0, y: 0, z: 0 };
  private velocity: Vec3 = { x: 0, y: 0, z: 0 };
  private orientation: Quat = quatIdentity();
  private travelledDistance = 0;

  public reset(initialPosition: Vec3 = { x: 0, y: 0, z: 0 }, initialOrientation: Quat = quatIdentity()): void {
    this.position = { ...initialPosition };
    this.velocity = { x: 0, y: 0, z: 0 };
    this.orientation = { ...initialOrientation };
    this.travelledDistance = 0;
  }

  public update(gyro: Vec3, accel: Vec3, dt: number): TrackState {
    if (
      !Number.isFinite(dt) ||
      dt <= 0 ||
      !Number.isFinite(gyro.x) ||
      !Number.isFinite(gyro.y) ||
      !Number.isFinite(gyro.z) ||
      !Number.isFinite(accel.x) ||
      !Number.isFinite(accel.y) ||
      !Number.isFinite(accel.z)
    ) {
      return this.getState();
    }

    this.orientation = quatIntegrateGyro(this.orientation, gyro, dt);
    const aRot = quatRotateVec(this.orientation, accel);
    const ax = aRot.x + GRAVITY_WORLD.x;
    const ay = aRot.y + GRAVITY_WORLD.y;
    const az = aRot.z + GRAVITY_WORLD.z;

    const dx = this.velocity.x * dt + 0.5 * ax * dt * dt;
    const dy = this.velocity.y * dt + 0.5 * ay * dt * dt;
    const dz = this.velocity.z * dt + 0.5 * az * dt * dt;

    this.position = {
      x: this.position.x + dx,
      y: this.position.y + dy,
      z: this.position.z + dz,
    };

    this.velocity = {
      x: this.velocity.x + ax * dt,
      y: this.velocity.y + ay * dt,
      z: this.velocity.z + az * dt,
    };

    this.travelledDistance += Math.hypot(dx, dy, dz);
    return this.getState();
  }

  public getState(): TrackState {
    return {
      position: { ...this.position },
      velocity: { ...this.velocity },
      orientation: { ...this.orientation },
      euler: quatToEuler(this.orientation),
      travelledDistance: this.travelledDistance,
    };
  }
}
