import type { Quat, TrackState, Vec3 } from '../types';
import { quatFromEuler, quatToEuler } from './quaternion';

/**
 * Pure wheel encoder differential-drive odometry (no IMU).
 * Computes planar (X, Z) pose + yaw from left and right encoder tick deltas.
 * Cannot observe vertical elevation on slopes and drifts under wheel slip.
 */
export class WheelOdometry {
  private position: Vec3 = { x: 0, y: 0, z: 0 };
  private velocity: Vec3 = { x: 0, y: 0, z: 0 };
  private yaw = 0;
  private pitch = 0;
  private roll = 0;
  private travelledDistance = 0;

  private wheelRadius: number;
  private wheelTrack: number;
  private encoderCpr: number;

  constructor(wheelRadius = 0.065, wheelTrack = 0.25, encoderCpr = 1024) {
    this.wheelRadius = wheelRadius;
    this.wheelTrack = wheelTrack;
    this.encoderCpr = encoderCpr;
  }

  public setParameters(wheelRadius: number, wheelTrack: number, encoderCpr: number): void {
    this.wheelRadius = wheelRadius;
    this.wheelTrack = wheelTrack;
    this.encoderCpr = encoderCpr;
  }

  public reset(initialPosition: Vec3 = { x: 0, y: 0, z: 0 }, initialOrientation?: Quat): void {
    this.position = { ...initialPosition };
    this.velocity = { x: 0, y: 0, z: 0 };
    if (initialOrientation) {
      const e = quatToEuler(initialOrientation);
      this.yaw = e.yaw;
      this.pitch = e.pitch;
      this.roll = e.roll;
    } else {
      this.yaw = 0;
      this.pitch = 0;
      this.roll = 0;
    }
    this.travelledDistance = 0;
  }

  public update(leftDeltaTicks: number, rightDeltaTicks: number, dt: number): {
    track: TrackState;
    leftVel: number;
    rightVel: number;
    linearVel: number;
    yawRate: number;
  } {
    if (!Number.isFinite(dt) || dt <= 0) {
      return {
        track: this.getState(),
        leftVel: 0,
        rightVel: 0,
        linearVel: 0,
        yawRate: 0,
      };
    }

    const metersPerTick = (2 * Math.PI * this.wheelRadius) / Math.max(1, this.encoderCpr);
    const dsL = leftDeltaTicks * metersPerTick;
    const dsR = rightDeltaTicks * metersPerTick;

    const ds = 0.5 * (dsL + dsR);
    // Turning left (+Y CCW) means right wheel moves faster than left wheel
    const dYaw = (dsR - dsL) / Math.max(0.05, this.wheelTrack);

    const midYaw = this.yaw + 0.5 * dYaw;
    const dx = ds * Math.sin(midYaw);
    const dz = ds * Math.cos(midYaw);

    this.position = {
      x: this.position.x + dx,
      y: this.position.y,
      z: this.position.z + dz,
    };
    this.yaw += dYaw;
    this.velocity = { x: dx / dt, y: 0, z: dz / dt };
    this.travelledDistance += Math.abs(ds);

    return {
      track: this.getState(),
      leftVel: dsL / dt,
      rightVel: dsR / dt,
      linearVel: ds / dt,
      yawRate: dYaw / dt,
    };
  }

  public getState(): TrackState {
    const q = quatFromEuler(this.roll, this.pitch, this.yaw);
    return {
      position: { ...this.position },
      velocity: { ...this.velocity },
      orientation: q,
      euler: quatToEuler(q),
      travelledDistance: this.travelledDistance,
    };
  }
}
