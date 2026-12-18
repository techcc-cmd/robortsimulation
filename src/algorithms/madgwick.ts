import type { MadgwickConfig, MadgwickOutput, Quat, Vec3 } from '../types';
import {
  DEG_TO_RAD,
  RAD_TO_DEG,
  clamp,
  quatIdentity,
  quatIntegrateGyro,
  quatIsFinite,
  quatNormalize,
  quatRotateVec,
  quatToEuler,
} from './quaternion';

export const DEFAULT_MADGWICK_CONFIG: MadgwickConfig = {
  beta: 0.06,
  magDisturbanceNormTolerance: 0.25, // 25% deviation from Earth field magnitude
  magDipAngleToleranceDeg: 25,
  useMagnetometer: true,
};

/**
 * Computes Madgwick gradient-descent step (f and J^T * f) for our Y-up convention:
 * - World stationary specific force (gravity reaction) = [0, 1, 0].
 * - World magnetic reference vector = bRef (normalized horizontal + vertical).
 */
export function computeMadgwickGradient(
  q: Quat,
  aHat: Vec3,
  mHat: Vec3 | null,
  bRef: Vec3 | null,
): { grad: Quat; costSq: number } {
  const { w: q0, x: q1, y: q2, z: q3 } = q;

  // f_g = R(q)^T * [0, 1, 0]^T - aHat
  const fg0 = 2 * (q1 * q2 + q0 * q3) - aHat.x;
  const fg1 = q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3 - aHat.y;
  const fg2 = 2 * (q2 * q3 - q0 * q1) - aHat.z;

  // J_g^T * f_g
  let gw = 2 * q3 * fg0 + 2 * q0 * fg1 - 2 * q1 * fg2;
  let gx = 2 * q2 * fg0 - 2 * q1 * fg1 - 2 * q0 * fg2;
  let gy = 2 * q1 * fg0 + 2 * q2 * fg1 + 2 * q3 * fg2;
  let gz = 2 * q0 * fg0 - 2 * q3 * fg1 + 2 * q2 * fg2;

  let costSq = fg0 * fg0 + fg1 * fg1 + fg2 * fg2;

  if (mHat !== null && bRef !== null) {
    const bx = bRef.x;
    const by = bRef.y;
    const bz = bRef.z;

    // Columns of R(q)^T
    const c1x = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
    const c1y = 2 * (q1 * q2 - q0 * q3);
    const c1z = 2 * (q1 * q3 + q0 * q2);

    const c2x = 2 * (q1 * q2 + q0 * q3);
    const c2y = q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3;
    const c2z = 2 * (q2 * q3 - q0 * q1);

    const c3x = 2 * (q1 * q3 - q0 * q2);
    const c3y = 2 * (q2 * q3 + q0 * q1);
    const c3z = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    const fb0 = bx * c1x + by * c2x + bz * c3x - mHat.x;
    const fb1 = bx * c1y + by * c2y + bz * c3y - mHat.y;
    const fb2 = bx * c1z + by * c2z + bz * c3z - mHat.z;

    costSq += fb0 * fb0 + fb1 * fb1 + fb2 * fb2;

    // Derivatives of R(q)^T * bRef w.r.t. [q0, q1, q2, q3]
    const d0_w = 2 * (bx * q0 + by * q3 - bz * q2);
    const d0_x = 2 * (bx * q1 + by * q2 + bz * q3);
    const d0_y = 2 * (-bx * q2 + by * q1 - bz * q0);
    const d0_z = 2 * (-bx * q3 + by * q0 + bz * q1);

    const d1_w = 2 * (-bx * q3 + by * q0 + bz * q1);
    const d1_x = 2 * (bx * q2 - by * q1 + bz * q0);
    const d1_y = 2 * (bx * q1 + by * q2 + bz * q3);
    const d1_z = 2 * (-bx * q0 - by * q3 + bz * q2);

    const d2_w = 2 * (bx * q2 - by * q1 + bz * q0);
    const d2_x = 2 * (bx * q3 - by * q0 - bz * q1);
    const d2_y = 2 * (bx * q0 + by * q3 - bz * q2);
    const d2_z = 2 * (bx * q1 + by * q2 + bz * q3);

    gw += d0_w * fb0 + d1_w * fb1 + d2_w * fb2;
    gx += d0_x * fb0 + d1_x * fb1 + d2_x * fb2;
    gy += d0_y * fb0 + d1_y * fb1 + d2_y * fb2;
    gz += d0_z * fb0 + d1_z * fb1 + d2_z * fb2;
  }

  return { grad: { w: gw, x: gx, y: gy, z: gz }, costSq };
}

function isFiniteVec3(v: Vec3): boolean {
  return Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.z);
}

export class MadgwickFilter {
  private q: Quat = quatIdentity();
  private rawGyroQ: Quat = quatIdentity();
  private config: MadgwickConfig;
  private earthMagField: Vec3;
  private expectedMagNorm: number;
  private expectedMagUnitY: number;
  private expectedHorizDir: { x: number; z: number };

  constructor(
    earthMagField: Vec3 = { x: 0, y: -38, z: 22 },
    config: Partial<MadgwickConfig> = {},
  ) {
    this.config = { ...DEFAULT_MADGWICK_CONFIG, ...config };
    this.earthMagField = { ...earthMagField };
    const norm = Math.hypot(earthMagField.x, earthMagField.y, earthMagField.z);
    this.expectedMagNorm = norm > 1e-6 ? norm : 43.9;
    this.expectedMagUnitY = norm > 1e-6 ? earthMagField.y / norm : -0.865;
    const horiz = Math.hypot(earthMagField.x, earthMagField.z);
    this.expectedHorizDir =
      horiz > 1e-6 ? { x: earthMagField.x / horiz, z: earthMagField.z / horiz } : { x: 0, z: 1 };
  }

  public setConfig(config: Partial<MadgwickConfig>): void {
    this.config = { ...this.config, ...config };
  }

  public setEarthMagneticField(earthMagField: Vec3): void {
    this.earthMagField = { ...earthMagField };
    const norm = Math.hypot(earthMagField.x, earthMagField.y, earthMagField.z);
    this.expectedMagNorm = norm > 1e-6 ? norm : 43.9;
    this.expectedMagUnitY = norm > 1e-6 ? earthMagField.y / norm : -0.865;
    const horiz = Math.hypot(earthMagField.x, earthMagField.z);
    this.expectedHorizDir =
      horiz > 1e-6 ? { x: earthMagField.x / horiz, z: earthMagField.z / horiz } : { x: 0, z: 1 };
  }

  public reset(initialOrientation: Quat = quatIdentity()): void {
    this.q = quatIsFinite(initialOrientation) ? quatNormalize(initialOrientation) : quatIdentity();
    this.rawGyroQ = { ...this.q };
  }

  public getQuaternion(): Quat {
    return { ...this.q };
  }

  public getRawGyroQuaternion(): Quat {
    return { ...this.rawGyroQ };
  }

  /**
   * Executes one Madgwick AHRS update step.
   * Gyroscope (rad/s), Accelerometer (m/s^2), Magnetometer (uT), dt (s).
   */
  public update(
    gyro: Vec3,
    accel: Vec3,
    mag: Vec3 | null,
    dt: number,
  ): MadgwickOutput {
    if (!Number.isFinite(dt) || dt <= 0) {
      return this.buildOutput(false, 0);
    }

    const validGyro = isFiniteVec3(gyro);
    const gx = validGyro ? gyro.x : 0;
    const gy = validGyro ? gyro.y : 0;
    const gz = validGyro ? gyro.z : 0;

    // Track unassisted raw gyro integration separately for drift comparison
    if (validGyro) {
      this.rawGyroQ = quatIntegrateGyro(this.rawGyroQ, { x: gx, y: gy, z: gz }, dt);
    }

    // Quaternion rate of change from gyroscope: qDot = 0.5 * q (*) [0, gx, gy, gz]
    const { w: q0, x: q1, y: q2, z: q3 } = this.q;
    let qDotW = 0.5 * (-q1 * gx - q2 * gy - q3 * gz);
    let qDotX = 0.5 * (q0 * gx + q2 * gz - q3 * gy);
    let qDotY = 0.5 * (q0 * gy - q1 * gz + q3 * gx);
    let qDotZ = 0.5 * (q0 * gz + q1 * gy - q2 * gx);

    let magReliable = false;
    let magDisturbanceMagnitude = 0;

    const validAccel = isFiniteVec3(accel);
    const accelNorm = validAccel ? Math.hypot(accel.x, accel.y, accel.z) : 0;

    if (validAccel && accelNorm > 1e-6) {
      const aHat: Vec3 = {
        x: accel.x / accelNorm,
        y: accel.y / accelNorm,
        z: accel.z / accelNorm,
      };

      let mHat: Vec3 | null = null;
      let bRef: Vec3 | null = null;

      if (this.config.useMagnetometer && mag !== null && isFiniteVec3(mag)) {
        const magNorm = Math.hypot(mag.x, mag.y, mag.z);
        magDisturbanceMagnitude = Math.abs(magNorm - this.expectedMagNorm);
        const relNormDiff = magDisturbanceMagnitude / this.expectedMagNorm;

        if (magNorm > 1e-6 && relNormDiff <= this.config.magDisturbanceNormTolerance) {
          const mUnit: Vec3 = {
            x: mag.x / magNorm,
            y: mag.y / magNorm,
            z: mag.z / magNorm,
          };
          // Rotate body mag into current estimated world frame to build bRef and check dip angle
          const h = quatRotateVec(this.q, mUnit);
          const expectedDip = Math.asin(clamp(this.expectedMagUnitY, -1, 1)) * RAD_TO_DEG;
          const measuredDip = Math.asin(clamp(h.y, -1, 1)) * RAD_TO_DEG;
          const dipDiffDeg = Math.abs(measuredDip - expectedDip);

          if (dipDiffDeg <= this.config.magDipAngleToleranceDeg) {
            const horizMag = Math.hypot(h.x, h.z);
            bRef = {
              x: horizMag * this.expectedHorizDir.x,
              y: h.y,
              z: horizMag * this.expectedHorizDir.z,
            };
            mHat = mUnit;
            magReliable = true;
          }
        }
      }

      const { grad } = computeMadgwickGradient(this.q, aHat, mHat, bRef);
      const gradNorm = Math.hypot(grad.w, grad.x, grad.y, grad.z);

      if (Number.isFinite(gradNorm) && gradNorm > 1e-12) {
        const invGradNorm = 1 / gradNorm;
        const beta = Math.max(0, this.config.beta);
        qDotW -= beta * grad.w * invGradNorm;
        qDotX -= beta * grad.x * invGradNorm;
        qDotY -= beta * grad.y * invGradNorm;
        qDotZ -= beta * grad.z * invGradNorm;
      }
    }

    const nextQ: Quat = {
      w: q0 + qDotW * dt,
      x: q1 + qDotX * dt,
      y: q2 + qDotY * dt,
      z: q3 + qDotZ * dt,
    };

    if (quatIsFinite(nextQ)) {
      this.q = quatNormalize(nextQ);
    }

    return this.buildOutput(magReliable, magDisturbanceMagnitude);
  }

  /**
   * Computes nominal expected magnetic magnitude for diagnostics.
   */
  public getExpectedMagNorm(): number {
    return this.expectedMagNorm;
  }

  public getEarthMagField(): Vec3 {
    return { ...this.earthMagField };
  }

  private buildOutput(magReliable: boolean, magDisturbanceMagnitude: number): MadgwickOutput {
    return {
      quaternion: { ...this.q },
      euler: quatToEuler(this.q),
      magReliable,
      magDisturbanceMagnitude,
      rawGyroQuaternion: { ...this.rawGyroQ },
      rawGyroEuler: quatToEuler(this.rawGyroQ),
    };
  }
}

export function radToDeg(rad: number): number {
  return rad * RAD_TO_DEG;
}

export function degToRad(deg: number): number {
  return deg * DEG_TO_RAD;
}
