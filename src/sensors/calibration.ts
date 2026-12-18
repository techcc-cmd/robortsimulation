import type {
  CalibrationMode,
  CalibrationStatus,
  Quat,
  SensorPacket,
  Vec3,
} from '../types';
import {
  quatFromEuler,
  quatIdentity,
  quatToEuler,
} from '../algorithms/quaternion';

const GRAVITY_MAG = 9.80665;

export class SensorCalibrator {
  private status: CalibrationStatus;

  private sumAccel: Vec3 = { x: 0, y: 0, z: 0 };
  private sumAccelSq: Vec3 = { x: 0, y: 0, z: 0 };
  private sumGyro: Vec3 = { x: 0, y: 0, z: 0 };
  private sumGyroSq: Vec3 = { x: 0, y: 0, z: 0 };
  private sumMag: Vec3 = { x: 0, y: 0, z: 0 };
  private magMin: Vec3 = { x: Infinity, y: Infinity, z: Infinity };
  private magMax: Vec3 = { x: -Infinity, y: -Infinity, z: -Infinity };
  private encoderTicksMoved = 0;

  constructor() {
    this.status = this.createDefaultStatus();
  }

  private createDefaultStatus(): CalibrationStatus {
    const q = quatIdentity();
    return {
      phase: 'idle',
      mode: 'stationary',
      progress: 0,
      sampleCount: 0,
      targetSamples: 300,
      durationSec: 3.0,
      gyroBias: { x: 0, y: 0, z: 0 },
      accelBias: { x: 0, y: 0, z: 0 },
      initialOrientation: q,
      initialEuler: quatToEuler(q),
      accelNoiseStd: { x: 0, y: 0, z: 0 },
      gyroNoiseStd: { x: 0, y: 0, z: 0 },
      magHardIronOffset: { x: 0, y: 0, z: 0 },
      magCalibrated: false,
      encoderLeftOffset: 0,
      encoderRightOffset: 0,
      warnings: [],
      hasValidStationaryCal: false,
    };
  }

  public reset(): void {
    this.status = this.createDefaultStatus();
    this.clearAccumulators();
  }

  private clearAccumulators(): void {
    this.sumAccel = { x: 0, y: 0, z: 0 };
    this.sumAccelSq = { x: 0, y: 0, z: 0 };
    this.sumGyro = { x: 0, y: 0, z: 0 };
    this.sumGyroSq = { x: 0, y: 0, z: 0 };
    this.sumMag = { x: 0, y: 0, z: 0 };
    this.magMin = { x: Infinity, y: Infinity, z: Infinity };
    this.magMax = { x: -Infinity, y: -Infinity, z: -Infinity };
    this.encoderTicksMoved = 0;
  }

  public start(mode: CalibrationMode, durationSec: number, sampleRateHz: number): void {
    this.clearAccumulators();
    const targetSamples = Math.max(20, Math.round(durationSec * sampleRateHz));
    this.status = {
      ...this.status,
      phase: 'calibrating',
      mode,
      progress: 0,
      sampleCount: 0,
      targetSamples,
      durationSec,
      warnings: [],
    };
  }

  public getStatus(): CalibrationStatus {
    return {
      ...this.status,
      gyroBias: { ...this.status.gyroBias },
      accelBias: { ...this.status.accelBias },
      initialOrientation: { ...this.status.initialOrientation },
      initialEuler: { ...this.status.initialEuler },
      accelNoiseStd: { ...this.status.accelNoiseStd },
      gyroNoiseStd: { ...this.status.gyroNoiseStd },
      magHardIronOffset: { ...this.status.magHardIronOffset },
      warnings: [...this.status.warnings],
    };
  }

  /**
   * Feeds a raw SensorPacket into the active calibration session.
   * Returns true on the exact step when calibration finishes.
   */
  public processPacket(packet: SensorPacket): boolean {
    if (this.status.phase !== 'calibrating') {
      return false;
    }

    const { accelerometer: a, gyroscope: g, magnetometer: m, encoder: enc } = packet;
    this.status.sampleCount += 1;

    if (this.status.mode === 'stationary') {
      this.sumAccel.x += a.x;
      this.sumAccel.y += a.y;
      this.sumAccel.z += a.z;
      this.sumAccelSq.x += a.x * a.x;
      this.sumAccelSq.y += a.y * a.y;
      this.sumAccelSq.z += a.z * a.z;

      this.sumGyro.x += g.x;
      this.sumGyro.y += g.y;
      this.sumGyro.z += g.z;
      this.sumGyroSq.x += g.x * g.x;
      this.sumGyroSq.y += g.y * g.y;
      this.sumGyroSq.z += g.z * g.z;

      this.sumMag.x += m.x;
      this.sumMag.y += m.y;
      this.sumMag.z += m.z;
      this.encoderTicksMoved += Math.abs(enc.leftDelta) + Math.abs(enc.rightDelta);

      if (this.status.sampleCount === 1) {
        this.status.encoderLeftOffset = enc.leftTicks;
        this.status.encoderRightOffset = enc.rightTicks;
      }
    } else {
      // Multi-orientation magnetometer hard-iron min/max collection
      this.magMin.x = Math.min(this.magMin.x, m.x);
      this.magMin.y = Math.min(this.magMin.y, m.y);
      this.magMin.z = Math.min(this.magMin.z, m.z);
      this.magMax.x = Math.max(this.magMax.x, m.x);
      this.magMax.y = Math.max(this.magMax.y, m.y);
      this.magMax.z = Math.max(this.magMax.z, m.z);
    }

    this.status.progress = Math.min(1, this.status.sampleCount / this.status.targetSamples);

    if (this.status.sampleCount >= this.status.targetSamples) {
      this.finalize(packet);
      return true;
    }

    return false;
  }

  private finalize(lastPacket: SensorPacket): void {
    const n = Math.max(1, this.status.sampleCount);
    const warnings: string[] = [];

    if (this.status.mode === 'stationary') {
      const meanGyro: Vec3 = {
        x: this.sumGyro.x / n,
        y: this.sumGyro.y / n,
        z: this.sumGyro.z / n,
      };
      const meanAccel: Vec3 = {
        x: this.sumAccel.x / n,
        y: this.sumAccel.y / n,
        z: this.sumAccel.z / n,
      };

      const std = (sum: number, sumSq: number): number =>
        Math.sqrt(Math.max(0, sumSq / n - (sum / n) ** 2));

      const gyroNoiseStd: Vec3 = {
        x: std(this.sumGyro.x, this.sumGyroSq.x),
        y: std(this.sumGyro.y, this.sumGyroSq.y),
        z: std(this.sumGyro.z, this.sumGyroSq.z),
      };
      const accelNoiseStd: Vec3 = {
        x: std(this.sumAccel.x, this.sumAccelSq.x),
        y: std(this.sumAccel.y, this.sumAccelSq.y),
        z: std(this.sumAccel.z, this.sumAccelSq.z),
      };

      const gyroStdNorm = Math.hypot(gyroNoiseStd.x, gyroNoiseStd.y, gyroNoiseStd.z);
      const accelStdNorm = Math.hypot(accelNoiseStd.x, accelNoiseStd.y, accelNoiseStd.z);
      const motionDetected =
        this.encoderTicksMoved > 2 || gyroStdNorm > 0.12 || accelStdNorm > 0.5;

      if (motionDetected) {
        warnings.push(
          'Motion detected during stationary calibration; bias estimate may be inaccurate. Keep robot stationary and recalibrate.',
        );
      }

      warnings.push(
        'Single stationary calibration cannot resolve magnetometer hard-iron or soft-iron distortion; use multi-orientation mag calibration if needed.',
      );

      // Estimate roll/pitch from gravity vector (known level reference when stationary at start)
      const accelNorm = Math.hypot(meanAccel.x, meanAccel.y, meanAccel.z);
      let initRoll = 0;
      let initPitch = 0;
      if (accelNorm > 1e-3) {
        // Stationary body specific force = R^T * [0, +g, 0] = [cos(p)sin(r), cos(p)cos(r), sin(p)] * g?
        // Wait: R_y(y)*R_x(-p)*R_z(r) -> row 1 of R is [cos(p)sin(r), cos(p)cos(r), sin(p)]
        // Wait: R_x(-p)*R_z(r) row 1 is [cos(p)sin(r), cos(p)cos(r), sin(p)], and our a_y = g * cos(p)cos(r), a_z = g * sin(p)
        //Wait let's verify: R_x(-p) = [[1,0,0],[0,cos p, sin p],[0,-sin p, cos p]]!
        //So R^T * [0, 1, 0]^T = row 1 of R = [cos p sin r, cos p cos r, sin p]!
        initPitch = Math.asin(Math.max(-1, Math.min(1, meanAccel.z / accelNorm)));
        initRoll = Math.atan2(meanAccel.x, meanAccel.y);
      }

      const initQ: Quat = quatFromEuler(initRoll, initPitch, 0);

      // Under known level initial pose [0, +9.80665, 0], accelerometer bias is mean - [0, g, 0]
      const accelBias: Vec3 = motionDetected
        ? this.status.accelBias
        : {
            x: meanAccel.x,
            y: meanAccel.y - GRAVITY_MAG,
            z: meanAccel.z,
          };

      this.status = {
        ...this.status,
        phase: motionDetected ? 'warning' : 'complete',
        progress: 1,
        gyroBias: motionDetected ? this.status.gyroBias : meanGyro,
        accelBias,
        initialOrientation: initQ,
        initialEuler: quatToEuler(initQ),
        accelNoiseStd,
        gyroNoiseStd,
        encoderLeftOffset: lastPacket.encoder.leftTicks,
        encoderRightOffset: lastPacket.encoder.rightTicks,
        warnings,
        hasValidStationaryCal: !motionDetected,
      };
    } else {
      // Multi-orientation magnetometer calibration: hard-iron center fit
      const spanX = this.magMax.x - this.magMin.x;
      const spanZ = this.magMax.z - this.magMin.z;

      const horizontalSpan = Math.min(spanX, spanZ);
      const poorCoverage = !Number.isFinite(horizontalSpan) || horizontalSpan < 10;

      if (poorCoverage) {
        warnings.push(
          `Insufficient heading rotation during magnetometer calibration (min X/Z span = ${horizontalSpan.toFixed(1)} uT). Turn robot through 360 deg for hard-iron fit.`,
        );
      }

      const hardIron: Vec3 = poorCoverage
        ? this.status.magHardIronOffset
        : {
            x: 0.5 * (this.magMax.x + this.magMin.x),
            y: 0.5 * (this.magMax.y + this.magMin.y),
            z: 0.5 * (this.magMax.z + this.magMin.z),
          };

      this.status = {
        ...this.status,
        phase: poorCoverage ? 'warning' : 'complete',
        progress: 1,
        magHardIronOffset: hardIron,
        magCalibrated: !poorCoverage,
        warnings,
      };
    }
  }

  /**
   * Applies stationary gyro bias and optional calibrated magnetometer hard-iron offset
   * to an incoming raw SensorPacket. Note: EKF tracks accelerometer bias dynamically,
   * while calibrated stationary accel bias can be used to initialize EKF bias state.
   */
  public applyCorrections(raw: SensorPacket): SensorPacket {
    const gBias = this.status.hasValidStationaryCal ? this.status.gyroBias : { x: 0, y: 0, z: 0 };
    const mBias = this.status.magCalibrated ? this.status.magHardIronOffset : { x: 0, y: 0, z: 0 };

    return {
      timestamp: raw.timestamp,
      sequence: raw.sequence,
      dt: raw.dt,
      accelerometer: { ...raw.accelerometer },
      gyroscope: {
        x: raw.gyroscope.x - gBias.x,
        y: raw.gyroscope.y - gBias.y,
        z: raw.gyroscope.z - gBias.z,
      },
      magnetometer: {
        x: raw.magnetometer.x - mBias.x,
        y: raw.magnetometer.y - mBias.y,
        z: raw.magnetometer.z - mBias.z,
      },
      encoder: { ...raw.encoder },
    };
  }
}
