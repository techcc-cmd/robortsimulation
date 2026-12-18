import type { EkfConfig, EkfOutput, NumericalHealth, Quat, Vec3 } from '../types';
import {
  type DenseMatrix,
  matAdd,
  matClone,
  matCreate,
  matIdentity,
  matIsFinite,
  matMul,
  matMulVec,
  matSet,
  matSub,
  matSymmetrize,
  matTranspose,
  solveKalmanGain,
  solveLinearSystem,
  vecIsFinite,
} from './matrix';
import { quatRotateVec, quatToRotMat3 } from './quaternion';

export const GRAVITY_WORLD: Vec3 = { x: 0, y: -9.80665, z: 0 };

export const DEFAULT_EKF_CONFIG: EkfConfig = {
  accelProcessNoise: 0.35, // m/s^2
  accelBiasProcessNoise: 0.015, // m/s^2 / sqrt(s)
  orientationTiltNoiseRad: 0.025, // ~1.4 deg orientation residual coupling
  encoderVelNoise: 0.04, // m/s
  nhcLateralNoise: 0.05, // m/s
  nhcVerticalNoise: 0.08, // m/s
  zuptVelNoise: 0.008, // m/s
  chiSquareGate: 16.27, // 3-DOF p=0.001 chi-square gate
  slipDiffOmegaThreshold: 0.35, // rad/s
};

const STATE_DIM = 9;

/**
 * Nonlinear state propagation f(x, a_meas, q_est, dt) for 9-state EKF:
 * x = [px, py, pz, vx, vy, vz, bax, bay, baz]^T
 */
export function propagateEkfState(
  x: Float64Array,
  accelMeas: Vec3,
  orientation: Quat,
  dt: number,
): Float64Array {
  const aBody: Vec3 = {
    x: accelMeas.x - x[6],
    y: accelMeas.y - x[7],
    z: accelMeas.z - x[8],
  };
  const aRot = quatRotateVec(orientation, aBody);
  const ax = aRot.x + GRAVITY_WORLD.x;
  const ay = aRot.y + GRAVITY_WORLD.y;
  const az = aRot.z + GRAVITY_WORLD.z;

  const dt2Half = 0.5 * dt * dt;
  const next = new Float64Array(STATE_DIM);
  next[0] = x[0] + x[3] * dt + ax * dt2Half;
  next[1] = x[1] + x[4] * dt + ay * dt2Half;
  next[2] = x[2] + x[5] * dt + az * dt2Half;
  next[3] = x[3] + ax * dt;
  next[4] = x[4] + ay * dt;
  next[5] = x[5] + az * dt;
  next[6] = x[6];
  next[7] = x[7];
  next[8] = x[8];
  return next;
}

/**
 * Analytical state transition Jacobian F = df/dx (9x9).
 */
export function computeStateTransitionJacobian(orientation: Quat, dt: number): DenseMatrix {
  const R = quatToRotMat3(orientation); // 3x3 row-major mapping B -> W
  const F = matIdentity(STATE_DIM);
  const dt2Half = 0.5 * dt * dt;

  // Position wrt velocity: I_3 * dt
  matSet(F, 0, 3, dt);
  matSet(F, 1, 4, dt);
  matSet(F, 2, 5, dt);

  // Position wrt accel bias: -0.5 * R * dt^2, Velocity wrt accel bias: -R * dt
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const rVal = R[r * 3 + c];
      matSet(F, r, 6 + c, -dt2Half * rVal);
      matSet(F, 3 + r, 6 + c, -dt * rVal);
    }
  }

  return F;
}

/**
 * Nonlinear body-frame velocity measurement prediction h(x) = R(q)^T * v_world.
 */
export function computeBodyVelocityMeasurement(x: Float64Array, orientation: Quat): Float64Array {
  const R = quatToRotMat3(orientation);
  // R^T * v
  const vx = x[3];
  const vy = x[4];
  const vz = x[5];
  const out = new Float64Array(3);
  out[0] = R[0] * vx + R[3] * vy + R[6] * vz;
  out[1] = R[1] * vx + R[4] * vy + R[7] * vz;
  out[2] = R[2] * vx + R[5] * vy + R[8] * vz;
  return out;
}

/**
 * Analytical measurement Jacobian H = dh/dx = [0_3 | R^T | 0_3] (3x9).
 */
export function computeBodyVelocityJacobian(orientation: Quat): DenseMatrix {
  const R = quatToRotMat3(orientation);
  const H = matCreate(3, STATE_DIM);
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      // H[r, 3+c] = R^T[r, c] = R[c, r]
      matSet(H, r, 3 + c, R[c * 3 + r]);
    }
  }
  return H;
}

/**
 * 9-state loosely-coupled Extended Kalman Filter for GPS-denied navigation.
 *
 * State: [px, py, pz, vx, vy, vz, bax, bay, baz]
 * Limitation: Absolute position has no external position reference (GPS/UWB/landmarks),
 * so integrated velocity & orientation errors cause position covariance to grow over time.
 */
export class NavigationEKF {
  private x: Float64Array<ArrayBufferLike> = new Float64Array(STATE_DIM);
  private P: DenseMatrix;
  private config: EkfConfig;

  private zuptActive = false;
  private slipDetected = false;
  private lastMahalanobis = 0;
  private measurementGated = false;
  private numericalHealth: NumericalHealth = 'nominal';
  private recoveryCount = 0;
  private stationaryCounter = 0;
  private emaGyro: Vec3 = { x: 0, y: 0, z: 0 };
  private emaAccel: Vec3 = { x: 0, y: 9.80665, z: 0 };

  constructor(config: Partial<EkfConfig> = {}) {
    this.config = { ...DEFAULT_EKF_CONFIG, ...config };
    this.P = this.createInitialCovariance();
  }

  public setConfig(config: Partial<EkfConfig>): void {
    this.config = { ...this.config, ...config };
  }

  private createInitialCovariance(): DenseMatrix {
    const P = matCreate(STATE_DIM, STATE_DIM);
    // Initial position uncertainty small (known start pose at portal)
    matSet(P, 0, 0, 0.002);
    matSet(P, 1, 1, 0.002);
    matSet(P, 2, 2, 0.002);
    // Initial velocity uncertainty
    matSet(P, 3, 3, 0.01);
    matSet(P, 4, 4, 0.01);
    matSet(P, 5, 5, 0.01);
    // Initial accel bias uncertainty
    matSet(P, 6, 6, 0.08);
    matSet(P, 7, 7, 0.08);
    matSet(P, 8, 8, 0.08);
    return P;
  }

  public reset(initialPosition: Vec3 = { x: 0, y: 0, z: 0 }, initialAccelBias: Vec3 = { x: 0, y: 0, z: 0 }): void {
    this.x.fill(0);
    this.x[0] = initialPosition.x;
    this.x[1] = initialPosition.y;
    this.x[2] = initialPosition.z;
    this.x[6] = initialAccelBias.x;
    this.x[7] = initialAccelBias.y;
    this.x[8] = initialAccelBias.z;
    this.P = this.createInitialCovariance();
    this.zuptActive = false;
    this.slipDetected = false;
    this.lastMahalanobis = 0;
    this.measurementGated = false;
    this.numericalHealth = 'nominal';
    this.stationaryCounter = 0;
    this.emaGyro = { x: 0, y: 0, z: 0 };
    this.emaAccel = { x: 0, y: 9.80665, z: 0 };
  }

  public getStateVector(): Float64Array {
    return new Float64Array(this.x);
  }

  public getCovariance(): DenseMatrix {
    return matClone(this.P);
  }

  public predict(accelMeas: Vec3, orientation: Quat, dt: number): void {
    if (
      !Number.isFinite(dt) ||
      dt <= 0 ||
      !Number.isFinite(accelMeas.x) ||
      !Number.isFinite(accelMeas.y) ||
      !Number.isFinite(accelMeas.z)
    ) {
      return;
    }

    const xNext = propagateEkfState(this.x, accelMeas, orientation, dt);
    const F = computeStateTransitionJacobian(orientation, dt);

    // Process noise Q incorporating accelerometer white noise + gravity tilt projection noise
    const gTiltAccelNoise = 9.80665 * this.config.orientationTiltNoiseRad;
    const sigmaA = Math.hypot(this.config.accelProcessNoise, gTiltAccelNoise);
    const varA = sigmaA * sigmaA;
    const varBa = this.config.accelBiasProcessNoise * this.config.accelBiasProcessNoise;

    const Q = matCreate(STATE_DIM, STATE_DIM);
    const dt2 = dt * dt;
    const dt3 = dt2 * dt;
    const dt4 = dt2 * dt2;

    const qpp = 0.25 * dt4 * varA + 1e-9;
    const qpv = 0.5 * dt3 * varA;
    const qvv = dt2 * varA + 1e-8;
    const qbb = dt * varBa + 1e-10;

    for (let i = 0; i < 3; i++) {
      matSet(Q, i, i, qpp);
      matSet(Q, i, 3 + i, qpv);
      matSet(Q, 3 + i, i, qpv);
      matSet(Q, 3 + i, 3 + i, qvv);
      matSet(Q, 6 + i, 6 + i, qbb);
    }

    const FP = matMul(F, this.P);
    const FT = matTranspose(F);
    const PNext = matSymmetrize(matAdd(matMul(FP, FT), Q));

    if (!vecIsFinite(xNext) || !matIsFinite(PNext)) {
      this.recoverCovariance();
      return;
    }

    this.x = xNext;
    this.P = this.sanitizeCovariance(PNext);
  }

  /**
   * Measurement update using wheel encoder forward velocity + nonholonomic lateral/vertical constraints.
   * Includes wheel slip detection (encoder vs gyro yaw rate) and Mahalanobis innovation gating.
   */
  public updateWheelVelocity(
    encoderFwdVel: number,
    encoderYawRate: number,
    gyroYawRate: number,
    orientation: Quat,
  ): void {
    if (
      !Number.isFinite(encoderFwdVel) ||
      !Number.isFinite(encoderYawRate) ||
      !Number.isFinite(gyroYawRate)
    ) {
      return;
    }

    this.measurementGated = false;

    // Detect wheel slip strictly from sensor measurements (never ground truth)
    const omegaDiscrepancy = Math.abs(encoderYawRate - gyroYawRate);
    const ratio = omegaDiscrepancy / Math.max(0.05, this.config.slipDiffOmegaThreshold);
    const slipByYaw = omegaDiscrepancy > this.config.slipDiffOmegaThreshold;

    // Check forward velocity jump against current EKF body-frame prediction
    const h = computeBodyVelocityMeasurement(this.x, orientation);
    const fwdResidual = Math.abs(encoderFwdVel - h[2]);
    const slipByVelJump = fwdResidual > 0.65;
    this.slipDetected = slipByYaw || slipByVelJump;

    const slipInflation = this.slipDetected ? 1 + Math.min(80, ratio * ratio * 15 + fwdResidual * 20) : 1;

    const H = computeBodyVelocityJacobian(orientation);
    const z = new Float64Array([0, 0, encoderFwdVel]);
    const y = new Float64Array([z[0] - h[0], z[1] - h[1], z[2] - h[2]]);

    const R = matCreate(3, 3);
    matSet(R, 0, 0, this.config.nhcLateralNoise ** 2 * (this.slipDetected ? 4 : 1));
    matSet(R, 1, 1, this.config.nhcVerticalNoise ** 2 * (this.slipDetected ? 4 : 1));
    matSet(R, 2, 2, this.config.encoderVelNoise ** 2 * slipInflation);

    this.applyLinearMeasurementUpdate(H, y, R, true);
  }

  /**
   * Zero-Velocity Update (ZUPT) triggered solely from stationary IMU + encoder criteria.
   */
  public evaluateAndApplyZupt(
    gyro: Vec3,
    accel: Vec3,
    leftDeltaTicks: number,
    rightDeltaTicks: number,
    dt: number,
  ): boolean {
    const alpha = 0.25;
    this.emaGyro = {
      x: this.emaGyro.x + alpha * (gyro.x - this.emaGyro.x),
      y: this.emaGyro.y + alpha * (gyro.y - this.emaGyro.y),
      z: this.emaGyro.z + alpha * (gyro.z - this.emaGyro.z),
    };
    this.emaAccel = {
      x: this.emaAccel.x + alpha * (accel.x - this.emaAccel.x),
      y: this.emaAccel.y + alpha * (accel.y - this.emaAccel.y),
      z: this.emaAccel.z + alpha * (accel.z - this.emaAccel.z),
    };

    const gyroNorm = Math.hypot(this.emaGyro.x, this.emaGyro.y, this.emaGyro.z);
    const accelMag = Math.hypot(this.emaAccel.x, this.emaAccel.y, this.emaAccel.z);
    const encodersStill = leftDeltaTicks === 0 && rightDeltaTicks === 0;
    const imuStill = gyroNorm < 0.065 && Math.abs(accelMag - 9.80665) < 0.65;

    if (encodersStill && imuStill) {
      this.stationaryCounter += dt;
    } else {
      this.stationaryCounter = 0;
    }

    // Require >= 0.15s stationary confirmation before applying ZUPT
    if (this.stationaryCounter < 0.15) {
      this.zuptActive = false;
      return false;
    }

    this.zuptActive = true;
    const H = matCreate(3, STATE_DIM);
    matSet(H, 0, 3, 1);
    matSet(H, 1, 4, 1);
    matSet(H, 2, 5, 1);

    const y = new Float64Array([-this.x[3], -this.x[4], -this.x[5]]);
    const R = matCreate(3, 3);
    const vVar = this.config.zuptVelNoise ** 2;
    matSet(R, 0, 0, vVar);
    matSet(R, 1, 1, vVar);
    matSet(R, 2, 2, vVar);

    this.applyLinearMeasurementUpdate(H, y, R, false);
    return true;
  }

  private applyLinearMeasurementUpdate(
    H: DenseMatrix,
    y: Float64Array,
    RInput: DenseMatrix,
    enableGating: boolean,
  ): void {
    let R = matClone(RInput);
    const HT = matTranspose(H);
    const PHT = matMul(this.P, HT);
    let S = matSymmetrize(matAdd(matMul(H, PHT), R));

    // Innovation Mahalanobis distance d^2 = y^T * S^-1 * y via linear solve
    const sInvY = solveLinearSystem(S, y, 1e-12);
    if (!sInvY.ok) {
      this.recoverCovariance();
      return;
    }

    let d2 = 0;
    for (let i = 0; i < y.length; i++) {
      d2 += y[i] * sInvY.x[i];
    }
    this.lastMahalanobis = Number.isFinite(d2) ? Math.max(0, d2) : 0;

    if (!Number.isFinite(d2) || d2 < 0) {
      this.recoverCovariance();
      return;
    }

    if (enableGating) {
      if (d2 > this.config.chiSquareGate * 6) {
        // Hard outlier gate: reject extreme slip/collision spike
        this.measurementGated = true;
        this.slipDetected = true;
        return;
      }
      if (d2 > this.config.chiSquareGate) {
        // Adaptive covariance inflation
        const inflation = Math.min(25, d2 / this.config.chiSquareGate);
        for (let i = 0; i < R.data.length; i++) {
          R.data[i] *= inflation;
        }
        S = matSymmetrize(matAdd(matMul(H, PHT), R));
        this.slipDetected = true;
      }
    }

    const gainResult = solveKalmanGain(PHT, S, 1e-12);
    if (!gainResult.ok) {
      this.recoverCovariance();
      return;
    }

    const K = gainResult.K;
    const dx = matMulVec(K, y);
    const xNew = new Float64Array(STATE_DIM);
    for (let i = 0; i < STATE_DIM; i++) {
      xNew[i] = this.x[i] + dx[i];
    }

    // Joseph-form covariance update: P = (I - KH) P (I - KH)^T + K R K^T
    const I = matIdentity(STATE_DIM);
    const IKH = matSub(I, matMul(K, H));
    const term1 = matMul(matMul(IKH, this.P), matTranspose(IKH));
    const term2 = matMul(matMul(K, R), matTranspose(K));
    const PNew = matSymmetrize(matAdd(term1, term2));

    if (!vecIsFinite(xNew) || !matIsFinite(PNew)) {
      this.recoverCovariance();
      return;
    }

    this.x = xNew;
    this.P = this.sanitizeCovariance(PNew);
  }

  private sanitizeCovariance(P: DenseMatrix): DenseMatrix {
    const out = matSymmetrize(P);
    let repaired = false;
    for (let i = 0; i < STATE_DIM; i++) {
      const idx = i * STATE_DIM + i;
      if (!Number.isFinite(out.data[idx]) || out.data[idx] < 1e-9) {
        out.data[idx] = 1e-9;
        repaired = true;
      }
      // Cap runaway position covariance at 1e6 m^2 for numerical stability
      if (out.data[idx] > 1e6) {
        out.data[idx] = 1e6;
        repaired = true;
      }
    }
    if (repaired && this.numericalHealth === 'nominal') {
      this.numericalHealth = 'recovered';
    }
    return out;
  }

  private recoverCovariance(): void {
    this.P = this.createInitialCovariance();
    this.recoveryCount++;
    this.numericalHealth = 'recovered';
  }

  public getOutput(): EkfOutput {
    const pxVar = Math.max(0, this.P.data[0]);
    const pyVar = Math.max(0, this.P.data[STATE_DIM + 1]);
    const pzVar = Math.max(0, this.P.data[2 * STATE_DIM + 2]);
    const vxVar = Math.max(0, this.P.data[3 * STATE_DIM + 3]);
    const vyVar = Math.max(0, this.P.data[4 * STATE_DIM + 4]);
    const vzVar = Math.max(0, this.P.data[5 * STATE_DIM + 5]);

    return {
      position: { x: this.x[0], y: this.x[1], z: this.x[2] },
      velocity: { x: this.x[3], y: this.x[4], z: this.x[5] },
      accelBias: { x: this.x[6], y: this.x[7], z: this.x[8] },
      positionStd: { x: Math.sqrt(pxVar), y: Math.sqrt(pyVar), z: Math.sqrt(pzVar) },
      velocityStd: { x: Math.sqrt(vxVar), y: Math.sqrt(vyVar), z: Math.sqrt(vzVar) },
      positionUncertaintyNorm: Math.sqrt(pxVar + pyVar + pzVar),
      zuptActive: this.zuptActive,
      slipDetected: this.slipDetected,
      innovationMahalanobis: this.lastMahalanobis,
      measurementGated: this.measurementGated,
      numericalHealth: this.numericalHealth,
      recoveryCount: this.recoveryCount,
    };
  }
}
