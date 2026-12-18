import type { CalibrationStatus, SensorPacket } from './sensors';
import type { EulerAngles, Quat, Vec3 } from './simulation';

export interface MadgwickConfig {
  beta: number;
  magDisturbanceNormTolerance: number; // relative deviation from expected field magnitude
  magDipAngleToleranceDeg: number; // dip/inclination deviation tolerance
  useMagnetometer: boolean;
}

export interface EkfConfig {
  accelProcessNoise: number; // m/s^2
  accelBiasProcessNoise: number; // m/s^2 / sqrt(s)
  orientationTiltNoiseRad: number; // rad equivalent gravity leakage
  encoderVelNoise: number; // m/s
  nhcLateralNoise: number; // m/s
  nhcVerticalNoise: number; // m/s
  zuptVelNoise: number; // m/s
  chiSquareGate: number; // Mahalanobis squared threshold (3 DOF)
  slipDiffOmegaThreshold: number; // rad/s difference between enc yaw rate and gyro
}

export interface MadgwickOutput {
  quaternion: Quat;
  euler: EulerAngles;
  magReliable: boolean;
  magDisturbanceMagnitude: number;
  rawGyroQuaternion: Quat;
  rawGyroEuler: EulerAngles;
}

export type NumericalHealth = 'nominal' | 'recovered' | 'degraded';

export interface EkfOutput {
  position: Vec3;
  velocity: Vec3;
  accelBias: Vec3;
  positionStd: Vec3; // sqrt of diagonal P[0..2]
  velocityStd: Vec3;
  positionUncertaintyNorm: number; // sqrt(trace(P_pos))
  zuptActive: boolean;
  slipDetected: boolean;
  innovationMahalanobis: number;
  measurementGated: boolean;
  numericalHealth: NumericalHealth;
  recoveryCount: number;
}

export interface TrackState {
  position: Vec3;
  velocity: Vec3;
  orientation: Quat;
  euler: EulerAngles;
  travelledDistance: number;
}

export interface WorkerPerformanceMetrics {
  processingLatencyMs: number;
  lastSequence: number;
  queueBacklog: number;
  droppedSamples: number;
  achievedFusionHz: number;
  processedPackets: number;
}

export interface WorkerNavigationSnapshot {
  timestamp: number;
  sequence: number;
  latestPacket: SensorPacket;
  encoderLeftVelocity: number; // m/s
  encoderRightVelocity: number; // m/s
  encoderLinearVelocity: number; // m/s
  madgwick: MadgwickOutput;
  ekf: EkfOutput;
  fusedTrack: TrackState;
  imuOnlyTrack: TrackState;
  wheelOnlyTrack: TrackState;
  calibration: CalibrationStatus;
  workerMetrics: WorkerPerformanceMetrics;
}
