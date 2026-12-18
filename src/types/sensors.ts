import type { EulerAngles, Quat, Vec3 } from './simulation';

export interface SensorPacket {
  timestamp: number;
  sequence: number;
  dt: number;

  accelerometer: {
    x: number;
    y: number;
    z: number;
  };

  gyroscope: {
    x: number;
    y: number;
    z: number;
  };

  magnetometer: {
    x: number;
    y: number;
    z: number;
  };

  encoder: {
    leftTicks: number;
    rightTicks: number;
    leftDelta: number;
    rightDelta: number;
  };
}

export type SensorSourceType = 'simulation' | 'external_serial' | 'external_websocket';

export interface SensorSourceMetadata {
  id: string;
  type: SensorSourceType;
  label: string;
  hardwareHint: string;
  connected: boolean;
}

export interface SensorSource {
  readonly metadata: SensorSourceMetadata;
  start(): void;
  stop(): void;
  reset(): void;
  onPacket(listener: (packet: SensorPacket) => void): () => void;
}

export type CalibrationPhase = 'idle' | 'calibrating' | 'complete' | 'warning';
export type CalibrationMode = 'stationary' | 'magnetometer_multi';

export interface CalibrationStatus {
  phase: CalibrationPhase;
  mode: CalibrationMode;
  progress: number; // [0, 1]
  sampleCount: number;
  targetSamples: number;
  durationSec: number;
  gyroBias: Vec3;
  accelBias: Vec3;
  initialOrientation: Quat;
  initialEuler: EulerAngles;
  accelNoiseStd: Vec3;
  gyroNoiseStd: Vec3;
  magHardIronOffset: Vec3;
  magCalibrated: boolean;
  encoderLeftOffset: number;
  encoderRightOffset: number;
  warnings: string[];
  hasValidStationaryCal: boolean;
}
