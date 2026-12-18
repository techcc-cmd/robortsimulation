import type { EulerAngles, Vec3 } from './simulation';

export interface PointingConfig {
  stationPosition: Vec3;
  servoMaxSpeedDegPerSec: number;
  azimuthMinDeg: number;
  azimuthMaxDeg: number;
  elevationMinDeg: number;
  elevationMaxDeg: number;
  referenceDirectionLabel: string;
}

export interface SimulatedCommStats {
  simulatedLatencyMs: number;
  packetLossRate: number;
  signalStrengthDbm: number;
  receivedPackets: number;
  droppedPackets: number;
  totalPackets: number;
  lastReceivedSequence: number;
  isLinkDegraded: boolean;
}

export interface PointingState {
  stationPosition: Vec3;
  estimatedTargetPosition: Vec3;
  trueTargetPosition: Vec3;
  estimatedAzimuthRad: number;
  estimatedElevationRad: number;
  actualAntennaAzimuthRad: number;
  actualAntennaElevationRad: number;
  trueAzimuthRad: number;
  trueElevationRad: number;
  pointingErrorDeg: number; // angular separation between antenna beam & true target
  servoLagDeg: number; // angular difference between commanded est bearing & antenna
  rangeMeters: number;
  targetValid: boolean;
  commStats: SimulatedCommStats;
}

export type DefectCategory =
  | 'Crack'
  | 'Corrosion'
  | 'Joint Damage'
  | 'Leakage Indicator'
  | 'Obstruction';

export interface DefectObservation {
  id: string;
  timestamp: number;
  category: DefectCategory;
  estimatedRobotPosition: Vec3;
  estimatedOrientation: EulerAngles;
  estimatedDefectPosition: Vec3;
  trueRobotPositionAtMark: Vec3;
  trueDefectPosition: Vec3;
  travelledDistance: number;
  positionUncertainty: number;
  localizationErrorAtMark: number;
}

export interface EvaluationMetrics {
  sampleCount: number;
  instantaneousError: number;
  horizontalError: number;
  rmse: number;
  maxError: number;
  finalDisplacementError: number;
  headingErrorDeg: number;
  orientationErrorDeg: number;
  travelledDistanceError: number;
  estimatedUncertainty: number;
  imuOnlyError: number;
  imuOnlyRmse: number;
  encoderOnlyError: number;
  encoderOnlyRmse: number;
  fusedBeatsImu: boolean;
  fusedBeatsEncoder: boolean;
}

export interface TrajectoryPoint {
  x: number;
  y: number;
  z: number;
  t: number;
}

export interface ChartSample {
  t: number;
  ax: number;
  ay: number;
  az: number;
  gx: number;
  gy: number;
  gz: number;
  mx: number;
  my: number;
  mz: number;
  encL: number;
  encR: number;
  rollDeg: number;
  pitchDeg: number;
  yawDeg: number;
  distTrue: number;
  distEst: number;
  trueX: number;
  trueZ: number;
  estX: number;
  estZ: number;
  imuX: number;
  imuZ: number;
  encX: number;
  encZ: number;
  errImu: number;
  errEnc: number;
  errFused: number;
  ekfUncertainty: number;
  pointingErrorDeg: number;
}

export interface DemoStepInfo {
  active: boolean;
  stepIndex: number;
  totalSteps: number;
  title: string;
  description: string;
  elapsedSec: number;
  estimatedTotalSec: number;
  completed: boolean;
}
