export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface Quat {
  w: number;
  x: number;
  y: number;
  z: number;
}

export interface EulerAngles {
  roll: number; // radians
  pitch: number; // radians (positive = nose up)
  yaw: number; // radians (positive = turn left / CCW around +Y)
  headingDeg: number; // [0, 360) degrees clockwise from +Z reference or signed yaw
}

export type EnvironmentId = 'straight' | 'curved' | 'inclined' | 'obstacles';

export type CameraPreset =
  | 'orbit'
  | 'follow'
  | 'inspection'
  | 'top'
  | 'side_cutaway'
  | 'isometric'
  | 'base_station'
  | 'reset';

export type PipelineVizMode = 'inspection' | 'cutaway' | 'digital_twin';

export type GraphicsQuality = 'performance' | 'balanced' | 'high' | 'adaptive';

export type EffectiveGraphicsTier = 'performance' | 'balanced' | 'high';

export interface EngineeringOverlays {
  robotBodyAxes: boolean;
  worldAxes: boolean;
  accelVector: boolean;
  angularVelVector: boolean;
  magFieldVector: boolean;
  velocityVector: boolean;
  estimatedHeading: boolean;
  truthTrajectory: boolean;
  imuTrajectory: boolean;
  encoderTrajectory: boolean;
  ekfTrajectory: boolean;
  uncertaintyEllipsoid: boolean;
  wirelessBearing: boolean;
  trueBearing: boolean;
  defectMarkers: boolean;
}

export type ControlMode = 'manual' | 'demo';

export type SimulationStatus = 'idle' | 'running' | 'paused';

export interface RobotDimensions {
  length: number; // m (along Z_B)
  width: number; // m (along X_B)
  height: number; // m (along Y_B)
  wheelRadius: number; // m
  wheelTrack: number; // m (left-right distance)
  wheelBase: number; // m (front-rear distance)
  mass: number; // kg
}

export interface DriveCommand {
  throttle: number; // [-1, 1]
  steer: number; // [-1, 1] positive = turn left (+Y yaw)
  maxSpeed: number; // m/s
  emergencyStop: boolean;
}

export interface SimulationConfig {
  physicsHz: number;
  sensorHz: number;
  fusionHz: number;
  dashboardHz: number;
  chartHz: number;
  renderFpsLimit: number;
  pipelineLength: number;
  pipelineDiameter: number;
  robot: RobotDimensions;
  earthMagneticField: Vec3; // microtesla in world frame
  encoderCpr: number;
  renderQuality: GraphicsQuality;
  exposure: number;
  aoEnabled: boolean;
  bloomEnabled: boolean;
  seed: number;
  historyWindowSec: 10 | 30 | 60;
}

export type FaultPresetId = 'normal' | 'high_noise' | 'challenging' | 'custom';

export interface FaultConfig {
  preset: FaultPresetId;
  accelNoiseStd: number; // m/s^2
  accelBias: Vec3; // m/s^2
  accelBiasDriftStd: number; // m/s^2 / sqrt(s)
  accelScaleError: number; // fractional e.g. 0.005 = 0.5%
  gyroNoiseStd: number; // rad/s
  gyroBias: Vec3; // rad/s
  gyroBiasDriftStd: number; // rad/s / sqrt(s)
  magNoiseStd: number; // uT
  magHardIronBias: Vec3; // uT
  magSoftIronScale: Vec3; // diagonal scale perturbation around 1.0
  magInterferenceStrength: number; // uT peak disturbance
  encoderNoiseStdTicks: number; // ticks std dev per step
  wheelSlipRatio: number; // [0, 0.85] extra slip / reduced traction
  commLatencyMs: number; // simulated ms
  commPacketLossProb: number; // [0, 0.9]
}

export interface PhysicsSample {
  timestamp: number; // simulation elapsed seconds
  sequence: number;
  dt: number;
  position: Vec3;
  velocity: Vec3;
  orientation: Quat;
  angularVelocity: Vec3; // world frame rad/s
  wheelLeftRad: number;
  wheelRightRad: number;
  wheelLeftOmega: number; // rad/s
  wheelRightOmega: number; // rad/s
  actualSlipRatio: number;
  localMagneticDisturbance: Vec3; // uT world frame
  isColliding: boolean;
  groundContactCount: number;
  distanceTravelled: number;
}

export interface ClockMetrics {
  simTime: number;
  wallElapsed: number;
  achievedPhysicsHz: number;
  achievedRenderFps: number;
  avgFrameTimeMs: number;
  avgPhysicsStepMs: number;
  slowdownRatio: number; // achievedPhysicsHz / targetPhysicsHz
  physicsStepsTotal: number;
}

export interface RendererPerfStats {
  drawCalls: number;
  triangles: number;
  geometries: number;
  textures: number;
  effectiveTier: EffectiveGraphicsTier;
  activeDpr: number;
  dashboardHz: number;
  chartHz: number;
  jsHeapUsedMb: number | null;
  jsHeapLimitMb: number | null;
}
