import { create } from 'zustand';
import type {
  CalibrationMode,
  CameraPreset,
  ChartSample,
  ClockMetrics,
  ControlMode,
  DefectCategory,
  DefectObservation,
  DemoStepInfo,
  DriveCommand,
  EffectiveGraphicsTier,
  EkfConfig,
  EngineeringOverlays,
  EnvironmentId,
  EulerAngles,
  EvaluationMetrics,
  FaultConfig,
  FaultPresetId,
  GraphicsQuality,
  MadgwickConfig,
  PhysicsSample,
  PipelineVizMode,
  PointingConfig,
  PointingState,
  RendererPerfStats,
  SimulationConfig,
  SimulationStatus,
  TrajectoryPoint,
  WorkerNavigationSnapshot,
} from '../types';
import { DEFAULT_EKF_CONFIG } from '../algorithms/extendedKalmanFilter';
import { DEFAULT_MADGWICK_CONFIG } from '../algorithms/madgwick';
import { quatIdentity, quatToEuler } from '../algorithms/quaternion';
import { RingBuffer } from '../utils/ringBuffer';
import type { SimulationLogEntry } from '../utils/exportData';
import { DEFAULT_POINTING_CONFIG } from '../wireless/pointing';

export const DEFAULT_SIM_CONFIG: SimulationConfig = {
  physicsHz: 100,
  sensorHz: 100,
  fusionHz: 100,
  dashboardHz: 15,
  chartHz: 8,
  renderFpsLimit: 60,
  pipelineLength: 20,
  pipelineDiameter: 1.2,
  robot: {
    length: 0.45,
    width: 0.28,
    height: 0.22,
    wheelRadius: 0.065,
    wheelTrack: 0.25,
    wheelBase: 0.30,
    mass: 4.0,
  },
  earthMagneticField: { x: 0, y: -38, z: 22 },
  encoderCpr: 1024,
  renderQuality: 'balanced',
  exposure: 1.08,
  aoEnabled: true,
  bloomEnabled: false,
  seed: 1337,
  historyWindowSec: 30,
};

export const DEFAULT_OVERLAYS: EngineeringOverlays = {
  robotBodyAxes: true,
  worldAxes: true,
  accelVector: false,
  angularVelVector: false,
  magFieldVector: false,
  velocityVector: true,
  estimatedHeading: true,
  truthTrajectory: true,
  imuTrajectory: true,
  encoderTrajectory: true,
  ekfTrajectory: true,
  uncertaintyEllipsoid: true,
  wirelessBearing: true,
  trueBearing: true,
  defectMarkers: true,
};

export const FAULT_PRESETS: Record<Exclude<FaultPresetId, 'custom'>, FaultConfig> = {
  normal: {
    preset: 'normal',
    accelNoiseStd: 0.04,
    accelBias: { x: 0.015, y: -0.02, z: 0.01 },
    accelBiasDriftStd: 0.001,
    accelScaleError: 0.001,
    gyroNoiseStd: 0.003,
    gyroBias: { x: 0.001, y: -0.0015, z: 0.001 },
    gyroBiasDriftStd: 0.0002,
    magNoiseStd: 0.6,
    magHardIronBias: { x: 0, y: 0, z: 0 },
    magSoftIronScale: { x: 1, y: 1, z: 1 },
    magInterferenceStrength: 0,
    encoderNoiseStdTicks: 0.2,
    wheelSlipRatio: 0,
    commLatencyMs: 35,
    commPacketLossProb: 0.01,
  },
  high_noise: {
    preset: 'high_noise',
    accelNoiseStd: 0.18,
    accelBias: { x: 0.06, y: -0.05, z: 0.04 },
    accelBiasDriftStd: 0.005,
    accelScaleError: 0.006,
    gyroNoiseStd: 0.022,
    gyroBias: { x: 0.008, y: -0.012, z: 0.006 },
    gyroBiasDriftStd: 0.001,
    magNoiseStd: 3.5,
    magHardIronBias: { x: 4, y: -3, z: 2 },
    magSoftIronScale: { x: 1.03, y: 0.97, z: 1.02 },
    magInterferenceStrength: 18,
    encoderNoiseStdTicks: 1.6,
    wheelSlipRatio: 0.12,
    commLatencyMs: 90,
    commPacketLossProb: 0.08,
  },
  challenging: {
    preset: 'challenging',
    accelNoiseStd: 0.32,
    accelBias: { x: 0.12, y: -0.1, z: 0.08 },
    accelBiasDriftStd: 0.012,
    accelScaleError: 0.015,
    gyroNoiseStd: 0.045,
    gyroBias: { x: 0.018, y: -0.028, z: 0.015 },
    gyroBiasDriftStd: 0.0025,
    magNoiseStd: 6.5,
    magHardIronBias: { x: 12, y: -9, z: 8 },
    magSoftIronScale: { x: 1.08, y: 0.92, z: 1.05 },
    magInterferenceStrength: 45,
    encoderNoiseStdTicks: 3.2,
    wheelSlipRatio: 0.38,
    commLatencyMs: 220,
    commPacketLossProb: 0.22,
  },
};

const INITIAL_CLOCK: ClockMetrics = {
  simTime: 0,
  wallElapsed: 0,
  achievedPhysicsHz: 0,
  achievedRenderFps: 0,
  avgFrameTimeMs: 16.67,
  avgPhysicsStepMs: 0,
  slowdownRatio: 1,
  physicsStepsTotal: 0,
};

const INITIAL_PERF_STATS: RendererPerfStats = {
  drawCalls: 0,
  triangles: 0,
  geometries: 0,
  textures: 0,
  effectiveTier: 'balanced',
  activeDpr: 1.0,
  dashboardHz: 15,
  chartHz: 8,
  jsHeapUsedMb: null,
  jsHeapLimitMb: null,
};

const INITIAL_METRICS: EvaluationMetrics = {
  sampleCount: 0,
  instantaneousError: 0,
  horizontalError: 0,
  rmse: 0,
  maxError: 0,
  finalDisplacementError: 0,
  headingErrorDeg: 0,
  orientationErrorDeg: 0,
  travelledDistanceError: 0,
  estimatedUncertainty: 0,
  imuOnlyError: 0,
  imuOnlyRmse: 0,
  encoderOnlyError: 0,
  encoderOnlyRmse: 0,
  fusedBeatsImu: false,
  fusedBeatsEncoder: false,
};

const INITIAL_POINTING: PointingState = {
  stationPosition: { ...DEFAULT_POINTING_CONFIG.stationPosition },
  estimatedTargetPosition: { x: 0, y: 0.095, z: 0.35 },
  trueTargetPosition: { x: 0, y: 0.095, z: 0.35 },
  estimatedAzimuthRad: 0.85,
  estimatedElevationRad: -0.25,
  actualAntennaAzimuthRad: 0.85,
  actualAntennaElevationRad: -0.25,
  trueAzimuthRad: 0.85,
  trueElevationRad: -0.25,
  pointingErrorDeg: 0,
  servoLagDeg: 0,
  rangeMeters: 1.4,
  targetValid: true,
  commStats: {
    simulatedLatencyMs: 35,
    packetLossRate: 0,
    signalStrengthDbm: -45,
    receivedPackets: 0,
    droppedPackets: 0,
    totalPackets: 0,
    lastReceivedSequence: 0,
    isLinkDegraded: false,
  },
};

const INITIAL_DEMO_INFO: DemoStepInfo = {
  active: false,
  stepIndex: 0,
  totalSteps: 11,
  title: 'Ready',
  description: 'Start Auto Demo to run the guided 66-second physical inspection.',
  elapsedSec: 0,
  estimatedTotalSec: 66,
  completed: false,
};

/**
 * Bounded high-frequency off-React buffers.
 * Trajectories maintain up to 600 points for GPU rendering without triggering React updates.
 */
export const simulationBuffers = {
  charts: new RingBuffer<ChartSample>(6000),
  logs: new RingBuffer<SimulationLogEntry>(6000),
  trajectories: {
    truth: [] as TrajectoryPoint[],
    fused: [] as TrajectoryPoint[],
    imuOnly: [] as TrajectoryPoint[],
    wheelOnly: [] as TrajectoryPoint[],
  },
  lastTrajPos: { x: 0, y: 0, z: 0 },
  lastTrajTime: -1,
  trajectoryVersion: 0,
  clear() {
    this.charts.clear();
    this.logs.clear();
    this.trajectories.truth.length = 0;
    this.trajectories.fused.length = 0;
    this.trajectories.imuOnly.length = 0;
    this.trajectories.wheelOnly.length = 0;
    this.lastTrajPos = { x: 0, y: 0, z: 0 };
    this.lastTrajTime = -1;
    this.trajectoryVersion += 1;
  },
};

interface SimulationStoreState {
  status: SimulationStatus;
  environmentId: EnvironmentId;
  pipelineVizMode: PipelineVizMode;
  controlMode: ControlMode;
  cameraPreset: CameraPreset;
  cameraResetCounter: number;
  resetCounter: number;

  simConfig: SimulationConfig;
  effectiveTier: EffectiveGraphicsTier;
  activeDpr: number;
  faults: FaultConfig;
  madgwickConfig: MadgwickConfig;
  ekfConfig: EkfConfig;
  pointingConfig: PointingConfig;
  overlays: EngineeringOverlays;

  driveCommand: DriveCommand;
  selectedDefectCategory: DefectCategory;
  selectedDefectId: string | null;
  presentationMode: boolean;
  leftSidebarCollapsed: boolean;
  bottomPanelHeight: number;
  perfMonitorOpen: boolean;

  pendingCalibration: { id: number; mode: CalibrationMode; durationSec: number } | null;
  pendingDefectCounter: number;

  clock: ClockMetrics;
  perfStats: RendererPerfStats;
  latestTruth: PhysicsSample | null;
  latestTruthEuler: EulerAngles;
  latestNav: WorkerNavigationSnapshot | null;
  pointing: PointingState;
  metrics: EvaluationMetrics;
  defects: DefectObservation[];
  chartSlice: ChartSample[];
  demoInfo: DemoStepInfo;

  // Actions
  setStatus: (status: SimulationStatus) => void;
  setEnvironmentId: (env: EnvironmentId) => void;
  setPipelineVizMode: (mode: PipelineVizMode) => void;
  setControlMode: (mode: ControlMode) => void;
  setCameraPreset: (preset: CameraPreset) => void;
  triggerCameraReset: () => void;
  triggerReset: () => void;

  updateSimConfig: (patch: Partial<SimulationConfig>) => void;
  setGraphicsQuality: (quality: GraphicsQuality) => void;
  setAdaptiveGraphicsRuntime: (tier: EffectiveGraphicsTier, dpr: number) => void;
  updateFaults: (patch: Partial<FaultConfig>) => void;
  applyFaultPreset: (preset: Exclude<FaultPresetId, 'custom'>) => void;
  updateMadgwickConfig: (patch: Partial<MadgwickConfig>) => void;
  updateEkfConfig: (patch: Partial<EkfConfig>) => void;
  updatePointingConfig: (patch: Partial<PointingConfig>) => void;
  toggleOverlay: (key: keyof EngineeringOverlays) => void;

  setDriveCommand: (patch: Partial<DriveCommand>) => void;
  triggerEmergencyStop: () => void;
  setSelectedDefectCategory: (cat: DefectCategory) => void;
  setSelectedDefectId: (id: string | null) => void;
  requestMarkDefect: (categoryOverride?: DefectCategory) => void;
  addDefectObservation: (obs: DefectObservation) => void;
  setPresentationMode: (enabled: boolean) => void;
  setLeftSidebarCollapsed: (collapsed: boolean) => void;
  setBottomPanelHeight: (height: number) => void;
  setPerfMonitorOpen: (open: boolean) => void;
  requestCalibration: (mode: CalibrationMode, durationSec: number) => void;

  commitDashboardSnapshot: (payload: {
    clock: ClockMetrics;
    truth: PhysicsSample;
    truthEuler: EulerAngles;
    nav: WorkerNavigationSnapshot;
    pointing: PointingState;
    metrics: EvaluationMetrics;
    demoInfo: DemoStepInfo;
  }) => void;
  commitChartSlice: (chartSlice: ChartSample[]) => void;
  commitPerfStats: (clock: ClockMetrics, perfStats: RendererPerfStats) => void;
}

export const useSimulationStore = create<SimulationStoreState>((set) => ({
  status: 'idle',
  environmentId: 'straight',
  pipelineVizMode: 'cutaway',
  controlMode: 'manual',
  cameraPreset: 'orbit',
  cameraResetCounter: 0,
  resetCounter: 0,

  simConfig: DEFAULT_SIM_CONFIG,
  effectiveTier: 'balanced',
  activeDpr: 1.0,
  faults: FAULT_PRESETS.normal,
  madgwickConfig: DEFAULT_MADGWICK_CONFIG,
  ekfConfig: DEFAULT_EKF_CONFIG,
  pointingConfig: DEFAULT_POINTING_CONFIG,
  overlays: DEFAULT_OVERLAYS,

  driveCommand: {
    throttle: 0,
    steer: 0,
    maxSpeed: 0.45,
    emergencyStop: false,
  },
  selectedDefectCategory: 'Crack',
  selectedDefectId: null,
  presentationMode: false,
  leftSidebarCollapsed: false,
  bottomPanelHeight: 260,
  perfMonitorOpen: false,

  pendingCalibration: null,
  pendingDefectCounter: 0,

  clock: INITIAL_CLOCK,
  perfStats: INITIAL_PERF_STATS,
  latestTruth: null,
  latestTruthEuler: quatToEuler(quatIdentity()),
  latestNav: null,
  pointing: INITIAL_POINTING,
  metrics: INITIAL_METRICS,
  defects: [],
  chartSlice: [],
  demoInfo: INITIAL_DEMO_INFO,

  setStatus: (status) => set({ status }),

  setEnvironmentId: (environmentId) => {
    simulationBuffers.clear();
    set((s) => ({
      environmentId,
      controlMode: 'manual',
      resetCounter: s.resetCounter + 1,
      driveCommand: { ...s.driveCommand, throttle: 0, steer: 0, emergencyStop: false },
      clock: INITIAL_CLOCK,
      latestTruth: null,
      latestNav: null,
      metrics: INITIAL_METRICS,
      defects: [],
      selectedDefectId: null,
      chartSlice: [],
      demoInfo: INITIAL_DEMO_INFO,
    }));
  },

  setPipelineVizMode: (pipelineVizMode) => set({ pipelineVizMode }),

  setControlMode: (controlMode) => {
    if (controlMode === 'demo') {
      simulationBuffers.clear();
      set((s) => ({
        controlMode: 'demo',
        environmentId: 'obstacles',
        status: 'running',
        resetCounter: s.resetCounter + 1,
        driveCommand: { ...s.driveCommand, throttle: 0, steer: 0, emergencyStop: false },
        clock: INITIAL_CLOCK,
        latestTruth: null,
        latestNav: null,
        metrics: INITIAL_METRICS,
        defects: [],
        selectedDefectId: null,
        chartSlice: [],
        demoInfo: { ...INITIAL_DEMO_INFO, active: true },
      }));
    } else {
      set({
        controlMode: 'manual',
        demoInfo: { ...INITIAL_DEMO_INFO, active: false },
      });
    }
  },

  setCameraPreset: (cameraPreset) => set({ cameraPreset }),

  triggerCameraReset: () =>
    set((s) => ({
      cameraPreset: 'orbit',
      cameraResetCounter: s.cameraResetCounter + 1,
    })),

  triggerReset: () => {
    simulationBuffers.clear();
    set((s) => ({
      status: 'idle',
      controlMode: 'manual',
      resetCounter: s.resetCounter + 1,
      driveCommand: { ...s.driveCommand, throttle: 0, steer: 0, emergencyStop: false },
      clock: INITIAL_CLOCK,
      latestTruth: null,
      latestTruthEuler: quatToEuler(quatIdentity()),
      latestNav: null,
      pointing: INITIAL_POINTING,
      metrics: INITIAL_METRICS,
      defects: [],
      selectedDefectId: null,
      chartSlice: [],
      demoInfo: INITIAL_DEMO_INFO,
      pendingCalibration: null,
    }));
  },

  updateSimConfig: (patch) =>
    set((s) => ({ simConfig: { ...s.simConfig, ...patch } })),

  setGraphicsQuality: (renderQuality) =>
    set((s) => {
      const effectiveTier: EffectiveGraphicsTier =
        renderQuality === 'adaptive' ? 'balanced' : renderQuality;
      const activeDpr =
        effectiveTier === 'performance' ? 0.85 : effectiveTier === 'balanced' ? 1.0 : 1.35;
      return {
        effectiveTier,
        activeDpr,
        simConfig: {
          ...s.simConfig,
          renderQuality,
          aoEnabled: effectiveTier !== 'performance',
          bloomEnabled: effectiveTier === 'high',
          chartHz: effectiveTier === 'performance' ? 5 : 8,
          dashboardHz: effectiveTier === 'performance' ? 10 : 15,
        },
      };
    }),

  setAdaptiveGraphicsRuntime: (effectiveTier, activeDpr) =>
    set({ effectiveTier, activeDpr }),

  updateFaults: (patch) =>
    set((s) => ({
      faults: { ...s.faults, ...patch, preset: patch.preset ?? 'custom' },
    })),

  applyFaultPreset: (preset) => set({ faults: { ...FAULT_PRESETS[preset] } }),

  updateMadgwickConfig: (patch) =>
    set((s) => ({ madgwickConfig: { ...s.madgwickConfig, ...patch } })),

  updateEkfConfig: (patch) =>
    set((s) => ({ ekfConfig: { ...s.ekfConfig, ...patch } })),

  updatePointingConfig: (patch) =>
    set((s) => ({ pointingConfig: { ...s.pointingConfig, ...patch } })),

  toggleOverlay: (key) =>
    set((s) => ({
      overlays: { ...s.overlays, [key]: !s.overlays[key] },
    })),

  setDriveCommand: (patch) =>
    set((s) => ({ driveCommand: { ...s.driveCommand, ...patch } })),

  triggerEmergencyStop: () =>
    set((s) => ({
      driveCommand: { ...s.driveCommand, throttle: 0, steer: 0, emergencyStop: true },
    })),

  setSelectedDefectCategory: (selectedDefectCategory) => set({ selectedDefectCategory }),

  setSelectedDefectId: (selectedDefectId) => set({ selectedDefectId }),

  requestMarkDefect: (categoryOverride) =>
    set((s) => ({
      selectedDefectCategory: categoryOverride ?? s.selectedDefectCategory,
      pendingDefectCounter: s.pendingDefectCounter + 1,
    })),

  addDefectObservation: (obs) =>
    set((s) => ({ defects: [...s.defects, obs] })),

  setPresentationMode: (presentationMode) => set({ presentationMode }),

  setLeftSidebarCollapsed: (leftSidebarCollapsed) => set({ leftSidebarCollapsed }),

  setBottomPanelHeight: (height) =>
    set({ bottomPanelHeight: Math.max(170, Math.min(480, height)) }),

  setPerfMonitorOpen: (perfMonitorOpen) => set({ perfMonitorOpen }),

  requestCalibration: (mode, durationSec) =>
    set((s) => ({
      pendingCalibration: {
        id: (s.pendingCalibration?.id ?? 0) + 1,
        mode,
        durationSec,
      },
    })),

  commitDashboardSnapshot: (payload) =>
    set({
      clock: payload.clock,
      latestTruth: payload.truth,
      latestTruthEuler: payload.truthEuler,
      latestNav: payload.nav,
      pointing: payload.pointing,
      metrics: payload.metrics,
      demoInfo: payload.demoInfo,
    }),

  commitChartSlice: (chartSlice) => set({ chartSlice }),

  commitPerfStats: (clock, perfStats) => set({ clock, perfStats }),
}));
