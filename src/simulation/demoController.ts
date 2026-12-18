import type {
  DefectCategory,
  DemoStepInfo,
  DriveCommand,
  EnvironmentId,
  FaultConfig,
  Quat,
  Vec3,
} from '../types';
import { computeWaypointDriveCommand } from './robotController';
import type { PipelineEnvironmentDef } from './environments';

export interface DemoCallbacks {
  onSelectEnvironment: (env: EnvironmentId) => void;
  onStartCalibration: (durationSec: number) => void;
  onSetFaults: (patch: Partial<FaultConfig>) => void;
  onMarkDefect: (category: DefectCategory) => void;
}

interface StageSpec {
  startSec: number;
  title: string;
  description: string;
}

const DEMO_STAGES: StageSpec[] = [
  { startSec: 0, title: 'Initialize at Portal', description: 'Position inspection crawler at pipeline entrance (0 m).' },
  { startSec: 1.0, title: 'Stationary Calibration', description: 'Collect stationary IMU samples to estimate gyro bias and initial tilt.' },
  { startSec: 4.5, title: 'Begin Forward Traversal', description: 'Command physical wheel drive and observe real-time IMU and encoder telemetry.' },
  { startSec: 10.0, title: 'Navigate Curved Section', description: 'Track yaw rotation through curved pipeline bend using Madgwick + encoders.' },
  { startSec: 21.0, title: 'Inject Sensor Noise & Slip', description: 'Activate elevated gyro bias, noise and partial wheel slip.' },
  { startSec: 28.0, title: 'Observe IMU-Only Drift', description: 'Compare diverging IMU dead-reckoning trajectory against EKF fused track.' },
  { startSec: 36.0, title: 'Traverse Slope & Obstacles', description: 'Climb inclined section and roll over pipe seam ridges with pitch tracking.' },
  { startSec: 47.0, title: 'Mark Virtual Defect', description: 'Record estimated defect pose and position uncertainty from camera offset.' },
  { startSec: 51.0, title: 'Update Wireless Pointing', description: 'Base station pan-tilt antenna tracks estimated robot bearing.' },
  { startSec: 56.0, title: 'Stop & Apply ZUPT', description: 'Halt crawler and trigger sensor-based zero-velocity update.' },
  { startSec: 63.0, title: 'Final Performance Summary', description: 'Review RMSE, orientation error, pointing accuracy and exports.' },
];

const DEMO_DURATION_SEC = 66;

/**
 * Guided ~66-second physical demonstration controller.
 * Uses the exact same Rapier physics, virtual sensors, and worker estimators as manual mode.
 */
export class DemoController {
  private active = false;
  private startTime = 0;
  private waypointIdx = 0;
  private triggeredCal = false;
  private triggeredFaults = false;
  private triggeredDefect = false;
  private completed = false;
  private lastStageIdx = 0;

  public isActive(): boolean {
    return this.active;
  }

  public start(currentSimTime: number, callbacks: DemoCallbacks): void {
    this.active = true;
    this.startTime = currentSimTime;
    this.waypointIdx = 0;
    this.triggeredCal = false;
    this.triggeredFaults = false;
    this.triggeredDefect = false;
    this.completed = false;
    this.lastStageIdx = 0;
    callbacks.onSelectEnvironment('obstacles');
  }

  public stop(): void {
    this.active = false;
  }

  public reset(): void {
    this.active = false;
    this.startTime = 0;
    this.waypointIdx = 0;
    this.triggeredCal = false;
    this.triggeredFaults = false;
    this.triggeredDefect = false;
    this.completed = false;
    this.lastStageIdx = 0;
  }

  public update(
    simTime: number,
    robotPos: Vec3,
    robotQuat: Quat,
    env: PipelineEnvironmentDef,
    callbacks: DemoCallbacks,
  ): { command: DriveCommand; info: DemoStepInfo } {
    const elapsed = Math.max(0, simTime - this.startTime);

    let stageIdx = 0;
    for (let i = DEMO_STAGES.length - 1; i >= 0; i--) {
      if (elapsed >= DEMO_STAGES[i].startSec) {
        stageIdx = i;
        break;
      }
    }
    this.lastStageIdx = stageIdx;

    // Trigger calibration at t = 1.0s while stationary
    if (!this.triggeredCal && elapsed >= 1.0) {
      this.triggeredCal = true;
      callbacks.onStartCalibration(3.0);
    }

    // Trigger elevated sensor noise + gyro bias + mild slip at t = 21.0s
    if (!this.triggeredFaults && elapsed >= 21.0) {
      this.triggeredFaults = true;
      callbacks.onSetFaults({
        preset: 'high_noise',
        accelNoiseStd: 0.16,
        gyroNoiseStd: 0.02,
        gyroBias: { x: 0.008, y: -0.012, z: 0.006 },
        magInterferenceStrength: 18,
        encoderNoiseStdTicks: 1.5,
        wheelSlipRatio: 0.14,
      });
    }

    // Trigger defect marking at t = 47.5s
    if (!this.triggeredDefect && elapsed >= 47.5) {
      this.triggeredDefect = true;
      callbacks.onMarkDefect('Joint Damage');
    }

    if (elapsed >= DEMO_DURATION_SEC) {
      this.completed = true;
    }

    let command: DriveCommand = {
      throttle: 0,
      steer: 0,
      maxSpeed: 0.42,
      emergencyStop: false,
    };

    // Drive physically between t = 4.5s and t = 56.0s
    if (elapsed >= 4.5 && elapsed < 56.0) {
      const targetSpeed = elapsed >= 36.0 ? 0.36 : 0.42;
      const wpResult = computeWaypointDriveCommand(
        robotPos,
        robotQuat,
        env.waypoints,
        this.waypointIdx,
        targetSpeed,
      );
      this.waypointIdx = wpResult.nextWaypointIdx;
      command = wpResult.command;
    }

    const stage = DEMO_STAGES[this.lastStageIdx];
    return {
      command,
      info: {
        active: this.active,
        stepIndex: this.lastStageIdx + 1,
        totalSteps: DEMO_STAGES.length,
        title: stage.title,
        description: stage.description,
        elapsedSec: elapsed,
        estimatedTotalSec: DEMO_DURATION_SEC,
        completed: this.completed,
      },
    };
  }
}
