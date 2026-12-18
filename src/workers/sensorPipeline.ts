import type {
  CalibrationMode,
  EkfConfig,
  FaultConfig,
  MadgwickConfig,
  PhysicsSample,
  Quat,
  SensorPacket,
  SimulationConfig,
  TrackState,
  Vec3,
  WorkerNavigationSnapshot,
} from '../types';
import { NavigationEKF } from '../algorithms/extendedKalmanFilter';
import { ImuDeadReckoning } from '../algorithms/imuDeadReckoning';
import { MadgwickFilter } from '../algorithms/madgwick';
import { quatIdentity } from '../algorithms/quaternion';
import { WheelOdometry } from '../algorithms/wheelOdometry';
import { SensorCalibrator } from '../sensors/calibration';
import { VirtualSensorEngine } from '../sensors/sensorEngine';

/**
 * Pure estimation pipeline that accepts ONLY SensorPacket inputs.
 * Structurally isolated from PhysicsSample / ground truth so estimators
 * can never read ground truth state.
 */
export class SensorEstimatorPipeline {
  public readonly calibrator = new SensorCalibrator();
  public readonly madgwick: MadgwickFilter;
  public readonly ekf: NavigationEKF;
  public readonly imuOnly = new ImuDeadReckoning();
  public readonly wheelOnly: WheelOdometry;

  private fusedTravelledDistance = 0;
  private prevFusedPos: Vec3 = { x: 0, y: 0, z: 0 };

  constructor(
    simConfig: SimulationConfig,
    madgwickConfig?: Partial<MadgwickConfig>,
    ekfConfig?: Partial<EkfConfig>,
  ) {
    this.madgwick = new MadgwickFilter(simConfig.earthMagneticField, madgwickConfig);
    this.ekf = new NavigationEKF(ekfConfig);
    this.wheelOnly = new WheelOdometry(
      simConfig.robot.wheelRadius,
      simConfig.robot.wheelTrack,
      simConfig.encoderCpr,
    );
  }

  public reset(initialPos: Vec3 = { x: 0, y: 0.095, z: 0 }, initialQuat: Quat = quatIdentity()): void {
    this.calibrator.reset();
    this.madgwick.reset(initialQuat);
    this.ekf.reset(initialPos, { x: 0, y: 0, z: 0 });
    this.imuOnly.reset(initialPos, initialQuat);
    this.wheelOnly.reset(initialPos, initialQuat);
    this.fusedTravelledDistance = 0;
    this.prevFusedPos = { ...initialPos };
  }

  public updateConfig(
    simConfig: SimulationConfig,
    madgwickConfig?: Partial<MadgwickConfig>,
    ekfConfig?: Partial<EkfConfig>,
  ): void {
    this.madgwick.setEarthMagneticField(simConfig.earthMagneticField);
    if (madgwickConfig) this.madgwick.setConfig(madgwickConfig);
    if (ekfConfig) this.ekf.setConfig(ekfConfig);
    this.wheelOnly.setParameters(
      simConfig.robot.wheelRadius,
      simConfig.robot.wheelTrack,
      simConfig.encoderCpr,
    );
  }

  public startCalibration(mode: CalibrationMode, durationSec: number, sampleRateHz: number): void {
    this.calibrator.start(mode, durationSec, sampleRateHz);
  }

  public processSensorPacket(rawPacket: SensorPacket): Omit<WorkerNavigationSnapshot, 'workerMetrics'> {
    const calFinished = this.calibrator.processPacket(rawPacket);
    const calStatus = this.calibrator.getStatus();

    if (calFinished && calStatus.mode === 'stationary' && calStatus.hasValidStationaryCal) {
      // Seed EKF accelerometer bias from stationary calibration without touching ground truth
      const currentEkf = this.ekf.getOutput();
      this.ekf.reset(currentEkf.position, calStatus.accelBias);
      this.madgwick.reset(calStatus.initialOrientation);
      if (this.fusedTravelledDistance < 0.05) {
        this.imuOnly.reset(currentEkf.position, calStatus.initialOrientation);
      }
    }

    const packet = this.calibrator.applyCorrections(rawPacket);
    const dt = packet.dt;

    // 1. Madgwick AHRS orientation estimation
    const madgwickOut = this.madgwick.update(
      packet.gyroscope,
      packet.accelerometer,
      packet.magnetometer,
      dt,
    );

    // 2. Wheel encoder odometry track (independent)
    const wheelRes = this.wheelOnly.update(
      packet.encoder.leftDelta,
      packet.encoder.rightDelta,
      dt,
    );

    // 3. Pure IMU dead-reckoning track (independent)
    const imuTrack = this.imuOnly.update(packet.gyroscope, packet.accelerometer, dt);

    // 4. Loosely-coupled EKF prediction & correction
    this.ekf.predict(packet.accelerometer, madgwickOut.quaternion, dt);
    this.ekf.updateWheelVelocity(
      wheelRes.linearVel,
      wheelRes.yawRate,
      packet.gyroscope.y,
      madgwickOut.quaternion,
    );
    this.ekf.evaluateAndApplyZupt(
      packet.gyroscope,
      packet.accelerometer,
      packet.encoder.leftDelta,
      packet.encoder.rightDelta,
      dt,
    );

    const ekfOut = this.ekf.getOutput();

    if (!ekfOut.zuptActive) {
      const stepDist = Math.hypot(
        ekfOut.position.x - this.prevFusedPos.x,
        ekfOut.position.y - this.prevFusedPos.y,
        ekfOut.position.z - this.prevFusedPos.z,
      );
      if (Number.isFinite(stepDist) && stepDist < 1.0) {
        this.fusedTravelledDistance += stepDist;
      }
    }
    this.prevFusedPos = { ...ekfOut.position };

    const fusedTrack: TrackState = {
      position: { ...ekfOut.position },
      velocity: { ...ekfOut.velocity },
      orientation: { ...madgwickOut.quaternion },
      euler: { ...madgwickOut.euler },
      travelledDistance: this.fusedTravelledDistance,
    };

    return {
      timestamp: rawPacket.timestamp,
      sequence: rawPacket.sequence,
      latestPacket: rawPacket,
      encoderLeftVelocity: wheelRes.leftVel,
      encoderRightVelocity: wheelRes.rightVel,
      encoderLinearVelocity: wheelRes.linearVel,
      madgwick: madgwickOut,
      ekf: ekfOut,
      fusedTrack,
      imuOnlyTrack: imuTrack,
      wheelOnlyTrack: wheelRes.track,
      calibration: calStatus,
    };
  }
}

/**
 * Combined worker pipeline: runs VirtualSensorEngine (physics -> SensorPacket)
 * and passes ONLY the resulting SensorPacket to SensorEstimatorPipeline.
 */
export class SensorWorkerKernel {
  private readonly sensorEngine: VirtualSensorEngine;
  public readonly estimator: SensorEstimatorPipeline;
  private simConfig: SimulationConfig;
  private faults: FaultConfig;
  private lastSequence = 0;

  constructor(
    simConfig: SimulationConfig,
    faults: FaultConfig,
    madgwickConfig?: Partial<MadgwickConfig>,
    ekfConfig?: Partial<EkfConfig>,
  ) {
    this.simConfig = simConfig;
    this.faults = faults;
    this.sensorEngine = new VirtualSensorEngine(simConfig.seed);
    this.estimator = new SensorEstimatorPipeline(simConfig, madgwickConfig, ekfConfig);
  }

  public reset(initialPos: Vec3, initialQuat: Quat = quatIdentity(), seed?: number): void {
    this.lastSequence = 0;
    this.sensorEngine.reset(seed ?? this.simConfig.seed);
    this.estimator.reset(initialPos, initialQuat);
  }

  public updateConfigs(
    simConfig: SimulationConfig,
    faults: FaultConfig,
    madgwickConfig?: Partial<MadgwickConfig>,
    ekfConfig?: Partial<EkfConfig>,
  ): void {
    this.simConfig = simConfig;
    this.faults = faults;
    this.estimator.updateConfig(simConfig, madgwickConfig, ekfConfig);
  }

  public stepFromPhysics(sample: PhysicsSample): Omit<WorkerNavigationSnapshot, 'workerMetrics'> {
    if (sample.sequence <= this.lastSequence) {
      throw new Error(
        `Out-of-order physics sample sequence ${sample.sequence} <= ${this.lastSequence}`,
      );
    }
    this.lastSequence = sample.sequence;

    const packet = this.sensorEngine.generatePacket(sample, this.simConfig, this.faults);
    return this.estimator.processSensorPacket(packet);
  }
}
