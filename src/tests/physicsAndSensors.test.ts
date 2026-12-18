import { describe, expect, it } from 'vitest';
import { quatToEuler } from '../algorithms/quaternion';
import { buildDefectObservation } from '../evaluation/groundTruthComparison';
import { VirtualSensorEngine } from '../sensors/sensorEngine';
import { DEFAULT_SIM_CONFIG, FAULT_PRESETS } from '../store/simulationStore';
import { RobotPhysicsEngine } from '../simulation/physicsEngine';
import { SensorWorkerKernel } from '../workers/sensorPipeline';
import { computeTargetAngles } from '../wireless/pointing';
import type { DriveCommand, FaultConfig } from '../types';

function makeZeroFaults(): FaultConfig {
  return {
    ...FAULT_PRESETS.normal,
    accelNoiseStd: 0,
    accelBias: { x: 0, y: 0, z: 0 },
    accelBiasDriftStd: 0,
    accelScaleError: 0,
    gyroNoiseStd: 0,
    gyroBias: { x: 0, y: 0, z: 0 },
    gyroBiasDriftStd: 0,
    magNoiseStd: 0,
    magHardIronBias: { x: 0, y: 0, z: 0 },
    magSoftIronScale: { x: 1, y: 1, z: 1 },
    magInterferenceStrength: 0,
    encoderNoiseStdTicks: 0,
    wheelSlipRatio: 0,
  };
}

describe('Rapier Physics, Virtual Sensors, Calibration & Navigation Pipeline Integration', () => {
  it('measures ~1g on +Y and near-zero velocity when stationary', async () => {
    const faults = makeZeroFaults();
    const physics = new RobotPhysicsEngine('straight', DEFAULT_SIM_CONFIG, faults);
    await physics.init();

    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, faults);
    kernel.reset(physics.getSpawnPosition());

    const idleCmd: DriveCommand = { throttle: 0, steer: 0, maxSpeed: 0.45, emergencyStop: false };
    let lastSnap;
    let lastTruth;

    for (let i = 1; i <= 60; i++) {
      lastTruth = physics.step(i * 0.01, 0.01, i, idleCmd);
      lastSnap = kernel.stepFromPhysics(lastTruth);
    }

    expect(Math.hypot(lastTruth!.velocity.x, lastTruth!.velocity.y, lastTruth!.velocity.z)).toBeLessThan(0.02);
    expect(lastSnap!.latestPacket.accelerometer.y).toBeCloseTo(9.80665, 1);
    expect(Math.abs(lastSnap!.latestPacket.accelerometer.x)).toBeLessThan(0.1);
    expect(Math.abs(lastSnap!.latestPacket.accelerometer.z)).toBeLessThan(0.1);
    expect(lastSnap!.ekf.zuptActive).toBe(true);

    physics.dispose();
  });

  it('increases encoder counts consistently on straight drive and reaches low dynamic accel at cruise', async () => {
    const faults = makeZeroFaults();
    const physics = new RobotPhysicsEngine('straight', DEFAULT_SIM_CONFIG, faults);
    await physics.init();

    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, faults);
    kernel.reset(physics.getSpawnPosition());

    const fwdCmd: DriveCommand = { throttle: 1, steer: 0, maxSpeed: 0.45, emergencyStop: false };
    let prevLeft = 0;
    let prevRight = 0;
    let lastSnap;
    let lastTruth;

    for (let i = 1; i <= 250; i++) {
      lastTruth = physics.step(i * 0.01, 0.01, i, fwdCmd);
      lastSnap = kernel.stepFromPhysics(lastTruth);
      if (i > 20) {
        expect(lastSnap.latestPacket.encoder.leftTicks).toBeGreaterThanOrEqual(prevLeft);
        expect(lastSnap.latestPacket.encoder.rightTicks).toBeGreaterThanOrEqual(prevRight);
      }
      prevLeft = lastSnap.latestPacket.encoder.leftTicks;
      prevRight = lastSnap.latestPacket.encoder.rightTicks;
    }

    expect(lastTruth!.position.z).toBeGreaterThan(0.75);
    expect(lastSnap!.latestPacket.encoder.leftTicks).toBeGreaterThan(1000);
    // At steady cruise after 2.5s, longitudinal specific force should be low
    expect(Math.abs(lastSnap!.latestPacket.accelerometer.z)).toBeLessThan(0.35);
    // Fused EKF position should closely track true Z position
    expect(Math.abs(lastSnap!.fusedTrack.position.z - lastTruth!.position.z)).toBeLessThan(0.15);

    physics.dispose();
  });

  it('decreases signed encoder counts during reverse movement', async () => {
    const faults = makeZeroFaults();
    const physics = new RobotPhysicsEngine('straight', DEFAULT_SIM_CONFIG, faults);
    await physics.init();

    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, faults);
    kernel.reset(physics.getSpawnPosition());

    // Move forward first so we have room behind
    const fwd: DriveCommand = { throttle: 1, steer: 0, maxSpeed: 0.5, emergencyStop: false };
    for (let i = 1; i <= 150; i++) {
      const t = physics.step(i * 0.01, 0.01, i, fwd);
      kernel.stepFromPhysics(t);
    }

    const rev: DriveCommand = { throttle: -1, steer: 0, maxSpeed: 0.5, emergencyStop: false };
    let snapAfterFwd = 0;
    let lastSnap;
    for (let i = 151; i <= 300; i++) {
      const t = physics.step(i * 0.01, 0.01, i, rev);
      lastSnap = kernel.stepFromPhysics(t);
      if (i === 151) snapAfterFwd = lastSnap.latestPacket.encoder.leftTicks;
    }

    expect(lastSnap!.latestPacket.encoder.leftTicks).toBeLessThan(snapAfterFwd);
    expect(lastSnap!.latestPacket.encoder.rightTicks).toBeLessThan(snapAfterFwd);

    physics.dispose();
  });

  it('responds with positive yaw rate and heading change during a left turn', async () => {
    const faults = makeZeroFaults();
    const physics = new RobotPhysicsEngine('straight', DEFAULT_SIM_CONFIG, faults);
    await physics.init();

    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, faults);
    kernel.reset(physics.getSpawnPosition());

    const turnCmd: DriveCommand = { throttle: 0.4, steer: 1.0, maxSpeed: 0.45, emergencyStop: false };
    let maxGyroY = 0;
    let lastSnap;
    let lastTruth;

    for (let i = 1; i <= 160; i++) {
      lastTruth = physics.step(i * 0.01, 0.01, i, turnCmd);
      lastSnap = kernel.stepFromPhysics(lastTruth);
      maxGyroY = Math.max(maxGyroY, lastSnap.latestPacket.gyroscope.y);
    }

    expect(maxGyroY).toBeGreaterThan(0.2);
    const trueYawDeg = (quatToEuler(lastTruth!.orientation).yaw * 180) / Math.PI;
    const estYawDeg = (lastSnap!.madgwick.euler.yaw * 180) / Math.PI;
    expect(trueYawDeg).toBeGreaterThan(20);
    expect(estYawDeg).toBeGreaterThan(15);

    physics.dispose();
  });

  it('reflects pitch and gravity projection on inclined pipeline', async () => {
    const faults = makeZeroFaults();
    const physics = new RobotPhysicsEngine('inclined', DEFAULT_SIM_CONFIG, faults);
    await physics.init();

    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, faults);
    kernel.reset(physics.getSpawnPosition());

    const fwd: DriveCommand = { throttle: 1, steer: 0, maxSpeed: 0.7, emergencyStop: false };
    let maxPitchDeg = 0;
    let lastTruth;
    let lastSnap;

    // Drive ~10 seconds to climb well onto the 10-deg incline
    for (let i = 1; i <= 1000; i++) {
      lastTruth = physics.step(i * 0.01, 0.01, i, fwd);
      lastSnap = kernel.stepFromPhysics(lastTruth);
      maxPitchDeg = Math.max(maxPitchDeg, (lastSnap.madgwick.euler.pitch * 180) / Math.PI);
    }

    expect(lastTruth!.position.y).toBeGreaterThan(0.5);
    expect(maxPitchDeg).toBeGreaterThan(5);
    expect(lastSnap!.fusedTrack.position.y).toBeGreaterThan(0.3);

    physics.dispose();
  });

  it('causes encoder odometry to overshoot ground truth under wheel slip', async () => {
    const slipFaults: FaultConfig = { ...makeZeroFaults(), wheelSlipRatio: 0.45 };
    const physics = new RobotPhysicsEngine('straight', DEFAULT_SIM_CONFIG, slipFaults);
    await physics.init();

    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, slipFaults);
    kernel.reset(physics.getSpawnPosition());

    const fwd: DriveCommand = { throttle: 1, steer: 0, maxSpeed: 0.6, emergencyStop: false };
    let lastTruth;
    let lastSnap;
    for (let i = 1; i <= 250; i++) {
      lastTruth = physics.step(i * 0.01, 0.01, i, fwd);
      lastSnap = kernel.stepFromPhysics(lastTruth);
    }

    expect(lastSnap!.wheelOnlyTrack.travelledDistance).toBeGreaterThan(
      lastTruth!.distanceTravelled + 0.15,
    );

    physics.dispose();
  });

  it('increases sensor variance with noise and exhibits uncorrected gyro bias drift', () => {
    const lowFaults = makeZeroFaults();
    const highFaults: FaultConfig = {
      ...makeZeroFaults(),
      accelNoiseStd: 0.25,
      gyroNoiseStd: 0.05,
      gyroBias: { x: 0, y: 0.03, z: 0 },
    };

    const engLow = new VirtualSensorEngine(101);
    const engHigh = new VirtualSensorEngine(101);
    const kernelBias = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, highFaults);
    kernelBias.reset({ x: 0, y: 0.095, z: 0 });

    const axVals: number[] = [];
    for (let i = 1; i <= 200; i++) {
      const sample = {
        timestamp: i * 0.01,
        sequence: i,
        dt: 0.01,
        position: { x: 0, y: 0.095, z: 0 },
        velocity: { x: 0, y: 0, z: 0 },
        orientation: { w: 1, x: 0, y: 0, z: 0 },
        angularVelocity: { x: 0, y: 0, z: 0 },
        wheelLeftRad: 0,
        wheelRightRad: 0,
        wheelLeftOmega: 0,
        wheelRightOmega: 0,
        actualSlipRatio: 0,
        localMagneticDisturbance: { x: 0, y: 0, z: 0 },
        isColliding: false,
        groundContactCount: 4,
        distanceTravelled: 0,
      };
      const pLow = engLow.generatePacket(sample, DEFAULT_SIM_CONFIG, lowFaults);
      const pHigh = engHigh.generatePacket(sample, DEFAULT_SIM_CONFIG, highFaults);
      expect(pLow.accelerometer.x).toBe(0);
      axVals.push(pHigh.accelerometer.x);
      kernelBias.stepFromPhysics(sample);
    }

    const mean = axVals.reduce((a, b) => a + b, 0) / axVals.length;
    const variance = axVals.reduce((s, v) => s + (v - mean) ** 2, 0) / axVals.length;
    expect(variance).toBeGreaterThan(0.03);

    // Uncorrected raw gyro integration should have drifted ~ 0.03 * 2.0 = 0.06 rad (~3.4 deg)
    const rawYawDeg = (kernelBias.estimator.madgwick.update({ x: 0, y: 0, z: 0 }, { x: 0, y: 9.81, z: 0 }, null, 0).rawGyroEuler.yaw * 180) / Math.PI;
    expect(Math.abs(rawYawDeg)).toBeGreaterThan(2.0);
  });

  it('calibrates stationary gyroscope bias accurately and warns on motion', () => {
    const biasedFaults: FaultConfig = {
      ...makeZeroFaults(),
      gyroBias: { x: 0.012, y: -0.025, z: 0.008 },
      accelBias: { x: 0.05, y: -0.08, z: 0.04 },
    };
    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, biasedFaults);
    kernel.reset({ x: 0, y: 0.095, z: 0 });
    kernel.estimator.startCalibration('stationary', 1.0, 100);

    let lastSnap;
    for (let i = 1; i <= 100; i++) {
      lastSnap = kernel.stepFromPhysics({
        timestamp: i * 0.01,
        sequence: i,
        dt: 0.01,
        position: { x: 0, y: 0.095, z: 0 },
        velocity: { x: 0, y: 0, z: 0 },
        orientation: { w: 1, x: 0, y: 0, z: 0 },
        angularVelocity: { x: 0, y: 0, z: 0 },
        wheelLeftRad: 0,
        wheelRightRad: 0,
        wheelLeftOmega: 0,
        wheelRightOmega: 0,
        actualSlipRatio: 0,
        localMagneticDisturbance: { x: 0, y: 0, z: 0 },
        isColliding: false,
        groundContactCount: 4,
        distanceTravelled: 0,
      });
    }

    expect(lastSnap!.calibration.phase).toBe('complete');
    expect(lastSnap!.calibration.gyroBias.y).toBeCloseTo(-0.025, 4);
    expect(lastSnap!.calibration.accelBias.y).toBeCloseTo(-0.08, 4);

    // Now test warning when moving during calibration
    kernel.estimator.startCalibration('stationary', 0.5, 100);
    for (let i = 101; i <= 150; i++) {
      lastSnap = kernel.stepFromPhysics({
        timestamp: i * 0.01,
        sequence: i,
        dt: 0.01,
        position: { x: 0, y: 0.095, z: (i - 100) * 0.01 },
        velocity: { x: 0, y: 0, z: 1.0 },
        orientation: { w: 1, x: 0, y: 0, z: 0 },
        angularVelocity: { x: 0, y: 0.8, z: 0 },
        wheelLeftRad: (i - 100) * 0.2,
        wheelRightRad: (i - 100) * 0.2,
        wheelLeftOmega: 20,
        wheelRightOmega: 20,
        actualSlipRatio: 0,
        localMagneticDisturbance: { x: 0, y: 0, z: 0 },
        isColliding: false,
        groundContactCount: 4,
        distanceTravelled: (i - 100) * 0.01,
      });
    }
    expect(lastSnap!.calibration.phase).toBe('warning');
    expect(lastSnap!.calibration.hasValidStationaryCal).toBe(false);
  });

  it('verifies wireless pointing geometry, defect observation isolation, and sequence order enforcement', () => {
    const res = computeTargetAngles({ x: 0, y: 0, z: 0 }, { x: 3, y: 3, z: 3 });
    expect(res.valid).toBe(true);
    expect((res.azimuthRad * 180) / Math.PI).toBeCloseTo(45, 5);
    expect((res.elevationRad * 180) / Math.PI).toBeCloseTo(
      (Math.atan2(3, Math.hypot(3, 3)) * 180) / Math.PI,
      5,
    );

    const obs = buildDefectObservation(
      1,
      'Crack',
      {
        position: { x: 0.1, y: 0.1, z: 5.0 },
        velocity: { x: 0, y: 0, z: 0 },
        orientation: { w: 1, x: 0, y: 0, z: 0 },
        euler: { roll: 0, pitch: 0, yaw: 0, headingDeg: 0 },
        travelledDistance: 5.0,
      },
      0.08,
      {
        timestamp: 12.0,
        sequence: 1200,
        dt: 0.01,
        position: { x: 0, y: 0.095, z: 5.4 },
        velocity: { x: 0, y: 0, z: 0 },
        orientation: { w: 1, x: 0, y: 0, z: 0 },
        angularVelocity: { x: 0, y: 0, z: 0 },
        wheelLeftRad: 0,
        wheelRightRad: 0,
        wheelLeftOmega: 0,
        wheelRightOmega: 0,
        actualSlipRatio: 0,
        localMagneticDisturbance: { x: 0, y: 0, z: 0 },
        isColliding: false,
        groundContactCount: 4,
        distanceTravelled: 5.4,
      },
    );

    // Defect estimated position uses estimated pose + 0.45m camera offset, never ground truth!
    expect(obs.estimatedDefectPosition.z).toBeCloseTo(5.45, 4);
    expect(obs.trueDefectPosition.z).toBeCloseTo(5.85, 4);
    expect(obs.localizationErrorAtMark).toBeGreaterThan(0.35);

    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, makeZeroFaults());
    kernel.reset({ x: 0, y: 0.095, z: 0 });
    const sample1 = {
      timestamp: 0.01,
      sequence: 2,
      dt: 0.01,
      position: { x: 0, y: 0.095, z: 0 },
      velocity: { x: 0, y: 0, z: 0 },
      orientation: { w: 1, x: 0, y: 0, z: 0 },
      angularVelocity: { x: 0, y: 0, z: 0 },
      wheelLeftRad: 0,
      wheelRightRad: 0,
      wheelLeftOmega: 0,
      wheelRightOmega: 0,
      actualSlipRatio: 0,
      localMagneticDisturbance: { x: 0, y: 0, z: 0 },
      isColliding: false,
      groundContactCount: 4,
      distanceTravelled: 0,
    };
    kernel.stepFromPhysics(sample1);
    expect(() => kernel.stepFromPhysics({ ...sample1, sequence: 1 })).toThrow();
  });
});
