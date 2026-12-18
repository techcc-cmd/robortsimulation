import { describe, expect, it } from 'vitest';
import { quatToEuler } from '../algorithms/quaternion';
import { NavigationMetricsTracker } from '../evaluation/metrics';
import { DemoController } from '../simulation/demoController';
import { RobotPhysicsEngine } from '../simulation/physicsEngine';
import { SimulationClock } from '../simulation/simulationClock';
import { DEFAULT_SIM_CONFIG, FAULT_PRESETS } from '../store/simulationStore';
import { SensorWorkerKernel } from '../workers/sensorPipeline';
import { WirelessPointingSystem } from '../wireless/pointing';
import type { FaultConfig } from '../types';

describe('Autonomous Demo, Lifecycle (Pause/Reset) & Multi-Orientation Mag Calibration', () => {
  it('completes the full 66-second physical demonstration on obstacles course', async () => {
    let faults: FaultConfig = { ...FAULT_PRESETS.normal };
    const physics = new RobotPhysicsEngine('obstacles', DEFAULT_SIM_CONFIG, faults);
    await physics.init();

    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, faults);
    kernel.reset(physics.getSpawnPosition());

    const demo = new DemoController();
    const env = physics.getEnvironment();
    let calTriggered = false;
    let defectMarked = false;

    const callbacks = {
      onSelectEnvironment: () => {},
      onStartCalibration: (dur: number) => {
        calTriggered = true;
        kernel.estimator.startCalibration('stationary', dur, 100);
      },
      onSetFaults: (patch: Partial<FaultConfig>) => {
        faults = { ...faults, ...patch };
        physics.setConfigs(DEFAULT_SIM_CONFIG, faults);
        kernel.updateConfigs(DEFAULT_SIM_CONFIG, faults);
      },
      onMarkDefect: () => {
        defectMarked = true;
      },
    };

    demo.start(0, callbacks);

    let lastTruth;
    let lastSnap;
    let maxY = 0;

    for (let i = 1; i <= 6650; i++) {
      const t = i * 0.01;
      const rs = physics.getRenderState();
      const { command } = demo.update(t, rs.position, rs.orientation, env, callbacks);
      lastTruth = physics.step(t, 0.01, i, command);
      lastSnap = kernel.stepFromPhysics(lastTruth);
      maxY = Math.max(maxY, lastTruth.position.y);
    }

    expect(calTriggered).toBe(true);
    expect(defectMarked).toBe(true);
    expect(lastTruth!.distanceTravelled).toBeGreaterThan(10.0);
    expect(maxY).toBeGreaterThan(0.25); // climbed the ramp section
    expect(lastSnap!.ekf.zuptActive).toBe(true); // stationary ZUPT at end
    expect(lastSnap!.ekf.numericalHealth).toBe('nominal');

    physics.dispose();
  });

  it('pauses SimulationClock and resets physics, estimators, pointing and metrics cleanly', async () => {
    const clock = new SimulationClock(100);
    let steps = 0;
    clock.tick(1000, 10, () => {
      steps++;
    });
    clock.tick(1100, 10, () => {
      steps++;
    });
    expect(steps).toBe(10);
    clock.pause();
    expect(clock.getSimTime()).toBeCloseTo(0.1, 4);

    const physics = new RobotPhysicsEngine('straight', DEFAULT_SIM_CONFIG, FAULT_PRESETS.normal);
    await physics.init();
    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, FAULT_PRESETS.normal);
    const metrics = new NavigationMetricsTracker();
    const pointing = new WirelessPointingSystem();

    const cmd = { throttle: 1, steer: 0, maxSpeed: 0.5, emergencyStop: false };
    for (let i = 1; i <= 100; i++) {
      const truth = physics.step(i * 0.01, 0.01, i, cmd);
      const snap = kernel.stepFromPhysics(truth);
      metrics.update(
        truth,
        quatToEuler(truth.orientation).yaw,
        snap.fusedTrack,
        snap.imuOnlyTrack,
        snap.wheelOnlyTrack,
        snap.ekf.positionUncertaintyNorm,
      );
    }

    expect(metrics.getLatest().sampleCount).toBe(100);

    // Reset all subsystems
    physics.reset();
    kernel.reset(physics.getSpawnPosition());
    metrics.reset();
    pointing.reset();
    clock.reset();

    expect(clock.getSimTime()).toBe(0);
    expect(metrics.getLatest().sampleCount).toBe(0);
    const truthAfterReset = physics.step(0.01, 0.01, 1, {
      throttle: 0,
      steer: 0,
      maxSpeed: 0.45,
      emergencyStop: false,
    });
    expect(truthAfterReset.distanceTravelled).toBeLessThan(1e-4);

    physics.dispose();
  });

  it('recovers hard-iron magnetometer bias via multi-orientation calibration', () => {
    const hardIron = { x: 18, y: -12, z: 9 };
    const faults: FaultConfig = {
      ...FAULT_PRESETS.normal,
      magNoiseStd: 0.2,
      magHardIronBias: hardIron,
      magInterferenceStrength: 0,
    };

    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, faults);
    kernel.reset({ x: 0, y: 0.095, z: 0 });
    kernel.estimator.startCalibration('magnetometer_multi', 3.6, 100);

    let lastSnap;
    for (let i = 1; i <= 360; i++) {
      const yaw = (i / 360) * 2 * Math.PI;
      const half = 0.5 * yaw;
      lastSnap = kernel.stepFromPhysics({
        timestamp: i * 0.01,
        sequence: i,
        dt: 0.01,
        position: { x: 0, y: 0.095, z: 0 },
        velocity: { x: 0, y: 0, z: 0 },
        orientation: { w: Math.cos(half), x: 0, y: Math.sin(half), z: 0 },
        angularVelocity: { x: 0, y: 1.745, z: 0 },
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

    expect(lastSnap!.calibration.magCalibrated).toBe(true);
    expect(lastSnap!.calibration.magHardIronOffset.x).toBeCloseTo(18, 0);
    expect(lastSnap!.calibration.magHardIronOffset.z).toBeCloseTo(9, 0);
  });
});
