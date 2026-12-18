import { describe, expect, it } from 'vitest';
import { RobotPhysicsEngine } from '../simulation/physicsEngine';
import { DEFAULT_SIM_CONFIG, FAULT_PRESETS } from '../store/simulationStore';
import { SensorWorkerKernel } from '../workers/sensorPipeline';
import {
  SNAPSHOT_STRIDE,
  decodePhysicsSampleAt,
  decodeSnapshotFromBuffer,
  encodePhysicsBatch,
  writeSnapshotToBuffer,
} from '../workers/transferableCodec';
import { RingBuffer } from '../utils/ringBuffer';
import type { ChartSample } from '../types';

describe('Performance Diagnostics & Transferable Codec Verification', () => {
  it('encodes and decodes PhysicsSample and WorkerNavigationSnapshot losslessly via Float64Array', async () => {
    const physics = new RobotPhysicsEngine('straight', DEFAULT_SIM_CONFIG, FAULT_PRESETS.normal);
    await physics.init();
    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, FAULT_PRESETS.normal);
    kernel.reset(physics.getSpawnPosition());

    const sample = physics.step(0.01, 0.01, 1, {
      throttle: 0.8,
      steer: 0.2,
      maxSpeed: 0.5,
      emergencyStop: false,
    });
    const encodedPhys = encodePhysicsBatch([sample]);
    const decodedPhys = decodePhysicsSampleAt(encodedPhys, 0);

    expect(decodedPhys.sequence).toBe(sample.sequence);
    expect(decodedPhys.position.z).toBeCloseTo(sample.position.z, 10);
    expect(decodedPhys.wheelLeftRad).toBeCloseTo(sample.wheelLeftRad, 10);

    const out = kernel.stepFromPhysics(decodedPhys);
    const outBuf = new Float64Array(SNAPSHOT_STRIDE);
    writeSnapshotToBuffer(outBuf, 0, out);

    const decodedSnap = decodeSnapshotFromBuffer(outBuf, 0, out.calibration, {
      processingLatencyMs: 0.5,
      lastSequence: 1,
      queueBacklog: 0,
      droppedSamples: 0,
      achievedFusionHz: 100,
      processedPackets: 1,
    });

    expect(decodedSnap.sequence).toBe(out.sequence);
    expect(decodedSnap.latestPacket.accelerometer.y).toBeCloseTo(
      out.latestPacket.accelerometer.y,
      10,
    );
    expect(decodedSnap.ekf.position.z).toBeCloseTo(out.ekf.position.z, 10);
    expect(decodedSnap.madgwick.quaternion.w).toBeCloseTo(out.madgwick.quaternion.w, 10);

    physics.dispose();
  });

  it('measures optimized 1000-step (10s @ 100Hz) physics and sensor-fusion throughput', async () => {
    const physics = new RobotPhysicsEngine('obstacles', DEFAULT_SIM_CONFIG, FAULT_PRESETS.normal);
    await physics.init();
    const kernel = new SensorWorkerKernel(DEFAULT_SIM_CONFIG, FAULT_PRESETS.normal);
    kernel.reset(physics.getSpawnPosition());

    const cmd = { throttle: 1, steer: 0.25, maxSpeed: 0.5, emergencyStop: false };
    const ring = new RingBuffer<ChartSample>(6000);

    for (let i = 1; i <= 50; i++) {
      const s = physics.step(i * 0.01, 0.01, i, cmd);
      kernel.stepFromPhysics(s);
    }

    let physMsTotal = 0;
    let kernelMsTotal = 0;
    const steps = 1000;

    for (let i = 51; i <= 50 + steps; i++) {
      const t0 = performance.now();
      const s = physics.step(i * 0.01, 0.01, i, cmd);
      const t1 = performance.now();
      const out = kernel.stepFromPhysics(s);
      const t2 = performance.now();

      physMsTotal += t1 - t0;
      kernelMsTotal += t2 - t1;

      ring.push({
        t: s.timestamp,
        ax: out.latestPacket.accelerometer.x,
        ay: out.latestPacket.accelerometer.y,
        az: out.latestPacket.accelerometer.z,
        gx: out.latestPacket.gyroscope.x,
        gy: out.latestPacket.gyroscope.y,
        gz: out.latestPacket.gyroscope.z,
        mx: out.latestPacket.magnetometer.x,
        my: out.latestPacket.magnetometer.y,
        mz: out.latestPacket.magnetometer.z,
        encL: out.encoderLeftVelocity,
        encR: out.encoderRightVelocity,
        rollDeg: 0,
        pitchDeg: 0,
        yawDeg: 0,
        distTrue: s.distanceTravelled,
        distEst: out.fusedTrack.travelledDistance,
        trueX: s.position.x,
        trueZ: s.position.z,
        estX: out.fusedTrack.position.x,
        estZ: out.fusedTrack.position.z,
        imuX: out.imuOnlyTrack.position.x,
        imuZ: out.imuOnlyTrack.position.z,
        encX: out.wheelOnlyTrack.position.x,
        encZ: out.wheelOnlyTrack.position.z,
        errImu: 0,
        errEnc: 0,
        errFused: 0,
        ekfUncertainty: out.ekf.positionUncertaintyNorm,
        pointingErrorDeg: 0,
      });
    }

    const tSlice0 = performance.now();
    for (let k = 0; k < 20; k++) {
      ring.getDecimatedSlice((c) => c.t >= 0, 220);
    }
    const tSlice1 = performance.now();

    const avgPhysMs = physMsTotal / steps;
    const avgKernelMs = kernelMsTotal / steps;
    const avgSliceMs = (tSlice1 - tSlice0) / 20;

    console.log(
      `[BENCHMARK_AFTER] avgPhysStep=${avgPhysMs.toFixed(4)}ms avgFusionStep=${avgKernelMs.toFixed(4)}ms avgChartSlice=${avgSliceMs.toFixed(4)}ms`,
    );

    expect(avgPhysMs).toBeLessThan(8.0);
    expect(avgKernelMs).toBeLessThan(5.0);

    physics.dispose();
  });
});
