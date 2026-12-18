import type {
  CalibrationMode,
  EkfConfig,
  FaultConfig,
  MadgwickConfig,
  PhysicsSample,
  Quat,
  SimulationConfig,
  Vec3,
  WorkerPerformanceMetrics,
} from '../types';
import { SensorWorkerKernel } from './sensorPipeline';
import {
  PHYSICS_STRIDE,
  SNAPSHOT_STRIDE,
  decodePhysicsSampleAt,
  writeSnapshotToBuffer,
} from './transferableCodec';

export type WorkerInboundMessage =
  | {
      type: 'init';
      simConfig: SimulationConfig;
      faults: FaultConfig;
      madgwickConfig: MadgwickConfig;
      ekfConfig: EkfConfig;
      initialPos: Vec3;
      initialQuat: Quat;
    }
  | {
      type: 'reset';
      initialPos: Vec3;
      initialQuat: Quat;
      seed?: number;
    }
  | {
      type: 'config';
      simConfig: SimulationConfig;
      faults: FaultConfig;
      madgwickConfig: MadgwickConfig;
      ekfConfig: EkfConfig;
    }
  | {
      type: 'calibrate';
      mode: CalibrationMode;
      durationSec: number;
    }
  | {
      type: 'physics_buffer';
      buffer: Float64Array;
      count: number;
      enqueuedAtMs: number;
    };

export type WorkerOutboundMessage =
  | {
      type: 'ready';
    }
  | {
      type: 'snapshot_buffer';
      buffer: Float64Array;
      count: number;
      calibration: ReturnType<SensorWorkerKernel['estimator']['calibrator']['getStatus']>;
      workerMetrics: WorkerPerformanceMetrics;
    };

const MAX_INBOUND_QUEUE = 250;

let kernel: SensorWorkerKernel | null = null;
let inboundQueue: PhysicsSample[] = [];
let droppedSamples = 0;
let processedPackets = 0;
let lastSequence = 0;
let processedTimestampsMs: number[] = [];

function recordFusionRate(nowMs: number): number {
  processedTimestampsMs.push(nowMs);
  const cutoff = nowMs - 1000;
  while (processedTimestampsMs.length > 0 && processedTimestampsMs[0] < cutoff) {
    processedTimestampsMs.shift();
  }
  return processedTimestampsMs.length;
}

self.onmessage = (event: MessageEvent<WorkerInboundMessage>) => {
  const msg = event.data;

  switch (msg.type) {
    case 'init': {
      kernel = new SensorWorkerKernel(
        msg.simConfig,
        msg.faults,
        msg.madgwickConfig,
        msg.ekfConfig,
      );
      kernel.reset(msg.initialPos, msg.initialQuat, msg.simConfig.seed);
      inboundQueue = [];
      droppedSamples = 0;
      processedPackets = 0;
      lastSequence = 0;
      processedTimestampsMs = [];
      const readyMsg: WorkerOutboundMessage = { type: 'ready' };
      self.postMessage(readyMsg);
      break;
    }

    case 'reset': {
      if (!kernel) return;
      kernel.reset(msg.initialPos, msg.initialQuat, msg.seed);
      inboundQueue = [];
      droppedSamples = 0;
      processedPackets = 0;
      lastSequence = 0;
      processedTimestampsMs = [];
      break;
    }

    case 'config': {
      if (!kernel) return;
      kernel.updateConfigs(msg.simConfig, msg.faults, msg.madgwickConfig, msg.ekfConfig);
      break;
    }

    case 'calibrate': {
      if (!kernel) return;
      kernel.estimator.startCalibration(msg.mode, msg.durationSec, 100);
      break;
    }

    case 'physics_buffer': {
      if (!kernel) return;
      const tStart = performance.now();
      const total = Math.min(msg.count, Math.floor(msg.buffer.length / PHYSICS_STRIDE));

      for (let i = 0; i < total; i++) {
        if (inboundQueue.length >= MAX_INBOUND_QUEUE) {
          inboundQueue.shift();
          droppedSamples += 1;
        }
        inboundQueue.push(decodePhysicsSampleAt(msg.buffer, i));
      }

      inboundQueue.sort((a, b) => a.sequence - b.sequence);

      const maxOut = inboundQueue.length;
      if (maxOut === 0) return;

      const outBuf = new Float64Array(maxOut * SNAPSHOT_STRIDE);
      let outCount = 0;
      let latestCal = kernel.estimator.calibrator.getStatus();

      while (inboundQueue.length > 0) {
        const sample = inboundQueue.shift()!;
        if (sample.sequence <= lastSequence) {
          droppedSamples += 1;
          continue;
        }
        lastSequence = sample.sequence;
        processedPackets += 1;

        const out = kernel.stepFromPhysics(sample);
        writeSnapshotToBuffer(outBuf, outCount, out);
        outCount += 1;
        latestCal = out.calibration;
        recordFusionRate(performance.now());
      }

      if (outCount > 0) {
        const finalBuf =
          outCount === maxOut ? outBuf : outBuf.slice(0, outCount * SNAPSHOT_STRIDE);
        const nowMs = performance.now();
        const workerMetrics: WorkerPerformanceMetrics = {
          processingLatencyMs: Math.max(0, nowMs - tStart),
          lastSequence,
          queueBacklog: inboundQueue.length,
          droppedSamples,
          achievedFusionHz: processedTimestampsMs.length,
          processedPackets,
        };

        const outMsg: WorkerOutboundMessage = {
          type: 'snapshot_buffer',
          buffer: finalBuf,
          count: outCount,
          calibration: latestCal,
          workerMetrics,
        };
        self.postMessage(outMsg, [finalBuf.buffer]);
      }
      break;
    }
  }
};
