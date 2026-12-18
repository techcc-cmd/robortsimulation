import type { SimulatedCommStats, Vec3 } from '../types';
import { SeededRandom } from '../utils/seededRandom';

interface DelayedPacket {
  deliverAtSec: number;
  sequence: number;
  estimatedPosition: Vec3;
}

/**
 * Simulated wireless link channel model (latency, stochastic packet loss, distance + misalignment attenuation).
 * Strictly labeled as simulated telemetry: does not claim RF validation inside metallic pipes or bends.
 */
export class SimulatedWirelessLink {
  private readonly rng: SeededRandom;
  private queue: DelayedPacket[] = [];
  private totalPackets = 0;
  private receivedPackets = 0;
  private droppedPackets = 0;
  private lastReceivedSequence = 0;
  private lastDeliveredPosition: Vec3 = { x: 0, y: 0.1, z: 0 };

  constructor(seed = 4242) {
    this.rng = new SeededRandom(seed);
  }

  public reset(seed?: number): void {
    if (seed !== undefined) this.rng.reseed(seed);
    this.queue = [];
    this.totalPackets = 0;
    this.receivedPackets = 0;
    this.droppedPackets = 0;
    this.lastReceivedSequence = 0;
    this.lastDeliveredPosition = { x: 0, y: 0.1, z: 0 };
  }

  public transmitAndReceive(
    simTimeSec: number,
    sequence: number,
    estimatedPosition: Vec3,
    rangeMeters: number,
    pointingOffsetDeg: number,
    latencyMs: number,
    packetLossProb: number,
  ): { receivedPositionForPointing: Vec3; stats: SimulatedCommStats } {
    this.totalPackets += 1;

    if (this.rng.next() < Math.max(0, Math.min(0.95, packetLossProb))) {
      this.droppedPackets += 1;
    } else {
      const deliverAtSec = simTimeSec + Math.max(0, latencyMs) / 1000;
      this.queue.push({
        deliverAtSec,
        sequence,
        estimatedPosition: { ...estimatedPosition },
      });
      // Cap delayed packet queue to prevent unbounded memory on extreme latency
      if (this.queue.length > 500) {
        this.queue.shift();
      }
    }

    while (this.queue.length > 0 && this.queue[0].deliverAtSec <= simTimeSec) {
      const pkt = this.queue.shift()!;
      this.receivedPackets += 1;
      this.lastReceivedSequence = pkt.sequence;
      this.lastDeliveredPosition = pkt.estimatedPosition;
    }

    // Simplified analytical path loss + directional antenna misalignment attenuation (simulated only)
    const d = Math.max(1, rangeMeters);
    const pathLossDb = 40 + 22 * Math.log10(d);
    const misalignmentLossDb = Math.min(25, 0.08 * pointingOffsetDeg * pointingOffsetDeg);
    const txPowerDbm = 20;
    const signalStrengthDbm = txPowerDbm - pathLossDb - misalignmentLossDb;

    const lossRate = this.totalPackets > 0 ? this.droppedPackets / this.totalPackets : 0;

    return {
      receivedPositionForPointing: { ...this.lastDeliveredPosition },
      stats: {
        simulatedLatencyMs: latencyMs,
        packetLossRate: lossRate,
        signalStrengthDbm,
        receivedPackets: this.receivedPackets,
        droppedPackets: this.droppedPackets,
        totalPackets: this.totalPackets,
        lastReceivedSequence: this.lastReceivedSequence,
        isLinkDegraded: packetLossProb > 0.15 || pointingOffsetDeg > 20 || signalStrengthDbm < -85,
      },
    };
  }
}
