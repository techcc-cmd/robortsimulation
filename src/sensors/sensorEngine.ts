import type {
  FaultConfig,
  PhysicsSample,
  SensorPacket,
  SensorSource,
  SensorSourceMetadata,
  SimulationConfig,
} from '../types';
import { SeededRandom } from '../utils/seededRandom';
import { VirtualAccelerometer } from './accelerometer';
import { VirtualGyroscope } from './gyroscope';
import { VirtualMagnetometer } from './magnetometer';
import { VirtualWheelEncoders } from './wheelEncoder';

/**
 * Generates realistic virtual SensorPacket measurements strictly from PhysicsSample state.
 * Never outputs ground truth pose directly into estimator channels.
 */
export class VirtualSensorEngine {
  private readonly accel = new VirtualAccelerometer();
  private readonly gyro = new VirtualGyroscope();
  private readonly mag = new VirtualMagnetometer();
  private readonly encoders = new VirtualWheelEncoders();
  private readonly rng: SeededRandom;

  constructor(seed = 1337) {
    this.rng = new SeededRandom(seed);
  }

  public reset(seed?: number): void {
    if (seed !== undefined) {
      this.rng.reseed(seed);
    }
    this.accel.reset();
    this.gyro.reset();
    this.encoders.reset();
  }

  public generatePacket(
    sample: PhysicsSample,
    simConfig: SimulationConfig,
    faults: FaultConfig,
  ): SensorPacket {
    const accelerometer = this.accel.sample(
      sample.velocity,
      sample.orientation,
      sample.dt,
      {
        noiseStd: faults.accelNoiseStd,
        constantBias: faults.accelBias,
        biasDriftStd: faults.accelBiasDriftStd,
        scaleError: faults.accelScaleError,
      },
      this.rng,
    );

    const gyroscope = this.gyro.sample(
      sample.angularVelocity,
      sample.orientation,
      sample.dt,
      {
        noiseStd: faults.gyroNoiseStd,
        constantBias: faults.gyroBias,
        biasDriftStd: faults.gyroBiasDriftStd,
      },
      this.rng,
    );

    const magnetometer = this.mag.sample(
      sample.orientation,
      sample.localMagneticDisturbance,
      sample.timestamp,
      {
        earthFieldWorld: simConfig.earthMagneticField,
        noiseStd: faults.magNoiseStd,
        hardIronBias: faults.magHardIronBias,
        softIronScale: faults.magSoftIronScale,
        interferenceStrength: faults.magInterferenceStrength,
      },
      this.rng,
    );

    const encoder = this.encoders.sample(
      sample.wheelLeftRad,
      sample.wheelRightRad,
      simConfig.encoderCpr,
      faults.encoderNoiseStdTicks,
      this.rng,
    );

    return {
      timestamp: sample.timestamp,
      sequence: sample.sequence,
      dt: sample.dt,
      accelerometer,
      gyroscope,
      magnetometer,
      encoder,
    };
  }
}

/**
 * Reusable SensorSource adapter for the physics-based simulation.
 * Allows future drop-in implementations for ESP32 / MPU9250 / BNO055 over WebSerial or WebSocket.
 */
export class PhysicsSimulationSensorSource implements SensorSource {
  public readonly metadata: SensorSourceMetadata = {
    id: 'physics-sim-v1',
    type: 'simulation',
    label: 'Physics-Based Simulation',
    hardwareHint: 'Future target: ESP32 + MPU9250 / BNO055 + Quadrature Encoders (Serial / WebSocket)',
    connected: true,
  };

  private active = false;
  private listeners = new Set<(packet: SensorPacket) => void>();

  public start(): void {
    this.active = true;
  }

  public stop(): void {
    this.active = false;
  }

  public reset(): void {
    // State reset handled via worker/engine lifecycle
  }

  public emit(packet: SensorPacket): void {
    if (!this.active) return;
    for (const listener of this.listeners) {
      listener(packet);
    }
  }

  public onPacket(listener: (packet: SensorPacket) => void): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }
}

/**
 * Hardware integration contract template (not connected; no fake connectivity).
 * Documented interface for future ESP32 WebSerial/WebSocket telemetry transport.
 */
export interface ExternalHardwareTransportConfig {
  protocol: 'webserial' | 'websocket';
  baudRate?: number;
  endpointUrl?: string;
  imuChip: 'MPU9250' | 'BNO055' | 'ICM20948';
  encoderCpr: number;
}
