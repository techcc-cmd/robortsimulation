import type {
  CalibrationStatus,
  NumericalHealth,
  PhysicsSample,
  WorkerNavigationSnapshot,
  WorkerPerformanceMetrics,
} from '../types';
import { quatToEuler } from '../algorithms/quaternion';

export const PHYSICS_STRIDE = 27;
export const SNAPSHOT_STRIDE = 65;

export function encodePhysicsBatch(samples: PhysicsSample[]): Float64Array {
  const buf = new Float64Array(samples.length * PHYSICS_STRIDE);
  for (let i = 0; i < samples.length; i++) {
    const s = samples[i];
    const o = i * PHYSICS_STRIDE;
    buf[o] = s.timestamp;
    buf[o + 1] = s.sequence;
    buf[o + 2] = s.dt;
    buf[o + 3] = s.position.x;
    buf[o + 4] = s.position.y;
    buf[o + 5] = s.position.z;
    buf[o + 6] = s.velocity.x;
    buf[o + 7] = s.velocity.y;
    buf[o + 8] = s.velocity.z;
    buf[o + 9] = s.orientation.w;
    buf[o + 10] = s.orientation.x;
    buf[o + 11] = s.orientation.y;
    buf[o + 12] = s.orientation.z;
    buf[o + 13] = s.angularVelocity.x;
    buf[o + 14] = s.angularVelocity.y;
    buf[o + 15] = s.angularVelocity.z;
    buf[o + 16] = s.wheelLeftRad;
    buf[o + 17] = s.wheelRightRad;
    buf[o + 18] = s.wheelLeftOmega;
    buf[o + 19] = s.wheelRightOmega;
    buf[o + 20] = s.actualSlipRatio;
    buf[o + 21] = s.localMagneticDisturbance.x;
    buf[o + 22] = s.localMagneticDisturbance.y;
    buf[o + 23] = s.localMagneticDisturbance.z;
    buf[o + 24] = s.isColliding ? 1 : 0;
    buf[o + 25] = s.groundContactCount;
    buf[o + 26] = s.distanceTravelled;
  }
  return buf;
}

export function decodePhysicsSampleAt(buf: Float64Array, index: number): PhysicsSample {
  const o = index * PHYSICS_STRIDE;
  return {
    timestamp: buf[o],
    sequence: buf[o + 1],
    dt: buf[o + 2],
    position: { x: buf[o + 3], y: buf[o + 4], z: buf[o + 5] },
    velocity: { x: buf[o + 6], y: buf[o + 7], z: buf[o + 8] },
    orientation: { w: buf[o + 9], x: buf[o + 10], y: buf[o + 11], z: buf[o + 12] },
    angularVelocity: { x: buf[o + 13], y: buf[o + 14], z: buf[o + 15] },
    wheelLeftRad: buf[o + 16],
    wheelRightRad: buf[o + 17],
    wheelLeftOmega: buf[o + 18],
    wheelRightOmega: buf[o + 19],
    actualSlipRatio: buf[o + 20],
    localMagneticDisturbance: { x: buf[o + 21], y: buf[o + 22], z: buf[o + 23] },
    isColliding: buf[o + 24] > 0.5,
    groundContactCount: buf[o + 25],
    distanceTravelled: buf[o + 26],
  };
}

function healthToCode(h: NumericalHealth): number {
  return h === 'nominal' ? 0 : h === 'recovered' ? 1 : 2;
}

function codeToHealth(c: number): NumericalHealth {
  return c === 0 ? 'nominal' : c === 1 ? 'recovered' : 'degraded';
}

export function writeSnapshotToBuffer(
  buf: Float64Array,
  index: number,
  snap: Omit<WorkerNavigationSnapshot, 'workerMetrics'>,
): void {
  const o = index * SNAPSHOT_STRIDE;
  const pkt = snap.latestPacket;
  const m = snap.madgwick;
  const e = snap.ekf;

  buf[o] = snap.timestamp;
  buf[o + 1] = snap.sequence;
  buf[o + 2] = pkt.dt;

  buf[o + 3] = pkt.accelerometer.x;
  buf[o + 4] = pkt.accelerometer.y;
  buf[o + 5] = pkt.accelerometer.z;
  buf[o + 6] = pkt.gyroscope.x;
  buf[o + 7] = pkt.gyroscope.y;
  buf[o + 8] = pkt.gyroscope.z;
  buf[o + 9] = pkt.magnetometer.x;
  buf[o + 10] = pkt.magnetometer.y;
  buf[o + 11] = pkt.magnetometer.z;

  buf[o + 12] = pkt.encoder.leftTicks;
  buf[o + 13] = pkt.encoder.rightTicks;
  buf[o + 14] = pkt.encoder.leftDelta;
  buf[o + 15] = pkt.encoder.rightDelta;
  buf[o + 16] = snap.encoderLeftVelocity;
  buf[o + 17] = snap.encoderRightVelocity;
  buf[o + 18] = snap.encoderLinearVelocity;

  buf[o + 19] = m.quaternion.w;
  buf[o + 20] = m.quaternion.x;
  buf[o + 21] = m.quaternion.y;
  buf[o + 22] = m.quaternion.z;
  buf[o + 23] = m.rawGyroQuaternion.w;
  buf[o + 24] = m.rawGyroQuaternion.x;
  buf[o + 25] = m.rawGyroQuaternion.y;
  buf[o + 26] = m.rawGyroQuaternion.z;
  buf[o + 27] = m.magReliable ? 1 : 0;
  buf[o + 28] = m.magDisturbanceMagnitude;

  buf[o + 29] = e.position.x;
  buf[o + 30] = e.position.y;
  buf[o + 31] = e.position.z;
  buf[o + 32] = e.velocity.x;
  buf[o + 33] = e.velocity.y;
  buf[o + 34] = e.velocity.z;
  buf[o + 35] = e.accelBias.x;
  buf[o + 36] = e.accelBias.y;
  buf[o + 37] = e.accelBias.z;

  buf[o + 38] = e.positionStd.x;
  buf[o + 39] = e.positionStd.y;
  buf[o + 40] = e.positionStd.z;
  buf[o + 41] = e.positionUncertaintyNorm;
  buf[o + 42] = e.zuptActive ? 1 : 0;
  buf[o + 43] = e.slipDetected ? 1 : 0;
  buf[o + 44] = e.innovationMahalanobis;
  buf[o + 45] = e.measurementGated ? 1 : 0;
  buf[o + 46] = healthToCode(e.numericalHealth);
  buf[o + 47] = e.recoveryCount;

  buf[o + 48] = snap.fusedTrack.travelledDistance;

  buf[o + 49] = snap.imuOnlyTrack.position.x;
  buf[o + 50] = snap.imuOnlyTrack.position.y;
  buf[o + 51] = snap.imuOnlyTrack.position.z;
  buf[o + 52] = snap.imuOnlyTrack.orientation.w;
  buf[o + 53] = snap.imuOnlyTrack.orientation.x;
  buf[o + 54] = snap.imuOnlyTrack.orientation.y;
  buf[o + 55] = snap.imuOnlyTrack.orientation.z;
  buf[o + 56] = snap.imuOnlyTrack.travelledDistance;

  buf[o + 57] = snap.wheelOnlyTrack.position.x;
  buf[o + 58] = snap.wheelOnlyTrack.position.y;
  buf[o + 59] = snap.wheelOnlyTrack.position.z;
  buf[o + 60] = snap.wheelOnlyTrack.orientation.w;
  buf[o + 61] = snap.wheelOnlyTrack.orientation.x;
  buf[o + 62] = snap.wheelOnlyTrack.orientation.y;
  buf[o + 63] = snap.wheelOnlyTrack.orientation.z;
  buf[o + 64] = snap.wheelOnlyTrack.travelledDistance;
}

export function decodeSnapshotFromBuffer(
  buf: Float64Array,
  index: number,
  calibration: CalibrationStatus,
  workerMetrics: WorkerPerformanceMetrics,
): WorkerNavigationSnapshot {
  const o = index * SNAPSHOT_STRIDE;

  const madgQ = { w: buf[o + 19], x: buf[o + 20], y: buf[o + 21], z: buf[o + 22] };
  const rawQ = { w: buf[o + 23], x: buf[o + 24], y: buf[o + 25], z: buf[o + 26] };
  const madgEuler = quatToEuler(madgQ);
  const rawEuler = quatToEuler(rawQ);

  const pos = { x: buf[o + 29], y: buf[o + 30], z: buf[o + 31] };
  const vel = { x: buf[o + 32], y: buf[o + 33], z: buf[o + 34] };

  const imuQ = { w: buf[o + 52], x: buf[o + 53], y: buf[o + 54], z: buf[o + 55] };
  const wheelQ = { w: buf[o + 60], x: buf[o + 61], y: buf[o + 62], z: buf[o + 63] };

  return {
    timestamp: buf[o],
    sequence: buf[o + 1],
    latestPacket: {
      timestamp: buf[o],
      sequence: buf[o + 1],
      dt: buf[o + 2],
      accelerometer: { x: buf[o + 3], y: buf[o + 4], z: buf[o + 5] },
      gyroscope: { x: buf[o + 6], y: buf[o + 7], z: buf[o + 8] },
      magnetometer: { x: buf[o + 9], y: buf[o + 10], z: buf[o + 11] },
      encoder: {
        leftTicks: buf[o + 12],
        rightTicks: buf[o + 13],
        leftDelta: buf[o + 14],
        rightDelta: buf[o + 15],
      },
    },
    encoderLeftVelocity: buf[o + 16],
    encoderRightVelocity: buf[o + 17],
    encoderLinearVelocity: buf[o + 18],
    madgwick: {
      quaternion: madgQ,
      euler: madgEuler,
      magReliable: buf[o + 27] > 0.5,
      magDisturbanceMagnitude: buf[o + 28],
      rawGyroQuaternion: rawQ,
      rawGyroEuler: rawEuler,
    },
    ekf: {
      position: pos,
      velocity: vel,
      accelBias: { x: buf[o + 35], y: buf[o + 36], z: buf[o + 37] },
      positionStd: { x: buf[o + 38], y: buf[o + 39], z: buf[o + 40] },
      velocityStd: { x: 0, y: 0, z: 0 },
      positionUncertaintyNorm: buf[o + 41],
      zuptActive: buf[o + 42] > 0.5,
      slipDetected: buf[o + 43] > 0.5,
      innovationMahalanobis: buf[o + 44],
      measurementGated: buf[o + 45] > 0.5,
      numericalHealth: codeToHealth(buf[o + 46]),
      recoveryCount: buf[o + 47],
    },
    fusedTrack: {
      position: pos,
      velocity: vel,
      orientation: madgQ,
      euler: madgEuler,
      travelledDistance: buf[o + 48],
    },
    imuOnlyTrack: {
      position: { x: buf[o + 49], y: buf[o + 50], z: buf[o + 51] },
      velocity: { x: 0, y: 0, z: 0 },
      orientation: imuQ,
      euler: quatToEuler(imuQ),
      travelledDistance: buf[o + 56],
    },
    wheelOnlyTrack: {
      position: { x: buf[o + 57], y: buf[o + 58], z: buf[o + 59] },
      velocity: { x: 0, y: 0, z: 0 },
      orientation: wheelQ,
      euler: quatToEuler(wheelQ),
      travelledDistance: buf[o + 64],
    },
    calibration,
    workerMetrics,
  };
}
