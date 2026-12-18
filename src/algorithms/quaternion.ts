import type { EulerAngles, Quat, Vec3 } from '../types';

export const DEG_TO_RAD = Math.PI / 180;
export const RAD_TO_DEG = 180 / Math.PI;

export function clamp(val: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, val));
}

export function quatIdentity(): Quat {
  return { w: 1, x: 0, y: 0, z: 0 };
}

export function quatNorm(q: Quat): number {
  return Math.hypot(q.w, q.x, q.y, q.z);
}

export function quatNormalize(q: Quat): Quat {
  const n = quatNorm(q);
  if (!Number.isFinite(n) || n < 1e-12) {
    return quatIdentity();
  }
  const inv = 1 / n;
  return { w: q.w * inv, x: q.x * inv, y: q.y * inv, z: q.z * inv };
}

export function quatConjugate(q: Quat): Quat {
  return { w: q.w, x: -q.x, y: -q.y, z: -q.z };
}

export function quatMultiply(a: Quat, b: Quat): Quat {
  return {
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

export function quatFromAxisAngle(axis: Vec3, angleRad: number): Quat {
  const len = Math.hypot(axis.x, axis.y, axis.z);
  if (len < 1e-12 || !Number.isFinite(angleRad)) {
    return quatIdentity();
  }
  const half = 0.5 * angleRad;
  const s = Math.sin(half) / len;
  return {
    w: Math.cos(half),
    x: axis.x * s,
    y: axis.y * s,
    z: axis.z * s,
  };
}

/**
 * Integrates body-frame angular velocity omega (rad/s) over dt (s)
 * using exact exponential map for small/moderate steps.
 */
export function quatIntegrateGyro(q: Quat, omegaBody: Vec3, dt: number): Quat {
  const mag = Math.hypot(omegaBody.x, omegaBody.y, omegaBody.z);
  if (mag < 1e-12 || dt <= 0) {
    return quatNormalize(q);
  }
  const dq = quatFromAxisAngle(
    { x: omegaBody.x / mag, y: omegaBody.y / mag, z: omegaBody.z / mag },
    mag * dt,
  );
  return quatNormalize(quatMultiply(q, dq));
}

/**
 * Transforms a vector from Body frame B to World frame W: v_W = R(q) * v_B.
 */
export function quatRotateVec(q: Quat, v: Vec3): Vec3 {
  const { w, x, y, z } = q;
  const tx = 2 * (y * v.z - z * v.y);
  const ty = 2 * (z * v.x - x * v.z);
  const tz = 2 * (x * v.y - y * v.x);
  return {
    x: v.x + w * tx + (y * tz - z * ty),
    y: v.y + w * ty + (z * tx - x * tz),
    z: v.z + w * tz + (x * ty - y * tx),
  };
}

/**
 * Transforms a vector from World frame W to Body frame B: v_B = R(q)^T * v_W.
 */
export function quatInvRotateVec(q: Quat, v: Vec3): Vec3 {
  return quatRotateVec(quatConjugate(q), v);
}

/**
 * Returns 3x3 rotation matrix R(q) (row-major flat 9-element array) mapping B -> W.
 */
export function quatToRotMat3(q: Quat): number[] {
  const { w, x, y, z } = q;
  const xx = x * x;
  const yy = y * y;
  const zz = z * z;
  const xy = x * y;
  const xz = x * z;
  const yz = y * z;
  const wx = w * x;
  const wy = w * y;
  const wz = w * z;

  return [
    1 - 2 * (yy + zz),
    2 * (xy - wz),
    2 * (xz + wy),
    2 * (xy + wz),
    1 - 2 * (xx + zz),
    2 * (yz - wx),
    2 * (xz - wy),
    2 * (yz + wx),
    1 - 2 * (xx + yy),
  ];
}

/**
 * Converts Euler angles (rad) to quaternion using INSPECT-NAV Y-up convention:
 * - World/Body aligned at identity: +X Left, +Y Up, +Z Forward.
 * - Intrinsic order: Yaw (around +Y, + = turn left) -> Pitch (nose up +, i.e. -X) -> Roll (+ around +Z).
 */
export function quatFromEuler(roll: number, pitch: number, yaw: number): Quat {
  const qYaw = quatFromAxisAngle({ x: 0, y: 1, z: 0 }, yaw);
  const qPitch = quatFromAxisAngle({ x: 1, y: 0, z: 0 }, -pitch);
  const qRoll = quatFromAxisAngle({ x: 0, y: 0, z: 1 }, roll);
  return quatNormalize(quatMultiply(quatMultiply(qYaw, qPitch), qRoll));
}

/**
 * Extracts roll, pitch (nose up > 0), yaw (+Y CCW), and headingDeg [0, 360)
 * from unit quaternion q_WB.
 */
export function quatToEuler(q: Quat): EulerAngles {
  const qn = quatNormalize(q);
  const R = quatToRotMat3(qn);

  // R[1][2] = sin(pitch_nose_up)
  const sinPitch = clamp(R[5], -1, 1);
  const pitch = Math.asin(sinPitch);

  let roll: number;
  let yaw: number;

  if (Math.abs(sinPitch) < 0.9999) {
    roll = Math.atan2(R[3], R[4]);
    yaw = Math.atan2(R[2], R[8]);
  } else {
    // Gimbal lock fallback
    roll = 0;
    yaw = Math.atan2(-R[6], R[0]);
  }

  const yawDeg = yaw * RAD_TO_DEG;
  const headingDeg = ((yawDeg % 360) + 360) % 360;

  return { roll, pitch, yaw, headingDeg };
}

/**
 * Shortest geodesic angular distance between two quaternions in radians [0, PI].
 */
export function quatAngularDistance(a: Quat, b: Quat): number {
  const na = quatNormalize(a);
  const nb = quatNormalize(b);
  const dot = clamp(Math.abs(na.w * nb.w + na.x * nb.x + na.y * nb.y + na.z * nb.z), 0, 1);
  return 2 * Math.acos(dot);
}

/**
 * Wraps an angle difference (a - b) into [-PI, PI].
 */
export function wrapAngleDiff(angleRad: number): number {
  let a = (angleRad + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  return a - Math.PI;
}

export function quatIsFinite(q: Quat): boolean {
  return (
    Number.isFinite(q.w) &&
    Number.isFinite(q.x) &&
    Number.isFinite(q.y) &&
    Number.isFinite(q.z)
  );
}
