import type { DriveCommand, Quat, Vec3 } from '../types';
import { clamp, quatRotateVec } from '../algorithms/quaternion';

export interface KeyboardInputState {
  forward: boolean;
  backward: boolean;
  left: boolean;
  right: boolean;
  emergencyStop: boolean;
}

export function driveCommandFromKeyboard(
  keys: KeyboardInputState,
  maxSpeed: number,
): DriveCommand {
  if (keys.emergencyStop) {
    return { throttle: 0, steer: 0, maxSpeed, emergencyStop: true };
  }
  const throttle = (keys.forward ? 1 : 0) - (keys.backward ? 1 : 0);
  const steer = (keys.left ? 1 : 0) - (keys.right ? 1 : 0);
  return {
    throttle,
    steer,
    maxSpeed,
    emergencyStop: false,
  };
}

/**
 * Pure pursuit / heading waypoint controller that generates physical differential
 * throttle and steering commands without teleportation.
 */
export function computeWaypointDriveCommand(
  robotPos: Vec3,
  robotQuat: Quat,
  waypoints: Vec3[],
  currentWaypointIdx: number,
  targetSpeed: number,
): { command: DriveCommand; nextWaypointIdx: number; reachedEnd: boolean } {
  if (waypoints.length === 0 || currentWaypointIdx >= waypoints.length) {
    return {
      command: { throttle: 0, steer: 0, maxSpeed: targetSpeed, emergencyStop: false },
      nextWaypointIdx: waypoints.length,
      reachedEnd: true,
    };
  }

  let idx = currentWaypointIdx;
  while (idx < waypoints.length - 1) {
    const wp = waypoints[idx];
    const distHoriz = Math.hypot(wp.x - robotPos.x, wp.z - robotPos.z);
    if (distHoriz < 0.75) {
      idx++;
    } else {
      break;
    }
  }

  const target = waypoints[idx];
  const dx = target.x - robotPos.x;
  const dz = target.z - robotPos.z;
  const distHoriz = Math.hypot(dx, dz);

  if (idx === waypoints.length - 1 && distHoriz < 0.45) {
    return {
      command: { throttle: 0, steer: 0, maxSpeed: targetSpeed, emergencyStop: false },
      nextWaypointIdx: waypoints.length,
      reachedEnd: true,
    };
  }

  const fwdWorld = quatRotateVec(robotQuat, { x: 0, y: 0, z: 1 });
  const leftWorld = quatRotateVec(robotQuat, { x: 1, y: 0, z: 0 });

  const dotFwd = dx * fwdWorld.x + dz * fwdWorld.z;
  const dotLeft = dx * leftWorld.x + dz * leftWorld.z;

  const headingErr = Math.atan2(dotLeft, dotFwd);
  const steer = clamp(headingErr * 1.9, -1, 1);

  // Slow down smoothly during sharp turns and approach
  const turnFactor = clamp(1 - Math.abs(headingErr) * 0.45, 0.35, 1);
  const approachFactor = idx === waypoints.length - 1 ? clamp(distHoriz / 1.0, 0.3, 1) : 1;
  const throttle = clamp(turnFactor * approachFactor, 0.25, 1);

  return {
    command: {
      throttle,
      steer,
      maxSpeed: targetSpeed,
      emergencyStop: false,
    },
    nextWaypointIdx: idx,
    reachedEnd: false,
  };
}
