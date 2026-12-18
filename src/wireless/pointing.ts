import type { PointingConfig, PointingState, SimulatedCommStats, Vec3 } from '../types';
import { DEG_TO_RAD, RAD_TO_DEG, clamp, wrapAngleDiff } from '../algorithms/quaternion';

export const DEFAULT_POINTING_CONFIG: PointingConfig = {
  stationPosition: { x: -0.95, y: 0.42, z: -0.65 },
  servoMaxSpeedDegPerSec: 60,
  azimuthMinDeg: -135,
  azimuthMaxDeg: 135,
  elevationMinDeg: -35,
  elevationMaxDeg: 65,
  referenceDirectionLabel: 'Azimuth 0 deg = +Z (pipeline entry axis), +Az = +X (Left), +El = +Y (Up)',
};

/**
 * Pure geometric Y-up azimuth and elevation calculation from station to target:
 * dx = targetX - stationX
 * dy = targetY - stationY
 * dz = targetZ - stationZ
 * horizontalDistance = sqrt(dx^2 + dz^2)
 * azimuth = atan2(dx, dz)
 * elevation = atan2(dy, horizontalDistance)
 */
export function computeTargetAngles(
  stationPos: Vec3,
  targetPos: Vec3,
): { azimuthRad: number; elevationRad: number; rangeMeters: number; valid: boolean } {
  const dx = targetPos.x - stationPos.x;
  const dy = targetPos.y - stationPos.y;
  const dz = targetPos.z - stationPos.z;
  const horizontalDistance = Math.hypot(dx, dz);
  const rangeMeters = Math.hypot(dx, dy, dz);

  if (!Number.isFinite(rangeMeters) || rangeMeters < 0.05) {
    return { azimuthRad: 0, elevationRad: 0, rangeMeters: 0, valid: false };
  }

  const azimuthRad = Math.atan2(dx, dz);
  const elevationRad = Math.atan2(dy, horizontalDistance);
  return { azimuthRad, elevationRad, rangeMeters, valid: true };
}

/**
 * Unit pointing direction vector in world coordinates from azimuth & elevation.
 */
export function anglesToDirection(azimuthRad: number, elevationRad: number): Vec3 {
  const ce = Math.cos(elevationRad);
  return {
    x: ce * Math.sin(azimuthRad),
    y: Math.sin(elevationRad),
    z: ce * Math.cos(azimuthRad),
  };
}

/**
 * 3D angular separation (degrees) between two (azimuth, elevation) pointing directions.
 */
export function angularSeparationDeg(
  az1: number,
  el1: number,
  az2: number,
  el2: number,
): number {
  const v1 = anglesToDirection(az1, el1);
  const v2 = anglesToDirection(az2, el2);
  const dot = clamp(v1.x * v2.x + v1.y * v2.y + v1.z * v2.z, -1, 1);
  return Math.acos(dot) * RAD_TO_DEG;
}

/**
 * Tracks base station pan-tilt antenna servo dynamics pointing at the
 * ESTIMATED robot position (never steered by ground truth).
 * Ground truth target angles are computed solely for post-hoc pointing error evaluation.
 */
export class WirelessPointingSystem {
  private config: PointingConfig;
  private actualAzimuthRad = 0;
  private actualElevationRad = 0;

  constructor(config: Partial<PointingConfig> = {}) {
    this.config = { ...DEFAULT_POINTING_CONFIG, ...config };
    this.reset();
  }

  public setConfig(config: Partial<PointingConfig>): void {
    this.config = { ...this.config, ...config };
  }

  public getConfig(): PointingConfig {
    return { ...this.config, stationPosition: { ...this.config.stationPosition } };
  }

  public reset(): void {
    const initial = computeTargetAngles(this.config.stationPosition, { x: 0, y: 0.1, z: 0 });
    this.actualAzimuthRad = initial.valid ? initial.azimuthRad : 0;
    this.actualElevationRad = initial.valid ? initial.elevationRad : 0;
  }

  public update(
    estimatedRobotPos: Vec3,
    trueRobotPos: Vec3,
    dt: number,
    commStats: SimulatedCommStats,
  ): PointingState {
    const est = computeTargetAngles(this.config.stationPosition, estimatedRobotPos);
    const truth = computeTargetAngles(this.config.stationPosition, trueRobotPos);

    // Clamp commanded target angles to mechanical gimbal limits
    const cmdAz = clamp(
      est.azimuthRad,
      this.config.azimuthMinDeg * DEG_TO_RAD,
      this.config.azimuthMaxDeg * DEG_TO_RAD,
    );
    const cmdEl = clamp(
      est.elevationRad,
      this.config.elevationMinDeg * DEG_TO_RAD,
      this.config.elevationMaxDeg * DEG_TO_RAD,
    );

    // Slew servo toward estimated target
    const maxStep = Math.max(0.001, this.config.servoMaxSpeedDegPerSec * DEG_TO_RAD * Math.max(0, dt));
    if (est.valid && dt > 0) {
      const azDiff = wrapAngleDiff(cmdAz - this.actualAzimuthRad);
      const elDiff = cmdEl - this.actualElevationRad;
      this.actualAzimuthRad += clamp(azDiff, -maxStep, maxStep);
      this.actualElevationRad += clamp(elDiff, -maxStep, maxStep);
    }

    const pointingErrorDeg =
      truth.valid && est.valid
        ? angularSeparationDeg(
            this.actualAzimuthRad,
            this.actualElevationRad,
            truth.azimuthRad,
            truth.elevationRad,
          )
        : 0;

    const servoLagDeg = est.valid
      ? angularSeparationDeg(this.actualAzimuthRad, this.actualElevationRad, cmdAz, cmdEl)
      : 0;

    return {
      stationPosition: { ...this.config.stationPosition },
      estimatedTargetPosition: { ...estimatedRobotPos },
      trueTargetPosition: { ...trueRobotPos },
      estimatedAzimuthRad: est.azimuthRad,
      estimatedElevationRad: est.elevationRad,
      actualAntennaAzimuthRad: this.actualAzimuthRad,
      actualAntennaElevationRad: this.actualElevationRad,
      trueAzimuthRad: truth.azimuthRad,
      trueElevationRad: truth.elevationRad,
      pointingErrorDeg,
      servoLagDeg,
      rangeMeters: est.rangeMeters,
      targetValid: est.valid,
      commStats,
    };
  }
}
