import type { Quat, Vec3 } from '../types';
import { quatInvRotateVec } from '../algorithms/quaternion';
import { SeededRandom } from '../utils/seededRandom';

export interface MagnetometerParams {
  earthFieldWorld: Vec3; // uT
  noiseStd: number; // uT
  hardIronBias: Vec3; // uT
  softIronScale: Vec3; // around [1, 1, 1]
  interferenceStrength: number; // uT
}

/**
 * Generates virtual 3-axis magnetometer measurements in body frame (microtesla).
 */
export class VirtualMagnetometer {
  public sample(
    orientation: Quat,
    localDisturbanceWorld: Vec3,
    timestamp: number,
    params: MagnetometerParams,
    rng: SeededRandom,
  ): Vec3 {
    // Include optional injected electromagnetic interference (e.g. nearby pump/rebar)
    let injectedWorld: Vec3 = { x: 0, y: 0, z: 0 };
    if (params.interferenceStrength > 0) {
      const phase = timestamp * 1.4;
      injectedWorld = {
        x: params.interferenceStrength * Math.cos(phase),
        y: params.interferenceStrength * 0.45 * Math.sin(phase * 0.7),
        z: params.interferenceStrength * 0.75 * Math.sin(phase * 1.1),
      };
    }

    const totalFieldWorld: Vec3 = {
      x: params.earthFieldWorld.x + localDisturbanceWorld.x + injectedWorld.x,
      y: params.earthFieldWorld.y + localDisturbanceWorld.y + injectedWorld.y,
      z: params.earthFieldWorld.z + localDisturbanceWorld.z + injectedWorld.z,
    };

    const fieldBody = quatInvRotateVec(orientation, totalFieldWorld);

    return {
      x:
        fieldBody.x * params.softIronScale.x +
        params.hardIronBias.x +
        rng.nextGaussian(0, params.noiseStd),
      y:
        fieldBody.y * params.softIronScale.y +
        params.hardIronBias.y +
        rng.nextGaussian(0, params.noiseStd),
      z:
        fieldBody.z * params.softIronScale.z +
        params.hardIronBias.z +
        rng.nextGaussian(0, params.noiseStd),
    };
  }
}

/**
 * Standalone magnetometer disturbance check against expected Earth magnetic field magnitude.
 */
export function assessMagnetometerReliability(
  magBody: Vec3,
  expectedEarthField: Vec3,
  normRelTolerance = 0.25,
): { reliable: boolean; measuredNorm: number; expectedNorm: number; relativeDeviation: number } {
  const measuredNorm = Math.hypot(magBody.x, magBody.y, magBody.z);
  const expectedNorm = Math.hypot(
    expectedEarthField.x,
    expectedEarthField.y,
    expectedEarthField.z,
  );
  if (expectedNorm < 1e-6 || !Number.isFinite(measuredNorm)) {
    return { reliable: false, measuredNorm: 0, expectedNorm, relativeDeviation: 1 };
  }
  const relativeDeviation = Math.abs(measuredNorm - expectedNorm) / expectedNorm;
  return {
    reliable: measuredNorm > 1e-6 && relativeDeviation <= normRelTolerance,
    measuredNorm,
    expectedNorm,
    relativeDeviation,
  };
}
