import type { Quat, Vec3 } from '../types';
import { GRAVITY_WORLD } from '../algorithms/extendedKalmanFilter';
import { quatInvRotateVec } from '../algorithms/quaternion';
import { SeededRandom } from '../utils/seededRandom';

export interface AccelerometerParams {
  noiseStd: number;
  constantBias: Vec3;
  biasDriftStd: number;
  scaleError: number;
}

/**
 * Generates virtual 3-axis accelerometer specific force measurements in body frame (m/s^2):
 * specific_force_body = R(q)^T * (a_world - g_world)
 * where g_world = [0, -9.80665, 0]. A stationary level robot reads ~ [0, +9.80665, 0].
 */
export class VirtualAccelerometer {
  private prevVelocity: Vec3 | null = null;
  private randomWalkBias: Vec3 = { x: 0, y: 0, z: 0 };

  public reset(): void {
    this.prevVelocity = null;
    this.randomWalkBias = { x: 0, y: 0, z: 0 };
  }

  public sample(
    velocityWorld: Vec3,
    orientation: Quat,
    dt: number,
    params: AccelerometerParams,
    rng: SeededRandom,
  ): Vec3 {
    let aWorld: Vec3 = { x: 0, y: 0, z: 0 };
    if (this.prevVelocity !== null && dt > 1e-9) {
      aWorld = {
        x: (velocityWorld.x - this.prevVelocity.x) / dt,
        y: (velocityWorld.y - this.prevVelocity.y) / dt,
        z: (velocityWorld.z - this.prevVelocity.z) / dt,
      };
    }
    this.prevVelocity = { ...velocityWorld };

    const specificForceWorld: Vec3 = {
      x: aWorld.x - GRAVITY_WORLD.x,
      y: aWorld.y - GRAVITY_WORLD.y,
      z: aWorld.z - GRAVITY_WORLD.z,
    };

    const specificForceBody = quatInvRotateVec(orientation, specificForceWorld);

    if (params.biasDriftStd > 0 && dt > 0) {
      const rwStep = params.biasDriftStd * Math.sqrt(dt);
      this.randomWalkBias.x += rng.nextGaussian(0, rwStep);
      this.randomWalkBias.y += rng.nextGaussian(0, rwStep);
      this.randomWalkBias.z += rng.nextGaussian(0, rwStep);
    }

    const scale = 1 + params.scaleError;
    return {
      x:
        specificForceBody.x * scale +
        params.constantBias.x +
        this.randomWalkBias.x +
        rng.nextGaussian(0, params.noiseStd),
      y:
        specificForceBody.y * scale +
        params.constantBias.y +
        this.randomWalkBias.y +
        rng.nextGaussian(0, params.noiseStd),
      z:
        specificForceBody.z * scale +
        params.constantBias.z +
        this.randomWalkBias.z +
        rng.nextGaussian(0, params.noiseStd),
    };
  }
}
