import type { Quat, Vec3 } from '../types';
import { quatInvRotateVec } from '../algorithms/quaternion';
import { SeededRandom } from '../utils/seededRandom';

export interface GyroscopeParams {
  noiseStd: number;
  constantBias: Vec3;
  biasDriftStd: number;
}

/**
 * Generates virtual 3-axis gyroscope angular velocity measurements in body frame (rad/s).
 */
export class VirtualGyroscope {
  private randomWalkBias: Vec3 = { x: 0, y: 0, z: 0 };

  public reset(): void {
    this.randomWalkBias = { x: 0, y: 0, z: 0 };
  }

  public sample(
    angularVelocityWorld: Vec3,
    orientation: Quat,
    dt: number,
    params: GyroscopeParams,
    rng: SeededRandom,
  ): Vec3 {
    const omegaBody = quatInvRotateVec(orientation, angularVelocityWorld);

    if (params.biasDriftStd > 0 && dt > 0) {
      const rwStep = params.biasDriftStd * Math.sqrt(dt);
      this.randomWalkBias.x += rng.nextGaussian(0, rwStep);
      this.randomWalkBias.y += rng.nextGaussian(0, rwStep);
      this.randomWalkBias.z += rng.nextGaussian(0, rwStep);
    }

    return {
      x:
        omegaBody.x +
        params.constantBias.x +
        this.randomWalkBias.x +
        rng.nextGaussian(0, params.noiseStd),
      y:
        omegaBody.y +
        params.constantBias.y +
        this.randomWalkBias.y +
        rng.nextGaussian(0, params.noiseStd),
      z:
        omegaBody.z +
        params.constantBias.z +
        this.randomWalkBias.z +
        rng.nextGaussian(0, params.noiseStd),
    };
  }
}
