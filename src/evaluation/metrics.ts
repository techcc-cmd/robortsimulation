import type { EvaluationMetrics, PhysicsSample, TrackState } from '../types';
import { RAD_TO_DEG, quatAngularDistance, wrapAngleDiff } from '../algorithms/quaternion';

/**
 * Computes RMSE and trajectory comparison statistics strictly from observed samples.
 * Never clamps or biases fused estimates to look artificially better.
 */
export class NavigationMetricsTracker {
  private sampleCount = 0;
  private fusedSqSum = 0;
  private imuSqSum = 0;
  private encSqSum = 0;
  private maxFusedError = 0;

  private latest: EvaluationMetrics = this.createEmptyMetrics();

  private createEmptyMetrics(): EvaluationMetrics {
    return {
      sampleCount: 0,
      instantaneousError: 0,
      horizontalError: 0,
      rmse: 0,
      maxError: 0,
      finalDisplacementError: 0,
      headingErrorDeg: 0,
      orientationErrorDeg: 0,
      travelledDistanceError: 0,
      estimatedUncertainty: 0,
      imuOnlyError: 0,
      imuOnlyRmse: 0,
      encoderOnlyError: 0,
      encoderOnlyRmse: 0,
      fusedBeatsImu: false,
      fusedBeatsEncoder: false,
    };
  }

  public reset(): void {
    this.sampleCount = 0;
    this.fusedSqSum = 0;
    this.imuSqSum = 0;
    this.encSqSum = 0;
    this.maxFusedError = 0;
    this.latest = this.createEmptyMetrics();
  }

  public update(
    truth: PhysicsSample,
    truthEulerYaw: number,
    fused: TrackState,
    imuOnly: TrackState,
    wheelOnly: TrackState,
    estimatedUncertainty: number,
  ): EvaluationMetrics {
    const dx = fused.position.x - truth.position.x;
    const dy = fused.position.y - truth.position.y;
    const dz = fused.position.z - truth.position.z;

    const fusedErr = Math.hypot(dx, dy, dz);
    const horizErr = Math.hypot(dx, dz);

    const imuErr = Math.hypot(
      imuOnly.position.x - truth.position.x,
      imuOnly.position.y - truth.position.y,
      imuOnly.position.z - truth.position.z,
    );
    const encErr = Math.hypot(
      wheelOnly.position.x - truth.position.x,
      wheelOnly.position.y - truth.position.y,
      wheelOnly.position.z - truth.position.z,
    );

    this.sampleCount += 1;
    this.fusedSqSum += fusedErr * fusedErr;
    this.imuSqSum += imuErr * imuErr;
    this.encSqSum += encErr * encErr;
    this.maxFusedError = Math.max(this.maxFusedError, fusedErr);

    const rmse = Math.sqrt(this.fusedSqSum / this.sampleCount);
    const imuOnlyRmse = Math.sqrt(this.imuSqSum / this.sampleCount);
    const encoderOnlyRmse = Math.sqrt(this.encSqSum / this.sampleCount);

    const headingErrorDeg = Math.abs(wrapAngleDiff(fused.euler.yaw - truthEulerYaw)) * RAD_TO_DEG;
    const orientationErrorDeg =
      quatAngularDistance(fused.orientation, truth.orientation) * RAD_TO_DEG;
    const travelledDistanceError = Math.abs(fused.travelledDistance - truth.distanceTravelled);

    this.latest = {
      sampleCount: this.sampleCount,
      instantaneousError: fusedErr,
      horizontalError: horizErr,
      rmse,
      maxError: this.maxFusedError,
      finalDisplacementError: fusedErr,
      headingErrorDeg,
      orientationErrorDeg,
      travelledDistanceError,
      estimatedUncertainty,
      imuOnlyError: imuErr,
      imuOnlyRmse,
      encoderOnlyError: encErr,
      encoderOnlyRmse,
      fusedBeatsImu: rmse <= imuOnlyRmse,
      fusedBeatsEncoder: rmse <= encoderOnlyRmse,
    };

    return this.latest;
  }

  public getLatest(): EvaluationMetrics {
    return { ...this.latest };
  }
}
