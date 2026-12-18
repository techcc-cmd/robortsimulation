import { SeededRandom } from '../utils/seededRandom';

export interface EncoderOutput {
  leftTicks: number;
  rightTicks: number;
  leftDelta: number;
  rightDelta: number;
}

/**
 * Virtual quadrature wheel encoder generating quantized signed tick counts
 * directly from actual simulated wheel angular rotation (radians).
 */
export class VirtualWheelEncoders {
  private prevLeftRad: number | null = null;
  private prevRightRad: number | null = null;
  private leftContinuousTicks = 0;
  private rightContinuousTicks = 0;
  private leftTicks = 0;
  private rightTicks = 0;

  public reset(): void {
    this.prevLeftRad = null;
    this.prevRightRad = null;
    this.leftContinuousTicks = 0;
    this.rightContinuousTicks = 0;
    this.leftTicks = 0;
    this.rightTicks = 0;
  }

  public sample(
    wheelLeftRad: number,
    wheelRightRad: number,
    encoderCpr: number,
    noiseStdTicks: number,
    rng: SeededRandom,
  ): EncoderOutput {
    if (this.prevLeftRad === null || this.prevRightRad === null) {
      this.prevLeftRad = wheelLeftRad;
      this.prevRightRad = wheelRightRad;
      return { leftTicks: 0, rightTicks: 0, leftDelta: 0, rightDelta: 0 };
    }

    const dLeftRad = wheelLeftRad - this.prevLeftRad;
    const dRightRad = wheelRightRad - this.prevRightRad;
    this.prevLeftRad = wheelLeftRad;
    this.prevRightRad = wheelRightRad;

    const ticksPerRad = encoderCpr / (2 * Math.PI);
    const idealDeltaLeft = dLeftRad * ticksPerRad;
    const idealDeltaRight = dRightRad * ticksPerRad;

    // Only inject encoder measurement noise when wheel rotation is non-zero
    // so stationary ZUPT conditions are realistic for optical quadrature encoders.
    const leftMoving = Math.abs(dLeftRad) > 1e-6;
    const rightMoving = Math.abs(dRightRad) > 1e-6;

    const leftNoise = leftMoving && noiseStdTicks > 0 ? rng.nextGaussian(0, noiseStdTicks) : 0;
    const rightNoise = rightMoving && noiseStdTicks > 0 ? rng.nextGaussian(0, noiseStdTicks) : 0;

    this.leftContinuousTicks += idealDeltaLeft + leftNoise;
    this.rightContinuousTicks += idealDeltaRight + rightNoise;

    const nextLeftTicks = Math.round(this.leftContinuousTicks);
    const nextRightTicks = Math.round(this.rightContinuousTicks);

    const leftDelta = nextLeftTicks - this.leftTicks;
    const rightDelta = nextRightTicks - this.rightTicks;

    this.leftTicks = nextLeftTicks;
    this.rightTicks = nextRightTicks;

    return {
      leftTicks: this.leftTicks,
      rightTicks: this.rightTicks,
      leftDelta,
      rightDelta,
    };
  }
}
