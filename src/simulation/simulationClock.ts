import type { ClockMetrics } from '../types';

/**
 * Fixed-timestep physics accumulator & real-time performance telemetry clock.
 * Tracks achieved physics Hz, render FPS, average frame time, and average physics step ms
 * using bounded circular buffers with zero per-frame allocations.
 */
export class SimulationClock {
  private targetPhysicsHz: number;
  private fixedDt: number;
  private accumulator = 0;
  private simTime = 0;
  private wallElapsed = 0;
  private lastWallMs: number | null = null;
  private lastRenderMs: number | null = null;
  private physicsStepsTotal = 0;

  private physicsTimestampsMs: number[] = [];
  private renderTimestampsMs: number[] = [];
  private frameTimesMs: number[] = [];
  private physicsDurationsMs: number[] = [];

  private achievedPhysicsHz = 0;
  private achievedRenderFps = 0;
  private avgFrameTimeMs = 16.67;
  private avgPhysicsStepMs = 0;

  constructor(targetPhysicsHz = 100) {
    this.targetPhysicsHz = Math.max(20, Math.min(250, targetPhysicsHz));
    this.fixedDt = 1 / this.targetPhysicsHz;
  }

  public setTargetPhysicsHz(hz: number): void {
    this.targetPhysicsHz = Math.max(20, Math.min(250, hz));
    this.fixedDt = 1 / this.targetPhysicsHz;
  }

  public getFixedDt(): number {
    return this.fixedDt;
  }

  public getSimTime(): number {
    return this.simTime;
  }

  public reset(): void {
    this.accumulator = 0;
    this.simTime = 0;
    this.wallElapsed = 0;
    this.lastWallMs = null;
    this.lastRenderMs = null;
    this.physicsStepsTotal = 0;
    this.physicsTimestampsMs.length = 0;
    this.renderTimestampsMs.length = 0;
    this.frameTimesMs.length = 0;
    this.physicsDurationsMs.length = 0;
    this.achievedPhysicsHz = 0;
    this.achievedRenderFps = 0;
    this.avgFrameTimeMs = 16.67;
    this.avgPhysicsStepMs = 0;
  }

  public pause(): void {
    this.lastWallMs = null;
    this.accumulator = 0;
  }

  public tick(
    nowMs: number,
    maxSubStepsPerFrame: number,
    onFixedStep: (simTime: number, dt: number, sequence: number) => void,
  ): number {
    this.recordRenderFrame(nowMs);

    if (this.lastWallMs === null) {
      this.lastWallMs = nowMs;
      return 0;
    }

    const rawDeltaSec = (nowMs - this.lastWallMs) / 1000;
    this.lastWallMs = nowMs;

    const clampedDeltaSec = Math.max(0, Math.min(0.1, rawDeltaSec));
    this.wallElapsed += clampedDeltaSec;
    this.accumulator += clampedDeltaSec;

    let steps = 0;
    while (this.accumulator >= this.fixedDt && steps < maxSubStepsPerFrame) {
      this.accumulator -= this.fixedDt;
      this.simTime += this.fixedDt;
      this.physicsStepsTotal += 1;
      steps += 1;

      const t0 = performance.now();
      onFixedStep(this.simTime, this.fixedDt, this.physicsStepsTotal);
      const t1 = performance.now();

      this.physicsTimestampsMs.push(nowMs);
      this.physicsDurationsMs.push(Math.max(0, t1 - t0));
      if (this.physicsDurationsMs.length > 100) {
        this.physicsDurationsMs.shift();
      }
    }

    if (steps >= maxSubStepsPerFrame && this.accumulator > this.fixedDt * 2) {
      this.accumulator = 0;
    }

    this.pruneWindow(nowMs);
    return this.fixedDt > 0 ? Math.min(1, this.accumulator / this.fixedDt) : 0;
  }

  public recordRenderOnly(nowMs: number): void {
    this.recordRenderFrame(nowMs);
    this.pruneWindow(nowMs);
  }

  private recordRenderFrame(nowMs: number): void {
    this.renderTimestampsMs.push(nowMs);
    if (this.lastRenderMs !== null) {
      const dtMs = nowMs - this.lastRenderMs;
      if (dtMs > 0 && dtMs < 500) {
        this.frameTimesMs.push(dtMs);
        if (this.frameTimesMs.length > 60) {
          this.frameTimesMs.shift();
        }
      }
    }
    this.lastRenderMs = nowMs;
  }

  private pruneWindow(nowMs: number): void {
    const cutoff = nowMs - 1000;
    while (this.physicsTimestampsMs.length > 0 && this.physicsTimestampsMs[0] < cutoff) {
      this.physicsTimestampsMs.shift();
    }
    while (this.renderTimestampsMs.length > 0 && this.renderTimestampsMs[0] < cutoff) {
      this.renderTimestampsMs.shift();
    }
    this.achievedPhysicsHz = this.physicsTimestampsMs.length;
    this.achievedRenderFps = this.renderTimestampsMs.length;

    if (this.frameTimesMs.length > 0) {
      let sum = 0;
      for (let i = 0; i < this.frameTimesMs.length; i++) sum += this.frameTimesMs[i];
      this.avgFrameTimeMs = sum / this.frameTimesMs.length;
    }
    if (this.physicsDurationsMs.length > 0) {
      let sum = 0;
      for (let i = 0; i < this.physicsDurationsMs.length; i++) sum += this.physicsDurationsMs[i];
      this.avgPhysicsStepMs = sum / this.physicsDurationsMs.length;
    }
  }

  public getMetrics(): ClockMetrics {
    return {
      simTime: this.simTime,
      wallElapsed: this.wallElapsed,
      achievedPhysicsHz: this.achievedPhysicsHz,
      achievedRenderFps: this.achievedRenderFps,
      avgFrameTimeMs: this.avgFrameTimeMs,
      avgPhysicsStepMs: this.avgPhysicsStepMs,
      slowdownRatio:
        this.targetPhysicsHz > 0 ? this.achievedPhysicsHz / this.targetPhysicsHz : 1,
      physicsStepsTotal: this.physicsStepsTotal,
    };
  }
}
