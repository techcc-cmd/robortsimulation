/**
 * Deterministic seeded pseudo-random number generator (Mulberry32)
 * with Box-Muller Gaussian sampling for reproducible virtual sensor noise.
 */
export class SeededRandom {
  private state: number;
  private spareGaussian: number | null = null;

  constructor(seed = 1337) {
    this.state = seed >>> 0;
  }

  public reseed(seed: number): void {
    this.state = seed >>> 0;
    this.spareGaussian = null;
  }

  /** Uniform random float in [0, 1). */
  public next(): number {
    let t = (this.state += 0x6d2b79f5);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }

  /** Standard normal random variable N(0, 1) via Box-Muller transform. */
  public nextGaussian(mean = 0, stdDev = 1): number {
    if (stdDev <= 0) return mean;
    if (this.spareGaussian !== null) {
      const val = this.spareGaussian;
      this.spareGaussian = null;
      return mean + val * stdDev;
    }

    let u1 = 0;
    let u2 = 0;
    while (u1 <= 1e-12) {
      u1 = this.next();
    }
    u2 = this.next();

    const mag = Math.sqrt(-2.0 * Math.log(u1));
    const z0 = mag * Math.cos(2.0 * Math.PI * u2);
    const z1 = mag * Math.sin(2.0 * Math.PI * u2);
    this.spareGaussian = z1;
    return mean + z0 * stdDev;
  }
}
