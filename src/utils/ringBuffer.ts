/**
 * Bounded fixed-capacity ring buffer to store time-series telemetry
 * without unbounded memory growth or O(N) array shifts.
 */
export class RingBuffer<T> {
  private buffer: (T | undefined)[];
  private head = 0;
  private count = 0;
  public readonly capacity: number;

  constructor(capacity: number) {
    if (capacity < 1) {
      throw new Error('RingBuffer capacity must be >= 1');
    }
    this.capacity = Math.floor(capacity);
    this.buffer = new Array<T | undefined>(this.capacity);
  }

  public push(item: T): void {
    this.buffer[this.head] = item;
    this.head = (this.head + 1) % this.capacity;
    if (this.count < this.capacity) {
      this.count++;
    }
  }

  public clear(): void {
    this.buffer.fill(undefined);
    this.head = 0;
    this.count = 0;
  }

  public get length(): number {
    return this.count;
  }

  public latest(): T | undefined {
    if (this.count === 0) return undefined;
    const idx = (this.head - 1 + this.capacity) % this.capacity;
    return this.buffer[idx];
  }

  public toArray(): T[] {
    const out = new Array<T>(this.count);
    const start = (this.head - this.count + this.capacity) % this.capacity;
    for (let i = 0; i < this.count; i++) {
      out[i] = this.buffer[(start + i) % this.capacity] as T;
    }
    return out;
  }

  /**
   * Returns elements matching a predicate (e.g., timestamp >= minTime),
   * optionally decimated to at most `maxPoints` while preserving the latest point.
   */
  public getDecimatedSlice(predicate: (item: T) => boolean, maxPoints: number): T[] {
    if (this.count === 0 || maxPoints <= 0) return [];
    const start = (this.head - this.count + this.capacity) % this.capacity;
    const matching: T[] = [];
    for (let i = 0; i < this.count; i++) {
      const item = this.buffer[(start + i) % this.capacity] as T;
      if (predicate(item)) {
        matching.push(item);
      }
    }
    if (matching.length <= maxPoints) return matching;

    const result: T[] = [];
    const step = (matching.length - 1) / (maxPoints - 1);
    for (let i = 0; i < maxPoints - 1; i++) {
      result.push(matching[Math.floor(i * step)]);
    }
    result.push(matching[matching.length - 1]);
    return result;
  }
}
