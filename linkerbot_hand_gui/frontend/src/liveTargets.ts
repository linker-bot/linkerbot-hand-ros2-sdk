/** One in-flight request and one replaceable, unsent target. No retries. */
export class LiveTargets<T> {
  private latest: T | undefined;
  private timer: ReturnType<typeof setTimeout> | undefined;
  private flight: Promise<void> | undefined;
  private closed = false;
  private nextAt = 0;
  constructor(private transmit: (target: T) => Promise<boolean>, private intervalMs = 40) {}
  offer(target: T) {
    if (this.closed) return;
    this.latest = target;
    this.schedule();
  }
  clear() { this.latest = undefined; clearTimeout(this.timer); this.timer = undefined; }
  close() { this.closed = true; this.clear(); }
  async drain() { this.clear(); await this.flight; }
  private schedule() {
    if (this.closed || this.flight || this.timer !== undefined || this.latest === undefined) return;
    const delay = this.nextAt - performance.now();
    if (delay > 0) {
      this.timer = setTimeout(() => { this.timer = undefined; this.schedule(); }, delay);
      return;
    }
    this.flight = Promise.resolve().then(() => {
      const target = this.latest;
      this.latest = undefined;
      return target === undefined || this.transmit(target);
    })
      .then(ok => { if (!ok) this.clear(); }, () => this.clear())
      .finally(() => {
        this.flight = undefined;
        // Completion-based spacing avoids bursts when network latency varies.
        this.nextAt = performance.now() + this.intervalMs;
        this.schedule();
      });
  }
}
