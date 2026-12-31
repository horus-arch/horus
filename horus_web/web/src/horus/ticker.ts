/**
 * @file ticker.ts
 * @brief A timer that keeps its pace when the page is hidden.
 *
 * A browser slows the timers of a hidden page down, first to one per second and later to one per minute. The
 * heartbeat of the page must not slow down with them: the supervisor would take the operator for lost. A timer
 * inside a worker is not slowed down, so the worker keeps the pace and tells the page when to act.
 */

/**
 * Starts a timer.
 *
 * @param period Time between two ticks [ms].
 * @param tick Called at every tick.
 * @returns The function that ends the timer.
 */
export type Ticker = (period: number, tick: () => void) => () => void;

/** The timer of the page: in a worker where there are workers, and a plain timer elsewhere (in tests). */
export const steady: Ticker = (period, tick) => {
  if (typeof Worker === 'undefined') {
    const timer = setInterval(tick, period);
    return () => clearInterval(timer);
  }
  const source = `setInterval(() => postMessage(0), ${period});`;
  const address = URL.createObjectURL(new Blob([source], { type: 'text/javascript' }));
  const worker = new Worker(address);
  worker.onmessage = tick;
  return () => {
    worker.terminate();
    URL.revokeObjectURL(address);
  };
};
