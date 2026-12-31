/**
 * @file sensors.ts
 * @brief The sensors of the setup: how each one is, and the services of its driver that the operator can call.
 *
 * The page knows no sensor. The session says which drivers the setup has, and which of their services the setup makes
 * a button (`horus_msgs/Sensor`). A button calls a `std_srvs/Trigger`, and shows what the driver answers. So a new
 * sensor, or another button, needs no change here.
 */

import { reactive } from 'vue';
import { WORK_TIMEOUT, type Bridge } from '../ros/bridge';
import type { ManagedNode, Sensor, SensorButton, Source } from './system';

/** The only type of service that a button can call: do it now, and say how it went. */
const TRIGGER = 'std_srvs/srv/Trigger';

/** How the last button of a sensor ended. */
export interface Pressed {
  button: string;
  ok: boolean;
  text: string /**< what the driver said, or why it was not done */;
  service: string;
  time: number /**< when it ended, on the clock of this page [ms since 1970] */;
}

/** What the page shows of the buttons. */
export interface SensorsState {
  running: Record<string, string> /**< by node: the button whose answer is awaited */;
  outcome: Record<string, Pressed> /**< by node: how the last one ended */;
}

/**
 * Say why a button cannot be pressed: its driver does not offer the service, or offers another one of that name.
 *
 * @param button The button.
 * @param services The type of every service that exists now, by its name.
 * @returns The reason, empty when it can be pressed.
 */
export function unavailable(button: SensorButton, services: Record<string, string>): string {
  const type = services[button.service];
  if (type === undefined) {
    return `the driver has no service ${button.service}`;
  }
  return type === TRIGGER ? '' : `${button.service} is a ${type}, and a button needs ${TRIGGER}`;
}

/**
 * Say how a sensor is, in the words that are known: its state while it is stopped, else what it reports itself.
 *
 * @param sensor The sensor.
 * @param sources What reports on `/diagnostics`.
 * @param nodes The nodes of the lifecycle manager, with their states.
 * @returns The level, `off` when nothing says that it works, and the words.
 */
export function howIs(sensor: Sensor, sources: Source[], nodes: ManagedNode[]): { level: string; says: string } {
  const state = nodes.find(({ name }) => name === sensor.node)?.state;
  if (state !== undefined && state !== 'active') {
    return { level: state === 'no answer' ? 'error' : 'off', says: state };
  }
  const report = sources.find(({ name }) => name === sensor.node);
  if (report) {
    return { level: report.level, says: report.message };
  }
  return { level: 'off', says: sensor.lifecycle ? (state ?? '') : 'HORUS only starts it, and it does not report' };
}

/** The buttons of every sensor. */
export class Sensors {
  /** What the page shows. */
  readonly state: SensorsState = reactive({ running: {}, outcome: {} });

  /** @param bridge The connection to ROS, which `System` keeps. */
  constructor(private readonly bridge: Bridge) {}

  /**
   * Follow the services of the drivers. The program of a driver whose service goes away has ended, and when it starts
   * again it may not know what it did before: its old answer is forgotten. ROS notices a program that was killed only
   * after some seconds, and by then it may be back: such an answer stays, with its time.
   */
  start(): void {
    this.bridge.look(() => {
      const offered = this.bridge.offered();
      for (const [node, { service }] of Object.entries(this.state.outcome)) {
        if (!(service in offered)) {
          delete this.state.outcome[node];
        }
      }
    });
  }

  /**
   * Press a button of a sensor, and keep what the driver answers. A second one waits until the first has ended.
   *
   * @param node The sensor.
   * @param button The button.
   * @returns Whether the driver did it.
   */
  async press(node: string, button: SensorButton): Promise<boolean> {
    const { running, outcome } = this.state;
    if (running[node] !== undefined) {
      return false;
    }
    running[node] = button.name;
    delete outcome[node];
    const end = (ok: boolean, text: string): boolean => {
      outcome[node] = { button: button.name, ok, text, service: button.service, time: Date.now() };
      return ok;
    };
    try {
      const { success, message } = await this.bridge.call<{ success: boolean; message: string }>(
        button.service,
        {},
        WORK_TIMEOUT,
      );
      return end(success, message || (success ? '' : 'the driver does not say why'));
    } catch (error) {
      return end(false, (error as Error).message);
    } finally {
      delete running[node];
    }
  }

  /** Forget how the buttons ended: another setup starts. */
  forget(): void {
    this.state.outcome = {};
  }
}
