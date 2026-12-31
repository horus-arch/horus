/**
 * @file inputs.ts
 * @brief The inputs of the behavior that runs on each device, for the sliders of the screen Run, and the values
 * that the operator sets for them.
 *
 * A behavior can take values while it runs, such as the targets of a movement by hand. The generator server of a
 * device says which on `generator_server/inputs`, and sets them with `generator_server/set_inputs`. The page knows
 * nothing of the behavior: an input that is the position of a joint gets a slider with the range of the joint in
 * the description of the device; any other input, such as a stimulation channel, gets one with the range that the
 * safety controller of the device gives that command. One without a range, such as how many steps a walk takes, gets
 * a box for its number. The limits of the subject in the safety controller, the least
 * and the most that the subject takes, make either range smaller. Every value passes through the safety controller.
 *
 * The targets come from the generator server, so a second page, on a tablet, shows the same.
 */

import { reactive } from 'vue';
import { Bridge } from '../ros/bridge';
import { numberOf } from './numbers';
import { jointsOf } from './urdf';
import type { Joint } from './urdf';

/** Time between two updates of the values that the page shows [ms]. The device reports much faster. */
const SHOW = 100;
/** A movement lasts at least this long, however short the way [s]. */
const SHORTEST = 0.5;
/** Parts of the largest velocity of a joint that the operator can choose, and the one chosen at first. */
export const SPEEDS = [0.05, 0.1, 0.25] as const;
export const SPEED = 0.1;
/** Velocity of a joint whose description gives none [rad/s] or [m/s]. */
const UNKNOWN_VELOCITY = 0.5;
/** Time in which a value that is no position is reached [s]. */
const HOLD_TIME = 1.0;

/** A joint whose position is an input, as the page shows it. */
export interface Slider extends Joint {
  position: number | null /**< where it is [rad] or [m]; null until the device says so */;
  target: number | null /**< where it goes; null until it is set */;
}

/** An input that is not the position of a joint, as the page shows it: a stimulation channel, a torque, a gain. */
export interface Control {
  command: string /**< as the safety controller names it: `<name>/<interface>` */;
  lower: number /**< lowest value, in the unit of the command */;
  upper: number /**< highest value */;
  value: number | null /**< what the device reports for it; null when it reports nothing */;
  held: number | null /**< the value that it is set to; null until it is set */;
}

/** An input for which nobody gives a range: the generator server says whether it takes a number. */
export interface Plain {
  name: string;
  held: number | null /**< the value that it is set to; null until it is set */;
}

/** A device, with the inputs of the behavior that runs on it. */
export interface Device {
  name: string;
  behavior: string /**< the behavior that runs on it and takes inputs; empty when none does */;
  controls: Control[] /**< its inputs that are no position of a joint, with a range in the safety controller */;
  joints: Slider[] /**< the joints whose position is an input, in the order of the description */;
  plain: Plain[] /**< its other inputs: no joint with a range, and no range in the safety controller */;
  problem: string /**< why the last value was refused, empty if it was not */;
}

/** What the page shows. */
export interface InputsState {
  devices: Device[] /**< sorted by name */;
}

/** The fields of `horus_msgs/BehaviorInputs`. */
interface Message {
  behavior: string;
  inputs: string[];
  targets: number[];
}

/** One value of the answer of `rcl_interfaces/GetParameters`, as far as the page reads it. */
interface Value {
  double_value?: number;
  double_array_value?: ArrayLike<number>;
}

/** What is kept for one device and not shown. */
interface Known {
  ends: (() => void)[] /**< ends what follows the device */;
  description: Joint[] /**< the joints with a range */;
  given: Message /**< the inputs, as the generator server said them last */;
  /** By command: of the safety controller with the limits of the subject, of a joint only those; null: none. */
  ranges: Map<string, [number, number] | null>;
  values: Map<string, number> /**< the last value that the device reports, by `<name>/<interface>` */;
  unfollow?: () => void /**< ends the topic that says where the device is, while the sliders are open */;
}

/**
 * Give how many decimals show a value of a range well: about a hundredth of the range.
 *
 * @param lower The lowest value.
 * @param upper The highest value.
 * @returns 0 to 9 decimals. A range of 0 to 0.0003 gets 6, one of -100 to 100 gets 0.
 */
export function places(lower: number, upper: number): number {
  const range = Math.abs(upper - lower);
  if (!(range > 0) || !Number.isFinite(range)) {
    return 3;
  }
  return Math.min(Math.max(Math.ceil(-Math.log10(range / 100)), 0), 9);
}

/**
 * Give a position of a joint in the unit that the operator reads: degrees, or millimeters for a joint that
 * slides.
 *
 * @param joint The joint.
 * @param value The position [rad] or [m].
 * @returns The same in degrees or millimeters.
 */
export function shown(joint: Pick<Joint, 'kind'>, value: number): number {
  return joint.kind === 'revolute' ? (value * 180) / Math.PI : value * 1000;
}

/**
 * Read a position that the operator typed, in degrees, or millimeters for a joint that slides.
 *
 * @param joint The joint.
 * @param text What was typed. A comma counts as the decimal point.
 * @returns The position [rad] or [m], or null when the text is not a number.
 */
export function typed(joint: Pick<Joint, 'kind'>, text: string): number | null {
  const value = numberOf(text);
  if (!Number.isFinite(value)) {
    return null;
  }
  return joint.kind === 'revolute' ? (value * Math.PI) / 180 : value / 1000;
}

/**
 * Give the time of a movement.
 *
 * @param joint The joint.
 * @param from Where it is [rad] or [m].
 * @param to Where it goes.
 * @param speed Part of its largest velocity, 0 to 1.
 * @returns The time [s]: the way at that velocity, and never less than half a second.
 */
export function duration(joint: Joint, from: number, to: number, speed: number): number {
  const velocity = (joint.velocity > 0 ? joint.velocity : UNKNOWN_VELOCITY) * Math.min(Math.max(speed, 0.01), 1);
  return Math.max(Math.abs(to - from) / velocity, SHORTEST);
}

/** Follows the inputs of the behaviors that run, and sets them on request. */
export class Inputs {
  /** What the page shows. */
  readonly state: InputsState = reactive({ devices: [] });

  private readonly known = new Map<string, Known>();
  private readonly ends: (() => void)[] = [];
  /** Begins to follow the values of a device; set while the sliders are open. */
  private opened?: (name: string) => void;

  /**
   * @param bridge The connection to ROS. Somebody else connects it.
   */
  constructor(private readonly bridge: Bridge) {}

  /** Follow which devices there are. */
  start(): void {
    this.ends.push(this.bridge.look(() => this.find()));
    this.find();
  }

  /** Stop following. */
  end(): void {
    this.ends.forEach((end) => end());
    [...this.known.keys()].forEach((name) => this.lose(name));
  }

  /** Compare the devices that the page knows with the topics that exist now. */
  find(): void {
    const names = new Set<string>();
    for (const topic of this.bridge.topics()) {
      const name = /^\/devices\/([^/]+)\/robot_description$/.exec(topic.name)?.[1];
      if (name) {
        names.add(name);
      }
    }
    [...this.known.keys()].filter((name) => !names.has(name)).forEach((name) => this.lose(name));
    [...names].filter((name) => !this.known.has(name)).forEach((name) => this.add(name));
    this.known.forEach((_, name) => void this.learn(name));
  }

  /**
   * Show what the device reports, until the returned function is called. The sliders ask for it while they are
   * shown: a device reports hundreds of times per second, and nobody else needs that.
   *
   * @returns Ends it.
   */
  open(): () => void {
    const ends: (() => void)[] = [];
    const follow = (name: string) => {
      const known = this.known.get(name);
      if (!known) {
        return;
      }
      known.unfollow?.();
      /* every value by its name, the positions of the joints too */
      const end = this.bridge.subscribe<{
        joint_names: string[];
        interface_values: { interface_names: string[]; values: number[] }[];
      }>(`/devices/${name}/dynamic_joint_states`, (message) =>
        message.joint_names.forEach((part, i) =>
          message.interface_values[i]?.interface_names.forEach((kind, j) =>
            known.values.set(`${part}/${kind}`, message.interface_values[i].values[j]),
          ),
        ),
      );
      known.unfollow = () => {
        end();
        known.unfollow = undefined;
      };
      ends.push(() => known.unfollow?.());
      known.ends.push(() => known.unfollow?.());
    };
    this.known.forEach((_, name) => follow(name));
    this.opened = follow;
    const timer = setInterval(() => this.show(), SHOW);
    return () => {
      this.opened = undefined;
      clearInterval(timer);
      ends.forEach((end) => end());
      this.state.devices.forEach((device) => {
        device.joints.forEach((joint) => (joint.position = null));
        device.controls.forEach((control) => (control.value = null));
      });
      this.known.forEach((known) => known.values.clear());
    };
  }

  /** Put the last values into what the page shows. */
  show(): void {
    for (const device of this.state.devices) {
      const known = this.known.get(device.name);
      for (const joint of device.joints) {
        const position = known?.values.get(`${joint.name}/position`);
        if (position !== undefined && position !== joint.position) {
          joint.position = position;
        }
      }
      for (const control of device.controls) {
        const value = known?.values.get(control.command);
        if (value !== undefined && value !== control.value) {
          control.value = value;
        }
      }
    }
  }

  /**
   * Move one joint whose position is an input.
   *
   * @param name The device.
   * @param joint The joint.
   * @param target Where it goes [rad] or [m]. It is kept inside the range of the joint.
   * @param speed Part of the largest velocity of the joint, 0 to 1.
   * @returns Whether the generator server took it. The reason of a refusal is in the `problem` of the device.
   */
  async move(name: string, joint: string, target: number, speed: number = SPEED): Promise<boolean> {
    const device = this.state.devices.find((one) => one.name === name);
    const slider = device?.joints.find((one) => one.name === joint);
    if (!device || !slider) {
      return false;
    }
    if (slider.position === null) {
      device.problem = `the device does not say where ${joint} is`;
      return false;
    }
    const to = Math.min(Math.max(target, slider.lower), slider.upper);
    return this.set(device, `${joint}/position`, to, duration(slider, slider.position, to, speed));
  }

  /**
   * Bring an input that is no position to a value, in a second.
   *
   * @param name The device.
   * @param command One of its controls, as `<name>/<interface>`.
   * @param target The value, in the unit of the command. It is kept inside the range of the control.
   * @returns Whether the generator server took it. The reason of a refusal is in the `problem` of the device.
   */
  async hold(name: string, command: string, target: number): Promise<boolean> {
    const device = this.state.devices.find((one) => one.name === name);
    const control = device?.controls.find((one) => one.command === command);
    if (!device || !control || !Number.isFinite(target)) {
      return false;
    }
    return this.set(device, command, Math.min(Math.max(target, control.lower), control.upper), HOLD_TIME);
  }

  /**
   * Set an input that has no range.
   *
   * @param name The device.
   * @param input One of its `plain` inputs.
   * @param value The number that the operator gives it.
   * @returns Whether the generator server took it. The reason of a refusal is in the `problem` of the device.
   */
  async give(name: string, input: string, value: number): Promise<boolean> {
    const device = this.state.devices.find((one) => one.name === name);
    if (!device?.plain.some((one) => one.name === input) || !Number.isFinite(value)) {
      return false;
    }
    return this.set(device, input, value, HOLD_TIME);
  }

  /**
   * Ask the generator server of a device to set one input.
   *
   * @param device The device.
   * @param input The input.
   * @param value Its value.
   * @param time Time to get there [s].
   * @returns Whether it was taken.
   */
  private async set(device: Device, input: string, value: number, time: number): Promise<boolean> {
    device.problem = '';
    try {
      const answer = await this.bridge.call<{ success: boolean; message: string }>(
        `/devices/${device.name}/generator_server/set_inputs`,
        { inputs: [input], values: [value], duration: time },
      );
      if (!answer.success) {
        device.problem = answer.message || 'the value was refused';
      }
      return answer.success;
    } catch (error) {
      device.problem = (error as Error).message;
      return false;
    }
  }

  /**
   * Begin to follow a device.
   *
   * @param name Its name.
   */
  private add(name: string): void {
    const known: Known = {
      ends: [],
      description: [],
      given: { behavior: '', inputs: [], targets: [] },
      ranges: new Map(),
      values: new Map(),
    };
    this.known.set(name, known);
    const device: Device = reactive({ name, behavior: '', controls: [], joints: [], plain: [], problem: '' });
    this.state.devices = [...this.state.devices, device].sort((a, b) => a.name.localeCompare(b.name));
    known.ends.push(
      this.bridge.subscribe<{ data: string }>(`/devices/${name}/robot_description`, (message) => {
        known.description = jointsOf(message.data);
        this.draw(name);
      }),
      this.bridge.subscribe<Message>(`/devices/${name}/generator_server/inputs`, (message) => {
        known.given = message;
        if (message.behavior === '') {
          device.problem = '';
          known.ranges.clear(); /* the limit of the subject may change before the next behavior */
        }
        this.draw(name);
        void this.learn(name);
      }),
    );
    this.opened?.(name);
  }

  /**
   * Make the sliders of a device from its inputs, its description and the ranges that are known.
   *
   * @param name The device.
   */
  private draw(name: string): void {
    const known = this.known.get(name);
    const device = this.state.devices.find((one) => one.name === name);
    if (!known || !device) {
      return;
    }
    const { behavior, inputs, targets } = known.given;
    const target = (input: string) => {
      const value = targets[inputs.indexOf(input)];
      return value === undefined || !Number.isFinite(value) ? null : value;
    };
    const joints: Slider[] = [];
    const controls: Control[] = [];
    const plain: Plain[] = [];
    for (const input of inputs) {
      const slash = input.lastIndexOf('/');
      const joint = known.description.find((one) => one.name === input.slice(0, slash));
      const range = known.ranges.get(input);
      if (input.slice(slash + 1) === 'position' && joint) {
        const before = device.joints.find((one) => one.name === joint.name);
        /* the safety controller, once it has answered, makes the range of the description smaller */
        const [least, most] = range ?? [-Infinity, Infinity];
        const lower = Math.max(joint.lower, Math.min(least, joint.upper));
        const upper = Math.min(joint.upper, Math.max(most, lower));
        joints.push({ ...joint, lower, upper, position: before?.position ?? null, target: target(input) });
      } else if (range) {
        const before = device.controls.find((one) => one.command === input);
        controls.push({
          command: input,
          lower: range[0],
          upper: range[1],
          value: before?.value ?? null,
          held: target(input),
        });
      } else {
        plain.push({ name: input, held: target(input) });
      }
    }
    /* the order of the description, as everywhere else on the page */
    joints.sort(
      (a, b) =>
        known.description.findIndex((one) => one.name === a.name) -
        known.description.findIndex((one) => one.name === b.name),
    );
    device.behavior = behavior;
    device.joints = joints;
    device.controls = controls;
    device.plain = plain;
  }

  /**
   * Ask the safety controller of a device for the range of every input, once per behavior: of an input that is no
   * position of a joint its range, and of every input the limits of the subject, which make the range smaller.
   *
   * @param name The device.
   */
  private async learn(name: string): Promise<void> {
    const known = this.known.get(name);
    if (!known) {
      return;
    }
    /* a name without an interface is no command: the safety controller does not know it */
    const asked = known.given.inputs.filter((input) => input.includes('/') && !known.ranges.has(input));
    if (asked.length === 0) {
      return;
    }
    const isJoint = (input: string) =>
      input.endsWith('/position') &&
      known.description.some((one) => one.name === input.slice(0, input.lastIndexOf('/')));
    /* The position of a joint in torque is no command of the safety controller: it has only its range and the limits of
     * the subject there. One name that does not exist would leave the whole question without an answer. */
    const settings = asked.flatMap((one) =>
      (isJoint(one) ? ['range', 'subject_min', 'subject_max'] : ['min', 'max', 'subject_min', 'subject_max']).map(
        (setting) => `${one}.${setting}`,
      ),
    );
    try {
      const answer = await this.bridge.call<{ values?: Value[] }>(
        `/devices/${name}/safety_controller/get_parameters`,
        { names: settings },
      );
      const values = answer.values ?? [];
      const valueOf = (setting: string) => values[settings.indexOf(setting)]?.double_value ?? NaN;
      asked.forEach((input) => {
        const [min, max, least, most] = ['min', 'max', 'subject_min', 'subject_max'].map((one) =>
          valueOf(`${input}.${one}`),
        );
        if (isJoint(input)) {
          /* the settings of the device can make the range of the description smaller, and the subject again */
          const given = values[settings.indexOf(`${input}.range`)]?.double_array_value ?? [];
          const [lowest, highest] = given.length === 2 ? [given[0], given[1]] : [-Infinity, Infinity];
          known.ranges.set(input, [
            Number.isFinite(least) ? Math.max(lowest, least) : lowest,
            Number.isFinite(most) ? Math.min(highest, most) : highest,
          ]);
          return;
        }
        const lower = Number.isFinite(least) ? Math.max(min, Math.min(least, max)) : min;
        const upper = Number.isFinite(most) ? Math.min(max, Math.max(most, lower)) : max;
        /* a range that the settings do not give is no range for a slider */
        known.ranges.set(input, Number.isFinite(lower) && Number.isFinite(upper) && upper > lower ? [lower, upper] : null);
      });
    } catch {
      return; /* not there yet: asked again when the topics or the inputs change */
    }
    if (this.known.get(name) === known) {
      this.draw(name);
    }
  }

  /**
   * Forget a device that is gone.
   *
   * @param name Its name.
   */
  private lose(name: string): void {
    this.known.get(name)?.ends.forEach((end) => end());
    this.known.delete(name);
    this.state.devices = this.state.devices.filter((device) => device.name !== name);
  }
}
