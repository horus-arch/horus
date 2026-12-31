/**
 * @file inputs.test.ts
 * @brief Tests of the sliders of the screen Run: which devices and inputs there are, what a slider sends, and that
 * the targets are those of the generator server.
 */

import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { Inputs, duration, places, shown, typed } from '../../src/horus/inputs';
import { jointsOf } from '../../src/horus/urdf';
import { fake } from './fake';
import type { Fake } from './fake';
import type { Message } from '../../src/ros/bridge';

/** A description as a device publishes it: two joints with a range, and what must be left out. */
const URDF = `<?xml version="1.0"?>
<robot name="leg">
  <!-- <joint name="in_a_comment" type="revolute"><limit lower="0" upper="1"/></joint> -->
  <joint name="strap" type="fixed"><parent link="a"/><child link="b"/></joint>
  <joint name="right_hip_sagittal" type="revolute">
    <parent link="pelvis"/><child link="thigh"/>
    <limit effort="100" lower="-0.35" upper="1.75" velocity="3.0"/>
  </joint>
  <joint type='revolute' name='right_knee_sagittal'>
    <limit velocity="4.0" upper="1.75" lower="0.0" effort="100"/>
  </joint>
  <joint name="wheel" type="continuous"><limit effort="1" velocity="1"/></joint>
  <joint name="copy" type="revolute"><limit lower="0" upper="1"/><mimic joint="right_knee_sagittal"/></joint>
  <ros2_control name="leg" type="system">
    <joint name="right_knee_sagittal"><command_interface name="position"/></joint>
  </ros2_control>
</robot>`;

const KNEE = 'right_knee_sagittal';
const HIP = 'right_hip_sagittal';
const WIDTH = 'biceps/pulse_width';
const INPUTS = '/devices/exo/generator_server/inputs';
const SET = '/devices/exo/generator_server/set_inputs';
const RANGES = '/devices/exo/safety_controller/get_parameters';
const VALUES = '/devices/exo/dynamic_joint_states';
const description = (name: string) => ({ name: `/devices/${name}/robot_description`, type: 'std_msgs/msg/String' });

let horus: Fake;
let inputs: Inputs;
let close: () => void;

/** Let the promises of the page go on. */
const settle = () => vi.advanceTimersByTimeAsync(0);

/**
 * Answer as the safety controller does, by the name of each setting: every command from 0 to 0.0003, without limits
 * of the subject, but for those given.
 *
 * @param given Values by the whole name, such as `biceps/pulse_width.subject_max`.
 * @returns The answer to `get_parameters`.
 */
function ranges(given: Record<string, number | number[]> = {}): (request: Message) => Message {
  const range: Record<string, number> = { min: 0, max: 0.0003 };
  return (request) => ({
    values: (request.names as string[]).map((name) => {
      const value = given[name] ?? range[name.slice(name.lastIndexOf('.') + 1)];
      if (Array.isArray(value)) {
        return { double_array_value: value };
      }
      return value === undefined ? {} : { double_value: value };
    }),
  });
}

/**
 * Say what the device reports, by `<name>/<interface>`.
 *
 * @param values The values.
 */
function report(values: Record<string, number>): void {
  const names = Object.keys(values);
  horus.say(VALUES, {
    joint_names: names.map((one) => one.slice(0, one.lastIndexOf('/'))),
    interface_values: names.map((one) => ({ interface_names: [one.slice(one.lastIndexOf('/') + 1)], values: [values[one]] })),
  });
}

/** The device, as the page shows it. */
const exo = () => inputs.state.devices.find((device) => device.name === 'exo')!;

beforeEach(() => {
  vi.useFakeTimers();
  horus = fake();
  horus.answers[RANGES] = ranges();
  horus.answers[SET] = { success: true, message: '' };
  inputs = new Inputs(horus.bridge);
  inputs.start();
  horus.offer([description('exo')]);
  horus.say('/devices/exo/robot_description', { data: URDF });
  close = inputs.open();
  report({ [`${HIP}/position`]: 0.1, [`${KNEE}/position`]: 0.5 });
  vi.advanceTimersByTime(100);
});

afterEach(() => {
  close();
  inputs.end();
  vi.useRealTimers();
});

describe('the description of a device', () => {
  it('gives the joints that have a range, whatever the order of the attributes', () => {
    expect(jointsOf(URDF)).toEqual([
      { name: HIP, kind: 'revolute', lower: -0.35, upper: 1.75, velocity: 3 },
      { name: KNEE, kind: 'revolute', lower: 0, upper: 1.75, velocity: 4 },
    ]);
  });

  it('gives nothing for a text that is no description', () => {
    expect(jointsOf('')).toEqual([]);
    expect(jointsOf('<robot><joint name="a" type="revolute"/></robot>')).toEqual([]);
  });
});

describe('the devices', () => {
  it('are found by their topics, sorted, and forgotten when they are gone', () => {
    horus.offer([description('exo'), description('ankle'), { name: '/human/robot_description', type: 'x' }]);
    expect(inputs.state.devices.map((device) => device.name)).toEqual(['ankle', 'exo']);
    horus.offer([description('ankle')]);
    expect(inputs.state.devices.map((device) => device.name)).toEqual(['ankle']);
    expect(horus.followed()).not.toContain(INPUTS);
  });

  it('follow what the device reports only while the sliders are open', () => {
    expect(horus.followed()).toContain(VALUES);
    close();
    expect(horus.followed()).not.toContain(VALUES);
    expect(horus.followed()).toContain(INPUTS);
    close = inputs.open();
  });
});

describe('the inputs', () => {
  it('give no slider while no behavior takes any', () => {
    horus.say(INPUTS, { behavior: '', inputs: [], targets: [] });
    expect(exo().behavior).toBe('');
    expect(exo().joints).toEqual([]);
    expect(exo().controls).toEqual([]);
  });

  it('give a slider to each joint whose position is one, in the order of the description', () => {
    horus.say(INPUTS, { behavior: 'manual', inputs: [`${KNEE}/position`, `${HIP}/position`], targets: [NaN, 0.3] });
    expect(exo().behavior).toBe('manual');
    expect(exo().joints.map((joint) => [joint.name, joint.target])).toEqual([
      [HIP, 0.3],
      [KNEE, null],
    ]);
    expect(exo().joints[1]).toMatchObject({ lower: 0, upper: 1.75 }); /* the range of the description */
  });

  it('show where the joints are a few times per second, not with every message', () => {
    horus.say(INPUTS, { behavior: 'manual', inputs: [`${KNEE}/position`], targets: [NaN] });
    vi.advanceTimersByTime(100);
    const knee = exo().joints[0];
    expect(knee.position).toBe(0.5);
    report({ [`${KNEE}/position`]: 0.6 });
    expect(knee.position).toBe(0.5);
    vi.advanceTimersByTime(100);
    expect(knee.position).toBe(0.6);
  });

  it('give a control to any other one, with the range of the safety controller', async () => {
    horus.say(INPUTS, { behavior: 'manual', inputs: [`${KNEE}/position`, WIDTH], targets: [NaN, 0.0002] });
    await settle();
    /* of a joint only its range and the limits of the subject: in torque, the safety controller has nothing else */
    const names = [
      ...['range', 'subject_min', 'subject_max'].map((setting) => `${KNEE}/position.${setting}`),
      ...['min', 'max', 'subject_min', 'subject_max'].map((setting) => `${WIDTH}.${setting}`),
    ];
    expect(horus.called.filter(([service]) => service === RANGES).map(([, request]) => request)).toEqual([{ names }]);
    expect(exo().controls).toEqual([{ command: WIDTH, lower: 0, upper: 0.0003, value: null, held: 0.0002 }]);
    report({ [WIDTH]: 0.0001 });
    vi.advanceTimersByTime(100);
    expect(exo().controls[0].value).toBe(0.0001);
  });

  it('stop at the limit of the subject, and ask for it again with the next behavior', async () => {
    horus.answers[RANGES] = ranges({ [`${WIDTH}.subject_max`]: 0.00025 });
    horus.say(INPUTS, { behavior: 'manual', inputs: [WIDTH], targets: [NaN] });
    await settle();
    expect(exo().controls[0].upper).toBe(0.00025);
    horus.answers[RANGES] = ranges();
    horus.say(INPUTS, { behavior: 'manual', inputs: [WIDTH], targets: [NaN] });
    await settle();
    expect(exo().controls[0].upper).toBe(0.00025); /* the same behavior: asked once */
    horus.say(INPUTS, { behavior: '', inputs: [], targets: [] });
    horus.say(INPUTS, { behavior: 'manual', inputs: [WIDTH], targets: [NaN] });
    await settle();
    expect(exo().controls[0].upper).toBe(0.0003); /* another subject, without a limit */
  });

  it('stop at the least and the most that the subject takes, for a joint and for any other one', async () => {
    horus.answers[RANGES] = ranges({
      [`${KNEE}/position.subject_min`]: 0.2,
      [`${KNEE}/position.subject_max`]: 1.1,
      [`${WIDTH}.subject_min`]: 0.0001,
      [`${HIP}/position.subject_max`]: 9.0 /* more than the description: no change */,
    });
    const all = [`${HIP}/position`, `${KNEE}/position`, WIDTH];
    horus.say(INPUTS, { behavior: 'manual', inputs: all, targets: [NaN, NaN, NaN] });
    expect(exo().joints[1]).toMatchObject({ lower: 0, upper: 1.75 }); /* until the safety controller answers */
    await settle();
    expect(exo().joints.map((joint) => [joint.lower, joint.upper])).toEqual([
      [-0.35, 1.75],
      [0.2, 1.1],
    ]);
    expect(exo().controls[0]).toMatchObject({ lower: 0.0001, upper: 0.0003 });
  });

  it('stop a joint where the settings of the device end its range, also with a subject', async () => {
    horus.answers[RANGES] = ranges({
      [`${HIP}/position.range`]: [-0.2, 0.9],
      [`${KNEE}/position.range`]: [0.1, 1.2],
      [`${KNEE}/position.subject_max`]: 1.1,
    });
    horus.say(INPUTS, { behavior: 'manual', inputs: [`${HIP}/position`, `${KNEE}/position`], targets: [NaN, NaN] });
    await settle();
    expect(exo().joints.map((joint) => [joint.lower, joint.upper])).toEqual([
      [-0.2, 0.9],
      [0.1, 1.1],
    ]);
  });

  it('take a number as it is without a range, and do not hide the range of the others', async () => {
    horus.answers[RANGES] = ranges({ 'wheel/position.min': NaN, 'wheel/position.max': NaN });
    horus.say(INPUTS, { behavior: 'walk', inputs: ['cycles', 'wheel/position', WIDTH], targets: [4, NaN, NaN] });
    await settle();
    /* the safety controller does not know `cycles`, and would answer nothing at all when it is asked for it */
    const asked = horus.called.filter(([service]) => service === RANGES).flatMap(([, { names }]) => names as string[]);
    expect(asked.some((name) => name.startsWith('cycles'))).toBe(false);
    expect(exo().plain).toEqual([
      { name: 'cycles', held: 4 },
      { name: 'wheel/position', held: null },
    ]);
    expect(exo().controls.map((control) => control.command)).toEqual([WIDTH]);

    horus.answer = { success: true, message: '' };
    expect(await inputs.give('exo', 'cycles', 6)).toBe(true);
    expect(horus.called.at(-1)?.[1]).toMatchObject({ inputs: ['cycles'], values: [6] });
    expect(await inputs.give('exo', 'cycles', NaN)).toBe(false);
    expect(await inputs.give('exo', 'other', 1)).toBe(false);
  });

  it('are gone with the behavior', () => {
    horus.say(INPUTS, { behavior: 'manual', inputs: [`${KNEE}/position`], targets: [0.2] });
    horus.say(INPUTS, { behavior: '', inputs: [], targets: [] });
    expect(exo().joints).toEqual([]);
  });
});

describe('a slider', () => {
  beforeEach(async () => {
    horus.say(INPUTS, { behavior: 'manual', inputs: [`${HIP}/position`, `${KNEE}/position`, WIDTH], targets: [NaN, NaN, NaN] });
    await settle();
    vi.advanceTimersByTime(100);
  });

  it('sends one input, with a time that follows the way and the chosen speed', async () => {
    expect(await inputs.move('exo', KNEE, 1.3, 0.1)).toBe(true);
    const [service, request] = horus.called[horus.called.length - 1];
    expect(service).toBe(SET);
    expect(request).toMatchObject({ inputs: [`${KNEE}/position`], values: [1.3] });
    expect((request as { duration: number }).duration).toBeCloseTo(0.8 / 0.4);
  });

  it('keeps the target inside the range, and a short way still takes half a second', async () => {
    await inputs.move('exo', KNEE, 9);
    expect(horus.called[horus.called.length - 1][1]).toMatchObject({ values: [1.75] });
    await inputs.move('exo', KNEE, 0.51);
    expect(horus.called[horus.called.length - 1][1]).toMatchObject({ duration: 0.5 });
  });

  it('does not move a joint whose place is not known', async () => {
    close();
    close = inputs.open();
    const before = horus.called.length;
    expect(await inputs.move('exo', KNEE, 1.0)).toBe(false);
    expect(horus.called.length).toBe(before);
    expect(exo().problem).toContain('does not say where');
  });

  it('says why a value was refused', async () => {
    horus.answers[SET] = { success: false, message: 'no behavior that takes inputs runs' };
    expect(await inputs.move('exo', KNEE, 1.0)).toBe(false);
    expect(exo().problem).toBe('no behavior that takes inputs runs');
    horus.answers[SET] = { success: true, message: '' };
    await inputs.move('exo', KNEE, 1.0);
    expect(exo().problem).toBe('');
  });

  it('sets a control inside its range, in a second', async () => {
    expect(await inputs.hold('exo', WIDTH, 0.01)).toBe(true);
    expect(horus.called[horus.called.length - 1]).toEqual([SET, { inputs: [WIDTH], values: [0.0003], duration: 1 }]);
  });

  it('shows the target that the generator server says, not what it sent', async () => {
    await inputs.move('exo', KNEE, 1.0);
    expect(exo().joints[1].target).toBeNull();
    horus.say(INPUTS, { behavior: 'manual', inputs: [`${HIP}/position`, `${KNEE}/position`, WIDTH], targets: [NaN, 1.0, NaN] });
    expect(exo().joints[1].target).toBe(1.0);
  });
});

describe('the time of a movement', () => {
  it('follows the way and the speed, and is never less than half a second', () => {
    const knee = jointsOf(URDF)[1];
    expect(duration(knee, 0, 1, 0.25)).toBeCloseTo(1);
    expect(duration(knee, 0, 0.01, 0.25)).toBe(0.5);
  });
});

describe('a position as a number', () => {
  const turns = { kind: 'revolute' as const };
  const slides = { kind: 'prismatic' as const };

  it('is shown in degrees, or in millimeters for a joint that slides', () => {
    expect(shown(turns, Math.PI / 2)).toBeCloseTo(90);
    expect(shown(slides, 0.025)).toBeCloseTo(25);
  });

  it('is read back as it was shown, with a point or a comma', () => {
    expect(typed(turns, '90')).toBeCloseTo(Math.PI / 2);
    expect(typed(turns, ' -12,5 ')).toBeCloseTo((-12.5 * Math.PI) / 180);
    expect(typed(slides, '25')).toBeCloseTo(0.025);
  });

  it('is nothing when what was typed is not a number', () => {
    expect(typed(turns, '')).toBeNull();
    expect(typed(turns, 'far')).toBeNull();
    expect(typed(turns, '1e999')).toBeNull();
  });
});

describe('the decimals of a value', () => {
  it('follow its range, so that a small one is not shown as zero', () => {
    expect(places(0, 0.0003)).toBe(6);
    expect(places(0, 0.04)).toBe(4);
    expect(places(-100, 100)).toBe(0);
    expect(places(0, 2.3)).toBe(2);
    expect(places(0, 0)).toBe(3);
  });
});
