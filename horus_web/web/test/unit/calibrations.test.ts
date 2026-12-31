/**
 * @file calibrations.test.ts
 * @brief Tests of what the page makes of the calibration reports, and of running a calibration.
 */

import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { Calibrations, groups, valuesOf } from '../../src/horus/calibrations';
import { dataOf, finishedNodes } from '../../src/horus/topics';
import { fake } from './fake';
import type { Fake } from './fake';

/** The report of a node with one calibration for two muscles. */
const emg = {
  node: '/human/emg',
  subject: 'p01',
  calibrations: [
    { calibration: 'mvc', unit: 'soleus', calibrated: false, file: '', until_done: false, fields: [], values: [] },
    {
      calibration: 'mvc',
      unit: 'tibialis',
      calibrated: true,
      file: 'a/b/2026-12-31_10-00-00.yaml',
      until_done: false,
      fields: [],
      values: [],
    },
  ],
};

let horus: Fake;
let calibrations: Calibrations;
let time: number;

beforeEach(() => {
  vi.useFakeTimers();
  horus = fake();
  time = 0;
  calibrations = new Calibrations(horus.bridge, () => time);
  calibrations.start();
  horus.connect(true);
});

afterEach(() => {
  calibrations.end();
  vi.useRealTimers();
});

describe('the hint of a calibration', () => {
  it('is read once from the settings of its node, and asked again when the node did not answer', async () => {
    horus.answers['/human/emg/get_parameters'] = new Error('no such service');
    horus.say('/horus/calibrations', emg);
    await vi.advanceTimersByTimeAsync(0);
    expect(horus.called[0]).toEqual(['/human/emg/get_parameters', { names: ['mvc.hint'] }]);
    expect(calibrations.state.hints['/human/emg']).toBeUndefined();

    horus.answers['/human/emg/get_parameters'] = { values: [{ string_value: 'Contract as hard as you can' }] };
    horus.say('/horus/calibrations', { ...emg, subject: 'p02' });
    await vi.advanceTimersByTimeAsync(0);
    expect(calibrations.state.hints['/human/emg']).toEqual({ mvc: 'Contract as hard as you can' });
    horus.say('/horus/calibrations', emg);
    await vi.advanceTimersByTimeAsync(0);
    expect(horus.called.filter(([service]) => service.endsWith('/get_parameters')).length).toBe(2);
  });
});

describe('the nodes', () => {
  it('are the ones that report, sorted by name', () => {
    horus.say('/horus/calibrations', { ...emg, node: '/human/imus', calibrations: [] });
    horus.say('/horus/calibrations', emg);
    expect(calibrations.state.nodes.map((report) => report.node)).toEqual(['/human/emg', '/human/imus']);
    expect(calibrations.state.nodes[0]).toEqual(emg);
  });

  it('say what the operator types for a calibration of typed values, and the values in use', () => {
    const channel = {
      calibration: 'current',
      unit: 'right_biceps_brachii',
      calibrated: true,
      file: 'a/c.yaml',
      fields: ['threshold', 'maximum'],
      values: new Float64Array([0.02, 0.05]),
    };
    horus.say('/horus/calibrations', { node: '/devices/arm/calibration', subject: 'p01', calibrations: [channel] });
    // a report without until_done, as an older node sends it, collects for a time
    const shown = calibrations.state.nodes[0].calibrations[0];
    expect(shown).toEqual({ ...channel, until_done: false, values: [0.02, 0.05] });
  });

  it('are forgotten when they stop reporting', () => {
    horus.say('/horus/calibrations', emg);
    time = 3000;
    calibrations.check();
    expect(calibrations.state.nodes.length).toBe(1);
    time = 4000;
    calibrations.check();
    expect(calibrations.state.nodes).toEqual([]);
  });

  it('are forgotten when the connection is lost', () => {
    horus.say('/horus/calibrations', emg);
    horus.connect(false);
    calibrations.check();
    expect(calibrations.state.nodes).toEqual([]);
  });

  it('have one group for each calibration, with one unit for each button', () => {
    const more = {
      calibration: 'rest',
      unit: 'soleus',
      calibrated: false,
      file: '',
      until_done: false,
      fields: [],
      values: [],
    };
    const found = groups({ ...emg, calibrations: [...emg.calibrations, more] });
    expect(found.map((group) => [group.calibration, group.units.map((unit) => unit.unit)])).toEqual([
      ['mvc', ['soleus', 'tibialis']],
      ['rest', ['soleus']],
    ]);
  });
});

describe('a calibration', () => {
  it('is asked of its node, for one unit, and shows its progress and its result', async () => {
    const done = calibrations.run('/human/emg', 'mvc', 'soleus');
    expect(horus.goals[0].action).toBe('/human/emg/calibrate');
    expect(horus.goals[0].goal).toEqual({ calibration: 'mvc', unit: 'soleus', duration: 0, values: [] });
    expect(calibrations.state.running['/human/emg']).toEqual({
      calibration: 'mvc',
      unit: 'soleus',
      progress: 0,
      untilDone: false,
    });
    horus.goals[0].feedback({ progress: 0.5 });
    expect(calibrations.state.running['/human/emg'].progress).toBe(0.5);

    horus.goals[0].end({ status: 4, message: '', summary: 'soleus: 0.42 mV' });
    expect(await done).toBe(true);
    expect(calibrations.state.running['/human/emg']).toBeUndefined();
    expect(calibrations.state.outcome['/human/emg']).toEqual({
      calibration: 'mvc',
      unit: 'soleus',
      ok: true,
      text: 'soleus: 0.42 mV',
    });
  });

  it('says why it did not succeed', async () => {
    const failed = calibrations.run('/human/emg', 'mvc');
    horus.goals[0].end({ status: 6, message: 'the signal is too weak', summary: '' });
    expect(await failed).toBe(false);
    expect(calibrations.state.outcome['/human/emg']).toMatchObject({ ok: false, text: 'the signal is too weak' });

    const refused = calibrations.run('/human/emg', 'mvc');
    horus.goals[1].end(new Error('it was refused'));
    expect(await refused).toBe(false);
    expect(calibrations.state.outcome['/human/emg']).toMatchObject({ ok: false, text: 'it was refused' });
  });

  it('takes the values that the operator typed, for one unit', async () => {
    const done = calibrations.run('/devices/arm/calibration', 'current', 'right_biceps_brachii', [0.02, 0.05]);
    expect(horus.goals[0].goal).toEqual({
      calibration: 'current',
      unit: 'right_biceps_brachii',
      duration: 0,
      values: [0.02, 0.05],
    });
    horus.goals[0].end({ status: 4, message: '', summary: 'right_biceps_brachii: threshold 0.02, maximum 0.05' });
    expect(await done).toBe(true);
  });

  it('takes a number from every box, with a point or a comma, or nothing at all', () => {
    expect(valuesOf([' 0.02', '0,05 '])).toEqual([0.02, 0.05]);
    expect(valuesOf(['0.02', ''])).toBeNull();
    expect(valuesOf(['0.02', 'high'])).toBeNull();
    expect(valuesOf(['1e999'])).toBeNull();
  });

  it('that collects until done ends when the operator says so, also one that a protocol started', async () => {
    const range = {
      calibration: 'range',
      unit: 'knee',
      calibrated: false,
      file: '',
      until_done: true,
      fields: [],
      values: [],
    };
    horus.say('/horus/calibrations', { node: '/devices/exo/calibration', subject: '', calibrations: [range] });
    expect(calibrations.untilDone('/devices/exo/calibration', 'range')).toBe(true);
    expect(calibrations.untilDone('/human/emg', 'mvc')).toBe(false);
    const done = calibrations.run('/devices/exo/calibration', 'range', 'knee');
    expect(calibrations.state.running['/devices/exo/calibration'].untilDone).toBe(true);

    horus.answers['/devices/exo/calibration/finish'] = { success: true, message: "calibration 'range' is done" };
    expect(await calibrations.finish('/devices/exo/calibration')).toBe('');
    expect(horus.called.at(-1)).toEqual(['/devices/exo/calibration/finish', {}]);
    horus.goals[0].end({ status: 4, message: '', summary: 'knee: 0.1 to 1.6 rad' });
    expect(await done).toBe(true);

    horus.answers['/devices/exo/calibration/finish'] = { success: false, message: 'no calibration collects' };
    expect(await calibrations.finish('/devices/exo/calibration')).toBe('no calibration collects');
  });

  it('can be cancelled', async () => {
    const done = calibrations.run('/human/emg', 'mvc');
    await calibrations.cancel('/human/emg');
    expect(horus.goals[0].cancelled).toBe(true);
    horus.goals[0].end({ status: 5, message: '', summary: '' });
    expect(await done).toBe(false);
    expect(calibrations.state.outcome['/human/emg'].text).toBe('it was cancelled');
  });

  it('is given up when its node stops reporting, so that its buttons work again', async () => {
    horus.say('/horus/calibrations', emg);
    const lost = calibrations.run('/human/emg', 'mvc', 'soleus');
    time = 4000;
    calibrations.check();
    expect(calibrations.state.running['/human/emg']).toBeUndefined();
    expect(calibrations.state.outcome['/human/emg']).toEqual({
      calibration: 'mvc',
      unit: 'soleus',
      ok: false,
      text: 'the node stopped reporting',
    });
    // the node is back: a new calibration runs, and the late end of the old one changes nothing
    const next = calibrations.run('/human/emg', 'mvc', 'soleus');
    horus.goals[0].end(new Error('the connection to HORUS was lost'));
    expect(await lost).toBe(false);
    expect(calibrations.state.running['/human/emg']).toBeDefined();
    horus.goals[1].end({ status: 4, message: '', summary: 'soleus: 0.42 mV' });
    expect(await next).toBe(true);
  });

  it('is one at a time for a node, and nodes do not wait for each other', async () => {
    const first = calibrations.run('/human/emg', 'mvc', 'soleus');
    expect(await calibrations.run('/human/emg', 'mvc', 'tibialis')).toBe(false);
    expect(horus.goals.length).toBe(1);
    const other = calibrations.run('/human/imus', 'pose');
    expect(horus.goals.length).toBe(2);
    horus.goals[0].end({ status: 4, message: '', summary: '' });
    horus.goals[1].end({ status: 4, message: '', summary: '' });
    expect(await first).toBe(true);
    expect(await other).toBe(true);
  });
});

describe('the saved results of a unit', () => {
  it('are listed with the newest first, and the one in use is marked', async () => {
    horus.answers['/human/emg/list_calibrations'] = {
      files: ['b.yaml', 'a.yaml'],
      times: ['2026-12-31T11:00:00.000', '2026-12-31T10:00:00.000'],
      results: ['{maximum: 0.2}', '{maximum: 0.4}'],
      in_use: 'a.yaml',
      message: '',
    };
    expect(await calibrations.saved('/human/emg', 'mvc', 'soleus')).toEqual([
      { file: 'b.yaml', time: '2026-12-31T11:00:00.000', result: '{maximum: 0.2}', used: false },
      { file: 'a.yaml', time: '2026-12-31T10:00:00.000', result: '{maximum: 0.4}', used: true },
    ]);
    expect(horus.called[0]).toEqual(['/human/emg/list_calibrations', { calibration: 'mvc', unit: 'soleus' }]);
  });

  it('say why there is no list', async () => {
    const none = { files: [], times: [], results: [], in_use: '', message: 'no subject is selected' };
    horus.answers['/human/emg/list_calibrations'] = none;
    await expect(calibrations.saved('/human/emg', 'mvc', 'soleus')).rejects.toThrow('no subject is selected');
  });

  it('can be used again, or the reason is given', async () => {
    horus.answers['/human/emg/load_calibration'] = { success: true, message: '' };
    expect(await calibrations.use('/human/emg', 'mvc', 'soleus', 'a.yaml')).toBe('');
    expect(horus.called[0][1]).toEqual({ calibration: 'mvc', unit: 'soleus', file: 'a.yaml' });
    horus.answers['/human/emg/load_calibration'] = { success: false, message: 'a calibration runs' };
    expect(await calibrations.use('/human/emg', 'mvc', 'soleus', 'a.yaml')).toBe('a calibration runs');
    horus.answers['/human/emg/load_calibration'] = new Error('the service did not answer');
    expect(await calibrations.use('/human/emg', 'mvc', 'soleus', 'a.yaml')).toBe('the service did not answer');
  });
});

describe('the data of a node', () => {
  it('is what is under its name, without what ROS adds and without descriptions', () => {
    const topics = [
      '/human/emg/envelope',
      '/human/emg/muscle_activation',
      '/human/emg/transition_event',
      '/human/emg/calibrate/_action/feedback',
      '/human/emg_other/envelope',
      '/sensors/insoles/left',
      '/sensors/insoles/left_info',
    ].map((name) => ({ name }));
    expect(dataOf('/human/emg', topics).map((topic) => topic.name)).toEqual([
      '/human/emg/envelope',
      '/human/emg/muscle_activation',
    ]);
    expect(dataOf('/sensors/insoles', topics).map((topic) => topic.name)).toEqual(['/sensors/insoles/left']);
  });

  it('is finished when the sensor gives a result that needs no calibration', () => {
    const topics = [
      { name: '/sensors/insoles/foot_contact', type: 'human_msgs/msg/FootContact' },
      { name: '/sensors/insoles/left', type: 'human_msgs/msg/TactileMap' },
      { name: '/sensors/emg/emg', type: 'human_msgs/msg/EmgArray' },
    ];
    expect(finishedNodes(topics)).toEqual(['/sensors/insoles']);
    expect(finishedNodes([])).toEqual([]);
  });
});

describe('a calibration that this page did not start', () => {
  const STATUS = '/human/emg/calibrate/_action/status';
  const RESULT = '/human/emg/calibrate/_action/get_result';
  const runs = (...states: number[]) =>
    horus.say(STATUS, { status_list: states.map((status, i) => ({ status, goal_info: { goal_id: { uuid: [i] } } })) });

  it('is known from the status of the action, and can be ended', async () => {
    horus.say('/horus/calibrations', emg);
    runs(4, 2); /* one that succeeded before, and one that goes on */
    expect(calibrations.state.busy['/human/emg']).toBe(true);
    expect(calibrations.state.running['/human/emg']).toBeUndefined();

    await calibrations.cancel('/human/emg');
    const [service, { goal_info }] = horus.called.at(-1)!;
    expect(service).toBe('/human/emg/calibrate/_action/cancel_goal');
    /* no name and no time: every goal of the action */
    const { goal_id, stamp } = goal_info as { goal_id: { uuid: Uint8Array }; stamp: object };
    expect([...goal_id.uuid]).toEqual(new Array(16).fill(0));
    expect(stamp).toEqual({ sec: 0, nanosec: 0 });
    runs(4, 5);
    expect(calibrations.state.busy['/human/emg']).toBe(false);
  });

  it('says how it ended', async () => {
    horus.answers[RESULT] = { status: 6, message: 'it did not move', summary: '' };
    horus.say('/horus/calibrations', emg);
    runs(4, 2);
    runs(4, 2); /* the topic says it again: it is asked once */
    await vi.advanceTimersByTimeAsync(0);
    const asked = horus.called.filter(([service]) => service === RESULT);
    expect(asked).toEqual([[RESULT, { goal_id: { uuid: [1] } }]]);
    expect(calibrations.state.outcome['/human/emg']).toEqual({
      calibration: '',
      unit: '',
      ok: false,
      text: 'it did not move',
    });
  });

  it('is not asked for when this page started it: it hears the end by itself', async () => {
    horus.say('/horus/calibrations', emg);
    void calibrations.run('/human/emg', 'mvc');
    runs(2);
    await vi.advanceTimersByTimeAsync(0);
    expect(horus.called.map(([service]) => service)).not.toContain(RESULT);
  });

  it('is forgotten with its node', () => {
    horus.say('/horus/calibrations', emg);
    runs(2);
    time = 4000;
    calibrations.check();
    expect(calibrations.state.busy['/human/emg']).toBeUndefined();
    expect(horus.followed()).not.toContain(STATUS);
  });
});
