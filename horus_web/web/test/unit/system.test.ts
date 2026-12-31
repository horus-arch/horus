/**
 * @file system.test.ts
 * @brief Tests of what the page makes of the messages of HORUS, without a connection.
 */

import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { COMMAND, NODE, System, bridgeUrl } from '../../src/horus/system';
import { fake } from './fake';
import type { Fake } from './fake';

/** A state of the supervisor in standby. */
const standby = {
  mode: 1,
  may_move: [] as string[],
  cause: 6,
  reason: 'ready',
  tree: '',
  operator_connected: true,
  faults: [],
  waiting: [],
  warnings: [],
  protocols: ['Home'],
};

let horus: Fake;
let system: System;
let time: number;

beforeEach(() => {
  vi.useFakeTimers();
  horus = fake();
  time = 0;
  system = new System(horus.bridge, () => time);
  system.start();
  horus.connect(true);
});

afterEach(() => {
  system.end();
  vi.useRealTimers();
});

describe('the mode', () => {
  it('is not known before the supervisor says it', () => {
    expect(system.state.mode).toBe('SILENT');
  });

  it('is the one the supervisor says', () => {
    horus.say('/horus/supervisor/state', standby);
    expect(system.state.mode).toBe('STANDBY');
    expect(system.state.supervisor?.protocols).toEqual(['Home']);
    horus.say('/horus/supervisor/state', { ...standby, mode: 5 });
    expect(system.state.mode).toBe('EMERGENCY_STOP');
  });

  it('is silent when the supervisor stops talking', () => {
    horus.say('/horus/supervisor/state', standby);
    time = 900;
    system.check();
    expect(system.state.mode).toBe('STANDBY');
    time = 1100;
    system.check();
    expect(system.state.mode).toBe('SILENT');
  });

  it('comes with the devices that may move, which are none when the supervisor stops talking', () => {
    expect(system.state.mayMove).toEqual([]);
    horus.say('/horus/supervisor/state', { ...standby, mode: 2, may_move: ['arm'] });
    expect(system.state.mayMove).toEqual(['arm']);
    horus.say('/horus/supervisor/state', { ...standby, mode: 4, may_move: ['arm', 'legs'] });
    expect(system.state.mayMove).toEqual(['arm', 'legs']);
    time = 1100;
    system.check();
    expect(system.state.mayMove).toEqual([]);
  });

  it('keeps how the last trial ended, and what its recording lacks', () => {
    const last = { subject: 'p01', trial: '', protocol: '', folder: '/data/t1', ready: true };
    horus.say('/horus/session/state', { ...last, outcome: 'completed', problem: 'the recorder stopped by itself' });
    expect(system.state.session?.outcome).toBe('completed');
    expect(system.state.session?.problem).toBe('the recorder stopped by itself');
  });

  it('keeps the marks of the trial, and marks a moment or writes its text later', async () => {
    const session = { subject: 'p01', trial: 't1', protocol: 'Walk', folder: '/data/t1', ready: false };
    const mark = { number: 1, stamp: { sec: 5, nanosec: 0 }, seconds: 2.5, text: '' };
    horus.say('/horus/session/state', { ...session, marks: [mark] });
    expect(system.state.session?.marks).toEqual([{ number: 1, seconds: 2.5, text: '' }]);

    horus.answers['/horus/session/mark'] = { success: true, message: '' };
    expect(await system.mark()).toBe('');
    expect(await system.mark('heel pain', 1)).toBe('');
    expect(horus.called).toEqual([
      ['/horus/session/mark', { number: 0, text: '' }],
      ['/horus/session/mark', { number: 1, text: 'heel pain' }],
    ]);
    horus.answers['/horus/session/mark'] = { success: false, message: 'no trial is recorded' };
    expect(await system.mark()).toBe('no trial is recorded');
  });

  it('forgets a session that went silent, also the trial that it recorded', () => {
    horus.say('/horus/session/state', { subject: 'p01', trial: 't1', protocol: 'Home', folder: '', ready: true });
    time = 3000;
    system.check();
    expect(system.state.session?.trial).toBe('t1');
    time = 4000;
    system.check();
    expect(system.state.session).toBeNull();
  });

  it('is silent when the connection is lost, and nothing old is shown as true', () => {
    horus.say('/horus/supervisor/state', standby);
    horus.say('/horus/session/state', { subject: 'p01', trial: '', protocol: '', folder: '', ready: true });
    horus.say('/foxglove_bridge/sysinfo', { total_cpu_percent: 12.4, used_memory: 1, total_memory: 2 });
    expect(system.state.session?.subject).toBe('p01');
    expect(system.state.computer).toEqual({ processor: 12, memory: 1, memoryTotal: 2 });
    horus.connect(false);
    expect(system.state.connected).toBe(false);
    expect(system.state.mode).toBe('SILENT');
    expect(system.state.session).toBeNull();
    expect(system.state.computer).toBeNull();
  });

  it('forgets the old setup when it connects again: another one may answer', () => {
    horus.say('/horus/supervisor/state', standby);
    horus.say('/diagnostics', { status: [{ level: 0, name: '/sensors/emg', message: 'fine' }] });
    horus.connect(false);
    time = 5000;
    system.check();
    expect(system.state.sources.map(({ name, level }) => [name, level])).toEqual([['/sensors/emg', 'silent']]);

    horus.connect(true);
    expect(system.state.connected).toBe(true);
    expect(system.state.sources).toEqual([]);
    expect(system.state.supervisor).toBeNull();
    system.check();
    expect(system.state.sources).toEqual([]);
    horus.say('/diagnostics', { status: [{ level: 0, name: '/sensors/imus', message: 'fine' }] });
    expect(system.state.sources.map(({ name, level }) => [name, level])).toEqual([['/sensors/imus', 'ok']]);
  });
});

describe('a device', () => {
  const STATE = '/devices/exo/generator_server/state';
  const topic = { name: STATE, type: 'horus_msgs/msg/DeviceState' };

  it('says what it does, until it is silent or gone', () => {
    horus.offer([topic]);
    expect(system.state.devices).toEqual([]);
    horus.say(STATE, { state: 6, behavior: '', reason: 'the actuators went off 5.0 s after the stop' });
    expect(system.state.devices).toEqual([
      { name: 'exo', behavior: '', says: 'the actuators went off 5.0 s after the stop' },
    ]);
    horus.say(STATE, { state: 3, behavior: 'walk', reason: '' });
    expect(system.state.devices).toEqual([{ name: 'exo', behavior: 'walk', says: 'walk' }]);
    time = 2100;
    system.check();
    expect(system.state.devices).toEqual([]); /* nobody knows whether it still walks */
    horus.say(STATE, { state: 2, behavior: '', reason: '' });
    expect(system.state.devices[0].says).toBe('ready');
    horus.offer([]);
    expect(system.state.devices).toEqual([]);
    expect(horus.followed()).not.toContain(STATE);
  });
});

describe('a start', () => {
  const session = { subject: 'p01', trial: '', protocol: '', folder: '', ready: false };
  const settle = () => vi.advanceTimersByTimeAsync(0);

  it('is not offered while a trial would have no recorder', async () => {
    horus.answers['/horus/supervisor/get_parameters'] = { values: [{ bool_value: true }] };
    expect(system.against('Walk')).toBe('only in standby');
    horus.say('/horus/supervisor/state', { ...standby, not_recorded: ['Home'] });
    await settle();
    expect(system.against('Walk')).toContain('the session says nothing');
    horus.say('/horus/session/state', session);
    expect(system.against('Walk')).toBe('the recorder is not ready');
    expect(system.against('Home')).toBe(''); /* it leaves no trial */
    horus.say('/horus/supervisor/state', standby); /* now it does */
    expect(system.against('Home')).toBe('the recorder is not ready');
    horus.say('/horus/session/state', { ...session, ready: true });
    expect(system.against('Walk')).toBe('');
  });

  it('does not wait for a recorder in a setup that needs none', async () => {
    horus.answers['/horus/supervisor/get_parameters'] = { values: [{ bool_value: false }] };
    horus.say('/horus/supervisor/state', standby);
    await settle();
    horus.say('/horus/session/state', session);
    expect(system.against('Walk')).toBe('');
  });
});

describe('the parts', () => {
  const report = (name: string, level: number, message = '') => ({ status: [{ level, name, message }] });

  it('are sorted with the worst first', () => {
    horus.say('/diagnostics', report('b', 0));
    horus.say('/diagnostics', report('a', 0));
    horus.say('/diagnostics', report('c', 2, 'broken'));
    horus.say('/diagnostics', report('d', 1));
    expect(system.state.sources.map((source) => source.name)).toEqual(['c', 'd', 'a', 'b']);
    expect(system.state.sources[0]).toEqual({ name: 'c', level: 'error', message: 'broken' });
  });

  it('become silent when they stop reporting, and come back', () => {
    horus.say('/diagnostics', report('a', 0, 'fine'));
    time = 3100;
    system.check();
    expect(system.state.sources[0]).toMatchObject({ name: 'a', level: 'silent' });
    horus.say('/diagnostics', report('a', 0, 'fine'));
    expect(system.state.sources[0]).toMatchObject({ name: 'a', level: 'ok', message: 'fine' });
  });
});

describe('the nodes of the setup', () => {
  const manager = (states: Record<string, string>) => ({
    status: [
      {
        level: 0,
        name: '/horus/lifecycle_manager',
        message: '',
        values: Object.entries(states).map(([key, value]) => ({ key, value })),
      },
    ],
  });

  it('are those that the lifecycle manager names, with their states, in its order', () => {
    expect(system.state.nodes).toEqual([]);
    horus.say('/diagnostics', manager({ '/sensors/emg': 'active', '/human/emg': 'inactive' }));
    expect(system.state.nodes).toEqual([
      { name: '/sensors/emg', state: 'active' },
      { name: '/human/emg', state: 'inactive' },
    ]);
  });

  it('are not known any more when the manager stops reporting', () => {
    horus.say('/diagnostics', manager({ '/sensors/emg': 'active' }));
    time = 4000;
    system.check();
    expect(system.state.nodes).toEqual([]);
  });

  it('are started and stopped one by one through the manager, which says why it could not', async () => {
    horus.answer = { success: true, message: '' };
    expect(await system.manage(NODE.stop, '/sensors/emg')).toBe('');
    expect(horus.called).toEqual([['/horus/lifecycle_manager/manage_nodes', { command: 3, node: '/sensors/emg' }]]);
    horus.answer = { success: false, message: '/sensors/emg: it cannot be configured' };
    expect(await system.manage(NODE.start, '/sensors/emg')).toBe('/sensors/emg: it cannot be configured');
    horus.answer = new Error('no answer from the service');
    expect(await system.manage(NODE.start, '/sensors/emg')).toBe('no answer from the service');
  });
});

describe('the operator', () => {
  it('sends the heartbeat of the page four times per second', () => {
    vi.advanceTimersByTime(1000);
    const beats = horus.published.filter(([topic]) => topic === '/horus/supervisor/heartbeat');
    expect(beats.length).toBe(4);
  });

  it('says who it is in its heartbeat', () => {
    vi.advanceTimersByTime(250);
    expect(horus.published).toContainEqual(['/horus/supervisor/heartbeat', { data: 'page' }]);
  });

  it('sends the emergency stop until HORUS says that it stopped, and then lets go of it', () => {
    const stops = () => horus.published.filter(([topic]) => topic === '/horus/supervisor/estop').map(([, said]) => said);
    horus.say('/horus/supervisor/state', standby);
    time = 1;
    system.emergencyStop();
    system.emergencyStop(); /* a second press changes nothing */
    expect(stops()).toEqual([{ source: 'page', pressed: true }]);
    expect(system.state.stop).toBe('sent');
    vi.advanceTimersByTime(300);
    expect(stops().length).toBe(4);
    time = 600; /* nobody answered in time */
    vi.advanceTimersByTime(100);
    expect(system.state.stop).toBe('unconfirmed');
    horus.say('/horus/supervisor/state', { ...standby, mode: 5 });
    vi.advanceTimersByTime(100);
    expect(system.state.stop).toBe('done');
    expect(stops().at(-1)).toEqual({ source: 'page', pressed: false });
    const sent = stops().length;
    vi.advanceTimersByTime(1000);
    expect(stops().length).toBe(sent);
  });

  it('asks the supervisor for a protocol', async () => {
    horus.answer = { success: true, message: '' };
    expect(await system.command(COMMAND.start, 'Home')).toBe(true);
    expect(horus.called).toEqual([['/horus/supervisor/command', { command: 0, protocol: 'Home', requester: 'page' }]]);
    expect(system.state.refused).toBe('');
  });

  it('asks the supervisor to switch a device or its actuators, and says why it refused', async () => {
    horus.answer = { success: true, message: '' };
    for (const command of [COMMAND.switchOff, COMMAND.switchOn, COMMAND.actuatorsOn, COMMAND.actuatorsOff]) {
      expect(await system.switchDevice('arm', command)).toBe('');
    }
    expect(horus.called).toEqual(
      [4, 5, 8, 9].map((command) => ['/horus/supervisor/command', { command, protocol: '', device: 'arm' }]),
    );
    horus.answer = { success: false, message: 'not while a protocol runs' };
    expect(await system.switchDevice('arm', COMMAND.actuatorsOff)).toBe('not while a protocol runs');
  });

  it('asks every device that a behavior moves to finish, and no other', async () => {
    const states = ['arm', 'legs', 'stim'].map((name) => `/devices/${name}/generator_server/state`);
    horus.offer(states.map((name) => ({ name, type: 'horus_msgs/msg/DeviceState' })));
    horus.say(states[0], { state: 3, behavior: 'curl', reason: '' });
    horus.say(states[1], { state: 3, behavior: 'walk', reason: '' });
    horus.say(states[2], { state: 2, behavior: '', reason: '' });
    horus.answers['/devices/arm/generator_server/finish'] = { success: true, message: 'it ends by itself' };
    horus.answers['/devices/legs/generator_server/finish'] = { success: false, message: 'no behavior runs' };
    expect(await system.finish()).toBe(false);
    expect(horus.called.map(([service]) => service)).toEqual([
      '/devices/arm/generator_server/finish',
      '/devices/legs/generator_server/finish',
    ]);
    expect(system.state.refused).toBe('legs: no behavior runs');
  });

  it('shows why a command was refused', async () => {
    horus.answer = { success: false, message: 'not in STANDBY' };
    expect(await system.command(COMMAND.start, 'Home')).toBe(false);
    expect(system.state.refused).toBe('not in STANDBY');
    horus.answer = new Error('the service did not answer');
    expect(await system.command(COMMAND.stop)).toBe(false);
    expect(system.state.refused).toBe('the service did not answer');
  });

  it('forgets why a start was refused once the actuators are switched', async () => {
    horus.answer = { success: false, message: 'exo: the actuators are off' };
    await system.command(COMMAND.start, 'Home');
    await system.switchDevice('exo', COMMAND.actuatorsOn); /* refused too: nothing changed */
    expect(system.state.refused).toBe('exo: the actuators are off');
    horus.answer = { success: true, message: '' };
    await system.switchDevice('exo', COMMAND.actuatorsOn);
    expect(system.state.refused).toBe('');
  });
});

describe('the address of the bridge', () => {
  it('is port 8765 of the computer that served the page', () => {
    expect(bridgeUrl({ search: '', hostname: 'exo.local', protocol: 'http:' })).toBe('ws://exo.local:8765');
  });

  it('can be given in the address of the page', () => {
    const location = { search: '?bridge=ws://10.0.0.2:9000', hostname: 'x', protocol: 'http:' };
    expect(bridgeUrl(location)).toBe('ws://10.0.0.2:9000');
  });

  it('can be another port of the same computer', () => {
    expect(bridgeUrl({ search: '?bridge=9000', hostname: 'exo.local', protocol: 'http:' })).toBe('ws://exo.local:9000');
  });
});
