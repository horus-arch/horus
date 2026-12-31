/**
 * @file setups.test.ts
 * @brief Tests of what the page makes of the launcher: the setups, the one that runs, and the requests.
 */

import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { NOBODY, Setups } from '../../src/horus/setups';
import { System } from '../../src/horus/system';
import { fake } from './fake';
import type { Fake } from './fake';

/** The state of a launcher with two setups, of which none runs. */
const idle = {
  setups: ['exo', 'faults'],
  titles: ['Simulated exoskeleton', 'Simulated exoskeleton that can fail'],
  descriptions: ['The simulated device.', 'The same, and it can fail.'],
  status: 0,
  setup: '',
  message: '',
};

let horus: Fake;
let setups: Setups;
let time: number;

beforeEach(() => {
  vi.useFakeTimers();
  horus = fake();
  time = 0;
  setups = new Setups(horus.bridge, () => time);
  setups.start();
  horus.connect(true);
});

afterEach(() => {
  setups.end();
  vi.useRealTimers();
});

describe('the launcher', () => {
  it('is not known until it speaks', () => {
    expect(setups.state.known).toBe(false);
    horus.say('/horus/launcher/state', idle);
    expect(setups.state.known).toBe(true);
    expect(setups.state.setups[1]).toEqual({
      name: 'faults',
      title: 'Simulated exoskeleton that can fail',
      description: 'The same, and it can fail.',
    });
    expect(setups.state.status).toBe('none');
  });

  it('says which setup runs, and why one failed', () => {
    horus.say('/horus/launcher/state', { ...idle, status: 2, setup: 'exo' });
    expect([setups.state.status, setups.state.setup]).toEqual(['running', 'exo']);
    horus.say('/horus/launcher/state', { ...idle, status: 4, setup: 'exo', message: 'it ended by itself' });
    expect([setups.state.status, setups.state.message]).toEqual(['failed', 'it ended by itself']);
  });

  it('remembers the setup that it stopped, until another one starts or the launcher is new', () => {
    horus.say('/horus/launcher/state', { ...idle, status: 2, setup: 'exo' });
    expect(setups.state.stopped).toBe('');
    horus.say('/horus/launcher/state', { ...idle, status: 3, setup: 'exo' });
    horus.say('/horus/launcher/state', idle);
    expect([setups.state.status, setups.state.stopped]).toEqual(['none', 'exo']);
    horus.say('/horus/launcher/state', { ...idle, status: 1, setup: 'faults' });
    expect(setups.state.stopped).toBe('');

    horus.say('/horus/launcher/state', { ...idle, status: 3, setup: 'faults' });
    time = 4000;
    setups.check();
    expect(setups.state.stopped).toBe('');
  });

  it('is not known any more when it goes silent', () => {
    horus.say('/horus/launcher/state', { ...idle, status: 2, setup: 'exo' });
    time = 3000;
    setups.check();
    expect(setups.state.known).toBe(true);
    time = 4000;
    setups.check();
    expect([setups.state.known, setups.state.status, setups.state.setup]).toEqual([false, 'none', '']);
  });
});

describe('a request', () => {
  it('starts a setup by its name', async () => {
    horus.answers['/horus/launcher/start'] = { success: true, message: '' };
    expect(await setups.run('exo')).toBe(true);
    expect(horus.called[0]).toEqual(['/horus/launcher/start', { setup: 'exo', subject: '', create: false }]);
  });

  it('starts a setup for a subject, who can be new', async () => {
    horus.answers['/horus/launcher/start'] = { success: true, message: '' };
    await setups.run('exo', 'S03', true);
    expect(horus.called[0]).toEqual(['/horus/launcher/start', { setup: 'exo', subject: 'S03', create: true }]);
  });

  it('finds the subjects of every setup before one runs', async () => {
    horus.say('/horus/launcher/state', idle);
    horus.answers['/horus/launcher/list_subjects'] = { subjects: ['S01', 'S02'], selected: 'S02', message: '' };
    await setups.findPeople();
    expect(horus.called.map((call) => call[1])).toEqual([{ setup: 'exo' }, { setup: 'faults' }]);
    expect(setups.state.people.exo).toEqual({ list: ['S01', 'S02'], last: 'S02', problem: '' });

    horus.answers['/horus/launcher/list_subjects'] = { subjects: [], selected: '', message: 'its own launch file' };
    await setups.findPeople();
    expect(setups.state.people.exo).toEqual({ list: [], last: NOBODY, problem: 'its own launch file' });
    horus.answers['/horus/launcher/list_subjects'] = new Error('no answer');
    await setups.findPeople();
    expect(setups.state.people).toEqual({});
  });

  it('shows why the launcher refused', async () => {
    horus.answers['/horus/launcher/stop'] = { success: false, message: 'a device may move: stop the protocol first' };
    expect(await setups.stop()).toBe(false);
    expect(setups.state.refused).toBe('a device may move: stop the protocol first');
    horus.answers['/horus/launcher/stop'] = { success: true, message: '' };
    expect(await setups.stop()).toBe(true);
    expect(setups.state.refused).toBe('');
  });
});

describe('what the old setup said', () => {
  it('is forgotten, so that its parts are not shown as silent', () => {
    const system = new System(horus.bridge, () => time);
    system.start();
    horus.say('/horus/supervisor/state', {
      mode: 1,
      may_move: [],
      cause: 6,
      reason: 'ready',
      tree: '',
      operator_connected: true,
      faults: [],
      waiting: [],
      warnings: [],
      protocols: ['Home'],
    });
    horus.say('/diagnostics', { status: [{ level: 0, name: '/human/emg', message: 'fine' }] });
    horus.say('/horus/session/state', { subject: 'S01', trial: '', protocol: '', folder: '', ready: true });
    expect(system.state.sources.length).toBe(1);
    system.forget();
    expect(system.state.sources).toEqual([]);
    expect(system.state.supervisor).toBeNull();
    expect(system.state.session).toBeNull();
    expect(system.state.mode).toBe('SILENT');
    time = 5000;
    system.check();
    expect(system.state.sources).toEqual([]);
    system.end();
  });
});
