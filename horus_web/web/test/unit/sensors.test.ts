/**
 * @file sensors.test.ts
 * @brief Tests of the sensors of a setup: how each one is said to be, and the buttons of their drivers.
 */

import { describe, expect, it } from 'vitest';
import { Sensors, howIs, unavailable } from '../../src/horus/sensors';
import { System } from '../../src/horus/system';
import type { Sensor, SensorButton } from '../../src/horus/system';
import { fake } from './fake';

const zero: SensorButton = { name: 'Zero', service: '/sensors/plain/zero', hint: 'Relax', confirm: false };
const plain: Sensor = { node: '/sensors/plain', lifecycle: false, buttons: [zero] };
const emg: Sensor = { node: '/sensors/emg', lifecycle: true, buttons: [] };

describe('the sensors of a setup', () => {
  it('come from the session, with what the setup says of their buttons', () => {
    const horus = fake();
    const system = new System(horus.bridge, () => 0, () => () => {});
    system.start();
    horus.say('/horus/session/state', { subject: '', trial: '', sensors: [plain, emg] });
    expect(system.state.session?.sensors).toEqual([plain, emg]);
    horus.say('/horus/session/state', { subject: '', trial: '' }); /* a session that does not know of them */
    expect(system.state.session?.sensors).toEqual([]);
    system.end();
  });

  it('are as their state says while they are stopped, and as they report while they work', () => {
    const silent = [{ name: '/sensors/emg', level: 'silent' as const, message: 'it does not report' }];
    const works = [{ name: '/sensors/emg', level: 'ok' as const, message: '50 messages per second' }];
    expect(howIs(emg, silent, [{ name: '/sensors/emg', state: 'unconfigured' }])).toEqual({
      level: 'off',
      says: 'unconfigured',
    });
    expect(howIs(emg, silent, [{ name: '/sensors/emg', state: 'no answer' }]).level).toBe('error');
    expect(howIs(emg, silent, [{ name: '/sensors/emg', state: 'active' }]).level).toBe('silent');
    expect(howIs(emg, works, [{ name: '/sensors/emg', state: 'active' }]).says).toBe('50 messages per second');
  });

  it('are not said to work when HORUS only starts them and they do not report', () => {
    expect(howIs(plain, [], [])).toEqual({ level: 'off', says: 'HORUS only starts it, and it does not report' });
    const works = [{ name: '/sensors/plain', level: 'ok' as const, message: 'fine' }];
    expect(howIs(plain, works, []).level).toBe('ok');
  });
});

describe('a button', () => {
  it('needs a service of the driver, of the one type that it can call', () => {
    expect(unavailable(zero, { '/sensors/plain/zero': 'std_srvs/srv/Trigger' })).toBe('');
    expect(unavailable(zero, {})).toBe('the driver has no service /sensors/plain/zero');
    expect(unavailable(zero, { '/sensors/plain/zero': 'std_srvs/srv/SetBool' })).toContain('is a std_srvs/srv/SetBool');
  });

  it('calls the service, and keeps what the driver answers', async () => {
    const horus = fake();
    const sensors = new Sensors(horus.bridge);
    horus.answers['/sensors/plain/zero'] = { success: true, message: '2000 Pa is zero now' };
    const pressed = sensors.press(plain.node, zero);
    expect(sensors.state.running).toEqual({ '/sensors/plain': 'Zero' });
    expect(await sensors.press(plain.node, zero)).toBe(false); /* one after the other */
    expect(await pressed).toBe(true);
    expect(horus.called).toEqual([['/sensors/plain/zero', {}]]);
    expect(sensors.state.running).toEqual({});
    const { button, ok, text } = sensors.state.outcome['/sensors/plain'];
    expect([button, ok, text]).toEqual(['Zero', true, '2000 Pa is zero now']);
  });

  it('shows why it was not done: the words of the driver, or that it does not answer', async () => {
    const horus = fake();
    const sensors = new Sensors(horus.bridge);
    horus.answer = { success: false, message: 'a sensor moved' };
    expect(await sensors.press(plain.node, zero)).toBe(false);
    expect(sensors.state.outcome['/sensors/plain']).toMatchObject({ button: 'Zero', ok: false, text: 'a sensor moved' });
    horus.answer = new Error('the service /sensors/plain/zero did not answer');
    expect(await sensors.press(plain.node, zero)).toBe(false);
    expect(sensors.state.outcome['/sensors/plain'].text).toContain('did not answer');
    expect(sensors.state.running).toEqual({}); /* the next one is possible */
    sensors.forget();
    expect(sensors.state.outcome).toEqual({});
  });

  it('is not said to be done any more when the program of its driver has ended', async () => {
    const horus = fake();
    const sensors = new Sensors(horus.bridge);
    sensors.start();
    const trigger = 'std_srvs/srv/Trigger';
    horus.serve({ '/sensors/plain/zero': trigger });
    horus.answer = { success: true, message: '' };
    await sensors.press(plain.node, zero);
    horus.serve({ '/sensors/plain/zero': trigger, '/another': trigger });
    expect(sensors.state.outcome['/sensors/plain']?.ok).toBe(true);
    horus.serve({ '/another': trigger });
    expect(sensors.state.outcome).toEqual({});
  });
});
