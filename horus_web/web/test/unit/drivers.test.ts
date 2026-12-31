/**
 * @file drivers.test.ts
 * @brief Tests of the lights of the top bar: which drivers a setup has, and how each one is.
 */

import { describe, expect, it } from 'vitest';
import { drivers } from '../../src/horus/drivers';
import type { ManagedNode, Source } from '../../src/horus/system';

const ok = (name: string, message = 'fine'): Source => ({
  name,
  level: 'ok',
  message,
});
const node = (name: string, state = 'active'): ManagedNode => ({ name, state });

describe('the drivers of a setup', () => {
  it('are the devices and the sensors, found by where they report and are brought up', () => {
    const found = drivers(
      [
        ok('/devices/exo/safety_controller'),
        ok('/devices/arm/generator_server'),
        ok('/sensors/emg'),
        ok('/human/emg'),
        ok('/horus/session'),
        ok('controller_manager: Controllers Activity'),
      ],
      [node('/sensors/imus'), node('/human/imus'), node('/devices/exo/calibration')],
    );
    expect(found.map(({ kind, name }) => `${kind} ${name}`)).toEqual([
      'device arm',
      'device exo',
      'sensor emg',
      'sensor imus',
    ]);
    expect(found.every(({ light }) => light === 'ok')).toBe(true);
  });

  it('have a sensor that HORUS only starts too: nothing says how it is, until it reports itself', () => {
    const plain = { node: '/sensors/plain', lifecycle: false, buttons: [] };
    const emg = { node: '/sensors/emg', lifecycle: true, buttons: [] };
    const nodes = [node('/sensors/emg')];
    const lights = (sources: Source[]) =>
      drivers(sources, nodes, [], [], [plain, emg]).map(({ name, light }) => `${name} ${light}`);
    expect(lights([])).toEqual(['emg ok', 'plain unknown']);
    expect(lights([ok('/sensors/plain')])).toEqual(['emg ok', 'plain ok']);
  });

  it('are none without a setup', () => {
    expect(drivers([], [])).toEqual([]);
  });
});

describe('the light of a driver', () => {
  const device = [ok('/devices/exo/safety_controller', 'idle'), ok('/devices/exo/generator_server')];

  it('is green when every part works, and says what a part reports', () => {
    expect(drivers(device, [node('/devices/exo/generator_server')])).toEqual([
      {
        name: 'exo',
        kind: 'device',
        light: 'ok',
        says: '/devices/exo/safety_controller: idle',
      },
    ]);
  });

  it('is grey for a device that the operator switched off, or whose actuators are off, whatever its parts say', () => {
    const silent: Source = { name: '/devices/exo/safety_controller', level: 'silent', message: 'nothing' };
    expect(drivers([silent], [], ['exo'])).toEqual([
      { name: 'exo', kind: 'device', light: 'off', says: 'the operator switched its hardware off' },
    ]);
    expect(drivers([silent], [], [], ['exo'])).toEqual([
      { name: 'exo', kind: 'device', light: 'off', says: 'its actuators are off' },
    ]);
    expect(drivers([silent], [], [])[0].light).toBe('error');
  });

  it('is yellow when a part warns', () => {
    const warns: Source = {
      name: '/devices/exo/calibration',
      level: 'warning',
      message: 'not calibrated',
    };
    const [exo] = drivers([...device, warns], []);
    expect([exo.light, exo.says]).toEqual(['warning', '/devices/exo/calibration: not calibrated']);
  });

  it('is red when a part reports an error, whatever else is said', () => {
    const stopped: Source = {
      name: '/devices/exo/safety_controller',
      level: 'error',
      message: 'stopped',
    };
    const [exo] = drivers([stopped, device[1]], [node('/devices/exo/generator_server', 'inactive')]);
    expect([exo.light, exo.says]).toEqual(['error', '/devices/exo/safety_controller: stopped']);
  });

  it('is grey when a node of it was stopped: that it says nothing then is no error', () => {
    const silent: Source = {
      name: '/sensors/emg',
      level: 'silent',
      message: 'it does not report',
    };
    const [emg] = drivers([silent], [node('/sensors/emg', 'unconfigured')]);
    expect([emg.light, emg.says]).toEqual(['off', '/sensors/emg is unconfigured']);
  });

  it('is red when a part stopped reporting although its nodes are active, and when a node is gone', () => {
    const silent: Source = {
      name: '/sensors/emg',
      level: 'silent',
      message: 'it does not report',
    };
    expect(drivers([silent], [node('/sensors/emg')])[0].light).toBe('error');
    const [gone] = drivers([], [node('/sensors/imus', 'no answer')]);
    expect([gone.light, gone.says]).toEqual(['error', '/sensors/imus is gone']);
  });
});
