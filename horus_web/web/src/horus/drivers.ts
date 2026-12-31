/**
 * @file drivers.ts
 * @brief The drivers of a setup, each with one light: every device and every sensor.
 *
 * The page has no list of them. A driver is what reports, or is brought up, under `/devices/<name>` or
 * `/sensors/<name>`: these two places are where the contract of HORUS puts a device and a sensor.
 */

import type { ManagedNode, Sensor, Source } from './system';

/** How a driver is: it works, it warns, it has an error, it is stopped, or nothing says how it is. */
export type Light = 'ok' | 'warning' | 'error' | 'off' | 'unknown';

/** One device or sensor, as the top bar shows it. */
export interface Driver {
  name: string /**< such as `exo` or `emg` */;
  kind: 'device' | 'sensor';
  light: Light;
  says: string /**< what explains the light, for people */;
}

const PLACES = { devices: 'device', sensors: 'sensor' } as const;

/**
 * Say to which driver a name belongs.
 *
 * @param name The full name of a node or of a source, such as `/devices/exo/safety_controller`.
 * @returns The place and the name of the driver, such as `/devices/exo`; empty when it is none.
 */
function driverOf(name: string): string {
  const [, place, driver] = name.split('/');
  return name.startsWith('/') && place in PLACES && driver ? `/${place}/${driver}` : '';
}

/** What is known about one driver while its light is worked out: the worst of each kind, with its words. */
interface Found {
  error: string /**< a part reports an error, or a node does not answer */;
  stopped: string /**< a node is not active */;
  silent: string /**< a part stopped reporting */;
  warning: string /**< a part warns */;
  fine: string /**< what a part that works says */;
}

/**
 * Give the drivers of the setup, each with its light.
 *
 * Red: a part of the driver reports an error, or one of its nodes does not answer. Grey: one of its nodes is not
 * active, so it is stopped; a part that says nothing then is no error. Red again: a part stopped reporting
 * although its nodes are active. Yellow: a part warns. Green otherwise.
 *
 * Grey too, whatever its parts say: a device whose hardware or actuators are switched off. And a sensor that HORUS only
 * starts, when it does not report: nothing says how it is.
 *
 * @param sources What reports on `/diagnostics`.
 * @param nodes The nodes of the lifecycle manager, with their states.
 * @param off The devices that the operator switched off, as the supervisor says.
 * @param actuatorsOff The devices that are connected with their actuators off, as the supervisor says.
 * @param sensors The sensors of the setup, as the session says.
 * @returns The devices, then the sensors, each sorted by name.
 */
export function drivers(
  sources: Source[],
  nodes: ManagedNode[],
  off: string[] = [],
  actuatorsOff: string[] = [],
  sensors: Sensor[] = [],
): Driver[] {
  const found = new Map<string, Found>();
  const note = (name: string, kind: keyof Found, says: string): void => {
    const path = driverOf(name);
    if (path) {
      const driver = found.get(path) ?? {
        error: '',
        stopped: '',
        silent: '',
        warning: '',
        fine: '',
      };
      driver[kind] ||= says;
      found.set(path, driver);
    }
  };
  for (const { name, level, message } of sources) {
    const kind = level === 'ok' ? 'fine' : level === 'error' ? 'error' : level === 'silent' ? 'silent' : 'warning';
    note(name, kind, `${name}: ${message}`);
  }
  for (const { name, state } of nodes) {
    if (state !== 'active') {
      note(name, state === 'no answer' ? 'error' : 'stopped', `${name} is ${state === 'no answer' ? 'gone' : state}`);
    } else {
      note(name, 'fine', `${name} is active`);
    }
  }
  const unknown = sensors
    .filter(({ node, lifecycle }) => !lifecycle && !found.has(node))
    .map(({ node }): Driver => {
      const says = 'HORUS only starts it, and it does not report.';
      return { name: node.split('/')[2], kind: 'sensor', light: 'unknown', says };
    });
  return [...found.entries()]
    .map(([path, driver]): Driver => {
      const [, place, name] = path.split('/');
      const kind = PLACES[place as keyof typeof PLACES];
      if (kind === 'device' && off.includes(name)) {
        return { name, kind, light: 'off', says: 'the operator switched its hardware off' };
      }
      if (kind === 'device' && actuatorsOff.includes(name)) {
        return { name, kind, light: 'off', says: 'its actuators are off' };
      }
      if (driver.error) {
        return { name, kind, light: 'error', says: driver.error };
      }
      if (driver.stopped) {
        return { name, kind, light: 'off', says: driver.stopped };
      }
      if (driver.silent) {
        return { name, kind, light: 'error', says: driver.silent };
      }
      return driver.warning
        ? { name, kind, light: 'warning', says: driver.warning }
        : { name, kind, light: 'ok', says: driver.fine };
    })
    .concat(unknown)
    .sort((a, b) => a.kind.localeCompare(b.kind) || a.name.localeCompare(b.name));
}
