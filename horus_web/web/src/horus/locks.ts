/**
 * @file locks.ts
 * @brief Which screens of the page cannot be used now, and why.
 *
 * A screen is locked when the part of HORUS that it shows says nothing, and the two screens that change who is
 * measured and with what are locked while a device may move or a trial is recorded. The screen Calibration is
 * locked while a protocol runs (`RUN`, `RECOVERY`), when nothing is calibrated. The menu and the screen itself both
 * ask here, so that an address typed by hand opens nothing that the menu would not.
 *
 * HORUS refuses the same requests by itself: the lock is there to make that plain, not to protect.
 */

import type { Status } from './setups';
import type { Mode } from './system';

/** The screens of the page. */
export const SCREENS = ['setup', 'subjects', 'calibration', 'run', 'system'] as const;
/** One screen of the page. */
export type ScreenName = (typeof SCREENS)[number];

/** What the page knows that decides the locks. */
export interface Seen {
  connected: boolean /**< the bridge answers */;
  mode: Mode;
  moving: boolean /**< the supervisor lets a device move */;
  session: boolean /**< the session speaks */;
  trial: boolean /**< a trial is recorded */;
  nodes: number /**< how many nodes with calibrations report */;
  sensors: number /**< how many sensors the setup has */;
  setup: Status | null /**< what the launcher does, null when no launcher speaks */;
}

/**
 * Say why a part of HORUS is not there, in the words that help most.
 *
 * @param seen What the page knows.
 * @param silent What to say when a setup runs and the part still says nothing.
 * @returns The reason.
 */
function missing(seen: Seen, silent: string): string {
  if (!seen.connected) {
    return 'the page has no connection to HORUS';
  }
  switch (seen.setup) {
    case 'none':
      return 'no setup runs';
    case 'starting':
      return 'the setup is starting';
    case 'stopping':
      return 'the setup is stopping';
    case 'failed':
      return 'the setup failed';
    default:
      return silent;
  }
}

/**
 * Say which screens are locked.
 *
 * @param seen What the page knows.
 * @returns For every screen the reason why it cannot be used now, empty when it can.
 */
export function locks(seen: Seen): Record<ScreenName, string> {
  let busy = '';
  if (seen.connected && seen.moving) {
    busy = 'a device may move';
  } else if (seen.connected && seen.trial) {
    busy = 'a trial is recorded';
  }
  const supervised = seen.mode !== 'SILENT' ? '' : missing(seen, 'the supervisor says nothing');
  const protocol = seen.mode === 'RUN' || seen.mode === 'RECOVERY' ? 'a protocol runs' : '';
  return {
    setup: busy,
    subjects: busy || (seen.session ? '' : missing(seen, 'the session says nothing')),
    calibration: seen.nodes + seen.sensors > 0 ? protocol : missing(seen, 'no sensor and no node with calibrations'),
    run: supervised,
    system: '',
  };
}
