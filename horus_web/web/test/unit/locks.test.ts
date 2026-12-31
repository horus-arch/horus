/**
 * @file locks.test.ts
 * @brief Tests of which screens the page locks, and with which reason.
 */

import { describe, expect, it } from 'vitest';
import { locks } from '../../src/horus/locks';
import type { Seen } from '../../src/horus/locks';

/** A setup that runs and waits in standby, with a launcher. */
const ready: Seen = {
  connected: true,
  mode: 'STANDBY',
  moving: false,
  session: true,
  trial: false,
  nodes: 3,
  sensors: 2,
  setup: 'running',
};

describe('the screens', () => {
  it('are all open when a setup waits in standby', () => {
    expect(Object.values(locks(ready)).every((reason) => reason === '')).toBe(true);
  });

  it('are locked without a setup, except Setup and System', () => {
    const none: Seen = { ...ready, mode: 'SILENT', session: false, nodes: 0, sensors: 0, setup: 'none' };
    expect(locks(none)).toEqual({
      setup: '',
      subjects: 'no setup runs',
      calibration: 'no setup runs',
      run: 'no setup runs',
      system: '',
    });
    expect(locks({ ...none, setup: 'starting' }).run).toBe('the setup is starting');
  });

  it('follow the parts and not the launcher: a HORUS started by hand is open', () => {
    expect(Object.values(locks({ ...ready, setup: null })).every((reason) => reason === '')).toBe(true);
    const quiet = locks({ ...ready, setup: null, mode: 'SILENT', session: false, nodes: 0, sensors: 0 });
    expect([quiet.subjects, quiet.calibration, quiet.run]).toEqual([
      'the session says nothing',
      'no sensor and no node with calibrations',
      'the supervisor says nothing',
    ]);
  });

  it('show a part that speaks while the setup still starts', () => {
    expect(locks({ ...ready, setup: 'starting' }).run).toBe('');
  });

  it('say that the connection is gone before anything else', () => {
    const gone = locks({ ...ready, connected: false, mode: 'SILENT', session: false, nodes: 0, sensors: 0 });
    expect(gone.run).toBe('the page has no connection to HORUS');
    expect(gone.setup).toBe('');
  });
});

describe('Setup and Subjects', () => {
  it('are locked while a device may move', () => {
    for (const mode of ['RUN', 'RECOVERY'] as const) {
      const now = locks({ ...ready, mode, moving: true });
      expect([now.setup, now.subjects]).toEqual(['a device may move', 'a device may move']);
      expect([now.run, now.system]).toEqual(['', '']);
    }
  });

  it('follow what the supervisor says, not the mode: a protocol that moves no device locks nothing', () => {
    const now = locks({ ...ready, mode: 'RUN', moving: false });
    expect([now.setup, now.subjects]).toEqual(['', '']);
  });

  it('are locked while a trial is recorded, also after an emergency stop', () => {
    const now = locks({ ...ready, mode: 'EMERGENCY_STOP', trial: true });
    expect([now.setup, now.subjects]).toEqual(['a trial is recorded', 'a trial is recorded']);
  });
});

describe('Calibration', () => {
  it('is locked while a protocol runs, as every node refuses then', () => {
    for (const mode of ['RUN', 'RECOVERY'] as const) {
      expect(locks({ ...ready, mode, moving: true }).calibration).toBe('a protocol runs');
      expect(locks({ ...ready, mode, moving: false }).calibration).toBe('a protocol runs');
    }
  });

  it('is open after an emergency stop and in standby', () => {
    for (const mode of ['EMERGENCY_STOP', 'STANDBY'] as const) {
      expect(locks({ ...ready, mode, moving: false }).calibration).toBe('');
    }
  });
});
