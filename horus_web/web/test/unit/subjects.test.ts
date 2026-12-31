/**
 * @file subjects.test.ts
 * @brief Tests of what the page makes of the subjects and of the body of the selected one.
 */

import { beforeEach, describe, expect, it } from 'vitest';
import { Subjects } from '../../src/horus/subjects';
import { fake } from './fake';
import type { Fake } from './fake';

/** The state of the body model for a subject with two measurements. */
const body = {
  header: { stamp: { sec: 1, nanosec: 0 }, frame_id: '' },
  subject: 'S01',
  proportions: 'female',
  tables: ['female', 'male'],
  measurements: { header: { stamp: { sec: 0, nanosec: 0 }, frame_id: '' }, mass: 60, height: 1.7, hip_height: 0 },
  estimated: ['upper_leg'],
  height: 1.7,
  mass: 60,
  limits: [{ joint: 'right_knee_sagittal', min: -0.03, max: 1.6, min_given: false, max_given: true }],
  problem: '',
};

let horus: Fake;
let subjects: Subjects;

beforeEach(() => {
  horus = fake();
  subjects = new Subjects(horus.bridge);
  subjects.start();
  horus.connect(true);
});

describe('the list of subjects', () => {
  it('is what the session answers', async () => {
    horus.answers['/horus/session/list_subjects'] = { subjects: ['S01', 'S02'] };
    expect(subjects.state.known).toBe(false);
    expect(await subjects.refresh()).toBe(true);
    expect(subjects.state.list).toEqual(['S01', 'S02']);
    expect(subjects.state.known).toBe(true);
  });

  it('is not known while the session does not answer, and after the connection is lost', async () => {
    horus.answers['/horus/session/list_subjects'] = new Error('the service is not there');
    expect(await subjects.refresh()).toBe(false);
    expect(subjects.state.known).toBe(false);
    horus.answers['/horus/session/list_subjects'] = { subjects: [] };
    await subjects.refresh();
    horus.connect(false);
    expect(subjects.state.known).toBe(false);
  });

  it('is read again after a subject was made', async () => {
    horus.answers['/horus/session/select_subject'] = { success: true, message: '' };
    horus.answers['/horus/session/list_subjects'] = { subjects: ['S03'] };
    expect(await subjects.select('S03', true)).toBe(true);
    expect(horus.called[0]).toEqual(['/horus/session/select_subject', { subject: 'S03', create: true }]);
    expect(subjects.state.list).toEqual(['S03']);
  });

  it('shows why a subject could not be selected', async () => {
    horus.answers['/horus/session/select_subject'] = { success: false, message: 'a trial is recorded' };
    expect(await subjects.select('S01')).toBe(false);
    expect(subjects.state.refused).toBe('a trial is recorded');
  });
});

describe('the body of the selected subject', () => {
  it('is what the body model says, with the measurements by name', () => {
    horus.say('/human/model/state', body);
    expect(subjects.state.body).toEqual({
      subject: 'S01',
      proportions: 'female',
      tables: ['female', 'male'],
      measurements: { mass: 60, height: 1.7, hip_height: 0 },
      estimated: ['upper_leg'],
      height: 1.7,
      mass: 60,
      limits: body.limits,
      problem: '',
    });
  });

  it('is written with the table and every measurement', async () => {
    horus.answers['/human/model/set_measurements'] = { success: true, message: '' };
    expect(await subjects.save('male', { mass: 80, height: 1.8 })).toBe(true);
    const [service, request] = horus.called[0];
    expect(service).toBe('/human/model/set_measurements');
    expect(request.proportions).toBe('male');
    expect(request.measurements).toMatchObject({ mass: 80, height: 1.8 });
    expect(subjects.state.refused).toBe('');
  });

  it('gets the limits of its joints, and only of those that are sent', async () => {
    horus.answers['/human/model/set_joint_limits'] = { success: true, message: '' };
    expect(await subjects.limit(body.limits)).toBe(true);
    expect(horus.called[0]).toEqual(['/human/model/set_joint_limits', { limits: body.limits }]);
  });

  it('shows why measurements were refused', async () => {
    horus.answers['/human/model/set_measurements'] = { success: false, message: 'check hip_height' };
    expect(await subjects.save('male', { hip_height: 0.9 })).toBe(false);
    expect(subjects.state.refused).toBe('check hip_height');
  });
});
