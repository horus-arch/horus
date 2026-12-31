/**
 * @file page_check.ts
 * @brief The code of the page against a running HORUS with the simulated device, through the bridge.
 *
 * It is built into one file that `node` runs, so that a system test can use it:
 *
 *     node page_check.cjs ws://127.0.0.1:8765
 *
 * It ends with 0 when every check passed. The last check stops the heartbeat of the page and leaves
 * HORUS in an emergency stop.
 */

import { webcrypto } from 'node:crypto';
import WebSocket from 'ws';
import { Calibrations } from '../../src/horus/calibrations';
import { Inputs } from '../../src/horus/inputs';
import { Subjects } from '../../src/horus/subjects';
import { drivers } from '../../src/horus/drivers';
import { Sensors, unavailable } from '../../src/horus/sensors';
import { COMMAND, NODE, System } from '../../src/horus/system';
import type { Supervisor } from '../../src/horus/system';
import { dataOf, finishedNodes } from '../../src/horus/topics';
import { Bridge, UNKNOWN } from '../../src/ros/bridge';
import type { SocketFactory } from '../../src/ros/bridge';

/* Node 18 has no global `crypto`, which the browser has. */
(globalThis as { crypto?: unknown }).crypto ??= webcrypto;

const CAUSE_OPERATOR_LOST = 3;
/** The subject that this check makes. */
const SUBJECT = 'page_check';
/** A muscle of the simulated EMG sensor of the system tests. */
const MUSCLE = 'right_rectus_femoris';
/** Two joints of the simulated device. */
const KNEE = 'right_knee_sagittal';
const HIP = 'right_hip_sagittal';
const url = process.argv[2] ?? 'ws://127.0.0.1:8765';
const socket: SocketFactory = (address, protocols) => new WebSocket(address, protocols) as never;

let failed = 0;

/**
 * Wait.
 *
 * @param time How long [ms].
 */
function sleep(time: number): Promise<void> {
  return new Promise((resolve) => setTimeout(resolve, time));
}

/**
 * Wait until something is true.
 *
 * @param what Says whether it is true now.
 * @param timeout Longest wait [ms].
 * @returns Whether it became true within that time.
 */
async function until(what: () => boolean, timeout: number): Promise<boolean> {
  const end = Date.now() + timeout;
  while (!what()) {
    if (Date.now() > end) {
      return false;
    }
    await sleep(20);
  }
  return true;
}

/**
 * Note the result of one check.
 *
 * @param name What was checked.
 * @param passed Whether it was as it must be.
 * @param detail What was found, for the report.
 */
function check(name: string, passed: boolean, detail = ''): void {
  failed += passed ? 0 : 1;
  console.log(`${passed ? 'ok    ' : 'FAILED'} ${name}${detail ? `: ${detail}` : ''}`);
}

/**
 * Ask the bridge for a topic that it does not have.
 *
 * @returns What it answers. The page asks again when it hears this.
 */
function askForNoTopic(): Promise<string> {
  return new Promise((resolve) => {
    const link = new WebSocket(url, ['foxglove.sdk.v1']);
    const end = (says: string) => {
      link.close();
      resolve(says);
    };
    setTimeout(() => end('nothing'), 5000).unref();
    link.on('open', () => link.send('{"op": "subscribe", "subscriptions": [{"id": 1, "channelId": 999999}]}'));
    link.on('message', (data, binary) => {
      const { op, message } = (binary ? {} : JSON.parse(String(data))) as { op?: string; message?: string };
      if (op === 'status') {
        end(message ?? '');
      }
    });
  });
}

/** Run every check. */
async function main(): Promise<void> {
  const system = new System(new Bridge(url, socket));
  const { state } = system;
  system.start();

  check('the page connects to the bridge', await until(() => state.connected, 20000), url);
  const answer = await askForNoTopic();
  check('the bridge says which topic it does not know', UNKNOWN.test(answer), answer);
  check('HORUS reaches standby', await until(() => state.mode === 'STANDBY', 60000), state.mode);
  check(
    'the supervisor sees the heartbeat of the page',
    await until(() => state.supervisor?.operator_connected === true, 5000),
  );
  const safety = () => state.sources.find((source) => source.name === '/devices/exo/safety_controller');
  check('the safety controller reports', await until(() => safety()?.level === 'ok', 10000), safety()?.message);
  check(
    'the load of the computer is known',
    await until(() => (state.computer?.memoryTotal ?? 0) > 0, 5000),
    `${state.computer?.processor} %`,
  );

  /* The subjects screen: the list, a new subject, and its body measurements. */
  const subjects = new Subjects(system.bridge);
  subjects.start();
  let listed = false;
  for (let i = 0; i < 20 && !listed; i += 1) {
    listed = await subjects.refresh();
    if (!listed) {
      await sleep(500);
    }
  }
  check('the session lists the subjects', listed);
  check('a subject is made and selected', await subjects.select(SUBJECT, true), subjects.state.refused);
  check('the new subject is in the list', subjects.state.list.includes(SUBJECT), subjects.state.list.join(', '));
  check('the page shows the selected subject', await until(() => state.session?.subject === SUBJECT, 5000));
  check(
    'the body model says which measurements a subject has',
    await until(() => subjects.state.body?.subject === SUBJECT && 'knee_height' in subjects.state.body.measurements, 10000),
    Object.keys(subjects.state.body?.measurements ?? {}).length.toString(),
  );
  /* The bridge finds a service a moment after the topics of its node: ask again while it is not there. */
  let saved = false;
  for (let i = 0; i < 20 && !saved; i += 1) {
    saved = await subjects.save('female', { ...subjects.state.body?.measurements, height: 1.8, mass: 80 });
    if (!saved && !subjects.state.refused.includes('is not there')) {
      break;
    }
    if (!saved) {
      await sleep(500);
    }
  }
  check('measurements are saved', saved, subjects.state.refused);
  check(
    'the body follows them',
    await until(() => Math.abs((subjects.state.body?.height ?? 0) - 1.8) < 1e-3, 5000) &&
      subjects.state.body?.proportions === 'female',
    `${subjects.state.body?.height} m, ${subjects.state.body?.proportions}`,
  );
  const impossible = { ...subjects.state.body?.measurements, hip_height: 0.9, knee_height: 0.95 };
  check(
    'measurements that cannot be a body are refused, with the reason',
    !(await subjects.save('female', impossible)) && subjects.state.refused.includes('knee_height'),
    subjects.state.refused,
  );
  check('an unknown subject is refused', !(await subjects.select('nobody_of_this_name')), subjects.state.refused);
  subjects.end();

  /* Only the actuators go off: the device still measures, and nothing can move it. */
  const off = await system.switchDevice('exo', COMMAND.actuatorsOff);
  const areOff = () => state.supervisor?.actuators_off.join() === 'exo';
  check('the actuators go off', off === '' && (await until(areOff, 5000)), off);
  check('nothing starts then, with the reason', !(await system.command(COMMAND.start, 'Home')), state.refused);
  const on = await system.switchDevice('exo', COMMAND.actuatorsOn);
  check('and on again', on === '' && (await until(() => !state.supervisor?.actuators_off.length, 10000)), on);

  /** Wait until nothing that the page knows is against a protocol: the recorder needs a moment for each trial. */
  const ready = (protocol: string) => until(() => system.against(protocol) === '', 30000);
  check('the page lets a protocol start', await ready('Home'), system.against('Home'));
  check('a protocol starts', await system.command(COMMAND.start, 'Home'), state.refused);
  check('the mode becomes RUN', await until(() => state.mode === 'RUN', 3000), state.mode);
  check('the protocol may move the device that it names', state.mayMove.join() === 'exo', state.mayMove.join());
  check('it ends in standby', await until(() => state.mode === 'STANDBY', 30000), state.mode);

  const refused = !(await system.command(COMMAND.start, 'NoSuchProtocol'));
  check('an unknown protocol is refused, with the reason', refused && state.refused !== '', state.refused);

  /* The sensors page: what the nodes say about their calibrations, and running them. */
  const calibrations = new Calibrations(system.bridge);
  calibrations.start();
  const report = (node: string) => calibrations.state.nodes.find((one) => one.node === node);
  const done = (node: string) => report(node)?.calibrations.filter((unit) => unit.calibrated).length ?? 0;
  check(
    'every node with calibrations says its units',
    await until(() => (report('/human/emg')?.calibrations.length ?? 0) === 2, 10000) &&
      (await until(() => (report('/human/imus')?.calibrations.length ?? 0) === 8, 10000)),
    calibrations.state.nodes.map((one) => `${one.node}: ${one.calibrations.length}`).join(', '),
  );
  const envelope = dataOf('/human/emg', system.bridge.topics()).find((topic) => topic.name.endsWith('/envelope'));
  check('the data of a node is found, with its type', envelope?.type === 'human_msgs/msg/EmgArray', envelope?.type);

  const finished = () => finishedNodes(system.bridge.topics());
  check('insoles are shown without a calibration', finished().join() === '/sensors/insoles', finished().join());

  /* The buttons of the sensors: the session names them, and the driver answers. */
  const given = () => state.session?.sensors ?? [];
  check(
    'the session says the sensors of the setup',
    await until(() => given().length === 3, 5000),
    given().map((one) => one.node).join(', '),
  );
  const gyroscopes = given().find((one) => one.node === '/sensors/imus')?.buttons[0];
  const there = () => gyroscopes !== undefined && unavailable(gyroscopes, system.bridge.offered()) === '';
  check('the driver offers the service of its button', await until(there, 10000), gyroscopes?.service);
  if (gyroscopes) {
    const sensors = new Sensors(system.bridge);
    const pressed = await sensors.press('/sensors/imus', gyroscopes);
    const said = sensors.state.outcome['/sensors/imus']?.text ?? '';
    check('a button calls it, and shows the answer of the driver', pressed && said.startsWith('7 sensors'), said);
  }

  /* A device that calibrates what it measures is one more node with calibrations: the page knows nothing of it. */
  const DEVICE = '/devices/exo/calibration';
  const units = (calibration: string) =>
    report(DEVICE)?.calibrations.filter((one) => one.calibration === calibration).map((one) => one.unit) ?? [];
  check(
    'a device with calibrations appears by itself: a unit per joint, and one for a sensor that is no joint',
    (await until(() => units('torque_zero').length === 6, 10000)) &&
      units('interaction_zero').join() === 'right_thigh_interaction',
    `${units('torque_zero').length} and ${units('interaction_zero').join()}`,
  );
  const values = dataOf(DEVICE, system.bridge.topics()).find((topic) => topic.name.endsWith('/values'));
  check('its data is found, with its type', values?.type === 'control_msgs/msg/DynamicJointState', values?.type);
  check('the torques of the joints are zeroed', await calibrations.run(DEVICE, 'torque_zero'));
  check(
    'the result says the offset that the sensor of each joint has',
    calibrations.state.outcome[DEVICE]?.text.includes('right_hip_sagittal: offset 1.500') === true,
    calibrations.state.outcome[DEVICE]?.text,
  );
  check('the sensor that is no joint is zeroed', await calibrations.run(DEVICE, 'interaction_zero'));
  check(
    'its result says its offset',
    calibrations.state.outcome[DEVICE]?.text.includes('right_thigh_interaction: offset 0.700') === true,
    calibrations.state.outcome[DEVICE]?.text,
  );
  check('the device says that these values are calibrated', await until(() => done(DEVICE) === 7, 5000));

  let most = 0;
  const watch = setInterval(() => {
    most = Math.max(most, calibrations.state.running['/human/imus']?.progress ?? 0);
  }, 20);
  check('a calibration of every unit succeeds', await calibrations.run('/human/imus', 'pose'));
  clearInterval(watch);
  check('its progress was shown', most > 0.3 && most <= 1, most.toFixed(2));
  check('its result is shown', calibrations.state.outcome['/human/imus']?.text.includes('pelvis') === true);
  check('the node says that every unit is calibrated', await until(() => done('/human/imus') === 8, 5000));

  check('a calibration of one unit succeeds', await calibrations.run('/human/emg', 'mvc', MUSCLE));
  check(
    'only that unit is calibrated',
    (await until(() => done('/human/emg') === 1, 5000)) &&
      report('/human/emg')?.calibrations.find((unit) => unit.calibrated)?.unit === MUSCLE,
  );

  /* The subject of this check is selected, so the results are saved: an older one can be used again. */
  const first = (await calibrations.saved('/human/emg', 'mvc', MUSCLE).catch(() => []))[0];
  check('a saved result is listed, and is the one in use', first?.used === true, first?.file);
  await calibrations.run('/human/emg', 'mvc', MUSCLE);
  const both = await calibrations.saved('/human/emg', 'mvc', MUSCLE).catch(() => []);
  check(
    'a second calibration is listed first, and the older one stays',
    both.length === 2 && both[0].used && both[1].file === first?.file,
    both.map((one) => one.time).join(', '),
  );
  check('the older result is used again', (await calibrations.use('/human/emg', 'mvc', MUSCLE, both[1]?.file)) === '');
  check(
    'the node says that it uses the older file',
    await until(
      () => report('/human/emg')?.calibrations.find((unit) => unit.unit === MUSCLE)?.file === first?.file,
      5000,
    ),
  );
  const refusal = await calibrations.use('/human/emg', 'mvc', MUSCLE, 'not/a/file.yaml');
  check('a file that is not one of the unit is refused', refusal !== '', refusal);

  const again = calibrations.run('/human/imus', 'pose');
  await sleep(300);
  await calibrations.cancel('/human/imus');
  check(
    'a calibration can be cancelled',
    !(await again) && calibrations.state.outcome['/human/imus']?.text === 'it was cancelled',
    calibrations.state.outcome['/human/imus']?.text,
  );

  check(
    'an unknown calibration is refused',
    !(await calibrations.run('/human/imus', 'no_such_calibration')) &&
      calibrations.state.outcome['/human/imus']?.ok === false,
    calibrations.state.outcome['/human/imus']?.text,
  );
  calibrations.end();

  /* The sliders of the screen Run, while a behavior that takes inputs runs: the protocol Manual. */
  const inputs = new Inputs(system.bridge);
  inputs.start();
  const close = inputs.open();
  const exo = () => inputs.state.devices.find((device) => device.name === 'exo');
  const at = (joint: string) => exo()?.joints.find((one) => one.name === joint)?.position ?? NaN;
  check('the device is found by its topics', await until(() => exo() !== undefined, 5000));
  check(
    'in standby no behavior takes inputs, and there is no slider',
    exo()?.behavior === '' && exo()?.joints.length === 0 && !(await inputs.move('exo', KNEE, 0.8, 1)),
    exo()?.behavior,
  );
  await ready('Manual');
  check('the protocol Manual is accepted', await system.command(COMMAND.start, 'Manual'), state.refused);
  const ranged = await until(() => (exo()?.joints.length ?? 0) === 6, 5000);
  const knee = exo()?.joints.find((joint) => joint.name === KNEE);
  check(
    'its inputs are the joints, with the ranges of the description of the device',
    ranged && exo()?.behavior === 'manual' && knee?.lower === 0 && knee?.upper === 1.75 && knee?.velocity === 4,
    JSON.stringify(knee),
  );
  check('the device may move', await until(() => state.mayMove.join() === 'exo', 3000), state.mayMove.join());
  check('the page shows where a joint is', await until(() => Number.isFinite(at(KNEE)), 5000));
  const moved = await inputs.move('exo', KNEE, 0.8, 1);
  check(
    'a slider moves its joint, and its target comes from the generator server',
    moved &&
      (await until(() => Math.abs(at(KNEE) - 0.8) < 0.05, 8000)) &&
      Math.abs((exo()?.joints.find((joint) => joint.name === KNEE)?.target ?? NaN) - 0.8) < 1e-9,
    `${exo()?.problem} ${at(KNEE)}`,
  );
  const limited = await inputs.move('exo', KNEE, 3.0, 1);
  check(
    'a target beyond the range goes to the limit',
    limited && (await until(() => Math.abs(at(KNEE) - 1.75) < 0.05, 8000)),
    String(at(KNEE)),
  );
  const second = await inputs.move('exo', HIP, 0.5, 1);
  check(
    'a second slider moves its joint, and the first one stays where it went',
    second && (await until(() => Math.abs(at(HIP) - 0.5) < 0.05, 8000)) && Math.abs(at(KNEE) - 1.75) < 0.05,
    `${exo()?.problem} hip ${at(HIP)} knee ${at(KNEE)}`,
  );
  /* The marks of the trial that Manual is. */
  let marked = await system.mark();
  for (let i = 0; i < 20 && marked.includes('is not there'); i += 1) {
    await sleep(500);
    marked = await system.mark();
  }
  const marks = () => state.session?.marks ?? [];
  check('a moment is marked', marked === '' && (await until(() => marks().length === 1, 3000)), marked);
  const written = await system.mark('the knee is bent', marks()[0]?.number);
  check('its text comes later', written === '' && (await until(() => marks()[0]?.text !== '', 3000)), written);
  check('the operator stops the protocol', await system.command(COMMAND.stop), state.refused);
  check(
    'in standby the sliders are gone',
    await until(() => state.mode === 'STANDBY' && exo()?.behavior === '', 5000),
    `${state.mode} ${exo()?.behavior}`,
  );
  close();
  inputs.end();

  /* The lights of the top bar, and the buttons that start and stop one node. */
  const INSOLES = '/sensors/insoles';
  const insoles = (): string | undefined => state.nodes.find(({ name }) => name === INSOLES)?.state;
  const light = (name: string): string | undefined =>
    drivers(state.sources, state.nodes).find((driver) => driver.name === name)?.light;
  check('the manager says which nodes the setup has', await until(() => insoles() === 'active', 5000), insoles());
  const lit = drivers(state.sources, state.nodes).map(({ kind, name }) => `${kind} ${name}`);
  check(
    'every device and sensor has a light',
    ['device exo', 'sensor emg', 'sensor imus', 'sensor insoles'].every((one) => lit.includes(one)),
    lit.join(', '),
  );
  check('the light of a sensor that works is green', light('insoles') === 'ok', light('insoles'));
  const down = await system.manage(NODE.stop, INSOLES);
  const isDown = down === '' && (await until(() => insoles() === 'unconfigured', 5000));
  check('a node is stopped from its button', isDown, down || insoles());
  const grey = (await until(() => light('insoles') === 'off', 5000)) && light('emg') === 'ok';
  check('its light goes grey, and no other', grey, `${light('insoles')} ${light('emg')}`);
  const up = await system.manage(NODE.start, INSOLES);
  const isUp = up === '' && (await until(() => insoles() === 'active', 5000));
  check('it is started again from its button', isUp, up || insoles());
  check('its light is green again', await until(() => light('insoles') === 'ok', 8000), light('insoles'));
  const unknown = await system.manage(NODE.start, '/sensors/nothing');
  check('a node that the setup does not have is refused, with the reason', unknown !== '', unknown);

  await ready('Walk');
  check('a second protocol starts', await system.command(COMMAND.start, 'Walk'), state.refused);
  const behavior = () => state.devices.find(({ name }) => name === 'exo')?.behavior;
  check('the page shows the behavior that runs', await until(() => behavior() === 'walk', 15000), behavior());
  await sleep(500);
  check('the walk is asked to finish', await system.finish(), state.refused);
  check(
    'it ends its step, and the protocol goes on',
    (await until(() => behavior() === 'home', 8000)) && state.mode === 'RUN',
    `${state.mode} ${behavior()}`,
  );
  const pressed = Date.now();
  system.emergencyStop();
  check('the emergency stop is sent', system.state.stop === 'sent');
  check(
    'the mode becomes EMERGENCY_STOP',
    await until(() => state.mode === 'EMERGENCY_STOP', 2000),
    `${Date.now() - pressed} ms`,
  );
  check('the page lets go of the stop once HORUS stopped', await until(() => state.stop === 'done', 1000), state.stop);
  check('a reset is accepted', await system.command(COMMAND.reset), state.refused);
  check('HORUS is back in standby', await until(() => state.mode === 'STANDBY', 10000), state.mode);

  /* The page disappears while the device moves: the supervisor must stop everything. */
  const watcher = new Bridge(url, socket);
  let seen: Supervisor | undefined;
  watcher.subscribe<Supervisor>('/horus/supervisor/state', (message) => (seen = message));
  watcher.connect();
  await ready('Walk');
  check('a protocol starts before the page is closed', await system.command(COMMAND.start, 'Walk'), state.refused);
  await until(() => seen?.mode === 2, 3000);
  system.end();
  const lost = await until(() => seen?.mode === 5, 5000);
  check('without the page, HORUS stops', lost && seen?.cause === CAUSE_OPERATOR_LOST, seen?.reason);
  watcher.close();
}

main()
  .catch((error: Error) => check('no error', false, error.message))
  .finally(() => {
    console.log(failed === 0 ? 'every check passed' : `${failed} checks failed`);
    process.exit(failed === 0 ? 0 : 1);
  });
