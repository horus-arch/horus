/**
 * @file system.ts
 * @brief What HORUS says about itself, kept up to date for the page, and the commands of the operator.
 *
 * Everything here comes from topics and services that any other program can use too: the page has no
 * way into HORUS of its own.
 */

import { reactive } from 'vue';
import { Bridge, WORK_TIMEOUT } from '../ros/bridge';
import { steady } from './ticker';
import type { Ticker } from './ticker';

/** Names of the modes, by their number in `horus_msgs/SupervisorState.MODE_*`. A missing number is not used. */
export const MODES: Readonly<Record<number, Exclude<Mode, 'SILENT'>>> = {
  0: 'INIT',
  1: 'STANDBY',
  2: 'RUN',
  4: 'RECOVERY',
  5: 'EMERGENCY_STOP',
};
/** A mode of the supervisor, or `SILENT` when it says nothing. */
export type Mode = 'INIT' | 'STANDBY' | 'RUN' | 'RECOVERY' | 'EMERGENCY_STOP' | 'SILENT';

/** Requests of `horus_msgs/SupervisorCommand`. A missing number is not used. */
export const COMMAND = {
  start: 0,
  stop: 1,
  reset: 3,
  switchOff: 4,
  switchOn: 5,
  actuatorsOn: 8,
  actuatorsOff: 9,
} as const;

/** `horus_msgs/DeviceState.STATE_MOVING`: a behavior moves the device. */
const MOVING = 3;

/** Requests of `horus_msgs/ManageLifecycleNodes` that the page sends: bring a node up, or down and disconnected. */
export const NODE = { start: 0, stop: 3 } as const;

/** The source of `/diagnostics` that says in which state every node of the setup is. */
const MANAGER = '/horus/lifecycle_manager';

/** Levels of `diagnostic_msgs/DiagnosticStatus`, and `silent` for a source that stopped reporting. */
export const LEVELS = ['ok', 'warning', 'error', 'stale', 'silent'] as const;
/** How a source is. */
export type Level = (typeof LEVELS)[number];

/** The supervisor is silent after this time without its state, which comes 20 times per second [ms]. */
const SUPERVISOR_SILENT = 1000;
/** The session is silent after this time without its state, which comes once per second [ms]. */
const SESSION_SILENT = 3500;
/** A device is silent after this time without its state, which comes 10 times per second [ms]. */
const DEVICE_SILENT = 2000;
/** A source is silent after this time without a report [ms]. */
const SOURCE_SILENT = 3000;
/** Time between two heartbeats of the page [ms]. */
const HEARTBEAT = 250;
/** Time between two messages of a stop that is not confirmed yet [ms]. */
const STOP_AGAIN = 100;
/** A stop that is not confirmed after this time is shown as such [ms]. */
const STOP_LATE = 500;
/** Time between two checks for silence [ms]. */
const CHECK = 500;

/** `horus_msgs/SupervisorState`, without its header. */
export interface Supervisor {
  mode: number;
  may_move: string[];
  cause: number;
  reason: string;
  tree: string;
  operator_connected: boolean;
  requester: string; /**< who started the protocol that runs: the name in a heartbeat */
  faults: string[];
  waiting: string[];
  warnings: string[];
  protocols: string[];
  not_recorded: string[] /**< those of them that leave no trial */;
  switched_off: string[] /**< devices whose hardware the operator switched off */;
  actuators_off: string[] /**< devices that are connected with their actuators off */;
  calibrating: string[] /**< `<node>/<calibration>` that the protocol which runs calibrates now, as a step */;
}

/** A moment of a trial that the operator marked, as `horus_msgs/Mark` without its stamp. */
export interface Mark {
  number: number; /**< 1 for the first one of the trial */
  seconds: number; /**< since the trial started [s] */
  text: string;
}

/** A service of a driver that the operator can call, as `horus_msgs/SensorButton`. */
export interface SensorButton {
  name: string;
  service: string /**< its full name; a `std_srvs/Trigger` */;
  hint: string /**< what to do for it */;
  confirm: boolean /**< ask the operator first */;
}

/** One driver of a sensor of the setup, as `horus_msgs/Sensor`. */
export interface Sensor {
  node: string /**< its full name, such as `/sensors/emg` */;
  lifecycle: boolean /**< false: HORUS only starts its program */;
  buttons: SensorButton[];
}

/** `horus_msgs/SessionState`, as far as the page reads it. */
export interface Session {
  subject: string;
  trial: string;
  protocol: string;
  folder: string;
  outcome: string /**< how the last trial ended: `completed`, `stopped`, ... */;
  problem: string /**< what the recording of that trial lacks; empty when nothing */;
  marks: Mark[] /**< of the trial that is recorded, or of the last one */;
  ready: boolean /**< the recorder waits for the next trial */;
  sensors: Sensor[] /**< of the setup, in its order; none when it has its own launch file */;
}

/** What a device does now, from `horus_msgs/DeviceState`. */
export interface Device {
  name: string;
  behavior: string /**< the behavior that moves it, empty when none does */;
  says: string /**< for people: what it does, or why it does nothing */;
}

/** What the page says of a device for each `STATE_*` of `horus_msgs/DeviceState`, when that gives no reason. */
const DOES = ['starting', 'off', 'ready', 'moving', 'stopped', 'failed', 'the actuators are off'];

/** One status of `diagnostic_msgs/DiagnosticArray`, as far as the page reads it. */
interface Status {
  level: number;
  name: string;
  message: string;
  values: { key: string; value: string }[];
}

/** One source of `/diagnostics`. */
export interface Source {
  name: string;
  level: Level;
  message: string;
}

/** A node that the lifecycle manager of the setup brings up and down. */
export interface ManagedNode {
  name: string; /**< its full name, such as `/sensors/emg` */
  state: string; /**< as the manager says it: `active`, `inactive`, `unconfigured`, ... */
}

/** Load of the computer that runs the bridge. */
export interface Computer {
  processor: number; /**< use of all processors together [%] */
  memory: number; /**< memory in use [bytes] */
  memoryTotal: number; /**< memory of the computer [bytes] */
}

/** What became of the last press of the emergency stop: HORUS stopped (or nobody pressed), not yet, or not in time. */
export type Stop = 'done' | 'sent' | 'unconfirmed';

/** The state that the page shows. */
export interface State {
  connected: boolean; /**< the bridge answers */
  mode: Mode;
  mayMove: string[]; /**< the devices that may move now; none when the supervisor is silent */
  supervisor: Supervisor | null; /**< null until the first state arrives */
  session: Session | null;
  devices: Device[]; /**< every device whose generator server speaks, sorted by name */
  needsRecording: boolean; /**< the supervisor starts no trial while the recorder is not ready */
  sources: Source[]; /**< sorted: the worst first, then by name */
  nodes: ManagedNode[]; /**< the nodes of the setup, in the order in which they are brought up */
  computer: Computer | null;
  refused: string; /**< why the last command was refused, empty if it was not */
  stop: Stop;
}

/**
 * Compare two values by what they hold.
 *
 * @param a One value.
 * @param b The other.
 * @returns Whether they hold the same.
 */
function same(a: unknown, b: unknown): boolean {
  return JSON.stringify(a) === JSON.stringify(b);
}

/** HORUS as the page sees it: the state, and what the operator can ask for. */
export class System {
  /** What the page shows. It changes only when something changed, not with every message. */
  readonly state: State = reactive({
    connected: false,
    mode: 'SILENT',
    mayMove: [],
    supervisor: null,
    session: null,
    devices: [],
    needsRecording: false,
    sources: [],
    nodes: [],
    computer: null,
    refused: '',
    stop: 'done',
  });

  private readonly stop_: (message: { source: string; pressed: boolean }) => boolean;
  private readonly beat: (message: { data: string }) => boolean;
  private pressed?: () => void;
  private supervisorSeen = 0;
  private sessionSeen = 0;
  private readonly seen = new Map<string, number>();
  private readonly reports = new Map<string, Source>();
  /** By device: when it spoke last, and what ends its subscription. */
  private readonly devices = new Map<string, { seen: number; end: () => void }>();
  /** The supervisor was asked whether a trial needs a recorder. */
  private asked = false;
  private readonly ends: (() => void)[] = [];

  /**
   * @param bridge The connection to ROS. It is connected by `start`.
   * @param now Gives the time [ms]; only tests need to give it.
   * @param ticker Starts a timer that a hidden page does not slow down; only tests need to give it.
   * @param name Who this page is, in its heartbeat, its starts and its stops. Every page needs its own.
   */
  constructor(
    readonly bridge: Bridge,
    private readonly now: () => number = () => Date.now(),
    private readonly ticker: Ticker = steady,
    readonly name = 'page',
  ) {
    this.stop_ = bridge.publisher('/horus/supervisor/estop', 'horus_msgs/msg/EmergencyStop');
    this.beat = bridge.publisher('/horus/supervisor/heartbeat', 'std_msgs/msg/String');
  }

  /** Connect, follow the state, and send the heartbeat of the page. */
  start(): void {
    const { bridge, state } = this;
    this.ends.push(
      bridge.watch((connected) => {
        state.connected = connected;
        if (connected) {
          this.forget(); /* another setup may answer now */
        } else {
          /* What came through the connection is not known any more. */
          state.session = null;
          state.computer = null;
          this.check();
        }
      }),
      bridge.subscribe<Supervisor>('/horus/supervisor/state', (message) => {
        this.supervisorSeen = this.now();
        const { mode, may_move, cause, reason, tree, operator_connected, faults, waiting, warnings, protocols } =
          message;
        const not_recorded = message.not_recorded ?? [];
        const switched_off = message.switched_off ?? [];
        const actuators_off = message.actuators_off ?? [];
        const calibrating = message.calibrating ?? [];
        const requester = message.requester ?? '';
        const next = {
          mode,
          may_move,
          cause,
          reason,
          tree,
          operator_connected,
          requester,
          faults,
          waiting,
          warnings,
          protocols,
          not_recorded,
          switched_off,
          actuators_off,
          calibrating,
        };
        if (!same(next, state.supervisor)) {
          state.supervisor = next;
        }
        state.mode = MODES[mode] ?? 'SILENT';
        if (!same(may_move, state.mayMove)) {
          state.mayMove = may_move;
        }
        void this.learn();
      }),
      bridge.subscribe<Session>('/horus/session/state', (message) => {
        this.sessionSeen = this.now();
        const { subject, trial, protocol, folder, outcome, problem, ready } = message;
        const marks = (message.marks ?? []).map(({ number, seconds, text }) => ({ number, seconds, text }));
        const sensors = (message.sensors ?? []).map(({ node, lifecycle, buttons }) => ({
          node,
          lifecycle,
          buttons: buttons.map(({ name, service, hint, confirm }) => ({ name, service, hint, confirm })),
        }));
        const next = { subject, trial, protocol, folder, outcome, problem, marks, ready, sensors };
        if (!same(next, state.session)) {
          state.session = next;
        }
      }),
      bridge.subscribe<{ status: Status[] }>('/diagnostics', (message) => {
        let changed = false;
        for (const status of message.status) {
          this.seen.set(status.name, this.now());
          if (status.name === MANAGER) {
            const nodes = status.values.map(({ key, value }) => ({ name: key, state: value }));
            if (!same(nodes, state.nodes)) {
              state.nodes = nodes;
            }
          }
          const report = { name: status.name, level: LEVELS[status.level] ?? 'error', message: status.message };
          if (!same(report, this.reports.get(status.name))) {
            this.reports.set(status.name, report);
            changed = true;
          }
        }
        if (changed) {
          this.sort();
        }
      }),
      bridge.subscribe<{ total_cpu_percent: number; used_memory: number; total_memory: number }>(
        '/foxglove_bridge/sysinfo',
        (message) => {
          state.computer = {
            processor: Math.round(message.total_cpu_percent),
            memory: message.used_memory,
            memoryTotal: message.total_memory,
          };
        },
      ),
    );
    const check = setInterval(() => this.check(), CHECK);
    this.ends.push(
      bridge.look(() => this.find()),
      this.ticker(HEARTBEAT, () => this.beat({ data: this.name })),
      () => clearInterval(check),
    );
    bridge.connect();
  }

  /** Stop following and close the connection. */
  end(): void {
    this.pressed?.();
    this.pressed = undefined;
    this.ends.forEach((end) => end());
    this.bridge.close();
  }

  /**
   * Press the emergency stop. It is a topic that the safety controllers read themselves. It is sent again until the
   * supervisor says that HORUS stopped, also over a connection that comes back meanwhile; `state.stop` says whether
   * it did. Then this page lets go of it, and the operator can reset.
   */
  emergencyStop(): void {
    if (this.pressed) {
      return;
    }
    const since = this.now();
    const send = (): void => {
      if (this.state.mode === 'EMERGENCY_STOP' && this.supervisorSeen > since) {
        this.stop_({ source: this.name, pressed: false });
        this.state.stop = 'done';
        this.pressed?.();
        this.pressed = undefined;
        return;
      }
      this.stop_({ source: this.name, pressed: true });
      this.state.stop = this.now() - since > STOP_LATE ? 'unconfirmed' : 'sent';
    };
    this.pressed = this.ticker(STOP_AGAIN, send);
    send();
  }

  /**
   * Ask the supervisor for a change of mode.
   *
   * @param command One of `COMMAND`.
   * @param protocol For a start: the protocol to run.
   * @returns Whether it was done. The reason of a refusal is in `state.refused`.
   */
  async command(command: number, protocol = ''): Promise<boolean> {
    try {
      const answer = await this.bridge.call<{ success: boolean; message: string }>('/horus/supervisor/command', {
        command,
        protocol,
        requester: this.name,
      });
      this.state.refused = answer.success ? '' : answer.message;
      return answer.success;
    } catch (error) {
      this.state.refused = (error as Error).message;
      return false;
    }
  }

  /**
   * Ask the behavior that runs on each device to end in its own way: a walk ends its step. A protocol then goes on.
   *
   * @returns Whether every device took it. The reason of a refusal is in `state.refused`.
   */
  async finish(): Promise<boolean> {
    const moving = this.state.devices.filter((device) => device.behavior !== '');
    const answers = await Promise.all(
      moving.map(async ({ name }) => {
        const service = `/devices/${name}/generator_server/finish`;
        try {
          const answer = await this.bridge.call<{ success: boolean; message: string }>(service, {});
          return answer.success ? '' : `${name}: ${answer.message}`;
        } catch (error) {
          return `${name}: ${(error as Error).message}`;
        }
      }),
    );
    this.state.refused = answers.filter((answer) => answer).join('; ');
    return this.state.refused === '';
  }

  /**
   * Say why a protocol cannot be started now, as far as the page knows it. The supervisor decides.
   *
   * @param protocol The protocol.
   * @returns The reason, empty when none is known.
   */
  against(protocol: string): string {
    const { mode, session, supervisor, needsRecording } = this.state;
    if (mode !== 'STANDBY') {
      return 'only in standby';
    }
    if (!needsRecording || supervisor?.not_recorded.includes(protocol)) {
      return '';
    }
    if (session === null) {
      return 'the session says nothing: no trial can be recorded';
    }
    return session.ready ? '' : 'the recorder is not ready';
  }

  /** Follow the state of every device that has a generator server, and forget the ones that are gone. */
  private find(): void {
    const names = new Set<string>();
    for (const { name } of this.bridge.topics()) {
      const device = /^\/devices\/([^/]+)\/generator_server\/state$/.exec(name)?.[1];
      if (device) {
        names.add(device);
      }
    }
    for (const [name, { end }] of this.devices) {
      if (!names.has(name)) {
        end();
        this.devices.delete(name);
        this.lose(name);
      }
    }
    for (const name of names) {
      if (this.devices.has(name)) {
        continue;
      }
      const topic = `/devices/${name}/generator_server/state`;
      const device = { seen: this.now(), end: () => {} };
      this.devices.set(name, device);
      device.end = this.bridge.subscribe<{ state: number; behavior: string; reason: string }>(topic, (message) => {
        device.seen = this.now();
        const { state, behavior, reason } = message;
        const says = reason || (state === MOVING && behavior ? behavior : (DOES[state] ?? '?'));
        const next = { name, behavior: state === MOVING ? behavior : '', says };
        const devices = this.state.devices;
        if (!same(next, devices.find((one) => one.name === name))) {
          const others = devices.filter((one) => one.name !== name);
          this.state.devices = [...others, next].sort((a, b) => a.name.localeCompare(b.name));
        }
      });
    }
  }

  /**
   * Take a device out of what the page shows.
   *
   * @param name Its name.
   */
  private lose(name: string): void {
    this.state.devices = this.state.devices.filter((device) => device.name !== name);
  }

  /** Ask the supervisor once whether it starts a trial without a recorder: that is a setting of the setup. */
  private async learn(): Promise<void> {
    if (this.asked) {
      return;
    }
    this.asked = true;
    try {
      const answer = await this.bridge.call<{ values?: { bool_value?: boolean }[] }>(
        '/horus/supervisor/get_parameters',
        { names: ['needs_recording'] },
      );
      this.state.needsRecording = answer.values?.[0]?.bool_value ?? false;
    } catch {
      this.asked = false; /* asked again with its next state */
    }
  }

  /**
   * Mark this moment of the trial that is recorded, or write the text of a mark.
   *
   * @param text What the operator writes; empty for the moment alone.
   * @param number The mark that gets the text; 0 for a new mark, now.
   * @returns Why it was not done, empty when it was.
   */
  async mark(text = '', number = 0): Promise<string> {
    try {
      const answer = await this.bridge.call<{ success: boolean; message: string }>('/horus/session/mark', {
        number,
        text,
      });
      return answer.success ? '' : answer.message || 'it was not done';
    } catch (error) {
      return (error as Error).message;
    }
  }

  /**
   * Ask the supervisor to switch the hardware of a device, or only its actuators. It refuses while a protocol runs.
   *
   * @param device The name of the device, such as `exo`.
   * @param command `COMMAND.switchOn`, `switchOff`, `actuatorsOn` or `actuatorsOff`.
   * @returns Why it was not done, empty when it was or is under way.
   */
  async switchDevice(device: string, command: number): Promise<string> {
    try {
      const answer = await this.bridge.call<{ success: boolean; message: string }>('/horus/supervisor/command', {
        command,
        protocol: '',
        device,
      });
      if (answer.success) this.state.refused = ''; /* it may have said that the device is off */
      return answer.success ? '' : answer.message || 'it was not done';
    } catch (error) {
      return (error as Error).message;
    }
  }

  /**
   * Ask the lifecycle manager of the setup to bring one node up or down.
   *
   * @param command One of `NODE`.
   * @param node The full name of the node.
   * @returns Why it was not done, empty when it was.
   */
  async manage(command: number, node: string): Promise<string> {
    try {
      const answer = await this.bridge.call<{ success: boolean; message: string }>(
        `${MANAGER}/manage_nodes`,
        { command, node },
        WORK_TIMEOUT,
      );
      return answer.success ? '' : answer.message || 'it was not done';
    } catch (error) {
      return (error as Error).message;
    }
  }

  /**
   * Forget what the system said: the mode, the session and every part. For the moment a setup is stopped or
   * another one is started, and for every new connection, so that nothing of the old one is shown as silent or as true.
   */
  forget(): void {
    this.supervisorSeen = 0;
    this.sessionSeen = 0;
    this.seen.clear();
    this.reports.clear();
    this.state.sources = [];
    this.state.nodes = [];
    this.state.supervisor = null;
    this.state.session = null;
    this.state.devices = [];
    this.state.needsRecording = false;
    this.asked = false; /* the next setup has its own setting */
    this.state.mode = 'SILENT';
    this.state.mayMove = [];
    this.state.refused = '';
  }

  /**
   * Find who went silent: the supervisor, the session, and the sources of the diagnostics. What a session
   * said last is not kept: a trial that it recorded when it ended would lock screens for ever.
   */
  check(): void {
    const now = this.now();
    if (!this.state.connected || now - this.supervisorSeen > SUPERVISOR_SILENT) {
      this.state.mode = 'SILENT';
      if (this.state.mayMove.length > 0) {
        this.state.mayMove = [];
      }
    }
    if (this.state.session !== null && now - this.sessionSeen > SESSION_SILENT) {
      this.state.session = null;
    }
    for (const [name, { seen }] of this.devices) {
      if (!this.state.connected || now - seen > DEVICE_SILENT) {
        this.lose(name);
      }
    }
    let changed = false;
    for (const [name, report] of this.reports) {
      const silent = !this.state.connected || now - (this.seen.get(name) ?? 0) > SOURCE_SILENT;
      if (silent && report.level !== 'silent') {
        this.reports.set(name, { name, level: 'silent', message: 'it does not report' });
        changed = true;
        if (name === MANAGER) {
          this.state.nodes = []; /* nobody says in which state they are */
        }
      }
    }
    if (changed) {
      this.sort();
    }
  }

  /** Put the sources into the state, the worst first. */
  private sort(): void {
    const rank: Record<Level, number> = { error: 0, silent: 1, stale: 2, warning: 3, ok: 4 };
    this.state.sources = [...this.reports.values()].sort(
      (a, b) => rank[a.level] - rank[b.level] || a.name.localeCompare(b.name),
    );
  }
}

/**
 * Address of the bridge. The address of the page can name it with `?bridge=`, as a whole address
 * (`ws://10.0.0.2:8765`) or as a port of the computer that served the page (`9000`). Without it, it is
 * port 8765 of that computer.
 *
 * @param location The address of the page.
 * @returns The address of the bridge.
 */
export function bridgeUrl(location: { search: string; hostname: string; protocol: string }): string {
  const asked = new URLSearchParams(location.search).get('bridge') ?? '8765';
  if (!/^\d+$/.test(asked)) {
    return asked;
  }
  return `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.hostname || 'localhost'}:${asked}`;
}
