/**
 * @file setups.ts
 * @brief The setups that can be started, and the one that runs, kept up to date for the page.
 *
 * A setup is all the programs of one system: a device, its sensors, the supervisor. The launcher of HORUS
 * starts and stops one on request. Without a launcher, HORUS was started by hand with its setup, and the page
 * only says so.
 */

import { reactive } from 'vue';
import { Bridge } from '../ros/bridge';

/** What a setup does now, in the order of `horus_msgs/SetupState.STATUS_*`. */
export const STATUS = ['none', 'starting', 'running', 'stopping', 'failed'] as const;
/** What a setup does now. */
export type Status = (typeof STATUS)[number];

/** The launcher is silent after this time without its state, which comes once per second [ms]. */
const SILENT = 3500;
/** Time between two looks for a silent launcher [ms]. */
const CHECK = 1000;

/** What the launcher calls nobody, `horus_msgs/StartSetup.NO_SUBJECT`. An empty name is the last subject. */
export const NOBODY = 'none';

/** The subjects that a setup can be started for. */
export interface People {
  list: string[] /**< their names, sorted */;
  last: string /**< the one that was selected last, `NOBODY` if there is none */;
  problem: string /**< why the subject cannot be chosen before the start, empty if it can */;
}

/** One setup that can be started. */
export interface Setup {
  name: string;
  title: string;
  description: string;
}

/** What the page shows about setups. */
export interface SetupsState {
  known: boolean /**< a launcher speaks */;
  setups: Setup[];
  status: Status;
  setup: string /**< the one that starts, runs, stops or failed; empty if none */;
  message: string /**< what happens, or why it failed */;
  people: Record<string, People> /**< of each setup, by its name; read with `findPeople` */;
  refused: string /**< why the last request was refused, empty if it was not */;
  stopped: string /**< the setup that this launcher stopped last, until another one starts; empty if none */;
}

/** `horus_msgs/SetupState`, without its header. */
interface Message {
  setups: string[];
  titles: string[];
  descriptions: string[];
  status: number;
  setup: string;
  message: string;
}

/** Follows the launcher, and asks it to start and stop a setup. */
export class Setups {
  /** What the page shows. */
  readonly state: SetupsState = reactive({
    known: false,
    setups: [],
    status: 'none',
    setup: '',
    message: '',
    people: {},
    refused: '',
    stopped: '',
  });

  private heard = 0;
  private readonly ends: (() => void)[] = [];

  /**
   * @param bridge The connection to ROS. Somebody else connects it.
   * @param now Gives the time [ms]; only tests need to give it.
   */
  constructor(
    private readonly bridge: Bridge,
    private readonly now: () => number = () => Date.now(),
  ) {}

  /** Follow the launcher. */
  start(): void {
    const timer = setInterval(() => this.check(), CHECK);
    this.ends.push(
      this.bridge.subscribe<Message>('/horus/launcher/state', (message) => {
        this.heard = this.now();
        const setups = message.setups.map((name, i) => ({
          name,
          title: message.titles[i] ?? name,
          description: message.descriptions[i] ?? '',
        }));
        if (JSON.stringify(setups) !== JSON.stringify(this.state.setups)) {
          this.state.setups = setups;
        }
        this.state.known = true;
        this.state.status = STATUS[message.status] ?? 'none';
        if (this.state.status === 'stopping') {
          this.state.stopped = message.setup;
        } else if (this.state.status !== 'none') {
          this.state.stopped = '';
        }
        this.state.setup = message.setup;
        this.state.message = message.message;
      }),
      () => clearInterval(timer),
    );
  }

  /** Stop following. */
  end(): void {
    this.ends.forEach((end) => end());
  }

  /** Notice a launcher that went silent. */
  check(): void {
    if (this.state.known && (!this.bridge.connected || this.now() - this.heard > SILENT)) {
      this.state.known = false;
      this.state.status = 'none';
      this.state.setup = '';
      this.state.message = '';
      this.state.stopped = ''; /* the next launcher is a clean start */
    }
  }

  /** Ask for the subjects of every setup. One that is not answered is asked for again the next time. */
  async findPeople(): Promise<void> {
    for (const { name } of this.state.setups) {
      try {
        const answer = await this.bridge.call<{ subjects: string[]; selected: string; message: string }>(
          '/horus/launcher/list_subjects',
          { setup: name },
        );
        this.state.people[name] = {
          list: answer.subjects,
          last: answer.selected || NOBODY,
          problem: answer.message,
        };
      } catch {
        delete this.state.people[name];
      }
    }
  }

  /**
   * Ask the launcher to start a setup. The drivers start with what is made for the subject.
   *
   * @param setup Its name.
   * @param subject For whom: a name, `NOBODY`, or empty for the subject that was selected last.
   * @param create Make the subject when it does not exist yet.
   * @returns Whether it was accepted. The reason of a refusal is in `state.refused`.
   */
  run(setup: string, subject = '', create = false): Promise<boolean> {
    return this.ask('/horus/launcher/start', { setup, subject, create });
  }

  /**
   * Ask the launcher to stop the setup that runs.
   *
   * @returns Whether it was accepted. The reason of a refusal is in `state.refused`.
   */
  stop(): Promise<boolean> {
    return this.ask('/horus/launcher/stop', {});
  }

  /**
   * Call a service of the launcher.
   *
   * @param service Name of the service.
   * @param request The fields of the request.
   * @returns Whether it did what was asked.
   */
  private async ask(service: string, request: Record<string, unknown>): Promise<boolean> {
    try {
      const answer = await this.bridge.call<{ success: boolean; message: string }>(service, request);
      this.state.refused = answer.success ? '' : answer.message;
      return answer.success;
    } catch (error) {
      this.state.refused = (error as Error).message;
      return false;
    }
  }
}
