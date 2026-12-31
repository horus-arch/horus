/**
 * @file subjects.ts
 * @brief The subjects, and the body measurements of the selected one, kept up to date for the page.
 *
 * The session keeps the subjects and selects one. The node of the body model reads the measurements of the
 * selected subject from its file, says what it made of them, and writes new ones on request.
 */

import { reactive } from 'vue';
import { Bridge } from '../ros/bridge';
import type { Message } from '../ros/bridge';

/** How far a joint of the subject goes, as `horus_msgs/JointLimits`. */
export interface JointLimits {
  joint: string /**< its name, such as right_knee_sagittal */;
  min: number /**< [rad]; NaN: not known */;
  max: number /**< [rad]; NaN: not known */;
  min_given: boolean /**< min was written for this subject; else it is the one of a normal person */;
  max_given: boolean /**< the same for max */;
}

/** The body of the selected subject, as `horus_msgs/BodyState`. */
export interface Body {
  subject: string;
  proportions: string /**< table used for what was not measured */;
  tables: string[] /**< the tables that can be chosen */;
  measurements: Record<string, number> /**< by the names of `human_msgs/Anthropometrics`; 0: not measured */;
  estimated: string[] /**< the parts of the body that are taken from the table */;
  height: number /**< of the body that is shown [m] */;
  mass: number /**< of the body that is shown [kg] */;
  limits: JointLimits[] /**< of the joints for which the subject or the table has one */;
  problem: string /**< why the file of the subject cannot be used, empty if it can */;
}

/** What the page shows about subjects. */
export interface SubjectsState {
  list: string[] /**< the names of the subjects, sorted */;
  known: boolean /**< the list was read at least once */;
  body: Body | null /**< null until the body model says something */;
  refused: string /**< why the last request was refused, empty if it was not */;
}

/** The answer of a service that says whether it did what was asked. */
interface Answer {
  success: boolean;
  message: string;
}

/** Follows the subjects and the body of the selected one, and changes them on request. */
export class Subjects {
  /** What the page shows. */
  readonly state: SubjectsState = reactive({ list: [], known: false, body: null, refused: '' });

  private readonly ends: (() => void)[] = [];

  /**
   * @param bridge The connection to ROS. Somebody else connects it.
   */
  constructor(private readonly bridge: Bridge) {}

  /** Follow the body of the selected subject. */
  start(): void {
    this.ends.push(
      this.bridge.subscribe<Body & { measurements: Message }>('/human/model/state', (message) => {
        const { header: _, ...measurements } = message.measurements;
        const { subject, proportions, tables, estimated, height, mass, limits, problem } = message;
        const body = {
          subject,
          proportions,
          tables,
          measurements: measurements as Record<string, number>,
          estimated,
          height,
          mass,
          limits,
          problem,
        };
        if (JSON.stringify(body) !== JSON.stringify(this.state.body)) {
          this.state.body = body;
        }
      }),
      this.bridge.watch((connected) => {
        if (!connected) {
          this.state.body = null;
          this.state.known = false;
        }
      }),
    );
  }

  /** Stop following. */
  end(): void {
    this.ends.forEach((end) => end());
  }

  /** Forget the list and the body: for the moment a setup is stopped or another one is started. */
  forget(): void {
    this.state.body = null;
    this.state.known = false;
    this.state.list = [];
    this.state.refused = '';
  }

  /**
   * Read the list of subjects again.
   *
   * @returns Whether the session answered.
   */
  async refresh(): Promise<boolean> {
    try {
      const answer = await this.bridge.call<{ subjects: string[] }>('/horus/session/list_subjects', {});
      this.state.list = answer.subjects;
      this.state.known = true;
      return true;
    } catch {
      return false;
    }
  }

  /**
   * Select the subject of the next trials and calibrations.
   *
   * @param subject Its name; empty for no subject.
   * @param create Make the subject when it does not exist yet.
   * @returns Whether it was done. The reason of a refusal is in `state.refused`.
   */
  async select(subject: string, create = false): Promise<boolean> {
    const done = await this.ask('/horus/session/select_subject', { subject, create });
    if (done && create) {
      await this.refresh();
    }
    return done;
  }

  /**
   * Write the body measurements of the selected subject.
   *
   * @param proportions Table for what is not measured.
   * @param measurements By the names of `human_msgs/Anthropometrics`, in kilograms and meters; 0: not measured.
   * @returns Whether it was done. The reason of a refusal is in `state.refused`.
   */
  save(proportions: string, measurements: Record<string, number>): Promise<boolean> {
    const header = { stamp: { sec: 0, nanosec: 0 }, frame_id: '' };
    return this.ask('/human/model/set_measurements', { proportions, measurements: { header, ...measurements } });
  }

  /**
   * Write how far joints of the selected subject go.
   *
   * @param limits The joints that change. A side that is not given is the one of a normal person again.
   * @returns Whether it was done. The reason of a refusal is in `state.refused`.
   */
  limit(limits: JointLimits[]): Promise<boolean> {
    return this.ask('/human/model/set_joint_limits', { limits });
  }

  /**
   * Call a service that says whether it did what was asked.
   *
   * @param service Name of the service.
   * @param request The fields of the request.
   * @returns Whether it was done.
   */
  private async ask(service: string, request: Message): Promise<boolean> {
    try {
      const answer = await this.bridge.call<Answer>(service, request);
      this.state.refused = answer.success ? '' : answer.message;
      return answer.success;
    } catch (error) {
      this.state.refused = (error as Error).message;
      return false;
    }
  }
}
