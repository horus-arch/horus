/**
 * @file calibrations.ts
 * @brief The calibrations of every node, kept up to date for the page, and the way to run one.
 *
 * The page knows no sensor and no calibration. Every node that has calibrations says on `/horus/calibrations`
 * which ones, for which units (a muscle, a segment, a foot), and whether each is done. A calibration is run with
 * the action `calibrate` of its node. So a new sensor or a new calibration plugin needs no change here.
 *
 * A calibration can also take values that the operator types, such as the stimulation at which a muscle first
 * contracts, found by hand with a protocol. The node names them (`fields`), and the same action carries them.
 */

import { reactive } from 'vue';
import { Bridge, GOAL_CANCELED, GOAL_SUCCEEDED } from '../ros/bridge';
import type { Goal } from '../ros/bridge';
import { numberOf } from './numbers';

/** A node is forgotten after this time without its report, which comes once per second [ms]. */
const SILENT = 3500;
/** The numbers of `action_msgs/GoalStatus` for a goal that has not ended: accepted, executing, canceling. */
const RUNS = [1, 2, 3];
/** Time between two looks for silent nodes [ms]. */
const CHECK = 1000;

/** One calibration of one unit, as `horus_msgs/Calibration`. */
export interface Unit {
  calibration: string;
  unit: string;
  calibrated: boolean;
  file: string;
  until_done: boolean /**< it collects until the operator says that it is done, not for a time */;
  fields: string[] /**< what the operator types for it; empty for a calibration that collects data */;
  values: number[] /**< the typed values in use, one per field; empty when there are none */;
}

/** The calibrations of one node, as `horus_msgs/CalibrationState`. */
export interface Report {
  node: string;
  subject: string;
  calibrations: Unit[];
}

/** A calibration that runs now on a node. */
export interface Run {
  calibration: string;
  unit: string /**< empty: every unit */;
  progress: number /**< 0 to 1, of the time to collect */;
  untilDone: boolean /**< it collects until the operator says done, and has no progress */;
}

/** How the last calibration of a node ended. */
export interface Outcome {
  calibration: string /**< empty: this page did not start it, and does not know which one it was */;
  unit: string;
  ok: boolean;
  text: string /**< the result for people, or why it did not succeed */;
}

/** What the page shows about calibrations. Each map is by the name of the node. */
export interface CalibrationsState {
  nodes: Report[] /**< sorted by name */;
  running: Record<string, Run> /**< what this page started */;
  busy: Record<string, boolean> /**< a calibration runs on the node, whoever started it */;
  outcome: Record<string, Outcome>;
  hints: Record<string, Record<string, string>> /**< by node, then by calibration: what to do while it collects */;
}

/** One saved result of a calibration of a unit. */
export interface Saved {
  file: string /**< relative to the data folder */;
  time: string /**< when it was made */;
  result: string /**< what it holds, as text */;
  used: boolean /**< the unit uses it now */;
}

/** The fields of the result of `horus_msgs/Calibrate`. */
interface Result {
  message: string;
  summary: string;
}

/**
 * Say how a calibration ended, from its result.
 *
 * @param result What the node answered, with the state of the goal.
 * @returns Whether it succeeded, and the words for people.
 */
function told(result: Result & { status: number }): { ok: boolean; text: string } {
  const ok = result.status === GOAL_SUCCEEDED;
  return { ok, text: ok ? result.summary : result.status === GOAL_CANCELED ? 'it was cancelled' : result.message };
}

/** Follows the calibrations of every node, and runs them. */
export class Calibrations {
  /** What the page shows. */
  readonly state: CalibrationsState = reactive({ nodes: [], running: {}, busy: {}, outcome: {}, hints: {} });

  private readonly seen = new Map<string, number>();
  private readonly reports = new Map<string, Report>();
  private readonly goals = new Map<string, Goal<Result>>();
  private readonly asked = new Set<string>();
  /** By node: ends the topic that says whether a calibration runs on it. */
  private readonly followed = new Map<string, () => void>();
  private readonly ends: (() => void)[] = [];

  /**
   * @param bridge The connection to ROS. Somebody else connects it.
   * @param now Gives the time [ms]; only tests need to give it.
   */
  constructor(
    private readonly bridge: Bridge,
    private readonly now: () => number = () => Date.now(),
  ) {}

  /** Follow the reports of the nodes. */
  start(): void {
    const timer = setInterval(() => this.check(), CHECK);
    this.ends.push(
      this.bridge.subscribe<Report>('/horus/calibrations', (message) => {
        const { node, subject, calibrations } = message;
        const report = {
          node,
          subject,
          calibrations: calibrations.map(({ calibration, unit, calibrated, file, until_done, fields, values }) => ({
            calibration,
            unit,
            calibrated,
            file,
            until_done: until_done ?? false,
            fields: [...(fields ?? [])],
            values: Array.from(values ?? []) /* a float64[] may come as a typed array */,
          })),
        };
        this.seen.set(node, this.now());
        this.follow(node);
        if (JSON.stringify(report) !== JSON.stringify(this.reports.get(node))) {
          this.reports.set(node, report);
          this.show();
        }
        this.learn(report);
      }),
      () => clearInterval(timer),
    );
  }

  /** Stop following. */
  end(): void {
    this.ends.forEach((end) => end());
    this.followed.forEach((end) => end());
  }

  /**
   * Follow whether a calibration runs on a node. A page that was loaded again, or a second one, knows it only from
   * here, and can then end what another page or a console started, and see how it ended.
   *
   * @param node Name of the node.
   */
  private follow(node: string): void {
    if (this.followed.has(node)) {
      return;
    }
    const end = this.bridge.subscribe<{ status_list: { status: number; goal_info: { goal_id: object } }[] }>(
      `${node}/calibrate/_action/status`,
      ({ status_list }) => {
        const runs = status_list.find(({ status }) => RUNS.includes(status));
        const began = runs !== undefined && !this.state.busy[node];
        this.state.busy[node] = runs !== undefined;
        if (began && !this.state.running[node]) {
          void this.hear(node, runs.goal_info.goal_id);
        }
      },
    );
    this.followed.set(node, end);
  }

  /**
   * Wait for the end of a calibration that this page did not start, and put its outcome into the state.
   *
   * @param node Name of the node.
   * @param goal_id Which goal of its action it is.
   */
  private async hear(node: string, goal_id: object): Promise<void> {
    const { running, outcome } = this.state;
    delete outcome[node];
    const asked = this.bridge.call<Result & { status: number }>(
      `${node}/calibrate/_action/get_result`,
      { goal_id },
      0,
    );
    const result = await asked.catch(() => undefined);
    if (result && !running[node]) {
      outcome[node] = { calibration: '', unit: '', ...told(result) };
    }
  }

  /**
   * Run a calibration and wait for its end. The progress and the outcome are put into the state.
   *
   * @param node Name of the node, e.g. `/human/emg`.
   * @param calibration Name of the calibration, from the report of the node.
   * @param unit One unit, or empty for every unit of the node.
   * @param values For a calibration whose values the operator types: one per field, for one unit. Nothing is
   * collected then.
   * @returns Whether it succeeded.
   */
  async run(node: string, calibration: string, unit = '', values: number[] = []): Promise<boolean> {
    const { running, outcome } = this.state;
    if (running[node]) {
      return false;
    }
    running[node] = { calibration, unit, progress: 0, untilDone: this.untilDone(node, calibration) };
    delete outcome[node];
    let ok = false;
    let text: string;
    let goal: Goal<Result> | undefined;
    try {
      goal = this.bridge.send<Result, { progress: number }>(
        `${node}/calibrate`,
        { calibration, unit, duration: 0, values },
        (feedback) => {
          const run = running[node];
          if (run) {
            run.progress = feedback.progress;
          }
        },
      );
      this.goals.set(node, goal);
      ({ ok, text } = told(await goal.result));
    } catch (error) {
      text = (error as Error).message;
    }
    if (this.goals.get(node) !== goal) {
      return false; /* the node was given up meanwhile, and the page already says so */
    }
    this.goals.delete(node);
    delete running[node];
    outcome[node] = { calibration, unit, ok, text };
    return ok;
  }

  /**
   * Ask a node to stop the calibration that runs, whoever started it. For one of this page the outcome then says that
   * it was cancelled.
   *
   * @param node Name of the node.
   */
  async cancel(node: string): Promise<void> {
    const goal = this.goals.get(node);
    /* no name and no time: every goal of the action, as action_msgs/CancelGoal says */
    const all = { goal_id: { uuid: new Uint8Array(16) }, stamp: { sec: 0, nanosec: 0 } };
    await (goal ? goal.cancel() : this.bridge.call(`${node}/calibrate/_action/cancel_goal`, { goal_info: all })).catch(
      () => {
        /* The outcome of the calibration tells what happened. */
      },
    );
  }

  /**
   * Say whether a calibration collects until the operator says that it is done.
   *
   * @param node Name of the node.
   * @param calibration Name of the calibration.
   * @returns What the report of the node says; false for one that it does not have.
   */
  untilDone(node: string, calibration: string): boolean {
    return (
      this.reports.get(node)?.calibrations.some((one) => one.calibration === calibration && one.until_done) ?? false
    );
  }

  /**
   * Tell a node that the calibration that collects is done: it ends with the result of what it collected. Also for
   * one that a protocol started.
   *
   * @param node Name of the node.
   * @returns Why it was refused, or nothing.
   */
  async finish(node: string): Promise<string> {
    try {
      const answer = await this.bridge.call<{ success: boolean; message: string }>(`${node}/finish`, {});
      return answer.success ? '' : answer.message;
    } catch (error) {
      return (error as Error).message;
    }
  }

  /**
   * Ask a node for the saved results of a calibration of one unit, for the selected subject.
   *
   * @param node Name of the node.
   * @param calibration Name of the calibration.
   * @param unit The unit.
   * @returns The saved results, the newest first. Fails with the reason when there is no list.
   */
  async saved(node: string, calibration: string, unit: string): Promise<Saved[]> {
    const answer = await this.bridge.call<{
      files: string[];
      times: string[];
      results: string[];
      in_use: string;
      message: string;
    }>(`${node}/list_calibrations`, { calibration, unit });
    if (answer.message) {
      throw new Error(answer.message);
    }
    return answer.files.map((file, i) => ({
      file,
      time: answer.times[i] ?? '',
      result: answer.results[i] ?? '',
      used: file === answer.in_use,
    }));
  }

  /**
   * Ask a node to use a saved result again. It stays in use until a new calibration of that unit.
   *
   * @param node Name of the node.
   * @param calibration Name of the calibration.
   * @param unit The unit.
   * @param file One of the files of `saved`.
   * @returns Why it was refused, or nothing when it is in use now.
   */
  async use(node: string, calibration: string, unit: string, file: string): Promise<string> {
    try {
      const answer = await this.bridge.call<{ success: boolean; message: string }>(`${node}/load_calibration`, {
        calibration,
        unit,
        file,
      });
      return answer.success ? '' : answer.message;
    } catch (error) {
      return (error as Error).message;
    }
  }

  /** Forget the nodes that stopped reporting, and give up a calibration that ran on one of them. */
  check(): void {
    let changed = false;
    for (const [node, time] of this.seen) {
      if (!this.bridge.connected || this.now() - time > SILENT) {
        this.seen.delete(node);
        this.reports.delete(node);
        this.followed.get(node)?.();
        this.followed.delete(node);
        delete this.state.busy[node];
        changed = true;
        const run = this.state.running[node];
        if (run) {
          /* Its result will never come: without this the buttons of the node would stay off. */
          this.goals.delete(node);
          delete this.state.running[node];
          const { calibration, unit } = run;
          this.state.outcome[node] = { calibration, unit, ok: false, text: 'the node stopped reporting' };
        }
      }
    }
    if (changed) {
      this.show();
    }
  }

  /** Put the reports into the state, sorted by the name of the node. */
  private show(): void {
    this.state.nodes = [...this.reports.values()].sort((a, b) => a.node.localeCompare(b.node));
  }

  /**
   * Ask a node once for the hint of each of its calibrations: the setting `<calibration>.hint`, which says in a
   * few words what to do while it collects.
   *
   * @param report The report of the node.
   */
  private learn(report: Report): void {
    const names = [...new Set(report.calibrations.map((one) => one.calibration))];
    const known = this.state.hints[report.node];
    if (names.length === 0 || this.asked.has(report.node) || names.every((name) => known?.[name] !== undefined)) {
      return;
    }
    this.asked.add(report.node);
    this.bridge
      .call<{ values?: { string_value?: string }[] }>(`${report.node}/get_parameters`, {
        names: names.map((name) => `${name}.hint`),
      })
      .then((answer) => {
        const hints: Record<string, string> = {};
        names.forEach((name, i) => {
          hints[name] = answer.values?.[i]?.string_value ?? '';
        });
        this.state.hints[report.node] = hints;
      })
      .catch(() => {
        /* the node does not answer yet: asked again with its next report */
      })
      .finally(() => {
        this.asked.delete(report.node);
      });
  }
}

/**
 * Read the values that the operator typed into the boxes of a unit, with a point or a comma.
 *
 * @param texts What each box has, one per field.
 * @returns The values, or null when a box is empty or has no number.
 */
export function valuesOf(texts: string[]): number[] | null {
  const values = texts.map(numberOf);
  return values.every(Number.isFinite) ? values : null;
}

/**
 * Put the calibrations of a node into groups, one per calibration, in the order of the report.
 *
 * @param report The report of the node.
 * @returns The name of each calibration with its units.
 */
export function groups(report: Report): { calibration: string; units: Unit[] }[] {
  const found: { calibration: string; units: Unit[] }[] = [];
  for (const unit of report.calibrations) {
    let group = found.find((one) => one.calibration === unit.calibration);
    if (!group) {
      group = { calibration: unit.calibration, units: [] };
      found.push(group);
    }
    group.units.push(unit);
  }
  return found;
}
