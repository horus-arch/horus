/**
 * @file index.ts
 * @brief The one connection to HORUS that every part of the page uses, and what is known through it.
 */

import { reactive, watch } from 'vue';
import { Bridge } from '../ros/bridge';
import type { Topic } from '../ros/bridge';
import { Calibrations } from './calibrations';
import { Inputs } from './inputs';
import { pageName } from './page_name';
import { Sensors } from './sensors';
import { Setups } from './setups';
import { Subjects } from './subjects';
import { System, bridgeUrl } from './system';

/** HORUS as this page sees it. */
export const system = new System(new Bridge(bridgeUrl(window.location)), undefined, undefined, pageName(window));

/** The calibrations of every node. */
export const calibrations = new Calibrations(system.bridge);

/** The subjects, and the body of the selected one. */
export const subjects = new Subjects(system.bridge);

/** The setups that can be started, and the one that runs. */
export const setups = new Setups(system.bridge);

/** The inputs of the behavior that runs on each device, for the sliders of the screen Run. */
export const inputs = new Inputs(system.bridge);

/** The buttons of the sensors. Which ones there are is in the state of the session. */
export const sensors = new Sensors(system.bridge);

/** The topics that exist now, kept up to date. */
export const topics = reactive<{ list: Topic[] }>({ list: [] });

/** The type of every service that exists now, by its name, kept up to date. */
export const services = reactive<{ types: Record<string, string> }>({ types: {} });

/** Connect, and follow everything that the page shows. */
export function start(): void {
  system.bridge.look(() => {
    topics.list = system.bridge.topics();
    services.types = system.bridge.offered();
  });
  calibrations.start();
  subjects.start();
  setups.start();
  inputs.start();
  sensors.start();
  /* What a setup said is not true of the next one, and not of none. */
  watch(
    () => [setups.state.status, setups.state.setup],
    ([status]) => {
      if (status === 'none' || status === 'starting') {
        system.forget();
        subjects.forget();
        sensors.forget();
      }
    },
  );
  system.start();
}
