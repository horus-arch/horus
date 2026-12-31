<script setup lang="ts">
/**
 * @file SetupPage.vue
 * @brief Choose the setup, which is all the programs of one system, and the subject. Start it, stop it.
 *
 * The subject comes first: a driver reads its settings when it starts, and some are made for one person.
 *
 * While a device may move or a trial is recorded the whole screen is locked (see `locks.ts`), so the buttons
 * here do not look at the mode.
 */
import { Play, Square, TriangleAlert } from '@lucide/vue';
import { computed, reactive, ref, watch } from 'vue';
import { setups } from '../horus';
import { NOBODY } from '../horus/setups';

/** In the list of subjects: one that does not exist yet. No subject can have this name. */
const NEW = '+';

const state = setups.state;
/** The subject that is chosen for each setup, by the name of the setup. Not there: the last one. */
const chosen = reactive<Record<string, string>>({});
/** The name of a new subject, by the name of the setup. */
const names = reactive<Record<string, string>>({});
/** A request waits for its answer. */
const busy = ref(false);
/** A setup starts, runs or stops, so no other one can be started. */
const taken = computed(() => ['starting', 'running', 'stopping'].includes(state.status));
/** The title of the setup that was stopped, empty if none was since the last start. */
const stopped = computed(
  () => state.setups.find((setup) => setup.name === state.stopped)?.title ?? state.stopped,
);

/* When the launcher appears, and after a setup ended: subjects may have been made meanwhile. */
watch(
  () => [state.known, state.status, state.setups] as const,
  ([known]) => {
    if (known && !taken.value) {
      void setups.findPeople();
    }
  },
  { immediate: true },
);

/**
 * The choice of the subject of a setup.
 *
 * @param setup Its name.
 * @returns The name of a subject, `NOBODY` or `NEW`; empty when it cannot be chosen before the start.
 */
function choice(setup: string): string {
  const people = state.people[setup];
  return !people || people.problem ? '' : (chosen[setup] ?? people.last);
}

/**
 * Ask for a setup, for the subject that is chosen.
 *
 * @param setup Its name.
 */
async function start(setup: string): Promise<void> {
  busy.value = true;
  const create = choice(setup) === NEW;
  const subject = create ? (names[setup] ?? '').trim() : choice(setup);
  if (await setups.run(setup, subject, create)) {
    delete chosen[setup]; /* from now on it is the last one */
    delete names[setup];
  }
  busy.value = false;
}

/** Ask to stop the setup that runs. */
async function stop(): Promise<void> {
  busy.value = true;
  await setups.stop();
  busy.value = false;
}
</script>

<template>
  <div class="page">
    <p v-if="!state.known" class="hint">
      No launcher speaks. When HORUS was started by hand with a launch file, that is its setup, and it is stopped
      where it was started.
    </p>
    <template v-else>
      <p class="hint">
        A setup is everything of one system: the device, its sensors, the protocols. One runs at a time. It can
        be stopped when no device may move and no trial is recorded. Choose the subject first: the sensors start
        with what is made for this person.
      </p>
      <p v-if="stopped" class="warning" role="status">
        <TriangleAlert :size="18" aria-hidden="true" />
        <span>
          <b>{{ stopped }} was stopped.</b> A clean start of HORUS is strongly recommended before the next trial:
          close it in the terminal and launch it again. To start a setup without that, wait until the bar on top
          shows "No setup".
        </span>
      </p>
      <p v-if="state.setups.length === 0" class="hint">No installed package has a setup.</p>
      <ul class="list">
        <li
          v-for="setup in state.setups"
          :key="setup.name"
          class="setup"
          :class="{ 'setup--on': state.setup === setup.name && state.status !== 'none' }"
        >
          <div class="setup__text">
            <h2>{{ setup.title }}</h2>
            <p>{{ setup.description }}</p>
            <p class="mono setup__name">{{ setup.name }}</p>
            <p
              v-if="state.setup === setup.name && state.status !== 'none'"
              class="setup__status"
              :class="{ 'setup__status--failed': state.status === 'failed' }"
              role="status"
            >
              {{ state.status }}<template v-if="state.message">: {{ state.message }}</template>
            </p>
            <div v-if="choice(setup.name) && !taken" class="who">
              <label :for="`who-${setup.name}`">Subject</label>
              <select
                :id="`who-${setup.name}`"
                class="input"
                :value="choice(setup.name)"
                :disabled="busy"
                @change="chosen[setup.name] = ($event.target as HTMLSelectElement).value"
              >
                <option :value="NOBODY">No subject</option>
                <option v-for="one in state.people[setup.name]?.list" :key="one" :value="one">{{ one }}</option>
                <option :value="NEW">New subject</option>
              </select>
              <input
                v-if="choice(setup.name) === NEW"
                v-model="names[setup.name]"
                class="input mono"
                autocomplete="off"
                placeholder="S01"
                aria-label="Name of the new subject"
              />
            </div>
          </div>
          <button
            v-if="state.setup === setup.name && taken"
            class="button"
            type="button"
            :disabled="busy || state.status === 'stopping'"
            @click="stop"
          >
            <Square :size="16" aria-hidden="true" />
            Stop
          </button>
          <button
            v-else
            class="button button--go"
            type="button"
            :disabled="busy || taken || (choice(setup.name) === NEW && !names[setup.name]?.trim())"
            @click="start(setup.name)"
          >
            <Play :size="16" aria-hidden="true" />
            Start
          </button>
        </li>
      </ul>
      <p v-if="state.refused" class="refused" role="alert">Refused: {{ state.refused }}</p>
    </template>
  </div>
</template>

<style scoped>
.page {
  display: grid;
  gap: var(--space-4);
  max-width: 900px;
  margin: 0 auto;
  padding: var(--space-5);
}
.warning {
  display: flex;
  align-items: flex-start;
  gap: var(--space-3);
  padding: var(--space-3) var(--space-4);
  border-left: 3px solid var(--warning);
  background: var(--warning-muted);
  border-radius: var(--radius-sm);
}
.warning svg {
  flex: none;
  margin-top: 2px;
  color: var(--warning);
}
.list {
  list-style: none;
  display: grid;
  gap: var(--space-3);
}
.setup {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-4);
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  border-radius: var(--radius-lg);
  padding: var(--space-4) var(--space-5);
}
.setup--on {
  border-color: var(--accent);
}
.setup__text {
  display: grid;
  gap: var(--space-1);
  min-width: 0;
}
h2 {
  font-size: 16px;
  font-weight: 700;
}
.setup__name {
  color: var(--text-faint);
  font-size: 12px;
}
.setup__status {
  color: var(--accent);
  font-weight: 500;
}
.setup__status--failed {
  color: var(--danger);
}
.who {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: var(--space-2);
  margin-top: var(--space-2);
}
.input {
  max-width: 180px;
}
.button {
  padding: var(--space-2) var(--space-5);
  white-space: nowrap;
}
@media (max-width: 760px) {
  .page {
    padding: var(--space-3);
  }
  .setup {
    flex-direction: column;
    align-items: stretch;
  }
}
</style>
