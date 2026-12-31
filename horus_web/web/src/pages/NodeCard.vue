<script setup lang="ts">
/**
 * @file NodeCard.vue
 * @brief One node that has calibrations: a button for every unit of every calibration, and its data.
 *
 * Nothing here is about a kind of sensor. The calibrations and their units come from the report of the node,
 * and the data from the topics under its name, each shown by the view of its type.
 *
 * A calibration whose values the operator types, such as a stimulation found by hand with a protocol, has a box
 * for each value in place of its button, and a button that saves them for the subject.
 */
import { Check, CircleCheck, CircleDashed, History, Play, Save, X } from '@lucide/vue';
import { computed, reactive, ref } from 'vue';
import { calibrations, system, topics } from '../horus';
import { groups, valuesOf } from '../horus/calibrations';
import type { Report, Unit } from '../horus/calibrations';
import { dataOf } from '../horus/topics';
import { viewOf } from '../views';
import UnitHistory from './UnitHistory.vue';

const props = defineProps<{ report: Report }>();

const node = computed(() => props.report.node);
const running = computed(() => calibrations.state.running[node.value]);
/** A calibration runs that this page did not start: another page or a console did, or this one was loaded again. */
const other = computed(() => running.value === undefined && calibrations.state.busy[node.value] === true);
/** Nothing else can be calibrated on this node now. */
const locked = computed(() => running.value !== undefined || other.value);
/** Some calibration of the node collects until the operator says that it is done. */
const untilDone = computed(() => props.report.calibrations.some((unit) => unit.until_done));
/** Why the node did not take the done, empty when it did. */
const refused = ref('');
const outcome = computed(() => calibrations.state.outcome[node.value]);
/** What the node says about itself on `/diagnostics`. */
const health = computed(() => system.state.sources.find((source) => source.name === node.value));
const data = computed(() => dataOf(node.value, topics.list));
/** The units whose saved results are shown, as `calibration/unit`. */
const open = reactive(new Set<string>());
/** What the operator types into the box of a value, as `calibration/unit/field`, until it is saved. */
const typing = reactive<Record<string, string>>({});
/** Why the values of a unit were not sent, as `calibration/unit`. */
const wrong = reactive<Record<string, string>>({});

/**
 * Give the text of the box of a typed value: what the operator types, else the value in use, else nothing.
 *
 * @param unit The unit.
 * @param i Place of the field.
 * @returns The text.
 */
function boxed(unit: Unit, i: number): string {
  const typed = typing[`${unit.calibration}/${unit.unit}/${unit.fields[i]}`];
  return typed ?? (unit.values[i] === undefined ? '' : String(unit.values[i]));
}

/**
 * Send the values that the operator typed for a unit: the node keeps them, and saves them for the subject.
 *
 * @param unit The unit.
 */
async function save(unit: Unit): Promise<void> {
  const key = `${unit.calibration}/${unit.unit}`;
  const values = valuesOf(unit.fields.map((_, i) => boxed(unit, i)));
  if (values === null) {
    wrong[key] = 'every box needs a number';
    return;
  }
  delete wrong[key];
  if (await calibrations.run(node.value, unit.calibration, unit.unit, values)) {
    unit.fields.forEach((field) => delete typing[`${key}/${field}`]);
  }
}

/**
 * Show or hide the saved results of a unit.
 *
 * @param key The unit, as `calibration/unit`.
 */
function toggle(key: string): void {
  if (!open.delete(key)) {
    open.add(key);
  }
}

/** Tell the node that the calibration that runs is done, and keep why it did not take it. */
async function done(): Promise<void> {
  refused.value = await calibrations.finish(node.value);
}

/**
 * Say whether a button stands for what runs now.
 *
 * @param calibration Name of the calibration of the button.
 * @param unit Unit of the button, empty for the button of all units.
 * @returns Whether that calibration runs for that unit.
 */
function runs(calibration: string, unit: string): boolean {
  const run = running.value;
  return run !== undefined && run.calibration === calibration && (run.unit === unit || run.unit === '');
}

/**
 * Write when a calibration file was made, from its name, which is its time.
 *
 * @param file Path of the file, or `not saved`, or nothing.
 * @returns The words for the page.
 */
function saved(file: string): string {
  if (!file) {
    return '';
  }
  const time = /(\d{4}-\d{2}-\d{2})_(\d{2})-(\d{2})-(\d{2})[^/]*\.yaml$/.exec(file);
  return time ? `saved ${time[1]} ${time[2]}:${time[3]}:${time[4]}` : file;
}
</script>

<template>
  <section class="card" :aria-label="node">
    <header class="card__head">
      <h2 class="mono">{{ node }}</h2>
      <span v-if="health" class="health" :class="`health--${health.level}`">{{ health.message }}</span>
    </header>

    <p v-if="report.calibrations.length === 0" class="hint">This node has no calibration, or no data yet.</p>

    <div v-for="group in groups(report)" :key="group.calibration" class="group">
      <div class="group__head">
        <h3>
          Calibration <span class="mono">{{ group.calibration }}</span>
        </h3>
        <button
          v-if="group.units.length > 1 && group.units[0].fields.length === 0"
          class="button"
          type="button"
          :disabled="locked"
          @click="calibrations.run(node, group.calibration)"
        >
          <Play :size="14" aria-hidden="true" />
          All {{ group.units.length }}
        </button>
      </div>
      <p v-if="calibrations.state.hints[node]?.[group.calibration]" class="group__hint">
        {{ calibrations.state.hints[node][group.calibration] }}
      </p>

      <ul class="units">
        <li v-for="unit in group.units" :key="unit.unit" class="unit">
          <CircleCheck v-if="unit.calibrated" :size="16" class="unit__done" aria-label="calibrated" />
          <CircleDashed v-else :size="16" class="unit__open" aria-label="not calibrated" />
          <span class="unit__name">{{ unit.unit }}</span>
          <span class="unit__file">{{ unit.calibrated ? saved(unit.file) || 'not saved' : 'not calibrated' }}</span>
          <span class="unit__buttons">
            <button
              v-if="report.subject"
              class="button button--icon"
              type="button"
              :aria-expanded="open.has(`${group.calibration}/${unit.unit}`)"
              :aria-label="`Saved results of ${unit.unit}`"
              title="Saved results"
              @click="toggle(`${group.calibration}/${unit.unit}`)"
            >
              <History :size="14" aria-hidden="true" />
            </button>
            <button
              v-if="unit.fields.length > 0"
              class="button"
              type="button"
              :disabled="locked"
              @click="save(unit)"
            >
              <Save :size="14" aria-hidden="true" />
              Save
            </button>
            <button
              v-else
              class="button"
              type="button"
              :class="{ 'button--busy': runs(group.calibration, unit.unit) }"
              :disabled="locked"
              @click="calibrations.run(node, group.calibration, unit.unit)"
            >
              <Play :size="14" aria-hidden="true" />
              Calibrate
            </button>
          </span>
          <div v-if="unit.fields.length > 0" class="unit__typed">
            <label v-for="(field, i) in unit.fields" :key="field" class="typed">
              <span class="typed__name">{{ field }}</span>
              <input
                type="text"
                inputmode="decimal"
                class="mono"
                :aria-label="`${field} of ${unit.unit}`"
                :value="boxed(unit, i)"
                :disabled="locked"
                @input="typing[`${unit.calibration}/${unit.unit}/${field}`] = ($event.target as HTMLInputElement).value"
                @keydown.enter.prevent="save(unit)"
              />
            </label>
            <span v-if="wrong[`${unit.calibration}/${unit.unit}`]" class="typed__wrong" role="alert">
              {{ wrong[`${unit.calibration}/${unit.unit}`] }}
            </span>
          </div>
          <UnitHistory
            v-if="report.subject && open.has(`${group.calibration}/${unit.unit}`)"
            :node="node"
            :calibration="group.calibration"
            :unit="unit.unit"
            :file="unit.file"
          />
        </li>
      </ul>
    </div>

    <div v-if="other" class="run" role="status">
      <span class="run__what">A calibration runs that this page did not start.</span>
      <button v-if="untilDone" class="button button--go run__done" type="button" @click="done">
        <Check :size="14" aria-hidden="true" />
        Done
      </button>
      <button class="button" type="button" @click="calibrations.cancel(node)">
        <X :size="14" aria-hidden="true" />
        Cancel
      </button>
      <span v-if="refused" class="run__what refused" role="alert">{{ refused }}</span>
    </div>
    <div v-else-if="running" class="run" role="status">
      <span class="run__what">
        <span class="mono">{{ running.calibration }}</span> of {{ running.unit || 'all' }}:
        <template v-if="running.untilDone">collecting until you say that it is done</template>
        <template v-else>{{ Math.round(running.progress * 100) }} %</template>
      </span>
      <button
        v-if="running.untilDone"
        class="button button--go run__done"
        type="button"
        @click="calibrations.finish(node)"
      >
        <Check :size="14" aria-hidden="true" />
        Done
      </button>
      <span v-else class="run__bar"><span class="run__fill" :style="{ width: `${running.progress * 100}%` }" /></span>
      <button class="button" type="button" @click="calibrations.cancel(node)">
        <X :size="14" aria-hidden="true" />
        Cancel
      </button>
    </div>
    <p v-else-if="outcome" class="outcome" :class="{ 'outcome--failed': !outcome.ok }" role="status">
      <template v-if="outcome.ok">Done. {{ outcome.text }}</template>
      <template v-else>
        <template v-if="outcome.calibration">
          <span class="mono">{{ outcome.calibration }}</span> of {{ outcome.unit || 'all' }}
        </template>
        <template v-else>The calibration</template>
        did not succeed:
        {{ outcome.text }}
      </template>
    </p>

    <div v-for="topic in data" :key="topic.name" class="signal">
      <h3 class="mono">{{ topic.name.slice(node.length + 1) }}</h3>
      <component :is="viewOf(topic.type)" :topic="topic.name" />
    </div>
  </section>
</template>

<style scoped>
.card {
  display: grid;
  gap: var(--space-4);
  align-content: start;
}
.card__head {
  display: flex;
  flex-wrap: wrap;
  align-items: baseline;
  justify-content: space-between;
  gap: var(--space-2) var(--space-4);
}
h2 {
  font-size: 15px;
  font-weight: 700;
}
h3 {
  font-size: 12px;
  font-weight: 700;
  letter-spacing: 0.06em;
  color: var(--text-muted);
  margin-bottom: var(--space-2);
}
.health {
  font-size: 12px;
  color: var(--text-muted);
}
.health--warning,
.health--stale {
  color: var(--warning);
}
.health--error,
.health--silent {
  color: var(--danger);
}
.group__head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-3);
}
.group__hint {
  color: var(--text-muted);
  font-size: 13px;
  margin-bottom: var(--space-2);
}
.group__head h3 {
  margin-bottom: 0;
  text-transform: uppercase;
}
.group__head .mono {
  text-transform: none;
}
.units {
  list-style: none;
  display: grid;
  gap: var(--space-1);
  margin-top: var(--space-2);
}
.unit {
  display: grid;
  grid-template-columns: max-content minmax(0, 1fr) max-content;
  grid-template-areas: 'mark name button' 'mark file button' 'typed typed typed' 'history history history';
  align-items: center;
  column-gap: var(--space-2);
  padding: var(--space-2) 0;
  border-top: 1px solid var(--border);
}
.unit > :first-child {
  grid-area: mark;
}
.unit__done {
  color: var(--success);
}
.unit__open {
  color: var(--text-faint);
}
.unit__name {
  grid-area: name;
  overflow-wrap: anywhere;
}
.unit__file {
  grid-area: file;
  color: var(--text-muted);
  font-size: 12px;
}
.unit__buttons {
  grid-area: button;
  display: flex;
  gap: var(--space-1);
}
/* The boxes of the values that the operator types: under the name, as many as the calibration asks for. */
.unit__typed {
  grid-area: typed;
  display: flex;
  flex-wrap: wrap;
  align-items: end;
  gap: var(--space-2) var(--space-4);
  margin-top: var(--space-2);
}
.typed {
  display: grid;
  gap: 2px;
  font-size: 12px;
  color: var(--text-muted);
}
.typed input {
  width: 128px;
  min-height: 32px;
  padding: 0 var(--space-2);
  background: var(--bg);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  color: var(--text);
  text-align: right;
}
.typed input:disabled {
  opacity: 0.45;
}
.typed__wrong {
  color: var(--danger);
  font-size: 12px;
}
.button--icon {
  padding: var(--space-1) var(--space-2);
}
.button {
  gap: var(--space-1);
  min-height: 32px;
  padding: var(--space-1) var(--space-3);
  font-size: 13px;
}
/* What runs has a line of its own: next to the bar it made the row wider than a narrow card. */
.run {
  display: grid;
  grid-template-columns: minmax(40px, 1fr) max-content;
  grid-template-areas: 'what what' 'bar cancel';
  align-items: center;
  gap: var(--space-2) var(--space-3);
}
.run__what {
  grid-area: what;
  overflow-wrap: anywhere;
}
.run__done {
  justify-self: start;
}
.run__bar {
  height: 8px;
  background: var(--bg-inset);
  border-radius: var(--radius-sm);
  overflow: hidden;
}
.run__fill {
  display: block;
  height: 100%;
  background: var(--accent);
}
.outcome {
  padding: var(--space-2) var(--space-3);
  border-left: 3px solid var(--success);
  background: var(--success-muted);
  border-radius: var(--radius-sm);
  overflow-wrap: anywhere;
}
.outcome--failed {
  border-left-color: var(--danger);
  background: var(--danger-muted);
}
.signal {
  min-width: 0;
}
</style>
