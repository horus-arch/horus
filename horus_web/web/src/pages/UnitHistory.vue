<script setup lang="ts">
/**
 * @file UnitHistory.vue
 * @brief The saved results of one calibration of one unit, and the way to use an older one again.
 */
import { onMounted, ref, watch } from 'vue';
import { calibrations } from '../horus';
import type { Saved } from '../horus/calibrations';

const props = defineProps<{
  node: string;
  calibration: string;
  unit: string;
  /** The file that the unit uses now: when it changes, the list is read again. */
  file: string;
}>();

const saved = ref<Saved[]>([]);
/** Why there is no list, or why a result could not be used. */
const problem = ref('');
const busy = ref(false);

/** Read the list from the node. */
async function read(): Promise<void> {
  try {
    saved.value = await calibrations.saved(props.node, props.calibration, props.unit);
    problem.value = '';
  } catch (error) {
    saved.value = [];
    problem.value = (error as Error).message;
  }
}

/**
 * Use a saved result again.
 *
 * @param file The file of that result.
 */
async function use(file: string): Promise<void> {
  busy.value = true;
  problem.value = await calibrations.use(props.node, props.calibration, props.unit, file);
  if (!problem.value) {
    await read();
  }
  busy.value = false;
}

/**
 * Write the time of a result without its fractions of a second.
 *
 * @param time As the file has it, e.g. `2026-12-31T10:00:00.123`.
 * @returns The date and the time, for reading.
 */
function shown(time: string): string {
  return time.replace('T', ' ').replace(/\.\d+$/, '');
}

/**
 * Write what a result holds with numbers short enough to read.
 *
 * @param result The result as the node gives it, e.g. `{maximum: 0.00035337607714869458}`.
 * @returns The same with four digits per number, without the braces around it.
 */
function brief(result: string): string {
  return result
    .replace(/^\{|\}$/g, '')
    .replace(/-?\d+\.\d+(e[-+]?\d+)?/gi, (number) => String(Number(Number(number).toPrecision(4))));
}

onMounted(read);
watch(() => props.file, read);
</script>

<template>
  <div class="history">
    <p v-if="problem" class="history__problem" role="alert">{{ problem }}</p>
    <p v-else-if="saved.length === 0" class="history__none">Nothing is saved for this subject yet.</p>
    <ul v-else class="history__list">
      <li v-for="one in saved" :key="one.file" class="history__item" :class="{ 'history__item--used': one.used }">
        <span class="mono">{{ shown(one.time) }}</span>
        <span class="history__result mono" :title="one.result">{{ brief(one.result) }}</span>
        <span v-if="one.used" class="history__used">in use</span>
        <button v-else class="history__use" type="button" :disabled="busy" @click="use(one.file)">Use</button>
      </li>
    </ul>
  </div>
</template>

<style scoped>
.history {
  grid-area: history;
  margin-top: var(--space-2);
  padding: var(--space-2) var(--space-3);
  background: var(--bg-inset);
  border-radius: var(--radius-sm);
  font-size: 12px;
}
.history__list {
  list-style: none;
  display: grid;
  gap: var(--space-1);
}
.history__item {
  display: grid;
  grid-template-columns: max-content minmax(0, 1fr) max-content;
  align-items: center;
  gap: var(--space-3);
  min-height: 26px;
  color: var(--text-muted);
}
.history__item--used {
  color: var(--text);
}
.history__result {
  overflow-wrap: anywhere;
}
.history__used {
  color: var(--success);
  font-weight: 700;
}
.history__use {
  min-height: 24px;
  padding: 0 var(--space-3);
  background: var(--bg);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  font-size: 12px;
}
.history__use:hover:not(:disabled) {
  border-color: var(--accent);
}
.history__none {
  color: var(--text-muted);
}
.history__problem {
  color: var(--danger);
}
</style>
