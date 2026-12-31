<script setup lang="ts">
/**
 * @file SubjectsPage.vue
 * @brief Choose or make the subject, and fill in the body measurements and the joint limits of the selected one.
 *
 * The fields of the measurements are the ones that the body model sends, so a new measurement appears here by
 * itself. The page only knows how to explain the ones of today.
 */
import { Check, Plus, Save, UserRound } from '@lucide/vue';
import { computed, onMounted, onUnmounted, reactive, ref, watch } from 'vue';
import { subjects, system } from '../horus';
import LimitsCard from './LimitsCard.vue';

const state = subjects.state;
const selected = computed(() => system.state.session?.subject ?? '');
const body = computed(() => (state.body && state.body.subject === selected.value ? state.body : null));

/** What each measurement is, for the person who measures. */
const MEANING: Record<string, string> = {
  mass: 'with clothes, without shoes',
  height: 'floor to the top of the head, without shoes',
  shoulder_height: 'floor to the tip of the shoulder',
  hip_height: 'floor to the outer hip bone',
  knee_height: 'floor to the outer side of the knee joint',
  ankle_height: 'floor to the outer ankle bone',
  shoulder_width: 'tip of the shoulder to tip of the shoulder',
  hip_width: 'between the two front hip bones',
  arm_span: 'fingertip to fingertip, arms out to the sides',
  elbow_span: 'elbow to elbow, arms out to the sides',
  wrist_span: 'wrist to wrist, arms out to the sides',
  foot_length: 'heel to the longest toe',
  foot_width: 'widest part of the foot',
  sole_thickness: 'height that the shoes add',
};

/** A new name that the operator types. */
const name = ref('');
/** A request waits for its answer. */
const busy = ref(false);
/** The last save was done, until something is changed again. */
const saved = ref(false);
/**
 * The form: the table, and every measurement as the operator sees it, in kilograms and centimeters. A field
 * that is empty is not measured.
 */
const form = reactive<{ proportions: string; values: Record<string, number | ''> }>({
  proportions: '',
  values: {},
});

/**
 * Say whether a measurement is a mass. Every other one is a length.
 *
 * @param field Name of the measurement.
 * @returns Whether it is in kilograms; the lengths are shown in centimeters.
 */
function isMass(field: string): boolean {
  return field === 'mass';
}

/** Fill the form with what the body model says about the selected subject. */
function fill(): void {
  const now = body.value;
  form.proportions = now?.proportions ?? '';
  form.values = {};
  for (const [field, value] of Object.entries(now?.measurements ?? {})) {
    form.values[field] = value > 0 ? Math.round(value * (isMass(field) ? 1 : 100) * 10) / 10 : '';
  }
  saved.value = false;
}

/** The form holds something else than the file of the subject. */
const changed = computed(() => {
  const now = body.value;
  if (!now) {
    return false;
  }
  return (
    form.proportions !== now.proportions ||
    Object.entries(now.measurements).some(
      ([field, value]) => Math.abs((Number(form.values[field]) || 0) / (isMass(field) ? 1 : 100) - value) > 1e-4,
    )
  );
});

/* A change of the file by somebody else is shown, unless the operator is typing. */
watch(body, (now, before) => {
  if (!changed.value || now?.subject !== before?.subject) {
    fill();
  }
});

/**
 * Select a subject.
 *
 * @param subject Its name, or empty for none.
 * @param create Make it when it does not exist.
 */
async function select(subject: string, create = false): Promise<void> {
  busy.value = true;
  if ((await subjects.select(subject, create)) && create) {
    name.value = '';
  }
  busy.value = false;
}

/** Write the form into the file of the subject. */
async function save(): Promise<void> {
  busy.value = true;
  const measurements: Record<string, number> = {};
  for (const [field, value] of Object.entries(form.values)) {
    measurements[field] = (Number(value) || 0) / (isMass(field) ? 1 : 100);
  }
  saved.value = await subjects.save(form.proportions, measurements);
  busy.value = false;
}

/* The session may start after the page: ask for the list until it answers. */
let timer: ReturnType<typeof setInterval> | undefined;
onMounted(() => {
  fill();
  void subjects.refresh();
  timer = setInterval(() => {
    if (!state.known) {
      void subjects.refresh();
    }
  }, 1000);
});
onUnmounted(() => clearInterval(timer));
</script>

<template>
  <div class="page">
    <section class="card" aria-labelledby="subjects-title">
      <h2 id="subjects-title">Subjects</h2>
      <p v-if="!state.known" class="hint">
        The session does not answer yet. Before a setup runs, the subject is chosen on the screen Setup.
      </p>
      <ul v-else class="list">
        <li>
          <button
            class="subject"
            type="button"
            :class="{ 'subject--on': selected === '' }"
            :disabled="busy"
            :aria-pressed="selected === ''"
            aria-label="No subject"
            @click="select('')"
          >
            <Check v-if="selected === ''" :size="16" aria-hidden="true" />
            <span class="subject__none">No subject</span>
          </button>
        </li>
        <li v-for="subject in state.list" :key="subject">
          <button
            class="subject"
            type="button"
            :class="{ 'subject--on': selected === subject }"
            :disabled="busy"
            :aria-pressed="selected === subject"
            :aria-label="`Subject ${subject}`"
            @click="select(subject)"
          >
            <Check v-if="selected === subject" :size="16" aria-hidden="true" />
            <UserRound v-else :size="16" aria-hidden="true" />
            <span class="mono">{{ subject }}</span>
          </button>
        </li>
      </ul>

      <form class="new" @submit.prevent="select(name.trim(), true)">
        <label for="new-subject">New subject</label>
        <div class="new__row">
          <input id="new-subject" v-model="name" class="input mono" autocomplete="off" placeholder="S01" />
          <button class="button" type="submit" :disabled="busy || name.trim() === ''">
            <Plus :size="16" aria-hidden="true" />
            Create and select
          </button>
        </div>
        <p class="hint">Letters, digits, "_" and "-". Use a code, not the name of the person.</p>
      </form>
      <p v-if="state.refused" class="refused" role="alert">Refused: {{ state.refused }}</p>
    </section>

    <section class="card" aria-labelledby="body-title">
      <h2 id="body-title">Body of the subject</h2>
      <p v-if="selected === ''" class="hint">
        Without a subject the body of the table is shown, and trials and calibrations have no name.
      </p>
      <p v-else-if="!body" class="hint">The body model says nothing about {{ selected }} yet.</p>
      <template v-else>
        <p class="hint">
          Fill in what was measured. An empty field or 0 is not measured: it is estimated from the table. The height
          and the mass already give a whole body.
        </p>
        <form class="body" @submit.prevent="save">
          <label for="proportions">Table for what is not measured</label>
          <select id="proportions" v-model="form.proportions" class="input" @change="saved = false">
            <option v-for="table in body.tables" :key="table" :value="table">{{ table }}</option>
            <option v-if="!body.tables.includes(body.proportions)" :value="body.proportions">
              {{ body.proportions }}
            </option>
          </select>
          <span />

          <template v-for="(_, field) in form.values" :key="field">
            <label :for="`m-${field}`">
              {{ String(field).replace(/_/g, ' ') }}
              <span class="meaning">{{ MEANING[field] ?? '' }}</span>
            </label>
            <input
              :id="`m-${field}`"
              v-model.number="form.values[field]"
              class="input mono"
              type="number"
              min="0"
              step="0.1"
              inputmode="decimal"
              placeholder="estimated"
              @input="saved = false"
            />
            <span class="unit">{{ isMass(String(field)) ? 'kg' : 'cm' }}</span>
          </template>

          <div class="body__end">
            <button class="button" type="submit" :disabled="busy || !changed">
              <Save :size="16" aria-hidden="true" />
              Save
            </button>
            <button class="button" type="button" :disabled="busy || !changed" @click="fill">Undo</button>
            <span v-if="saved && !changed" class="done" role="status">Saved.</span>
          </div>
        </form>
        <p v-if="body.problem" class="refused" role="alert">
          The file of this subject cannot be used: {{ body.problem }}. The body of the table is shown, and no
          device starts: the joint limits of this person are not known.
        </p>
        <p v-else class="shown">
          The body that is shown: {{ body.height.toFixed(2) }} m, {{ body.mass.toFixed(1) }} kg.
          <template v-if="body.estimated.length > 0">
            From the table: {{ body.estimated.join(', ').replace(/_/g, ' ') }}.
          </template>
        </p>
      </template>
    </section>

    <LimitsCard v-if="selected !== '' && body && !body.problem" class="second" :body="body" />
  </div>
</template>

<style scoped>
.page {
  display: grid;
  grid-template-columns: minmax(260px, 1fr) minmax(0, 2fr);
  gap: var(--space-4);
  align-items: start;
  max-width: 1100px;
  margin: 0 auto;
  padding: var(--space-5);
}
.card {
  display: grid;
  gap: var(--space-3);
}
.second {
  grid-column: 2;
}
h2 {
  font-size: 12px;
  font-weight: 700;
  letter-spacing: 0.1em;
  text-transform: uppercase;
  color: var(--text-muted);
}
.list {
  list-style: none;
  display: grid;
  gap: var(--space-1);
  max-height: 340px;
  overflow-y: auto;
}
.subject {
  display: flex;
  align-items: center;
  gap: var(--space-2);
  width: 100%;
  min-height: 36px;
  padding: var(--space-1) var(--space-3);
  background: transparent;
  border: 1px solid var(--border);
  border-radius: var(--radius);
  text-align: left;
}
.subject:hover:not(:disabled) {
  border-color: var(--accent);
}
.subject--on {
  background: var(--accent-muted);
  border-color: var(--accent);
}
.subject__none {
  color: var(--text-muted);
}
.new {
  display: grid;
  gap: var(--space-2);
  padding-top: var(--space-3);
  border-top: 1px solid var(--border);
}
.new__row {
  display: flex;
  flex-wrap: wrap;
  gap: var(--space-2);
}
.new__row .input {
  flex: 1 1 120px;
}
.button:focus-visible,
.subject:focus-visible {
  outline: 2px solid var(--accent);
  outline-offset: 1px;
}
.button {
  min-height: 36px;
  padding: var(--space-1) var(--space-4);
}
.body {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 140px max-content;
  align-items: center;
  gap: var(--space-2) var(--space-3);
}
.body label {
  text-transform: capitalize;
}
.meaning {
  display: block;
  color: var(--text-muted);
  font-size: 12px;
  text-transform: none;
}
.unit {
  color: var(--text-muted);
}
.body__end {
  grid-column: 1 / -1;
  display: flex;
  align-items: center;
  gap: var(--space-3);
  margin-top: var(--space-2);
}
.done {
  color: var(--success);
}
.shown {
  color: var(--text-muted);
}
@media (max-width: 760px) {
  .page {
    grid-template-columns: minmax(0, 1fr);
    padding: var(--space-3);
  }
  .second {
    grid-column: 1;
  }
}
</style>
