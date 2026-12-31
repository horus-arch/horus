<script setup lang="ts">
/**
 * @file LimitsCard.vue
 * @brief How far each joint of the selected subject goes: as it was measured, or else as a normal person's does.
 *
 * The body model says which joints have a limit. A field that is empty has the normal one, which it shows in grey.
 */
import { Save } from '@lucide/vue';
import { computed, reactive, ref, watch } from 'vue';
import { subjects } from '../horus';
import type { Body, JointLimits } from '../horus/subjects';

const props = defineProps<{ body: Body }>();

/** The two ends of each joint, without its side, for the person who measures: the least and the most. */
const ENDS: Record<string, [string, string]> = {
  hip_sagittal: ['leg back', 'leg forward'],
  knee_sagittal: ['straight', 'bent'],
  ankle_sagittal: ['toes down', 'toes up'],
  shoulder_sagittal: ['arm back', 'arm forward and up'],
  elbow_sagittal: ['straight', 'bent'],
  elbow_transverse: ['palm up', 'palm down'],
};
const DEGREES = 180 / Math.PI;

/** The form: both sides of each joint in degrees, by its name. An empty field was not measured. */
const form = reactive<Record<string, { min: number | ''; max: number | '' }>>({});
/** A request waits for its answer. */
const busy = ref(false);
/** The last save was done, until something is changed again. */
const saved = ref(false);

/**
 * Give an angle as the page shows it.
 *
 * @param angle In radians.
 * @returns In degrees, with one digit.
 */
function degrees(angle: number): number {
  return Math.round(angle * DEGREES * 10) / 10;
}

/**
 * Give what a field shows while it is empty.
 *
 * @param angle Of the body model, in radians.
 * @param given Whether it was measured: then the normal one is not known here.
 * @returns The normal limit, or a word.
 */
function hint(angle: number, given: boolean): string {
  if (given) {
    return 'normal';
  }
  return Number.isFinite(angle) ? String(degrees(angle)) : 'none';
}

/** Fill the form with what the body model says. */
function fill(): void {
  Object.keys(form).forEach((joint) => delete form[joint]);
  for (const one of props.body.limits) {
    form[one.joint] = { min: one.min_given ? degrees(one.min) : '', max: one.max_given ? degrees(one.max) : '' };
  }
  saved.value = false;
}

/** The joints that the form has in another way than the file of the subject. */
const changed = computed(() =>
  props.body.limits.filter((one) => {
    const typed = form[one.joint];
    return (
      typed !== undefined &&
      (typed.min !== (one.min_given ? degrees(one.min) : '') || typed.max !== (one.max_given ? degrees(one.max) : ''))
    );
  }),
);

/* A change of the file by somebody else is shown, unless the operator is typing. */
watch(
  () => props.body,
  (now, before) => {
    if (changed.value.length === 0 || saved.value || now.subject !== before?.subject) {
      const done = saved.value;
      fill();
      saved.value = done;
    }
  },
  { immediate: true },
);

/** Write the joints that were changed into the file of the subject. */
async function save(): Promise<void> {
  busy.value = true;
  const limits: JointLimits[] = changed.value.map(({ joint }) => {
    const { min, max } = form[joint];
    return {
      joint,
      min: min === '' ? NaN : min / DEGREES,
      max: max === '' ? NaN : max / DEGREES,
      min_given: min !== '',
      max_given: max !== '',
    };
  });
  saved.value = await subjects.limit(limits);
  busy.value = false;
}
</script>

<template>
  <section class="card" aria-labelledby="limits-title">
    <h2 id="limits-title">How far the joints go</h2>
    <p class="hint">
      In degrees. The device keeps each joint within these limits. An empty field has the limit of a healthy adult, in
      grey. Fill in what was measured for a patient, or for a joint that is stiff or hurts. Standing and sitting down
      bend the ankle further than its normal limit, which was measured without weight on it.
    </p>
    <p v-if="body.limits.length === 0" class="hint">The table of this subject has no limits.</p>
    <form v-else class="limits" @submit.prevent="save">
      <template v-for="{ joint, min, max, min_given, max_given } in body.limits" :key="joint">
        <div class="joint">{{ joint.replace(/_/g, ' ') }}</div>
        <label v-for="(end, i) in ['min', 'max'] as const" :key="end">
          <span class="meaning">{{ ENDS[joint.replace(/^(left|right)_/, '')]?.[i] ?? end }}</span>
          <input
            v-if="form[joint]"
            v-model.number="form[joint][end]"
            class="input mono"
            type="number"
            min="-180"
            max="180"
            step="0.1"
            :aria-label="`${joint.replace(/_/g, ' ')} ${end}`"
            :placeholder="i === 0 ? hint(min, min_given) : hint(max, max_given)"
            @input="saved = false"
          />
        </label>
      </template>
      <div class="end">
        <button class="button" type="submit" :disabled="busy || changed.length === 0">
          <Save :size="16" aria-hidden="true" />
          Save
        </button>
        <button class="button" type="button" :disabled="busy || changed.length === 0" @click="fill">Undo</button>
        <span v-if="saved && changed.length === 0" class="done" role="status">Saved.</span>
      </div>
    </form>
  </section>
</template>

<style scoped>
.card {
  display: grid;
  gap: var(--space-3);
}
h2 {
  font-size: 12px;
  font-weight: 700;
  letter-spacing: 0.1em;
  text-transform: uppercase;
  color: var(--text-muted);
}
.limits {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 140px 140px;
  align-items: end;
  gap: var(--space-2) var(--space-3);
}
.joint {
  align-self: center;
}
.joint::first-letter {
  text-transform: uppercase;
}
.meaning {
  display: block;
  color: var(--text-muted);
  font-size: 12px;
}
.input {
  width: 100%;
}
.end {
  grid-column: 1 / -1;
  display: flex;
  align-items: center;
  gap: var(--space-3);
  margin-top: var(--space-2);
}
.button {
  min-height: 36px;
  padding: var(--space-1) var(--space-4);
}
.button:focus-visible {
  outline: 2px solid var(--accent);
  outline-offset: 1px;
}
.done {
  color: var(--success);
}
@media (max-width: 760px) {
  .limits {
    grid-template-columns: minmax(0, 1fr) minmax(0, 1fr);
  }
  .joint {
    grid-column: 1 / -1;
  }
}
</style>
