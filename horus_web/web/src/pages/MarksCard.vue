<script setup lang="ts">
/**
 * @file MarksCard.vue
 * @brief Card of the screen Run: mark a moment of the trial that is recorded, and write what happened then.
 *
 * The moment counts, so one press marks it, and the text can come later: also after the trial, until the next one
 * starts. The session takes the time when the press arrives, not this page: the clock of a tablet may be another one.
 */
import { Flag } from '@lucide/vue';
import { computed, reactive, ref } from 'vue';
import { system } from '../horus';

/** The trial that is recorded, or the last one; the card is there only when the session speaks. */
const session = computed(() => system.state.session);
/** The marks, the newest first: it is the one that the operator writes about. */
const marks = computed(() => [...(session.value?.marks ?? [])].reverse());
/** What the operator types into the box of a mark, by trial and number, until it is sent. */
const entered = reactive<Record<string, string>>({});
/** Why the last press or text was not taken, empty when it was. */
const refused = ref('');

/** Mark this moment. */
async function mark(): Promise<void> {
  refused.value = await system.mark();
}

/**
 * Give the name under which the text of a mark waits: another trial has other marks with the same numbers.
 *
 * @param number The number of the mark.
 * @returns The key in `entered`.
 */
function key(number: number): string {
  return `${session.value?.folder}#${number}`;
}

/**
 * Send what was typed into the box of a mark. When it is refused, it stays in the box.
 *
 * @param number The number of the mark.
 */
async function write(number: number): Promise<void> {
  const at = key(number);
  const text = entered[at];
  if (text === undefined) {
    return;
  }
  refused.value = await system.mark(text, number);
  if (refused.value === '' && entered[at] === text) {
    delete entered[at];
  }
}
</script>

<template>
  <section class="card" aria-labelledby="marks-title">
    <h2 id="marks-title" class="card__title">Marks</h2>
    <p class="hint">
      Press when something happens, and write what it was, now or later. The marks are kept in the file of the trial and
      in its recording.
    </p>
    <div class="actions">
      <button class="button button--go" type="button" :disabled="!session?.trial" @click="mark">
        <Flag :size="16" aria-hidden="true" />
        Mark this moment
      </button>
    </div>
    <ol v-if="marks.length > 0" class="marks">
      <li v-for="one in marks" :key="key(one.number)">
        <span class="mono marks__time">{{ one.number }} at {{ one.seconds.toFixed(1) }} s</span>
        <input
          type="text"
          :aria-label="`What happened at mark ${one.number}`"
          placeholder="what happened?"
          :value="entered[key(one.number)] ?? one.text"
          @input="entered[key(one.number)] = ($event.target as HTMLInputElement).value"
          @keydown.enter.prevent="write(one.number)"
          @blur="write(one.number)"
        />
        <span v-if="key(one.number) in entered" class="hint marks__open">Enter keeps it</span>
      </li>
    </ol>
    <p v-if="refused" class="refused" role="alert">Not kept: {{ refused }}</p>
  </section>
</template>

<style scoped>
.marks {
  display: grid;
  gap: var(--space-2);
  margin: var(--space-4) 0 0;
  padding: 0;
  list-style: none;
  max-height: 260px;
  overflow-y: auto;
}
.marks li {
  display: grid;
  grid-template-columns: 110px minmax(0, 1fr);
  align-items: center;
  gap: var(--space-3);
}
.marks__time {
  font-size: 13px;
  color: var(--text-muted);
}
.marks__open {
  grid-column: 2;
  margin: 0;
}
.marks input {
  min-height: 36px;
  padding: 0 var(--space-3);
  background: var(--bg);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  color: var(--text);
}
</style>
