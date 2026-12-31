<script setup lang="ts">
/**
 * @file WhatIsWrong.vue
 * @brief The faults, what the supervisor waits for, and its warnings, as one card.
 */
import { computed } from 'vue';
import { system } from '../horus';

const state = system.state;
const supervisor = computed(() => state.supervisor);
const worries = computed(() => {
  const s = supervisor.value;
  return s ? s.faults.length + s.waiting.length + s.warnings.length : 0;
});
</script>

<template>
  <section class="card" aria-labelledby="wrong-title">
    <h2 id="wrong-title" class="card__title">What is wrong</h2>
    <p v-if="!supervisor || state.mode === 'SILENT'" class="hint">Not known: the supervisor says nothing.</p>
    <p v-else-if="worries === 0" class="hint">Nothing.</p>
    <ul v-else class="list">
      <li v-for="item in supervisor.faults" :key="`f-${item}`" class="list__item list__item--error">
        <span class="tag">fault</span>{{ item }}
      </li>
      <li v-for="item in supervisor.waiting" :key="`w-${item}`" class="list__item list__item--warning">
        <span class="tag">waiting for</span>{{ item }}
      </li>
      <li v-for="item in supervisor.warnings" :key="`n-${item}`" class="list__item list__item--warning">
        <span class="tag">warning</span>{{ item }}
      </li>
    </ul>
  </section>
</template>

<style scoped>
.list {
  list-style: none;
  display: grid;
  gap: var(--space-2);
}
.list__item {
  padding: var(--space-2) var(--space-3);
  border-left: 3px solid var(--warning);
  background: var(--warning-muted);
  border-radius: var(--radius-sm);
  overflow-wrap: anywhere;
}
.list__item--error {
  border-left-color: var(--danger);
  background: var(--danger-muted);
}
.tag {
  margin-right: var(--space-2);
  font-size: 11px;
  font-weight: 700;
  letter-spacing: 0.06em;
  text-transform: uppercase;
  color: var(--text-muted);
}
</style>
