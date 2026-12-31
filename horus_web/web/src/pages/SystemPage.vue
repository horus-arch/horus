<script setup lang="ts">
/**
 * @file SystemPage.vue
 * @brief Where to look when something is wrong: the faults and warnings, the computer, the devices and the nodes of
 * the setup with their buttons, and how every part is.
 */
import { computed } from 'vue';
import { setups, system } from '../horus';
import DevicesCard from './DevicesCard.vue';
import NodesCard from './NodesCard.vue';
import WhatIsWrong from './WhatIsWrong.vue';

const state = system.state;

/**
 * Write a size as gigabytes with one decimal.
 *
 * @param bytes The size [bytes].
 * @returns The text, with the unit.
 */
function gigabytes(bytes: number): string {
  return `${(bytes / 1024 ** 3).toFixed(1)} GB`;
}

/** Why nothing is shown, when that is no fault. */
const idle = computed(() => {
  if (!state.connected) {
    return 'The page has no connection to HORUS. It tries again every second.';
  }
  if (setups.state.known && setups.state.status === 'none') {
    return 'No setup runs.';
  }
  return '';
});
</script>

<template>
  <div class="page">
    <p v-if="idle" class="hint card--wide">{{ idle }}</p>

    <WhatIsWrong />

    <section class="card" aria-labelledby="computer-title">
      <h2 id="computer-title" class="card__title">Computer</h2>
      <p v-if="!state.computer" class="hint">The bridge says nothing about its computer.</p>
      <dl v-else class="facts">
        <dt>Processors</dt>
        <dd class="mono">{{ state.computer.processor }} % of all together</dd>
        <dt>Memory</dt>
        <dd class="mono">{{ gigabytes(state.computer.memory) }} of {{ gigabytes(state.computer.memoryTotal) }}</dd>
      </dl>
    </section>

    <DevicesCard />

    <NodesCard />

    <section class="card card--wide" aria-labelledby="health-title">
      <h2 id="health-title" class="card__title">How every part is</h2>
      <p v-if="state.sources.length === 0" class="hint">No part reports yet.</p>
      <table v-else class="health">
        <tbody>
          <tr v-for="source in state.sources" :key="source.name">
            <td><span class="level" :class="`level--${source.level}`">{{ source.level }}</span></td>
            <td class="mono">{{ source.name }}</td>
            <td class="health__message">{{ source.message }}</td>
          </tr>
        </tbody>
      </table>
    </section>
  </div>
</template>

<style scoped>
.page {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: var(--space-4);
  max-width: 1100px;
  margin: 0 auto;
  padding: var(--space-5);
}
.card--wide {
  grid-column: 1 / -1;
}
.facts {
  display: grid;
  grid-template-columns: max-content minmax(0, 1fr);
  gap: var(--space-1) var(--space-4);
}
.facts dt {
  color: var(--text-muted);
}
.health {
  width: 100%;
  border-collapse: collapse;
  font-size: 13px;
}
.health td {
  padding: var(--space-1) var(--space-3) var(--space-1) 0;
  border-top: 1px solid var(--border);
  vertical-align: top;
}
.health tr:first-child td {
  border-top: none;
}
.health__message {
  color: var(--text-muted);
  overflow-wrap: anywhere;
}
.level {
  display: inline-block;
  min-width: 62px;
  padding: 0 var(--space-2);
  border-radius: var(--radius-sm);
  font-size: 11px;
  font-weight: 700;
  letter-spacing: 0.06em;
  text-align: center;
  text-transform: uppercase;
}
.level--ok {
  background: var(--success-muted);
  color: var(--success);
}
.level--warning,
.level--stale {
  background: var(--warning-muted);
  color: var(--warning);
}
.level--error,
.level--silent {
  background: var(--danger-muted);
  color: var(--danger);
}
@media (max-width: 760px) {
  .page {
    grid-template-columns: minmax(0, 1fr);
    padding: var(--space-3);
  }
}
</style>
