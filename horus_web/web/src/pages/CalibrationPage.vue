<script setup lang="ts">
/**
 * @file CalibrationPage.vue
 * @brief First the sensors of the setup, each with the buttons of its driver. Then every node that has calibrations of
 * the person or of a device, with its data.
 *
 * That is the order of a session: a sensor is made ready before something is calibrated with it. Without any of them
 * the screen is locked (see `locks.ts`), so it does not say that there is none.
 */
import { computed } from 'vue';
import { calibrations, system, topics } from '../horus';
import type { Sensor } from '../horus/system';
import { finishedNodes } from '../horus/topics';
import NodeCard from './NodeCard.vue';
import SensorCard from './SensorCard.vue';

const state = calibrations.state;
/** The sensors of the setup. One with its own launch file does not say them: those with finished data are found. */
const sensors = computed<Sensor[]>(() => {
  const said = system.state.session?.sensors ?? [];
  const known = [...said, ...state.nodes].map(({ node }) => node);
  const found = finishedNodes(topics.list).filter((node) => !known.includes(node));
  return [...said, ...found.map((node) => ({ node, lifecycle: true, buttons: [] }))];
});
</script>

<template>
  <div class="page">
    <p class="subject">
      <template v-if="system.state.session?.subject">
        The calibrations are saved for the subject <b>{{ system.state.session.subject }}</b
        >.
      </template>
      <template v-else>
        No subject is selected: a calibration is used, and not saved. Select one in
        <RouterLink to="/subjects">Subjects</RouterLink>.
      </template>
    </p>
    <template v-if="sensors.length > 0">
      <h2>Sensors</h2>
      <div class="cards">
        <SensorCard v-for="sensor in sensors" :key="sensor.node" :sensor="sensor" />
      </div>
    </template>
    <template v-if="state.nodes.length > 0">
      <h2>Calibrations</h2>
      <div class="cards">
        <NodeCard v-for="report in state.nodes" :key="report.node" :report="report" />
      </div>
    </template>
  </div>
</template>

<style scoped>
.page {
  max-width: 1400px;
  margin: 0 auto;
  padding: var(--space-5);
}
.subject {
  color: var(--text-muted);
  margin-bottom: var(--space-4);
}
h2 {
  font-size: 12px;
  font-weight: 700;
  letter-spacing: 0.06em;
  text-transform: uppercase;
  color: var(--text-muted);
  margin: var(--space-5) 0 var(--space-3);
}
.cards {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(min(100%, 380px), 1fr));
  gap: var(--space-4);
  align-items: start;
}
@media (max-width: 760px) {
  .page {
    padding: var(--space-3);
  }
}
</style>
