<script setup lang="ts">
/**
 * @file RunPage.vue
 * @brief The screen of a trial: what the device does now, how to end it, its actuators, the values that the behavior
 * that runs takes, if any, the moments of the trial that the operator marked, and below that the sub tab that is open.
 */
import { computed } from 'vue';
import { inputs, system } from '../horus';
import InputsCard from './InputsCard.vue';
import MarksCard from './MarksCard.vue';
import ActuatorsCard from './ActuatorsCard.vue';
import NowCard from './NowCard.vue';
import WhatIsWrong from './WhatIsWrong.vue';

/** A behavior that takes inputs runs on some device. */
const taking = computed(() => inputs.state.devices.some((device) => device.behavior !== ''));
/** A trial is recorded, or the last one has marks whose text can still be written. */
const marking = computed(() => {
  const session = system.state.session;
  return session !== null && (session.trial !== '' || session.marks.length > 0);
});
</script>

<template>
  <div class="page">
    <NowCard class="card--wide" />

    <ActuatorsCard class="card--wide" />

    <InputsCard v-if="taking" class="card--wide" />

    <MarksCard v-if="marking" class="card--wide" />

    <RouterView />

    <WhatIsWrong class="card--wide" />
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
.page :deep(.card--wide) {
  grid-column: 1 / -1;
}
@media (max-width: 760px) {
  .page {
    grid-template-columns: minmax(0, 1fr);
    padding: var(--space-3);
  }
}
</style>
