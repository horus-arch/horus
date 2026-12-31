<script setup lang="ts">
/**
 * @file DriverLights.vue
 * @brief One light for every device and sensor of the setup, in the bar that is always there.
 *
 * A light says how the driver is, and what explains it when the pointer is on it. All of them lead to the screen
 * that shows every part, where a node can be started and stopped.
 */
import { computed } from 'vue';
import { system } from '../horus';
import { drivers } from '../horus/drivers';

const found = computed(() =>
  drivers(
    system.state.sources,
    system.state.nodes,
    system.state.supervisor?.switched_off ?? [],
    system.state.supervisor?.actuators_off ?? [],
    system.state.session?.sensors ?? [],
  ),
);
/** What a light means, in a word, for who cannot see its color. */
const WORDS = {
  ok: 'works',
  warning: 'warns',
  error: 'has an error',
  off: 'is stopped',
  unknown: 'says nothing about itself',
} as const;
</script>

<template>
  <a v-if="found.length > 0" class="lights" href="#/system" aria-label="The devices and sensors of the setup">
    <span
      v-for="driver in found"
      :key="`${driver.kind}/${driver.name}`"
      class="light"
      :class="`light--${driver.light}`"
      :title="`The ${driver.kind} ${driver.name} ${WORDS[driver.light]}. ${driver.says}`"
    >
      <span class="light__dot" aria-hidden="true" />
      <span class="light__name">{{ driver.name }}</span>
      <span class="light__word">{{ WORDS[driver.light] }}</span>
    </span>
  </a>
</template>

<style scoped>
.lights {
  display: inline-flex;
  align-items: center;
  flex-wrap: wrap;
  gap: var(--space-1) var(--space-3);
  color: var(--text-muted);
  font-size: 13px;
  text-decoration: none;
}
.light {
  display: inline-flex;
  align-items: center;
  gap: var(--space-1);
  white-space: nowrap;
}
.light__dot {
  width: 9px;
  height: 9px;
  border-radius: 50%;
  background: var(--text-faint);
}
.light--ok .light__dot {
  background: var(--success);
}
.light--warning .light__dot {
  background: var(--warning);
}
.light--error .light__dot {
  background: var(--danger);
}
.light--error .light__name {
  color: var(--danger);
}
/* The word is for a screen reader: on the screen the color says it. */
.light__word {
  position: absolute;
  width: 1px;
  height: 1px;
  overflow: hidden;
  clip-path: inset(50%);
}
/* The names need a wide bar: on a narrower one only the lights are left, each with its words under the pointer. */
@media (max-width: 1280px) {
  .light__name {
    display: none;
  }
}
</style>
