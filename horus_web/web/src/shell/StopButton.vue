<script setup lang="ts">
/**
 * @file StopButton.vue
 * @brief The emergency stop. One press sends it, again and again until HORUS says that it stopped; it is never asked
 *        twice and never switched off.
 *
 * It acts when the finger or the mouse button goes down, not when it lets go: a finger that slides away stops too. A
 * click is what the Enter key and a screen reader send. After a press by hand it comes a second time, and changes
 * nothing.
 */
import { OctagonX } from '@lucide/vue';
import { computed } from 'vue';
import { system } from '../horus';

const state = system.state;
const stopped = computed(() => state.mode === 'EMERGENCY_STOP');

/** Send the emergency stop. Without a connection, or without an answer, the button says so. */
function press(): void {
  system.emergencyStop();
}
</script>

<template>
  <button
    class="stop"
    :class="{ 'stop--stopped': stopped && state.connected, 'stop--failed': !state.connected || state.stop === 'unconfirmed' }"
    type="button"
    aria-label="Emergency stop"
    @pointerdown="press"
    @keydown.space="press"
    @click="press"
  >
    <OctagonX :size="22" aria-hidden="true" />
    <span v-if="!state.connected">NO CONNECTION</span>
    <span v-else-if="state.stop === 'unconfirmed'">NOT CONFIRMED</span>
    <span v-else-if="stopped">STOPPED</span>
    <span v-else-if="state.stop === 'sent'">STOPPING</span>
    <span v-else>STOP</span>
  </button>
</template>

<style scoped>
.stop {
  touch-action: none; /* a finger that slides on it does not scroll the page */
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: var(--space-2);
  flex: none;
  min-width: 156px; /* the same for every text: it is always at the same place */
  min-height: 44px;
  padding: var(--space-2) var(--space-5);
  background: var(--danger-solid);
  border: 2px solid var(--danger-solid);
  border-radius: var(--radius);
  color: #fff;
  font-size: 15px;
  font-weight: 700;
  letter-spacing: 0.08em;
  white-space: nowrap;
  transition: filter var(--transition);
}
.stop:hover {
  filter: brightness(1.12);
}
.stop:active {
  filter: brightness(0.9);
}
.stop--stopped {
  background: transparent;
  color: var(--danger);
}
.stop--failed {
  background: transparent;
  border-style: dashed;
  color: var(--danger);
}
</style>
