<script setup lang="ts">
/**
 * @file ModeBadge.vue
 * @brief The mode of the supervisor, in the colour of what it means for the device.
 */
import { computed } from 'vue';
import type { Mode } from '../horus/system';

const props = defineProps<{ mode: Mode }>();

/** The words and the colour of each mode. */
const looks: Record<Mode, { label: string; look: string }> = {
  INIT: { label: 'Starting', look: 'wait' },
  STANDBY: { label: 'Standby', look: 'ready' },
  RUN: { label: 'Run', look: 'moving' },
  RECOVERY: { label: 'Recovery', look: 'wait' },
  EMERGENCY_STOP: { label: 'Emergency stop', look: 'stop' },
  SILENT: { label: 'No supervisor', look: 'stop' },
};
const look = computed(() => looks[props.mode]);
</script>

<template>
  <span class="mode" :class="`mode--${look.look}`">{{ look.label }}</span>
</template>

<style scoped>
.mode {
  display: inline-block;
  padding: var(--space-1) var(--space-3);
  border: 1px solid transparent;
  border-radius: var(--radius);
  font-size: 13px;
  font-weight: 700;
  letter-spacing: 0.08em;
  text-transform: uppercase;
  white-space: nowrap;
}
.mode--ready {
  background: var(--accent-muted);
  border-color: var(--accent);
  color: var(--accent);
}
.mode--moving {
  background: var(--success-muted);
  border-color: var(--success);
  color: var(--success);
}
.mode--wait {
  background: var(--warning-muted);
  border-color: var(--warning);
  color: var(--warning);
}
.mode--stop {
  background: var(--danger-muted);
  border-color: var(--danger);
  color: var(--danger);
}
</style>
