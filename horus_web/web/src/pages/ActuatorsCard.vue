<script setup lang="ts">
/**
 * @file ActuatorsCard.vue
 * @brief The actuators of every device: what each device does now, and a button that switches its actuators on or off.
 *
 * With its actuators off a device is connected: it measures and can be calibrated, and nothing moves it. The supervisor
 * does the switching, never while a protocol runs. After an emergency stop it only switches them off, until the reset.
 */
import { Power, PowerOff } from '@lucide/vue';
import { computed, ref, watch } from 'vue';
import { system } from '../horus';
import { COMMAND } from '../horus/system';

const state = system.state;
/** The device that a request works on: every button is off until the supervisor answers. */
const busy = ref('');
/** Why the last request was not done, empty when it was, or when the mode is another one since. */
const problem = ref('');
watch(
  () => state.mode,
  () => (problem.value = ''),
);

/** Every device, with whether its actuators are off and whether all of it is switched off. */
const devices = computed(() =>
  state.devices.map((device) => ({
    ...device,
    actuatorsOff: state.supervisor?.actuators_off.includes(device.name) ?? false,
    off: state.supervisor?.switched_off.includes(device.name) ?? false,
  })),
);

/** The actuators can be switched now: the supervisor speaks, and no protocol runs. */
const ready = computed(() => ['INIT', 'STANDBY', 'EMERGENCY_STOP'].includes(state.mode));

/**
 * Switch the actuators of one device, and keep the reason when the supervisor refused.
 *
 * @param device The name of the device.
 * @param on True to switch them on.
 */
async function act(device: string, on: boolean): Promise<void> {
  busy.value = device;
  problem.value = await system.switchDevice(device, on ? COMMAND.actuatorsOn : COMMAND.actuatorsOff);
  busy.value = '';
}
</script>

<template>
  <section class="card" aria-labelledby="actuators-title">
    <h2 id="actuators-title" class="card__title">Actuators</h2>
    <p v-if="devices.length === 0" class="hint">No device says how it is.</p>
    <ul v-else class="actuators">
      <li v-for="device in devices" :key="device.name">
        <span class="mono">{{ device.name }}</span>
        <span class="actuators__says" role="status">{{ device.says }}</span>
        <button
          v-if="device.actuatorsOff"
          class="button button--go"
          type="button"
          :aria-label="`Actuators of ${device.name} on`"
          :title="state.mode === 'EMERGENCY_STOP' ? 'after the reset' : undefined"
          :disabled="busy !== '' || !ready || state.mode === 'EMERGENCY_STOP'"
          @click="act(device.name, true)"
        >
          <Power :size="16" aria-hidden="true" />
          Actuators on
        </button>
        <button
          v-else
          class="button"
          type="button"
          :aria-label="`Actuators of ${device.name} off`"
          :disabled="busy !== '' || !ready || device.off"
          @click="act(device.name, false)"
        >
          <PowerOff :size="16" aria-hidden="true" />
          Actuators off
        </button>
      </li>
    </ul>
    <p v-if="problem" class="refused" role="alert">Not done: {{ problem }}</p>
  </section>
</template>

<style scoped>
.actuators {
  display: grid;
  gap: var(--space-2);
  list-style: none;
  margin: 0;
  padding: 0;
}
.actuators li {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: var(--space-2) var(--space-4);
}
.actuators__says {
  flex: 1;
  color: var(--text-muted);
  overflow-wrap: anywhere;
}
</style>
