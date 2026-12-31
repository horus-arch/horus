<script setup lang="ts">
/**
 * @file DevicesCard.vue
 * @brief The devices of the setup, each with a button that switches its hardware off and on.
 *
 * The supervisor does the switching. A device switched off is no fault and nothing waits for it: the others go on,
 * and a protocol that moves it is refused. A reset does not switch it on again. Nothing is switched while a
 * protocol runs.
 */
import { Power, PowerOff } from '@lucide/vue';
import { computed, ref } from 'vue';
import { system } from '../horus';
import { drivers } from '../horus/drivers';
import { COMMAND } from '../horus/system';

const state = system.state;
/** The device that a request works on: every button is off until the supervisor answers. */
const busy = ref('');
/** Why the last request was not done, empty when it was. */
const problem = ref('');

/** The devices that the operator switched off. */
const off = computed(() => state.supervisor?.switched_off ?? []);

/** Every device of the setup, with whether it is switched off, sorted by name. */
const devices = computed(() => {
  const names = new Set(
    drivers(state.sources, state.nodes)
      .filter(({ kind }) => kind === 'device')
      .map(({ name }) => name),
  );
  off.value.forEach((name) => names.add(name));
  return [...names].sort().map((name) => ({ name, off: off.value.includes(name) }));
});

/**
 * What to show for one device: only what is known now. A device that is not switched off is not on for that alone.
 *
 * @param device The device.
 * @returns The word, and the look of its mark.
 */
function shown(device: { name: string; off: boolean }): { word: string; mark: string } {
  if (state.mode === 'SILENT') {
    return { word: '?', mark: 'mark--off' };
  }
  if (device.off) {
    return { word: 'off', mark: 'mark--off' };
  }
  const wrong = state.supervisor?.faults.concat(state.supervisor.waiting) ?? [];
  const failed = wrong.some((text) => text.startsWith(`${device.name}:`) || text.startsWith(`/devices/${device.name}/`));
  return failed ? { word: 'fault', mark: 'mark--error' } : { word: 'on', mark: 'mark--ok' };
}

/** Why no device can be switched now, empty when one can. */
const locked = computed(() => {
  if (state.mode === 'SILENT') {
    return 'the supervisor says nothing';
  }
  return state.mode === 'RUN' || state.mode === 'RECOVERY' ? 'a protocol runs: go to standby first' : '';
});

/**
 * Switch one device off or on, and keep the reason when the supervisor refused.
 *
 * @param device The name of the device.
 * @param on True to switch it on.
 */
async function act(device: string, on: boolean): Promise<void> {
  busy.value = device;
  problem.value = await system.switchDevice(device, on ? COMMAND.switchOn : COMMAND.switchOff);
  busy.value = '';
}
</script>

<template>
  <section class="card card--wide" aria-labelledby="devices-title">
    <h2 id="devices-title" class="card__title">Devices</h2>
    <p v-if="devices.length === 0" class="hint">The setup has no device.</p>
    <template v-else>
      <p class="hint">
        Switch a device off to close the link to its hardware, for example to take it off the subject or to change a
        battery. It is no fault: the other devices go on, and a protocol that moves it is refused until it is on
        again<template v-if="locked">. Not now: {{ locked }}</template
        >.
      </p>
      <table class="devices">
        <tbody>
          <tr v-for="device in devices" :key="device.name">
            <td>
              <span class="mark" :class="shown(device).mark">{{ shown(device).word }}</span>
            </td>
            <td class="mono devices__name">{{ device.name }}</td>
            <td>
              <button
                v-if="device.off"
                class="button"
                type="button"
                :aria-label="`Switch ${device.name} on`"
                :title="state.mode === 'EMERGENCY_STOP' ? 'after the reset' : undefined"
                :disabled="busy !== '' || locked !== '' || state.mode === 'EMERGENCY_STOP'"
                @click="act(device.name, true)"
              >
                <Power :size="14" aria-hidden="true" />
                Switch on
              </button>
              <button
                v-else
                class="button"
                type="button"
                :aria-label="`Switch ${device.name} off`"
                :disabled="busy !== '' || locked !== ''"
                @click="act(device.name, false)"
              >
                <PowerOff :size="14" aria-hidden="true" />
                Switch off
              </button>
            </td>
          </tr>
        </tbody>
      </table>
      <p v-if="busy" class="hint" role="status">
        Working on <span class="mono">{{ busy }}</span>.
      </p>
      <p v-if="problem" class="refused" role="alert">Not done: {{ problem }}</p>
    </template>
  </section>
</template>

<style scoped>
.card--wide {
  grid-column: 1 / -1;
}
.devices {
  width: 100%;
  border-collapse: collapse;
  font-size: 13px;
}
.devices td {
  padding: var(--space-1) var(--space-3) var(--space-1) 0;
  border-top: 1px solid var(--border);
  vertical-align: middle;
}
.devices tr:first-child td {
  border-top: none;
}
.devices__name {
  width: 100%;
  overflow-wrap: anywhere;
}
.devices td:last-child {
  padding-right: 0;
  text-align: right;
}
.mark {
  display: inline-block;
  min-width: 48px;
  padding: 0 var(--space-2);
  border-radius: var(--radius-sm);
  font-size: 11px;
  font-weight: 700;
  letter-spacing: 0.06em;
  text-align: center;
  text-transform: uppercase;
}
.mark--ok {
  background: var(--success-muted);
  color: var(--success);
}
.mark--off {
  background: var(--bg-inset);
  color: var(--text-muted);
}
.button {
  gap: var(--space-1);
  min-height: 32px;
  padding: var(--space-1) var(--space-2);
  font-size: 12px;
  white-space: nowrap;
}
</style>
