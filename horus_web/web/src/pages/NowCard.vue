<script setup lang="ts">
/**
 * @file NowCard.vue
 * @brief What the device does now, and how to end it: finish, stop, and reset after an emergency stop.
 *
 * It is on every screen from which the device can be moved, so that what ends a motion is always in reach.
 */
import { Flag, RotateCcw, Square } from '@lucide/vue';
import { computed, ref } from 'vue';
import { system } from '../horus';
import { COMMAND } from '../horus/system';

const state = system.state;
/** A command waits for its answer: the buttons are off until it comes. */
const busy = ref(false);
const supervisor = computed(() => state.supervisor);
/** Something runs that the operator can stop: a protocol, or the recovery. */
const running = computed(() => state.mode === 'RUN' || state.mode === 'RECOVERY');

/** A behavior moves a device: it can be asked to end in its own way. */
const moving = computed(() => state.devices.some((device) => device.behavior !== ''));

/** Ask what moves to finish, and wait for the answers. */
async function finish(): Promise<void> {
  busy.value = true;
  await system.finish();
  busy.value = false;
}

/**
 * Send a command and wait for the answer of the supervisor.
 *
 * @param command One of `COMMAND`.
 */
async function send(command: number): Promise<void> {
  busy.value = true;
  await system.command(command);
  busy.value = false;
}
</script>

<template>
  <section class="card" aria-labelledby="now-title">
    <h2 id="now-title" class="card__title">Now</h2>

    <p v-if="state.mode === 'STANDBY'" class="hint">Nothing moves. Start a protocol.</p>

    <template v-else-if="running">
      <p class="hint">
        The protocol <span class="mono">{{ supervisor?.tree }}</span> runs.
        <template v-if="state.mayMove.length > 0">
          May move: <span class="mono">{{ state.mayMove.join(', ') }}</span
          >.
        </template>
        <template v-else>No device may move.</template>
      </p>
      <div class="actions">
        <button
          class="button"
          type="button"
          title="A walk ends its step, and the protocol goes on"
          :disabled="busy || !moving"
          @click="finish"
        >
          <Flag :size="16" aria-hidden="true" />
          Finish
        </button>
        <button class="button" type="button" :disabled="busy" @click="send(COMMAND.stop)">
          <Square :size="16" aria-hidden="true" />
          Stop and go to standby
        </button>
      </div>
    </template>

    <template v-else-if="state.mode === 'EMERGENCY_STOP'">
      <p class="hint">Nobody may move the devices until a reset.</p>
      <div class="actions">
        <button class="button" type="button" :disabled="busy" @click="send(COMMAND.reset)">
          <RotateCcw :size="16" aria-hidden="true" />
          Reset
        </button>
      </div>
      <p v-if="(supervisor?.faults.length ?? 0) > 0" class="hint">
        A reset starts a device that failed again. The other faults below must be gone before.
      </p>
    </template>

    <p v-else class="hint">HORUS is starting.</p>

    <p v-if="state.refused" class="refused" role="alert">Refused: {{ state.refused }}</p>
  </section>
</template>
