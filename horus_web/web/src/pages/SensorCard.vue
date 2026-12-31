<script setup lang="ts">
/**
 * @file SensorCard.vue
 * @brief One sensor of the setup: how it is, the buttons that the setup gives it, and its data.
 *
 * A button calls a service of the driver, such as the offset of its gyroscopes, and shows the answer. One with
 * `confirm` asks first. The data is shown on demand: a raw signal is a lot to send to the page, and the buttons of all
 * the sensors stay together.
 */
import { ChevronDown, ChevronRight, Play } from '@lucide/vue';
import { computed, ref } from 'vue';
import { sensors, services, system, topics } from '../horus';
import { howIs, unavailable } from '../horus/sensors';
import type { Sensor, SensorButton } from '../horus/system';
import { dataOf } from '../horus/topics';
import { viewOf } from '../views';

const props = defineProps<{ sensor: Sensor }>();

const node = computed(() => props.sensor.node);
const how = computed(() => howIs(props.sensor, system.state.sources, system.state.nodes));
const running = computed(() => sensors.state.running[node.value]);
const outcome = computed(() => sensors.state.outcome[node.value]);
const data = computed(() => dataOf(node.value, topics.list));
/** Each button, with the reason why it cannot be pressed. */
const buttons = computed(() =>
  props.sensor.buttons.map((button) => ({ ...button, reason: unavailable(button, services.types) })),
);
/** Whether the data is shown. */
const shown = ref(false);
/** When the last button ended, in hours and minutes. */
const time = computed(() =>
  new Date(outcome.value?.time ?? 0).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }),
);
/** The button that waits for the word of the operator, empty when none does. */
const asked = ref('');

/**
 * Press a button, or ask first when it says so.
 *
 * @param button The button.
 * @param sure Whether the operator has confirmed it.
 */
function press(button: SensorButton, sure = false): void {
  if (button.confirm && !sure) {
    asked.value = button.name;
    return;
  }
  asked.value = '';
  void sensors.press(node.value, button);
}
</script>

<template>
  <section class="card" :aria-label="node">
    <header class="card__head">
      <h3 class="mono">{{ node }}</h3>
      <span class="how" :class="`how--${how.level}`">{{ how.says }}</span>
    </header>

    <ul v-if="buttons.length > 0" class="buttons">
      <li v-for="button in buttons" :key="button.name" class="line">
        <span v-if="asked === button.name" class="line__ask" role="alert">
          {{ button.name }}: are you sure?
          <button class="button" type="button" @click="press(button, true)">Yes</button>
          <button class="button" type="button" @click="asked = ''">No</button>
        </span>
        <button
          v-else
          class="button"
          type="button"
          :class="{ 'button--busy': running === button.name }"
          :disabled="running !== undefined || button.reason !== ''"
          @click="press(button)"
        >
          <Play :size="14" aria-hidden="true" />
          {{ button.name }}
        </button>
        <span class="line__hint">
          <template v-if="running === button.name">Waiting for the driver. </template>
          <template v-if="button.reason">Not now: {{ button.reason }}</template>
          <template v-else>{{ button.hint }}</template>
        </span>
      </li>
    </ul>
    <p v-if="outcome" class="outcome" :class="{ 'outcome--failed': !outcome.ok }" role="status">
      {{ outcome.button }} {{ outcome.ok ? 'done' : 'not done' }}, {{ time
      }}{{ outcome.text ? `: ${outcome.text}` : '' }}
    </p>

    <p v-if="data.length === 0" class="line__hint">
      No topic is under its name. The setup may give its data another one (<span class="mono">remap</span>).
    </p>
    <button v-else class="toggle" type="button" :aria-expanded="shown" @click="shown = !shown">
      <component :is="shown ? ChevronDown : ChevronRight" :size="14" aria-hidden="true" />
      Data
    </button>
    <template v-if="shown">
      <div v-for="topic in data" :key="topic.name">
        <h4 class="mono">{{ topic.name.slice(node.length + 1) }}</h4>
        <component :is="viewOf(topic.type)" :topic="topic.name" />
      </div>
    </template>
  </section>
</template>

<style scoped>
.card {
  display: grid;
  gap: var(--space-3);
  align-content: start;
}
.card__head {
  display: flex;
  flex-wrap: wrap;
  align-items: baseline;
  justify-content: space-between;
  gap: var(--space-1) var(--space-4);
}
h3 {
  font-size: 15px;
  font-weight: 700;
}
h4 {
  font-size: 12px;
  font-weight: 700;
  letter-spacing: 0.06em;
  color: var(--text-muted);
  margin-bottom: var(--space-2);
}
.how {
  font-size: 12px;
  color: var(--text-muted);
}
.how--warning,
.how--stale {
  color: var(--warning);
}
.how--error,
.how--silent {
  color: var(--danger);
}
.buttons {
  list-style: none;
  display: grid;
  gap: var(--space-2);
}
.line {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: var(--space-1) var(--space-3);
}
.line__ask {
  display: inline-flex;
  flex-wrap: wrap;
  align-items: center;
  gap: var(--space-2);
}
.line__hint {
  color: var(--text-muted);
  font-size: 13px;
  overflow-wrap: anywhere;
}
.button {
  gap: var(--space-1);
  min-height: 32px;
  padding: var(--space-1) var(--space-3);
  font-size: 13px;
}
.outcome {
  color: var(--success);
  font-size: 13px;
  overflow-wrap: anywhere;
}
.outcome--failed {
  color: var(--danger);
}
.toggle {
  display: inline-flex;
  align-items: center;
  justify-self: start;
  gap: var(--space-1);
  min-height: 32px;
  background: none;
  border: none;
  color: var(--text-muted);
  font-size: 13px;
}
</style>
