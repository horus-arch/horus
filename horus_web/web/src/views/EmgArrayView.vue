<script setup lang="ts">
/**
 * @file EmgArrayView.vue
 * @brief Shows `human_msgs/EmgArray`: a moving curve and the level of every channel.
 *
 * A message holds some samples of every channel. One point of the curve is the mean size of those samples,
 * so the raw signal and its envelope both show how strong the muscle is.
 */
import { reactive } from 'vue';
import Trace from './Trace.vue';
import { useTopic } from './useTopic';

const props = defineProps<{ topic: string }>();

/** The channels of the last message: the name, and the level as text [mV]. */
const channels = reactive<{ name: string; level: string }[]>([]);
/** The curve of each channel, by the name of the channel. */
const traces = new Map<string, InstanceType<typeof Trace>>();

/**
 * Keep the curve of a channel when it is put on the page, and forget it when it is taken off.
 *
 * @param name Name of the channel.
 * @param trace The curve, or nothing when it is taken off.
 */
function keep(name: string, trace: unknown): void {
  if (trace) {
    traces.set(name, trace as InstanceType<typeof Trace>);
  } else {
    traces.delete(name);
  }
}

useTopic<{ channels: { name: string; voltage: Float32Array }[] }>(
  () => props.topic,
  (message) => {
    message.channels.forEach((channel, i) => {
      let sum = 0;
      for (const sample of channel.voltage) {
        sum += Math.abs(sample);
      }
      const level = channel.voltage.length > 0 ? (sum / channel.voltage.length) * 1000 : NaN;
      const text = Number.isFinite(level) ? level.toFixed(3) : '-';
      if (channels[i]?.name !== channel.name) {
        channels[i] = { name: channel.name, level: text };
      } else if (channels[i].level !== text) {
        channels[i].level = text;
      }
      traces.get(channel.name)?.add(level);
    });
    channels.length = message.channels.length;
  },
);
</script>

<template>
  <div class="rows">
    <template v-for="channel in channels" :key="channel.name">
      <span class="rows__name">{{ channel.name }}</span>
      <Trace :ref="(trace) => keep(channel.name, trace)" />
      <span class="rows__value mono">{{ channel.level }} mV</span>
    </template>
  </div>
</template>

<style scoped>
.rows {
  display: grid;
  grid-template-columns: max-content minmax(60px, 1fr) max-content;
  align-items: center;
  gap: var(--space-2) var(--space-3);
}
.rows__name {
  overflow-wrap: anywhere;
}
.rows__value {
  text-align: right;
  color: var(--text-muted);
  font-size: 12px;
}
</style>
