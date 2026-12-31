<script setup lang="ts">
/**
 * @file MuscleActivationArrayView.vue
 * @brief Shows `human_msgs/MuscleActivationArray`: a bar from rest (0) to the reference (1) for every muscle.
 */
import { reactive } from 'vue';
import { useTopic } from './useTopic';

const props = defineProps<{ topic: string }>();

/** Longest bar: an activation can be above its reference. */
const FULL = 1.2;
const SIDES = ['', 'left_', 'right_'];

/** The muscles of the last message: the name, the activation as text, and the length of the bar [%]. */
const muscles = reactive<{ name: string; text: string; bar: number }[]>([]);

useTopic<{ activations: { muscle: { side: number; name: string }; activation: number }[] }>(
  () => props.topic,
  (message) => {
    message.activations.forEach((one, i) => {
      const name = `${SIDES[one.muscle.side] ?? ''}${one.muscle.name}`;
      const text = one.activation.toFixed(2);
      const bar = Math.round((Math.min(Math.max(one.activation, 0), FULL) / FULL) * 100);
      const shown = muscles[i];
      if (!shown || shown.name !== name || shown.text !== text) {
        muscles[i] = { name, text, bar };
      }
    });
    muscles.length = message.activations.length;
  },
);
</script>

<template>
  <p v-if="muscles.length === 0" class="none">No muscle is calibrated yet.</p>
  <div v-else class="rows">
    <template v-for="muscle in muscles" :key="muscle.name">
      <span>{{ muscle.name }}</span>
      <span class="bar"><span class="bar__fill" :style="{ width: `${muscle.bar}%` }" /></span>
      <span class="mono value">{{ muscle.text }}</span>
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
.bar {
  height: 12px;
  background: var(--bg-inset);
  border-radius: var(--radius-sm);
  overflow: hidden;
}
.bar__fill {
  display: block;
  height: 100%;
  background: var(--accent);
}
.value {
  text-align: right;
  color: var(--text-muted);
  font-size: 12px;
}
.none {
  color: var(--text-muted);
}
</style>
