<script setup lang="ts">
/**
 * @file AnyMessageView.vue
 * @brief Shows a message of a type that has no view of its own: its fields as text, a few times per second.
 */
import { onUnmounted, ref } from 'vue';
import type { Message } from '../ros/bridge';
import { useTopic } from './useTopic';

const props = defineProps<{ topic: string }>();

/** Longest text that is shown. */
const LONGEST = 600;
const text = ref('');
let last: Message | null = null;

useTopic(
  () => props.topic,
  (message) => {
    last = message;
  },
);

/** Write the last message as text. Long lists and long numbers are cut. */
function show(): void {
  if (!last) {
    return;
  }
  const { header: _, ...fields } = last;
  const written = JSON.stringify(fields, (key, value) => {
    if (key === 'header') {
      return undefined;
    }
    if (typeof value === 'bigint') {
      return Number(value);
    }
    if (typeof value === 'number') {
      return Number(value.toPrecision(4));
    }
    if (ArrayBuffer.isView(value)) {
      return Array.from(value as unknown as ArrayLike<number>).slice(0, 8);
    }
    return Array.isArray(value) ? value.slice(0, 8) : value;
  });
  text.value = written.length > LONGEST ? `${written.slice(0, LONGEST)} …` : written;
}

const timer = setInterval(show, 250);
onUnmounted(() => clearInterval(timer));
</script>

<template>
  <p class="any mono">{{ text || 'no message yet' }}</p>
</template>

<style scoped>
.any {
  color: var(--text-muted);
  font-size: 12px;
  overflow-wrap: anywhere;
}
</style>
