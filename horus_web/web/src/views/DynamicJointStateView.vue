<script setup lang="ts">
/**
 * @file DynamicJointStateView.vue
 * @brief Shows `control_msgs/DynamicJointState`: values by name, such as what a device measures. One line for
 * every value: the name it belongs to, which value it is, and the number.
 */
import { onUnmounted, reactive } from 'vue';
import { useTopic } from './useTopic';

const props = defineProps<{ topic: string }>();

/** One value as it is shown. */
interface Row {
  name: string /**< what it belongs to: a joint or a sensor */;
  kind: string /**< which value of it, e.g. effort */;
  text: string /**< the number, with two decimals */;
}

/** The message: for every name the values that it has. */
interface Message {
  joint_names: string[];
  interface_values: { interface_names: string[]; values: ArrayLike<number> }[];
}

/** The values of the last message that was shown. */
const rows = reactive<Row[]>([]);
/** The last message. It is shown a few times per second: a device reports hundreds of times per second. */
let last: Message | null = null;

useTopic<Message>(
  () => props.topic,
  (message) => {
    last = message;
  },
);

/** Put the last message on the page. */
function show(): void {
  if (!last) {
    return;
  }
  let count = 0;
  last.joint_names.forEach((name, i) => {
    const given = last?.interface_values[i];
    given?.interface_names.forEach((kind, j) => {
      const value = given.values[j];
      const text = Number.isFinite(value) ? (Math.abs(value) < 0.005 ? 0 : value).toFixed(2) : 'not a number';
      const shown = rows[count];
      if (!shown || shown.name !== name || shown.kind !== kind || shown.text !== text) {
        rows[count] = { name, kind, text };
      }
      count += 1;
    });
  });
  rows.length = count;
}

const timer = setInterval(show, 250);
onUnmounted(() => clearInterval(timer));
</script>

<template>
  <p v-if="rows.length === 0" class="none">No value is calibrated yet.</p>
  <div v-else class="rows">
    <template v-for="row in rows" :key="`${row.name}/${row.kind}`">
      <span>{{ row.name }}</span>
      <span class="kind">{{ row.kind }}</span>
      <span class="mono value">{{ row.text }}</span>
    </template>
  </div>
</template>

<style scoped>
.rows {
  display: grid;
  grid-template-columns: minmax(0, 1fr) max-content max-content;
  align-items: center;
  gap: var(--space-1) var(--space-3);
}
.kind {
  color: var(--text-muted);
  font-size: 12px;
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
