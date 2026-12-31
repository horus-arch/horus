<script setup lang="ts">
/**
 * @file FootContactView.vue
 * @brief Shows `human_msgs/FootContact`: for each foot, which part touches the ground, and the force.
 */
import { reactive } from 'vue';
import { useTopic } from './useTopic';

const props = defineProps<{ topic: string }>();

const SIDES = ['foot', 'left foot', 'right foot'];

/** One foot as it is shown. */
interface Foot {
  name: string;
  contact: boolean;
  regions: boolean;
  heel: boolean;
  midfoot: boolean;
  forefoot: boolean;
  force: string;
}

/** The feet, by the side that the message gives. */
const feet = reactive<Record<number, Foot>>({});

useTopic<{
  side: number;
  contact: boolean;
  regions_known: boolean;
  heel_contact: boolean;
  midfoot_contact: boolean;
  forefoot_contact: boolean;
  normal_force: number;
}>(
  () => props.topic,
  (message) => {
    const foot = {
      name: SIDES[message.side] ?? 'foot',
      contact: message.contact,
      regions: message.regions_known,
      heel: message.heel_contact,
      midfoot: message.midfoot_contact,
      forefoot: message.forefoot_contact,
      force: Number.isFinite(message.normal_force) ? `${message.normal_force.toFixed(0)} N` : '-',
    };
    if (JSON.stringify(foot) !== JSON.stringify(feet[message.side])) {
      feet[message.side] = foot;
    }
  },
);
</script>

<template>
  <p v-if="Object.keys(feet).length === 0" class="none">No data yet.</p>
  <div v-else class="feet">
    <div v-for="foot in feet" :key="foot.name" class="foot">
      <span class="foot__name">{{ foot.name }}</span>
      <template v-if="foot.regions">
        <span class="zone" :class="{ 'zone--on': foot.heel }">heel</span>
        <span class="zone" :class="{ 'zone--on': foot.midfoot }">midfoot</span>
        <span class="zone" :class="{ 'zone--on': foot.forefoot }">forefoot</span>
      </template>
      <!-- the sensor cannot tell the parts of the foot apart -->
      <span v-else class="zone" :class="{ 'zone--on': foot.contact }">ground</span>
      <span class="mono foot__force">{{ foot.force }}</span>
    </div>
  </div>
</template>

<style scoped>
.feet {
  display: grid;
  gap: var(--space-2);
}
.foot {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: var(--space-2);
}
.foot__name {
  min-width: 76px;
}
.foot__force {
  margin-left: auto;
  color: var(--text-muted);
  font-size: 12px;
}
.zone {
  padding: 0 var(--space-2);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  color: var(--text-faint);
  font-size: 12px;
}
.zone--on {
  background: var(--success-muted);
  border-color: var(--success);
  color: var(--success);
}
.none {
  color: var(--text-muted);
}
</style>
