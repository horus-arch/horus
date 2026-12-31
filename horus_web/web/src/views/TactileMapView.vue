<script setup lang="ts">
/**
 * @file TactileMapView.vue
 * @brief Shows `human_msgs/TactileMap`: every cell of a surface at its place, darker with more load.
 *
 * Where the cells are comes from the topic with `_info` next to the data. Until it is known the cells are drawn in a
 * row, in the order of the message. The front of the surface, the toes of an insole, is at the top.
 */
import { computed, reactive, ref } from 'vue';
import { useTopic } from './useTopic';

const props = defineProps<{ topic: string }>();

/** Largest distance between the middle of a cell and the border of the drawing [m]. */
const MARGIN = 0.025;

/** How each kind of value is shown: its unit, what it is multiplied with, its digits, and the least full shade. */
const KINDS = {
  force: { unit: 'N', scale: 1, digits: 0, full: 20 },
  pressure: { unit: 'kPa', scale: 0.001, digits: 1, full: 10000 },
  share: { unit: '% of the range', scale: 100, digits: 0, full: 1 },
};

/** The cells of the last message: the value as text, and how dark the cell is, 0 to 1. */
const cells = reactive<{ text: string; shade: number }[]>([]);
const kind = ref<keyof typeof KINDS>('force');
/** What the sensor said about its cells: where each is on the screen [m], and whether their unit is known. */
const places = ref<{ x: number; y: number }[]>([]);
const calibrated = ref(true);

useTopic<{ position: { x: number; y: number }[]; signal: { calibrated: boolean } }>(
  () => `${props.topic}_info`,
  (info) => {
    /* x is to the front and y to the left, so on the screen: up, and to the left */
    places.value = info.position.map(({ x, y }) => ({ x: -y, y: -x }));
    calibrated.value = info.signal.calibrated;
  },
);

useTopic<{ force: Float32Array; pressure: Float32Array }>(
  () => props.topic,
  (message) => {
    const values = message.force.length > 0 ? message.force : message.pressure;
    kind.value = !calibrated.value ? 'share' : message.force.length > 0 ? 'force' : 'pressure';
    const { scale, digits, full } = KINDS[kind.value];
    const top = values.reduce((most, value) => (Number.isFinite(value) && value > most ? value : most), full);
    values.forEach((value, i) => {
      const known = Number.isFinite(value);
      const text = known ? (value * scale + 0).toFixed(digits).replace(/^-(0(\.0+)?)$/, '$1') : 'broken';
      const shade = known ? Math.round((Math.max(value, 0) / top) * 10) / 10 : 0;
      if (cells[i]?.text !== text || cells[i]?.shade !== shade) {
        cells[i] = { text, shade };
      }
    });
    cells.length = values.length;
  },
);

/** The part of the surface that is drawn [m], or nothing when the places do not belong to these cells. */
const box = computed(() => {
  if (places.value.length === 0 || places.value.length !== cells.length) {
    return undefined;
  }
  const xs = places.value.map(({ x }) => x);
  const ys = places.value.map(({ y }) => y);
  const [left, up] = [Math.min(...xs) - MARGIN, Math.min(...ys) - MARGIN];
  return { left, up, width: Math.max(...xs) + MARGIN - left, height: Math.max(...ys) + MARGIN - up };
});

/** Radius of a cell [m]: neighbours do not touch. */
const radius = computed(() => {
  let nearest = 2 * MARGIN;
  places.value.forEach((a, i) => {
    for (const b of places.value.slice(i + 1)) {
      nearest = Math.min(nearest, Math.hypot(a.x - b.x, a.y - b.y));
    }
  });
  return Math.min(0.45 * nearest, 0.8 * MARGIN);
});
</script>

<template>
  <p v-if="cells.length === 0" class="none">No data yet.</p>
  <div v-else class="surface">
    <svg v-if="box" class="map" :viewBox="`${box.left} ${box.up} ${box.width} ${box.height}`">
      <rect class="sole" :x="box.left" :y="box.up" :width="box.width" :height="box.height" :rx="MARGIN" />
      <g v-for="(cell, i) in cells" :key="i">
        <title>cell {{ i + 1 }}</title>
        <circle class="spot" :cx="places[i]?.x" :cy="places[i]?.y" :r="radius" :fill-opacity="cell.shade" />
        <text class="mono value" :x="places[i]?.x" :y="places[i]?.y" :font-size="0.62 * radius">{{ cell.text }}</text>
      </g>
    </svg>
    <div v-else class="cells">
      <span v-for="(cell, i) in cells" :key="i" class="cell mono" :title="`cell ${i + 1}`">
        <span class="cell__shade" :style="{ opacity: cell.shade }" />
        <span class="cell__text">{{ cell.text }}</span>
      </span>
    </div>
    <span class="unit">{{ KINDS[kind].unit }}</span>
  </div>
</template>

<style scoped>
.surface {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: var(--space-2);
}
.map {
  height: 220px;
  max-width: 100%;
}
.sole {
  fill: none;
  stroke: var(--border-strong);
  stroke-width: 0.001;
}
.spot {
  fill: var(--accent-muted);
  stroke: var(--border-strong);
  stroke-width: 0.001;
}
.value {
  fill: currentColor;
  text-anchor: middle;
  dominant-baseline: central;
}
.cells {
  display: flex;
  flex-wrap: wrap;
  gap: var(--space-1);
}
.cell {
  position: relative;
  min-width: 46px;
  padding: 2px var(--space-2);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  font-size: 12px;
  text-align: center;
  overflow: hidden;
}
.cell__shade {
  position: absolute;
  inset: 0;
  background: var(--accent-muted);
}
.cell__text {
  position: relative;
}
.unit {
  color: var(--text-muted);
  font-size: 12px;
}
.none {
  color: var(--text-muted);
}
</style>
