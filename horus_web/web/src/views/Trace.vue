<script setup lang="ts">
/**
 * @file Trace.vue
 * @brief A small moving curve of one value: the last seconds of a signal.
 *
 * The values are kept outside of what Vue watches and are drawn at most once per frame of the screen, so a
 * fast signal does not slow the page down.
 */
import { onMounted, onUnmounted, ref } from 'vue';

const props = withDefaults(
  defineProps<{
    /** Number of values that are kept: the width of the curve. */
    length?: number;
    /** Smallest top of the scale. The scale grows with the values, and starts at zero. */
    floor?: number;
  }>(),
  { length: 250, floor: 0 },
);

const canvas = ref<HTMLCanvasElement | null>(null);
const values: number[] = [];
let dirty = false;
let frame = 0;

/**
 * Add the newest value of the signal.
 *
 * @param value The value. One that is not a number is drawn as a gap.
 */
function add(value: number): void {
  values.push(value);
  if (values.length > props.length) {
    values.shift();
  }
  dirty = true;
}

/** Draw the curve, when there is something new. */
function draw(): void {
  frame = requestAnimationFrame(draw);
  const element = canvas.value;
  if (!dirty || !element) {
    return;
  }
  dirty = false;
  const scale = window.devicePixelRatio || 1;
  const width = element.clientWidth * scale;
  const height = element.clientHeight * scale;
  if (element.width !== width || element.height !== height) {
    element.width = width;
    element.height = height;
  }
  const context = element.getContext('2d');
  if (!context) {
    return;
  }
  context.clearRect(0, 0, width, height);
  const top = Math.max(props.floor, ...values.filter(Number.isFinite)) || 1;
  context.strokeStyle = getComputedStyle(element).color;
  context.lineWidth = 1.5 * scale;
  context.beginPath();
  let pen = false;
  values.forEach((value, i) => {
    if (!Number.isFinite(value)) {
      pen = false;
      return;
    }
    const x = (i / (props.length - 1)) * width;
    const y = height - (Math.max(value, 0) / top) * (height - 2 * scale) - scale;
    if (pen) {
      context.lineTo(x, y);
    } else {
      context.moveTo(x, y);
    }
    pen = true;
  });
  context.stroke();
}

onMounted(() => {
  frame = requestAnimationFrame(draw);
});
onUnmounted(() => cancelAnimationFrame(frame));

defineExpose({ add });
</script>

<template>
  <canvas ref="canvas" class="trace" aria-hidden="true" />
</template>

<style scoped>
.trace {
  display: block;
  width: 100%;
  height: 34px;
  color: var(--accent);
  background: var(--bg-inset);
  border-radius: var(--radius-sm);
}
</style>
