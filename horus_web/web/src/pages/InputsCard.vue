<script lang="ts">
import { ref } from 'vue';

/** The device whose sliders are shown; empty for the first one. It is kept when another screen is shown. */
const chosen = ref('');
</script>

<script setup lang="ts">
/**
 * @file InputsCard.vue
 * @brief Card of the screen Run: the inputs of the behavior that runs, such as a movement by hand. One tab per
 * device whose behavior takes inputs, with a slider and a box for each.
 *
 * The page knows nothing of the behavior: the generator server of the device says what it takes. An input that is
 * the position of a joint has the range of the joint in the description of the device; any other one, such as a
 * stimulation channel, has the range that the safety controller of the device gives it. One without a range, such as
 * how many steps a walk takes, has only a box.
 *
 * Only a finger or a mouse that lets go, or the Enter key, sends a value. A key that moves the slider (an arrow,
 * Home, End) only moves it on the screen: one stray key must not send a joint across its range. The box next to a
 * slider sends with Enter, and with nothing else.
 *
 * The behavior ends with the protocol: Stop ends both, and the safety controller then gives every command what its
 * stop setting says, such as zero for a stimulation.
 */
import { computed, onMounted, onUnmounted, reactive } from 'vue';
import { inputs, system } from '../horus';
import { SPEED, SPEEDS, shown as display, places, typed } from '../horus/inputs';
import type { Control, Device, Plain, Slider } from '../horus/inputs';
import { numberOf } from '../horus/numbers';

const state = system.state;
/** The devices whose behavior takes inputs now. */
const devices = computed(() => inputs.state.devices.filter((one) => one.behavior !== ''));
const device = computed(() => devices.value.find((one) => one.name === chosen.value) ?? devices.value[0]);
/** Part of the largest velocity of each joint that a movement uses. */
const speed = ref<number>(SPEED);
/** Where the operator holds a slider now, by input, until it is let go. */
const held = reactive<Record<string, number>>({});
/** The shown device may be moved now: the supervisor lists it. */
const ready = computed(() => device.value !== undefined && state.mayMove.includes(device.value.name));

/** What the operator types into the box of an input, until it is sent or given up. */
const entered = reactive<Record<string, string>>({});

let close = () => {};
onMounted(() => (close = inputs.open()));
onUnmounted(() => close());

/**
 * Write a position of a joint for the operator.
 *
 * @param joint The joint.
 * @param value The position [rad], or [m] for a joint that slides; null when it is not known.
 * @returns Degrees or millimeters with one decimal and the unit, or a dash.
 */
function shown(joint: Slider, value: number | null): string {
  if (value === null) {
    return '–';
  }
  return `${display(joint, value).toFixed(1)}${joint.kind === 'revolute' ? '°' : ' mm'}`;
}

/**
 * Give what the box of a joint shows: what the operator types, else where the joint goes, else where it is.
 *
 * @param joint The joint.
 * @returns The text of the box, a number with one decimal, or nothing when the place is not known.
 */
function boxed(joint: Slider): string {
  const value = joint.target ?? joint.position;
  return entered[joint.name] ?? (value === null ? '' : display(joint, value).toFixed(1));
}

/**
 * The operator pressed Enter in the box of a joint: move the joint to the number in it.
 *
 * @param of The device.
 * @param joint The joint.
 */
function send(of: Device, joint: Slider): void {
  const target = typed(joint, entered[joint.name] ?? '');
  delete entered[joint.name];
  if (target !== null && ready.value) {
    void inputs.move(of.name, joint.name, target, speed.value);
  }
}

/**
 * Write a value of a control with as many decimals as its range needs.
 *
 * @param control The control.
 * @param value The value, in the unit of the command; null when it is not known.
 * @returns The number as text, or a dash.
 */
function valued(control: Control, value: number | null): string {
  return value === null ? '–' : value.toFixed(places(control.lower, control.upper));
}

/**
 * Give the place of the slider of a control: where the operator holds it, else the value it is set to, else what
 * the device reports.
 *
 * @param control The control.
 * @returns The value, in the unit of the command.
 */
function set(control: Control): number {
  return held[control.command] ?? control.held ?? control.value ?? Math.min(Math.max(0, control.lower), control.upper);
}

/**
 * The operator let the slider of a control go, or pressed Enter on it or in its box: set the command there.
 *
 * @param of The device.
 * @param control The control.
 * @param typedValue What the box holds, when it comes from the box.
 */
function keep(of: Device, control: Control, typedValue?: string): void {
  const target = typedValue === undefined ? held[control.command] : numberOf(typedValue);
  delete held[control.command];
  delete entered[control.command];
  if (target !== undefined && Number.isFinite(target) && ready.value) {
    void inputs.hold(of.name, control.command, target);
  }
}

/**
 * The operator pressed Enter in the box of an input without a range: set it to the number in it.
 *
 * @param of The device.
 * @param input The input.
 */
function give(of: Device, input: Plain): void {
  const value = numberOf(entered[input.name] ?? '');
  delete entered[input.name];
  if (Number.isFinite(value) && ready.value) {
    void inputs.give(of.name, input.name, value);
  }
}

/**
 * Give the place of a slider: where the operator holds it, else where the joint goes, else where it is.
 *
 * @param joint The joint.
 * @returns The position [rad] or [m].
 */
function place(joint: Slider): number {
  return held[joint.name] ?? joint.target ?? joint.position ?? joint.lower;
}

/**
 * Give where the joint is inside its range, for the mark below the slider.
 *
 * @param joint The joint.
 * @returns 0 at the lower limit to 100 at the upper one [%].
 */
function share(joint: Slider): number {
  const part = ((joint.position ?? joint.lower) - joint.lower) / (joint.upper - joint.lower);
  return Math.min(Math.max(part, 0), 1) * 100;
}

/**
 * The operator let a slider go, or pressed Enter on it: move its joint there.
 *
 * @param of The device.
 * @param joint The joint.
 */
function release(of: Device, joint: Slider): void {
  const target = held[joint.name];
  delete held[joint.name];
  if (target !== undefined && ready.value) {
    void inputs.move(of.name, joint.name, target, speed.value);
  }
}

/**
 * Keep the pointer on a slider that is pressed, so that letting go is noticed also outside of it.
 *
 * @param event The press.
 */
function grab(event: PointerEvent): void {
  (event.target as HTMLInputElement).setPointerCapture(event.pointerId);
}
</script>

<template>
  <section class="card" aria-labelledby="inputs-title">
    <h2 id="inputs-title" class="card__title">By hand</h2>
    <p class="hint">
      The behavior that runs takes these values. Move a slider and let it go, or type a number into its box and press
      Enter: the value goes there and stays, until the protocol ends.
    </p>
    <p v-if="device && !ready" class="hint" role="status">
      <span class="mono">{{ device.name }}</span> cannot be moved: the supervisor does not list it as a device that
      may move.
    </p>
    <template v-if="device">
      <nav v-if="devices.length > 1" class="devices" aria-label="Devices">
        <button
          v-for="one in devices"
          :key="one.name"
          class="devices__tab"
          :class="{ 'devices__tab--on': one.name === device.name }"
          type="button"
          @click="chosen = one.name"
        >
          {{ one.name }}
        </button>
      </nav>

      <div class="bar">
        <span class="mono bar__device">{{ device.name }}</span>
        <span class="bar__behavior">{{ device.behavior }}</span>
        <label v-if="device.joints.length > 0" class="bar__speed">
          Speed
          <select v-model.number="speed" :disabled="!ready">
            <option v-for="one in SPEEDS" :key="one" :value="one">{{ one * 100 }} % of the limit of the joint</option>
          </select>
        </label>
      </div>

      <template v-if="device.controls.length > 0">
        <ul class="joints">
          <li
            v-for="control in device.controls"
            :key="control.command"
            class="joint joint--control"
            :class="{ 'joint--moving': control.held !== null }"
          >
            <label :for="`slider-${control.command}`" class="mono joint__name">{{ control.command }}</label>
            <div class="joint__slider">
              <input
                :id="`slider-${control.command}`"
                type="range"
                :min="control.lower"
                :max="control.upper"
                :step="(control.upper - control.lower) / 400"
                :value="set(control)"
                :disabled="!ready"
                @input="held[control.command] = Number(($event.target as HTMLInputElement).value)"
                @pointerdown="grab"
                @pointerup="keep(device, control)"
                @pointercancel="delete held[control.command]"
                @keydown.enter.prevent="keep(device, control)"
                @keydown.escape="delete held[control.command]"
                @blur="delete held[control.command]"
              />
              <div class="joint__limits mono" aria-hidden="true">
                <span>{{ valued(control, control.lower) }}</span>
                <span>{{ valued(control, control.upper) }}</span>
              </div>
            </div>
            <label class="joint__box mono">
              <input
                type="number"
                :aria-label="`Value of ${control.command}, sent with Enter`"
                :min="control.lower"
                :max="control.upper"
                :step="(control.upper - control.lower) / 100"
                :value="entered[control.command] ?? valued(control, control.held ?? control.value ?? null).replace('–', '')"
                :disabled="!ready"
                @input="entered[control.command] = ($event.target as HTMLInputElement).value"
                @keydown.enter.prevent="keep(device, control, entered[control.command] ?? '')"
                @keydown.escape="delete entered[control.command]"
                @blur="delete entered[control.command]"
              />
            </label>
            <div class="joint__values mono">
              <span title="What the device reports">{{ valued(control, control.value) }}</span>
              <span v-if="held[control.command] !== undefined" class="joint__target"
                >→ {{ valued(control, held[control.command]) }}</span
              >
              <span v-else-if="control.held !== null" class="joint__target">set to {{ valued(control, control.held) }}</span>
            </div>
          </li>
        </ul>
      </template>
      <ul v-if="device.joints.length > 0" class="joints">
        <li v-for="joint in device.joints" :key="joint.name" class="joint" :class="{ 'joint--moving': joint.target !== null }">
          <label :for="`slider-${joint.name}`" class="mono joint__name">{{ joint.name }}</label>
          <div class="joint__slider">
            <input
              :id="`slider-${joint.name}`"
              type="range"
              :min="joint.lower"
              :max="joint.upper"
              :step="(joint.upper - joint.lower) / 400"
              :value="place(joint)"
              :disabled="!ready || joint.position === null"
              @input="held[joint.name] = Number(($event.target as HTMLInputElement).value)"
              @pointerdown="grab"
              @pointerup="release(device, joint)"
              @pointercancel="delete held[joint.name]"
              @keydown.enter.prevent="release(device, joint)"
              @keydown.escape="delete held[joint.name]"
              @blur="delete held[joint.name]"
            />
            <div class="joint__range" aria-hidden="true">
              <span class="joint__mark" :style="{ left: `${share(joint)}%` }" />
            </div>
            <div class="joint__limits mono" aria-hidden="true">
              <span>{{ shown(joint, joint.lower) }}</span>
              <span>{{ shown(joint, joint.upper) }}</span>
            </div>
          </div>
          <label class="joint__box mono">
            <input
              type="number"
              :aria-label="`Position of ${joint.name}, sent with Enter`"
              :min="display(joint, joint.lower).toFixed(1)"
              :max="display(joint, joint.upper).toFixed(1)"
              step="0.1"
              :value="boxed(joint)"
              :disabled="!ready || joint.position === null"
              @input="entered[joint.name] = ($event.target as HTMLInputElement).value"
              @keydown.enter.prevent="send(device, joint)"
              @keydown.escape="delete entered[joint.name]"
              @blur="delete entered[joint.name]"
            />
            {{ joint.kind === 'revolute' ? '°' : 'mm' }}
          </label>
          <div class="joint__values mono">
            <span title="Where the joint is">{{ shown(joint, joint.position) }}</span>
            <span v-if="held[joint.name] !== undefined" class="joint__target">→ {{ shown(joint, held[joint.name]) }}</span>
            <span v-else-if="joint.target !== null" class="joint__target">→ {{ shown(joint, joint.target) }}</span>
          </div>
        </li>
      </ul>
      <ul v-if="device.plain.length > 0" class="joints">
        <li v-for="input in device.plain" :key="input.name" class="joint joint--plain">
          <label :for="`box-${input.name}`" class="mono joint__name">{{ input.name }}</label>
          <span class="joint__box mono">
            <input
              :id="`box-${input.name}`"
              type="number"
              step="any"
              title="Sent with Enter"
              :value="entered[input.name] ?? input.held ?? ''"
              :disabled="!ready"
              @input="entered[input.name] = ($event.target as HTMLInputElement).value"
              @keydown.enter.prevent="give(device, input)"
              @keydown.escape="delete entered[input.name]"
              @blur="delete entered[input.name]"
            />
          </span>
          <div class="joint__values mono">{{ input.held === null ? 'not set' : `set to ${input.held}` }}</div>
        </li>
      </ul>
      <p v-if="device.problem" class="refused" role="alert">The value was refused: {{ device.problem }}</p>
    </template>
  </section>
</template>

<style scoped>
.devices {
  display: flex;
  gap: var(--space-1);
  margin-top: var(--space-4);
  border-bottom: 1px solid var(--border);
}
.devices__tab {
  padding: var(--space-2) var(--space-4);
  background: transparent;
  border: none;
  border-bottom: 2px solid transparent;
  color: var(--text-muted);
  font-weight: 500;
}
.devices__tab--on {
  border-bottom-color: var(--accent);
  color: var(--text);
}
.bar {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: var(--space-3) var(--space-5);
  margin-top: var(--space-4);
}
.bar__device {
  font-weight: 700;
}
.bar__behavior {
  color: var(--text-muted);
}
.bar__speed {
  display: inline-flex;
  align-items: center;
  gap: var(--space-2);
  margin-right: auto;
  color: var(--text-muted);
}
.bar__speed select {
  min-height: 36px;
  padding: 0 var(--space-2);
  background: var(--bg);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  color: var(--text);
}
.joints {
  list-style: none;
  display: grid;
  gap: var(--space-1);
  margin-top: var(--space-4);
}
.joint {
  display: grid;
  grid-template-columns: minmax(150px, 220px) minmax(0, 1fr) max-content 150px;
  align-items: center;
  gap: var(--space-4);
  padding: var(--space-2) var(--space-3);
  border-left: 3px solid transparent;
  border-radius: var(--radius-sm);
}
.joint--moving {
  border-left-color: var(--accent);
  background: var(--accent-muted);
}
.joint__name {
  font-size: 13px;
  overflow-wrap: anywhere;
}
/* A control of another kind: its name is long and its numbers have many digits, so the name has a line of its own. */
.joint--control {
  grid-template-columns: minmax(0, 1fr) max-content minmax(150px, max-content);
  row-gap: var(--space-1);
}
.joint--control .joint__name {
  grid-column: 1 / -1;
}
.joint--control .joint__box input {
  width: 128px;
}
.joint--control .joint__values {
  flex-direction: column;
  gap: 0;
}
/* An input without a range has no slider: its box follows its name. */
.joint--plain {
  grid-template-columns: minmax(150px, 220px) max-content minmax(0, 1fr);
}
.joint__slider input {
  display: block;
  width: 100%;
  margin: 0;
  accent-color: var(--accent);
}
.joint__range {
  position: relative;
  height: 6px;
  margin: var(--space-1) 8px 0;
  background: var(--bg-inset);
  border-radius: 3px;
}
.joint__mark {
  position: absolute;
  top: -2px;
  width: 3px;
  height: 10px;
  margin-left: -1px;
  background: var(--success);
  border-radius: 1px;
}
.joint__limits {
  display: flex;
  justify-content: space-between;
  margin-top: 2px;
  color: var(--text-faint);
  font-size: 11px;
}
.joint__box {
  display: inline-flex;
  align-items: center;
  gap: var(--space-1);
  color: var(--text-muted);
  font-size: 13px;
}
.joint__box input {
  width: 84px;
  min-height: 32px;
  padding: 0 var(--space-2);
  background: var(--bg);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  color: var(--text);
  font: inherit;
  text-align: right;
}
.joint__box input:disabled {
  opacity: 0.45;
}
.joint__values {
  display: flex;
  gap: var(--space-2);
  font-size: 13px;
  white-space: nowrap;
}
.joint__target {
  color: var(--accent);
}
@media (max-width: 760px) {
  .joint {
    grid-template-columns: minmax(0, 1fr);
    gap: var(--space-1);
  }
}
</style>
