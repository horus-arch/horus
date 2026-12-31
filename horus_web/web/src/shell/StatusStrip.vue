<script setup lang="ts">
/**
 * @file StatusStrip.vue
 * @brief The bar that is always there: the mode, a light for every device and sensor, the setup, the subject, the
 * load of the computer, the emergency stop.
 */
import { Boxes, Cpu, MemoryStick, Moon, Sun, User } from '@lucide/vue';
import { computed, ref } from 'vue';
import { setups, system } from '../horus';
import { applyTheme, storedTheme } from '../theme/theme';
import mark from '../assets/horus-mark.png';
import DriverLights from './DriverLights.vue';
import ModeBadge from './ModeBadge.vue';
import StopButton from './StopButton.vue';

const state = system.state;
const theme = ref(storedTheme());

/**
 * Write a size as gigabytes with one decimal.
 *
 * @param bytes The size [bytes].
 * @returns The text, without the unit.
 */
function gigabytes(bytes: number): string {
  return (bytes / 1024 ** 3).toFixed(1);
}

const memory = computed(() =>
  state.computer ? `${gigabytes(state.computer.memory)} / ${gigabytes(state.computer.memoryTotal)} GB` : '',
);

/** What to say in place of the mode while no setup runs: no supervisor is then no fault. */
const idle = computed(() => {
  if (!state.connected || state.mode !== 'SILENT' || !setups.state.known) {
    return '';
  }
  return { none: 'No setup', starting: 'Starting', stopping: 'Stopping', failed: 'Setup failed', running: '' }[
    setups.state.status
  ];
});

/** The title of the setup that starts, runs or stops; empty without one, and when no launcher speaks. */
const setup = computed(() => {
  const { setup: name, setups: all, status } = setups.state;
  return status === 'none' ? '' : (all.find((one) => one.name === name)?.title ?? name);
});

/** Change between the light and the dark look. */
function toggle(): void {
  theme.value = theme.value === 'dark' ? 'light' : 'dark';
  applyTheme(theme.value);
}
</script>

<template>
  <header class="strip">
    <!-- What is said here wraps to a second line when it is long. The stop never moves. -->
    <div class="strip__said">
      <div class="strip__brand">
        <img :src="mark" alt="HORUS" height="30" :class="{ 'strip__logo--light': theme === 'light' }" />
      </div>

      <div class="strip__mode">
        <span v-if="idle" class="strip__idle">{{ idle }}</span>
        <ModeBadge v-else :mode="state.mode" />
        <span v-if="!state.connected" class="strip__reason">no connection to {{ system.bridge.url }}</span>
        <span v-else-if="state.mode !== 'SILENT' && state.supervisor" class="strip__reason">
          {{ state.supervisor.reason }}
        </span>
      </div>

      <DriverLights />

      <div class="strip__facts">
        <span v-if="setup" class="strip__fact" title="The setup that runs">
          <Boxes :size="15" aria-hidden="true" />
          {{ setup }}
        </span>
        <span v-if="state.session" class="strip__fact" title="The selected subject">
          <User :size="15" aria-hidden="true" />
          {{ state.session.subject || 'no subject' }}
        </span>
        <span v-if="state.session?.trial" class="strip__fact strip__fact--recording" title="A trial is recorded">
          <span class="strip__dot" aria-hidden="true" />
          recording
        </span>
        <span v-if="state.computer" class="strip__fact mono" title="Use of all processors of the computer">
          <Cpu :size="15" aria-hidden="true" />
          {{ state.computer.processor }} %
        </span>
        <span v-if="state.computer" class="strip__fact mono" title="Memory of the computer in use">
          <MemoryStick :size="15" aria-hidden="true" />
          {{ memory }}
        </span>
      </div>

      <button class="strip__theme" type="button" aria-label="Change between light and dark" @click="toggle">
        <Sun v-if="theme === 'dark'" :size="17" aria-hidden="true" />
        <Moon v-else :size="17" aria-hidden="true" />
      </button>
    </div>
    <StopButton />
  </header>
</template>

<style scoped>
.strip {
  display: flex;
  align-items: flex-start;
  gap: var(--space-5);
  padding: var(--space-3) var(--space-5);
  background: var(--bg-elevated);
  border-bottom: 1px solid var(--border);
}
.strip__said {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: var(--space-3) var(--space-5);
  flex: 1;
  min-width: 0;
  min-height: 44px;
}
.strip__brand {
  display: flex;
  align-items: center;
  gap: var(--space-2);
}
.strip__logo--light {
  filter: invert(1) opacity(0.85);
}
.strip__mode {
  display: flex;
  align-items: center;
  gap: var(--space-3);
  flex: 1 1 260px;
  min-width: 0;
}
.strip__idle {
  padding: var(--space-1) var(--space-3);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  color: var(--text-muted);
  font-size: 13px;
  font-weight: 700;
  letter-spacing: 0.08em;
  text-transform: uppercase;
  white-space: nowrap;
}
.strip__reason {
  color: var(--text-muted);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.strip__facts {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: var(--space-2) var(--space-4);
  color: var(--text-muted);
  font-size: 13px;
}
.strip__fact {
  display: inline-flex;
  align-items: center;
  gap: var(--space-1);
  white-space: nowrap;
}
.strip__fact--recording {
  color: var(--danger);
  font-weight: 500;
}
.strip__dot {
  width: 9px;
  height: 9px;
  border-radius: 50%;
  background: var(--danger);
}
.strip__theme {
  margin-left: auto;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 36px;
  height: 36px;
  background: transparent;
  border: 1px solid var(--border);
  border-radius: var(--radius);
  color: var(--text-muted);
}
.strip__theme:hover {
  border-color: var(--border-strong);
  color: var(--text);
}
</style>
