<script setup lang="ts">
/**
 * @file App.vue
 * @brief The frame of the page: the status bar on top, the menu on the side, and the screen next to it.
 *
 * A screen that is locked is grey in the menu, and is not shown either when its address is opened by hand: the
 * reason stands in its place.
 */
import { Lock } from '@lucide/vue';
import { computed } from 'vue';
import { useRoute } from 'vue-router';
import { calibrations, setups, system } from '../horus';
import { locks } from '../horus/locks';
import { screens } from '../router';
import StatusStrip from './StatusStrip.vue';

const route = useRoute();

/** Why each screen cannot be used now, empty when it can. */
const locked = computed(() =>
  locks({
    connected: system.state.connected,
    mode: system.state.mode,
    moving: system.state.mayMove.length > 0,
    session: system.state.session !== null,
    trial: Boolean(system.state.session?.trial),
    nodes: calibrations.state.nodes.length,
    sensors: system.state.session?.sensors.length ?? 0,
    setup: setups.state.known ? setups.state.status : null,
  }),
);

/** The screen that the address names. */
const open = computed(() => screens.find((screen) => screen.name === route.meta.screen));
/** Why that screen is not shown, empty when it is. */
const reason = computed(() => (open.value ? locked.value[open.value.name] : ''));
/** The sub tabs to show: those of the open screen, when it has more than one. */
const tabs = computed(() => {
  const all = open.value?.tabs ?? [];
  return all.length > 1 && !reason.value ? all : [];
});
</script>

<template>
  <div class="shell">
    <StatusStrip />
    <div class="shell__body">
      <nav class="menu" aria-label="Screens">
        <template v-for="screen in screens" :key="screen.name">
          <span
            v-if="locked[screen.name]"
            class="menu__item menu__item--locked"
            aria-disabled="true"
            :title="`Not now: ${locked[screen.name]}`"
          >
            <component :is="screen.icon" :size="18" aria-hidden="true" />
            <span class="menu__label">{{ screen.title }}</span>
          </span>
          <RouterLink v-else :to="`/${screen.name}`" class="menu__item">
            <component :is="screen.icon" :size="18" aria-hidden="true" />
            <span class="menu__label">{{ screen.title }}</span>
          </RouterLink>
        </template>
      </nav>

      <main class="shell__content">
        <nav v-if="tabs.length > 0 && open" class="tabs" :aria-label="`Parts of ${open.title}`">
          <RouterLink v-for="tab in tabs" :key="tab.path" :to="`/${open.name}/${tab.path}`" class="tabs__tab">
            {{ tab.title }}
          </RouterLink>
        </nav>
        <div v-if="reason && open" class="locked" role="status">
          <Lock :size="22" aria-hidden="true" />
          <h1>{{ open.title }} cannot be used now</h1>
          <p>The reason: {{ reason }}.</p>
          <p v-if="reason === 'no setup runs'">Start one in <RouterLink to="/setup">Setup</RouterLink>.</p>
        </div>
        <RouterView v-else />
      </main>
    </div>
  </div>
</template>

<style scoped>
.shell {
  display: flex;
  flex-direction: column;
  height: 100%;
}
.shell__body {
  display: flex;
  flex: 1;
  min-height: 0;
}
.shell__content {
  flex: 1;
  min-width: 0;
  overflow-y: auto;
}
.menu {
  display: flex;
  flex-direction: column;
  gap: var(--space-1);
  width: 190px;
  flex: none;
  padding: var(--space-4) var(--space-3);
  background: var(--bg-elevated);
  border-right: 1px solid var(--border);
}
.menu__item {
  display: flex;
  align-items: center;
  gap: var(--space-3);
  padding: var(--space-3);
  border-left: 3px solid transparent;
  border-radius: var(--radius);
  color: var(--text-muted);
  font-weight: 500;
  text-decoration: none;
}
.menu__item:hover:not(.menu__item--locked) {
  background: var(--bg);
  color: var(--text);
}
.menu__item.router-link-active {
  border-left-color: var(--accent);
  background: var(--accent-muted);
  color: var(--text);
}
.menu__item--locked {
  opacity: 0.4;
  cursor: not-allowed;
}
.tabs {
  display: flex;
  gap: var(--space-1);
  padding: 0 var(--space-5);
  border-bottom: 1px solid var(--border);
}
.tabs__tab {
  padding: var(--space-3) var(--space-4) var(--space-2);
  border-bottom: 2px solid transparent;
  color: var(--text-muted);
  font-weight: 500;
  text-decoration: none;
}
.tabs__tab:hover {
  color: var(--text);
}
.tabs__tab.router-link-active {
  border-bottom-color: var(--accent);
  color: var(--text);
}
.locked {
  display: grid;
  justify-items: center;
  gap: var(--space-2);
  padding: var(--space-8) var(--space-5);
  color: var(--text-muted);
  text-align: center;
}
.locked h1 {
  font-size: 18px;
  font-weight: 700;
  color: var(--text);
}
@media (max-width: 760px) {
  .shell__body {
    flex-direction: column-reverse;
  }
  .menu {
    flex-direction: row;
    justify-content: space-around;
    width: auto;
    padding: var(--space-1);
    border-right: none;
    border-top: 1px solid var(--border);
  }
  .menu__item {
    flex-direction: column;
    gap: 2px;
    padding: var(--space-2) var(--space-1);
    border-left: none;
    border-top: 3px solid transparent;
    font-size: 11px;
  }
  .menu__item.router-link-active {
    border-top-color: var(--accent);
  }
  .tabs {
    padding: 0 var(--space-3);
  }
}
</style>
