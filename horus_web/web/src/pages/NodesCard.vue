<script setup lang="ts">
/**
 * @file NodesCard.vue
 * @brief The nodes of the setup, each with its state, and a way to start, stop and restart one.
 *
 * The lifecycle manager of the setup says which nodes it brings up, and does what a button asks. A stop brings a
 * node down and disconnects it, so that a sensor can be switched off or connected again; a start brings it up; a
 * restart does both. The other nodes are not touched.
 */
import { Play, RotateCw, Square } from '@lucide/vue';
import { computed, ref } from 'vue';
import { system } from '../horus';
import { NODE } from '../horus/system';

const state = system.state;
/** The drivers that are no lifecycle nodes: HORUS starts their programs, and can do nothing else with them. */
const plain = computed(() => (state.session?.sensors ?? []).filter(({ lifecycle }) => !lifecycle));
/** The node that a request works on: every button is off until the manager answers. */
const busy = ref('');
/** Why the last request was not done, empty when it was. */
const problem = ref('');

/**
 * Why no node can be started or stopped now, empty when it can. The lifecycle manager does not refuse by
 * itself: a node that the supervisor needs and that is stopped while a device moves is an emergency stop.
 */
const locked = computed(() => {
  if (state.mayMove.length > 0) {
    return 'a device may move: go to standby first';
  }
  return state.session?.trial ? 'a trial is recorded: wait until it is closed' : '';
});

/**
 * Start, stop or restart one node, and keep the reason when the manager could not do it.
 *
 * @param node The full name of the node.
 * @param what What to do.
 */
async function act(node: string, what: 'start' | 'stop' | 'restart'): Promise<void> {
  busy.value = node;
  problem.value = '';
  let why = what === 'start' ? '' : await system.manage(NODE.stop, node);
  if (!why && what !== 'stop') {
    why = await system.manage(NODE.start, node);
  }
  problem.value = why;
  busy.value = '';
}

/**
 * Say how a state is shown.
 *
 * @param node The state of a node, as the manager says it.
 * @returns The class of its mark.
 */
function look(node: string): string {
  return node === 'active' ? 'ok' : node === 'no answer' ? 'error' : 'off';
}
</script>

<template>
  <section class="card card--wide" aria-labelledby="nodes-title">
    <h2 id="nodes-title" class="card__title">Nodes</h2>
    <p v-if="state.nodes.length === 0" class="hint">The lifecycle manager of the setup says nothing.</p>
    <template v-else>
      <p class="hint">
        The setup brings these up in this order. Stop one to disconnect it, start it to bring it up again: the others
        are not touched. While a node is stopped that the supervisor needs, such as the generator server of a device,
        no protocol can start<template v-if="locked">. Not now: {{ locked }}</template
        >.
      </p>
      <table class="nodes">
        <tbody>
          <tr v-for="node in state.nodes" :key="node.name">
            <td>
              <span class="mark" :class="`mark--${look(node.state)}`">{{ node.state }}</span>
            </td>
            <td class="mono nodes__name">{{ node.name }}</td>
            <td>
              <div class="nodes__buttons">
              <button
                class="button"
                type="button"
                :aria-label="`Start ${node.name}`"
                :disabled="busy !== '' || locked !== '' || node.state === 'active'"
                @click="act(node.name, 'start')"
              >
                <Play :size="14" aria-hidden="true" />
                Start
              </button>
              <button
                class="button"
                type="button"
                :aria-label="`Stop ${node.name}`"
                :disabled="busy !== '' || locked !== '' || node.state === 'unconfigured' || node.state === 'no answer'"
                @click="act(node.name, 'stop')"
              >
                <Square :size="14" aria-hidden="true" />
                Stop
              </button>
              <button
                class="button"
                type="button"
                :aria-label="`Restart ${node.name}`"
                :disabled="busy !== '' || locked !== '' || node.state === 'no answer'"
                @click="act(node.name, 'restart')"
              >
                <RotateCw :size="14" aria-hidden="true" />
                Restart
              </button>
              </div>
            </td>
          </tr>
        </tbody>
      </table>
      <p v-if="plain.length > 0" class="hint">
        These run from the start of the setup to its end, and cannot be stopped alone:
        <span class="mono">{{ plain.map(({ node }) => node).join(', ') }}</span>.
      </p>
      <p v-if="busy" class="hint" role="status">
        Working on <span class="mono">{{ busy }}</span>.
      </p>
      <p v-if="problem" class="refused" role="alert">Not done: {{ problem }}</p>
    </template>
  </section>
</template>

<style scoped>
.card--wide {
  grid-column: 1 / -1;
}
.nodes {
  width: 100%;
  border-collapse: collapse;
  font-size: 13px;
}
.nodes td {
  padding: var(--space-1) var(--space-3) var(--space-1) 0;
  border-top: 1px solid var(--border);
  vertical-align: middle;
}
.nodes tr:first-child td {
  border-top: none;
}
.nodes__name {
  width: 100%;
  overflow-wrap: anywhere;
}
.nodes__buttons {
  display: flex;
  justify-content: flex-end;
  gap: var(--space-1);
}
.nodes td:last-child {
  padding-right: 0;
}
/* On a narrow screen the buttons go under the name. */
@media (max-width: 620px) {
  .nodes tr {
    display: grid;
    grid-template-columns: max-content minmax(0, 1fr);
    align-items: center;
  }
  .nodes td:last-child {
    grid-column: 1 / -1;
    border-top: none;
    padding-top: 0;
  }
  .nodes__buttons {
    justify-content: flex-start;
  }
}
.mark {
  display: inline-block;
  min-width: 96px;
  padding: 0 var(--space-2);
  border-radius: var(--radius-sm);
  font-size: 11px;
  font-weight: 700;
  letter-spacing: 0.06em;
  text-align: center;
  text-transform: uppercase;
  white-space: nowrap;
}
.mark--ok {
  background: var(--success-muted);
  color: var(--success);
}
.mark--off {
  background: var(--bg-inset);
  color: var(--text-muted);
}
.mark--error {
  background: var(--danger-muted);
  color: var(--danger);
}
.button {
  gap: var(--space-1);
  min-height: 32px;
  padding: var(--space-1) var(--space-2);
  font-size: 12px;
}
</style>
