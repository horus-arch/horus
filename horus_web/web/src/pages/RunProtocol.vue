<script setup lang="ts">
/**
 * @file RunProtocol.vue
 * @brief Sub tab of Run: start one of the protocols of the setup, see the calibration that it runs as a step, and
 *        see what the session records.
 */
import { Check, Play, TriangleAlert } from '@lucide/vue';
import { computed, reactive, ref } from 'vue';
import { calibrations, system } from '../horus';
import { COMMAND } from '../horus/system';

const state = system.state;
/** A command waits for its answer. */
const busy = ref(false);
const protocols = computed(() => state.supervisor?.protocols ?? []);
/** Why a protocol cannot be started although HORUS is in standby, each reason once. */
const reasons = computed(() =>
  state.mode === 'STANDBY' ? [...new Set(protocols.value.map((one) => system.against(one)))].filter((one) => one) : [],
);
/** The devices whose actuators are off: only the supervisor knows which protocols move them. */
const off = computed(() => state.supervisor?.actuators_off ?? []);
/** The calibrations that the protocol runs now, each with its node, its hint, and whether it waits for done. */
const calibrating = computed(() =>
  (state.supervisor?.calibrating ?? []).map((name) => {
    const node = name.slice(0, name.lastIndexOf('/'));
    const calibration = name.slice(name.lastIndexOf('/') + 1);
    return {
      name,
      node,
      calibration,
      hint: calibrations.state.hints[node]?.[calibration] ?? '',
      untilDone: calibrations.untilDone(node, calibration),
    };
  }),
);
/** Why the node did not take the done, by `<node>/<calibration>`. */
const refused = reactive<Record<string, string>>({});

/**
 * Tell a node that the calibration that the protocol runs is done.
 *
 * @param name The calibration, as `<node>/<calibration>`.
 * @param node Its node.
 */
async function done(name: string, node: string): Promise<void> {
  refused[name] = await calibrations.finish(node);
}

/**
 * Ask the supervisor to start a protocol, and wait for its answer.
 *
 * @param protocol The protocol to run.
 */
async function start(protocol: string): Promise<void> {
  busy.value = true;
  await system.command(COMMAND.start, protocol);
  busy.value = false;
}
</script>

<template>
  <section class="card" aria-labelledby="protocols-title">
    <h2 id="protocols-title" class="card__title">Protocols</h2>
    <p v-if="protocols.length === 0" class="hint">The setup has no protocol.</p>
    <template v-else>
      <p class="hint">
        The setup has these. One runs at a time<template v-if="state.mode !== 'STANDBY'"
          >, and one can be started in standby only</template
        >.
      </p>
      <p v-for="reason in reasons" :key="reason" class="hint" role="status">Not now: {{ reason }}.</p>
      <p v-if="off.length > 0" class="hint" role="status">
        The actuators of <span class="mono">{{ off.join(', ') }}</span> are off: a protocol that moves it is refused.
      </p>
      <div class="actions">
        <button
          v-for="protocol in protocols"
          :key="protocol"
          class="button button--go"
          type="button"
          :disabled="busy || system.against(protocol) !== ''"
          :title="system.against(protocol)"
          @click="start(protocol)"
        >
          <Play :size="16" aria-hidden="true" />
          {{ protocol }}
        </button>
      </div>
    </template>
  </section>

  <section v-if="calibrating.length > 0" class="card" aria-labelledby="calibrating-title">
    <h2 id="calibrating-title" class="card__title">The protocol calibrates</h2>
    <ul class="calibrating">
      <li v-for="one in calibrating" :key="one.name">
        <span class="mono">{{ one.name }}</span>
        <span v-if="one.hint" class="hint">{{ one.hint }}</span>
        <button v-if="one.untilDone" class="button button--go" type="button" @click="done(one.name, one.node)">
          <Check :size="16" aria-hidden="true" />
          Done
        </button>
        <span v-if="refused[one.name]" class="refused">{{ refused[one.name] }}</span>
      </li>
    </ul>
  </section>

  <section class="card" aria-labelledby="session-title">
    <h2 id="session-title" class="card__title">Session</h2>
    <p v-if="!state.session" class="hint">The session says nothing: nothing is recorded.</p>
    <dl v-else class="facts">
      <dt>Subject</dt>
      <dd>{{ state.session.subject || 'none: the trials are kept without a name' }}</dd>
      <dt>Trial</dt>
      <dd v-if="state.session.trial">
        <span class="mono">{{ state.session.trial }}</span> ({{ state.session.protocol }}), recording
      </dd>
      <dd v-else>none</dd>
      <dt>Recorder</dt>
      <dd v-if="state.session.trial">recording</dd>
      <dd v-else>{{ state.session.ready ? 'ready for the next trial' : 'not ready' }}</dd>
      <dt>{{ state.session.trial ? 'Folder' : 'Last trial' }}</dt>
      <dd class="mono facts__path">{{ state.session.folder || 'none yet' }}</dd>
      <template v-if="state.session.outcome">
        <dt>It ended</dt>
        <dd>{{ state.session.outcome.replace('_', ' ') }}</dd>
      </template>
    </dl>
    <p v-if="state.session?.problem" class="refused lacks" role="alert">
      <TriangleAlert :size="17" aria-hidden="true" />
      The recording: {{ state.session.problem }}
    </p>
  </section>
</template>

<style scoped>
.calibrating {
  display: grid;
  gap: var(--space-2);
  list-style: none;
  margin: 0;
  padding: 0;
}
.calibrating li {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: var(--space-2) var(--space-3);
}
.facts {
  display: grid;
  grid-template-columns: max-content minmax(0, 1fr);
  gap: var(--space-1) var(--space-4);
}
.facts dt {
  color: var(--text-muted);
}
.facts__path {
  font-size: 12px;
  overflow-wrap: anywhere;
}
.lacks {
  display: flex;
  align-items: center;
  gap: var(--space-2);
}
</style>
