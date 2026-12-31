<script setup lang="ts">
/**
 * @file InertialSensorArrayView.vue
 * @brief Shows `human_msgs/InertialSensorArray`: the orientation of every sensor, as three angles for reading.
 *
 * The message gives a quaternion. The angles are only for the eye: roll about x (front), pitch about y (left),
 * yaw about z (up), in degrees.
 */
import { reactive } from 'vue';
import { useTopic } from './useTopic';

const props = defineProps<{ topic: string }>();

/** A quaternion of a message. */
interface Quaternion {
  x: number;
  y: number;
  z: number;
  w: number;
}

/** The sensors of the last message: where each is, and its three angles as text [deg]. */
const sensors = reactive<{ name: string; angles: string[] }[]>([]);

/**
 * Turn a quaternion into roll, pitch and yaw.
 *
 * @param q The quaternion.
 * @returns The three angles as whole degrees, or dashes when the orientation is not given.
 */
function angles(q: Quaternion): string[] {
  if (![q.x, q.y, q.z, q.w].every(Number.isFinite)) {
    return ['-', '-', '-'];
  }
  const roll = Math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
  const pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (q.w * q.y - q.z * q.x))));
  const yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  /* Adding 0 turns a rounded "minus zero" into zero. */
  return [roll, pitch, yaw].map((angle) => String(Math.round((angle * 180) / Math.PI) + 0));
}

useTopic<{ sensors: { name: string; segment: { name: string }; orientation: Quaternion }[] }>(
  () => props.topic,
  (message) => {
    message.sensors.forEach((sensor, i) => {
      const shown = { name: sensor.segment.name || sensor.name, angles: angles(sensor.orientation) };
      if (JSON.stringify(shown) !== JSON.stringify(sensors[i])) {
        sensors[i] = shown;
      }
    });
    sensors.length = message.sensors.length;
  },
);
</script>

<template>
  <p v-if="sensors.length === 0" class="none">No sensor is calibrated yet.</p>
  <table v-else class="table">
    <thead>
      <tr>
        <th>segment</th>
        <th>roll</th>
        <th>pitch</th>
        <th>yaw</th>
      </tr>
    </thead>
    <tbody>
      <tr v-for="sensor in sensors" :key="sensor.name">
        <td>{{ sensor.name }}</td>
        <td v-for="(angle, i) in sensor.angles" :key="i" class="mono">{{ angle }}°</td>
      </tr>
    </tbody>
  </table>
</template>

<style scoped>
.table {
  width: 100%;
  border-collapse: collapse;
  font-size: 13px;
}
.table th {
  color: var(--text-muted);
  font-weight: 500;
  text-align: right;
}
.table th:first-child,
.table td:first-child {
  text-align: left;
}
.table td {
  padding: 1px 0;
  text-align: right;
}
.none {
  color: var(--text-muted);
}
</style>
