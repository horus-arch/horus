/**
 * @file index.ts
 * @brief Which view shows which type of message.
 *
 * To show a new type, write a component that takes the name of a topic (`topic`) and add one line here.
 * A type that is not in the list is shown as text.
 */

import { defineAsyncComponent } from 'vue';
import type { Component } from 'vue';
import AnyMessageView from './AnyMessageView.vue';

/** The view of each type that has one, by the name of the type. */
const views: Record<string, Component> = {
  'control_msgs/msg/DynamicJointState': defineAsyncComponent(() => import('./DynamicJointStateView.vue')),
  'human_msgs/msg/EmgArray': defineAsyncComponent(() => import('./EmgArrayView.vue')),
  'human_msgs/msg/FootContact': defineAsyncComponent(() => import('./FootContactView.vue')),
  'human_msgs/msg/InertialSensorArray': defineAsyncComponent(() => import('./InertialSensorArrayView.vue')),
  'human_msgs/msg/MuscleActivationArray': defineAsyncComponent(() => import('./MuscleActivationArrayView.vue')),
  'human_msgs/msg/TactileMap': defineAsyncComponent(() => import('./TactileMapView.vue')),
};

/**
 * Find the view of a type of message.
 *
 * @param type Name of the type, e.g. `human_msgs/msg/EmgArray`.
 * @returns Its view, or the one that shows any message as text.
 */
export function viewOf(type: string): Component {
  return views[type] ?? AnyMessageView;
}
