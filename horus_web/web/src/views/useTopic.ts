/**
 * @file useTopic.ts
 * @brief Lets a part of the page receive the messages of a topic for as long as it is shown.
 */

import { onUnmounted, watch } from 'vue';
import { system } from '../horus';
import type { Message } from '../ros/bridge';

/**
 * Receive every message of a topic while the component that calls this is on the page.
 *
 * @param topic Gives the name of the topic; when the name changes, the new topic is followed.
 * @param listener Called with every message. It should be quick: a fast topic calls it often.
 */
export function useTopic<T = Message>(topic: () => string, listener: (message: T) => void): void {
  let end = () => {};
  watch(
    topic,
    (name) => {
      end();
      end = system.bridge.subscribe<T>(name, listener);
    },
    { immediate: true },
  );
  onUnmounted(() => end());
}
