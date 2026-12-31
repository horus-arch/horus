/**
 * @file topics.ts
 * @brief Which topics are the data of a node, and which nodes give data that needs no calibration.
 */

/**
 * Choose the topics that are the data of a node: those under its name. What ROS adds to every lifecycle node
 * and to every action is left out, and so is a description that is sent once (`*_info`).
 *
 * @param node Name of the node, e.g. `/human/emg`.
 * @param topics Every topic that is offered.
 * @returns The data topics of the node.
 */
export function dataOf<T extends { name: string }>(node: string, topics: T[]): T[] {
  return topics.filter(
    ({ name }) =>
      name.startsWith(`${node}/`) &&
      !name.includes('/_action/') &&
      !name.endsWith('/transition_event') &&
      !name.endsWith('_info'),
  );
}

/** Types that a driver gives finished: what the sensor computed itself, with nothing to calibrate in HORUS. */
const FINISHED = ['human_msgs/msg/FootContact'];

/**
 * Find the nodes whose data is finished: it is shown, although the node has no calibration.
 *
 * @param topics Every topic that is offered.
 * @returns The names of the nodes, each once, in the order of the alphabet.
 */
export function finishedNodes(topics: { name: string; type: string }[]): string[] {
  const nodes = topics.filter(({ type }) => FINISHED.includes(type)).map(({ name }) => name.replace(/\/[^/]+$/, ''));
  return [...new Set(nodes)].sort();
}
