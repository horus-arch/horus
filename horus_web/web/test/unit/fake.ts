/**
 * @file fake.ts
 * @brief A bridge that is not connected to anything: a test plays the part of HORUS.
 */

import type { Bridge, Goal, Listener, Message, Topic } from '../../src/ros/bridge';

/** What a test can do with the fake bridge. */
export interface Fake {
  bridge: Bridge;
  /** Deliver a message of a topic to the page. */
  say: (topic: string, message: Message) => void;
  /** The connection comes or goes. */
  connect: (connected: boolean) => void;
  /** What the page published: topic and message. */
  published: [string, Message][];
  /** What the page asked for: service and request. */
  called: [string, Message][];
  /** The answer to the next service call; an Error makes the call fail. */
  answer: Message | Error;
  /** Say which topics exist now, as the bridge does when they change. */
  offer: (topics: Topic[]) => void;
  /** Say which services exist now, by name with their type. */
  serve: (services: Record<string, string>) => void;
  /** The topics that the page follows now. */
  followed: () => string[];
  /** The answer of one service by its name, in place of `answer`: fixed, or worked out from the request. */
  answers: Record<string, Message | Error | ((request: Message) => Message)>;
  /** The goals that the page sent: the action, the goal, and how a test lets it go on and end. */
  goals: {
    action: string;
    goal: Message;
    feedback: (fields: Message) => void;
    end: (result: Message | Error) => void;
    cancelled: boolean;
  }[];
}

/**
 * Make a fake bridge.
 *
 * @returns The bridge, and what a test can do with it.
 */
export function fake(): Fake {
  const listeners = new Map<string, Listener[]>();
  const watchers: ((connected: boolean) => void)[] = [];
  const lookers: (() => void)[] = [];
  let offered: Topic[] = [];
  let served: Record<string, string> = {};
  const it: Fake = {
    bridge: undefined as unknown as Bridge,
    say: (topic, message) => listeners.get(topic)?.forEach((listener) => listener(message)),
    connect: (connected) => watchers.forEach((watcher) => watcher(connected)),
    offer: (topics) => {
      offered = topics;
      lookers.forEach((looker) => looker());
    },
    serve: (services) => {
      served = services;
      lookers.forEach((looker) => looker());
    },
    followed: () => [...listeners].filter(([, all]) => all.length > 0).map(([topic]) => topic),
    published: [],
    called: [],
    answer: {},
    answers: {},
    goals: [],
  };
  let connected = false;
  watchers.push((now) => (connected = now));
  it.bridge = {
    url: 'ws://fake',
    get connected() {
      return connected;
    },
    look: (looker: () => void) => {
      lookers.push(looker);
      return () => {};
    },
    topics: () => offered,
    offered: () => served,
    send: (action: string, goal: Message, feedback?: Listener): Goal => {
      let end: (result: Message | Error) => void = () => {};
      const result = new Promise<Message & { status: number }>((resolve, reject) => {
        end = (given) => (given instanceof Error ? reject(given) : resolve(given as Message & { status: number }));
      });
      const sent = { action, goal, feedback: feedback ?? (() => {}), end, cancelled: false };
      it.goals.push(sent);
      return {
        result,
        cancel: () => {
          sent.cancelled = true;
          return Promise.resolve();
        },
      };
    },
    connect: () => {},
    close: () => {},
    watch: (watcher: (connected: boolean) => void) => {
      watchers.push(watcher);
      return () => {};
    },
    subscribe: (topic: string, listener: Listener) => {
      listeners.set(topic, [...(listeners.get(topic) ?? []), listener]);
      return () => {
        listeners.set(
          topic,
          (listeners.get(topic) ?? []).filter((other) => other !== listener),
        );
      };
    },
    publisher: (topic: string) => (message: Message) => {
      it.published.push([topic, message]);
      return true;
    },
    call: (service: string, request: Message) => {
      it.called.push([service, request]);
      const given = it.answers[service] ?? it.answer;
      const answer = typeof given === 'function' ? given(request) : given;
      return answer instanceof Error ? Promise.reject(answer) : Promise.resolve(answer);
    },
  } as unknown as Bridge;
  return it;
}
