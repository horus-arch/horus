/**
 * @file bridge.ts
 * @brief The connection of the page to ROS, through the Foxglove bridge.
 *
 * It knows no message type: the bridge sends the description of every topic and service, and the messages
 * are read and written with it. So a new message type needs no change here.
 */

import { FoxgloveClient } from '@foxglove/ws-protocol';
import type { Channel, IWebSocket, Service } from '@foxglove/ws-protocol';
import { parse } from '@foxglove/rosmsg';
import { MessageReader, MessageWriter } from '@foxglove/rosmsg2-serialization';

/** Name of the protocol that the bridge speaks. */
const PROTOCOL = 'foxglove.sdk.v1';
/** Time between two attempts to connect [ms]. */
const RETRY = 1000;
/**
 * The link is dead after this time without any message, once it has brought one [ms]. The bridge itself speaks every
 * second. A browser may notice a wireless link that is gone only after minutes.
 */
const SILENT = 3000;
/** Time between two looks at that [ms]. */
const LOOK = 500;
/** What the bridge answers when it does not know the topic that the page wants, with the number of its channel. */
export const UNKNOWN = /^Unknown channel ID: (\d+)$/;
/** Time until the page asks for that topic again [ms]. */
const AGAIN = 200;
/** Longest wait for the answer of a service [ms]. */
const CALL_TIMEOUT = 5000;
/** The same for one that works before it answers, such as a driver that connects or measures [ms]. */
export const WORK_TIMEOUT = 600000;

/** A message of ROS as an object: its fields by name. */
export type Message = Record<string, unknown>;
/** Receives every message of a topic. */
export type Listener<T = Message> = (message: T) => void;
/** Makes the socket of a connection. The default is the one of the browser. */
export type SocketFactory = (url: string, protocols: string[]) => IWebSocket;

/** States of a goal that has ended, as in `action_msgs/GoalStatus`. */
export const GOAL_SUCCEEDED = 4;
export const GOAL_CANCELED = 5;

/** A topic that the bridge offers. */
export interface Topic {
  name: string;
  type: string /**< of its messages, e.g. `human_msgs/msg/EmgArray` */;
}

/** An action that runs. */
export interface Goal<R = Message> {
  /** The end: the state of the goal (`GOAL_*`) and the fields of the result. Fails when the goal is refused. */
  result: Promise<R & { status: number }>;
  /** Ask the server to stop. The result still arrives, with the state `GOAL_CANCELED`. */
  cancel: () => Promise<void>;
}

/** What turns the bytes of a channel into a message. */
type Decoder = (data: ArrayBufferView) => Message;

/** The listeners of one topic, and the subscription at the bridge while there is one. */
interface Subscription {
  listeners: Set<Listener>;
  id?: number;
  decode?: Decoder;
}

/** A service call that waits for its answer. */
interface Call {
  service: string;
  resolve: (answer: Message) => void;
  reject: (error: Error) => void;
  reader: MessageReader;
  timer?: ReturnType<typeof setTimeout>;
}

/**
 * One connection to the bridge. It connects again by itself, and the subscriptions and publishers
 * that were asked for come back with it.
 */
export class Bridge {
  private client?: FoxgloveClient;
  private open = false;
  private closed = false;
  private retry?: ReturnType<typeof setTimeout>;
  private heard = 0;
  private looking?: ReturnType<typeof setInterval>;
  private readonly channels = new Map<string, Channel>();
  private readonly services = new Map<string, Service>();
  private readonly subscriptions = new Map<string, Subscription>();
  private readonly running = new Map<number, Subscription>();
  private readonly calls = new Map<number, Call>();
  private lastCall = 0;
  private readonly publishers = new Map<string, { type: string; id?: number }>();
  private readonly watchers = new Set<(connected: boolean) => void>();
  private readonly lookers = new Set<() => void>();
  private readonly encoder = new TextEncoder();
  private readonly decoder = new TextDecoder();

  /**
   * @param url Address of the bridge, e.g. `ws://localhost:8765`.
   * @param socket Makes the socket; only tests need to give it.
   */
  constructor(
    readonly url: string,
    private readonly socket: SocketFactory = (address, protocols) => new WebSocket(address, protocols),
  ) {}

  /** Whether the bridge answers now. */
  get connected(): boolean {
    return this.open;
  }

  /** Start to connect, and keep the connection until `close`. */
  connect(): void {
    this.closed = false;
    const client = new FoxgloveClient({ ws: this.socket(this.url, [PROTOCOL]) });
    this.client = client;
    client.on('open', () => {
      this.open = true;
      this.heard = 0;
      clearInterval(this.looking);
      this.looking = setInterval(() => {
        if (this.heard > 0 && Date.now() - this.heard > SILENT) {
          this.lost(); /* before the close, which may come much later: what is sent now would arrive then */
          client.close();
        }
      }, LOOK);
      for (const [topic, publisher] of this.publishers) {
        publisher.id = client.advertise({ topic, encoding: 'json', schemaName: publisher.type });
      }
      this.watchers.forEach((watcher) => watcher(true));
    });
    client.on('advertise', (channels) => {
      for (const channel of channels) {
        this.channels.set(channel.topic, channel);
        const subscription = this.subscriptions.get(channel.topic);
        if (subscription) {
          this.start(channel, subscription);
        }
      }
      this.lookers.forEach((looker) => looker());
    });
    client.on('unadvertise', (ids) => {
      for (const [topic, channel] of this.channels) {
        if (ids.includes(channel.id)) {
          this.channels.delete(topic);
          this.stop(this.subscriptions.get(topic));
        }
      }
      this.lookers.forEach((looker) => looker());
    });
    client.on('status', ({ message }) => {
      const refused = UNKNOWN.exec(message);
      if (refused) {
        setTimeout(() => this.client === client && this.again(Number(refused[1])), AGAIN);
      }
    });
    client.on('advertiseServices', (services) => {
      services.forEach((service) => this.services.set(service.name, service));
      this.lookers.forEach((looker) => looker());
    });
    client.on('unadvertiseServices', (ids) => {
      for (const [name, service] of this.services) {
        if (ids.includes(service.id)) {
          this.services.delete(name);
          const waiting = [...this.calls].filter(([, call]) => call.service === name);
          waiting.forEach(([id]) => this.take(id)?.reject(new Error(`the service ${name} is gone`)));
        }
      }
      this.lookers.forEach((looker) => looker());
    });
    client.on('message', ({ subscriptionId, data }) => {
      this.heard = Date.now();
      const subscription = this.running.get(subscriptionId);
      if (subscription?.decode) {
        const message = subscription.decode(data);
        subscription.listeners.forEach((listener) => listener(message));
      }
    });
    client.on('serviceCallResponse', (response) => {
      const call = this.take(response.callId);
      call?.resolve(call.reader.readMessage(response.data) as Message);
    });
    client.on('serviceCallFailure', (failure) => {
      this.take(failure.callId)?.reject(new Error(failure.message));
    });
    client.on('error', () => {
      /* The close that follows is handled; an error alone says nothing more. */
    });
    client.on('close', () => {
      if (this.client === client) {
        this.lost();
      }
    });
  }

  /** End the connection and do not connect again. */
  close(): void {
    this.closed = true;
    clearTimeout(this.retry);
    clearInterval(this.looking);
    this.client?.close();
  }

  /**
   * Be told when the connection comes and goes.
   *
   * @param watcher Called with true when the bridge answers, and with false when it is lost.
   * @returns The function that ends it.
   */
  watch(watcher: (connected: boolean) => void): () => void {
    this.watchers.add(watcher);
    return () => this.watchers.delete(watcher);
  }

  /**
   * The topics that the bridge offers now.
   *
   * @returns Their names and types, sorted by name.
   */
  topics(): Topic[] {
    return [...this.channels.values()]
      .map((channel) => ({ name: channel.topic, type: channel.schemaName }))
      .sort((a, b) => a.name.localeCompare(b.name));
  }

  /**
   * The services that the bridge offers now.
   *
   * @returns The type of each, by its name.
   */
  offered(): Record<string, string> {
    return Object.fromEntries([...this.services.values()].map(({ name, type }) => [name, type]));
  }

  /**
   * Be told when the list of topics or of services changes.
   *
   * @param looker Called after every change.
   * @returns The function that ends it.
   */
  look(looker: () => void): () => void {
    this.lookers.add(looker);
    return () => this.lookers.delete(looker);
  }

  /**
   * Receive the messages of a topic, from the moment it exists and again after every reconnection.
   *
   * @param topic Name of the topic.
   * @param listener Called with every message.
   * @returns The function that ends it.
   */
  subscribe<T = Message>(topic: string, listener: Listener<T>): () => void {
    let subscription = this.subscriptions.get(topic);
    if (!subscription) {
      subscription = { listeners: new Set() };
      this.subscriptions.set(topic, subscription);
      const channel = this.channels.get(topic);
      if (channel) {
        this.start(channel, subscription);
      }
    }
    const kept = subscription;
    kept.listeners.add(listener as Listener);
    return () => {
      kept.listeners.delete(listener as Listener);
      if (kept.listeners.size === 0 && this.subscriptions.get(topic) === kept) {
        if (kept.id !== undefined) {
          this.client?.unsubscribe(kept.id);
        }
        this.stop(kept);
        this.subscriptions.delete(topic);
      }
    };
  }

  /**
   * Prepare to publish on a topic. The topic is announced at once and after every reconnection, so
   * that a message can leave without delay.
   *
   * @param topic Name of the topic.
   * @param type Type of the messages, e.g. `std_msgs/msg/Empty`.
   * @returns The function that publishes one message. It returns false when there is no connection.
   */
  publisher<T = Message>(topic: string, type: string): (message: T) => boolean {
    const publisher: { type: string; id?: number } = { type };
    this.publishers.set(topic, publisher);
    if (this.open) {
      publisher.id = this.client?.advertise({ topic, encoding: 'json', schemaName: type });
    }
    return (message) => {
      if (!this.open || publisher.id === undefined || !this.client) {
        return false;
      }
      this.client.sendMessage(publisher.id, this.encoder.encode(JSON.stringify(message)));
      return true;
    };
  }

  /**
   * Call a service.
   *
   * @param service Name of the service.
   * @param request The fields of the request.
   * @param timeout Longest wait for the answer [ms]; 0 waits without end.
   * @returns The answer. Fails without a connection, without the service, and when the answer is late.
   */
  call<T = Message>(service: string, request: Message, timeout = CALL_TIMEOUT): Promise<T> {
    return new Promise((resolve, reject) => {
      const found = this.services.get(service);
      if (!this.open || !this.client) {
        reject(new Error('there is no connection to HORUS'));
        return;
      }
      if (!found?.request || !found.response) {
        reject(new Error(`the service ${service} is not there`));
        return;
      }
      const writer = new MessageWriter(parse(found.request.schema, { ros2: true }));
      const call: Call = {
        service,
        resolve: resolve as (answer: Message) => void,
        reject,
        reader: new MessageReader(parse(found.response.schema, { ros2: true })),
      };
      const id = ++this.lastCall;
      if (timeout > 0) {
        call.timer = setTimeout(() => {
          this.take(id)?.reject(new Error(`the service ${service} did not answer`));
        }, timeout);
      }
      this.calls.set(id, call);
      this.client.sendServiceCallRequest({
        serviceId: found.id,
        callId: id,
        encoding: 'cdr',
        data: writer.writeMessage(request),
      });
    });
  }

  /**
   * Run an action. The bridge has no actions, so this uses the services and the topic that every
   * action of ROS 2 is made of. The bridge must be started with `include_hidden`.
   *
   * @param name Name of the action, e.g. `/human/emg/calibrate`.
   * @param goal The fields of the goal.
   * @param feedback Receives the fields of every feedback message of this goal.
   * @returns The goal: its result, and the way to cancel it.
   */
  send<R = Message, F = Message>(name: string, goal: Message, feedback?: Listener<F>): Goal<R> {
    const uuid = crypto.getRandomValues(new Uint8Array(16));
    const id = { uuid };
    const mine = (other: unknown) => {
      const bytes = (other as { uuid?: Uint8Array } | undefined)?.uuid;
      return bytes !== undefined && bytes.length === 16 && uuid.every((byte, i) => byte === bytes[i]);
    };
    const quiet = feedback
      ? this.subscribe(`${name}/_action/feedback`, (message) => {
          if (mine(message.goal_id)) {
            const { goal_id: _, ...fields } = message;
            feedback(fields as F);
          }
        })
      : () => {};
    const result = (async () => {
      try {
        const sent = await this.call<{ accepted: boolean }>(`${name}/_action/send_goal`, { goal_id: id, ...goal });
        if (!sent.accepted) {
          throw new Error('it was refused');
        }
        return await this.call<R & { status: number }>(`${name}/_action/get_result`, { goal_id: id }, 0);
      } finally {
        quiet();
      }
    })();
    const cancel = async () => {
      await this.call(`${name}/_action/cancel_goal`, { goal_info: { goal_id: id, stamp: { sec: 0, nanosec: 0 } } });
    };
    return { result, cancel };
  }

  /**
   * Begin the subscription of a topic that the bridge offers.
   *
   * @param channel The topic as the bridge describes it.
   * @param subscription The listeners that wait for it.
   */
  private start(channel: Channel, subscription: Subscription): void {
    if (!this.client || subscription.id !== undefined) {
      return;
    }
    if (channel.encoding === 'json') {
      subscription.decode = (data) =>
        JSON.parse(this.decoder.decode(new Uint8Array(data.buffer, data.byteOffset, data.byteLength))) as Message;
    } else {
      const reader = new MessageReader(parse(channel.schema, { ros2: true }));
      subscription.decode = (data) => reader.readMessage(data) as Message;
    }
    subscription.id = this.client.subscribe(channel.id);
    this.running.set(subscription.id, subscription);
  }

  /**
   * Forget the subscription at the bridge; the listeners stay and wait for the topic to come back.
   *
   * @param subscription The subscription, if the topic has one.
   */
  private stop(subscription?: Subscription): void {
    if (subscription?.id !== undefined) {
      this.running.delete(subscription.id);
      subscription.id = undefined;
      subscription.decode = undefined;
    }
  }

  /**
   * Ask again for a topic that the bridge refused. It announces a new topic a moment before it knows it itself, so a
   * page that asks at once can be too early, and would never receive it.
   *
   * @param id Number of the channel. One that is gone meanwhile is left alone.
   */
  private again(id: number): void {
    const channel = [...this.channels.values()].find((one) => one.id === id);
    const subscription = channel && this.subscriptions.get(channel.topic);
    if (channel && subscription) {
      this.stop(subscription);
      this.start(channel, subscription);
    }
  }

  /**
   * Take a waiting call out of the list.
   *
   * @param id Number of the call.
   * @returns The call, if it still waited.
   */
  private take(id: number): Call | undefined {
    const call = this.calls.get(id);
    if (call) {
      clearTimeout(call.timer);
      this.calls.delete(id);
    }
    return call;
  }

  /** The connection is gone: forget what the bridge offered, fail what waits, and try again. */
  private lost(): void {
    const was = this.open;
    this.open = false;
    clearInterval(this.looking);
    this.client = undefined;
    this.channels.clear();
    this.services.clear();
    this.subscriptions.forEach((subscription) => this.stop(subscription));
    this.publishers.forEach((publisher) => (publisher.id = undefined));
    for (const id of [...this.calls.keys()]) {
      this.take(id)?.reject(new Error('the connection to HORUS was lost'));
    }
    this.lookers.forEach((looker) => looker());
    if (was) {
      this.watchers.forEach((watcher) => watcher(false));
    }
    if (!this.closed) {
      this.retry = setTimeout(() => this.connect(), RETRY);
    }
  }
}
