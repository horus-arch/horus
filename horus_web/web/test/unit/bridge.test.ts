/**
 * @file bridge.test.ts
 * @brief Tests of the connection to ROS: what the page asks the bridge for, and when it asks again.
 */

import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { Bridge } from '../../src/ros/bridge';
import type { SocketFactory } from '../../src/ros/bridge';

/** What the page sent, as the bridge receives it. */
interface Sent {
  op: string;
  subscriptions?: { id: number; channelId: number }[];
}

/** The part of a socket that a test plays. */
interface Socket {
  onopen: (event: object) => void;
  onmessage: (event: { data: string }) => void;
}

let sent: Sent[];
let socket: Socket;
let bridge: Bridge;

/** Say something as the bridge. */
const say = (message: object) => socket.onmessage({ data: JSON.stringify(message) });
/** Announce `/diagnostics` under a number. */
const announce = (id: number) => {
  const channel = { id, topic: '/diagnostics', encoding: 'json', schemaName: 'x/msg/Y', schema: '' };
  say({ op: 'advertise', channels: [channel] });
};
/** The channels that the page asked for, in order. */
const wanted = () => sent.flatMap(({ subscriptions }) => (subscriptions ?? []).map(({ channelId }) => channelId));

beforeEach(() => {
  vi.useFakeTimers();
  sent = [];
  const make = () => {
    /* a call of a service is sent as bytes: no test looks into it */
    const send = (data: unknown) => typeof data === 'string' && sent.push(JSON.parse(data) as Sent);
    socket = { send, close: () => {} } as unknown as Socket;
    return socket;
  };
  bridge = new Bridge('ws://test', make as unknown as SocketFactory);
  bridge.connect();
  socket.onopen({});
  bridge.subscribe('/diagnostics', () => {});
});

afterEach(() => {
  bridge.close();
  vi.useRealTimers();
});

describe('a topic that the bridge refuses because it does not know it yet', () => {
  it('is asked for again, until the bridge knows it', () => {
    announce(17);
    say({ op: 'status', level: 2, message: 'Unknown channel ID: 17' });
    vi.advanceTimersByTime(1000);
    expect(wanted()).toEqual([17, 17]);
    say({ op: 'status', level: 2, message: 'Unknown channel ID: 17' });
    vi.advanceTimersByTime(1000);
    expect(wanted()).toEqual([17, 17, 17]);
    vi.advanceTimersByTime(10000);
    expect(wanted()).toHaveLength(3);
  });

  it('is left alone when it is gone, and when the page asked for its new number already', () => {
    announce(17);
    say({ op: 'status', level: 2, message: 'Unknown channel ID: 17' });
    say({ op: 'unadvertise', channelIds: [17] });
    announce(18);
    vi.advanceTimersByTime(1000);
    expect(wanted()).toEqual([17, 18]);
  });

  it('is not every status that the bridge sends', () => {
    announce(17);
    say({ op: 'status', level: 1, message: 'Client is too slow' });
    vi.advanceTimersByTime(1000);
    expect(wanted()).toEqual([17]);
  });
});

describe('a call without a limit', () => {
  it('ends when its service is gone, as when the program behind it died', async () => {
    const empty = { encoding: 'cdr', schemaName: 'x', schema: '', schemaEncoding: 'ros2msg' };
    say({ op: 'advertiseServices', services: [{ id: 5, name: '/work', type: 'x', request: empty, response: empty }] });
    const answer = bridge.call('/work', {}, 0);
    vi.advanceTimersByTime(600000);
    say({ op: 'unadvertiseServices', serviceIds: [5] });
    await expect(answer).rejects.toThrow('the service /work is gone');
  });
});
