/**
 * @file page_name.test.ts
 * @brief Tests of the name of a page: a tab keeps it, and no two tabs have the same.
 */

import { describe, expect, it } from 'vitest';
import { pageName } from '../../src/horus/page_name';

/** A tab of the browser: its storage, and what the page in it does when it goes and comes. */
class Tab {
  private heard: Record<string, () => void> = {};

  readonly stored = new Map<string, string>();

  /** Load the page. Returns its name. */
  load(): string {
    this.heard = {};
    const { stored } = this;
    return pageName({
      sessionStorage: {
        getItem: (key: string) => stored.get(key) ?? null,
        setItem: (key: string, value: string) => stored.set(key, value),
        removeItem: (key: string) => stored.delete(key),
      },
      addEventListener: (event: string, call: () => void) => (this.heard[event] = call),
    } as unknown as Window);
  }

  /** The browser says something to the page. */
  tell(event: 'pagehide' | 'pageshow'): void {
    this.heard[event]();
  }
}

describe('the name of a page', () => {
  it('stays when the page is loaded again', () => {
    const tab = new Tab();
    const name = tab.load();
    expect(name).toMatch(/^page [0-9a-f]{4}$/);
    tab.tell('pagehide');
    expect(tab.load()).toBe(name);
    tab.tell('pagehide');
    expect(tab.load()).toBe(name);
  });

  it('is not there for a duplicated tab, which gets a copy of what is stored', () => {
    const tab = new Tab();
    tab.load();
    expect(tab.stored.size).toBe(0);
    tab.tell('pagehide');
    tab.tell('pageshow'); /* the browser kept the page, and shows it again */
    expect(tab.stored.size).toBe(0);
  });
});
