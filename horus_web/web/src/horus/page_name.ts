/**
 * @file page_name.ts
 * @brief The name under which a page speaks to HORUS.
 */

const KEY = 'horus-page';

/**
 * Who this page is. Each tab has its own name, and keeps it when it is loaded again: a protocol goes on only while the
 * one who started it is there. The name is in the storage of the tab only while the page is away. A duplicated tab gets
 * a copy of that storage: it finds no name there, and takes one of its own.
 *
 * @param page  The window of the page.
 * @returns For example `page 4f2a`.
 */
export function pageName(page: Pick<Window, 'sessionStorage' | 'addEventListener'>): string {
  const storage = page.sessionStorage;
  const name =
    storage.getItem(KEY) ?? `page ${Math.floor(Math.random() * 0x10000).toString(16).padStart(4, '0')}`;
  storage.removeItem(KEY);
  page.addEventListener('pagehide', () => storage.setItem(KEY, name));
  page.addEventListener('pageshow', () => storage.removeItem(KEY)); /* it was not loaded again, only shown */
  return name;
}
