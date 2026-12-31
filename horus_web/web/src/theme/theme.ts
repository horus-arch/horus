/**
 * @file theme.ts
 * @brief The light and the dark look of the page, and which one the operator chose.
 */

/** A look of the page. */
export type Theme = 'light' | 'dark';

/** Where the browser keeps the choice. */
const KEY = 'horus.theme';

/**
 * Find the look to start with.
 *
 * @returns The look that the operator chose before, or the one that the device prefers.
 */
export function storedTheme(): Theme {
  const stored = localStorage.getItem(KEY);
  if (stored === 'light' || stored === 'dark') {
    return stored;
  }
  return window.matchMedia('(prefers-color-scheme: light)').matches ? 'light' : 'dark';
}

/**
 * Use a look now and keep the choice.
 *
 * @param theme The look.
 */
export function applyTheme(theme: Theme): void {
  document.documentElement.dataset.theme = theme;
  localStorage.setItem(KEY, theme);
}
