/**
 * @file numbers.ts
 * @brief How the page reads a number that somebody typed.
 */

/**
 * Read a number from a box.
 *
 * @param text What was typed. A comma counts as the decimal point.
 * @returns The number, or NaN when the box is empty or has something else.
 */
export function numberOf(text: string): number {
  const clean = text.trim().replace(',', '.');
  return clean === '' ? NaN : Number(clean);
}
