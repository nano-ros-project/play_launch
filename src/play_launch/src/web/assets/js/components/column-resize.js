// The name column's width while it is dragged (ParametersTab). Pure, so
// tests/web/column-resize.test.mjs can run it without a page.

/**
 * The pointer's x from a mouse or touch event, or null when the event
 * carries none. A mouse at the screen's left edge is x = 0, a position, not
 * an absence: reading it with `||` once turned it into NaN.
 *
 * @param {{ clientX?: number, touches?: ArrayLike<{ clientX: number }> }} ev
 * @returns {number | null}
 */
export function pointerX(ev) {
    if (typeof ev.clientX === 'number') return ev.clientX;
    const t = ev.touches && ev.touches[0];
    return t ? t.clientX : null;
}

/**
 * The name column's share of the table, in percent, kept within 20..80, or
 * null when the event has no position.
 *
 * @param {{ clientX?: number, touches?: ArrayLike<{ clientX: number }> }} ev
 * @param {{ left: number, width: number }} rect the table's box
 * @returns {number | null}
 */
export function nameColumnPercent(ev, rect) {
    const x = pointerX(ev);
    if (x === null || !(rect.width > 0)) return null;
    return Math.max(20, Math.min(80, ((x - rect.left) / rect.width) * 100));
}
