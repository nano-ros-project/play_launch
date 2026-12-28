// The parameter table's name column while it is dragged (ParametersTab).

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { pointerX, nameColumnPercent } from '../../src/play_launch/src/web/assets/js/components/column-resize.js';

const rect = { left: 0, width: 400 };

test('a mouse at the left edge is a position, not an absence', () => {
    // The handler read `ev.clientX || ev.touches?.[0]?.clientX`: at x = 0 a
    // mouse event has no touches, so the width became NaN.
    assert.equal(pointerX({ clientX: 0 }), 0);
    assert.equal(nameColumnPercent({ clientX: 0 }, rect), 20);
});

test('a mouse and a touch give the same width for the same x', () => {
    assert.equal(nameColumnPercent({ clientX: 200 }, rect), 50);
    assert.equal(nameColumnPercent({ touches: [{ clientX: 200 }] }, rect), 50);
});

test('the width stays within 20 and 80 percent', () => {
    assert.equal(nameColumnPercent({ clientX: 399 }, rect), 80);
    assert.equal(nameColumnPercent({ clientX: -50 }, { left: 0, width: 400 }), 20);
});

test('an event with no position, or a table with no width, changes nothing', () => {
    assert.equal(nameColumnPercent({ touches: [] }, rect), null);
    assert.equal(nameColumnPercent({ clientX: 10 }, { left: 0, width: 0 }), null);
});
