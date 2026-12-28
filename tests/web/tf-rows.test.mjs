// The TF tree's rows on the Health page (HealthView's TfTree).

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { tfRows } from '../../src/play_launch/src/web/assets/js/components/tf-rows.js';

const edge = (parent, child, publisher = '/p') => ({
    parent, child, publisher, rate_hz: 10, since_last_s: 0.1, is_static: false, changes: 0, since_change_s: null,
});

const shape = (rows) => rows.map(r => (r.kind === 'root' ? 'root ' + r.frame : '  '.repeat(r.depth) + r.e.child));

test('each frame sits under its parent, children by name', () => {
    const { rows, roots } = tfRows([edge('map', 'odom'), edge('odom', 'base'), edge('map', 'a')]);
    assert.deepEqual(roots, ['map']);
    assert.deepEqual(shape(rows), ['root map', '  a', '  odom', '    base']);
});

test('edges a cycle keeps from every root come last, at depth 1', () => {
    const { rows } = tfRows([edge('map', 'odom'), edge('x', 'y'), edge('y', 'x')]);
    assert.deepEqual(shape(rows), ['root map', '  odom', '  y', '  x']);
});

test('a root frame named the empty string is a root row', () => {
    // The page chose a row's kind by the root's name, so this root was
    // drawn as an edge row, and reading that edge threw while rendering.
    const { rows, roots } = tfRows([edge('', 'map'), edge('map', 'odom')]);
    assert.deepEqual(roots, ['']);
    assert.equal(rows[0].kind, 'root');
    assert.equal(rows[0].frame, '');
    assert.deepEqual(rows.slice(1).map(r => r.kind), ['edge', 'edge']);
});
