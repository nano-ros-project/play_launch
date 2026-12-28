// The TF tree's rows for the Health page (HealthView's TfTree). Pure, so
// tests/web/tf-rows.test.mjs can run it without a page.

/**
 * @typedef {import('../types').TfEdgeView} TfEdgeView
 * @typedef {{ kind: 'root', frame: string } | { kind: 'edge', e: TfEdgeView, depth: number }} TfRow
 */

/**
 * Each frame under its parent, depth first, children by name. A root is a
 * frame that is some edge's parent and no edge's child. Edges a cycle keeps
 * every root from reaching come last, at depth 1.
 *
 * A row says what it is (`kind`). The page used to decide by the root's
 * name, so a root frame named '' was drawn as an edge it was not, and the
 * page broke reading that edge.
 *
 * @param {TfEdgeView[]} edges
 * @returns {{ rows: TfRow[], roots: string[] }}
 */
export function tfRows(edges) {
    /** @type {Map<string, TfEdgeView[]>} */
    const byParent = new Map();
    /** @type {Set<string>} */
    const children = new Set();
    for (const e of edges) {
        if (!byParent.has(e.parent)) byParent.set(e.parent, []);
        byParent.get(e.parent)?.push(e);
        children.add(e.child);
    }
    const roots = [...byParent.keys()].filter(p => !children.has(p)).sort();
    /** @type {TfRow[]} */
    const rows = [];
    /** @type {Set<string>} */
    const seen = new Set();
    /** @type {(frame: string, depth: number) => void} */
    const walk = (frame, depth) => {
        for (const e of (byParent.get(frame) || []).slice().sort((a, b) => a.child.localeCompare(b.child))) {
            const key = e.parent + '>' + e.child + '>' + (e.publisher || '');
            if (seen.has(key)) continue;
            seen.add(key);
            rows.push({ kind: 'edge', e, depth });
            if (depth < 32) walk(e.child, depth + 1);
        }
    };
    roots.forEach(r => { rows.push({ kind: 'root', frame: r }); walk(r, 1); });
    // Cycles leave edges no root reaches; list them after.
    for (const e of edges) {
        const key = e.parent + '>' + e.child + '>' + (e.publisher || '');
        if (!seen.has(key)) { seen.add(key); rows.push({ kind: 'edge', e, depth: 1 }); }
    }
    return { rows, roots };
}
