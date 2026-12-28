// NodeList component — renders the grouped, sorted, filtered node list.

import { useState, useMemo, useCallback } from '../vendor/hooks.module.js';
import { html } from '../html.js';
import { nodeList, selectedNode, nodePanelOpen, activeTab, getStatusString, statusFacet } from '../store.js';
import { NodeCard } from './NodeCard.js';
import { clickable } from '../a11y.js';
import { postAction } from './Toasts.js';

/** @typedef {import('../types').NodeSummary} Node */
/**
 * A top-level entry of the tree: a node, or a container with its composables.
 * @typedef {{ node: Node, type: 'regular' } | { node: Node, type: 'container', children: Node[], containerMatches: boolean, matchingChildren: Node[] }} TopEntry
 */
/**
 * A row of the list: a card, or a namespace header in tree mode.
 * @typedef {{ node: Node, isChild: boolean, depth?: number } | { nsHeader: string, seg: string, depth: number, count: number }} Row
 */
/** @typedef {{ path: string, children: Map<string, NsLevel>, entries: TopEntry[] }} NsLevel */

/** Status priority for sorting.
 * @param {Node} node */
function statusPriority(node) {
    const val = getStatusString(node.status);
    if (val === 'running' || val === 'loaded') return 0;
    if (val === 'loading' || val === 'unloading') return 1;
    if (val === 'failed') return 2;
    if (val === 'stopped' || val === 'unloaded') return 3;
    return 4;
}

/** Sort comparator factory.
 * @param {string} sortBy
 * @returns {(a: Node, b: Node) => number} */
function makeSorter(sortBy) {
    return (a, b) => {
        if (sortBy === 'name') return a.name.localeCompare(b.name);
        if (sortBy === 'name-desc') return b.name.localeCompare(a.name);
        if (sortBy === 'type') {
            const tc = (a.node_type || '').localeCompare(b.node_type || '');
            return tc !== 0 ? tc : a.name.localeCompare(b.name);
        }
        if (sortBy === 'status') {
            const sp = statusPriority(a) - statusPriority(b);
            return sp !== 0 ? sp : a.name.localeCompare(b.name);
        }
        if (sortBy === 'activity') {
            const ta = a.stderr_last_modified || 0;
            const tb = b.stderr_last_modified || 0;
            if (ta !== tb) return tb - ta; // most recent first
            return a.name.localeCompare(b.name);
        }
        return 0;
    };
}

/** Map a node's status string onto a facet bucket (phase-50).
 * @param {Node} node
 * @returns {'active' | 'transitioning' | 'failed' | 'blocked' | 'inactive'} */
function facetOf(node) {
    const val = getStatusString(node.status);
    if (val === 'running' || val === 'loaded') return 'active';
    if (val === 'loading' || val === 'unloading' || val === 'pending') return 'transitioning';
    if (val === 'failed') return 'failed';
    if (val === 'blocked') return 'blocked';
    return 'inactive'; // stopped, unloaded, unknown
}

/** Check if a node matches the search term + facet + kind.
 * @param {Node} node
 * @param {string} term
 * @param {string} facet
 * @param {string} kind */
function matchesFilter(node, term, facet, kind) {
    if (facet && facet !== 'all' && facetOf(node) !== facet) return false;
    if (kind && kind !== 'all' && node.node_type !== kind) return false;
    if (!term) return true;
    const lower = term.toLowerCase();
    const name = (node.name || '').toLowerCase();
    const rosName = buildRosName(node).toLowerCase();
    const pkg = (node.package || '').toLowerCase();
    const exec = (node.executable || '').toLowerCase();
    return name.includes(lower) || rosName.includes(lower)
        || pkg.includes(lower) || exec.includes(lower);
}

/** @param {Node} node */
function buildRosName(node) {
    const ns = node.namespace;
    const nn = node.node_name;
    if (!ns && !nn) return '';
    if (!ns) return '/' + (nn || '');
    if (ns === '/') return '/' + (nn || '');
    return ns + '/' + (nn || '');
}

/** Facet chip strips with live counts: status (phase-50) + kind (phase-53). */
/**
 * @param {{ nodes: Node[], facet: string, setFacet: (f: string) => void, kind: string, setKind: (k: string) => void }} props
 */
function FacetBar({ nodes, facet, setFacet, kind, setKind }) {
    /** @type {Record<string, number>} */
    const counts = { all: nodes.length, active: 0, transitioning: 0, failed: 0, inactive: 0, blocked: 0 };
    /** @type {Record<string, number>} */
    const kindCounts = { all: nodes.length, node: 0, container: 0, composable_node: 0 };
    for (const n of nodes) {
        counts[facetOf(n)]++;
        if (n.node_type in kindCounts) kindCounts[n.node_type]++;
    }
    const chips = [
        ['all', 'All'], ['active', 'Active'], ['transitioning', 'Transitioning'],
        ['failed', 'Failed'], ['inactive', 'Inactive'], ['blocked', 'Blocked'],
    ];
    const kindChips = [
        ['all', 'All kinds'], ['node', 'Nodes'],
        ['container', 'Containers'], ['composable_node', 'Composables'],
    ];
    return html`
        <div class="facet-bar">
            ${chips.map(([key, label]) => (key === 'all' || counts[key] > 0) && html`
                <button key=${key}
                    class="facet-chip facet-${key} ${facet === key ? 'active' : ''}"
                    onClick=${() => setFacet(facet === key ? 'all' : key)}>
                    ${label} <span class="facet-count">${counts[key]}</span>
                </button>
            `)}
            <span class="facet-divider"></span>
            ${kindChips.map(([key, label]) => (key === 'all' || kindCounts[key] > 0) && html`
                <button key=${'k:' + key}
                    class="facet-chip ${kind === key ? 'active' : ''}"
                    onClick=${() => setKind(kind === key ? 'all' : key)}>
                    ${label} <span class="facet-count">${kindCounts[key]}</span>
                </button>
            `)}
        </div>
    `;
}

export function NodeList() {
    const [sortBy, setSortBy] = useState('name');
    const [filterTerm, setFilterTerm] = useState('');
    const [treeView, setTreeView] = useState(true);
    const [collapsedNs, setCollapsedNs] = useState(new Set());
    const [kindFacet, setKindFacet] = useState('all');
    const facet = statusFacet.value;
    const setFacet = useCallback((/** @type {string} */ f) => { statusFacet.value = f; }, []);

    // Activity times arrive on `/api/activity/stream`, open while this page
    // or the Launch page is shown (store.js, #272); this used to poll
    // /api/nodes every 3 s, from a hidden list too.

    const allNodes = nodeList.value;

    /** @type {Row[]} */
    const grouped = useMemo(() => {
        const sorter = makeSorter(sortBy);
        const matches = (/** @type {Node} */ n) => matchesFilter(n, filterTerm, facet, kindFacet);

        if (!treeView) {
            // Flat mode: all nodes sorted together, no parent-child grouping
            const flat = allNodes.filter(matches);
            flat.sort(sorter);
            return flat.map(node => ({ node, isChild: false }));
        }

        // Tree mode: namespace groups; containers with their composable
        // children grouped together. All keying by canonical id (phase-50).
        /** @type {Map<string, Node[]>} */
        const containerChildren = new Map();
        /** @type {Node[]} */
        const containers = [];
        /** @type {Node[]} */
        const regularNodes = [];

        for (const node of allNodes) {
            if (node.node_type === 'container') {
                containers.push(node);
                if (!containerChildren.has(node.id)) {
                    containerChildren.set(node.id, []);
                }
            } else if (node.node_type === 'composable_node' && node.container_id) {
                if (!containerChildren.has(node.container_id)) {
                    containerChildren.set(node.container_id, []);
                }
                containerChildren.get(node.container_id)?.push(node);
            } else {
                regularNodes.push(node);
            }
        }

        containerChildren.forEach(children => children.sort(sorter));

        // Build top-level entries: regular nodes + container groups.
        // For activity sort, compute effective activity per container group
        // (max of container + children) so groups interleave with regular nodes.
        /** @type {TopEntry[]} */
        const topLevel = [];

        for (const node of regularNodes) {
            if (matches(node)) {
                topLevel.push({ node, type: 'regular' });
            }
        }
        for (const container of containers) {
            const children = containerChildren.get(container.id) || [];
            const containerMatches = matches(container);
            const matchingChildren = children.filter(matches);
            if (containerMatches || matchingChildren.length > 0) {
                topLevel.push({ node: container, type: 'container', children, containerMatches, matchingChildren });
            }
        }

        if (sortBy === 'activity') {
            // Effective activity: for containers, max across group members
            const effectiveActivity = (/** @type {TopEntry} */ entry) => {
                let t = entry.node.stderr_last_modified || 0;
                if (entry.type === 'container') {
                    for (const child of (containerChildren.get(entry.node.id) || [])) {
                        t = Math.max(t, child.stderr_last_modified || 0);
                    }
                }
                return t;
            };
            topLevel.sort((a, b) => {
                const ta = effectiveActivity(a);
                const tb = effectiveActivity(b);
                if (ta !== tb) return tb - ta;
                return a.node.name.localeCompare(b.node.name);
            });
        } else {
            topLevel.sort((a, b) => sorter(a.node, b.node));
        }

        // Group top-level entries by namespace (collapsible headers),
        // preserving the chosen sort inside each group. Skipped under
        // activity sort — interleaving matters more there.
        const useNsGroups = sortBy !== 'activity';
        /**
         * @param {Row[]} result
         * @param {TopEntry} entry
         * @param {number} depth
         */
        const emit = (result, entry, depth) => {
            result.push({ node: entry.node, isChild: false, depth });
            if (entry.type === 'container') {
                const childrenToShow = entry.containerMatches ? entry.children : entry.matchingChildren;
                for (const child of childrenToShow) {
                    result.push({ node: child, isChild: true, depth });
                }
            }
        };

        /** @type {Row[]} */
        const result = [];
        if (!useNsGroups) {
            for (const entry of topLevel) emit(result, entry, 0);
            return result;
        }

        // Phase-53.4: TRUE nested namespace tree — one level per namespace
        // segment, collapsible at any level. Entries render before child
        // namespaces; the chosen sort is preserved within each level.
        /** @type {NsLevel} */
        const root = { path: '/', children: new Map(), entries: [] };
        for (const entry of topLevel) {
            const ns = entry.node.namespace || '/';
            const segs = ns === '/' ? [] : ns.split('/').filter(Boolean);
            let cur = root;
            let path = '';
            for (const seg of segs) {
                path += '/' + seg;
                if (!cur.children.has(seg)) {
                    cur.children.set(seg, { path, children: new Map(), entries: [] });
                }
                cur = /** @type {NsLevel} */ (cur.children.get(seg));
            }
            cur.entries.push(entry);
        }

        // Cards in a subtree = entries + their visible composable children
        /** @type {(n: NsLevel) => number} */
        const cardCount = (n) => {
            let c = 0;
            for (const e of n.entries) {
                c += 1;
                if (e.type === 'container') {
                    c += (e.containerMatches ? e.children : e.matchingChildren).length;
                }
            }
            for (const child of n.children.values()) c += cardCount(child);
            return c;
        };

        /** @type {(n: NsLevel, depth: number) => void} */
        const walk = (n, depth) => {
            for (const entry of n.entries) emit(result, entry, depth);
            for (const seg of Array.from(n.children.keys()).sort()) {
                const child = /** @type {NsLevel} */ (n.children.get(seg));
                result.push({ nsHeader: child.path, seg, depth, count: cardCount(child) });
                if (collapsedNs.has(child.path)) continue;
                walk(child, depth + 1);
            }
        };
        walk(root, 0);
        return result;
    }, [allNodes, sortBy, filterTerm, facet, kindFacet, treeView, collapsedNs]);

    const onFilterNamespace = useCallback((/** @type {string} */ ns) => {
        setFilterTerm(ns);
    }, []);

    const onViewNode = useCallback((/** @type {string} */ name) => {
        selectedNode.value = name;
        nodePanelOpen.value = true;
        activeTab.value = activeTab.peek() || 'stderr';
    }, []);

    return html`
        <div class="nodes-view" style="display:block;">
            <div class="view-header">
                <div class="sort-controls">
                    <label for="sort-by">Sort by:</label>
                    <select id="sort-by" value=${sortBy} onChange=${(/** @type {Event} */ e) => setSortBy(/** @type {HTMLSelectElement} */ (e.target).value)}>
                        <option value="name">Name (A-Z)</option>
                        <option value="name-desc">Name (Z-A)</option>
                        <option value="type">Type</option>
                        <option value="status">Status</option>
                        <option value="activity">Last Activity</option>
                    </select>
                    <label class="toggle-checkbox tree-toggle">
                        <input type="checkbox" checked=${treeView}
                            onChange=${(/** @type {Event} */ e) => setTreeView(/** @type {HTMLInputElement} */ (e.target).checked)} />
                        <span class="toggle-label">Tree</span>
                    </label>
                </div>
                <input type="text" class="search-box" id="search" placeholder="Filter nodes (name, ns, package, exec)..."
                    value=${filterTerm} onInput=${(/** @type {Event} */ e) => setFilterTerm(/** @type {HTMLInputElement} */ (e.target).value)} />
                <${BulkOperations} />
            </div>
            <${FacetBar} nodes=${allNodes} facet=${facet} setFacet=${setFacet} kind=${kindFacet} setKind=${setKindFacet} />
            <div class="node-list">
                ${grouped.length === 0 && html`<div class="no-nodes">No nodes found</div>`}
                ${grouped.map((/** @type {Row} */ entry) => 'nsHeader' in entry ? html`
                    <div key=${'ns:' + entry.nsHeader} class="ns-group-header"
                        style=${{ marginLeft: (entry.depth || 0) * 16 + 'px' }}
                        title=${entry.nsHeader}
                        ...${clickable(() => {
                            const next = new Set(collapsedNs);
                            if (next.has(entry.nsHeader)) next.delete(entry.nsHeader);
                            else next.add(entry.nsHeader);
                            setCollapsedNs(next);
                        })}>
                        <span class="ns-group-arrow">${collapsedNs.has(entry.nsHeader) ? '▸' : '▾'}</span>
                        <span class="ns-group-name">${entry.seg ? '/' + entry.seg : entry.nsHeader}</span>
                        <span class="ns-group-count">${entry.count}</span>
                    </div>
                ` : html`
                    <div key=${entry.node.id} style=${{ marginLeft: (entry.depth || 0) * 16 + 'px' }}>
                        <${NodeCard} node=${entry.node} isChild=${entry.isChild}
                            onFilterNamespace=${onFilterNamespace} onViewNode=${onViewNode} />
                    </div>
                `)}
            </div>
        </div>
    `;
}

function BulkOperations() {
    // A confirm() stays for these two: they act on every member at once,
    // and the browser's own dialog is the one confirmation every user and
    // screen reader already knows.
    const startAll = useCallback(async () => {
        if (!confirm('Start all nodes?')) return;
        await postAction('/api/nodes/start-all', 'Start all');
    }, []);

    const stopAll = useCallback(async () => {
        if (!confirm('Stop all nodes?')) return;
        await postAction('/api/nodes/stop-all', 'Stop all');
    }, []);

    return html`
        <div class="bulk-operations">
            <button class="btn-bulk btn-success" onClick=${startAll}>${'▶'} Start All</button>
            <button class="btn-bulk btn-danger" onClick=${stopAll}>${'■'} Stop All</button>
        </div>
    `;
}
