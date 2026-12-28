// Re-export auto-generated TypeScript types from ts-rs.
// These types mirror the exact serde JSON shapes produced by the Rust backend.
// Regenerate with: cargo test -- export_bindings (in src/play_launch/)

export type { BlockReason } from '../../../../bindings/BlockReason';
export type { BoolParam } from '../../../../bindings/BoolParam';
export type { ComposableBlockReason } from '../../../../bindings/ComposableBlockReason';
export type { ComposableNodeStatus } from '../../../../bindings/ComposableNodeStatus';
export type { HealthSummary } from '../../../../bindings/HealthSummary';
export type { NodeDetails } from '../../../../bindings/NodeDetails';
export type { NodeStatus } from '../../../../bindings/NodeStatus';
export type { NodeSummary } from '../../../../bindings/NodeSummary';
export type { NodeType } from '../../../../bindings/NodeType';
export type { StateEvent } from '../../../../bindings/StateEvent';
export type { SystemStatsSnapshot } from '../../../../bindings/SystemStatsSnapshot';
export type { UnifiedStatus } from '../../../../bindings/UnifiedStatus';

// Phase 105 W2: the payloads added after phase 20.
export type { HealthSnapshot } from '../../../../bindings/HealthSnapshot';
export type { StartupTimeline } from '../../../../bindings/StartupTimeline';
export type { EntitySnapshot } from '../../../../bindings/EntitySnapshot';
export type { ChainSnapshot } from '../../../../bindings/ChainSnapshot';
export type { ChainPath } from '../../../../bindings/ChainPath';
export type { GraphSnapshot } from '../../../../bindings/GraphSnapshot';
export type { DiagnosticStatus } from '../../../../bindings/DiagnosticStatus';
export type { LevelHistory } from '../../../../bindings/LevelHistory';
export type { Counts } from '../../../../bindings/Counts';
export type { DiagnosticCounts } from '../../../../bindings/DiagnosticCounts';

// Phase 105 W2: shapes the page itself makes, shared by the store, the
// router and the components that read them.

/** The graph element the Graph page has selected. The router writes it
 *  into the hash as `<type>:<id>`; `data` is what the element carries. */
export type GraphSelection = { type: string, id: string, data: Record<string, unknown> };

/** The scope or node the Launch page has selected. */
export type LaunchSelection = { type: 'scope', id: number } | { type: 'node', name: string };

/** A Cytoscape element as the stylesheet reads it (graph-styles.js): the
 *  data fields graph-model.js puts on the scene's elements. */
export type GraphElement = {
    data(key: 'depth' | 'rate'): number | undefined;
    data(key: 'count'): number;
    data(key: 'state' | 'status'): string | undefined;
    data(key: 'segW' | 'segD'): unknown;
};
