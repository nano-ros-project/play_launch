// Re-export auto-generated TypeScript types from ts-rs.
// These types mirror the exact serde JSON shapes produced by the Rust backend.
// Regenerate with: cargo test -- export_bindings (in src/play_launch/)

export type { BlockReason } from '../../../../bindings/BlockReason';
export type { BoolParam } from '../../../../bindings/BoolParam';
export type { ParamEntry } from '../../../../bindings/ParamEntry';
export type { ParamValue } from '../../../../bindings/ParamValue';
export type { SetParamResult } from '../../../../bindings/SetParamResult';
export type { ComposableBlockReason } from '../../../../bindings/ComposableBlockReason';
export type { ComposableNodeStatus } from '../../../../bindings/ComposableNodeStatus';
export type { HealthSummary } from '../../../../bindings/HealthSummary';
export type { NodeDetails } from '../../../../bindings/NodeDetails';
export type { NodeStatus } from '../../../../bindings/NodeStatus';
export type { NodeSummary } from '../../../../bindings/NodeSummary';
export type { ExitRecord } from '../../../../bindings/ExitRecord';
export type { NodeType } from '../../../../bindings/NodeType';
export type { StateEvent } from '../../../../bindings/StateEvent';
export type { SystemStatsSnapshot } from '../../../../bindings/SystemStatsSnapshot';
export type { UnifiedStatus } from '../../../../bindings/UnifiedStatus';

// Phase 105 W2: the payloads added after phase 20.
export type { HealthSnapshot } from '../../../../bindings/HealthSnapshot';
export type { StartupTimeline } from '../../../../bindings/StartupTimeline';
export type { StartupRow } from '../../../../bindings/StartupRow';
export type { StartupRespawn } from '../../../../bindings/StartupRespawn';
export type { Issue } from '../../../../bindings/Issue';
export type { Subject } from '../../../../bindings/Subject';
export type { Link } from '../../../../bindings/Link';
export type { MemberLogView } from '../../../../bindings/MemberLogView';
export type { ResourceSnapshot } from '../../../../bindings/ResourceSnapshot';
export type { MemberResources } from '../../../../bindings/MemberResources';
export type { ParamsReport } from '../../../../bindings/ParamsReport';
export type { TfSnapshot } from '../../../../bindings/TfSnapshot';
export type { DiscoveryView } from '../../../../bindings/DiscoveryView';
export type { HostFacts } from '../../../../bindings/HostFacts';
export type { Usage } from '../../../../bindings/Usage';
export type { Pressure } from '../../../../bindings/Pressure';
export type { Stall } from '../../../../bindings/Stall';
export type { Fit } from '../../../../bindings/Fit';
export type { EntitySnapshot } from '../../../../bindings/EntitySnapshot';
export type { LiveRow } from '../../../../bindings/LiveRow';
export type { QosView } from '../../../../bindings/QosView';
export type { Flag } from '../../../../bindings/Flag';
export type { ChainSnapshot } from '../../../../bindings/ChainSnapshot';
export type { ChainPath } from '../../../../bindings/ChainPath';
export type { TopicAge } from '../../../../bindings/TopicAge';
export type { TfEdgeView } from '../../../../bindings/TfEdgeView';
export type { GraphSnapshot } from '../../../../bindings/GraphSnapshot';
export type { Endpoint } from '../../../../bindings/Endpoint';
export type { EndpointTraffic } from '../../../../bindings/EndpointTraffic';
export type { QosSummary } from '../../../../bindings/QosSummary';
export type { TrafficFlag } from '../../../../bindings/TrafficFlag';
export type { TopicGraph } from '../../../../bindings/TopicGraph';
export type { ServiceGraph } from '../../../../bindings/ServiceGraph';
export type { ActionGraph } from '../../../../bindings/ActionGraph';
export type { DiagnosticStatus } from '../../../../bindings/DiagnosticStatus';
export type { LevelHistory } from '../../../../bindings/LevelHistory';
export type { Counts } from '../../../../bindings/Counts';
export type { DiagnosticCounts } from '../../../../bindings/DiagnosticCounts';

// The store, on `window` for the browser console (app.js).
declare global {
    interface Window { store?: typeof import('./store.js') }
}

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

/** The parts of a scene (graph-model.js's `buildScene`) the layout reads:
 *  graph-layout.js turns these into ELK's graph. */
export type LayoutGroup = { id: string, kind: string, label: string, members: number, parent: string | null, collapsed?: boolean };
export type LayoutNode = { id: string, label: string, parent: string | null, ports: { id: string, side: string }[] };
export type LayoutScene = {
    groups: Map<string, LayoutGroup>,
    nodes: Map<string, LayoutNode>,
    channels: Map<string, { id: string, parent: string | null }>,
    edges: Map<string, { id: string, source: string, target: string }>,
};

/** A scope of `GET /api/launch-tree` (the resolver's `ScopeEntry`, which
 *  has no generated binding), as far as the page reads it. */
export type LaunchScope = {
    id: number,
    origin?: { pkg?: string | null, file: string },
    ns: string,
    args?: Record<string, string>,
    parent: number | null,
};

/** `GET /api/launch-tree`: the scope table and each member's scope. */
export type LaunchTree = { scopes: LaunchScope[], node_scopes: Record<string, number> };

/** `GET /api/chains/paths` (handlers.rs builds it with `json!`, so it has no
 *  generated binding). */
export type ChainPathsResponse = {
    version: number,
    from: string,
    to: string,
    paths: import('../../../../bindings/ChainPath').ChainPath[],
    truncated: boolean,
    sink_age: import('../../../../bindings/TopicAge').TopicAge | null,
    budget: { name: string, max_latency_ms: number } | null,
};

// The scene graph-model.js's `buildScene` makes from a graph snapshot, and
// GraphView draws. The layout reads part of it (`LayoutScene` above).
export type ChannelKind = 'topic' | 'service' | 'action';

/** What the graph page shows (its toolbar's switches). */
export type GraphOpts = { hidden: boolean, infra: boolean, services: boolean, actions: boolean, unused: boolean };

export type SceneGroup = {
    id: string,
    kind: 'namespace' | 'container',
    /** A namespace, or a container's FQN. */
    name: string,
    label: string,
    parent: string | null,
    /** Visible nodes inside, at any depth. */
    members: number,
    /** A container box's own node. */
    node?: import('../../../../bindings/GraphNode').GraphNode | null,
    collapsed?: boolean,
};

export type ScenePort = {
    id: string,
    side: 'in' | 'out',
    kind: ChannelKind,
    name: string,
    /** The scene node it is on. */
    node: string,
    parent: string | null,
};

export type SceneNode = {
    id: string,
    fqn: string,
    label: string,
    parent: string | null,
    role: import('../../../../bindings/NodeRole').NodeRole,
    memberId: string | null,
    matchedBy: import('../../../../bindings/MatchedBy').MatchedBy,
    duplicate: boolean,
    ports: ScenePort[],
};

export type SceneChannel = {
    id: string,
    kind: ChannelKind,
    name: string,
    label: string,
    parent: string | null,
    status: import('../../../../bindings/TrafficStatus').TrafficStatus | null,
    rate: number | null,
    outs: number,
    ins: number,
};

/** An endpoint's edge: an output port to its channel, or a channel to an
 *  input port. */
export type SceneChannelEdge = {
    id: string,
    kind: ChannelKind,
    channel: string,
    side: 'in' | 'out',
    source: string,
    target: string,
    /** The FQN of the node the endpoint belongs to. */
    node: string,
    traffic: import('../../../../bindings/EndpointTraffic').EndpointTraffic | null,
    measured: boolean,
    /** Endpoints folded into it (several, inside a collapsed box). */
    count: number,
};

/** The topics between two collapsed boxes, as one edge. */
export type SceneBundleEdge = {
    id: string,
    kind: 'bundle',
    channel: null,
    side: 'bundle',
    source: string,
    target: string,
    node: null,
    traffic: null,
    measured: boolean,
    count: number,
    names: string[],
    rate: number,
    status: import('../../../../bindings/TrafficStatus').TrafficStatus | null,
};

export type SceneEdge = SceneChannelEdge | SceneBundleEdge;

export type Scene = {
    groups: Map<string, SceneGroup>,
    nodes: Map<string, SceneNode>,
    channels: Map<string, SceneChannel>,
    edges: Map<string, SceneEdge>,
};

// The Launch page's selection endpoints (web/selection.rs builds them with
// `json!`, so they have no generated binding).

/** `GET /api/selection`. */
export type SelectionInfo = {
    reload: boolean,
    export: boolean,
    excluded: string[],
    /** Members whose resolution changed at the last Reload. */
    changed: string[],
    flags: string[],
    command: string,
};

/** `POST /api/selection/check`: what Apply would do, or why it cannot. */
export type SelectionReport = SelectionPlan | { error: string };
export type SelectionPlan = {
    error?: undefined,
    start: string[],
    stop: string[],
    restart: string[],
    added: { container: string, needed_by: number }[],
    cut_inputs: { topic: string, subscribers: number, publishers: string[] }[],
    warnings: string[],
};

/** `POST /api/selection/export`, while it runs, or its error. */
export type ExportResult = ExportDone | { busy: true, error?: undefined, file?: undefined } | { error: string, busy?: undefined, file?: undefined };
export type ExportDone = {
    busy?: undefined,
    error?: undefined,
    file: string,
    run: string[],
    lost: string[],
    opened: string[],
    differences: string[],
    zip: string,
};
