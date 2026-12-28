// Types for the vendored elkjs bundle (`elk.bundled.esm.js`), written for
// play_launch, not vendored (phase 105 W2, #57): only the part of the API
// graph-layout.js and elk-worker.js call, in elkjs's own JSON graph terms.

/** A point of an edge's route. */
export interface ElkPoint { x: number; y: number }

/** One routed piece of an edge. */
export interface ElkEdgeSection {
    startPoint: ElkPoint;
    endPoint: ElkPoint;
    bendPoints?: ElkPoint[];
}

/** ELK's options are strings, keyed by option id (`elk.direction`). */
export type ElkLayoutOptions = Record<string, string>;

/** A port, as it is given to ELK. */
export interface ElkPort {
    id: string;
    width?: number;
    height?: number;
    layoutOptions?: ElkLayoutOptions;
}

/** An edge between nodes or ports, by id. */
export interface ElkEdge {
    id: string;
    sources: string[];
    targets: string[];
    sections?: ElkEdgeSection[];
}

/** A node (or the root graph), as it is given to ELK. */
export interface ElkNode {
    id: string;
    width?: number;
    height?: number;
    layoutOptions?: ElkLayoutOptions;
    children?: ElkNode[];
    ports?: ElkPort[];
    edges?: ElkEdge[];
}

/** A port after layout: placed, relative to its node. */
export interface ElkLaidOutPort extends ElkPort {
    x: number;
    y: number;
    width: number;
    height: number;
}

/** A node after layout: placed, relative to its parent, with its edges routed. */
export interface ElkLaidOutNode extends ElkNode {
    x: number;
    y: number;
    width: number;
    height: number;
    children?: ElkLaidOutNode[];
    ports?: ElkLaidOutPort[];
}

export interface ElkOptions {
    /** Run the layout in this worker (a module worker of `elk-worker.js`). */
    workerFactory?: (url?: string) => Worker;
}

export default class ELK {
    constructor(options?: ElkOptions);
    layout(graph: ElkNode): Promise<ElkLaidOutNode>;
}
