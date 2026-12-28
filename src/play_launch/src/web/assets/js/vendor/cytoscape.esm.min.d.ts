// Types for the vendored Cytoscape bundle (`cytoscape.esm.min.js`), written
// for play_launch, not vendored (phase 105 W2, #57): only the part of the API
// GraphView.js calls.

export interface Position { x: number; y: number }

export interface BoundingBox { x1: number; y1: number; x2: number; y2: number; w: number; h: number }

/**
 * The data GraphView puts on its elements (`toElements`, `edgeData`). A key
 * is on the elements of the kind that carries it (a port's `side`, an
 * edge's `channel`), and GraphView reads it after testing the element's
 * class, so the reads below are typed as present.
 */
export interface ElementData {
    id: string;
    parent: string;
    /** Group: namespace | container. Channel, port, edge: topic | service | action | bundle. */
    kind: string;
    name: string;
    label: string;
    title: string;
    depth: number;
    fqn: string;
    memberId: string | null;
    role: string;
    state: string;
    side: string;
    node: string;
    status: string | null;
    source: string;
    target: string;
    channel: string;
    count: number;
    names: string[];
    rate: number;
    traffic: import('../../../../../bindings/EndpointTraffic').EndpointTraffic | null;
    segW: string;
    segD: string;
    w: number;
    h: number;
}

export interface ElementDefinition {
    group: 'nodes' | 'edges';
    data: Partial<ElementData> & Record<string, unknown>;
    position?: Position;
    classes?: string;
    grabbable?: boolean;
}

/** A collection of elements (one element is a collection of one). */
export interface Collection {
    readonly length: number;
    id(): string;
    data(): ElementData;
    data<K extends keyof ElementData>(key: K): ElementData[K];
    data<K extends keyof ElementData>(key: K, value: ElementData[K]): this;
    data(values: Partial<ElementData> & Record<string, unknown>): this;
    cy(): Core;
    isEdge(): boolean;
    hasClass(name: string): boolean;
    addClass(names: string): this;
    removeClass(names: string): this;
    classes(names: string): this;
    select(): this;
    unselect(): this;
    remove(): this;
    empty(): boolean;
    union(other: Collection): Collection;
    not(other: Collection): Collection;
    merge(other: Collection): this;
    filter(selector: string): Collection;
    filter(test: (ele: Collection) => boolean): Collection;
    forEach(each: (ele: Collection) => void): void;
    connectedNodes(selector?: string): Collection;
    connectedEdges(): Collection;
    ancestors(): Collection;
    descendants(): Collection;
    renderedPosition(): Position;
    renderedBoundingBox(options?: { includeLabels?: boolean }): BoundingBox;
}

export interface EventObject {
    /** The element the event happened on, or the core for the background. */
    target: Collection | Core;
    originalEvent?: Event;
    renderedPosition?: Position;
}

export type EventHandler = (evt: EventObject) => void;

export interface Core {
    container(): HTMLElement;
    elements(): Collection;
    nodes(selector?: string): Collection;
    collection(): Collection;
    getElementById(id: string): Collection;
    add(elements: ElementDefinition[]): Collection;
    batch(update: () => void): void;
    style(style: unknown): this;
    on(events: string, handler: EventHandler): this;
    on(events: string, selector: string, handler: EventHandler): this;
    off(events: string, handler: EventHandler): this;
    off(events: string, selector: string, handler: EventHandler): this;
    zoom(): number;
    zoom(level: number): this;
    zoom(options: { level: number, renderedPosition: Position }): this;
    minZoom(): number;
    maxZoom(): number;
    fit(elements?: Collection, padding?: number): this;
    center(elements?: Collection): this;
    panBy(by: Position): this;
    width(): number;
    height(): number;
    resize(): this;
    destroy(): void;
    destroyed(): boolean;
}

export interface CoreOptions {
    container: HTMLElement;
    elements: ElementDefinition[];
    style: unknown;
    layout: { name: string };
    minZoom?: number;
    maxZoom?: number;
    wheelSensitivity?: number;
    autoungrabify?: boolean;
    boxSelectionEnabled?: boolean;
}

export default function cytoscape(options: CoreOptions): Core;
