import { vec3 } from 'math';
import { isEdgeActive } from '../../collision/active-edges';
import type { BvhSplitStrategy } from './triangle-mesh-bvh';
import * as triangleMeshBvh from './triangle-mesh-bvh';
import type { TriangleMeshData } from './triangle-mesh-data';
import {
    createDoubles,
    OFFSET_ACTIVE_EDGES,
    OFFSET_INDEX_A,
    OFFSET_INDEX_B,
    OFFSET_INDEX_C,
    OFFSET_MATERIAL_ID,
    OFFSET_NORMAL_X,
    OFFSET_NORMAL_Y,
    OFFSET_NORMAL_Z,
    TRIANGLE_STRIDE,
} from './triangle-mesh-data';

/** settings for building a triangle mesh */
export type TriangleMeshBuilderSettings = {
    positions: ArrayLike<number>;
    indices: ArrayLike<number>;
    /**
     * Optional per-triangle material indices.
     * Length should match number of triangles (indices.length / 3).
     * Default: -1 for all triangles (no material).
     */
    materialIds?: number[];
    /**
     * Threshold for detecting degenerate triangles.
     * A triangle is considered degenerate if |cross product| < this value.
     */
    degenerateTolerance: number;
    /**
     * BVH split strategy.
     */
    bvhSplitStrategy: BvhSplitStrategy;
    /**
     * Maximum triangles per leaf node in the BVH.
     */
    bvhMaxLeafTris: number;
    /**
     * Cosine threshold for active edge determination.
     * Edges with cos(dihedral_angle) >= this value are considered smooth/inactive.
     */
    activeEdgeCosThresholdAngle: number;
};

/** result of building a triangle mesh */
export type TriangleMeshBuildResult = {
    data: TriangleMeshData;
    bvh: triangleMeshBvh.TriangleMeshBVH;
};

const _a = /* @__PURE__ */ vec3.create();
const _b = /* @__PURE__ */ vec3.create();
const _c = /* @__PURE__ */ vec3.create();
const _edge1 = /* @__PURE__ */ vec3.create();
const _edge2 = /* @__PURE__ */ vec3.create();
const _crossProduct = /* @__PURE__ */ vec3.create();
const _normal = /* @__PURE__ */ vec3.create();

/** build a triangle mesh from positions and indices */
export function buildTriangleMesh(settings: TriangleMeshBuilderSettings): TriangleMeshBuildResult {
    const tolerance = settings.degenerateTolerance;

    /* deduplicate vertices */
    const { positions, indexMap } = deduplicateVertices(settings.positions);

    /* create initial triangles in interleaved format */
    const rawTriangleCount = Math.floor(settings.indices.length / 3);
    const triangleBuffer = createDoubles(rawTriangleCount * TRIANGLE_STRIDE);

    let validTriangleCount = 0;

    for (let i = 0; i < rawTriangleCount; i++) {
        // get vertex indices from input
        const ia_input = settings.indices[i * 3 + 0];
        const ib_input = settings.indices[i * 3 + 1];
        const ic_input = settings.indices[i * 3 + 2];

        // map to deduplicated indices
        const ia = indexMap[ia_input];
        const ib = indexMap[ib_input];
        const ic = indexMap[ic_input];

        // get vertex positions
        _a[0] = positions[ia * 3 + 0];
        _a[1] = positions[ia * 3 + 1];
        _a[2] = positions[ia * 3 + 2];

        _b[0] = positions[ib * 3 + 0];
        _b[1] = positions[ib * 3 + 1];
        _b[2] = positions[ib * 3 + 2];

        _c[0] = positions[ic * 3 + 0];
        _c[1] = positions[ic * 3 + 1];
        _c[2] = positions[ic * 3 + 2];

        // check for degeneracy
        vec3.subtract(_edge1, _b, _a);
        vec3.subtract(_edge2, _c, _a);
        vec3.cross(_crossProduct, _edge1, _edge2);

        const crossMagnitude = vec3.length(_crossProduct);

        if (crossMagnitude < tolerance) {
            // degenerate triangle, skip
            continue;
        }

        // compute and normalize normal
        vec3.normalize(_normal, _crossProduct);

        // store triangle in buffer at validTriangleCount position
        const offset = validTriangleCount * TRIANGLE_STRIDE;

        // store indices
        triangleBuffer[offset + OFFSET_INDEX_A] = ia;
        triangleBuffer[offset + OFFSET_INDEX_B] = ib;
        triangleBuffer[offset + OFFSET_INDEX_C] = ic;

        // store normal
        triangleBuffer[offset + OFFSET_NORMAL_X] = _normal[0];
        triangleBuffer[offset + OFFSET_NORMAL_Y] = _normal[1];
        triangleBuffer[offset + OFFSET_NORMAL_Z] = _normal[2];

        // store active edges (default: all active, will be updated later)
        triangleBuffer[offset + OFFSET_ACTIVE_EDGES] = 0b111;

        // store material index
        const materialId = settings.materialIds?.[i] ?? -1;
        triangleBuffer[offset + OFFSET_MATERIAL_ID] = materialId;

        validTriangleCount++;
    }

    // trim buffer to actual valid triangle count
    triangleBuffer.length = validTriangleCount * TRIANGLE_STRIDE;

    /* remove duplicate triangles */
    let finalTriangleCount = 0;

    // the triangles kept so far, by their vertices
    const slots = createSlots(validTriangleCount);
    const canonical = new Int32Array(validTriangleCount * 3);
    let writeIdx = 0;

    for (let readIdx = 0; readIdx < validTriangleCount; readIdx++) {
        const readOffset = readIdx * TRIANGLE_STRIDE;
        const ia = triangleBuffer[readOffset + OFFSET_INDEX_A];
        const ib = triangleBuffer[readOffset + OFFSET_INDEX_B];
        const ic = triangleBuffer[readOffset + OFFSET_INDEX_C];
        const materialId = triangleBuffer[readOffset + OFFSET_MATERIAL_ID];

        // rotate indices so lowest comes first (preserves winding order)
        let iaCanon: number, ibCanon: number, icCanon: number;
        if (ia < ib) {
            if (ia < ic) {
                iaCanon = ia;
                ibCanon = ib;
                icCanon = ic;
            } else {
                iaCanon = ic;
                ibCanon = ia;
                icCanon = ib;
            }
        } else {
            if (ib < ic) {
                iaCanon = ib;
                ibCanon = ic;
                icCanon = ia;
            } else {
                iaCanon = ic;
                ibCanon = ia;
                icCanon = ib;
            }
        }

        let slot = hash(iaCanon, ibCanon, icCanon) & (slots.length - 1);
        let kept = slots[slot];
        while (
            kept !== EMPTY_SLOT &&
            (canonical[kept * 3] !== iaCanon ||
                canonical[kept * 3 + 1] !== ibCanon ||
                canonical[kept * 3 + 2] !== icCanon ||
                triangleBuffer[kept * TRIANGLE_STRIDE + OFFSET_MATERIAL_ID] !== materialId)
        ) {
            slot = (slot + 1) & (slots.length - 1);
            kept = slots[slot];
        }

        if (kept === EMPTY_SLOT) {
            slots[slot] = writeIdx;
            canonical[writeIdx * 3] = iaCanon;
            canonical[writeIdx * 3 + 1] = ibCanon;
            canonical[writeIdx * 3 + 2] = icCanon;

            if (writeIdx !== readIdx) {
                const writeOffset = writeIdx * TRIANGLE_STRIDE;
                for (let j = 0; j < TRIANGLE_STRIDE; j++) {
                    triangleBuffer[writeOffset + j] = triangleBuffer[readOffset + j];
                }
            }
            writeIdx++;
        }
    }
    finalTriangleCount = writeIdx;

    // trim buffer to actual unique count
    triangleBuffer.length = finalTriangleCount * TRIANGLE_STRIDE;

    const finalTriangleBuffer = triangleBuffer;

    // create data structure
    const data: TriangleMeshData = {
        positions,
        triangleBuffer: finalTriangleBuffer,
        triangleCount: finalTriangleCount,
        triangleAABBs: [],
    };

    /* compute active edges based on dihedral angles */
    computeActiveEdges(data, settings.activeEdgeCosThresholdAngle);

    /* build BVH with cleaned triangles. this also computes the per-triangle aabbs */
    const bvh = triangleMeshBvh.build(data, {
        strategy: settings.bvhSplitStrategy,
        maxLeafTris: settings.bvhMaxLeafTris,
    });

    return {
        data,
        bvh,
    };
}

const EMPTY_SLOT = -1;

/** an open addressing hash table for up to `count` indices. the size is a power of two, at least a third stays empty */
function createSlots(count: number): Int32Array {
    let size = 16;
    while (size < count * 1.5) size *= 2;
    return new Int32Array(size).fill(EMPTY_SLOT);
}

/** a hash of three 32 bit integers, 0 or greater */
function hash(a: number, b: number, c: number): number {
    let h = Math.imul(a, 0x9e3779b1) ^ Math.imul(b, 0x85ebca77) ^ Math.imul(c, 0xc2b2ae3d);
    h = Math.imul(h ^ (h >>> 15), 0x2c1b3c6d);
    h = Math.imul(h ^ (h >>> 12), 0x297a2d39);
    return (h ^ (h >>> 15)) >>> 1;
}

const WELD_GRID_INV = 1e8; // 1 / 1e-8

function deduplicateVertices(inputPositions: ArrayLike<number>): {
    positions: number[];
    indexMap: Int32Array;
} {
    const vertexCount = Math.floor(inputPositions.length / 3);
    const slots = createSlots(vertexCount);
    const positions = createDoubles(vertexCount * 3);
    const indexMap = new Int32Array(vertexCount);
    let uniqueCount = 0;

    for (let i = 0; i < vertexCount; i++) {
        const x = inputPositions[i * 3];
        const y = inputPositions[i * 3 + 1];
        const z = inputPositions[i * 3 + 2];
        const qx = Math.round(x * WELD_GRID_INV);
        const qy = Math.round(y * WELD_GRID_INV);
        const qz = Math.round(z * WELD_GRID_INV);

        // a kept vertex is on the grid point its own position rounds to
        let slot = hash(qx | 0, qy | 0, qz | 0) & (slots.length - 1);
        let idx = slots[slot];
        while (
            idx !== EMPTY_SLOT &&
            (Math.round(positions[idx * 3] * WELD_GRID_INV) !== qx ||
                Math.round(positions[idx * 3 + 1] * WELD_GRID_INV) !== qy ||
                Math.round(positions[idx * 3 + 2] * WELD_GRID_INV) !== qz)
        ) {
            slot = (slot + 1) & (slots.length - 1);
            idx = slots[slot];
        }

        if (idx === EMPTY_SLOT) {
            idx = uniqueCount++;
            slots[slot] = idx;
            positions[idx * 3] = x;
            positions[idx * 3 + 1] = y;
            positions[idx * 3 + 2] = z;
        }
        indexMap[i] = idx;
    }
    positions.length = uniqueCount * 3;

    return { positions, indexMap };
}

const _normal0 = /* @__PURE__ */ vec3.create();
const _normal1 = /* @__PURE__ */ vec3.create();
const _edgeDirection = /* @__PURE__ */ vec3.create();

/*
 * Compute which edges are "active" (sharp) based on dihedral angles.
 *
 * An edge is active if:
 * - It's a boundary edge (only one triangle uses it)
 * - It's a non-manifold edge (more than 2 triangles use it)
 * - The dihedral angle threshold is disabled (cosThreshold < 0.0)
 * - The edge is convex and the dihedral angle between adjacent triangles exceeds the threshold (cos(angle) < cosThreshold)
 *
 * Concave edges between two triangles are never active.
 *
 * Active edges are important for collision detection to avoid smoothing at sharp features.
 */

/** what is known of an edge from the first triangle that uses it, in place of the index of the second one's edge */
const BOUNDARY_EDGE = -1;
const SETTLED_EDGE = -2;

function computeActiveEdges(data: TriangleMeshData, cosThreshold: number): void {
    // early exit: if threshold is negative, all edges remain active
    if (cosThreshold < 0.0) {
        return;
    }

    // every triangle has three edges: triangle * 3 for AB (bit 0), + 1 for BC (bit 1), + 2 for CA (bit 2).
    // an edge shared by two triangles is found at its first use, which names the second one. an edge with more
    // triangles is non-manifold and stays active, as does a boundary edge
    const edgeCount = data.triangleCount * 3;
    const secondUse = new Int32Array(edgeCount);
    const slots = createSlots(edgeCount);

    // phase 1: build - find the first use of each edge
    for (let edge = 0; edge < edgeCount; edge++) {
        const from = edgeVertex(data, edge, 0);
        const to = edgeVertex(data, edge, 1);
        const lo = from < to ? from : to;
        const hi = from < to ? to : from;

        let slot = hash(lo, hi, 0) & (slots.length - 1);
        let first = slots[slot];
        while (first !== EMPTY_SLOT) {
            const firstFrom = edgeVertex(data, first, 0);
            const firstTo = edgeVertex(data, first, 1);
            if ((firstFrom === lo && firstTo === hi) || (firstFrom === hi && firstTo === lo)) break;
            slot = (slot + 1) & (slots.length - 1);
            first = slots[slot];
        }

        if (first === EMPTY_SLOT) {
            slots[slot] = edge;
            secondUse[edge] = BOUNDARY_EDGE;
        } else {
            secondUse[first] = secondUse[first] === BOUNDARY_EDGE ? edge : SETTLED_EDGE;
            secondUse[edge] = SETTLED_EDGE;
        }
    }

    // phase 2: process - check manifold edges for smoothness
    for (let edge0 = 0; edge0 < edgeCount; edge0++) {
        const edge1 = secondUse[edge0];
        if (edge1 < 0) {
            continue;
        }

        const triIdx0 = Math.floor(edge0 / 3);
        const edgeMask0 = 1 << (edge0 - triIdx0 * 3);
        const triIdx1 = Math.floor(edge1 / 3);
        const edgeMask1 = 1 << (edge1 - triIdx1 * 3);

        // retrieve triangle normals
        const offset0 = triIdx0 * TRIANGLE_STRIDE;
        _normal0[0] = data.triangleBuffer[offset0 + OFFSET_NORMAL_X];
        _normal0[1] = data.triangleBuffer[offset0 + OFFSET_NORMAL_Y];
        _normal0[2] = data.triangleBuffer[offset0 + OFFSET_NORMAL_Z];

        const offset1 = triIdx1 * TRIANGLE_STRIDE;
        _normal1[0] = data.triangleBuffer[offset1 + OFFSET_NORMAL_X];
        _normal1[1] = data.triangleBuffer[offset1 + OFFSET_NORMAL_Y];
        _normal1[2] = data.triangleBuffer[offset1 + OFFSET_NORMAL_Z];

        // edge direction as wound by the first triangle
        const edgeStartIndex = edgeVertex(data, edge0, 0);
        const edgeEndIndex = edgeVertex(data, edge0, 1);
        _edgeDirection[0] = data.positions[edgeEndIndex * 3] - data.positions[edgeStartIndex * 3];
        _edgeDirection[1] = data.positions[edgeEndIndex * 3 + 1] - data.positions[edgeStartIndex * 3 + 1];
        _edgeDirection[2] = data.positions[edgeEndIndex * 3 + 2] - data.positions[edgeStartIndex * 3 + 2];

        // concave edges are never active, convex edges are active past the threshold angle
        if (!isEdgeActive(_normal0, _normal1, _edgeDirection, cosThreshold)) {
            // mark edge as inactive in both triangles
            const activeEdges0 = data.triangleBuffer[offset0 + OFFSET_ACTIVE_EDGES];
            const activeEdges1 = data.triangleBuffer[offset1 + OFFSET_ACTIVE_EDGES];

            data.triangleBuffer[offset0 + OFFSET_ACTIVE_EDGES] = activeEdges0 & ~edgeMask0;
            data.triangleBuffer[offset1 + OFFSET_ACTIVE_EDGES] = activeEdges1 & ~edgeMask1;
        }
        // else: sharp convex edge, edges remain active (initialized to 0b111)
    }
}

/** the vertex a triangle's edge starts at (end 0) or ends at (end 1) */
function edgeVertex(data: TriangleMeshData, edge: number, end: number): number {
    const triIdx = Math.floor(edge / 3);
    return data.triangleBuffer[triIdx * TRIANGLE_STRIDE + OFFSET_INDEX_A + ((edge - triIdx * 3 + end) % 3)];
}
