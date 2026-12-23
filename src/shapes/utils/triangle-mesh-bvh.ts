import { type Vec3, vec3 } from 'math';
import { type Box3, box3 } from 'math/shapes';
import {
    NODE_AXIS_OR_COUNT,
    NODE_MAX_X,
    NODE_MAX_Y,
    NODE_MAX_Z,
    NODE_MIN_X,
    NODE_MIN_Y,
    NODE_MIN_Z,
    NODE_RIGHT_OR_START,
    NODE_STRIDE,
    nodeIsLeaf,
    nodeLeft,
    nodeRight,
} from './bvh';
import type { TriangleMeshData } from './triangle-mesh-data';
import { createDoubles, precomputeTriangleAABBs, swapTriangles } from './triangle-mesh-data';

/** cost of traversing a BVH node */
const TRAVERSAL_COST = 1;

/** cost of intersecting a triangle */
const TRIANGLE_INTERSECT_COST = 1.25;

/** number of bins to use for SAH */
const BIN_COUNT = 32;

/** bvh split strategies */
export enum BvhSplitStrategy {
    /**
     * CENTER: Split at midpoint of center bounds.
     * - Fast: O(n) with simple min/max computation
     * - Good balance for most geometries
     */
    CENTER,

    /**
     * AVERAGE: Split at arithmetic mean of centers.
     * - Fast: O(n) iteration to compute mean
     * - Can create unbalanced splits on skewed distributions
     */
    AVERAGE,

    /**
     * SAH: Surface Area Heuristic with binning.
     * - Slow: O(n) with high constant factor (binning + cost evaluation)
     * - Best quality: optimal expected query cost
     * - Use for static meshes queried many times
     */
    SAH,
}

/** settings for BVH construction */
export type BvhBuildSettings = {
    /** split strategy to use */
    strategy: BvhSplitStrategy;

    /** maximum triangles per leaf node */
    maxLeafTris: number;
};

/** triangle mesh BVH stored as a flat number array */
export type TriangleMeshBVH = {
    /** packed node data */
    buffer: number[];
    /** for an unscaled mesh, the one leaf that holds every possible hit of a ray, or 0 for a full traversal */
    rayLeaf?: (x: number, z: number, endX: number, endZ: number) => number;
    /**
     * the same as rayLeaf, and used instead of it, with the ray's ends in one list `[x, z, endX, endZ]`: as arguments of a
     * call that v8 does not inline they are four heap allocations per ray. the list is reused, so it is only valid
     * during the call
     */
    segmentLeaf?: (segment: number[]) => number;
};

/** get triangle start index (leaf only) */
export function nodeTriStart(buffer: number[], offset: number): number {
    return buffer[offset + NODE_RIGHT_OR_START];
}

/** get triangle count (leaf only). Decodes from negative flag. */
export function nodeTriCount(buffer: number[], offset: number): number {
    return -(buffer[offset + NODE_AXIS_OR_COUNT] + 1);
}

/**
 * stride of the build data, which is the mesh's triangle aabbs.
 * layout per triangle: [minX, minY, minZ, maxX, maxY, maxZ], the triangle's exact aabb, so node
 * bounds built as unions of these contain their triangles exactly.
 */
const BUILD_DATA_STRIDE = 6;

/** offset to minX in build data; minY and minZ follow */
const BUILD_DATA_MIN_X = 0;

/** offset to minY in build data */
const BUILD_DATA_MIN_Y = 1;

/** offset to minZ in build data */
const BUILD_DATA_MIN_Z = 2;

/** offset to maxX in build data; maxY and maxZ follow */
const BUILD_DATA_MAX_X = 3;

/** offset to maxY in build data */
const BUILD_DATA_MAX_Y = 4;

/** offset to maxZ in build data */
const BUILD_DATA_MAX_Z = 5;

/** the triangle's aabb center along axis (0=x, 1=y, 2=z), from its build data at offset */
function buildDataCenter(buildData: number[], offset: number, axis: number): number {
    return (buildData[offset + BUILD_DATA_MIN_X + axis] + buildData[offset + BUILD_DATA_MAX_X + axis]) * 0.5;
}

type PreallocatedSahBin = {
    /** AABB bounds of triangles in this bin */
    bounds: Box3;
    /** Accumulated bounds from left */
    leftCacheBounds: Box3;
    /** Accumulated bounds from right (inclusive of this bin) */
    rightCacheBounds: Box3;
    /** Number of triangles in this bin */
    count: number;
    /** Split candidate position (center value) */
    candidate: number;
};

const _sahBins: PreallocatedSahBin[] = /* @__PURE__ */ new Array(BIN_COUNT)
    .fill(null)
    .map(() => ({
        bounds: box3.create(),
        leftCacheBounds: box3.create(),
        rightCacheBounds: box3.create(),
        count: 0,
        candidate: 0,
    }));

function resetSahBin(bin: PreallocatedSahBin): void {
    box3.empty(bin.bounds);
    box3.empty(bin.leftCacheBounds);
    box3.empty(bin.rightCacheBounds);
    bin.count = 0;
    bin.candidate = 0;
}

const _leftBounds = /* @__PURE__ */ box3.create();

/**
 * Swap precomputed build data entries when swapping triangles.
 * Must be called alongside swapTriangles to keep buildData in sync.
 */
function swapTriangleBuildData(buildData: number[], indexA: number, indexB: number): void {
    if (indexA === indexB) return;

    const offsetA = indexA * BUILD_DATA_STRIDE;
    const offsetB = indexB * BUILD_DATA_STRIDE;

    // Swap all 6 floats
    for (let i = 0; i < BUILD_DATA_STRIDE; i++) {
        const tmp = buildData[offsetA + i];
        buildData[offsetA + i] = buildData[offsetB + i];
        buildData[offsetB + i] = tmp;
    }
}

/** the nodes of the tree being built. their number is only known at the end, so they are collected here and copied out */
const _nodes: number[] = [0.5];

/** builds the bvh of a mesh. reorders the mesh's triangles and gives the mesh a new list of their aabbs in that order */
export function build(data: TriangleMeshData, settings: BvhBuildSettings): TriangleMeshBVH {
    if (data.triangleCount === 0) {
        return { buffer: [] };
    }

    data.triangleAABBs = createDoubles(data.triangleCount * BUILD_DATA_STRIDE);
    precomputeTriangleAABBs(data);

    const end = buildNode(data, 0, 0, data.triangleCount, settings);

    return { buffer: _nodes.slice(0, end) };
}

const _nodeBounds = /* @__PURE__ */ box3.create();

/**
 * Writes the node of a range of triangles at `nodeOffset` of _nodes, followed by its left subtree and then its right one.
 * Returns the offset after them.
 */
function buildNode(
    data: TriangleMeshData,
    nodeOffset: number,
    startIndex: number,
    endIndex: number,
    settings: BvhBuildSettings,
): number {
    const nodes = _nodes;
    const buildData = data.triangleAABBs;
    const count = endIndex - startIndex;

    // single-pass computation of both node bounds and center bounds. both are only read before the children are built
    const bounds = _nodeBounds;

    // initialize with first triangle
    let offset = startIndex * BUILD_DATA_STRIDE;
    bounds[0] = buildData[offset + BUILD_DATA_MIN_X];
    bounds[1] = buildData[offset + BUILD_DATA_MIN_Y];
    bounds[2] = buildData[offset + BUILD_DATA_MIN_Z];
    bounds[3] = buildData[offset + BUILD_DATA_MAX_X];
    bounds[4] = buildData[offset + BUILD_DATA_MAX_Y];
    bounds[5] = buildData[offset + BUILD_DATA_MAX_Z];

    // center bounds initialization
    for (let axis = 0; axis < 3; axis++) {
        const center = buildDataCenter(buildData, offset, axis);
        _centerMin[axis] = center;
        _centerMax[axis] = center;
    }

    // expand by remaining triangles (single pass for both bounds and centers)
    for (let i = startIndex + 1; i < endIndex; i++) {
        offset = i * BUILD_DATA_STRIDE;
        const minX = buildData[offset + BUILD_DATA_MIN_X];
        const minY = buildData[offset + BUILD_DATA_MIN_Y];
        const minZ = buildData[offset + BUILD_DATA_MIN_Z];
        const maxX = buildData[offset + BUILD_DATA_MAX_X];
        const maxY = buildData[offset + BUILD_DATA_MAX_Y];
        const maxZ = buildData[offset + BUILD_DATA_MAX_Z];

        // expand node bounds
        if (minX < bounds[0]) bounds[0] = minX;
        if (minY < bounds[1]) bounds[1] = minY;
        if (minZ < bounds[2]) bounds[2] = minZ;
        if (maxX > bounds[3]) bounds[3] = maxX;
        if (maxY > bounds[4]) bounds[4] = maxY;
        if (maxZ > bounds[5]) bounds[5] = maxZ;

        // expand center bounds
        const cx = (minX + maxX) * 0.5;
        const cy = (minY + maxY) * 0.5;
        const cz = (minZ + maxZ) * 0.5;
        if (cx < _centerMin[0]) _centerMin[0] = cx;
        if (cy < _centerMin[1]) _centerMin[1] = cy;
        if (cz < _centerMin[2]) _centerMin[2] = cz;
        if (cx > _centerMax[0]) _centerMax[0] = cx;
        if (cy > _centerMax[1]) _centerMax[1] = cy;
        if (cz > _centerMax[2]) _centerMax[2] = cz;
    }

    // a leaf until it is split; the numbers are written in order, so the list never has holes
    nodes[nodeOffset + NODE_MIN_X] = bounds[0];
    nodes[nodeOffset + NODE_MIN_Y] = bounds[1];
    nodes[nodeOffset + NODE_MIN_Z] = bounds[2];
    nodes[nodeOffset + NODE_MAX_X] = bounds[3];
    nodes[nodeOffset + NODE_MAX_Y] = bounds[4];
    nodes[nodeOffset + NODE_MAX_Z] = bounds[5];
    nodes[nodeOffset + NODE_RIGHT_OR_START] = startIndex;
    nodes[nodeOffset + NODE_AXIS_OR_COUNT] = -(count + 1); // negative encodes leaf + count

    const childOffset = nodeOffset + NODE_STRIDE;

    // base case: leaf node (use configurable threshold)
    if (count <= settings.maxLeafTris) {
        return childOffset;
    }

    // get optimal split (strategy picks its own axis and position)
    if (!getOptimalSplit(_split, buildData, startIndex, endIndex, bounds, _centerMin, _centerMax, settings.strategy)) {
        // can't split, stays a leaf
        return childOffset;
    }

    // partition triangles using the chosen axis and position
    const splitAxis = _split.axis;
    const mid = partitionTriangles(data, buildData, startIndex, endIndex, splitAxis, _split.pos);

    // handle degenerate split (all centers on same side)
    if (mid === startIndex || mid === endIndex) {
        // can't split further, stays a leaf
        return childOffset;
    }

    // left child immediately follows parent, right child follows entire left subtree
    const rightOffset = buildNode(data, childOffset, startIndex, mid, settings);
    nodes[nodeOffset + NODE_RIGHT_OR_START] = rightOffset;
    nodes[nodeOffset + NODE_AXIS_OR_COUNT] = splitAxis;
    return buildNode(data, rightOffset, mid, endIndex, settings);
}

const _split = { axis: 0, pos: 0.5 };

const _extent = /* @__PURE__ */ vec3.create();
const _centerSize = /* @__PURE__ */ vec3.create();
const _centerMin = /* @__PURE__ */ vec3.create();
const _centerMax = /* @__PURE__ */ vec3.create();

/**
 * Compute optimal split axis and position for given strategy.
 *
 * Each strategy computes its own axis:
 * - CENTER: longest center extent
 * - AVERAGE: longest node bounds extent
 * - SAH: evaluates all axes for cost
 *
 * @param out the split axis and position
 * @param buildData precomputed triangle bounds (exact min and max)
 * @param startIndex First triangle in range
 * @param endIndex One past last triangle
 * @param nodeBounds Node AABB bounds (precomputed)
 * @param centerMin Min of triangle AABB centers (precomputed)
 * @param centerMax Max of triangle AABB centers (precomputed)
 * @param strategy Split strategy constant
 * @returns false if there is no valid split
 */
function getOptimalSplit(
    out: { axis: number; pos: number },
    buildData: number[],
    startIndex: number,
    endIndex: number,
    nodeBounds: Box3,
    centerMin: Vec3,
    centerMax: Vec3,
    strategy: BvhSplitStrategy,
): boolean {
    let axis = -1;
    let pos = 0;

    if (strategy === BvhSplitStrategy.CENTER) {
        // CENTER: Use longest center extent
        vec3.subtract(_extent, centerMax, centerMin);

        // Prevent degenerate case where all centers are at same point
        const MIN_SIZE = 1e-5;

        if (_extent[0] < MIN_SIZE && _extent[1] < MIN_SIZE && _extent[2] < MIN_SIZE) {
            // All centers at same point, no valid split
            axis = -1;
        } else {
            axis = _extent[0] >= _extent[1] && _extent[0] >= _extent[2] ? 0 : _extent[1] >= _extent[2] ? 1 : 2;

            if (axis !== -1) {
                pos = (centerMin[axis] + centerMax[axis]) / 2;
            }
        }
    } else if (strategy === BvhSplitStrategy.AVERAGE) {
        // AVERAGE: Use longest node bounds extent (NOT center extent)
        // This matches three-mesh-bvh which uses nodeBoundingData for axis selection
        // Use precomputed node bounds rather than recomputing (O(1) vs O(n))
        _extent[0] = nodeBounds[3] - nodeBounds[0];
        _extent[1] = nodeBounds[4] - nodeBounds[1];
        _extent[2] = nodeBounds[5] - nodeBounds[2];
        axis = _extent[0] >= _extent[1] && _extent[0] >= _extent[2] ? 0 : _extent[1] >= _extent[2] ? 1 : 2;

        if (axis !== -1) {
            pos = getAverageCenter(buildData, startIndex, endIndex, axis);
        }
    } else if (strategy === BvhSplitStrategy.SAH) {
        // SAH: Surface Area Heuristic (inline implementation matching three-mesh-bvh)
        const count = endIndex - startIndex;

        // Compute center extent for each axis
        vec3.subtract(_centerSize, centerMax, centerMin);

        // Prevent division by zero
        const MIN_SIZE = 1e-5;
        if (_centerSize[0] < MIN_SIZE && _centerSize[1] < MIN_SIZE && _centerSize[2] < MIN_SIZE) {
            // All centers at same point, axis remains -1
        } else {
            // Compute root surface area for probability calculation
            const rootSurfaceArea = box3.surfaceArea(nodeBounds);
            let bestCost = TRIANGLE_INTERSECT_COST * count; // Cost of making this a leaf
            let bestAxis = -1;
            let bestPos = 0;

            // Try each axis
            for (let a = 0; a < 3; a++) {
                const axisLength = _centerSize[a];
                if (axisLength < MIN_SIZE) {
                    continue; // Skip degenerate axis
                }

                const axisLeft = centerMin[a];
                const binWidth = axisLength / BIN_COUNT;

                // Small mesh mode: use exact triangle positions as candidates
                if (count < BIN_COUNT / 4) {
                    // Use preallocated bins (reuse first 'count' bins)
                    for (let i = 0; i < count; i++) {
                        const triIdx = startIndex + i;
                        const offset = triIdx * BUILD_DATA_STRIDE;

                        const bin = _sahBins[i];
                        resetSahBin(bin);
                        bin.candidate = buildDataCenter(buildData, offset, a);

                        // initialize bounds with this triangle's aabb
                        bin.bounds[0] = buildData[offset + BUILD_DATA_MIN_X];
                        bin.bounds[1] = buildData[offset + BUILD_DATA_MIN_Y];
                        bin.bounds[2] = buildData[offset + BUILD_DATA_MIN_Z];
                        bin.bounds[3] = buildData[offset + BUILD_DATA_MAX_X];
                        bin.bounds[4] = buildData[offset + BUILD_DATA_MAX_Y];
                        bin.bounds[5] = buildData[offset + BUILD_DATA_MAX_Z];
                    }

                    // sort the first `count` bins by candidate position (stable insertion sort, in place).
                    // bins past `count` hold stale candidates from earlier axes and nodes and must not take part
                    for (let i = 1; i < count; i++) {
                        const moving = _sahBins[i];
                        let j = i;
                        while (j > 0 && _sahBins[j - 1].candidate > moving.candidate) {
                            _sahBins[j] = _sahBins[j - 1];
                            j--;
                        }
                        _sahBins[j] = moving;
                    }

                    // Remove duplicate candidates by tracking split count
                    // Instead of splice, we compact valid bins to the front
                    let splitCount = count;
                    let writeIdx = 1;
                    for (let readIdx = 1; readIdx < count; readIdx++) {
                        if (_sahBins[readIdx].candidate !== _sahBins[writeIdx - 1].candidate) {
                            if (writeIdx !== readIdx) {
                                // Swap bins to compact
                                const temp = _sahBins[writeIdx];
                                _sahBins[writeIdx] = _sahBins[readIdx];
                                _sahBins[readIdx] = temp;
                            }
                            writeIdx++;
                        } else {
                            splitCount--;
                        }
                    }

                    // For each triangle, determine left vs right for each split candidate
                    for (let i = startIndex; i < endIndex; i++) {
                        const offset = i * BUILD_DATA_STRIDE;

                        const minX = buildData[offset + BUILD_DATA_MIN_X];
                        const minY = buildData[offset + BUILD_DATA_MIN_Y];
                        const minZ = buildData[offset + BUILD_DATA_MIN_Z];
                        const maxX = buildData[offset + BUILD_DATA_MAX_X];
                        const maxY = buildData[offset + BUILD_DATA_MAX_Y];
                        const maxZ = buildData[offset + BUILD_DATA_MAX_Z];

                        const center = buildDataCenter(buildData, offset, a);

                        for (let bi = 0; bi < splitCount; bi++) {
                            const bin = _sahBins[bi];
                            if (center >= bin.candidate) {
                                // Right side - expand right cache bounds
                                if (minX < bin.rightCacheBounds[0]) bin.rightCacheBounds[0] = minX;
                                if (minY < bin.rightCacheBounds[1]) bin.rightCacheBounds[1] = minY;
                                if (minZ < bin.rightCacheBounds[2]) bin.rightCacheBounds[2] = minZ;
                                if (maxX > bin.rightCacheBounds[3]) bin.rightCacheBounds[3] = maxX;
                                if (maxY > bin.rightCacheBounds[4]) bin.rightCacheBounds[4] = maxY;
                                if (maxZ > bin.rightCacheBounds[5]) bin.rightCacheBounds[5] = maxZ;
                            } else {
                                // Left side - expand left cache bounds and increment count
                                if (minX < bin.leftCacheBounds[0]) bin.leftCacheBounds[0] = minX;
                                if (minY < bin.leftCacheBounds[1]) bin.leftCacheBounds[1] = minY;
                                if (minZ < bin.leftCacheBounds[2]) bin.leftCacheBounds[2] = minZ;
                                if (maxX > bin.leftCacheBounds[3]) bin.leftCacheBounds[3] = maxX;
                                if (maxY > bin.leftCacheBounds[4]) bin.leftCacheBounds[4] = maxY;
                                if (maxZ > bin.leftCacheBounds[5]) bin.leftCacheBounds[5] = maxZ;
                                bin.count++;
                            }
                        }
                    }

                    // Evaluate SAH cost for each split candidate
                    for (let bi = 0; bi < splitCount; bi++) {
                        const bin = _sahBins[bi];
                        const leftCount = bin.count;
                        const rightCount = count - leftCount;

                        // Calculate probabilities (only if counts are non-zero)
                        let leftProb = 0;
                        if (leftCount !== 0) {
                            leftProb = box3.surfaceArea(bin.leftCacheBounds) / rootSurfaceArea;
                        }

                        let rightProb = 0;
                        if (rightCount !== 0) {
                            rightProb = box3.surfaceArea(bin.rightCacheBounds) / rootSurfaceArea;
                        }

                        const cost = TRAVERSAL_COST + TRIANGLE_INTERSECT_COST * (leftProb * leftCount + rightProb * rightCount);

                        if (cost < bestCost) {
                            bestCost = cost;
                            bestAxis = a;
                            bestPos = bin.candidate;
                        }
                    }
                } else {
                    // Large mesh mode: use preallocated fixed 32 bins
                    // Reset and initialize bins for this axis
                    for (let b = 0; b < BIN_COUNT; b++) {
                        const bin = _sahBins[b];
                        resetSahBin(bin);
                        bin.candidate = axisLeft + binWidth * (b + 1);
                    }

                    // Bin all triangles
                    for (let i = startIndex; i < endIndex; i++) {
                        const offset = i * BUILD_DATA_STRIDE;

                        const minX = buildData[offset + BUILD_DATA_MIN_X];
                        const minY = buildData[offset + BUILD_DATA_MIN_Y];
                        const minZ = buildData[offset + BUILD_DATA_MIN_Z];
                        const maxX = buildData[offset + BUILD_DATA_MAX_X];
                        const maxY = buildData[offset + BUILD_DATA_MAX_Y];
                        const maxZ = buildData[offset + BUILD_DATA_MAX_Z];

                        const center = buildDataCenter(buildData, offset, a);

                        // Determine bin index (relativePos >= 0 always since center >= axisLeft)
                        const relativePos = center - axisLeft;
                        let binIndex = Math.floor(relativePos / binWidth);
                        if (binIndex >= BIN_COUNT) binIndex = BIN_COUNT - 1;

                        const bin = _sahBins[binIndex];
                        bin.count++;

                        // Expand bin bounds to include this triangle's AABB
                        if (minX < bin.bounds[0]) bin.bounds[0] = minX;
                        if (minY < bin.bounds[1]) bin.bounds[1] = minY;
                        if (minZ < bin.bounds[2]) bin.bounds[2] = minZ;
                        if (maxX > bin.bounds[3]) bin.bounds[3] = maxX;
                        if (maxY > bin.bounds[4]) bin.bounds[4] = maxY;
                        if (maxZ > bin.bounds[5]) bin.bounds[5] = maxZ;
                    }

                    // Cache right bounds from right-to-left
                    const lastBin = _sahBins[BIN_COUNT - 1];
                    box3.copy(lastBin.rightCacheBounds, lastBin.bounds);

                    for (let b = BIN_COUNT - 2; b >= 0; b--) {
                        const bin = _sahBins[b];
                        const nextBin = _sahBins[b + 1];
                        box3.union(bin.rightCacheBounds, bin.bounds, nextBin.rightCacheBounds);
                    }

                    // Accumulate left bounds and evaluate cost
                    box3.empty(_leftBounds);

                    let leftCount = 0;
                    for (let b = 0; b < BIN_COUNT - 1; b++) {
                        const bin = _sahBins[b];
                        const binCount = bin.count;

                        // Union current bin into left bounds (if not empty)
                        if (binCount !== 0) {
                            if (leftCount === 0) {
                                box3.copy(_leftBounds, bin.bounds);
                            } else {
                                box3.union(_leftBounds, _leftBounds, bin.bounds);
                            }
                        }

                        leftCount += binCount;

                        // Evaluate cost at this split position
                        const nextBin = _sahBins[b + 1];
                        const rightCount = count - leftCount;

                        // Calculate probabilities (only if counts are non-zero)
                        let leftProb = 0;
                        if (leftCount !== 0) {
                            leftProb = box3.surfaceArea(_leftBounds) / rootSurfaceArea;
                        }

                        let rightProb = 0;
                        if (rightCount !== 0) {
                            rightProb = box3.surfaceArea(nextBin.rightCacheBounds) / rootSurfaceArea;
                        }

                        const cost = TRAVERSAL_COST + TRIANGLE_INTERSECT_COST * (leftProb * leftCount + rightProb * rightCount);

                        if (cost < bestCost) {
                            bestCost = cost;
                            bestAxis = a;
                            bestPos = bin.candidate;
                        }
                    }
                }
            }

            if (bestAxis !== -1) {
                axis = bestAxis;
                pos = bestPos;
            }
        }
    } else {
        // Invalid strategy - throw error
        throw new Error(`Invalid BVH split strategy: ${strategy}`);
    }

    // no valid axis found
    if (axis === -1) {
        return false;
    }

    out.axis = axis;
    out.pos = pos;
    return true;
}

/**
 * Compute average AABB center position along axis.
 * Used by AVERAGE strategy.
 *
 * Note: This is MEAN, not MEDIAN.
 *
 * @param buildData precomputed triangle bounds (exact min and max)
 * @param startIndex First triangle in range
 * @param endIndex One past last triangle
 * @param axis Axis to average (0=x, 1=y, 2=z)
 * @returns Average center position
 */
function getAverageCenter(buildData: number[], startIndex: number, endIndex: number, axis: number): number {
    let sum = 0;
    const count = endIndex - startIndex;

    for (let i = startIndex; i < endIndex; i++) {
        sum += buildDataCenter(buildData, i * BUILD_DATA_STRIDE, axis);
    }

    return sum / count;
}

/**
 * Partition triangles in-place using Hoare partition scheme.
 * Elements with center < splitPos go left, >= splitPos go right.
 *
 * Used by CENTER and AVERAGE strategies.
 *
 * IMPORTANT: Reorders the triangle buffer in-place. Triangles will be spatially sorted
 * after BVH construction, allowing leaf nodes to store contiguous ranges.
 *
 * @param data triangle mesh data (triangle buffer modified in-place)
 * @param buildData precomputed build data (exact min and max)
 * @param startIndex First triangle index
 * @param endIndex One past last triangle index
 * @param axis Axis to partition on (0=x, 1=y, 2=z)
 * @param splitPos Split position
 * @returns Index of first triangle in right partition
 */
function partitionTriangles(
    data: TriangleMeshData,
    buildData: number[],
    startIndex: number,
    endIndex: number,
    axis: number,
    splitPos: number,
): number {
    let left = startIndex;
    let right = endIndex - 1;

    while (left <= right) {
        const leftCenter = buildDataCenter(buildData, left * BUILD_DATA_STRIDE, axis);
        if (leftCenter < splitPos) {
            left++;
        } else {
            const rightCenter = buildDataCenter(buildData, right * BUILD_DATA_STRIDE, axis);
            if (rightCenter >= splitPos) {
                right--;
            } else {
                // Swap triangles in buffer and buildData
                swapTriangles(data, left, right);
                swapTriangleBuildData(buildData, left, right);
                left++;
                right--;
            }
        }
    }

    return left;
}

export type TriangleMeshBvhStats = {
    nodeCount: number;
    leafCount: number;
    minDepth: number;
    maxDepth: number;
    avgDepth: number;
};

/** compute depth statistics of the BVH tree, useful for performance analysis */
export function stats(bvh: TriangleMeshBVH): TriangleMeshBvhStats {
    if (bvh.buffer.length === 0) {
        return {
            nodeCount: 0,
            leafCount: 0,
            minDepth: 0,
            maxDepth: 0,
            avgDepth: 0,
        };
    }

    const buffer = bvh.buffer;
    let leafCount = 0;
    let depthSum = 0;
    let minDepth = Infinity;
    let maxDepth = 0;
    let nodeCount = 0;

    const stack: [number, number][] = [[0, 0]]; // [offset, depth]

    while (stack.length > 0) {
        const [offset, depth] = stack.pop()!;
        nodeCount++;

        if (nodeIsLeaf(buffer, offset)) {
            leafCount++;
            minDepth = Math.min(minDepth, depth);
            maxDepth = Math.max(maxDepth, depth);
            depthSum += depth;
        } else {
            stack.push([nodeRight(buffer, offset), depth + 1]);
            stack.push([nodeLeft(offset), depth + 1]);
        }
    }

    return {
        nodeCount,
        leafCount,
        minDepth,
        maxDepth,
        avgDepth: leafCount > 0 ? depthSum / leafCount : 0,
    };
}
