import { quat, type Vec3 } from 'math';
import { describe, expect, test } from 'vitest';
import {
    bvh,
    castRayVsShape,
    createAllCastRayCollector,
    createDefaultCastRaySettings,
    EMPTY_SUB_SHAPE_ID,
    type TriangleMeshShape,
    triangleMesh,
    triangleMeshBvh,
} from '../../src';

const SIDE = 8;

/** a bumpy height field of SIDE x SIDE cells one unit wide */
function heightField(): TriangleMeshShape {
    const positions: number[] = [];
    const indices: number[] = [];
    for (let z = 0; z <= SIDE; z++) {
        for (let x = 0; x <= SIDE; x++) positions.push(x, Math.sin(x * 1.7) * Math.cos(z * 1.3), z);
    }
    for (let z = 0; z < SIDE; z++) {
        for (let x = 0; x < SIDE; x++) {
            const a = z * (SIDE + 1) + x;
            const b = a + SIDE + 1;
            indices.push(a, b, a + 1, a + 1, b, b + 1);
        }
    }
    return triangleMesh.create({ positions, indices });
}

/** the leaf that holds both triangles of the cell the segment stays in, 0 if they are in two leaves or it leaves the cell */
function leafOfCell(shape: TriangleMeshShape, x: number, z: number, endX: number, endZ: number): number {
    const column = Math.floor(x);
    const row = Math.floor(z);
    if (Math.floor(endX) !== column || Math.floor(endZ) !== row) return 0;
    const { buffer } = shape.bvh;
    for (let node = 0; node < buffer.length; node += bvh.NODE_STRIDE) {
        if (!bvh.nodeIsLeaf(buffer, node)) continue;
        let held = 0;
        const start = triangleMeshBvh.nodeTriStart(buffer, node);
        for (let i = start; i < start + triangleMeshBvh.nodeTriCount(buffer, node); i++) {
            const corners = [0, 1, 2].map((k) => shape.data.triangleBuffer[i * 8 + k]);
            const cellX = Math.min(...corners.map((c) => c % (SIDE + 1)));
            const cellZ = Math.min(...corners.map((c) => Math.floor(c / (SIDE + 1))));
            if (cellX === column && cellZ === row) held++;
        }
        if (held === 2) return node;
    }
    return 0;
}

function hits(shape: TriangleMeshShape, origin: Vec3, direction: Vec3) {
    const collector = createAllCastRayCollector();
    const [qx, qy, qz, qw] = quat.create();
    // biome-ignore format: pretty
    castRayVsShape(
        collector, createDefaultCastRaySettings(), ...origin, ...direction, 6,
        shape, EMPTY_SUB_SHAPE_ID, 0, 0, 0, 0, qx, qy, qz, qw, 1, 1, 1,
    );
    return collector.hits.map((hit) => [hit.fraction, hit.subShapeId, hit.status]);
}

describe('the leaf a mesh names for a ray', () => {
    const plain = heightField();
    const rays: [Vec3, Vec3][] = [];
    for (let i = 0; i < 400; i++) {
        const lean = i % 3 === 0 ? 0 : 0.05;
        rays.push([
            [(i * 0.6180339887) % SIDE, 3, (i * 0.7548776662) % SIDE],
            [lean, -Math.sqrt(1 - 2 * lean * lean), -lean],
        ]);
    }

    for (const form of ['rayLeaf', 'segmentLeaf'] as const) {
        test(`${form} gives the hits of a full walk`, () => {
            const named = heightField();
            let leaves = 0;
            const count = (node: number) => {
                if (node !== 0) leaves++;
                return node;
            };
            if (form === 'rayLeaf') named.bvh.rayLeaf = (x, z, endX, endZ) => count(leafOfCell(named, x, z, endX, endZ));
            else named.bvh.segmentLeaf = (s) => count(leafOfCell(named, s[0], s[1], s[2], s[3]));

            for (const [origin, direction] of rays) {
                expect(hits(named, origin, direction)).toEqual(hits(plain, origin, direction));
            }
            expect(leaves).toBeGreaterThan(50);
        });
    }

    test('segmentLeaf is used instead of rayLeaf when a mesh has both', () => {
        const named = heightField();
        const segments: number[][] = [];
        named.bvh.rayLeaf = () => {
            throw new Error('not to be called');
        };
        named.bvh.segmentLeaf = (segment) => {
            segments.push([...segment]);
            return 0;
        };
        hits(named, [1.5, 3, 2.25], [0.6, -0.8, 0]);
        expect(segments).toHaveLength(1);
        [1.5, 2.25, 1.5 + 0.6 * 6, 2.25].forEach((value, i) => {
            expect(segments[0][i]).toBeCloseTo(value, 12);
        });
    });
});
