import { quat, type Vec3, vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { beforeEach, describe, expect, test } from 'vitest';
import {
    addBroadphaseLayer,
    addObjectLayer,
    box,
    broadphase,
    type CastShapeHit,
    capsule,
    castRay,
    castShape,
    convexHull,
    createAllCastRayCollector,
    createAllCastShapeCollector,
    createDefaultCastRaySettings,
    createDefaultCastShapeSettings,
    createWorld,
    createWorldSettings,
    enableCollision,
    type Filter,
    filter,
    kcc,
    MotionType,
    type RigidBody,
    rigidBody,
    type Shape,
    sphere,
    triangleMesh,
    type World,
} from '../src';
import { createTestWorld } from './helpers';

const ROW = [3, 6, 9, 12];

/** the casts that start inside a callback of another: away from the row of boxes, so they find nothing */
const INNER = {
    'broadphase.castAABB': (world: World, all: Filter) => {
        broadphase.castAABB(world, [0, 50, 0, 1, 51, 1], [0, 5, 0], all, { shouldExit: false, visit() {} });
    },
    'broadphase.castRay': (world: World, all: Filter) => {
        broadphase.castRay(world, [0, 50, 0], [0, 1, 0], 5, all, { shouldExit: false, visit() {} });
    },
    castShape: (world: World, all: Filter) => {
        const collector = createAllCastShapeCollector();
        const settings = createDefaultCastShapeSettings();
        castShape(
            world,
            collector,
            settings,
            sphere.create({ radius: 0.2 }),
            [0, 50, 0],
            [0, 0, 0, 1],
            [1, 1, 1],
            [0, 5, 0],
            all,
        );
    },
    castRay: (world: World, all: Filter) => {
        castRay(world, createAllCastRayCollector(), createDefaultCastRaySettings(), [0, 50, 0], [0, 1, 0], 5, all);
    },
};

describe('casts started by a callback of a cast', () => {
    let world: World;
    let outerFilter: Filter;
    let innerFilter: Filter;
    let xOf: Map<number, number>;

    beforeEach(() => {
        const settings = createWorldSettings();
        const objectLayer = addObjectLayer(settings, addBroadphaseLayer(settings));
        enableCollision(settings, objectLayer, objectLayer);
        world = createWorld(settings);
        outerFilter = filter.create(world.settings.layers);
        innerFilter = filter.create(world.settings.layers);
        xOf = new Map();
        for (const x of ROW) {
            const shape = box.create({ halfExtents: [0.5, 0.5, 0.5] });
            const body = rigidBody.create(world, { shape, objectLayer, motionType: MotionType.STATIC, position: [x, 0, 0] });
            xOf.set(body.id, x);
        }
    });

    /** each outer cast runs along the row, calls `callback` for every hit and gives the boxes it found */
    const outer = {
        'broadphase.castAABB': (callback: () => void) => {
            const found: number[] = [];
            const bounds: Box3 = [-0.1, -0.1, -0.1, 0.1, 0.1, 0.1];
            broadphase.castAABB(world, bounds, [20, 0, 0], outerFilter, {
                shouldExit: false,
                visit(body: RigidBody) {
                    found.push(body.position[0]);
                    callback();
                },
            });
            return found;
        },
        'broadphase.castRay': (callback: () => void) => {
            const found: number[] = [];
            broadphase.castRay(world, [0, 0, 0], [1, 0, 0], 20, outerFilter, {
                shouldExit: false,
                visit(body: RigidBody) {
                    found.push(body.position[0]);
                    callback();
                },
            });
            return found;
        },
        castShape: (callback: () => void) => {
            const collector = createAllCastShapeCollector();
            const addHit = collector.addHit.bind(collector);
            collector.addHit = (hit) => {
                addHit(hit);
                callback();
            };
            const displacement: Vec3 = [20, 0, 0];
            const shape = sphere.create({ radius: 0.2 });
            const settings = createDefaultCastShapeSettings();
            castShape(world, collector, settings, shape, [0, 0, 0], [0, 0, 0, 1], [1, 1, 1], displacement, outerFilter);
            return collector.hits.map((hit) => xOf.get(hit.bodyIdB));
        },
        castRay: (callback: () => void) => {
            const collector = createAllCastRayCollector();
            const addHit = collector.addHit.bind(collector);
            collector.addHit = (hit) => {
                addHit(hit);
                callback();
            };
            castRay(world, collector, createDefaultCastRaySettings(), [0, 0, 0], [1, 0, 0], 20, outerFilter);
            return collector.hits.map((hit) => xOf.get(hit.bodyIdB));
        },
    };

    for (const outerName of Object.keys(outer) as (keyof typeof outer)[]) {
        for (const innerName of Object.keys(INNER) as (keyof typeof INNER)[]) {
            // a cast that lost its state may go round for ever
            const inner = () => {
                if (++calls > 100) throw new Error('the outer cast does not end');
                INNER[innerName](world, innerFilter);
            };
            let calls = 0;

            test(`${innerName} in a hit of ${outerName}`, () => {
                calls = 0;
                expect(outer[outerName](inner).sort((a, b) => a! - b!)).toEqual(ROW);
            });

            test(`${innerName} in the body filter of ${outerName}`, () => {
                calls = 0;
                outerFilter.bodyFilter = () => {
                    inner();
                    return true;
                };
                expect(outer[outerName](() => {}).sort((a, b) => a! - b!)).toEqual(ROW);
            });
        }

        test(`${outerName} after a callback of one threw`, () => {
            expect(() =>
                outer[outerName](() => {
                    throw new Error('from the callback');
                }),
            ).toThrow('from the callback');
            expect(outer[outerName](() => {}).sort((a, b) => a! - b!)).toEqual(ROW);
        });
    }

    test('a single body is found when the body filter casts', () => {
        for (const [id, x] of xOf) if (x !== 3) rigidBody.remove(world, rigidBody.get(world, id)!);
        outerFilter.bodyFilter = () => {
            INNER['broadphase.castAABB'](world, innerFilter);
            return true;
        };
        expect(outer.castShape(() => {})).toEqual([3]);
    });
});

describe('shape casts through a mesh started by a hit of another', () => {
    /** a row of roof tiles along x, few enough in a leaf that the cast walks down the tree between hits */
    const tiles = (count: number, slope: number) => {
        const positions: number[] = [];
        const indices: number[] = [];
        for (let i = 0; i < count; i++) {
            const x = i - count / 2;
            positions.push(x, i % 3, -1, x, i % 3, 1, x + 0.7, (i % 3) + slope, 0);
            indices.push(i * 3, i * 3 + 1, i * 3 + 2);
        }
        return triangleMesh.create({ positions, indices, bvhMaxLeafTris: 2 });
    };

    const shapes: Record<string, Shape> = {
        capsule: capsule.create({ radius: 1, halfHeightOfCylinder: 0.4 }),
        box: box.create({ halfExtents: [2, 0.4, 0.2] }),
        hull: convexHull.create({ positions: [-1, -0.3, -1, 1, -0.3, -1, 1, -0.3, 1, -1, -0.3, 1, 0, 0.6, 0.1] }),
        sphere: sphere.create({ radius: 1.5 }),
        mesh: tiles(9, 0.3),
    };

    let world: World;
    let all: Filter;

    beforeEach(() => {
        const settings = createWorldSettings();
        const objectLayer = addObjectLayer(settings, addBroadphaseLayer(settings));
        const lowerLayer = addObjectLayer(settings, addBroadphaseLayer(settings));
        enableCollision(settings, objectLayer, objectLayer);
        world = createWorld(settings);
        all = filter.create(world.settings.layers);
        const still = { objectLayer, motionType: MotionType.STATIC };
        rigidBody.create(world, { shape: tiles(12, 0.4), ...still });
        rigidBody.create(world, { shape: tiles(20, -0.6), ...still, position: [100, 1, 0], quaternion: [0, 0.6, 0, 0.8] });
        // for the mesh, which meets no other mesh. they stand apart
        for (const x of [497, 500, 503, 598, 602]) {
            rigidBody.create(world, { shape: box.create({ halfExtents: [1, 0.5, 1] }), ...still, position: [x, -5, 0] });
        }
        // for a cast at x = 0 to go on with in the tree of another broadphase layer
        rigidBody.create(world, { shape: tiles(12, 0.4), ...still, objectLayer: lowerLayer, position: [0, -3, 0] });
        const lowerBox = box.create({ halfExtents: [4, 0.5, 1] });
        rigidBody.create(world, { shape: lowerBox, ...still, objectLayer: lowerLayer, position: [500, -6, 0] });
    });

    /** casts a shape down at one of the two meshes, at x = 0 and at x = 100 */
    function cast(shape: Shape, x: number, onHit: () => void): CastShapeHit[] {
        const collector = createAllCastShapeCollector();
        const addHit = collector.addHit.bind(collector);
        collector.addHit = (hit) => {
            // first, as the hit too has to stay as it is
            onHit();
            addHit(hit);
            if (collector.hits.length > 200) throw new Error('the cast does not end');
        };
        const settings = createDefaultCastShapeSettings();
        settings.collideWithBackfacesTriangles = true;
        settings.collectFaces = true;
        const lengthwise = x > 50 ? -0.8 : 0.5;
        const start: Vec3 = [shape === shapes.mesh ? x + 500 : x, 6, 0.1];
        castShape(world, collector, settings, shape, start, [0, 0, 0, 1], [1, 1, 1], [lengthwise, -12, 0.2], all);
        // a face may have more vertices than count
        for (const { faceA, faceB } of collector.hits) for (const f of [faceA, faceB]) f.vertices.length = f.numVertices * 3;
        return collector.hits;
    }

    for (const [outerName, outer] of Object.entries(shapes)) {
        for (const [innerName, inner] of Object.entries(shapes)) {
            test(`${innerName} in a hit of ${outerName}`, () => {
                const expected = cast(outer, 0, () => {});
                const expectedInner = cast(inner, 100, () => {});
                expect(expected.length).toBeGreaterThan(1);
                expect(expectedInner.length).toBeGreaterThan(1);

                let inners = 0;
                const hits = cast(outer, 0, () => {
                    // the first ones start a third cast as well
                    const third = inners++ < 2 ? () => cast(outer, 101, () => {}) : () => {};
                    expect(cast(inner, 100, third)).toEqual(expectedInner);
                });

                expect(hits).toEqual(expected);
                expect(inners).toBe(expected.length);
            });
        }

        test(`${outerName} after a callback of one threw`, () => {
            const expected = cast(outer, 0, () => {});
            expect(() =>
                cast(outer, 0, () => {
                    throw new Error('from the callback');
                }),
            ).toThrow('from the callback');
            expect(cast(outer, 0, () => {})).toEqual(expected);
        });
    }
});

test('a shape cast in a listener leaves the sweep of the character alone', () => {
    /** the positions of a character on overlapping slabs */
    const run = (castInListener: boolean) => {
        const { world, layers } = createTestWorld();
        const slab = (x: number, top: number) =>
            rigidBody.create(world, {
                shape: box.create({ halfExtents: vec3.fromValues(0.6, 0.05, 2) }),
                position: vec3.fromValues(x, top - 0.05, 0),
                motionType: MotionType.STATIC,
                objectLayer: layers.OBJECT_LAYER_NOT_MOVING,
            });
        // steps down, each with a slab a little below it: a character that sticks to the floor sweeps through both
        for (let i = 0; i < 12; i++) {
            slab(i * 0.5, -i * 0.15);
            slab(i * 0.5, -i * 0.15 - 0.07);
        }
        slab(100, 0);
        const character = kcc.create(
            { shape: capsule.create({ radius: 0.3, halfHeightOfCylinder: 0.5 }), shapeOffset: vec3.fromValues(0, 0.8, 0) },
            vec3.fromValues(0, 0.3, 0),
            quat.create(),
        );
        const everything = filter.create(world.settings.layers);
        const probe = sphere.create({ radius: 0.1 });
        const collector = createAllCastShapeCollector();
        const listener: kcc.CharacterListener = {
            onContactValidate: () => {
                if (castInListener) {
                    collector.reset();
                    const from = vec3.fromValues(100, 0.95, 0);
                    const down = vec3.fromValues(0, -0.9, 0);
                    const settings = createDefaultCastShapeSettings();
                    castShape(world, collector, settings, probe, from, quat.create(), [1, 1, 1], down, everything);
                    expect(collector.hits.length).toBe(1);
                }
                return true;
            },
        };
        const updateSettings = kcc.createDefaultUpdateSettings();
        const positions: number[][] = [];
        for (let i = 0; i < 120; i++) {
            vec3.set(character.linearVelocity, 2.5, -1, 0);
            kcc.update(world, character, 1 / 60, [0, -9.81, 0], updateSettings, listener, filter.create(world.settings.layers));
            positions.push([...character.position]);
        }
        return positions;
    };

    expect(run(true)).toEqual(run(false));
});
