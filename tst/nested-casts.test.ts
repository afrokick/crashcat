import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { beforeEach, describe, expect, test } from 'vitest';
import {
    addBroadphaseLayer,
    addObjectLayer,
    box,
    broadphase,
    castRay,
    castShape,
    createAllCastRayCollector,
    createAllCastShapeCollector,
    createDefaultCastRaySettings,
    createDefaultCastShapeSettings,
    createWorld,
    createWorldSettings,
    enableCollision,
    type Filter,
    filter,
    MotionType,
    type RigidBody,
    rigidBody,
    sphere,
    type World,
} from '../src';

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
