import { afterEach, describe, expect, test, vi } from 'vitest';
import type * as Crashcat from '../src';

const flags = globalThis as { __CRASHCAT_SHAPE_CASTS__?: boolean; __CRASHCAT_SPHERE_HANDLERS__?: boolean };

/** the library as an app gets it whose bundler replaced the flags, everything registered */
async function load(set: typeof flags): Promise<typeof Crashcat> {
    vi.resetModules();
    Object.assign(flags, set);
    const crashcat = await import('../src');
    crashcat.registerAll();
    return crashcat;
}

afterEach(() => {
    delete flags.__CRASHCAT_SHAPE_CASTS__;
    delete flags.__CRASHCAT_SPHERE_HANDLERS__;
});

function createWorld(crashcat: typeof Crashcat) {
    const settings = crashcat.createWorldSettings();
    const layer = crashcat.addObjectLayer(settings, crashcat.addBroadphaseLayer(settings));
    crashcat.enableCollision(settings, layer, layer);
    return { world: crashcat.createWorld(settings), layer };
}

// each test loads the library twice, which takes a while on a busy machine
describe('build flags', { timeout: 60_000 }, () => {
    /** the x a fast body reaches in a step towards a thin wall at 0.5 */
    async function flyAtWall(set: typeof flags) {
        const crashcat = await load(set);
        const { box, MotionQuality, MotionType, rigidBody } = crashcat;
        const { world, layer } = createWorld(crashcat);
        world.settings.gravity = [0, 0, 0];
        rigidBody.create(world, {
            shape: box.create({ halfExtents: [0.01, 5, 5] }),
            objectLayer: layer,
            motionType: MotionType.STATIC,
            position: [0.5, 0, 0],
        });
        const body = rigidBody.create(world, {
            shape: box.create({ halfExtents: [0.1, 0.1, 0.1] }),
            objectLayer: layer,
            motionType: MotionType.DYNAMIC,
            motionQuality: MotionQuality.LINEAR_CAST,
            linearDamping: 0,
        });
        rigidBody.setLinearVelocity(world, body, [60, 0, 0]);
        crashcat.updateWorld(world, undefined, 1 / 60);
        return { x: body.position[0], casts: crashcat.collisionDispatch.castFns.size };
    }

    test('without shape casts none is registered and a linear cast body moves the whole step like a discrete one', async () => {
        const on = await flyAtWall({});
        expect(on.casts).toBeGreaterThan(0);
        expect(on.x).toBeLessThan(0.45);

        const off = await flyAtWall({ __CRASHCAT_SHAPE_CASTS__: false });
        expect(off.casts).toBe(0);
        expect(off.x).toBeCloseTo(1, 5);
    });

    /** the heights at which spheres come to rest on a box and on a triangle mesh */
    async function restHeights(set: typeof flags) {
        const crashcat = await load(set);
        const { box, MotionType, rigidBody, ShapeType, sphere, triangleMesh } = crashcat;
        const { world, layer } = createWorld(crashcat);
        const ground = { objectLayer: layer, motionType: MotionType.STATIC } as const;
        rigidBody.create(world, { ...ground, shape: box.create({ halfExtents: [4, 1, 4] }), position: [0, -1, 0] });
        const plate = triangleMesh.create({ positions: [-4, 0, -4, -4, 0, 4, 4, 0, 4, 4, 0, -4], indices: [0, 1, 2, 0, 2, 3] });
        rigidBody.create(world, { ...ground, shape: plate, position: [20, 0, 0] });
        const spheres = [0.3, 20.3].map((x) =>
            rigidBody.create(world, {
                shape: sphere.create({ radius: 0.5 }),
                objectLayer: layer,
                motionType: MotionType.DYNAMIC,
                position: [x, 0.8, 0.2],
            }),
        );
        for (let i = 0; i < 120; i++) crashcat.updateWorld(world, undefined, 1 / 60);
        const boxHandler = crashcat.collisionDispatch.collideFns.get(ShapeType.SPHERE)!.get(ShapeType.BOX);
        return { heights: spheres.map((body) => body.position[1]), own: boxHandler !== crashcat.collideConvexVsConvex };
    }

    test('without the sphere handlers spheres rest on a box and on a mesh at the same height', async () => {
        const on = await restHeights({});
        const off = await restHeights({ __CRASHCAT_SPHERE_HANDLERS__: false });
        expect(on.own).toBe(true);
        expect(off.own).toBe(false);
        for (let i = 0; i < 2; i++) {
            expect(on.heights[i]).toBeGreaterThan(0.47);
            expect(off.heights[i]).toBeCloseTo(on.heights[i], 3);
        }
    });
});
