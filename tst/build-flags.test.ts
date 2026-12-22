import { afterEach, describe, expect, test, vi } from 'vitest';
import type * as Crashcat from '../src';

const flags = globalThis as { __CRASHCAT_SHAPE_CASTS__?: boolean; __CRASHCAT_SPHERE_HANDLERS__?: boolean };

/** the library as an app gets it whose bundler replaced the flags, everything registered */
async function load(set: typeof flags): Promise<typeof Crashcat> {
    vi.resetModules();
    delete flags.__CRASHCAT_SHAPE_CASTS__;
    delete flags.__CRASHCAT_SPHERE_HANDLERS__;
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

// each test loads the library twice: under a second alone, about ten on a machine with a hundred processes waiting
describe('build flags', { timeout: 30_000 }, () => {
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

    /** what the library says on the console while an app does everything that needs a shape cast, two times over */
    async function warningsOf(set: typeof flags) {
        const crashcat = await load(set);
        const { box, capsule, kcc, MotionQuality, MotionType, rigidBody, ShapeType, sphere } = crashcat;
        const { world, layer } = createWorld(crashcat);
        const warn = vi.spyOn(console, 'warn').mockImplementation(() => {});
        const said = () => warn.mock.calls.splice(0).map(([message]) => String(message));
        const step = () => crashcat.updateWorld(world, undefined, 1 / 60);
        const dynamic = { objectLayer: layer, motionType: MotionType.DYNAMIC } as const;
        const ball = sphere.create({ radius: 0.5 });

        // a discrete body, and one that asks for casts but would not get any with them on either: it does not move
        rigidBody.create(world, { ...dynamic, shape: ball, position: [0, 20, 0] });
        const floor = rigidBody.create(world, {
            shape: box.create({ halfExtents: [5, 1, 5] }),
            objectLayer: layer,
            motionType: MotionType.STATIC,
            motionQuality: MotionQuality.LINEAR_CAST,
        });
        step();
        const unused = said();

        const body = rigidBody.create(world, { ...dynamic, shape: ball, position: [10, 20, 0] });
        body.motionProperties.motionQuality = MotionQuality.LINEAR_CAST;
        for (let i = 0; i < 2; i++) step();
        const linearCast = said();

        const collector = crashcat.createClosestCastShapeCollector();
        const settings = crashcat.createDefaultCastShapeSettings();
        const filter = crashcat.filter.forWorld(world);
        const down = [0, -5, 0] as [number, number, number];
        for (let i = 0; i < 2; i++)
            crashcat.castShape(world, collector, settings, ball, [0, 4, 0], [0, 0, 0, 1], [1, 1, 1], down, filter);
        const castShape = said();

        const id = crashcat.EMPTY_SUB_SHAPE_ID;
        // biome-ignore format: one shape per line
        for (let i = 0; i < 2; i++)
            crashcat.castShapeVsShape(collector, settings,
                ball, id, 0, 0, 4, 0, 0, 0, 0, 1, 1, 1, 1, 0, -5, 0,
                floor.shape, id, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1);
        const castShapeVsShape = said();

        const ownHandler = vi.fn();
        for (let i = 0; i < 2; i++) crashcat.setCastShapeFn(ShapeType.SPHERE, ShapeType.BOX, ownHandler);
        const setCastShapeFn = said();
        crashcat.castShape(world, collector, settings, ball, [0, 4, 0], [0, 0, 0, 1], [1, 1, 1], down, filter);

        const character = kcc.create(
            { shape: capsule.create({ halfHeightOfCylinder: 0.5, radius: 0.3 }) },
            [2, 2, 0],
            [0, 0, 0, 1],
        );
        character.linearVelocity[0] = 1;
        kcc.update(world, character, 1 / 60, [0, -10, 0], kcc.createDefaultUpdateSettings(), undefined, filter);
        const again = said();

        warn.mockRestore();
        return { unused, linearCast, castShape, castShapeVsShape, setCastShapeFn, again, ownCalls: ownHandler.mock.calls.length };
    }

    test('without shape casts whatever needs one says so once, and nothing else does', async () => {
        const off = await warningsOf({ __CRASHCAT_SHAPE_CASTS__: false });
        // registering the shapes of the library, a step, and bodies that never cast
        expect(off.unused).toEqual([]);
        expect(off.linearCast).toEqual([expect.stringContaining('LINEAR_CAST')]);
        expect(off.castShape).toEqual([expect.stringContaining('castShape finds nothing')]);
        expect(off.castShapeVsShape).toEqual([expect.stringContaining('castShapeVsShape finds nothing')]);
        expect(off.setCastShapeFn).toEqual([expect.stringContaining('setCastShapeFn')]);
        expect(off.again).toEqual([]);
        expect(off.ownCalls).toBe(0);

        const { ownCalls, ...on } = await warningsOf({});
        expect(Object.values(on).flat()).toEqual([]);
        expect(ownCalls).toBeGreaterThan(0);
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
