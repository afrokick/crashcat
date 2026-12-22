import { quat, vec3 } from 'math';
import { afterEach, describe, expect, test } from 'vitest';
import {
    box,
    type CollideShapeVsShapeFn,
    collideShapeVsShape,
    compound,
    createAllCollideShapeCollector,
    createDefaultCollideShapeSettings,
    EMPTY_SUB_SHAPE_ID,
    ShapeType,
    setCollideShapeFn,
    sphere,
} from '../../src';
import { collisionDispatch } from '../../src/shapes/shapes';

const builtIn = collisionDispatch.collideFns.get(ShapeType.SPHERE)?.get(ShapeType.BOX);

describe('collide handlers registered by the application', () => {
    afterEach(() => {
        setCollideShapeFn(ShapeType.SPHERE, ShapeType.BOX, builtIn!);
    });

    test('are called with numbers, also for the children of a compound', () => {
        const calls: number[][] = [];
        const handler: CollideShapeVsShapeFn = (...args) => {
            calls.push(args.filter((arg) => typeof arg === 'number'));
        };
        setCollideShapeFn(ShapeType.SPHERE, ShapeType.BOX, handler);

        const ball = sphere.create({ radius: 0.5 });
        const boxes = compound.create({
            children: [-1, 1].map((x) => ({
                position: vec3.fromValues(x, 0, 0),
                quaternion: quat.create(),
                shape: box.create({ halfExtents: vec3.fromValues(1, 1, 1) }),
            })),
        });

        // biome-ignore format: pretty
        collideShapeVsShape(
            createAllCollideShapeCollector(), createDefaultCollideShapeSettings(),
            ball, EMPTY_SUB_SHAPE_ID, 0, 10.5, 1.25, 0, 0, 0, 0, 1, 1, 1, 1,
            boxes, EMPTY_SUB_SHAPE_ID, 0, 10.5, 0, 0, 0, 0, 0, 1, 1, 1, 1,
        );

        // the compound centers its children on its own center of mass, which is between them
        expect(calls).toHaveLength(2);
        for (const [index, x] of [9.5, 11.5].entries()) {
            const [subShapeIdA, bitsA, ...ballPlacement] = calls[index].slice(0, 12);
            expect([subShapeIdA, bitsA]).toEqual([EMPTY_SUB_SHAPE_ID, 0]);
            expect(ballPlacement).toEqual([10.5, 1.25, 0, 0, 0, 0, 1, 1, 1, 1]);
            const [, bitsB, ...boxPlacement] = calls[index].slice(12);
            expect(bitsB).toBe(1);
            expect(boxPlacement).toEqual([x, 0, 0, 0, 0, 0, 1, 1, 1, 1]);
        }
    });
});
