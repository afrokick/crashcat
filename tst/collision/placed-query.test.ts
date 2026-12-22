import { quat, vec3 } from 'math';
import { afterEach, describe, expect, test } from 'vitest';
import {
    box,
    type CastRayVsShapeFn,
    type CollidePointVsShapeFn,
    castRayVsShape,
    collidePointVsShape,
    compound,
    createAllCastRayCollector,
    createAllCollidePointCollector,
    createDefaultCastRaySettings,
    createDefaultCollidePointSettings,
    EMPTY_SUB_SHAPE_ID,
    type Shape,
    ShapeType,
} from '../../src';
import { shapeDefs } from '../../src/shapes/shapes';

const builtIn = { ...shapeDefs[ShapeType.BOX] };

const boxes = () =>
    compound.create({
        children: [-1, 1].map((x) => ({
            position: vec3.fromValues(x, 0, 0),
            quaternion: quat.create(),
            shape: box.create({ halfExtents: vec3.fromValues(1, 1, 1) }),
        })),
    });

const numbers = (args: unknown[]) => args.filter((arg) => typeof arg === 'number');

describe('ray and point handlers registered by the application', () => {
    afterEach(() => {
        shapeDefs[ShapeType.BOX].castRay = builtIn.castRay;
        shapeDefs[ShapeType.BOX].collidePoint = builtIn.collidePoint;
    });

    test('a ray handler is called with numbers, also for the children of a compound', () => {
        const calls: number[][] = [];
        const handler: CastRayVsShapeFn<Shape> = (...args) => {
            calls.push(numbers(args));
        };
        shapeDefs[ShapeType.BOX].castRay = handler;

        // biome-ignore format: pretty
        castRayVsShape(
            createAllCastRayCollector(), createDefaultCastRaySettings(), 5.5, 0.25, 0.5, 1, 0, 0, 12.5,
            boxes(), EMPTY_SUB_SHAPE_ID, 0, 10.5, 0, 0, 0, 0, 0, 1, 1, 1, 1,
        );

        expect(calls).toHaveLength(2);
        for (const [index, x] of [9.5, 11.5].entries()) {
            const [ray, [, bits, ...placement]] = [calls[index].slice(0, 7), calls[index].slice(7)];
            expect(ray).toEqual([5.5, 0.25, 0.5, 1, 0, 0, 12.5]);
            expect(bits).toBe(1);
            expect(placement).toEqual([x, 0, 0, 0, 0, 0, 1, 1, 1, 1]);
        }
    });

    test('a point handler is called with numbers, also for the children of a compound', () => {
        const calls: number[][] = [];
        const handler: CollidePointVsShapeFn<Shape> = (...args) => {
            calls.push(numbers(args));
        };
        shapeDefs[ShapeType.BOX].collidePoint = handler;

        // a point on the face the two boxes share is in the bounds of both
        // biome-ignore format: pretty
        collidePointVsShape(
            createAllCollidePointCollector(), createDefaultCollidePointSettings(), 10.5, 0.25, 0.5,
            boxes(), EMPTY_SUB_SHAPE_ID, 0, 10.5, 0, 0, 0, 0, 0, 1, 1, 1, 1,
        );

        expect(calls).toHaveLength(2);
        for (const [index, x] of [9.5, 11.5].entries()) {
            const [point, [, bits, ...placement]] = [calls[index].slice(0, 3), calls[index].slice(3)];
            expect(point).toEqual([10.5, 0.25, 0.5]);
            expect(bits).toBe(1);
            expect(placement).toEqual([x, 0, 0, 0, 0, 0, 1, 1, 1, 1]);
        }
    });
});
