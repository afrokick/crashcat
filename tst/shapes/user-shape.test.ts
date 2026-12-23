import { afterAll, beforeAll, describe, expect, test } from 'vitest';
import {
    box,
    defineShape,
    EMPTY_SUB_SHAPE_ID,
    getShapeMaterial,
    getShapeSurfaceNormal,
    type Shape,
    type ShapeDef,
    ShapeType,
    shapeDefs,
} from '../../src';

describe('a shape definition of a user', () => {
    // handlers that read their definition through `this` and take the sub shape id as a number
    const def = {
        ...defineShape<any>({
            ...box.def,
            type: ShapeType.USER_1,
            getSurfaceNormal(this: { axis: number }, ioResult, _shape, subShapeId) {
                ioResult.normal[0] = 0;
                ioResult.normal[1] = 0;
                ioResult.normal[2] = 0;
                ioResult.normal[this.axis] = subShapeId;
            },
            getMaterial(this: { materials: Map<number, number> }, _shape, subShapeId) {
                return this.materials.get(subShapeId) ?? -1;
            },
            register() {},
        }),
        axis: 2,
        materials: new Map([
            [EMPTY_SUB_SHAPE_ID, 5],
            [12345678901, 7],
        ]),
    };
    const shape = { ...box.create({ halfExtents: [1, 1, 1] }), type: ShapeType.USER_1 } as unknown as Shape;

    beforeAll(() => {
        shapeDefs[ShapeType.USER_1] = def as ShapeDef<Shape>;
    });
    afterAll(() => {
        delete (shapeDefs as Partial<typeof shapeDefs>)[ShapeType.USER_1];
    });

    test.each([EMPTY_SUB_SHAPE_ID, 12345678901])('its handlers are called on it, sub shape id %d', (subShapeId) => {
        expect(getShapeMaterial(shape, subShapeId)).toBe(def.materials.get(subShapeId));
        expect(getShapeSurfaceNormal([0, 0, 0], shape, [0, 1, 0], subShapeId)).toEqual([0, 0, subShapeId]);
    });
});
