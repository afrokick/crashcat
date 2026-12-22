import { describe, expect, test } from 'vitest';
import {
    box,
    coneConstraint,
    distanceConstraint,
    fixedConstraint,
    hingeConstraint,
    MotionType,
    pointConstraint,
    rigidBody,
    sixDOFConstraint,
    sliderConstraint,
    swingTwistConstraint,
} from '../../src';
import type { ConstraintBase } from '../../src/constraints/constraints';
import type { World } from '../../src/world';
import { createTestWorld } from '../helpers';

/** one settings object that every constraint type can be created from */
const settings = {
    pointA: [0, 0, 0],
    pointB: [0, 0, 0],
    position1: [0, 0, 0],
    position2: [0, 0, 0],
    hingeAxisA: [1, 0, 0],
    hingeAxisB: [1, 0, 0],
    sliderAxisA: [1, 0, 0],
    sliderAxisB: [1, 0, 0],
    normalAxisA: [0, 1, 0],
    normalAxisB: [0, 1, 0],
    twistAxisA: [1, 0, 0],
    twistAxisB: [1, 0, 0],
    twistAxis1: [1, 0, 0],
    twistAxis2: [1, 0, 0],
    planeAxis1: [0, 0, 1],
    planeAxis2: [0, 0, 1],
    axisX1: [1, 0, 0],
    axisX2: [1, 0, 0],
    axisY1: [0, 1, 0],
    axisY2: [0, 1, 0],
};

type ConstraintApi = {
    create(world: World, settings: object): ConstraintBase;
    remove(world: World, constraint: ConstraintBase): void;
};

const types = {
    point: pointConstraint,
    distance: distanceConstraint,
    hinge: hingeConstraint,
    slider: sliderConstraint,
    fixed: fixedConstraint,
    cone: coneConstraint,
    'swing-twist': swingTwistConstraint,
    'six-dof': sixDOFConstraint,
} as unknown as Record<string, ConstraintApi>;

function createWorldWithBodies() {
    const { world, layers } = createTestWorld();
    const createBody = (x: number) =>
        rigidBody.create(world, {
            shape: box.create({ halfExtents: [0.5, 0.5, 0.5] }),
            objectLayer: layers.OBJECT_LAYER_MOVING,
            motionType: MotionType.DYNAMIC,
            position: [x, 0, 0],
        });
    return { world, a: createBody(0), b: createBody(2), c: createBody(4) };
}

describe.each(Object.entries(types))('removing a %s constraint that is already removed', (_name, api) => {
    test('does nothing after remove', () => {
        const { world, a, b, c } = createWorldWithBodies();
        const removed = api.create(world, { ...settings, bodyIdA: a.id, bodyIdB: b.id });
        api.remove(world, removed);
        api.remove(world, removed);

        // the pool must not hand the same constraint out twice
        const first = api.create(world, { ...settings, bodyIdA: a.id, bodyIdB: b.id });
        const second = api.create(world, { ...settings, bodyIdA: b.id, bodyIdB: c.id });
        expect(second).not.toBe(first);
        expect(world.constraints.list).toEqual([first.id, second.id]);
        expect(a.constraintIds).toEqual([first.id]);
        expect(b.constraintIds).toEqual([first.id, second.id]);
    });

    test('does nothing after its body was removed', () => {
        const { world, a, b, c } = createWorldWithBodies();
        const removed = api.create(world, { ...settings, bodyIdA: a.id, bodyIdB: b.id });
        rigidBody.remove(world, b);
        expect(world.constraints.list).toEqual([]);
        api.remove(world, removed);

        const first = api.create(world, { ...settings, bodyIdA: a.id, bodyIdB: c.id });
        const second = api.create(world, { ...settings, bodyIdA: a.id, bodyIdB: c.id });
        expect(second).not.toBe(first);
        expect(world.constraints.list).toEqual([first.id, second.id]);
        expect(a.constraintIds).toEqual([first.id, second.id]);
    });
});
