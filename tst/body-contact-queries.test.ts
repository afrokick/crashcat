import { vec3 } from 'math';
import { describe, expect, test } from 'vitest';
import { box, MotionType, pairs, rigidBody, updateWorld } from '../src';
import { createTestWorld } from './helpers';

describe('pairs.bodyHasContacts / pairs.bodiesHaveContact', () => {
    test('report contacts left by the last update', () => {
        const { world, layers } = createTestWorld();
        const floor = rigidBody.create(world, {
            shape: box.create({ halfExtents: [10, 0.5, 10] }),
            objectLayer: layers.OBJECT_LAYER_NOT_MOVING,
            motionType: MotionType.STATIC,
            position: vec3.fromValues(0, -0.5, 0),
        });
        const resting = rigidBody.create(world, {
            shape: box.create({ halfExtents: [0.5, 0.5, 0.5] }),
            objectLayer: layers.OBJECT_LAYER_MOVING,
            motionType: MotionType.DYNAMIC,
            position: vec3.fromValues(0, 0.5, 0),
        });
        const falling = rigidBody.create(world, {
            shape: box.create({ halfExtents: [0.5, 0.5, 0.5] }),
            objectLayer: layers.OBJECT_LAYER_MOVING,
            motionType: MotionType.DYNAMIC,
            position: vec3.fromValues(5, 20, 0),
        });

        expect(pairs.bodyHasContacts(world.pairs, resting)).toBe(false);

        updateWorld(world, undefined, 1 / 60);

        expect(pairs.bodyHasContacts(world.pairs, resting)).toBe(true);
        expect(pairs.bodyHasContacts(world.pairs, floor)).toBe(true);
        expect(pairs.bodiesHaveContact(world.pairs, resting, floor)).toBe(true);
        expect(pairs.bodiesHaveContact(world.pairs, floor, resting)).toBe(true);
        expect(pairs.bodyHasContacts(world.pairs, falling)).toBe(false);
        expect(pairs.bodiesHaveContact(world.pairs, falling, floor)).toBe(false);
        expect(pairs.bodiesHaveContact(world.pairs, falling, resting)).toBe(false);

        rigidBody.setPosition(world, resting, vec3.fromValues(0, 5, 0), false);
        updateWorld(world, undefined, 1 / 60);

        expect(pairs.bodyHasContacts(world.pairs, resting)).toBe(false);
        expect(pairs.bodiesHaveContact(world.pairs, resting, floor)).toBe(false);
    });
});
