import { type Quat, quat, type Vec3 } from 'math';
import { expect, test } from 'vitest';
import {
    box,
    capsule,
    castShape,
    castShapeVsShape,
    createAllCastShapeCollector,
    createDefaultCastShapeSettings,
    filter,
    MotionType,
    rigidBody,
    type Shape,
    setCastShapeFn,
    sphere,
    transformed,
    triangleMesh,
} from '../../src';
import { EMPTY_SUB_SHAPE_ID } from '../../src/body/sub-shape';
import { collisionDispatch } from '../../src/shapes/shapes';
import { createTestWorld } from '../helpers';

const position: Vec3 = [0.3, 2.5, -0.2];
const quaternion: Quat = quat.setAxisAngle(quat.create(), [1, 0, 0], 0.4);
const scale: Vec3 = [1.1, 1.1, 1.1];
const displacement: Vec3 = [0.25, -3.5, 0.125];
const bodyPosition: Vec3 = [0.1, 0.2, 0.3];
const bodyQuaternion: Quat = quat.setAxisAngle(quat.create(), [0, 0, 1], 0.2);

function castAtBody(shape: Shape, bodyShape: Shape) {
    const { world, layers } = createTestWorld();
    rigidBody.create(world, {
        shape: bodyShape,
        position: bodyPosition,
        quaternion: bodyQuaternion,
        motionType: MotionType.STATIC,
        objectLayer: layers.OBJECT_LAYER_NOT_MOVING,
    });
    const collector = createAllCastShapeCollector();
    castShape(
        world,
        collector,
        createDefaultCastShapeSettings(),
        shape,
        position,
        quaternion,
        scale,
        displacement,
        filter.create(world.settings.layers),
    );
    return collector.hits;
}

// biome-ignore format: pretty
const numbers = (shapeA: Shape, shapeB: Shape) => [
    shapeA, EMPTY_SUB_SHAPE_ID, 0, ...position, ...quaternion, ...scale, ...displacement,
    shapeB, EMPTY_SUB_SHAPE_ID, 0, ...bodyPosition, ...bodyQuaternion, 1, 1, 1,
];

const person = capsule.create({ radius: 0.3, halfHeightOfCylinder: 0.5 });
const ball = sphere.create({ radius: 0.4 });
const block = box.create({ halfExtents: [1, 0.5, 1] });
const ground = triangleMesh.create({ positions: [-3, 0, -3, 3, 0, -3, 3, 0, 3, -3, 0, 3], indices: [0, 2, 1, 0, 3, 2] });
const moved = transformed.create({ shape: block, position: [0.2, 0, 0], quaternion: quat.create() });

test.each([
    ['convex on convex', person, block],
    ['convex on a mesh', person, ground],
    ['sphere on a mesh', ball, ground],
    ['a pair whose handler takes numbers', person, moved],
])('a cast at a body finds what castShapeVsShape does: %s', (_, shapeA, shapeB) => {
    const collector = createAllCastShapeCollector();
    const call = castShapeVsShape as (...args: unknown[]) => void;
    call(collector, createDefaultCastShapeSettings(), ...numbers(shapeA, shapeB));

    const hits = castAtBody(shapeA, shapeB);

    expect(hits.length).toBeGreaterThan(0);
    // castShapeVsShape was given no body
    expect(hits.map((hit) => ({ ...hit, bodyIdB: -1 }))).toEqual(collector.hits.map((hit) => ({ ...hit, bodyIdB: -1 })));
});

test("a user's handler gets the placements and the displacement as numbers", () => {
    const original = collisionDispatch.castFns.get(person.type)!.get(block.type)!;
    let received: unknown[] = [];
    setCastShapeFn(person.type, block.type, (_collector, _settings, ...args) => {
        received = args;
    });
    try {
        castAtBody(person, block);
    } finally {
        setCastShapeFn(person.type, block.type, original);
    }

    expect(received).toEqual(numbers(person, block));
});
