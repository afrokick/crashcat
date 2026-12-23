import type { Quat, Vec3 } from 'math';
import type { RigidBody } from '../body/rigid-body';
import { EMPTY_SUB_SHAPE_ID } from '../body/sub-shape';
import { type CollideShapeVsShapeFn, collisionDispatch, type Shape } from '../shapes/shapes';
import type { CollideShapeCollector, CollideShapeSettings } from './collide-shape-vs-shape';

/**
 * Where two shapes stand, as one flat list of numbers, 12 for shape a and then 12 for shape b:
 * sub shape id, sub shape id bits, position xyz, quaternion xyzw, scale xyz. A shape cast adds the displacement xyz of shape a.
 *
 * A {@link CollideShapeVsShapeFn} takes these as arguments. The handlers are called through a dispatch table, so v8 never
 * inlines them, and every fractional number passed to a call that is not inlined is a heap allocation: over twenty for
 * every pair of shapes and every level of a compound. Written into a list of numbers they cost nothing.
 *
 * There is one list, {@link placements}, and nested shapes write it again for their children. So a handler reads what it
 * needs into locals before it calls anything, and whoever dispatches writes all of it right before the call.
 */
export type Placements = number[];

/** index of shape b's numbers in a placements list */
export const PLACEMENT_B = 12;

/** index of a shape cast's displacement in a placements list */
export const PLACEMENT_DISPLACEMENT = 24;

/** the collide handler's form that takes the placements as a list */
export type PlacedCollideFn = (
    collector: CollideShapeCollector,
    settings: CollideShapeSettings,
    shapeA: Shape,
    shapeB: Shape,
    placements: Placements,
) => void;

// biome-ignore format: pretty
export const placements: Placements = [
    0, 0, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 1, 1, 1,
    0, 0, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 1, 1, 1,
    0.5, 0.5, 0.5,
];

/** the placed form of each handler that has one, by the form that is registered in the dispatch table */
const placedCollideFns: Map<CollideShapeVsShapeFn, PlacedCollideFn> = /* @__PURE__ */ new Map();

/** the placed form of a handler, undefined for one that only takes numbers, such as a user's */
export function getPlacedCollideFn(fn: CollideShapeVsShapeFn): PlacedCollideFn | undefined {
    return placedCollideFns.get(fn);
}

/** the form of a placed handler to register in the dispatch table and to call with numbers */
export function placedCollideFn(placed: PlacedCollideFn): CollideShapeVsShapeFn {
    const fn: CollideShapeVsShapeFn = (
        collector: CollideShapeCollector,
        settings: CollideShapeSettings,
        shapeA: Shape,
        subShapeIdA: number,
        subShapeIdBitsA: number,
        posAX: number,
        posAY: number,
        posAZ: number,
        quatAX: number,
        quatAY: number,
        quatAZ: number,
        quatAW: number,
        scaleAX: number,
        scaleAY: number,
        scaleAZ: number,
        shapeB: Shape,
        subShapeIdB: number,
        subShapeIdBitsB: number,
        posBX: number,
        posBY: number,
        posBZ: number,
        quatBX: number,
        quatBY: number,
        quatBZ: number,
        quatBW: number,
        scaleBX: number,
        scaleBY: number,
        scaleBZ: number,
    ) => {
        placements[0] = subShapeIdA;
        placements[1] = subShapeIdBitsA;
        placements[2] = posAX;
        placements[3] = posAY;
        placements[4] = posAZ;
        placements[5] = quatAX;
        placements[6] = quatAY;
        placements[7] = quatAZ;
        placements[8] = quatAW;
        placements[9] = scaleAX;
        placements[10] = scaleAY;
        placements[11] = scaleAZ;
        placements[12] = subShapeIdB;
        placements[13] = subShapeIdBitsB;
        placements[14] = posBX;
        placements[15] = posBY;
        placements[16] = posBZ;
        placements[17] = quatBX;
        placements[18] = quatBY;
        placements[19] = quatBZ;
        placements[20] = quatBW;
        placements[21] = scaleBX;
        placements[22] = scaleBY;
        placements[23] = scaleBZ;
        placed(collector, settings, shapeA, shapeB, placements);
    };
    placedCollideFns.set(fn, placed);
    return fn;
}

/** collide two shapes standing at the placements with the handler registered for the pair, or do nothing if there is none */
export function collidePlaced(
    collector: CollideShapeCollector,
    settings: CollideShapeSettings,
    shapeA: Shape,
    shapeB: Shape,
    p: Placements,
): void {
    const fn = collisionDispatch.collideFns.get(shapeA.type)?.get(shapeB.type);
    if (!fn) return;

    const placed = placedCollideFns.get(fn);
    if (placed) {
        placed(collector, settings, shapeA, shapeB, p);
        return;
    }

    // biome-ignore format: pretty
    fn(
        collector, settings,
        shapeA, p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11],
        shapeB, p[12], p[13], p[14], p[15], p[16], p[17], p[18], p[19], p[20], p[21], p[22], p[23],
    );
}

/** read one shape's position, quaternion and scale into vectors. the shape's numbers start at `offset`: 0 or {@link PLACEMENT_B} */
export function readPlacement(position: Vec3, quaternion: Quat, scale: Vec3, p: Placements, offset: number): void {
    position[0] = p[offset + 2];
    position[1] = p[offset + 3];
    position[2] = p[offset + 4];
    quaternion[0] = p[offset + 5];
    quaternion[1] = p[offset + 6];
    quaternion[2] = p[offset + 7];
    quaternion[3] = p[offset + 8];
    scale[0] = p[offset + 9];
    scale[1] = p[offset + 10];
    scale[2] = p[offset + 11];
}

/** write the placements of two bodies, each with its whole shape */
export function placeBodies(bodyA: RigidBody, bodyB: RigidBody): Placements {
    placeBody(0, bodyA);
    placeBody(PLACEMENT_B, bodyB);
    return placements;
}

/** write the placements of a whole shape on its own and of a body with its whole shape */
export function placeShapeAndBody(position: Vec3, quaternion: Quat, scale: Vec3, body: RigidBody): Placements {
    placements[0] = EMPTY_SUB_SHAPE_ID;
    placements[1] = 0;
    placements[2] = position[0];
    placements[3] = position[1];
    placements[4] = position[2];
    placements[5] = quaternion[0];
    placements[6] = quaternion[1];
    placements[7] = quaternion[2];
    placements[8] = quaternion[3];
    placements[9] = scale[0];
    placements[10] = scale[1];
    placements[11] = scale[2];
    placeBody(PLACEMENT_B, body);
    return placements;
}

function placeBody(offset: number, body: RigidBody): void {
    const position = body.position;
    const quaternion = body.quaternion;
    placements[offset] = EMPTY_SUB_SHAPE_ID;
    placements[offset + 1] = 0;
    placements[offset + 2] = position[0];
    placements[offset + 3] = position[1];
    placements[offset + 4] = position[2];
    placements[offset + 5] = quaternion[0];
    placements[offset + 6] = quaternion[1];
    placements[offset + 7] = quaternion[2];
    placements[offset + 8] = quaternion[3];
    placements[offset + 9] = 1;
    placements[offset + 10] = 1;
    placements[offset + 11] = 1;
}
