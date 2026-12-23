import type { Vec3 } from 'math';
import { type CastShapeVsShapeFn, collisionDispatch, type Shape } from '../shapes/shapes';
import type { CastShapeCollector, CastShapeSettings } from './cast-shape-vs-shape';
import { PLACEMENT_DISPLACEMENT, type Placements, placements } from './placed-collide';

/** the cast handler's form that takes the {@link Placements} of both shapes and the displacement of shape a as a list */
export type PlacedCastFn = (
    collector: CastShapeCollector,
    settings: CastShapeSettings,
    shapeA: Shape,
    shapeB: Shape,
    placements: Placements,
) => void;

/** the placed form of each handler that has one, by the form that is registered in the dispatch table */
const placedCastFns: Map<CastShapeVsShapeFn, PlacedCastFn> = /* @__PURE__ */ new Map();

/** the form of a placed handler to register in the dispatch table and to call with numbers */
export function placedCastFn(placed: PlacedCastFn): CastShapeVsShapeFn {
    const fn: CastShapeVsShapeFn = (
        collector: CastShapeCollector,
        settings: CastShapeSettings,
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
        dispAX: number,
        dispAY: number,
        dispAZ: number,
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
        placements[PLACEMENT_DISPLACEMENT] = dispAX;
        placements[PLACEMENT_DISPLACEMENT + 1] = dispAY;
        placements[PLACEMENT_DISPLACEMENT + 2] = dispAZ;
        placed(collector, settings, shapeA, shapeB, placements);
    };
    placedCastFns.set(fn, placed);
    return fn;
}

/**
 * cast shape a against shape b, standing at the placements, with the handler registered for the pair, or do nothing if there
 * is none
 */
export function castPlaced(
    collector: CastShapeCollector,
    settings: CastShapeSettings,
    shapeA: Shape,
    shapeB: Shape,
    displacement: Vec3,
    p: Placements,
): void {
    const fn = collisionDispatch.castFns.get(shapeA.type)?.get(shapeB.type);
    if (!fn) return;

    const placed = placedCastFns.get(fn);
    if (placed) {
        p[PLACEMENT_DISPLACEMENT] = displacement[0];
        p[PLACEMENT_DISPLACEMENT + 1] = displacement[1];
        p[PLACEMENT_DISPLACEMENT + 2] = displacement[2];
        placed(collector, settings, shapeA, shapeB, p);
        return;
    }

    // biome-ignore format: pretty
    fn(
        collector, settings,
        shapeA, p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11],
        displacement[0], displacement[1], displacement[2],
        shapeB, p[12], p[13], p[14], p[15], p[16], p[17], p[18], p[19], p[20], p[21], p[22], p[23],
    );
}

/** read the displacement of shape a into a vector */
export function readDisplacement(displacement: Vec3, p: Placements): void {
    displacement[0] = p[PLACEMENT_DISPLACEMENT];
    displacement[1] = p[PLACEMENT_DISPLACEMENT + 1];
    displacement[2] = p[PLACEMENT_DISPLACEMENT + 2];
}
