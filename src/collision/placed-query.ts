import { type Quat, quat, type Vec3, vec3 } from 'math';
import type { RigidBody } from '../body/rigid-body';
import { EMPTY_SUB_SHAPE_ID, type SubShapeIdBuilder } from '../body/sub-shape';
import { type CastRayVsShapeFn, type CollidePointVsShapeFn, type Shape, shapeDefs } from '../shapes/shapes';
import type { CastRayCollector, CastRaySettings } from './cast-ray-vs-shape';
import type { CollidePointCollector, CollidePointSettings } from './collide-point-vs-shape';

/**
 * Where a shape stands and the ray or the point it is tested with, as one flat list of numbers. The shape's 12 come first,
 * as in a list of placements (placed-collide.ts): sub shape id, sub shape id bits, position xyz, quaternion xyzw, scale xyz.
 * Then origin xyz, direction xyz and length for a ray, or xyz for a point.
 *
 * The reason and the rule are those of placements: the handlers are called through a table, so v8 never inlines them and
 * each fractional argument would be a heap allocation, and nested shapes write the list again for their children, so a
 * handler reads what it needs into locals before it calls anything, and whoever dispatches writes all of it right before
 * the call.
 */
export type PlacedQuery = number[];

/** index of the ray's or the point's numbers in a placed query */
export const PLACED_QUERY = 12;

/** the ray handler's form that takes a placed query */
export type PlacedCastRayFn<S> = (collector: CastRayCollector, settings: CastRaySettings, shape: S, ray: PlacedQuery) => void;

/** the point handler's form that takes a placed query */
export type PlacedCollidePointFn<S> = (
    collector: CollidePointCollector,
    settings: CollidePointSettings,
    shape: S,
    point: PlacedQuery,
) => void;

// biome-ignore format: pretty
export const placedRay: PlacedQuery = [
    0, 0, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 1, 1, 1,
    0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5,
];

// biome-ignore format: pretty
export const placedPoint: PlacedQuery = [
    0, 0, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 1, 1, 1,
    0.5, 0.5, 0.5,
];

/**
 * a handler in a shape's definition that also has a placed form. the form is on the handler itself, not in a map by handler
 * as for pairs of shapes: a ray against a small mesh is so short that the lookup would be a noticeable part of it
 */
type WithPlaced<F, P> = F & { placed?: P };

/** the form of a placed ray handler to put in a shape's definition and to call with numbers */
export function placedCastRayFn<S>(placed: PlacedCastRayFn<S>): CastRayVsShapeFn<S> {
    // biome-ignore format: pretty
    const fn: WithPlaced<CastRayVsShapeFn<S>, PlacedCastRayFn<S>> = (
        collector, settings, originX, originY, originZ, directionX, directionY, directionZ, length,
        shape, subShapeId, subShapeIdBits, posX, posY, posZ, quatX, quatY, quatZ, quatW, scaleX, scaleY, scaleZ,
    ) => {
        const ray = placedRay;
        ray[0] = subShapeId;
        ray[1] = subShapeIdBits;
        ray[2] = posX;
        ray[3] = posY;
        ray[4] = posZ;
        ray[5] = quatX;
        ray[6] = quatY;
        ray[7] = quatZ;
        ray[8] = quatW;
        ray[9] = scaleX;
        ray[10] = scaleY;
        ray[11] = scaleZ;
        ray[PLACED_QUERY] = originX;
        ray[PLACED_QUERY + 1] = originY;
        ray[PLACED_QUERY + 2] = originZ;
        ray[PLACED_QUERY + 3] = directionX;
        ray[PLACED_QUERY + 4] = directionY;
        ray[PLACED_QUERY + 5] = directionZ;
        ray[PLACED_QUERY + 6] = length;
        placed(collector, settings, shape, ray);
    };
    fn.placed = placed;
    return fn;
}

/** the form of a placed point handler to put in a shape's definition and to call with numbers */
export function placedCollidePointFn<S>(placed: PlacedCollidePointFn<S>): CollidePointVsShapeFn<S> {
    // biome-ignore format: pretty
    const fn: WithPlaced<CollidePointVsShapeFn<S>, PlacedCollidePointFn<S>> = (
        collector, settings, pointX, pointY, pointZ,
        shape, subShapeId, subShapeIdBits, posX, posY, posZ, quatX, quatY, quatZ, quatW, scaleX, scaleY, scaleZ,
    ) => {
        const point = placedPoint;
        point[0] = subShapeId;
        point[1] = subShapeIdBits;
        point[2] = posX;
        point[3] = posY;
        point[4] = posZ;
        point[5] = quatX;
        point[6] = quatY;
        point[7] = quatZ;
        point[8] = quatW;
        point[9] = scaleX;
        point[10] = scaleY;
        point[11] = scaleZ;
        point[PLACED_QUERY] = pointX;
        point[PLACED_QUERY + 1] = pointY;
        point[PLACED_QUERY + 2] = pointZ;
        placed(collector, settings, shape, point);
    };
    fn.placed = placed;
    return fn;
}

/** cast a placed ray with the handler of the shape's type */
export function castPlacedRay(collector: CastRayCollector, settings: CastRaySettings, shape: Shape, ray: PlacedQuery): void {
    const def = shapeDefs[shape.type];

    if (!def) {
        throw new Error(`Unknown shape type in castRayVsShape: ${shape.type}`);
    }

    const placed = (def.castRay as WithPlaced<CastRayVsShapeFn<any>, PlacedCastRayFn<any>>).placed;
    if (placed) {
        placed(collector, settings, shape, ray);
        return;
    }

    // biome-ignore format: pretty
    def.castRay(
        collector, settings, ray[12], ray[13], ray[14], ray[15], ray[16], ray[17], ray[18],
        shape, ray[0], ray[1], ray[2], ray[3], ray[4], ray[5], ray[6], ray[7], ray[8], ray[9], ray[10], ray[11],
    );
}

/** test a placed point with the handler of the shape's type */
export function collidePlacedPoint(
    collector: CollidePointCollector,
    settings: CollidePointSettings,
    shape: Shape,
    point: PlacedQuery,
): void {
    const def = shapeDefs[shape.type];

    if (!def) {
        throw new Error(`collidePointVsShape: Unsupported shape type ${shape.type}`);
    }

    const placed = (def.collidePoint as WithPlaced<CollidePointVsShapeFn<any>, PlacedCollidePointFn<any>>).placed;
    if (placed) {
        placed(collector, settings, shape, point);
        return;
    }

    // biome-ignore format: pretty
    def.collidePoint(
        collector, settings, point[12], point[13], point[14],
        shape, point[0], point[1], point[2], point[3], point[4], point[5], point[6], point[7], point[8], point[9], point[10], point[11],
    );
}

/** write the shape of a body where it stands */
function placeShape(query: PlacedQuery, body: RigidBody): void {
    const position = body.position;
    const quaternion = body.quaternion;
    query[0] = EMPTY_SUB_SHAPE_ID;
    query[1] = 0;
    query[2] = position[0];
    query[3] = position[1];
    query[4] = position[2];
    query[5] = quaternion[0];
    query[6] = quaternion[1];
    query[7] = quaternion[2];
    query[8] = quaternion[3];
    query[9] = 1;
    query[10] = 1;
    query[11] = 1;
}

/** the list for a ray against a body where it stands, but for the ray's length, which the caller writes: as an argument it would be a heap allocation */
export function placeRay(body: RigidBody, origin: Vec3, direction: Vec3): PlacedQuery {
    placeShape(placedRay, body);
    placedRay[PLACED_QUERY] = origin[0];
    placedRay[PLACED_QUERY + 1] = origin[1];
    placedRay[PLACED_QUERY + 2] = origin[2];
    placedRay[PLACED_QUERY + 3] = direction[0];
    placedRay[PLACED_QUERY + 4] = direction[1];
    placedRay[PLACED_QUERY + 5] = direction[2];
    return placedRay;
}

/** index of a ray's length in a placed query */
export const PLACED_RAY_LENGTH = 18;

/** the list for a point against a body where it stands */
export function placePoint(body: RigidBody, point: Vec3): PlacedQuery {
    placeShape(placedPoint, body);
    placedPoint[PLACED_QUERY] = point[0];
    placedPoint[PLACED_QUERY + 1] = point[1];
    placedPoint[PLACED_QUERY + 2] = point[2];
    return placedPoint;
}

const _inverseRotation = /* @__PURE__ */ quat.create();

/** the ray in the frame of its shape: the shape's position and rotation taken out, the scale left to the caller */
export function localRay(origin: Vec3, direction: Vec3, ray: PlacedQuery): void {
    localPoint(origin, ray);
    direction[0] = ray[PLACED_QUERY + 3];
    direction[1] = ray[PLACED_QUERY + 4];
    direction[2] = ray[PLACED_QUERY + 5];
    vec3.transformQuat(direction, direction, _inverseRotation);
}

/** the point in the frame of its shape: the shape's position and rotation taken out, the scale left to the caller */
export function localPoint(out: Vec3, point: PlacedQuery): void {
    _inverseRotation[0] = -point[5];
    _inverseRotation[1] = -point[6];
    _inverseRotation[2] = -point[7];
    _inverseRotation[3] = point[8];
    out[0] = point[PLACED_QUERY] - point[2];
    out[1] = point[PLACED_QUERY + 1] - point[3];
    out[2] = point[PLACED_QUERY + 2] - point[4];
    vec3.transformQuat(out, out, _inverseRotation);
}

/** write the sub shape a compound places: its id, position, quaternion and scale */
export function placeSubShape(query: PlacedQuery, id: SubShapeIdBuilder, position: Vec3, quaternion: Quat, scale: Vec3): void {
    query[0] = id.value;
    query[1] = id.currentBit;
    query[2] = position[0];
    query[3] = position[1];
    query[4] = position[2];
    query[5] = quaternion[0];
    query[6] = quaternion[1];
    query[7] = quaternion[2];
    query[8] = quaternion[3];
    query[9] = scale[0];
    query[10] = scale[1];
    query[11] = scale[2];
}
