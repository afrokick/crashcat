import { type Quat, type Vec3 } from 'math';
import type { RigidBody } from '../body/rigid-body.js';
import { type SubShapeIdBuilder } from '../body/sub-shape.js';
import { type CastRayVsShapeFn, type CollidePointVsShapeFn, type Shape } from '../shapes/shapes.js';
import type { CastRayCollector, CastRaySettings } from './cast-ray-vs-shape.js';
import type { CollidePointCollector, CollidePointSettings } from './collide-point-vs-shape.js';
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
export declare const PLACED_QUERY = 12;
/** the ray handler's form that takes a placed query */
export type PlacedCastRayFn<S> = (collector: CastRayCollector, settings: CastRaySettings, shape: S, ray: PlacedQuery) => void;
/** the point handler's form that takes a placed query */
export type PlacedCollidePointFn<S> = (collector: CollidePointCollector, settings: CollidePointSettings, shape: S, point: PlacedQuery) => void;
export declare const placedRay: PlacedQuery;
export declare const placedPoint: PlacedQuery;
/** the form of a placed ray handler to put in a shape's definition and to call with numbers */
export declare function placedCastRayFn<S>(placed: PlacedCastRayFn<S>): CastRayVsShapeFn<S>;
/** the form of a placed point handler to put in a shape's definition and to call with numbers */
export declare function placedCollidePointFn<S>(placed: PlacedCollidePointFn<S>): CollidePointVsShapeFn<S>;
/** cast a placed ray with the handler of the shape's type */
export declare function castPlacedRay(collector: CastRayCollector, settings: CastRaySettings, shape: Shape, ray: PlacedQuery): void;
/** test a placed point with the handler of the shape's type */
export declare function collidePlacedPoint(collector: CollidePointCollector, settings: CollidePointSettings, shape: Shape, point: PlacedQuery): void;
/** the list for a ray against a body where it stands, but for the ray's length, which the caller writes: as an argument it would be a heap allocation */
export declare function placeRay(body: RigidBody, origin: Vec3, direction: Vec3): PlacedQuery;
/** index of a ray's length in a placed query */
export declare const PLACED_RAY_LENGTH = 18;
/** the list for a point against a body where it stands */
export declare function placePoint(body: RigidBody, point: Vec3): PlacedQuery;
/** the ray in the frame of its shape: the shape's position and rotation taken out, the scale left to the caller */
export declare function localRay(origin: Vec3, direction: Vec3, ray: PlacedQuery): void;
/** the point in the frame of its shape: the shape's position and rotation taken out, the scale left to the caller */
export declare function localPoint(out: Vec3, point: PlacedQuery): void;
/** write the sub shape a compound places: its id, position, quaternion and scale */
export declare function placeSubShape(query: PlacedQuery, id: SubShapeIdBuilder, position: Vec3, quaternion: Quat, scale: Vec3): void;
