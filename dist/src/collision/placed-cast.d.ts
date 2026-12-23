import type { Vec3 } from 'math';
import { type CastShapeVsShapeFn, type Shape } from '../shapes/shapes.js';
import type { CastShapeCollector, CastShapeSettings } from './cast-shape-vs-shape.js';
import { type Placements } from './placed-collide.js';
/** the cast handler's form that takes the {@link Placements} of both shapes and the displacement of shape a as a list */
export type PlacedCastFn = (collector: CastShapeCollector, settings: CastShapeSettings, shapeA: Shape, shapeB: Shape, placements: Placements) => void;
/** the form of a placed handler to register in the dispatch table and to call with numbers */
export declare function placedCastFn(placed: PlacedCastFn): CastShapeVsShapeFn;
/**
 * cast shape a against shape b, standing at the placements, with the handler registered for the pair, or do nothing if there
 * is none
 */
export declare function castPlaced(collector: CastShapeCollector, settings: CastShapeSettings, shapeA: Shape, shapeB: Shape, displacement: Vec3, p: Placements): void;
/** read the displacement of shape a into a vector */
export declare function readDisplacement(displacement: Vec3, p: Placements): void;
