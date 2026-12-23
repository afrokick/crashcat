import * as narrowphase from './collision/narrowphase.js';
import * as shapes from './shapes/shapes.js';
/**
 * Register a cast handler for a shape type pair.
 * If a handler already exists for the pair, it will be overwritten.
 */
export declare const setCastShapeFn: typeof shapes.setCastShapeFn;
/** Casts shape A along its displacement against shape B. */
export declare const castShapeVsShape: typeof narrowphase.castShapeVsShape;
