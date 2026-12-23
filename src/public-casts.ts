import { SHAPE_CASTS, warnWithoutCasts } from './build-flags';
import * as narrowphase from './collision/narrowphase';
import * as shapes from './shapes/shapes';

// what the package exports in place of the functions of the same name. the library itself uses those: in a build without
// shape casts its `setCastShapeFn` is empty, which is how a bundler finds out that it can drop the handlers of the shapes

/**
 * Register a cast handler for a shape type pair.
 * If a handler already exists for the pair, it will be overwritten.
 */
export const setCastShapeFn: typeof shapes.setCastShapeFn = SHAPE_CASTS
    ? shapes.setCastShapeFn
    : () => warnWithoutCasts('a handler given to setCastShapeFn is never called');

/** Casts shape A along its displacement against shape B. */
export const castShapeVsShape: typeof narrowphase.castShapeVsShape = SHAPE_CASTS
    ? narrowphase.castShapeVsShape
    : () => warnWithoutCasts('castShapeVsShape finds nothing');
