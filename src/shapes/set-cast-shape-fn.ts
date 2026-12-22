import { SHAPE_CASTS, warnWithoutCasts } from '../build-flags';
import * as shapes from './shapes';

/**
 * Register a cast handler for a shape type pair.
 * If a handler already exists for the pair, it will be overwritten.
 *
 * This is the one the package exports. The shapes of the library use the one in shapes.ts: in a build without shape casts
 * that one is empty, which is how a bundler finds out that it can drop their handlers.
 * @param typeA first shape type
 * @param typeB second shape type
 * @param fn cast handler function
 */
export function setCastShapeFn(typeA: shapes.ShapeType, typeB: shapes.ShapeType, fn: shapes.CastShapeVsShapeFn): void {
    if (!SHAPE_CASTS) warnWithoutCasts('a handler given to setCastShapeFn is never called');
    shapes.setCastShapeFn(typeA, typeB, fn);
}
