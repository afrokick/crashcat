import { type SubShapeId } from '../body/sub-shape.js';
import type { Shape, ShapeDef, SurfaceNormalResult } from './shapes.js';
/**
 * A handler in a shape's definition that also takes the sub shape id as the first number of a list, for shapes whose own ids
 * are asked for often. It reads the id before it calls anything.
 *
 * Shape definitions are called through a table, so v8 does not inline them, and a sub shape id is too large for its small
 * integers: passed as a number, each one is a heap allocation.
 */
export type WithIdInList<F, L> = F & {
    idInList?: L;
};
type SurfaceNormalFn<S> = (ioResult: SurfaceNormalResult, shape: S, subShapeId: number) => void;
export type SurfaceNormalWithIdInList<S> = (ioResult: SurfaceNormalResult, shape: S, subShapeId: number[]) => void;
type MaterialFn<S> = (shape: S, subShapeId: number) => number;
type MaterialWithIdInList<S> = (shape: S, subShapeId: number[]) => number;
/** the form of such a surface normal handler to put in a shape's definition and to call with a number */
export declare function surfaceNormalWithIdInList<S>(idInList: SurfaceNormalWithIdInList<S>): SurfaceNormalFn<S>;
/** the form of such a material handler to put in a shape's definition and to call with a number */
export declare function materialWithIdInList<S>(idInList: MaterialWithIdInList<S>): MaterialFn<S>;
/** the material id by a shape's definition, of the sub shape a list of one number names */
export declare function lookUpMaterial(def: ShapeDef<Shape>, shape: Shape, subShapeId: number[]): number;
/**
 * the same sub shape id, but the empty one, which every body with a single shape has, as a constant: shape definitions are
 * called through a table, and an id read from a field or a list would be a heap allocation per call
 */
export declare function withoutBoxingEmpty(subShapeId: SubShapeId): SubShapeId;
export {};
