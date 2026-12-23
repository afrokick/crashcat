import { EMPTY_SUB_SHAPE_ID, type SubShapeId } from '../body/sub-shape';
import type { Shape, ShapeDef, SurfaceNormalResult } from './shapes';

/**
 * A handler in a shape's definition that also takes the sub shape id as the first number of a list, for shapes whose own ids
 * are asked for often. It reads the id before it calls anything.
 *
 * Shape definitions are called through a table, so v8 does not inline them, and a sub shape id is too large for its small
 * integers: passed as a number, each one is a heap allocation.
 */
export type WithIdInList<F, L> = F & { idInList?: L };
type SurfaceNormalFn<S> = (ioResult: SurfaceNormalResult, shape: S, subShapeId: number) => void;
export type SurfaceNormalWithIdInList<S> = (ioResult: SurfaceNormalResult, shape: S, subShapeId: number[]) => void;
type MaterialFn<S> = (shape: S, subShapeId: number) => number;
type MaterialWithIdInList<S> = (shape: S, subShapeId: number[]) => number;

/** the form of such a surface normal handler to put in a shape's definition and to call with a number */
export function surfaceNormalWithIdInList<S>(idInList: SurfaceNormalWithIdInList<S>): SurfaceNormalFn<S> {
    const list = [0.5];
    const fn: WithIdInList<SurfaceNormalFn<S>, typeof idInList> = (ioResult, shape, subShapeId) => {
        list[0] = subShapeId;
        idInList(ioResult, shape, list);
    };
    fn.idInList = idInList;
    return fn;
}

/** the form of such a material handler to put in a shape's definition and to call with a number */
export function materialWithIdInList<S>(idInList: MaterialWithIdInList<S>): MaterialFn<S> {
    const list = [0.5];
    const fn: WithIdInList<MaterialFn<S>, typeof idInList> = (shape, subShapeId) => {
        list[0] = subShapeId;
        return idInList(shape, list);
    };
    fn.idInList = idInList;
    return fn;
}

/** the material id by a shape's definition, of the sub shape a list of one number names */
export function lookUpMaterial(def: ShapeDef<Shape>, shape: Shape, subShapeId: number[]): number {
    const getMaterial: WithIdInList<typeof def.getMaterial, MaterialWithIdInList<any>> = def.getMaterial;
    if (getMaterial.idInList) {
        return getMaterial.idInList(shape, subShapeId);
    }
    // through the definition, for a handler that uses `this`
    return def.getMaterial(shape, withoutBoxingEmpty(subShapeId[0]));
}

/**
 * the same sub shape id, but the empty one, which every body with a single shape has, as a constant: shape definitions are
 * called through a table, and an id read from a field or a list would be a heap allocation per call
 */
export function withoutBoxingEmpty(subShapeId: SubShapeId): SubShapeId {
    return subShapeId === EMPTY_SUB_SHAPE_ID ? EMPTY_SUB_SHAPE_ID : subShapeId;
}
