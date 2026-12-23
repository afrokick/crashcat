import { type Mat4, type Vec3 } from 'math';
import type { CollideShapeSettings } from './collide-shape-vs-shape.js';
import { type GjkCastShapeResult } from './gjk.js';
import { type Simplex } from './simplex.js';
import type { Support } from './support.js';
export declare enum PenetrationDepthStatus {
    NOT_COLLIDING = 0,
    COLLIDING = 1,
    INDETERMINATE = 2
}
export type PenetrationDepth = {
    status: PenetrationDepthStatus;
    penetrationAxis: Vec3;
    pointA: Vec3;
    pointB: Vec3;
};
export declare const createPenetrationDepth: () => PenetrationDepth;
export declare function penetrationDepthStepGJK(outPenetrationDepth: PenetrationDepth, outSimplex: Simplex, supportA: Support, supportB: Support, convexRadiusA: number, convexRadiusB: number, direction: Vec3, tolerance: number): void;
/**
 * {@link penetrationDepthStepGJK} for a pair of shapes being collided: a's convex radius is grown by the max separation
 * distance. takes no numbers, so callers too large to have it inlined don't allocate for it
 */
export declare function stepSupportsGJK(outPenetrationDepth: PenetrationDepth, outSimplex: Simplex, supportA: Support, supportB: Support, direction: Vec3, settings: CollideShapeSettings): void;
/**
 * EPA penetration depth step.
 * This function expects supports that INCLUDE their convex radius. The caller fills the support
 * structs in INCLUDE mode and folds any extra separation onto `addRadius` before calling, typically
 * in the EPA fallback path. This matches Jolt's EPAPenetrationDepth.h pattern.
 */
export declare function penetrationDepthStepEPA(out: PenetrationDepth, supportAIncludingRadius: Support, supportBIncludingRadius: Support, tolerance: number, simplex: Simplex): boolean;
/** {@link penetrationDepthStepEPA} with the tolerance of the collide settings, see stepSupportsGJK */
export declare function stepSupportsEPA(out: PenetrationDepth, supportAIncludingRadius: Support, supportBIncludingRadius: Support, simplex: Simplex, settings: CollideShapeSettings): boolean;
export declare function penetrationCastShape(out: GjkCastShapeResult, transformAtoB: Mat4, shapeASupport: Support, shapeBSupport: Support, displacement: Vec3, collisionTolerance: number, penetrationTolerance: number, convexRadiusA: number, convexRadiusB: number, maxLambda: number, returnDeepestPoint: boolean): void;
/**
 * {@link penetrationCastShape} with its numbers in a list: collision tolerance, convex radius of A, convex radius of B, max
 * lambda and penetration tolerance. it is too large to be inlined, and v8 allocates a heap number for each fractional
 * argument of such a call
 */
export declare function penetrationCastShapeWithLimits(out: GjkCastShapeResult, transformAtoB: Mat4, shapeASupport: Support, shapeBSupport: Support, displacement: Vec3, limits: number[], returnDeepestPoint: boolean): void;
