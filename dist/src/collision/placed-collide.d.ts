import type { Quat, Vec3 } from 'math';
import type { RigidBody } from '../body/rigid-body.js';
import { type CollideShapeVsShapeFn, type Shape } from '../shapes/shapes.js';
import type { CollideShapeCollector, CollideShapeSettings } from './collide-shape-vs-shape.js';
/**
 * Where two shapes stand, as one flat list of numbers, 12 for shape a and then 12 for shape b:
 * sub shape id, sub shape id bits, position xyz, quaternion xyzw, scale xyz. A shape cast adds the displacement xyz of shape a.
 *
 * A {@link CollideShapeVsShapeFn} takes these as arguments. The handlers are called through a dispatch table, so v8 never
 * inlines them, and every fractional number passed to a call that is not inlined is a heap allocation: over twenty for
 * every pair of shapes and every level of a compound. Written into a list of numbers they cost nothing.
 *
 * There is one list, {@link placements}, and nested shapes write it again for their children. So a handler reads what it
 * needs into locals before it calls anything, and whoever dispatches writes all of it right before the call.
 */
export type Placements = number[];
/** index of shape b's numbers in a placements list */
export declare const PLACEMENT_B = 12;
/** index of a shape cast's displacement in a placements list */
export declare const PLACEMENT_DISPLACEMENT = 24;
/** the collide handler's form that takes the placements as a list */
export type PlacedCollideFn = (collector: CollideShapeCollector, settings: CollideShapeSettings, shapeA: Shape, shapeB: Shape, placements: Placements) => void;
export declare const placements: Placements;
/** the placed form of a handler, undefined for one that only takes numbers, such as a user's */
export declare function getPlacedCollideFn(fn: CollideShapeVsShapeFn): PlacedCollideFn | undefined;
/** the form of a placed handler to register in the dispatch table and to call with numbers */
export declare function placedCollideFn(placed: PlacedCollideFn): CollideShapeVsShapeFn;
/** collide two shapes standing at the placements with the handler registered for the pair, or do nothing if there is none */
export declare function collidePlaced(collector: CollideShapeCollector, settings: CollideShapeSettings, shapeA: Shape, shapeB: Shape, p: Placements): void;
/** read one shape's position, quaternion and scale into vectors. the shape's numbers start at `offset`: 0 or {@link PLACEMENT_B} */
export declare function readPlacement(position: Vec3, quaternion: Quat, scale: Vec3, p: Placements, offset: number): void;
/** write the placements of two bodies, each with its whole shape */
export declare function placeBodies(bodyA: RigidBody, bodyB: RigidBody): Placements;
/** write the placements of a whole shape on its own and of a body with its whole shape */
export declare function placeShapeAndBody(position: Vec3, quaternion: Quat, scale: Vec3, body: RigidBody): Placements;
