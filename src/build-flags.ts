/**
 * Parts of the library that selective registration cannot leave out, as they come with other shapes or with the step. A
 * bundler drops them when its `define` option replaces the global of the same name with `false`. Without that they are on.
 */
declare const __CRASHCAT_SHAPE_CASTS__: boolean | undefined;
declare const __CRASHCAT_SPHERE_HANDLERS__: boolean | undefined;

/**
 * Shape casts: the cast handlers of every shape and the continuous collision detection that runs on them. Without them
 * `castShape` and the character controller find nothing, and a body with `MotionQuality.LINEAR_CAST` moves as a discrete one.
 */
export const SHAPE_CASTS: boolean = typeof __CRASHCAT_SHAPE_CASTS__ === 'undefined' || __CRASHCAT_SHAPE_CASTS__;

/**
 * The handlers for a sphere against a box or a triangle mesh, which those two register. Without them a sphere collides
 * with both like any other convex shape, through gjk and epa, which is slower.
 */
export const SPHERE_HANDLERS: boolean = typeof __CRASHCAT_SPHERE_HANDLERS__ === 'undefined' || __CRASHCAT_SPHERE_HANDLERS__;
