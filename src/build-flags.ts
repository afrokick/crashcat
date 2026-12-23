/**
 * Parts of the library that selective registration cannot leave out, as they come with other shapes or with the step. A
 * bundler drops them when its `define` option replaces the global of the same name with `false`. Without that they are on.
 */
declare const __CRASHCAT_SHAPE_CASTS__: boolean | undefined;
declare const __CRASHCAT_SPHERE_HANDLERS__: boolean | undefined;

/**
 * Shape casts: the cast handlers of every shape and the continuous collision detection that runs on them. Without them
 * `castShape` finds nothing and a body with `MotionQuality.LINEAR_CAST` moves as a discrete one. The character controller
 * stands and walks, as that takes collide queries, but climbs no stairs, does not stick to the floor and passes through
 * things at speed. Whatever asks for a cast then says so once, see {@link warnWithoutCasts}.
 */
export const SHAPE_CASTS: boolean = typeof __CRASHCAT_SHAPE_CASTS__ === 'undefined' || __CRASHCAT_SHAPE_CASTS__;

/**
 * The handlers for a sphere against a box or a triangle mesh, which those two register. Without them a sphere collides
 * with both like any other convex shape, through gjk and epa, which is slower.
 */
export const SPHERE_HANDLERS: boolean = typeof __CRASHCAT_SPHERE_HANDLERS__ === 'undefined' || __CRASHCAT_SPHERE_HANDLERS__;

const warnings: string[] = [];

/**
 * Tells once per message that something needs the shape casts this build leaves out. It is a warning and not an error, as
 * the program can be right all the same: a custom shape may register a cast handler that nothing uses, and a character on
 * flat ground or a slow `LINEAR_CAST` body does without casts.
 */
export function warnWithoutCasts(message: string): void {
    if (warnings.includes(message)) return;
    warnings.push(message);
    console.warn(`crashcat: ${message}. This build has no shape casts (__CRASHCAT_SHAPE_CASTS__ is false).`);
}
