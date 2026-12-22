import { type Vec3 } from 'math';
import { type Box3 } from 'math/shapes';
import { type CollideShapeVsShapeFn, ShapeType } from './shapes.js';
/** settings for creating a sphere shape */
export type SphereShapeSettings = {
    /** the radius of the sphere */
    radius: number;
    /** @default 1000 @see DEFAULT_SHAPE_DENSITY */
    density?: number;
    /** material identifier @default -1 */
    materialId?: number;
};
/** sphere shape */
export type SphereShape = {
    type: ShapeType.SPHERE;
    /** the radius of the sphere */
    radius: number;
    /** the shape density */
    density: number;
    /** material identifier */
    materialId: number;
    /** shape local bounds */
    aabb: Box3;
    /** shape center of mass */
    centerOfMass: Vec3;
    /** shape volume */
    volume: number;
};
/** create a sphere shape */
export declare function create(o: SphereShapeSettings): SphereShape;
/** updates a sphere shape after it's properties have changed */
export declare function update(shape: SphereShape): void;
export declare const def: import("./shapes").ShapeDef<SphereShape>;
export declare const collideSphereVsSphere: CollideShapeVsShapeFn;
