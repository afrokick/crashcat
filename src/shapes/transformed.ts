import { mat4, type Quat, quat, type Vec3, vec3 } from 'math';
import { type Box3, box3 } from 'math/shapes';
import type { MassProperties } from '../body/mass-properties';
import * as massProperties from '../body/mass-properties';
import type { CastRayCollector, CastRaySettings } from '../collision/cast-ray-vs-shape';
import type { CastShapeCollector, CastShapeSettings } from '../collision/cast-shape-vs-shape';
import type { CollidePointCollector, CollidePointSettings } from '../collision/collide-point-vs-shape';
import type { CollideShapeCollector, CollideShapeSettings } from '../collision/collide-shape-vs-shape';
import { collidePlaced, type Placements, placedCollideFn } from '../collision/placed-collide';
import {
    castPlacedRay,
    collidePlacedPoint,
    PLACED_QUERY,
    type PlacedQuery,
    placedCastRayFn,
    placedCollidePointFn,
} from '../collision/placed-query';
import {
    type CastRayVsShapeFn,
    type CollidePointVsShapeFn,
    type CollideShapeVsShapeFn,
    collisionDispatch,
    defineShape,
    type GetLeafShapeResult,
    type GetSubShapeTransformedShapeResult,
    getShapeInnerRadius,
    type Shape,
    ShapeType,
    type SupportingFaceResult,
    type SurfaceNormalResult,
    setCastShapeFn,
    setCollideShapeFn,
    shapeDefs,
    transformScale,
} from './shapes';

/** settings for creating a transformed shape */
export type TransformedShapeSettings = {
    shape: Shape;
    position: Vec3;
    quaternion: Quat;
};

/** transformed shape - applies a rigid transform to an inner shape */
export type TransformedShape = {
    type: ShapeType.TRANSFORMED;
    shape: Shape;
    position: Vec3;
    quaternion: Quat;
    aabb: Box3;
    centerOfMass: Vec3;
    volume: number;
};

/** create a transformed shape */
export function create(o: TransformedShapeSettings): TransformedShape {
    const shape: TransformedShape = {
        type: ShapeType.TRANSFORMED,
        shape: o.shape,
        position: o.position,
        quaternion: o.quaternion,
        aabb: box3.create(),
        centerOfMass: vec3.create(),
        volume: 0,
    };

    update(shape);

    return shape;
}

function computeTransformedVolume(shape: TransformedShape): number {
    // translation and rotation don't affect volume
    return shape.shape.volume;
}

const _computeTransformedLocalBounds_corner = /* @__PURE__ */ vec3.create();

function computeTransformedLocalBounds(out: Box3, shape: TransformedShape): void {
    // start with empty bounds
    box3.empty(out);

    const childAABB = shape.shape.aabb;
    const minX = childAABB[0],
        minY = childAABB[1],
        minZ = childAABB[2];
    const maxX = childAABB[3],
        maxY = childAABB[4],
        maxZ = childAABB[5];

    // transform all 8 corners of the child AABB
    for (let x = 0; x < 2; x++) {
        for (let y = 0; y < 2; y++) {
            for (let z = 0; z < 2; z++) {
                _computeTransformedLocalBounds_corner[0] = x === 0 ? minX : maxX;
                _computeTransformedLocalBounds_corner[1] = y === 0 ? minY : maxY;
                _computeTransformedLocalBounds_corner[2] = z === 0 ? minZ : maxZ;

                // rotate and translate corner
                vec3.transformQuat(
                    _computeTransformedLocalBounds_corner,
                    _computeTransformedLocalBounds_corner,
                    shape.quaternion,
                );
                vec3.add(_computeTransformedLocalBounds_corner, _computeTransformedLocalBounds_corner, shape.position);

                // expand transformed AABB
                box3.expandByPoint(out, out, _computeTransformedLocalBounds_corner);
            }
        }
    }
}

function computeTransformedCenterOfMass(out: Vec3, shape: TransformedShape): void {
    // get the inner shape's center of mass
    vec3.copy(out, shape.shape.centerOfMass);
    // rotate by quaternion
    vec3.transformQuat(out, out, shape.quaternion);
    // add translation
    vec3.add(out, out, shape.position);
}

/** updates a transformed shape after it's properties have changed */
export function update(shape: TransformedShape): void {
    computeTransformedLocalBounds(shape.aabb, shape);
    computeTransformedCenterOfMass(shape.centerOfMass, shape);
    shape.volume = computeTransformedVolume(shape);
}

const _rotationMat = /* @__PURE__ */ mat4.create();
const _childMassProperties = /* @__PURE__ */ massProperties.create();

const _surfaceNormal_invRotation = /* @__PURE__ */ quat.create();

const _supportingFace_localDirection = /* @__PURE__ */ vec3.create();
const _supportingFace_shapeMat4 = /* @__PURE__ */ mat4.create();
const _supportingFace_scaledPosition = /* @__PURE__ */ vec3.create();
const _subShapeTransformedShape_position = /* @__PURE__ */ vec3.create();

/** the scale the inner shape is dispatched with, see transformScale */
const _innerScale = /* @__PURE__ */ vec3.create();

const castRayVsTransformed: CastRayVsShapeFn<TransformedShape> = /* @__PURE__ */ placedCastRayFn(castRayVsTransformedPlaced);
const collidePointVsTransformed: CollidePointVsShapeFn<TransformedShape> =
    /* @__PURE__ */ placedCollidePointFn(collidePointVsTransformedPlaced);

export const def = /* @__PURE__ */ (() =>
    /* @__PURE__ */ defineShape<TransformedShape>({
        type: ShapeType.TRANSFORMED,
        computeMassProperties,
        getSurfaceNormal,
        getSupportingFace,
        getMaterial,
        getInnerRadius,
        getLeafShape,
        getSubShapeTransformedShape,
        castRay: castRayVsTransformed,
        collidePoint: collidePointVsTransformed,
        register: () => {
            for (const shapeDef of Object.values(shapeDefs)) {
                setCollideShapeFn(ShapeType.TRANSFORMED, shapeDef.type, collideTransformedVsShape);
                setCollideShapeFn(shapeDef.type, ShapeType.TRANSFORMED, collideShapeVsTransformed);

                setCastShapeFn(ShapeType.TRANSFORMED, shapeDef.type, castTransformedVsShape);
                setCastShapeFn(shapeDef.type, ShapeType.TRANSFORMED, castShapeVsTransformed);
            }
        },
    }))();

function computeMassProperties(out: MassProperties, shape: TransformedShape): void {
    // only rotates the inertia (translation doesn't affect inertia about center of mass)
    const shapeDef = shapeDefs[shape.shape.type];
    shapeDef.computeMassProperties(_childMassProperties, shape.shape);

    // convert quaternion to rotation matrix
    mat4.fromQuat(_rotationMat, shape.quaternion);

    // only apply rotation to inertia
    massProperties.rotate(out, _childMassProperties, _rotationMat);
}

function getMaterial(shape: TransformedShape, subShapeId: number): number {
    return shapeDefs[shape.shape.type].getMaterial(shape.shape, subShapeId);
}

function getSurfaceNormal(ioResult: SurfaceNormalResult, shape: TransformedShape, subShapeId: number): void {
    // transform surface position to the inner shape's local space
    vec3.subtract(ioResult.position, ioResult.position, shape.position);
    const invRotation = quat.conjugate(_surfaceNormal_invRotation, shape.quaternion);
    vec3.transformQuat(ioResult.position, ioResult.position, invRotation);

    // get normal from inner shape in its local space
    shapeDefs[shape.shape.type].getSurfaceNormal(ioResult, shape.shape, subShapeId);

    // the normal comes back in the inner shape's local space; this shape's rotation alone takes it out
    vec3.transformQuat(ioResult.normal, ioResult.normal, shape.quaternion);
}
function getSupportingFace(ioResult: SupportingFaceResult, direction: Vec3, shape: TransformedShape, subShapeId: number): void {
    // build shape's local transform matrix (position + quaternion). the transform carries no scale, so the
    // position is scaled here
    vec3.multiply(_supportingFace_scaledPosition, shape.position, ioResult.scale);
    const shapeMat4 = mat4.fromRotationTranslation(_supportingFace_shapeMat4, shape.quaternion, _supportingFace_scaledPosition);

    // accumulate transform: ioResult.transform = ioResult.transform * shapeMat4
    mat4.multiply(ioResult.transform, ioResult.transform, shapeMat4);

    // transform direction to local space using transposed rotation (inverse)
    // for a rotation matrix, inverse is transpose
    mat4.multiply3x3TransposedVec(_supportingFace_localDirection, shapeMat4, direction);

    // the inner shape sees the scale in its own space
    transformScale(ioResult.scale, shape.quaternion, ioResult.scale[0], ioResult.scale[1], ioResult.scale[2]);

    // compute face in local space - pass SubShapeID unchanged (decorator shapes don't consume bits)
    shapeDefs[shape.shape.type].getSupportingFace(ioResult, _supportingFace_localDirection, shape.shape, subShapeId);
}

function getInnerRadius(shape: TransformedShape): number {
    return getShapeInnerRadius(shape.shape);
}

function getLeafShape(out: GetLeafShapeResult, shape: TransformedShape, subShapeId: number): void {
    // pass through to inner shape
    const innerShapeDef = shapeDefs[shape.shape.type];
    innerShapeDef.getLeafShape(out, shape.shape, subShapeId);
}
function getSubShapeTransformedShape(
    outResult: GetSubShapeTransformedShapeResult,
    shape: TransformedShape,
    subShapeId: number,
): void {
    // apply decorated transform: pos = pos + rotate(rot, scale * shapePos), rot = rot * shapeRot
    const position = _subShapeTransformedShape_position;
    vec3.multiply(position, shape.position, outResult.scale);
    vec3.transformQuat(position, position, outResult.rotation);
    vec3.add(outResult.position, outResult.position, position);
    quat.multiply(outResult.rotation, outResult.rotation, shape.quaternion);
    transformScale(outResult.scale, shape.quaternion, outResult.scale[0], outResult.scale[1], outResult.scale[2]);

    // pass through to inner shape
    const innerShapeDef = shapeDefs[shape.shape.type];
    innerShapeDef.getSubShapeTransformedShape(outResult, shape.shape, subShapeId);
}

/* cast ray */

const _castRayVsTransformed_pos = /* @__PURE__ */ vec3.create();
const _castRayVsTransformed_quat = /* @__PURE__ */ quat.create();
const _castRayVsTransformed_worldPos = /* @__PURE__ */ vec3.create();
const _castRayVsTransformed_worldQuat = /* @__PURE__ */ quat.create();
const _castRayVsTransformed_rayOriginLocal = /* @__PURE__ */ vec3.create();
const _castRayVsTransformed_rayDirectionLocal = /* @__PURE__ */ vec3.create();
const _castRayVsTransformed_invQuat = /* @__PURE__ */ quat.create();

function castRayVsTransformedPlaced(
    collector: CastRayCollector,
    settings: CastRaySettings,
    shape: TransformedShape,
    ray: PlacedQuery,
): void {
    // biome-ignore format: pretty
    const posX = ray[2], posY = ray[3], posZ = ray[4];
    // biome-ignore format: pretty
    const quatX = ray[5], quatY = ray[6], quatZ = ray[7], quatW = ray[8];
    // biome-ignore format: pretty
    const scaleX = ray[9], scaleY = ray[10], scaleZ = ray[11];
    // biome-ignore format: pretty
    const originX = ray[12], originY = ray[13], originZ = ray[14];
    // biome-ignore format: pretty
    const directionX = ray[15], directionY = ray[16], directionZ = ray[17];

    const transformedShape = shape as TransformedShape;

    vec3.set(_castRayVsTransformed_pos, posX, posY, posZ);
    quat.set(_castRayVsTransformed_quat, quatX, quatY, quatZ, quatW);

    // accumulate transform: world = parent * child
    quat.multiply(_castRayVsTransformed_worldQuat, _castRayVsTransformed_quat, transformedShape.quaternion);
    vec3.set(
        _castRayVsTransformed_worldPos,
        transformedShape.position[0] * scaleX,
        transformedShape.position[1] * scaleY,
        transformedShape.position[2] * scaleZ,
    );
    vec3.transformQuat(_castRayVsTransformed_worldPos, _castRayVsTransformed_worldPos, _castRayVsTransformed_quat);
    vec3.add(_castRayVsTransformed_worldPos, _castRayVsTransformed_worldPos, _castRayVsTransformed_pos);

    // transform ray from world space to decorated shape's local space
    // first, compute inverse quaternion
    quat.conjugate(_castRayVsTransformed_invQuat, _castRayVsTransformed_worldQuat);

    // set ray origin from parameters
    vec3.set(_castRayVsTransformed_rayOriginLocal, originX, originY, originZ);
    // transform ray origin: (origin - position) rotated by inverse quaternion
    vec3.subtract(_castRayVsTransformed_rayOriginLocal, _castRayVsTransformed_rayOriginLocal, _castRayVsTransformed_worldPos);
    vec3.transformQuat(_castRayVsTransformed_rayOriginLocal, _castRayVsTransformed_rayOriginLocal, _castRayVsTransformed_invQuat);

    // set ray direction from parameters
    vec3.set(_castRayVsTransformed_rayDirectionLocal, directionX, directionY, directionZ);
    // transform ray direction: direction rotated by inverse quaternion
    vec3.transformQuat(
        _castRayVsTransformed_rayDirectionLocal,
        _castRayVsTransformed_rayDirectionLocal,
        _castRayVsTransformed_invQuat,
    );

    // cast against the inner shape, whose space the ray is in
    const innerScale = transformScale(_innerScale, transformedShape.quaternion, scaleX, scaleY, scaleZ);
    ray[2] = 0;
    ray[3] = 0;
    ray[4] = 0;
    ray[5] = 0;
    ray[6] = 0;
    ray[7] = 0;
    ray[8] = 1;
    ray[9] = innerScale[0];
    ray[10] = innerScale[1];
    ray[11] = innerScale[2];
    ray[PLACED_QUERY] = _castRayVsTransformed_rayOriginLocal[0];
    ray[PLACED_QUERY + 1] = _castRayVsTransformed_rayOriginLocal[1];
    ray[PLACED_QUERY + 2] = _castRayVsTransformed_rayOriginLocal[2];
    ray[PLACED_QUERY + 3] = _castRayVsTransformed_rayDirectionLocal[0];
    ray[PLACED_QUERY + 4] = _castRayVsTransformed_rayDirectionLocal[1];
    ray[PLACED_QUERY + 5] = _castRayVsTransformed_rayDirectionLocal[2];
    castPlacedRay(collector, settings, transformedShape.shape, ray);
}

/* collide point */

const _collidePointVsTransformed_posB = /* @__PURE__ */ vec3.create();
const _collidePointVsTransformed_quatB = /* @__PURE__ */ quat.create();
const _collidePointVsTransformed_transformedTranslation = /* @__PURE__ */ vec3.create();
const _collidePointVsTransformed_worldPos = /* @__PURE__ */ vec3.create();
const _collidePointVsTransformed_worldRot = /* @__PURE__ */ quat.create();

function collidePointVsTransformedPlaced(
    collector: CollidePointCollector,
    settings: CollidePointSettings,
    shapeB: TransformedShape,
    point: PlacedQuery,
): void {
    // biome-ignore format: pretty
    const posBX = point[2], posBY = point[3], posBZ = point[4];
    // biome-ignore format: pretty
    const quatBX = point[5], quatBY = point[6], quatBZ = point[7], quatBW = point[8];
    // biome-ignore format: pretty
    const scaleBX = point[9], scaleBY = point[10], scaleBZ = point[11];

    const transformed = shapeB as TransformedShape;

    vec3.set(_collidePointVsTransformed_posB, posBX, posBY, posBZ);
    quat.set(_collidePointVsTransformed_quatB, quatBX, quatBY, quatBZ, quatBW);

    // accumulate transform
    vec3.set(
        _collidePointVsTransformed_transformedTranslation,
        transformed.position[0] * scaleBX,
        transformed.position[1] * scaleBY,
        transformed.position[2] * scaleBZ,
    );
    vec3.transformQuat(
        _collidePointVsTransformed_transformedTranslation,
        _collidePointVsTransformed_transformedTranslation,
        _collidePointVsTransformed_quatB,
    );
    vec3.add(
        _collidePointVsTransformed_worldPos,
        _collidePointVsTransformed_posB,
        _collidePointVsTransformed_transformedTranslation,
    );
    quat.multiply(_collidePointVsTransformed_worldRot, _collidePointVsTransformed_quatB, transformed.quaternion);
    const innerScale = transformScale(_innerScale, transformed.quaternion, scaleBX, scaleBY, scaleBZ);

    // the sub shape id and the point are the inner shape's too
    point[2] = _collidePointVsTransformed_worldPos[0];
    point[3] = _collidePointVsTransformed_worldPos[1];
    point[4] = _collidePointVsTransformed_worldPos[2];
    point[5] = _collidePointVsTransformed_worldRot[0];
    point[6] = _collidePointVsTransformed_worldRot[1];
    point[7] = _collidePointVsTransformed_worldRot[2];
    point[8] = _collidePointVsTransformed_worldRot[3];
    point[9] = innerScale[0];
    point[10] = innerScale[1];
    point[11] = innerScale[2];
    collidePlacedPoint(collector, settings, transformed.shape, point);
}

/* collide shape */

const _collideTransformedVsShape_posA = /* @__PURE__ */ vec3.create();
const _collideTransformedVsShape_quatA = /* @__PURE__ */ quat.create();
const _collideTransformedVsShape_transformedTranslation = /* @__PURE__ */ vec3.create();
const _collideTransformedVsShape_worldPos = /* @__PURE__ */ vec3.create();
const _collideTransformedVsShape_worldRot = /* @__PURE__ */ quat.create();

function collideTransformedVsShapePlaced(
    collector: CollideShapeCollector,
    settings: CollideShapeSettings,
    shapeA: Shape,
    shapeB: Shape,
    placements: Placements,
): void {
    // biome-ignore format: pretty
    const posAX = placements[2], posAY = placements[3], posAZ = placements[4];
    // biome-ignore format: pretty
    const quatAX = placements[5], quatAY = placements[6], quatAZ = placements[7], quatAW = placements[8];
    // biome-ignore format: pretty
    const scaleAX = placements[9], scaleAY = placements[10], scaleAZ = placements[11];

    const transformed = shapeA as TransformedShape;

    _collideTransformedVsShape_posA[0] = posAX;
    _collideTransformedVsShape_posA[1] = posAY;
    _collideTransformedVsShape_posA[2] = posAZ;
    _collideTransformedVsShape_quatA[0] = quatAX;
    _collideTransformedVsShape_quatA[1] = quatAY;
    _collideTransformedVsShape_quatA[2] = quatAZ;
    _collideTransformedVsShape_quatA[3] = quatAW;

    // accumulate transform
    _collideTransformedVsShape_transformedTranslation[0] = transformed.position[0] * scaleAX;
    _collideTransformedVsShape_transformedTranslation[1] = transformed.position[1] * scaleAY;
    _collideTransformedVsShape_transformedTranslation[2] = transformed.position[2] * scaleAZ;
    vec3.transformQuat(
        _collideTransformedVsShape_transformedTranslation,
        _collideTransformedVsShape_transformedTranslation,
        _collideTransformedVsShape_quatA,
    );
    vec3.add(
        _collideTransformedVsShape_worldPos,
        _collideTransformedVsShape_posA,
        _collideTransformedVsShape_transformedTranslation,
    );
    quat.multiply(_collideTransformedVsShape_worldRot, _collideTransformedVsShape_quatA, transformed.quaternion);
    const innerScale = transformScale(_innerScale, transformed.quaternion, scaleAX, scaleAY, scaleAZ);

    placements[2] = _collideTransformedVsShape_worldPos[0];
    placements[3] = _collideTransformedVsShape_worldPos[1];
    placements[4] = _collideTransformedVsShape_worldPos[2];
    placements[5] = _collideTransformedVsShape_worldRot[0];
    placements[6] = _collideTransformedVsShape_worldRot[1];
    placements[7] = _collideTransformedVsShape_worldRot[2];
    placements[8] = _collideTransformedVsShape_worldRot[3];
    placements[9] = innerScale[0];
    placements[10] = innerScale[1];
    placements[11] = innerScale[2];
    collidePlaced(collector, settings, transformed.shape, shapeB, placements);
}

const collideTransformedVsShape: CollideShapeVsShapeFn = /* @__PURE__ */ placedCollideFn(collideTransformedVsShapePlaced);

const _collideShapeVsTransformed_posB = /* @__PURE__ */ vec3.create();
const _collideShapeVsTransformed_quatB = /* @__PURE__ */ quat.create();
const _collideShapeVsTransformed_transformedTranslation = /* @__PURE__ */ vec3.create();
const _collideShapeVsTransformed_worldPos = /* @__PURE__ */ vec3.create();
const _collideShapeVsTransformed_worldRot = /* @__PURE__ */ quat.create();

function collideShapeVsTransformedPlaced(
    collector: CollideShapeCollector,
    settings: CollideShapeSettings,
    shapeA: Shape,
    shapeB: Shape,
    placements: Placements,
): void {
    // biome-ignore format: pretty
    const posBX = placements[14], posBY = placements[15], posBZ = placements[16];
    // biome-ignore format: pretty
    const quatBX = placements[17], quatBY = placements[18], quatBZ = placements[19], quatBW = placements[20];
    // biome-ignore format: pretty
    const scaleBX = placements[21], scaleBY = placements[22], scaleBZ = placements[23];

    const transformed = shapeB as TransformedShape;

    _collideShapeVsTransformed_posB[0] = posBX;
    _collideShapeVsTransformed_posB[1] = posBY;
    _collideShapeVsTransformed_posB[2] = posBZ;
    _collideShapeVsTransformed_quatB[0] = quatBX;
    _collideShapeVsTransformed_quatB[1] = quatBY;
    _collideShapeVsTransformed_quatB[2] = quatBZ;
    _collideShapeVsTransformed_quatB[3] = quatBW;

    // accumulate transform
    _collideShapeVsTransformed_transformedTranslation[0] = transformed.position[0] * scaleBX;
    _collideShapeVsTransformed_transformedTranslation[1] = transformed.position[1] * scaleBY;
    _collideShapeVsTransformed_transformedTranslation[2] = transformed.position[2] * scaleBZ;
    vec3.transformQuat(
        _collideShapeVsTransformed_transformedTranslation,
        _collideShapeVsTransformed_transformedTranslation,
        _collideShapeVsTransformed_quatB,
    );
    vec3.add(
        _collideShapeVsTransformed_worldPos,
        _collideShapeVsTransformed_posB,
        _collideShapeVsTransformed_transformedTranslation,
    );
    quat.multiply(_collideShapeVsTransformed_worldRot, _collideShapeVsTransformed_quatB, transformed.quaternion);
    const innerScale = transformScale(_innerScale, transformed.quaternion, scaleBX, scaleBY, scaleBZ);

    placements[14] = _collideShapeVsTransformed_worldPos[0];
    placements[15] = _collideShapeVsTransformed_worldPos[1];
    placements[16] = _collideShapeVsTransformed_worldPos[2];
    placements[17] = _collideShapeVsTransformed_worldRot[0];
    placements[18] = _collideShapeVsTransformed_worldRot[1];
    placements[19] = _collideShapeVsTransformed_worldRot[2];
    placements[20] = _collideShapeVsTransformed_worldRot[3];
    placements[21] = innerScale[0];
    placements[22] = innerScale[1];
    placements[23] = innerScale[2];
    collidePlaced(collector, settings, shapeA, transformed.shape, placements);
}

const collideShapeVsTransformed: CollideShapeVsShapeFn = /* @__PURE__ */ placedCollideFn(collideShapeVsTransformedPlaced);

/* cast shape */

const _castTransformedVsShape_castDecorated_temp = /* @__PURE__ */ vec3.create();
const _castTransformedVsShape_worldPos = /* @__PURE__ */ vec3.create();
const _castTransformedVsShape_worldRot = /* @__PURE__ */ quat.create();
const _castTransformedVsShape_posA = /* @__PURE__ */ vec3.create();
const _castTransformedVsShape_quatA = /* @__PURE__ */ quat.create();

function castTransformedVsShape(
    collector: CastShapeCollector,
    settings: CastShapeSettings,
    shapeA: Shape,
    subShapeIdA: number,
    subShapeIdBitsA: number,
    posAX: number,
    posAY: number,
    posAZ: number,
    quatAX: number,
    quatAY: number,
    quatAZ: number,
    quatAW: number,
    scaleAX: number,
    scaleAY: number,
    scaleAZ: number,
    dispAX: number,
    dispAY: number,
    dispAZ: number,
    shapeB: Shape,
    subShapeIdB: number,
    subShapeIdBitsB: number,
    posBX: number,
    posBY: number,
    posBZ: number,
    quatBX: number,
    quatBY: number,
    quatBZ: number,
    quatBW: number,
    scaleBX: number,
    scaleBY: number,
    scaleBZ: number,
): void {
    const transformed = shapeA as TransformedShape;

    vec3.set(_castTransformedVsShape_posA, posAX, posAY, posAZ);
    quat.set(_castTransformedVsShape_quatA, quatAX, quatAY, quatAZ, quatAW);

    // accumulate transform
    vec3.set(
        _castTransformedVsShape_castDecorated_temp,
        transformed.position[0] * scaleAX,
        transformed.position[1] * scaleAY,
        transformed.position[2] * scaleAZ,
    );
    vec3.transformQuat(
        _castTransformedVsShape_castDecorated_temp,
        _castTransformedVsShape_castDecorated_temp,
        _castTransformedVsShape_quatA,
    );
    vec3.add(_castTransformedVsShape_worldPos, _castTransformedVsShape_posA, _castTransformedVsShape_castDecorated_temp);

    quat.multiply(_castTransformedVsShape_worldRot, _castTransformedVsShape_quatA, transformed.quaternion);
    const innerScale = transformScale(_innerScale, transformed.quaternion, scaleAX, scaleAY, scaleAZ);

    const fn = collisionDispatch.castFns.get(transformed.shape.type)?.get(shapeB.type);

    if (!fn) return;

    fn(
        collector,
        settings,
        transformed.shape,
        subShapeIdA,
        subShapeIdBitsA,
        _castTransformedVsShape_worldPos[0],
        _castTransformedVsShape_worldPos[1],
        _castTransformedVsShape_worldPos[2],
        _castTransformedVsShape_worldRot[0],
        _castTransformedVsShape_worldRot[1],
        _castTransformedVsShape_worldRot[2],
        _castTransformedVsShape_worldRot[3],
        innerScale[0],
        innerScale[1],
        innerScale[2],
        dispAX,
        dispAY,
        dispAZ,
        shapeB,
        subShapeIdB,
        subShapeIdBitsB,
        posBX,
        posBY,
        posBZ,
        quatBX,
        quatBY,
        quatBZ,
        quatBW,
        scaleBX,
        scaleBY,
        scaleBZ,
    );
}

const _castShapeVsTransformed_castDecorated_temp = /* @__PURE__ */ vec3.create();
const _castShapeVsTransformed_worldPos = /* @__PURE__ */ vec3.create();
const _castShapeVsTransformed_worldRot = /* @__PURE__ */ quat.create();
const _castShapeVsTransformed_posB = /* @__PURE__ */ vec3.create();
const _castShapeVsTransformed_quatB = /* @__PURE__ */ quat.create();

function castShapeVsTransformed(
    collector: CastShapeCollector,
    settings: CastShapeSettings,
    shapeA: Shape,
    subShapeIdA: number,
    subShapeIdBitsA: number,
    posAX: number,
    posAY: number,
    posAZ: number,
    quatAX: number,
    quatAY: number,
    quatAZ: number,
    quatAW: number,
    scaleAX: number,
    scaleAY: number,
    scaleAZ: number,
    dispAX: number,
    dispAY: number,
    dispAZ: number,
    shapeB: Shape,
    subShapeIdB: number,
    subShapeIdBitsB: number,
    posBX: number,
    posBY: number,
    posBZ: number,
    quatBX: number,
    quatBY: number,
    quatBZ: number,
    quatBW: number,
    scaleBX: number,
    scaleBY: number,
    scaleBZ: number,
): void {
    const transformed = shapeB as TransformedShape;

    vec3.set(_castShapeVsTransformed_posB, posBX, posBY, posBZ);
    quat.set(_castShapeVsTransformed_quatB, quatBX, quatBY, quatBZ, quatBW);

    vec3.set(
        _castShapeVsTransformed_castDecorated_temp,
        transformed.position[0] * scaleBX,
        transformed.position[1] * scaleBY,
        transformed.position[2] * scaleBZ,
    );
    vec3.transformQuat(
        _castShapeVsTransformed_castDecorated_temp,
        _castShapeVsTransformed_castDecorated_temp,
        _castShapeVsTransformed_quatB,
    );
    vec3.add(_castShapeVsTransformed_worldPos, _castShapeVsTransformed_posB, _castShapeVsTransformed_castDecorated_temp);

    quat.multiply(_castShapeVsTransformed_worldRot, _castShapeVsTransformed_quatB, transformed.quaternion);
    const innerScale = transformScale(_innerScale, transformed.quaternion, scaleBX, scaleBY, scaleBZ);

    const fn = collisionDispatch.castFns.get(shapeA.type)?.get(transformed.shape.type);

    if (!fn) return;

    fn(
        collector,
        settings,
        shapeA,
        subShapeIdA,
        subShapeIdBitsA,
        posAX,
        posAY,
        posAZ,
        quatAX,
        quatAY,
        quatAZ,
        quatAW,
        scaleAX,
        scaleAY,
        scaleAZ,
        dispAX,
        dispAY,
        dispAZ,
        transformed.shape,
        subShapeIdB,
        subShapeIdBitsB,
        _castShapeVsTransformed_worldPos[0],
        _castShapeVsTransformed_worldPos[1],
        _castShapeVsTransformed_worldPos[2],
        _castShapeVsTransformed_worldRot[0],
        _castShapeVsTransformed_worldRot[1],
        _castShapeVsTransformed_worldRot[2],
        _castShapeVsTransformed_worldRot[3],
        innerScale[0],
        innerScale[1],
        innerScale[2],
    );
}
