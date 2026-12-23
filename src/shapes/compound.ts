import { mat3, mat4, type Quat, quat, type Vec3, vec3 } from 'math';
import { type Box3, box3 } from 'math/shapes';
import type { MassProperties } from '../body/mass-properties';
import * as massProperties from '../body/mass-properties';
import * as subShape from '../body/sub-shape';
import type { CastRayCollector, CastRaySettings } from '../collision/cast-ray-vs-shape';
import type { CastShapeCollector, CastShapeSettings } from '../collision/cast-shape-vs-shape';
import { FLT_MIN, rayFractionToBox3, safeReciprocal } from '../collision/cast-utils';
import type { CollidePointCollector, CollidePointSettings } from '../collision/collide-point-vs-shape';
import type { CollideShapeCollector, CollideShapeSettings } from '../collision/collide-shape-vs-shape';
import { collidePlaced, PLACEMENT_B, type Placements, placedCollideFn } from '../collision/placed-collide';
import {
    castPlacedRay,
    collidePlacedPoint,
    localPoint,
    localRay,
    PLACED_QUERY,
    type PlacedQuery,
    placedCastRayFn,
    placedCollidePointFn,
    placeSubShape,
} from '../collision/placed-query';
import { assert } from '../utils/assert';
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

export type CompoundShapeChild = {
    position: Vec3;
    quaternion: Quat;
    shape: Shape;
};

export type CompoundShape = {
    type: ShapeType.COMPOUND;
    children: CompoundShapeChild[];
    /** each child's bounds in the compound's unscaled space, 6 per child (min xyz, max xyz), for culling children against a query */
    childBounds: number[];
    aabb: Box3;
    centerOfMass: Vec3;
    volume: number;
};

export type CompoundShapeSettings = {
    children: CompoundShapeChild[];
};

export function create(o: CompoundShapeSettings): CompoundShape {
    assert(o.children.length > 0, 'CompoundShape must have at least one child');

    const shape: CompoundShape = {
        type: ShapeType.COMPOUND,
        children: o.children,
        childBounds: [],
        aabb: box3.create(),
        centerOfMass: vec3.create(),
        volume: 0,
    };

    update(shape);

    return shape;
}

function computeCompoundVolume(shape: CompoundShape): number {
    // sum volumes of all children
    let totalVolume = 0;
    for (const child of shape.children) {
        totalVolume += child.shape.volume;
    }
    return totalVolume;
}

const _computeCompoundLocalBounds_transformed = /* @__PURE__ */ vec3.create();

function computeCompoundLocalBounds(out: Box3, shape: CompoundShape): void {
    // start with empty bounds
    box3.empty(out);

    for (const child of shape.children) {
        // Transform child AABB corners by child position and rotation
        const childAABB = child.shape.aabb;
        const minX = childAABB[0],
            minY = childAABB[1],
            minZ = childAABB[2];
        const maxX = childAABB[3],
            maxY = childAABB[4],
            maxZ = childAABB[5];

        // Transform all 8 corners of the child AABB
        for (let x = 0; x < 2; x++) {
            for (let y = 0; y < 2; y++) {
                for (let z = 0; z < 2; z++) {
                    _computeCompoundLocalBounds_transformed[0] = x === 0 ? minX : maxX;
                    _computeCompoundLocalBounds_transformed[1] = y === 0 ? minY : maxY;
                    _computeCompoundLocalBounds_transformed[2] = z === 0 ? minZ : maxZ;

                    // Rotate and translate corner
                    vec3.transformQuat(
                        _computeCompoundLocalBounds_transformed,
                        _computeCompoundLocalBounds_transformed,
                        child.quaternion,
                    );
                    vec3.add(_computeCompoundLocalBounds_transformed, _computeCompoundLocalBounds_transformed, child.position);

                    // Expand compound AABB
                    box3.expandByPoint(out, out, _computeCompoundLocalBounds_transformed);
                }
            }
        }
    }
}

const _computeCompoundChildBounds_transform = /* @__PURE__ */ mat4.create();
const _computeCompoundChildBounds_bounds = /* @__PURE__ */ box3.create();

function computeCompoundChildBounds(out: number[], shape: CompoundShape): void {
    out.length = shape.children.length * 6;
    for (let childIndex = 0; childIndex < shape.children.length; childIndex++) {
        const child = shape.children[childIndex];
        const transform = mat4.fromRotationTranslation(_computeCompoundChildBounds_transform, child.quaternion, child.position);
        const bounds = box3.transformMat4(_computeCompoundChildBounds_bounds, child.shape.aabb, transform);
        const offset = childIndex * 6;
        for (let i = 0; i < 6; i++) {
            out[offset + i] = bounds[i];
        }
    }
}

/**
 * bring a box from the compound's scaled local space into its unscaled space, where the child bounds are.
 * a negative scale component swaps that axis' min and max, so they are re-ordered.
 */
function divideBoxByScale(box: Box3, scaleX: number, scaleY: number, scaleZ: number): void {
    if (scaleX === 1 && scaleY === 1 && scaleZ === 1) return;

    const x0 = box[0] / scaleX;
    const x1 = box[3] / scaleX;
    box[0] = x0 < x1 ? x0 : x1;
    box[3] = x0 < x1 ? x1 : x0;
    const y0 = box[1] / scaleY;
    const y1 = box[4] / scaleY;
    box[1] = y0 < y1 ? y0 : y1;
    box[4] = y0 < y1 ? y1 : y0;
    const z0 = box[2] / scaleZ;
    const z1 = box[5] / scaleZ;
    box[2] = z0 < z1 ? z0 : z1;
    box[5] = z0 < z1 ? z1 : z0;
}

const _boundsInCompoundSpace_invQuat = /* @__PURE__ */ quat.create();
const _boundsInCompoundSpace_localPos = /* @__PURE__ */ vec3.create();
const _boundsInCompoundSpace_localQuat = /* @__PURE__ */ quat.create();
const _boundsInCompoundSpace_scale = /* @__PURE__ */ vec3.create();
const _boundsInCompoundSpace_transform = /* @__PURE__ */ mat4.create();

/** boundsInCompoundSpace for placed shapes, the two given by the index of their numbers, grown by the max separation distance */
function placedBoundsInCompoundSpace(
    out: Box3,
    shape: Shape,
    placements: Placements,
    shapeIndex: number,
    compoundIndex: number,
    settings: CollideShapeSettings,
): void {
    const invQuat = _boundsInCompoundSpace_invQuat;
    invQuat[0] = -placements[compoundIndex + 5];
    invQuat[1] = -placements[compoundIndex + 6];
    invQuat[2] = -placements[compoundIndex + 7];
    invQuat[3] = placements[compoundIndex + 8];
    const localPos = _boundsInCompoundSpace_localPos;
    localPos[0] = placements[shapeIndex + 2] - placements[compoundIndex + 2];
    localPos[1] = placements[shapeIndex + 3] - placements[compoundIndex + 3];
    localPos[2] = placements[shapeIndex + 4] - placements[compoundIndex + 4];
    vec3.transformQuat(localPos, localPos, invQuat);
    const localQuat = _boundsInCompoundSpace_localQuat;
    localQuat[0] = placements[shapeIndex + 5];
    localQuat[1] = placements[shapeIndex + 6];
    localQuat[2] = placements[shapeIndex + 7];
    localQuat[3] = placements[shapeIndex + 8];
    quat.multiply(localQuat, invQuat, localQuat);
    const scale = _boundsInCompoundSpace_scale;
    scale[0] = placements[shapeIndex + 9];
    scale[1] = placements[shapeIndex + 10];
    scale[2] = placements[shapeIndex + 11];

    const transform = mat4.fromRotationTranslationScale(_boundsInCompoundSpace_transform, localQuat, localPos, scale);
    box3.transformMat4(out, shape.aabb, transform);
    const expand = settings.maxSeparationDistance;
    out[0] -= expand;
    out[1] -= expand;
    out[2] -= expand;
    out[3] += expand;
    out[4] += expand;
    out[5] += expand;
    divideBoxByScale(out, placements[compoundIndex + 9], placements[compoundIndex + 10], placements[compoundIndex + 11]);
}

/** the bounds of a posed shape in the unscaled space of a posed compound, grown by `expand` on every side */
function boundsInCompoundSpace(
    out: Box3,
    shape: Shape,
    posX: number,
    posY: number,
    posZ: number,
    quatX: number,
    quatY: number,
    quatZ: number,
    quatW: number,
    scaleX: number,
    scaleY: number,
    scaleZ: number,
    compoundPosX: number,
    compoundPosY: number,
    compoundPosZ: number,
    compoundQuatX: number,
    compoundQuatY: number,
    compoundQuatZ: number,
    compoundQuatW: number,
    compoundScaleX: number,
    compoundScaleY: number,
    compoundScaleZ: number,
    expand: number,
): void {
    const invQuat = quat.set(_boundsInCompoundSpace_invQuat, -compoundQuatX, -compoundQuatY, -compoundQuatZ, compoundQuatW);
    const localPos = vec3.set(_boundsInCompoundSpace_localPos, posX - compoundPosX, posY - compoundPosY, posZ - compoundPosZ);
    vec3.transformQuat(localPos, localPos, invQuat);
    const localQuat = quat.set(_boundsInCompoundSpace_localQuat, quatX, quatY, quatZ, quatW);
    quat.multiply(localQuat, invQuat, localQuat);
    const scale = vec3.set(_boundsInCompoundSpace_scale, scaleX, scaleY, scaleZ);

    const transform = mat4.fromRotationTranslationScale(_boundsInCompoundSpace_transform, localQuat, localPos, scale);
    box3.transformMat4(out, shape.aabb, transform);
    out[0] -= expand;
    out[1] -= expand;
    out[2] -= expand;
    out[3] += expand;
    out[4] += expand;
    out[5] += expand;
    divideBoxByScale(out, compoundScaleX, compoundScaleY, compoundScaleZ);
}

const _computeCompoundCenterOfMass_childCOM = /* @__PURE__ */ vec3.create();
const _computeCompoundCenterOfMass_worldChildCOM = /* @__PURE__ */ vec3.create();

function computeCompoundCenterOfMass(out: Vec3, shape: CompoundShape): void {
    // Compute weighted center of mass based on child mass and transforms
    vec3.zero(out);
    let totalMass = 0;

    const childMass = _computeCompoundMassProperties_childMass;

    for (const child of shape.children) {
        // Get child mass properties to weight COM calculation
        const shapeDef = shapeDefs[child.shape.type];
        shapeDef.computeMassProperties(childMass, child.shape);

        // Transform child COM to compound space:
        // worldChildCOM = child.position + rotate(child.quaternion, child.shape.centerOfMass)
        vec3.transformQuat(_computeCompoundCenterOfMass_childCOM, child.shape.centerOfMass, child.quaternion);
        vec3.add(_computeCompoundCenterOfMass_worldChildCOM, child.position, _computeCompoundCenterOfMass_childCOM);

        // Accumulate weighted position
        out[0] += _computeCompoundCenterOfMass_worldChildCOM[0] * childMass.mass;
        out[1] += _computeCompoundCenterOfMass_worldChildCOM[1] * childMass.mass;
        out[2] += _computeCompoundCenterOfMass_worldChildCOM[2] * childMass.mass;

        totalMass += childMass.mass;
    }

    // Divide by total mass to get weighted average
    if (totalMass > 0) {
        out[0] /= totalMass;
        out[1] /= totalMass;
        out[2] /= totalMass;
    }
}

/** updates a compound shape after it's properties have changed or children have changed */
export function update(shape: CompoundShape): void {
    computeCompoundChildBounds(shape.childBounds, shape);
    computeCompoundLocalBounds(shape.aabb, shape);
    computeCompoundCenterOfMass(shape.centerOfMass, shape);
    shape.volume = computeCompoundVolume(shape);
}

const _computeCompoundMassProperties_childMass = /* @__PURE__ */ massProperties.create();
const _computeCompoundMassProperties_childCOM = /* @__PURE__ */ vec3.create();
const _computeCompoundMassProperties_childCOMRelative = /* @__PURE__ */ vec3.create();
const _computeCompoundMassProperties_rotatedInertia = /* @__PURE__ */ massProperties.create();
const _computeCompoundMassProperties_childRotMat3 = /* @__PURE__ */ mat3.create();
const _computeCompoundMassProperties_childRotMat4 = /* @__PURE__ */ mat4.create();

const _getSurfaceNormal_invRotation = /* @__PURE__ */ quat.create();

const _subShapeIdPopResult = /* @__PURE__ */ subShape.popResult();

const _getSupportingFace_childTransform = /* @__PURE__ */ mat4.create();
const _getSupportingFace_scaledPosition = /* @__PURE__ */ vec3.create();
const _getSupportingFace_localDirection = /* @__PURE__ */ vec3.create();

const _getSubShapeTransformedShape_childPosition = /* @__PURE__ */ vec3.create();

const castRayVsCompound: CastRayVsShapeFn<CompoundShape> = /* @__PURE__ */ placedCastRayFn(castRayVsCompoundPlaced);
const collidePointVsCompound: CollidePointVsShapeFn<CompoundShape> =
    /* @__PURE__ */ placedCollidePointFn(collidePointVsCompoundPlaced);

export const def = /* @__PURE__ */ (() =>
    /* @__PURE__ */ defineShape<CompoundShape>({
        type: ShapeType.COMPOUND,
        computeMassProperties,
        getSurfaceNormal,
        getSupportingFace,
        getMaterial,
        getInnerRadius,
        getLeafShape,
        getSubShapeTransformedShape,
        castRay: castRayVsCompound,
        collidePoint: collidePointVsCompound,
        register: () => {
            for (const shapeDef of Object.values(shapeDefs)) {
                setCollideShapeFn(ShapeType.COMPOUND, shapeDef.type, collideCompoundVsShape);
                setCollideShapeFn(shapeDef.type, ShapeType.COMPOUND, collideShapeVsCompound);

                setCastShapeFn(ShapeType.COMPOUND, shapeDef.type, castCompoundVsShape);
                setCastShapeFn(shapeDef.type, ShapeType.COMPOUND, castShapeVsCompound);
            }
        },
    }))();

function computeMassProperties(out: MassProperties, shape: CompoundShape): void {
    out.mass = 0;

    // initialize inertia to zero
    for (let i = 0; i < 16; i++) {
        out.inertia[i] = 0;
    }

    if (shape.children.length === 0) {
        out.inertia[15] = 1.0;
        return;
    }

    const childMass = _computeCompoundMassProperties_childMass;
    const rotatedInertia = _computeCompoundMassProperties_rotatedInertia;
    const childRotMat3 = _computeCompoundMassProperties_childRotMat3;
    const childRotMat4 = _computeCompoundMassProperties_childRotMat4;

    // accumulate mass properties from all children with proper transforms
    for (const child of shape.children) {
        // get child mass properties
        const shapeDef = shapeDefs[child.shape.type];
        shapeDef.computeMassProperties(childMass, child.shape);

        // calculate child COM position relative to compound COM:
        vec3.transformQuat(_computeCompoundMassProperties_childCOM, child.shape.centerOfMass, child.quaternion);
        vec3.add(_computeCompoundMassProperties_childCOM, _computeCompoundMassProperties_childCOM, child.position);
        vec3.subtract(
            _computeCompoundMassProperties_childCOMRelative,
            _computeCompoundMassProperties_childCOM,
            shape.centerOfMass,
        );

        // accumulate mass
        out.mass += childMass.mass;

        // transform child inertia to compound space:
        // 1. convert child rotation to mat4
        mat3.fromQuat(childRotMat3, child.quaternion);
        mat4.identity(childRotMat4);
        for (let i = 0; i < 3; i++) {
            for (let j = 0; j < 3; j++) {
                childRotMat4[i + j * 4] = childRotMat3[i + j * 3];
            }
        }

        // 2. rotate inertia by child rotation
        massProperties.rotate(rotatedInertia, childMass, childRotMat4);

        // 3. apply parallel axis theorem to translate inertia
        massProperties.translate(rotatedInertia, rotatedInertia, _computeCompoundMassProperties_childCOMRelative);

        // add to compound inertia
        for (let i = 0; i < 15; i++) {
            out.inertia[i] += rotatedInertia.inertia[i];
        }
    }

    out.inertia[15] = 1.0;
}

function getMaterial(shape: CompoundShape, subShapeId: number): number {
    subShape.popIndex(_subShapeIdPopResult, subShapeId, shape.children.length);
    const childIndex = _subShapeIdPopResult.value;
    assert(childIndex < shape.children.length, 'Invalid SubShapeID for CompoundShape');
    const child = shape.children[childIndex].shape;
    return shapeDefs[child.type].getMaterial(child, _subShapeIdPopResult.remainder);
}

function getSurfaceNormal(ioResult: SurfaceNormalResult, shape: CompoundShape, subShapeId: number): void {
    subShape.popIndex(_subShapeIdPopResult, subShapeId, shape.children.length);

    const childIndex = _subShapeIdPopResult.value;
    const remainder = _subShapeIdPopResult.remainder;

    if (childIndex < 0 || childIndex >= shape.children.length) {
        assert(false, 'Invalid SubShapeID for CompoundShape');
        return;
    }

    const child = shape.children[childIndex];

    // transform surface position to the child's local space
    vec3.subtract(ioResult.position, ioResult.position, child.position);
    const invRotation = quat.conjugate(_getSurfaceNormal_invRotation, child.quaternion);
    vec3.transformQuat(ioResult.position, ioResult.position, invRotation);

    // get normal from child shape in its local space
    shapeDefs[child.shape.type].getSurfaceNormal(ioResult, child.shape, remainder);

    // the normal comes back in the child's local space; this child's rotation alone takes it to the compound's
    vec3.transformQuat(ioResult.normal, ioResult.normal, child.quaternion);
}

function getSupportingFace(ioResult: SupportingFaceResult, direction: Vec3, shape: CompoundShape, subShapeId: number): void {
    subShape.popIndex(_subShapeIdPopResult, subShapeId, shape.children.length);
    const childIndex = _subShapeIdPopResult.value;
    const remainder = _subShapeIdPopResult.remainder;

    if (childIndex < 0 || childIndex >= shape.children.length) {
        assert(false, 'Invalid SubShapeID for CompoundShape');
        return;
    }

    const child = shape.children[childIndex];

    // build child transform matrix and accumulate: transform = transform * childTransform.
    // the transform carries no scale, so the child's position is scaled here
    vec3.multiply(_getSupportingFace_scaledPosition, child.position, ioResult.scale);
    mat4.fromRotationTranslation(_getSupportingFace_childTransform, child.quaternion, _getSupportingFace_scaledPosition);
    mat4.multiply(ioResult.transform, ioResult.transform, _getSupportingFace_childTransform);

    // transform direction to child local space using inverse child rotation
    // inverse rotation = conjugate for unit quaternions, same as transposed 3x3 portion
    mat4.multiply3x3TransposedVec(_getSupportingFace_localDirection, _getSupportingFace_childTransform, direction);

    // the child sees the scale in its own space
    transformScale(ioResult.scale, child.quaternion, ioResult.scale[0], ioResult.scale[1], ioResult.scale[2]);

    shapeDefs[child.shape.type].getSupportingFace(ioResult, _getSupportingFace_localDirection, child.shape, remainder);
}

function getInnerRadius(shape: CompoundShape): number {
    let innerRadius = Number.MAX_VALUE;
    for (const child of shape.children) {
        innerRadius = Math.min(innerRadius, getShapeInnerRadius(child.shape));
    }
    return innerRadius;
}

function getLeafShape(out: GetLeafShapeResult, shape: CompoundShape, subShapeId: number): void {
    // navigate to child shape
    subShape.popIndex(_subShapeIdPopResult, subShapeId, shape.children.length);
    if (_subShapeIdPopResult.value >= shape.children.length) {
        // no longer a valid index
        out.shape = null;
        out.remainder = subShape.EMPTY_SUB_SHAPE_ID;
        return;
    }

    const childShape = shape.children[_subShapeIdPopResult.value].shape;

    // get leaf shape from child
    const childShapeDef = shapeDefs[childShape.type];
    childShapeDef.getLeafShape(out, childShape, _subShapeIdPopResult.remainder);
}

function getSubShapeTransformedShape(out: GetSubShapeTransformedShapeResult, shape: CompoundShape, subShapeId: number): void {
    // navigate to child shape
    subShape.popIndex(_subShapeIdPopResult, subShapeId, shape.children.length);
    assert(_subShapeIdPopResult.value < shape.children.length, 'Invalid SubShapeID for CompoundShape');
    const child = shape.children[_subShapeIdPopResult.value];

    // apply child's transform: pos = pos + rotate(rot, scale * childPos), rot = rot * childRot
    const childPosition = _getSubShapeTransformedShape_childPosition;
    vec3.multiply(childPosition, child.position, out.scale);
    vec3.transformQuat(childPosition, childPosition, out.rotation);
    vec3.add(out.position, out.position, childPosition);
    quat.multiply(out.rotation, out.rotation, child.quaternion);
    transformScale(out.scale, child.quaternion, out.scale[0], out.scale[1], out.scale[2]);

    // recursively get transformed shape from child
    const childShapeDef = shapeDefs[child.shape.type];
    childShapeDef.getSubShapeTransformedShape(out, child.shape, _subShapeIdPopResult.remainder);
}

/** the scale a child is dispatched with, see transformScale */
const _childScale = /* @__PURE__ */ vec3.create();

/* cast ray */

const _castRayVsCompound_pos = /* @__PURE__ */ vec3.create();
const _castRayVsCompound_quat = /* @__PURE__ */ quat.create();
const _castRayVsCompound_worldPos = /* @__PURE__ */ vec3.create();
const _castRayVsCompound_worldRot = /* @__PURE__ */ quat.create();
const _castRayVsCompound_transformedTranslation = /* @__PURE__ */ vec3.create();
const _castRayVsCompound_subShapeIdBuilder = /* @__PURE__ */ subShape.builder();
const _castRayVsCompound_localOrigin = /* @__PURE__ */ vec3.create();
const _castRayVsCompound_localDirection = /* @__PURE__ */ vec3.create();

function castRayVsCompoundPlaced(
    collector: CastRayCollector,
    settings: CastRaySettings,
    shape: CompoundShape,
    ray: PlacedQuery,
): void {
    // biome-ignore format: pretty
    const subShapeId = ray[0], subShapeIdBits = ray[1];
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
    const length = ray[18];

    // the ray in the compound's unscaled space, where the child bounds are
    const localOrigin = _castRayVsCompound_localOrigin;
    const localDirection = _castRayVsCompound_localDirection;
    localRay(localOrigin, localDirection, ray);
    const localOriginX = localOrigin[0] / scaleX;
    const localOriginY = localOrigin[1] / scaleY;
    const localOriginZ = localOrigin[2] / scaleZ;
    const invDispX = safeReciprocal((localDirection[0] / scaleX) * length);
    const invDispY = safeReciprocal((localDirection[1] / scaleY) * length);
    const invDispZ = safeReciprocal((localDirection[2] / scaleZ) * length);
    const childBounds = shape.childBounds;

    for (let childIndex = 0; childIndex < shape.children.length; childIndex++) {
        if (collector.earlyOutFraction <= 0) {
            break;
        }

        // skip children the ray cannot reach before the closest hit so far
        const offset = childIndex * 6;
        // biome-ignore format: pretty
        const childFraction = rayFractionToBox3(
            localOriginX, localOriginY, localOriginZ,
            invDispX, invDispY, invDispZ,
            childBounds[offset], childBounds[offset + 1], childBounds[offset + 2],
            childBounds[offset + 3], childBounds[offset + 4], childBounds[offset + 5],
        );
        if (childFraction >= collector.earlyOutFraction) {
            continue;
        }

        const child = shape.children[childIndex];

        _castRayVsCompound_subShapeIdBuilder.value = subShapeId;
        _castRayVsCompound_subShapeIdBuilder.currentBit = subShapeIdBits;
        subShape.pushIndex(
            _castRayVsCompound_subShapeIdBuilder,
            _castRayVsCompound_subShapeIdBuilder,
            childIndex,
            shape.children.length,
        );

        // accumulate transform
        vec3.set(_castRayVsCompound_pos, posX, posY, posZ);
        _castRayVsCompound_quat[0] = quatX;
        _castRayVsCompound_quat[1] = quatY;
        _castRayVsCompound_quat[2] = quatZ;
        _castRayVsCompound_quat[3] = quatW;
        vec3.set(
            _castRayVsCompound_transformedTranslation,
            child.position[0] * scaleX,
            child.position[1] * scaleY,
            child.position[2] * scaleZ,
        );
        vec3.transformQuat(
            _castRayVsCompound_transformedTranslation,
            _castRayVsCompound_transformedTranslation,
            _castRayVsCompound_quat,
        );
        vec3.add(_castRayVsCompound_worldPos, _castRayVsCompound_pos, _castRayVsCompound_transformedTranslation);
        quat.multiply(_castRayVsCompound_worldRot, _castRayVsCompound_quat, child.quaternion);
        const childScale = transformScale(_childScale, child.quaternion, scaleX, scaleY, scaleZ);

        placeSubShape(
            ray,
            _castRayVsCompound_subShapeIdBuilder,
            _castRayVsCompound_worldPos,
            _castRayVsCompound_worldRot,
            childScale,
        );
        ray[PLACED_QUERY] = originX;
        ray[PLACED_QUERY + 1] = originY;
        ray[PLACED_QUERY + 2] = originZ;
        ray[PLACED_QUERY + 3] = directionX;
        ray[PLACED_QUERY + 4] = directionY;
        ray[PLACED_QUERY + 5] = directionZ;
        ray[PLACED_QUERY + 6] = length;
        castPlacedRay(collector, settings, child.shape, ray);
    }
}

/* collide point */

const _collidePointVsCompound_posB = /* @__PURE__ */ vec3.create();
const _collidePointVsCompound_quatB = /* @__PURE__ */ quat.create();
const _collidePointVsCompound_transformedTranslation = /* @__PURE__ */ vec3.create();
const _collidePointVsCompound_worldPos = /* @__PURE__ */ vec3.create();
const _collidePointVsCompound_worldRot = /* @__PURE__ */ quat.create();
const _collidePointVsCompound_subShapeIdBuilder = /* @__PURE__ */ subShape.builder();
const _collidePointVsCompound_localPoint = /* @__PURE__ */ vec3.create();

function collidePointVsCompoundPlaced(
    collector: CollidePointCollector,
    settings: CollidePointSettings,
    shapeB: CompoundShape,
    point: PlacedQuery,
): void {
    // biome-ignore format: pretty
    const subShapeIdB = point[0], subShapeIdBitsB = point[1];
    // biome-ignore format: pretty
    const posBX = point[2], posBY = point[3], posBZ = point[4];
    // biome-ignore format: pretty
    const quatBX = point[5], quatBY = point[6], quatBZ = point[7], quatBW = point[8];
    // biome-ignore format: pretty
    const scaleBX = point[9], scaleBY = point[10], scaleBZ = point[11];
    // biome-ignore format: pretty
    const pointX = point[12], pointY = point[13], pointZ = point[14];

    // the point in the compound's unscaled space, where the child bounds are
    const local = _collidePointVsCompound_localPoint;
    localPoint(local, point);
    const localPointX = local[0] / scaleBX;
    const localPointY = local[1] / scaleBY;
    const localPointZ = local[2] / scaleBZ;
    const childBounds = shapeB.childBounds;

    for (let childIndex = 0; childIndex < shapeB.children.length; childIndex++) {
        if (collector.shouldEarlyOut()) {
            break;
        }

        // skip children whose bounds do not hold the point
        const offset = childIndex * 6;
        if (
            localPointX < childBounds[offset] ||
            localPointY < childBounds[offset + 1] ||
            localPointZ < childBounds[offset + 2] ||
            localPointX > childBounds[offset + 3] ||
            localPointY > childBounds[offset + 4] ||
            localPointZ > childBounds[offset + 5]
        ) {
            continue;
        }

        const child = shapeB.children[childIndex];

        _collidePointVsCompound_subShapeIdBuilder.value = subShapeIdB;
        _collidePointVsCompound_subShapeIdBuilder.currentBit = subShapeIdBitsB;
        subShape.pushIndex(
            _collidePointVsCompound_subShapeIdBuilder,
            _collidePointVsCompound_subShapeIdBuilder,
            childIndex,
            shapeB.children.length,
        );

        // accumulate transform
        vec3.set(_collidePointVsCompound_posB, posBX, posBY, posBZ);
        _collidePointVsCompound_quatB[0] = quatBX;
        _collidePointVsCompound_quatB[1] = quatBY;
        _collidePointVsCompound_quatB[2] = quatBZ;
        _collidePointVsCompound_quatB[3] = quatBW;
        vec3.set(
            _collidePointVsCompound_transformedTranslation,
            child.position[0] * scaleBX,
            child.position[1] * scaleBY,
            child.position[2] * scaleBZ,
        );
        vec3.transformQuat(
            _collidePointVsCompound_transformedTranslation,
            _collidePointVsCompound_transformedTranslation,
            _collidePointVsCompound_quatB,
        );
        vec3.add(_collidePointVsCompound_worldPos, _collidePointVsCompound_posB, _collidePointVsCompound_transformedTranslation);
        quat.multiply(_collidePointVsCompound_worldRot, _collidePointVsCompound_quatB, child.quaternion);
        const childScale = transformScale(_childScale, child.quaternion, scaleBX, scaleBY, scaleBZ);

        placeSubShape(
            point,
            _collidePointVsCompound_subShapeIdBuilder,
            _collidePointVsCompound_worldPos,
            _collidePointVsCompound_worldRot,
            childScale,
        );
        point[PLACED_QUERY] = pointX;
        point[PLACED_QUERY + 1] = pointY;
        point[PLACED_QUERY + 2] = pointZ;
        collidePlacedPoint(collector, settings, child.shape, point);
    }
}

/* collide shape */

const _transformedTranslation = /* @__PURE__ */ vec3.create();
const _queryBounds = /* @__PURE__ */ box3.create();

function collideCompoundVsShapePlaced(
    collector: CollideShapeCollector,
    settings: CollideShapeSettings,
    shapeA: Shape,
    shapeB: Shape,
    placements: Placements,
): void {
    // biome-ignore format: pretty
    const subShapeIdA = placements[0], subShapeIdBitsA = placements[1];
    // biome-ignore format: pretty
    const posAX = placements[2], posAY = placements[3], posAZ = placements[4];
    // biome-ignore format: pretty
    const quatAX = placements[5], quatAY = placements[6], quatAZ = placements[7], quatAW = placements[8];
    // biome-ignore format: pretty
    const scaleAX = placements[9], scaleAY = placements[10], scaleAZ = placements[11];
    // biome-ignore format: pretty
    const subShapeIdB = placements[12], subShapeIdBitsB = placements[13];
    // biome-ignore format: pretty
    const posBX = placements[14], posBY = placements[15], posBZ = placements[16];
    // biome-ignore format: pretty
    const quatBX = placements[17], quatBY = placements[18], quatBZ = placements[19], quatBW = placements[20];
    // biome-ignore format: pretty
    const scaleBX = placements[21], scaleBY = placements[22], scaleBZ = placements[23];

    const compound = shapeA as CompoundShape;

    // b's bounds in a's unscaled space, held in locals as a nested compound rewrites the scratch
    const queryBounds = _queryBounds;
    placedBoundsInCompoundSpace(queryBounds, shapeB, placements, PLACEMENT_B, 0, settings);
    const queryMinX = queryBounds[0];
    const queryMinY = queryBounds[1];
    const queryMinZ = queryBounds[2];
    const queryMaxX = queryBounds[3];
    const queryMaxY = queryBounds[4];
    const queryMaxZ = queryBounds[5];
    const childBounds = compound.childBounds;

    for (let childIndex = 0; childIndex < compound.children.length; childIndex++) {
        if (collector.shouldEarlyOut()) {
            break;
        }

        // skip children whose bounds the other shape's bounds miss
        const offset = childIndex * 6;
        if (
            childBounds[offset] > queryMaxX ||
            childBounds[offset + 1] > queryMaxY ||
            childBounds[offset + 2] > queryMaxZ ||
            childBounds[offset + 3] < queryMinX ||
            childBounds[offset + 4] < queryMinY ||
            childBounds[offset + 5] < queryMinZ
        ) {
            continue;
        }

        const child = compound.children[childIndex];

        _subShapeIdBuilder.value = subShapeIdA;
        _subShapeIdBuilder.currentBit = subShapeIdBitsA;
        subShape.pushIndex(_subShapeIdBuilder, _subShapeIdBuilder, childIndex, compound.children.length);

        // accumulate transform
        _posA[0] = posAX;
        _posA[1] = posAY;
        _posA[2] = posAZ;
        _quatA[0] = quatAX;
        _quatA[1] = quatAY;
        _quatA[2] = quatAZ;
        _quatA[3] = quatAW;
        _transformedTranslation[0] = child.position[0] * scaleAX;
        _transformedTranslation[1] = child.position[1] * scaleAY;
        _transformedTranslation[2] = child.position[2] * scaleAZ;
        vec3.transformQuat(_transformedTranslation, _transformedTranslation, _quatA);
        vec3.add(_worldPos, _posA, _transformedTranslation);
        quat.multiply(_worldRot, _quatA, child.quaternion);
        const childScale = transformScale(_childScale, child.quaternion, scaleAX, scaleAY, scaleAZ);

        placements[0] = _subShapeIdBuilder.value;
        placements[1] = _subShapeIdBuilder.currentBit;
        placements[2] = _worldPos[0];
        placements[3] = _worldPos[1];
        placements[4] = _worldPos[2];
        placements[5] = _worldRot[0];
        placements[6] = _worldRot[1];
        placements[7] = _worldRot[2];
        placements[8] = _worldRot[3];
        placements[9] = childScale[0];
        placements[10] = childScale[1];
        placements[11] = childScale[2];
        placements[12] = subShapeIdB;
        placements[13] = subShapeIdBitsB;
        placements[14] = posBX;
        placements[15] = posBY;
        placements[16] = posBZ;
        placements[17] = quatBX;
        placements[18] = quatBY;
        placements[19] = quatBZ;
        placements[20] = quatBW;
        placements[21] = scaleBX;
        placements[22] = scaleBY;
        placements[23] = scaleBZ;
        collidePlaced(collector, settings, child.shape, shapeB, placements);
    }
}

const collideCompoundVsShape: CollideShapeVsShapeFn = /* @__PURE__ */ placedCollideFn(collideCompoundVsShapePlaced);

function collideShapeVsCompoundPlaced(
    collector: CollideShapeCollector,
    settings: CollideShapeSettings,
    shapeA: Shape,
    shapeB: Shape,
    placements: Placements,
): void {
    // biome-ignore format: pretty
    const subShapeIdA = placements[0], subShapeIdBitsA = placements[1];
    // biome-ignore format: pretty
    const posAX = placements[2], posAY = placements[3], posAZ = placements[4];
    // biome-ignore format: pretty
    const quatAX = placements[5], quatAY = placements[6], quatAZ = placements[7], quatAW = placements[8];
    // biome-ignore format: pretty
    const scaleAX = placements[9], scaleAY = placements[10], scaleAZ = placements[11];
    // biome-ignore format: pretty
    const subShapeIdB = placements[12], subShapeIdBitsB = placements[13];
    // biome-ignore format: pretty
    const posBX = placements[14], posBY = placements[15], posBZ = placements[16];
    // biome-ignore format: pretty
    const quatBX = placements[17], quatBY = placements[18], quatBZ = placements[19], quatBW = placements[20];
    // biome-ignore format: pretty
    const scaleBX = placements[21], scaleBY = placements[22], scaleBZ = placements[23];

    const compound = shapeB as CompoundShape;

    // a's bounds in b's unscaled space, held in locals as a nested compound rewrites the scratch
    const queryBounds = _queryBounds;
    placedBoundsInCompoundSpace(queryBounds, shapeA, placements, 0, PLACEMENT_B, settings);
    const queryMinX = queryBounds[0];
    const queryMinY = queryBounds[1];
    const queryMinZ = queryBounds[2];
    const queryMaxX = queryBounds[3];
    const queryMaxY = queryBounds[4];
    const queryMaxZ = queryBounds[5];
    const childBounds = compound.childBounds;

    for (let childIndex = 0; childIndex < compound.children.length; childIndex++) {
        if (collector.shouldEarlyOut()) {
            break;
        }

        // skip children whose bounds the other shape's bounds miss
        const offset = childIndex * 6;
        if (
            childBounds[offset] > queryMaxX ||
            childBounds[offset + 1] > queryMaxY ||
            childBounds[offset + 2] > queryMaxZ ||
            childBounds[offset + 3] < queryMinX ||
            childBounds[offset + 4] < queryMinY ||
            childBounds[offset + 5] < queryMinZ
        ) {
            continue;
        }

        const child = compound.children[childIndex];

        _subShapeIdBuilder.value = subShapeIdB;
        _subShapeIdBuilder.currentBit = subShapeIdBitsB;
        subShape.pushIndex(_subShapeIdBuilder, _subShapeIdBuilder, childIndex, compound.children.length);

        // accumulate transform
        _posB[0] = posBX;
        _posB[1] = posBY;
        _posB[2] = posBZ;
        _quatB[0] = quatBX;
        _quatB[1] = quatBY;
        _quatB[2] = quatBZ;
        _quatB[3] = quatBW;
        _transformedTranslation[0] = child.position[0] * scaleBX;
        _transformedTranslation[1] = child.position[1] * scaleBY;
        _transformedTranslation[2] = child.position[2] * scaleBZ;
        vec3.transformQuat(_transformedTranslation, _transformedTranslation, _quatB);
        vec3.add(_worldPos, _posB, _transformedTranslation);
        quat.multiply(_worldRot, _quatB, child.quaternion);
        const childScale = transformScale(_childScale, child.quaternion, scaleBX, scaleBY, scaleBZ);

        placements[0] = subShapeIdA;
        placements[1] = subShapeIdBitsA;
        placements[2] = posAX;
        placements[3] = posAY;
        placements[4] = posAZ;
        placements[5] = quatAX;
        placements[6] = quatAY;
        placements[7] = quatAZ;
        placements[8] = quatAW;
        placements[9] = scaleAX;
        placements[10] = scaleAY;
        placements[11] = scaleAZ;
        placements[12] = _subShapeIdBuilder.value;
        placements[13] = _subShapeIdBuilder.currentBit;
        placements[14] = _worldPos[0];
        placements[15] = _worldPos[1];
        placements[16] = _worldPos[2];
        placements[17] = _worldRot[0];
        placements[18] = _worldRot[1];
        placements[19] = _worldRot[2];
        placements[20] = _worldRot[3];
        placements[21] = childScale[0];
        placements[22] = childScale[1];
        placements[23] = childScale[2];
        collidePlaced(collector, settings, shapeA, child.shape, placements);
    }
}

const collideShapeVsCompound: CollideShapeVsShapeFn = /* @__PURE__ */ placedCollideFn(collideShapeVsCompoundPlaced);

/* cast shape */

const _subShapeIdBuilder = /* @__PURE__ */ subShape.builder();
const _worldPos = /* @__PURE__ */ vec3.create();
const _worldRot = /* @__PURE__ */ quat.create();
const _castDecorated_temp = /* @__PURE__ */ vec3.create();

const _posA = /* @__PURE__ */ vec3.create();
const _quatA = /* @__PURE__ */ quat.create();
const _castShapeVsCompound_invQuatB = /* @__PURE__ */ quat.create();
const _castShapeVsCompound_localDisplacement = /* @__PURE__ */ vec3.create();
const _posB = /* @__PURE__ */ vec3.create();
const _quatB = /* @__PURE__ */ quat.create();

function castCompoundVsShape(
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
    const compound = shapeA as CompoundShape;

    for (let childIndex = 0; childIndex < compound.children.length; childIndex++) {
        if (collector.earlyOutFraction <= -Infinity) {
            break;
        }

        const child = compound.children[childIndex];

        _subShapeIdBuilder.value = subShapeIdA;
        _subShapeIdBuilder.currentBit = subShapeIdBitsA;
        subShape.pushIndex(_subShapeIdBuilder, _subShapeIdBuilder, childIndex, compound.children.length);

        // accumulate transform
        vec3.set(_posA, posAX, posAY, posAZ);
        quat.set(_quatA, quatAX, quatAY, quatAZ, quatAW);
        vec3.set(_castDecorated_temp, child.position[0] * scaleAX, child.position[1] * scaleAY, child.position[2] * scaleAZ);
        vec3.transformQuat(_castDecorated_temp, _castDecorated_temp, _quatA);
        vec3.add(_worldPos, _posA, _castDecorated_temp);
        quat.multiply(_worldRot, _quatA, child.quaternion);
        const childScale = transformScale(_childScale, child.quaternion, scaleAX, scaleAY, scaleAZ);

        const fn = collisionDispatch.castFns.get(child.shape.type)?.get(shapeB.type);
        if (fn) {
            fn(
                collector,
                settings,
                child.shape,
                _subShapeIdBuilder.value,
                _subShapeIdBuilder.currentBit,
                _worldPos[0],
                _worldPos[1],
                _worldPos[2],
                _worldRot[0],
                _worldRot[1],
                _worldRot[2],
                _worldRot[3],
                childScale[0],
                childScale[1],
                childScale[2],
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
    }
}

function castShapeVsCompound(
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
    const compound = shapeB as CompoundShape;

    // a's bounds at the start of the cast and its displacement in b's unscaled space: the children are
    // culled by sweeping the centre of those bounds against child bounds grown by their extent
    const queryBounds = _queryBounds;
    // biome-ignore format: pretty
    boundsInCompoundSpace(
        queryBounds, shapeA,
        posAX, posAY, posAZ, quatAX, quatAY, quatAZ, quatAW, scaleAX, scaleAY, scaleAZ,
        posBX, posBY, posBZ, quatBX, quatBY, quatBZ, quatBW, scaleBX, scaleBY, scaleBZ,
        0,
    );
    const centerX = (queryBounds[0] + queryBounds[3]) * 0.5;
    const centerY = (queryBounds[1] + queryBounds[4]) * 0.5;
    const centerZ = (queryBounds[2] + queryBounds[5]) * 0.5;
    // grown by the extra convex radius, in the unscaled space
    const extra = settings.extraConvexRadius;
    const extentX = (queryBounds[3] - queryBounds[0]) * 0.5 + extra / Math.abs(scaleBX);
    const extentY = (queryBounds[4] - queryBounds[1]) * 0.5 + extra / Math.abs(scaleBY);
    const extentZ = (queryBounds[5] - queryBounds[2]) * 0.5 + extra / Math.abs(scaleBZ);
    const invQuatB = quat.set(_castShapeVsCompound_invQuatB, -quatBX, -quatBY, -quatBZ, quatBW);
    const localDisplacement = vec3.set(_castShapeVsCompound_localDisplacement, dispAX, dispAY, dispAZ);
    vec3.transformQuat(localDisplacement, localDisplacement, invQuatB);
    const invDispX = safeReciprocal(localDisplacement[0] / scaleBX);
    const invDispY = safeReciprocal(localDisplacement[1] / scaleBY);
    const invDispZ = safeReciprocal(localDisplacement[2] / scaleBZ);
    const childBounds = compound.childBounds;

    for (let childIndex = 0; childIndex < compound.children.length; childIndex++) {
        if (collector.earlyOutFraction <= -Infinity) {
            break;
        }

        // skip children the swept bounds cannot reach before the closest hit so far
        const offset = childIndex * 6;
        // biome-ignore format: pretty
        const childFraction = rayFractionToBox3(
            centerX, centerY, centerZ,
            invDispX, invDispY, invDispZ,
            childBounds[offset] - extentX, childBounds[offset + 1] - extentY, childBounds[offset + 2] - extentZ,
            childBounds[offset + 3] + extentX, childBounds[offset + 4] + extentY, childBounds[offset + 5] + extentZ,
        );
        if (childFraction >= Math.max(FLT_MIN, collector.earlyOutFraction)) {
            continue;
        }

        const child = compound.children[childIndex];

        _subShapeIdBuilder.value = subShapeIdB;
        _subShapeIdBuilder.currentBit = subShapeIdBitsB;
        subShape.pushIndex(_subShapeIdBuilder, _subShapeIdBuilder, childIndex, compound.children.length);

        // accumulate transform
        vec3.set(_posB, posBX, posBY, posBZ);
        quat.set(_quatB, quatBX, quatBY, quatBZ, quatBW);
        vec3.set(_castDecorated_temp, child.position[0] * scaleBX, child.position[1] * scaleBY, child.position[2] * scaleBZ);
        vec3.transformQuat(_castDecorated_temp, _castDecorated_temp, _quatB);
        vec3.add(_worldPos, _posB, _castDecorated_temp);
        quat.multiply(_worldRot, _quatB, child.quaternion);
        const childScale = transformScale(_childScale, child.quaternion, scaleBX, scaleBY, scaleBZ);

        const fn = collisionDispatch.castFns.get(shapeA.type)?.get(child.shape.type);
        if (fn) {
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
                child.shape,
                _subShapeIdBuilder.value,
                _subShapeIdBuilder.currentBit,
                _worldPos[0],
                _worldPos[1],
                _worldPos[2],
                _worldRot[0],
                _worldRot[1],
                _worldRot[2],
                _worldRot[3],
                childScale[0],
                childScale[1],
                childScale[2],
            );
        }
    }
}
