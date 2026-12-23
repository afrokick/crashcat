import type { Vec3 } from 'math';
import { vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { box3 } from 'math/shapes';
import type { Bodies } from './body/bodies';
import type { RigidBody } from './body/rigid-body';
import type { ContactSettings } from './constraints/contact-constraints';
import { createContactSettings } from './constraints/contact-constraints';
import { pool } from './utils/pool';

/** continuous collision detection (CCD) state for one physics step */
export type CCD = {
    /** CCD bodies detected this frame */
    ccdBodies: CCDBody[];

    /** indices into ccdBodies in time of impact order, so the records and every body's ccdBodyIndex stay put */
    order: number[];

    /** @internal the list behind ccdBodies, kept between steps. see clear */
    ccdBodyStorage: CCDBody[];

    /** @internal the list behind order */
    orderStorage: number[];
};

/**
 * CCD body data for one frame.
 * Each CCDBody represents a dynamic body that needs continuous collision detection
 * this frame because its movement exceeds the threshold.
 */
export type CCDBody = {
    /** index of body performing CCD (body.index) */
    bodyIndex: number;

    /** index of body we hit (-1 if no hit) */
    hitBodyIndex: number;

    /** desired movement this frame (velocity * dt) */
    deltaPosition: Vec3;

    /** normal at collision point (world space) */
    contactNormal: Vec3;

    /** contact point in world space */
    contactPoint: Vec3;

    /** time of impact [0, 1] where 0 = start, 1 = end */
    fraction: number;

    /** time of impact + penetration allowance */
    fractionPlusSlop: number;

    /** squared threshold for doing CCD (threshold * innerRadius)² */
    linearCastThresholdSq: number;

    /** maximum allowed penetration distance */
    maxPenetration: number;

    /** sub-shape index on body performing CCD */
    subShapeId1: number;

    /** sub-shape index on body we hit */
    subShapeId2: number;

    /** contact settings for this collision (material properties and scales) */
    contactSettings: ContactSettings;
};

function createCCDBody(): CCDBody {
    return {
        bodyIndex: -1,
        hitBodyIndex: -1,
        deltaPosition: vec3.create(),
        contactNormal: vec3.create(),
        contactPoint: vec3.create(),
        fraction: 1.0,
        fractionPlusSlop: 1.0,
        linearCastThresholdSq: 0,
        maxPenetration: 0,
        subShapeId1: 0,
        subShapeId2: 0,
        contactSettings: createContactSettings(),
    };
}

export function resetCCDBody(ccdBody: CCDBody): void {
    ccdBody.bodyIndex = -1;
    ccdBody.hitBodyIndex = -1;
    vec3.zero(ccdBody.deltaPosition);
    vec3.zero(ccdBody.contactNormal);
    vec3.zero(ccdBody.contactPoint);
    ccdBody.fraction = 1.0;
    ccdBody.fractionPlusSlop = 1.0;
    ccdBody.linearCastThresholdSq = 0;
    ccdBody.maxPenetration = 0;
    ccdBody.subShapeId1 = 0;
    ccdBody.subShapeId2 = 0;
    ccdBody.contactSettings.combinedFriction = 0;
    ccdBody.contactSettings.combinedRestitution = 0;
    ccdBody.contactSettings.isSensor = false;
    ccdBody.contactSettings.invMassScale1 = 1.0;
    ccdBody.contactSettings.invMassScale2 = 1.0;
    ccdBody.contactSettings.invInertiaScale1 = 1.0;
    ccdBody.contactSettings.invInertiaScale2 = 1.0;
    vec3.zero(ccdBody.contactSettings.relativeLinearSurfaceVelocity);
    vec3.zero(ccdBody.contactSettings.relativeAngularSurfaceVelocity);
}

export function init(): CCD {
    const ccdBodies: CCDBody[] = [];
    const order: number[] = [];
    return { ccdBodies, order, ccdBodyStorage: ccdBodies, orderStorage: order };
}

export const ccdBodyPool = /* @__PURE__ */ pool(createCCDBody);

const NO_CCD_BODIES: CCDBody[] = [];
const NO_ORDER: number[] = [];

/** clear CCD state for a new physics step, clears state from previous frame */
export function clear(state: CCD, bodies: Bodies): void {
    // release ccd bodies and unlink their bodies. only bodies with a ccd record ever point at one,
    // so this stays proportional to the ccd body count rather than the body pool. a slot recycled
    // by a body removed and re-created between steps already reads -1, so the write is harmless.
    // last first, which is where the pool finds the one to release at once.
    for (let i = state.ccdBodies.length - 1; i >= 0; i--) {
        const ccdBody = state.ccdBodies[i];
        bodies.pool[ccdBody.bodyIndex].ccdBodyIndex = -1;
        ccdBodyPool.release(ccdBody);
    }

    // no records until velocity integration finds this step's. empty lists take the place of the filled ones: emptying those
    // would drop their storage, to be grown anew every step
    state.ccdBodies = NO_CCD_BODIES;
    state.order = NO_ORDER;
}

/**
 * whether a point moved by the displacement meets the box: rayHitsBox3 of a ray of the displacement itself and length 1.
 * the vectors are passed whole, as their numbers would be a heap allocation each in a call that is not inlined
 */
export function sweepHitsBox(origin: Vec3, displacement: Vec3, box: Box3): boolean {
    let tNear = 0;
    let tFar = 1;

    for (let axis = 0; axis < 3; axis++) {
        const o = origin[axis];
        const d = displacement[axis];
        const min = box[axis];
        const max = box[axis + 3];

        if (Math.abs(d) < 1e-10) {
            if (o < min || o > max) return false;
        } else {
            const inv = 1 / d;
            const tMin = (min - o) * inv;
            const tMax = (max - o) * inv;
            const tEnter = inv < 0 ? tMax : tMin;
            const tExit = inv < 0 ? tMin : tMax;
            if (tEnter > tNear) tNear = tEnter;
            if (tExit < tFar) tFar = tExit;
            if (tFar < tNear) return false;
        }
    }

    return true;
}

const _computeSweptAABB_endAABB = /* @__PURE__ */ box3.create();

/** compute AABB that encompasses both start and end positions (swept AABB) */
export function computeSweptAABB(out: Box3, body: RigidBody, displacement: Vec3): void {
    // start AABB (current body AABB)
    const startAABB = body.aabb;

    // end AABB (body AABB translated by displacement)
    // translate the AABB by adding displacement to both min and max
    _computeSweptAABB_endAABB[0] = startAABB[0] + displacement[0];
    _computeSweptAABB_endAABB[1] = startAABB[1] + displacement[1];
    _computeSweptAABB_endAABB[2] = startAABB[2] + displacement[2];
    _computeSweptAABB_endAABB[3] = startAABB[3] + displacement[0];
    _computeSweptAABB_endAABB[4] = startAABB[4] + displacement[1];
    _computeSweptAABB_endAABB[5] = startAABB[5] + displacement[2];

    // create union of start and end AABBs (swept AABB)
    box3.union(out, startAABB, _computeSweptAABB_endAABB);
}
