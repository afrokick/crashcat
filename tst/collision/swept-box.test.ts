import { describe, expect, test } from 'vitest';
import { createSweptBox, rayDistanceToBox3, rayHitsBox3, setSweptBoxDistance } from '../../src/collision/cast-utils';

describe('setSweptBoxDistance', () => {
    test('is the ray distance to the expanded box, bit for bit, and finite where the ray hits it', () => {
        let seed = 12345;
        const rand = () => {
            seed = (seed * 1664525 + 1013904223) >>> 0;
            return seed / 4294967296;
        };
        const swept = createSweptBox();
        const out = [0.5, 0.5];
        // the box to test against is not the first one of the list
        const bounds = new Array(18).fill(0.5);
        const base = 6;
        let hits = 0;

        for (let i = 0; i < 20000; i++) {
            for (let axis = 0; axis < 3; axis++) {
                swept[axis] = rand() * 12 - 6;
                // some movements along an axis or a plane
                swept[3 + axis] = i % (5 + axis) === 0 ? 0 : rand() * 2 - 1;
                swept[6 + axis] = rand() * 2;
                bounds[base + axis] = rand() * 10 - 5;
                bounds[base + 3 + axis] = bounds[base + axis] + rand() * 4;
            }
            const length = Math.hypot(swept[3], swept[4], swept[5]);
            for (let axis = 3; axis < 6; axis++) swept[axis] = length > 0 ? swept[axis] / length : 0;
            swept[9] = i % 13 === 0 ? 0 : rand() * 30;

            const expanded = [0, 1, 2, 3, 4, 5].map((k) => bounds[base + k] + (k < 3 ? -1 : 1) * swept[6 + (k % 3)]);
            const [ox, oy, oz, dx, dy, dz] = swept;
            const [minX, minY, minZ, maxX, maxY, maxZ] = expanded;

            setSweptBoxDistance(out, 1, swept, bounds, base);

            expect(out[0]).toBe(0.5);
            expect(out[1]).toBe(rayDistanceToBox3(ox, oy, oz, dx, dy, dz, swept[9], minX, minY, minZ, maxX, maxY, maxZ));
            expect(out[1] !== Infinity).toBe(rayHitsBox3(ox, oy, oz, dx, dy, dz, swept[9], minX, minY, minZ, maxX, maxY, maxZ));
            if (out[1] !== Infinity) hits++;
        }
        expect(hits).toBeGreaterThan(1000);
    });
});
