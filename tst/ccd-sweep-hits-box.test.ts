import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { describe, expect, it } from 'vitest';
import { sweepHitsBox } from '../src/ccd';
import { rayHitsBox3 } from '../src/collision/cast-utils';

describe('sweepHitsBox', () => {
    it('agrees with rayHitsBox3 on random sweeps, axis aligned ones and ones of no length', () => {
        let state = 1;
        const random = () => {
            state = (state * 16807) % 2147483647;
            return state / 2147483647;
        };

        let hits = 0;
        for (let i = 0; i < 20000; i++) {
            const origin: Vec3 = [random() * 6 - 3, random() * 6 - 3, random() * 6 - 3];
            const displacement: Vec3 = [random() * 10 - 5, random() * 10 - 5, random() * 10 - 5];
            for (let axis = 0; axis < 3; axis++) if (random() < 0.3) displacement[axis] = 0;
            const box: Box3 = [-random() * 2, -random() * 2, -random() * 2, random() * 2, random() * 2, random() * 2];

            const expected = rayHitsBox3(
                origin[0],
                origin[1],
                origin[2],
                displacement[0],
                displacement[1],
                displacement[2],
                1,
                box[0],
                box[1],
                box[2],
                box[3],
                box[4],
                box[5],
            );
            expect(sweepHitsBox(origin, displacement, box)).toBe(expected);
            if (expected) hits++;
        }
        expect(hits).toBeGreaterThan(1000);
    });
});
