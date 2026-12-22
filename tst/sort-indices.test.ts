import { describe, expect, test } from 'vitest';
import { sortIndices } from '../src/utils/sort-indices';

describe('sortIndices', () => {
    test('orders any length as a stable Array.sort does', () => {
        let state = 1;
        const random = () => {
            state = Math.imul(state, 1664525) + 1013904223;
            return (state >>> 0) / 4294967296;
        };
        const isBefore = (i: number, j: number, keys: number[]) => keys[i] < keys[j];

        for (let count = 0; count < 200; count++) {
            // few distinct keys, so most of the order comes from stability
            const keys = Array.from({ length: count }, () => Math.floor(random() * 12));
            const indices = keys.map((_, i) => count - 1 - i);
            const expected = [...indices].sort((i, j) => keys[i] - keys[j]);

            sortIndices(indices, isBefore, keys, undefined);

            expect(indices).toEqual(expected);
        }
    });
});
