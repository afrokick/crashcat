import { describe, expect, test } from 'vitest';
import { sortShortList } from '../src/utils/sort-short-list';

type Item = { key: number; position: number };

const byKey = (a: Item, b: Item) => (a.key < b.key ? -1 : a.key > b.key ? 1 : 0);

describe('sortShortList', () => {
    test('gives the order of Array.sort, equal items as they were, for lists of any length', () => {
        let seed = 7;
        const rand = () => {
            seed = (seed * 16807) % 2147483647;
            return seed / 2147483647;
        };
        for (let round = 0; round < 2000; round++) {
            const length = Math.floor(rand() * (round % 10 === 0 ? 300 : 40));
            const kinds = 1 + Math.floor(rand() * 20);
            const list = Array.from({ length }, (_, position) => ({ key: Math.floor(rand() * kinds) - 0.5, position }));
            const expected = [...list].sort(byKey);

            sortShortList(list, byKey);

            expect(list.length).toBe(length);
            expect(list.every((item, i) => item === expected[i])).toBe(true);
        }
    });
});
