import { describe, expect, it } from 'vitest';
import { pool } from '../src/utils/pool';

describe('pool', () => {
    function counted() {
        let created = 0;
        return { objects: pool(() => ({ id: created++ })), created: () => created };
    }

    it('never hands out an object that is in use', () => {
        const { objects } = counted();
        const inUse = new Set<{ id: number }>();
        // a fixed sequence of requests and releases from the front, the middle and the end
        for (let i = 0; i < 500; i++) {
            if ((i * 7) % 5 < 3 || inUse.size === 0) {
                const item = objects.request();
                expect(inUse.has(item)).toBe(false);
                inUse.add(item);
            } else {
                const item = [...inUse][(i * 13) % inUse.size];
                inUse.delete(item);
                objects.release(item);
            }
        }
    });

    it('creates only as many objects as were in use at once', () => {
        const { objects, created } = counted();
        for (let round = 0; round < 3; round++) {
            const items = [objects.request(), objects.request(), objects.request()];
            for (const item of items) objects.release(item);
        }
        for (let round = 0; round < 3; round++) {
            for (let i = 0; i < 4; i++) objects.request();
            objects.reset();
        }
        expect(created()).toBe(4);
    });

    it('ignores the release of an object that is not in use', () => {
        const { objects } = counted();
        const a = objects.request();
        objects.release(a);
        objects.release(a);
        objects.release({ id: -1 });
        expect(objects.request()).not.toBe(objects.request());
    });
});
