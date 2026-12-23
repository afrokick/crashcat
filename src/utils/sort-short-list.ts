/** longer lists go to Array.sort */
const MAX_INSERTION_SORTED = 32;

/**
 * Stable in place sort of a list that is short nearly always, with the result of `list.sort(compare)`.
 *
 * For lists sorted on every step: Array.sort allocates its work lists on every call. `compare` should return whole numbers,
 * as v8 allocates a heap number for a fraction.
 */
export function sortShortList<T>(list: T[], compare: (a: T, b: T) => number): void {
    const count = list.length;
    if (count > MAX_INSERTION_SORTED) {
        list.sort(compare);
        return;
    }

    for (let i = 1; i < count; i++) {
        const item = list[i];
        let j = i - 1;
        while (j >= 0 && compare(list[j], item) > 0) {
            list[j + 1] = list[j];
            j--;
        }
        list[j + 1] = item;
    }
}
