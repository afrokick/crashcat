/**
 * Stable in place sort of a list that is short nearly always, with the result of `list.sort(compare)`.
 *
 * For lists sorted on every step: Array.sort allocates its work lists on every call. `compare` should return whole numbers,
 * as v8 allocates a heap number for a fraction.
 */
export declare function sortShortList<T>(list: T[], compare: (a: T, b: T) => number): void;
