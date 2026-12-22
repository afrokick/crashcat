/**
 * Stable in place sort of a list of indices, with whatever `isBefore` needs to look them up passed through as two contexts.
 *
 * For lists sorted on every step, where Array.sort allocates its work lists on every call and a comparator that captures
 * its state is one more allocation. A merge sort over one kept scratch list: once that has grown it allocates nothing.
 */
export declare function sortIndices<A, B>(indices: number[], isBefore: (i: number, j: number, contextA: A, contextB: B) => boolean, contextA: A, contextB: B): void;
