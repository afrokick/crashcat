/** runs up to this long are insertion sorted, longer ones merged */
const RUN_LENGTH = 16;

const _merged: number[] = [];

/**
 * Stable in place sort of a list of indices, with whatever `isBefore` needs to look them up passed through as two contexts.
 *
 * For lists sorted on every step, where Array.sort allocates its work lists on every call and a comparator that captures
 * its state is one more allocation. A merge sort over one kept scratch list: once that has grown it allocates nothing.
 */
export function sortIndices<A, B>(
    indices: number[],
    isBefore: (i: number, j: number, contextA: A, contextB: B) => boolean,
    contextA: A,
    contextB: B,
): void {
    const count = indices.length;

    for (let start = 0; start < count; start += RUN_LENGTH) {
        const end = Math.min(start + RUN_LENGTH, count);
        for (let i = start + 1; i < end; i++) {
            const index = indices[i];
            let j = i - 1;
            while (j >= start && isBefore(index, indices[j], contextA, contextB)) {
                indices[j + 1] = indices[j];
                j--;
            }
            indices[j + 1] = index;
        }
    }

    for (let width = RUN_LENGTH; width < count; width *= 2) {
        for (let start = 0; start + width < count; start += width * 2) {
            const middle = start + width;
            const end = Math.min(middle + width, count);

            // the two runs are already in order
            if (!isBefore(indices[middle], indices[middle - 1], contextA, contextB)) continue;

            // merge into the scratch list, the left run first on a tie, and copy back
            let left = start;
            let right = middle;
            const length = end - start;
            for (let i = 0; i < length; i++) {
                const takeRight = left === middle || (right < end && isBefore(indices[right], indices[left], contextA, contextB));
                _merged[i] = takeRight ? indices[right++] : indices[left++];
            }
            for (let i = 0; i < length; i++) indices[start + i] = _merged[i];
        }
    }
}
