/**
 * Empty a list that is filled again and again. With `length = 0` v8 drops the list's storage, and the next push allocates
 * a new one with room for 17 items. Popping keeps the storage once v8 has optimised this loop; before that a pop also
 * shrinks it, and costs about as much garbage as `length = 0`.
 */
export function clearArray(list: unknown[]): void {
    while (list.length > 0) {
        list.pop();
    }
}
