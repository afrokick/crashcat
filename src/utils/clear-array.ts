/**
 * Empty a list that is filled again and again. With `length = 0` v8 drops the list's storage, and the next push allocates
 * a new one with room for 17 items. Popping keeps the storage.
 */
export function clearArray(list: unknown[]): void {
    while (list.length > 0) {
        list.pop();
    }
}
