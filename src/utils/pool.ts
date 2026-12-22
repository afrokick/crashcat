/** keeps created objects to hand out again. the ones handed out are the first `numUsed` of one list, which never shrinks */
export function pool<T>(create: () => T) {
    const items: T[] = [];
    let numUsed = 0;

    return {
        request: (): T => {
            if (numUsed === items.length) items.push(create());
            return items[numUsed++];
        },
        release: (item: T): void => {
            // from the end, where an item released in reverse order of the requests is found at once
            for (let i = numUsed - 1; i >= 0; i--) {
                if (items[i] !== item) continue;
                numUsed--;
                items[i] = items[numUsed];
                items[numUsed] = item;
                return;
            }
        },
        reset: (): void => {
            numUsed = 0;
        },
    };
}
