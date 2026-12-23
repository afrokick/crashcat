/** keeps created objects to hand out again. the ones handed out are the first `numUsed` of one list, which never shrinks */
export declare function pool<T>(create: () => T): {
    request: () => T;
    release: (item: T) => void;
    reset: () => void;
};
