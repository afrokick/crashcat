#!/bin/sh
set -e

# namespaces.js uses one export of `box` and one of `rigidBody`. the others must not come along: box.def with its handlers
# (the convex ones) and the rest of rigidBody.
npx rolldown namespaces.js --format es --file dist/namespaces.js

used="getVelocityAtPoint computeBoxVolume"
unused="collideConvexVsConvexPlaced castConvexVsConvexPlaced setObjectLayer addForceAtPosition"

fail=0

# a name that the build does not have, as it was renamed or is gone, would make the checks below say nothing
for name in $used $unused; do
    if ! grep -q "function $name(" ../../dist/*.js; then
        echo "FAIL: '$name' is not in the build at all — the check is stale, name another function"
        fail=1
    fi
done

for name in $used; do
    if ! grep -q "function $name(" dist/namespaces.js; then
        echo "FAIL: '$name' is missing from the bundle, though the entry uses it"
        fail=1
    fi
done

for name in $unused; do
    if grep -q "function $name(" dist/namespaces.js; then
        echo "FAIL: found '$name' in the bundle — it came along with its namespace"
        fail=1
    else
        echo "ok: '$name' left out of its namespace"
    fi
done

if [ "$fail" -ne 0 ]; then
    echo "namespace check failed"
    exit 1
fi
echo "namespace check passed"
