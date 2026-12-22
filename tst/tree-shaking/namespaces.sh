#!/bin/sh
set -e

# namespaces.js uses one export of `box` and one of `rigidBody`. the others must not come along: box.def with its handlers
# and the rest of rigidBody.
npx rolldown namespaces.js --format es --file dist/namespaces.js

fail=0

for name in castRayVsBox collideSphereVsBoxPlaced setObjectLayer addForceAtPosition; do
    if ! grep -q "function $name(" ../../dist/*.js; then
        echo "FAIL: '$name' is not in the build at all — the check is stale"
        fail=1
    elif grep -q "function $name(" dist/namespaces.js; then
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
