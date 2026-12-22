#!/bin/sh
set -e

# entry.js registers only sphere and box. anything belonging to a shape, constraint or narrowphase
# path it never uses must not survive bundling.
npx rolldown -c rolldown.config.mjs

fail=0

# $1 = the string that must NOT appear, $2 = what its presence would mean. it has to be in the build itself, or the check
# could never fail: an enum member, for one, is a plain number there
refute() {
    if ! grep -q "$1" ../../dist/index.js; then
        echo "FAIL: '$1' is not in dist/index.js at all — the check is stale"
        fail=1
    elif grep -q "$1" dist/output.js; then
        echo "FAIL: found '$1' in the bundle — $2"
        fail=1
    else
        echo "ok: '$1' shaken out"
    fi
}

# $1 = the string that MUST appear, so the checks above cannot pass vacuously
require() {
    if grep -q "$1" dist/output.js; then
        echo "ok: '$1' present, as expected"
    else
        echo "FAIL: '$1' missing from the bundle — the entry or the check is wrong"
        fail=1
    fi
}

# every module-level def must be marked as pure on the define call itself, not only on the function around it: rolldown
# 1.0.0-rc.12 (vite 8.0.3) inlines that function and drops its mark, which kept every shape and constraint, 182 kB instead
# of 46 kB for this entry. the rolldown used here does not, so the check is on the text of the build.
unmarked=$(grep -E 'define(Shape|Constraint)\(\{' ../../dist/index.js | grep -vcE '/\* @__PURE__ \*/ define(Shape|Constraint)\(\{' || true)
if [ "$unmarked" -ne 0 ]; then
    echo "FAIL: $unmarked defs in dist/index.js call defineShape or defineConstraint without a pure mark"
    fail=1
else
    echo "ok: every def is marked as pure"
fi

# unused shape and constraint definitions
refute "collideTriangleMeshVsConvex" "an unregistered shape def was retained"
refute "cosHalfConeAngle" "an unregistered constraint def was retained"

# support fills for unregistered convex shapes. convexity is carried by the `convex` descriptor on
# each shape def, so a shape's support fill is only referenced from its own module and drops with
# it. wiring the convex pairs from a central place that names the fills directly would silently
# undo that — it cost 32 kB (+26%) on this exact entry before these checks existed.
refute "setCapsuleSupport" "capsule support was retained by a shape that is not registered"
refute "setCylinderSupport" "cylinder support was retained by a shape that is not registered"
refute "setHullSupport" "convex hull support was retained by a shape that is not registered"
refute "computeScaledShrunkHullPoints" "convex hull machinery was retained"

# scratch storage filled when a module loads, of modules the entry never uses
refute "_walkStairs_steepSlopeNormalsPool" "the character controller left its scratch storage behind"
refute "_ecr_contactConstraints" "estimateCollisionResponse left its scratch storage behind"

# the shapes that ARE registered must still be there
require "setBoxSupport"
require "setSphereSupport"

if [ "$fail" -ne 0 ]; then
    echo "tree shaking check failed"
    exit 1
fi
echo "tree shaking check passed"
