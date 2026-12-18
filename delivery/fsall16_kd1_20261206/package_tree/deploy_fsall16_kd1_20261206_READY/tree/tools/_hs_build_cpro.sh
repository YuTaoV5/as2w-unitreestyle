#!/usr/bin/env bash
# ARM64 build + ctest for the BANK5900 HS four-in-one variant (2026-11-28).
# Separate build dir; the accepted build-v66glideland-flatstep-factory is not
# touched.
cd /root/as2w_deploy || { echo "HS_BUILD_DONE rc=4"; exit 4; }

echo "=== cmake configure $(date -Is) ==="
cmake -S . -B build-v66glideland-flatstep-hs -DCMAKE_BUILD_TYPE=Release \
  -DAS2W_V66GLIDELAND_FLATSTEP=ON -DAS2W_FLATSTEP_HS=ON \
  -DONNXRUNTIME_ROOT=/root/ort122 \
  -DCMAKE_PREFIX_PATH=/root/unitree_sdk2_install 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "HS_BUILD_DONE rc=10"; exit 10; fi

echo "=== build $(date -Is) ==="
cmake --build build-v66glideland-flatstep-hs --parallel 4 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "HS_BUILD_DONE rc=11"; exit 11; fi

echo "=== ctest $(date -Is) ==="
ctest --test-dir build-v66glideland-flatstep-hs --output-on-failure 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "HS_BUILD_DONE rc=12"; exit 12; fi

echo "=== binary $(date -Is) ==="
sha256sum build-v66glideland-flatstep-hs/deploy/robots/as2w/v66glideland_flatstep/as2w_v66glideland_flatstep_hs_publish
ls -l build-v66glideland-flatstep-hs/deploy/robots/as2w/v66glideland_flatstep/as2w_v66glideland_flatstep_hs_publish
echo "HS_BUILD_DONE rc=0"
