#!/usr/bin/env bash
# ARM64 offline audit for the BANK5900 HS build + a copy of the ctest summary.
cd /root/as2w_deploy || exit 4
BIN=build-v66glideland-flatstep-hs/deploy/robots/as2w/v66glideland_flatstep/as2w_v66glideland_flatstep_hs_publish
"$BIN" models/b14000/deploy.yaml config/r152_measured.map --stand t2 --zero-b-trial \
  --stand-trajectory models/factorystand/stand_trajectory_official.csv \
  --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
  --glide-model models/glide/deploy.yaml --land-model models/land/deploy.yaml \
  --flatstep-model models/flatstep_hs/deploy.yaml --offline-audit > /tmp/hs_audit_cpro.log 2>&1
echo "AUDIT_RC=$?"
grep -a -E "flatstep model loaded|FOUR-STAGE HS|FOUR-STAGE-HS AUDIT|HIP FRAME|^AUDIT PASS" /tmp/hs_audit_cpro.log
echo "--- ctest ---"
grep -a -E "tests passed|tests failed" /tmp/hs_build.log
