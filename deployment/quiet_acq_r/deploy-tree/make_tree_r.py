import os, shutil

SRC = "X:\\Items\\as2w-ultra\\_workbench-temp\\quiet-deploy-20261212\\tree"
DST = "X:\\Items\\as2w-ultra\\_workbench-temp\\quiet-r-deploy-20261214\\tree"
PKG = "X:\\Items\\as2w-ultra\\04-部署\\as2w-quiet-flat-20261210\\delivery\\quiet_acq_r_20261212"

assert os.path.isdir(SRC) and os.path.isdir(PKG)
if os.path.isdir(DST):
    shutil.rmtree(DST)
shutil.copytree(SRC, DST)

# 1. clone the quiet_acq_b policy dir to quiet_acq_r
pol_src = os.path.join(DST, "deploy", "robots", "as2w", "quiet_acq_b")
pol_dst = os.path.join(DST, "deploy", "robots", "as2w", "quiet_acq_r")
os.makedirs(pol_dst)

RENAMES = {
    "quiet_acq_b_controller.hpp": "quiet_acq_r_controller.hpp",
    "quiet_acq_b_controller.cpp": "quiet_acq_r_controller.cpp",
    "quiet_acq_b_replay.cpp": "quiet_acq_r_replay.cpp",
}
SUBS = [
    ("as2w-quiet-acoustic-b-20261212", "as2w-quiet-acoustic-r-20261212"),
    ("as2w_quiet_acq_b_deploy", "as2w_quiet_acq_r_deploy"),
    ("AS2W_QUIET_ACQ_B_CANDIDATE", "AS2W_QUIET_ACQ_R_CANDIDATE"),
    ("AS2W_QUIET_ACQ_B_FACTORY", "AS2W_QUIET_ACQ_R_FACTORY"),
    ("AS2W_POLICY_QUIET_ACQ_B", "AS2W_POLICY_QUIET_ACQ_R"),
    ("AS2W_QUIET_ACQ_B", "AS2W_QUIET_ACQ_R"),
    ("quiet_acq_b", "quiet_acq_r"),
    ("QUIET_ACQ_B", "QUIET_ACQ_R"),
]
for name in os.listdir(pol_src):
    src = os.path.join(pol_src, name)
    if not os.path.isfile(src):
        continue
    out = RENAMES.get(name, name)
    text = open(src, encoding="utf-8", newline=None).read()
    for a, b in SUBS:
        text = text.replace(a, b)
    open(os.path.join(pol_dst, out), "w", encoding="utf-8", newline="\n").write(text)

# 2. models/quiet_acq_r
mod = os.path.join(DST, "models", "quiet_acq_r")
os.makedirs(mod)
for name in ("deploy.yaml", "policy.onnx"):
    shutil.copy2(os.path.join(PKG, "models", "quiet_acq_r", name), os.path.join(mod, name))

# 3. root CMake option
cm = os.path.join(DST, "CMakeLists.txt")
ctext = open(cm, encoding="utf-8", newline=None).read()
ctext += """
# 2026-12-14 QUIET ACOUSTIC R (delivery deploy_quiet_acq_r_20261212, DRY_RUN_ONLY):
# new policy revision of the quiet_acq_b weight (e2 + ripple-weighted R). Contract
# identical (57/16, by-type order, official stance, legs 55/2, wheels 0/1, action
# scales/shaper/fall detector/remote timeout, envelope 0.8/0.45/0.8). Peer of
# quiet_acq_b / fsall16_kd1: own CMake dir, library, model dir and publisher
# branch; enabling this option cannot change any existing build directory.
option(AS2W_QUIET_ACQ_R "Build the quiet acoustic R flat policy (0.8/0.45/0.8, DRY_RUN_ONLY)" OFF)
if(AS2W_QUIET_ACQ_R)
  add_subdirectory(deploy/robots/as2w/quiet_acq_r)
endif()
"""
open(cm, "w", encoding="utf-8", newline="\n").write(ctext)

# 4. publisher branches
pub = os.path.join(DST, "deploy", "robots", "as2w", "common", "as2w_publish.cpp")
p = open(pub, encoding="utf-8", newline=None).read()

b_include = """#elif defined(AS2W_POLICY_QUIET_ACQ_B)
// QUIET ACOUSTIC B (delivery deploy_quiet_acq_b_20261212, package_status
// DRY_RUN_ONLY): reward-continued quiet weight of the fsall16_kd1 family.
// Contract is byte-identical to fsall16_kd1 (57/16, by-type order, official
// stance, legs 55/2, wheels 0/1, same action scales/shaper/fall detector);
// only the weight and the validated envelope changed: 0.8/0.45/0.8.
#include "../quiet_acq_b/quiet_acq_b_controller.hpp"
namespace active_policy = as2w_quiet_acq_b_deploy;
"""
r_include = b_include.replace("B (delivery deploy_quiet_acq_b_20261212", "R (delivery deploy_quiet_acq_r_20261212") \
    .replace('"../quiet_acq_b/quiet_acq_b_controller.hpp"', '"../quiet_acq_r/quiet_acq_r_controller.hpp"') \
    .replace("AS2W_POLICY_QUIET_ACQ_B", "AS2W_POLICY_QUIET_ACQ_R") \
    .replace("as2w_quiet_acq_b_deploy", "as2w_quiet_acq_r_deploy")
assert b_include in p
p = p.replace(b_include, b_include + r_include, 1)

b_expect = """#elif defined(AS2W_POLICY_QUIET_ACQ_B)
                expect(active_policy::HardVxCap == .8f &&
                       active_policy::HardVyCap == .45f &&
                       active_policy::HardWzCap == .8f,
                       "QUIET_ACQ_B envelope must equal the validated simulation domain");
                expect(std::string(active_policy::ModelVersion) ==
                       std::string("as2w-quiet-acoustic-b-20261212"),
                       "QUIET_ACQ_B model_version must match deploy.yaml");
"""
r_expect = b_expect.replace("AS2W_POLICY_QUIET_ACQ_B", "AS2W_POLICY_QUIET_ACQ_R") \
    .replace("QUIET_ACQ_B", "QUIET_ACQ_R") \
    .replace("as2w-quiet-acoustic-b-20261212", "as2w-quiet-acoustic-r-20261212")
assert b_expect in p
p = p.replace(b_expect, b_expect + r_expect, 1)

b_audit = """#if defined(AS2W_POLICY_QUIET_ACQ_B)
            std::cout << "AS2W_QUIET_ACQ_B AUDIT PASS: obs 57 = ang*0.25|gravity|cmd"
                         << "|q-default(wheel slots zeroed)|dq*0.05|prev-raw; act 16 = "
                         << "legs 55/2 at 0.125/0.25 + wheels 0/1 at 5.0; envelope "
                         << "0.8/0.45/0.8 (validated quiet envelope); command shaper "
                         << "4.0/3.0/6.0 accel, 5.0/3.0/6.0 decel; model_version "
                         << active_policy::ModelVersion << "\\n";
#endif
"""
r_audit = b_audit.replace("AS2W_POLICY_QUIET_ACQ_B", "AS2W_POLICY_QUIET_ACQ_R") \
    .replace("AS2W_QUIET_ACQ_B", "AS2W_QUIET_ACQ_R")
assert b_audit in p
p = p.replace(b_audit, b_audit + r_audit, 1)

# walk cap: allow both quiet revisions
b_cap = """#elif defined(AS2W_POLICY_QUIET_ACQ_B)
                // quiet_acq_b (2026-12-12 operator request): the 60 s zero-B
                // auto-squat and the 180 s flatstep walk cap are BOTH removed
                // for this policy revision. 30 min absolute backstop only.
                const auto walk_cap = std::chrono::seconds(1800);"""
r_cap = b_cap.replace("defined(AS2W_POLICY_QUIET_ACQ_B)", "defined(AS2W_POLICY_QUIET_ACQ_B) || defined(AS2W_POLICY_QUIET_ACQ_R)") \
    .replace("quiet_acq_b (2026-12-12 operator request)", "quiet_acq_b/r (operator request)")
assert b_cap in p
p = p.replace(b_cap, r_cap, 1)

b_abs = """#elif defined(AS2W_POLICY_QUIET_ACQ_B)
                                   std::chrono::seconds(1800)) {
                        std::cout << "QUIET_ACQ_B: absolute 30 min backstop"
                                  << " -> FixSquat\\n";
                        start_squat("quiet absolute cap");"""
r_abs = b_abs.replace("defined(AS2W_POLICY_QUIET_ACQ_B)", "defined(AS2W_POLICY_QUIET_ACQ_B) || defined(AS2W_POLICY_QUIET_ACQ_R)") \
    .replace('"QUIET_ACQ_B: absolute 30 min backstop"', '"QUIET_ACQ_B/R: absolute 30 min backstop"')
assert b_abs in p
p = p.replace(b_abs, r_abs, 1)

open(pub, "w", encoding="utf-8", newline="\n").write(p)

left = []
for root, _, files in os.walk(DST):
    for fn in files:
        fp = os.path.join(root, fn)
        if fn.endswith(".onnx"):
            continue
        t = open(fp, encoding="utf-8", errors="ignore").read()
        if fn != "CMakeLists.txt" and "quiet_acq_r" in os.path.join(root, fn):
            if "QUIET_ACQ_B" in t or "quiet_acq_b" in t:
                left.append(os.path.relpath(fp, DST))
print("R-dir leftovers:", left)
print("files:", sum(len(f) for _, _, f in os.walk(DST)))
