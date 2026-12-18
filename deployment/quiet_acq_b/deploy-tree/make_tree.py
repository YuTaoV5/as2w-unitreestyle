import os, shutil

SRC = "X:\\Items\\as2w-ultra\\_workbench-\u4e34\u65f6\\flat-kd1-migrate\\deploy_fsall16_kd1_20261206_READY\\tree"
DST = "X:\\Items\\as2w-ultra\\_workbench-temp\\quiet-deploy-20261212\\tree"
PKG = "X:\\Items\\as2w-ultra\\04-\u90e8\u7f72\\as2w-quiet-flat-20261210\\delivery\\quiet_acoustic_b_20261212"

assert os.path.isdir(SRC), SRC
assert os.path.isdir(PKG), PKG

if os.path.isdir(DST):
    shutil.rmtree(DST)
os.makedirs(DST)

def copy(src, dst):
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy2(src, dst)

copy(os.path.join(SRC, "CMakeLists.txt"), os.path.join(DST, "CMakeLists.txt"))
shutil.copytree(os.path.join(SRC, "src"), os.path.join(DST, "src"))
shutil.copytree(os.path.join(SRC, "deploy", "include"), os.path.join(DST, "deploy", "include"))
os.makedirs(os.path.join(DST, "deploy", "robots", "as2w", "common"))
copy(os.path.join(SRC, "deploy", "robots", "as2w", "common", "as2w_publish.cpp"),
     os.path.join(DST, "deploy", "robots", "as2w", "common", "as2w_publish.cpp"))

os.makedirs(os.path.join(DST, "config"))
for name in ("r152_measured.map", "unitree58_measured.map", "hardware_contract.md"):
    p = os.path.join(SRC, "config", name)
    if os.path.isfile(p):
        copy(p, os.path.join(DST, "config", name))

os.makedirs(os.path.join(DST, "models", "factorystand"))
for name in os.listdir(os.path.join(SRC, "models", "factorystand")):
    p = os.path.join(SRC, "models", "factorystand", name)
    if os.path.isfile(p):
        copy(p, os.path.join(DST, "models", "factorystand", name))

pol_src = os.path.join(SRC, "deploy", "robots", "as2w", "fsall16_kd1")
pol_dst = os.path.join(DST, "deploy", "robots", "as2w", "quiet_acq_b")
os.makedirs(pol_dst)

RENAMES = {
    "fsall16_kd1_controller.hpp": "quiet_acq_b_controller.hpp",
    "fsall16_kd1_controller.cpp": "quiet_acq_b_controller.cpp",
    "fsall16_kd1_replay.cpp": "quiet_acq_b_replay.cpp",
}

SUBS = [
    ("as2w-fs-all16-kd1-20261206", "as2w-quiet-acoustic-b-20261212"),
    ("as2w_fsall16_kd1_deploy", "as2w_quiet_acq_b_deploy"),
    ("AS2W_FSALL16_KD1_CANDIDATE", "AS2W_QUIET_ACQ_B_CANDIDATE"),
    ("AS2W_FSALL16_KD1_FACTORY", "AS2W_QUIET_ACQ_B_FACTORY"),
    ("AS2W_POLICY_FSALL16_KD1", "AS2W_POLICY_QUIET_ACQ_B"),
    ("AS2W_FSALL16_KD1", "AS2W_QUIET_ACQ_B"),
    ("fsall16_kd1", "quiet_acq_b"),
    ("FSALL16_KD1", "QUIET_ACQ_B"),
]

for name in os.listdir(pol_src):
    src = os.path.join(pol_src, name)
    if not os.path.isfile(src):
        continue
    out_name = RENAMES.get(name, name)
    with open(src, "r", encoding="utf-8", newline=None) as f:
        text = f.read()
    for a, b in SUBS:
        text = text.replace(a, b)
    if out_name == "quiet_acq_b_controller.hpp":
        text = text.replace("inline constexpr float HardVxCap = 1.6;", "inline constexpr float HardVxCap = .8;")
        text = text.replace("inline constexpr float HardVyCap = 0.6;", "inline constexpr float HardVyCap = .45;")
        text = text.replace("inline constexpr float HardWzCap = 1.6;", "inline constexpr float HardWzCap = .8;")
    with open(os.path.join(pol_dst, out_name), "w", encoding="utf-8", newline="\n") as f:
        f.write(text)

mod_dst = os.path.join(DST, "models", "quiet_acq_b")
os.makedirs(mod_dst)
copy(os.path.join(PKG, "models", "quiet_acq_b", "policy.onnx"), os.path.join(mod_dst, "policy.onnx"))
copy(os.path.join(PKG, "models", "quiet_acq_b", "deploy.yaml"), os.path.join(mod_dst, "deploy.yaml"))

cm = os.path.join(DST, "CMakeLists.txt")
with open(cm, "r", encoding="utf-8", newline=None) as f:
    ctext = f.read()
ctext += """
# 2026-12-12 QUIET ACOUSTIC B (delivery deploy_quiet_acq_b_20261212, DRY_RUN_ONLY):
# reward-continued quiet weight of the fsall16_kd1 family. Contract is identical
# (57 obs / 16 act, by-type order, official stance, legs 55/2, wheels 0/1,
# same action scales / shaper / fall detector / remote timeout); ONLY the weight
# and the validated envelope changed: 0.8 / 0.45 / 0.8. Peer of fsall16_kd1:
# own CMake dir, library, model dir and publisher branch; enabling this option
# cannot change what any existing build directory produces.
option(AS2W_QUIET_ACQ_B "Build the quiet acoustic B flat policy (0.8/0.45/0.8, DRY_RUN_ONLY)" OFF)
if(AS2W_QUIET_ACQ_B)
  add_subdirectory(deploy/robots/as2w/quiet_acq_b)
endif()
"""
with open(cm, "w", encoding="utf-8", newline="\n") as f:
    f.write(ctext)

pub = os.path.join(DST, "deploy", "robots", "as2w", "common", "as2w_publish.cpp")
with open(pub, "r", encoding="utf-8", newline=None) as f:
    p = f.read()

branch = """#elif defined(AS2W_POLICY_QUIET_ACQ_B)
// QUIET ACOUSTIC B (delivery deploy_quiet_acq_b_20261212, package_status
// DRY_RUN_ONLY): reward-continued quiet weight of the fsall16_kd1 family.
// Contract is byte-identical to fsall16_kd1 (57/16, by-type order, official
// stance, legs 55/2, wheels 0/1, same action scales/shaper/fall detector);
// only the weight and the validated envelope changed: 0.8/0.45/0.8.
#include "../quiet_acq_b/quiet_acq_b_controller.hpp"
namespace active_policy = as2w_quiet_acq_b_deploy;
"""

anchor = "#elif defined(AS2W_POLICY_FLATSTEP)\n// FLATSTEP v9"
assert anchor in p, "policy include anchor not found"
p = p.replace(anchor, branch + anchor, 1)

expect = """#elif defined(AS2W_POLICY_QUIET_ACQ_B)
                expect(active_policy::HardVxCap == .8f &&
                       active_policy::HardVyCap == .45f &&
                       active_policy::HardWzCap == .8f,
                       "QUIET_ACQ_B envelope must equal the validated simulation domain");
                expect(std::string(active_policy::ModelVersion) ==
                       std::string("as2w-quiet-acoustic-b-20261212"),
                       "QUIET_ACQ_B model_version must match deploy.yaml");
"""
anchor2 = '"FSALL16_KD1 model_version must match deploy.yaml");\n#else'
assert anchor2 in p, "envelope expect anchor not found"
p = p.replace(anchor2, '                        "FSALL16_KD1 model_version must match deploy.yaml");\n' + expect + "#else", 1)

audit = """#if defined(AS2W_POLICY_QUIET_ACQ_B)
            std::cout << "AS2W_QUIET_ACQ_B AUDIT PASS: obs 57 = ang*0.25|gravity|cmd"
                         << "|q-default(wheel slots zeroed)|dq*0.05|prev-raw; act 16 = "
                         << "legs 55/2 at 0.125/0.25 + wheels 0/1 at 5.0; envelope "
                         << "0.8/0.45/0.8 (validated quiet envelope); command shaper "
                         << "4.0/3.0/6.0 accel, 5.0/3.0/6.0 decel; model_version "
                         << active_policy::ModelVersion << "\\n";
#endif
"""
anchor3 = '#if defined(AS2W_POLICY_FSALL16_KD1)\n            std::cout << "AS2W_FSALL16_KD1 AUDIT PASS'
assert anchor3 in p, "audit print anchor not found"
p = p.replace(anchor3, audit + anchor3, 1)

with open(pub, "w", encoding="utf-8", newline="\n") as f:
    f.write(p)

left = []
for root, _, files in os.walk(DST):
    for fn in files:
        fp = os.path.join(root, fn)
        if fn.endswith(".onnx"):
            continue
        with open(fp, "r", encoding="utf-8", errors="ignore") as f:
            t = f.read()
        if "fsall16_kd1" in t or "FSALL16_KD1" in t:
            left.append(os.path.relpath(fp, DST))
print("leftover fsall16 mentions in:", left)
print("files:", sum(len(fs) for _, _, fs in os.walk(DST)),
      "bytes:", sum(os.path.getsize(os.path.join(r, f)) for r, _, fs in os.walk(DST) for f in fs))
