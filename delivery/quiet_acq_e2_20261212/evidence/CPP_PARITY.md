# C++ parity tape (offline) — how it was produced

The deploy controller is a *new contract revision* only in its envelope caps and
model identity; the observation assembly, action decode, joint order, gains and
scales are untouched. To prove the implementation reproduces this weight, the
candidate replay target was built from a **copy** of the 2026-12-06 controller with
exactly four constants changed (see `cpp_parity_source_delta.diff`):

    HardVxCap 1.6 -> 0.8 ; HardVyCap 0.6 -> 0.45 ; HardWzCap 1.6 -> 0.8
    ModelVersion "as2w-fs-all16-kd1-20261206" -> "as2w-quiet-acoustic-e2-20261212"

Build (x86, gcc 13.3, cmake 3.28, ONNX Runtime 1.23.2 C/C++ package, yaml-cpp 0.8):

    cmake -B build -DAS2W_FSALL16_KD1_CANDIDATE=ON -DONNXRUNTIME_ROOT=<ort> -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j8

Tape: the 60 frames of the delivered `parity_tape.csv` (raw sensor state + the 57
recorded observations), with `clean_action` recomputed as ONNX(ref_obs) for THIS
weight by `eval/make_parity_tape.py`. The raw and obs columns are byte-identical to
the delivered tape, so the obs-assembly check is unaffected.

Two tapes are run:

1. `cpp_parity_tape_stand.csv` — the delivered 60-frame zero-command stand tape
   with `clean_action` recomputed for this weight (`cpp_parity_replay.log`):
   obs 1.099e-07 / action 3.725e-07 / target 1.132e-06 -> PASS

2. `cpp_parity_tape_rollout.csv` — **225 frames of commanded motion** produced by
   `eval/make_parity_tape_rollout.py` from a MuJoCo rollout of this weight through the
   envelope: fwd 0.8 m/s, combo (0.4, 0.2, 0.3), vy 0.45 m/s, wz 0.8 rad/s, stand
   (`cpp_parity_replay_rollout.log`):
   obs 1.192e-07 / action 6.557e-07 / target 3.338e-06 -> PASS

Note on the tape columns: `gx,gy,gz` are the **IMU gyro in body frame**, not the
projected gravity -- the controller derives gravity from the quaternion. The first
version of the rollout tape put gravity there and the check failed with obs 0.382;
that is the obs-assembly check doing its job (the C++ was right, the tape was wrong).

**What this proves**: given the same observations, the C++ path builds the same 57-vector,
runs the same ONNX and produces the same 16 actions and the same leg-q/wheel-dq targets
as the Python reference for this weight.

**What it does not prove**: closed-loop behaviour (the tape is a stand/zero-command
segment), and it does not replace CTest / the startup audit — those live in the field
publisher target, which needs `unitree_sdk2` (not installed on the training host).
