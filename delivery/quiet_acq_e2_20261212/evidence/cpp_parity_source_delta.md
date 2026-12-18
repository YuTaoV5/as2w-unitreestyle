# C++ source delta for the quiet-acoustic E2 weight

The deploy tree is a **copy** of the 2026-12-06 `fsall16_kd1` package tree (archive untouched).
The controller's observation assembly, action decode, joint order, gains, scales, fall
detector and remote timeout are **unchanged**. Exactly five source constants differ:

| file | constant | archive | this build |
|---|---|---|---|
| `deploy/robots/as2w/fsall16_kd1/fsall16_kd1_controller.hpp` | `HardVxCap` | 1.6 | **0.8** |
| 同上 | `HardVyCap` | 0.6 | **0.45** |
| 同上 | `HardWzCap` | 1.6 | **0.8** |
| 同上 | `ModelVersion` | `as2w-fs-all16-kd1-20261206` | `as2w-quiet-acoustic-e2-20261212` |
| `deploy/robots/as2w/common/as2w_publish.cpp` | audit banner text (2 places) | `1.6/0.6/1.6` | `0.8/0.45/0.8` |

Why the caps: the shipped weight was accepted at vx 0.8 / vy 0.45 / wz 0.8 (report §18.3).
Why the banner: it is a hard-coded string in the audit report; without the change the audit
log would claim the old 1.6/0.6/1.6 envelope while `deploy.yaml` and the compiled caps say
0.8/0.45/0.8 — a misleading log is worse than a source delta.

Also note: these files were rewritten with LF line endings by the patch script, so a raw
`diff -u` against the archive shows the whole file as changed. The table above is the
authoritative delta.
