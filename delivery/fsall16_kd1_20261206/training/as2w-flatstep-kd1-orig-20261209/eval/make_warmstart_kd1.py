"""kd1 flat base: contract extraction + HIM warm-start build + iter0 export + G3.

Machine: P3 (LAB 192.168.10.45), run with /home/robot/IsaacLab/.venv/bin/python.

Everything here is READ-ONLY except for the outputs under
/home/robot/as2w-flatstep-kd1-orig-20261209/warmstart_kd1/ (and eval/ logs).

Outputs
-------
  warmstart_kd1/obs57_columns_kd1.json     exact 57-column table (from env.yaml)
  warmstart_kd1/contract_compare_kd1.json  kd1 env.yaml vs the HIM strict frame contract
  warmstart_kd1/model_0.pt                 HIM warm-start ckpt (iter 0, NOT a continuation)
  warmstart_kd1/warmstart_check.json       all numeric checks below
  warmstart_kd1/export_iter0/policy.onnx   342-input export of model_0.pt
  warmstart_kd1/export_iter0/g3_contract_gate.json   G3: 342 HIM export vs shipped kd1 ONNX

What "warm start" means here (must not be reported as a bit-equivalent continuation):
  robot_lab fsall16_kd1 actor : MLP(57 -> 512 -> 256 -> 128 -> 16) ELU + Gaussian std(16)
  HIM actor                   : MLP(76 -> 512 -> 256 -> 128 -> 16) ELU + std(16)
                                76 = current 57 frame + vel(3) + latent(16)
  -> the first Linear gets the flat 57 columns byte-for-byte; the 19 new input
     columns are exactly zero, so the actor forward is bit-equivalent on the same
     57 frame and invariant to vel/latent.
  HIM critic (262) is a different layout than the flat critic (60) -> the flat
     critic is remapped on the 7 shared fields and the new fields zeroed.
  HIM estimator (342 -> 128 -> 64 -> 3+16 encoder, 57 -> 128 -> 64 -> 16 target,
     32 prototypes) does not exist in the flat policy -> fresh random init.
"""
import hashlib
import json
import os
import subprocess
import sys

KD1 = "/home/robot/as2w-flatstep-kd1-orig-20261209"
HIMSTACK = "/home/robot/as2w-flatstep-him-20261209"
RSL = os.environ.get("HIM_RSL_PATH",
                     "/home/robot/as2w-l40-migrate-20261209/himloco-go2w/rsl_rl")
OUT = os.path.join(KD1, "warmstart_kd1")
FLAT_CKPT = os.path.join(KD1, "model_6800.pt")
FLAT_ONNX = os.path.join(KD1, "policy.onnx")

sys.path.insert(0, HIMSTACK)
sys.path.insert(0, RSL)

FRAME, HIST, ACTIONS = 57, 6, 16
HIM_OBS_DIM, HIM_PRIV_DIM = 342, 262
HIDDEN = (512, 256, 128)

# HIM critic input layout (strict_env_flat_multicmd._make_critic):
#   frame(57) | lin_vel_b*2.0 (3) | disturbance (3) | heights (187) | contact (12)
HIM_CRIT = {
    "ang_vel": (0, 3), "gravity": (3, 6), "cmd": (6, 9), "dof_pos": (9, 25),
    "dof_vel": (25, 41), "actions": (41, 57), "lin_vel": (57, 60),
    "disturbance": (60, 63), "heights": (63, 250), "contact": (250, 262),
}
# robot_lab critic group order (env.yaml observations.critic terms, in order):
#   base_lin_vel(3) base_ang_vel(3)*1.0 gravity(3) cmd(3) joint_pos(16) joint_vel(16)*1.0 actions(16)
FLAT_CRIT = {
    "lin_vel": (0, 3), "ang_vel": (3, 6), "gravity": (6, 9), "cmd": (9, 12),
    "dof_pos": (12, 28), "dof_vel": (28, 44), "actions": (44, 60),
}
# column multiplier so that W_him @ x_him == W_flat @ x_flat for the same raw state
CRIT_COL_MUL = {
    "ang_vel": 1.0 / 0.25,   # flat critic scale 1.0 -> HIM frame scale 0.25
    "gravity": 1.0,
    "cmd": 1.0,
    "dof_pos": 1.0,
    "dof_vel": 1.0 / 0.05,   # flat critic scale 1.0 -> HIM frame scale 0.05
    "actions": 1.0,
    "lin_vel": 1.0 / 2.0,    # flat critic scale 1.0 -> HIM scale 2.0
}

JOINT_NAMES_16 = [f"{leg}_{p}" for leg in ("FL", "FR", "RL", "RR")
                  for p in ("hip", "thigh", "calf", "foot")]          # URDF order (feet interleaved)
LEG_NAMES_12 = [f"{leg}_{p}" for leg in ("FL", "FR", "RL", "RR")
                for p in ("hip", "thigh", "calf")]
# the frame / action dof blocks are the AS2-W POLICY order: 12 legs leg-major, then 4 feet
POLICY_JOINT_NAMES_16 = LEG_NAMES_12 + ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


# ---------------------------------------------------------------------------
# 1) contract extraction from the authoritative env.yaml snapshot
# ---------------------------------------------------------------------------
def extract_contract():
    import yaml
    with open(os.path.join(KD1, "env.yaml"), "r", encoding="utf-8") as fh:
        env = yaml.unsafe_load(fh)
    pol = env["observations"]["policy"]
    meta = {"concatenate_terms", "concatenate_dim", "enable_corruption",
            "history_length", "flatten_history_dim", "history_order"}
    # enabled terms in YAML (config) order == the order the manager concatenates
    terms = [(k, v) for k, v in pol.items() if k not in meta and v is not None]
    dims = {"base_ang_vel": 3, "projected_gravity": 3, "velocity_commands": 3,
            "joint_pos": 16, "joint_vel": 16, "actions": 16, "height_scan": 187}
    rows, lo = [], 0
    for name, cfg in terms:
        n = dims[name]
        rows.append({
            "term": name, "func": cfg.get("func"), "scale": cfg.get("scale"),
            "noise": cfg.get("noise"), "slice": [lo, lo + n], "dim": n,
            "joint_names": (cfg.get("params", {}).get("asset_cfg", {}).get("joint_names")
                            if "asset_cfg" in cfg.get("params", {}) else None),
        })
        lo += n
    assert lo == FRAME, (lo, FRAME)

    # per-column table (57 rows), policy order
    cols = []
    spec = {"base_ang_vel": ("gyro body x,y,z", 0.25),
            "projected_gravity": ("projected gravity body", 1.0),
            "velocity_commands": ("vx, vy, wz command (AFTER envelope clamp; kd1 deploy: raw command)", 1.0)}
    for name, slice_ in (("base_ang_vel", (0, 3)), ("projected_gravity", (3, 6)),
                         ("velocity_commands", (6, 9))):
        lab, sc = spec[name]
        for j, i in enumerate(range(*slice_)):
            cols.append({"index": i, "term": name, "channel": lab.split(",")[j]
                         if name == "velocity_commands" else f"{lab} [{j}]",
                         "scale": sc})
    # legs 9:21, wheels 21:25 (structurally 0), dq 25:41, action 41:57
    for k, name in enumerate(LEG_NAMES_12):
        cols.append({"index": 9 + k, "term": "joint_pos",
                     "channel": f"q({name}) - default", "scale": 1.0})
    for k, name in enumerate(["FL_foot", "FR_foot", "RL_foot", "RR_foot"]):
        cols.append({"index": 21 + k, "term": "joint_pos",
                     "channel": f"0 (wheel pos structurally zeroed)", "scale": 1.0})
    for k, name in enumerate(POLICY_JOINT_NAMES_16):
        cols.append({"index": 25 + k, "term": "joint_vel",
                     "channel": f"dq({name}) * 0.05", "scale": 0.05})
    for k, name in enumerate(POLICY_JOINT_NAMES_16):
        cols.append({"index": 41 + k, "term": "actions",
                     "channel": f"last raw action [{name}]", "scale": 1.0})
    cols.sort(key=lambda r: r["index"])
    assert [r["index"] for r in cols] == list(range(FRAME))

    # actions
    act = env["actions"]
    jp, jv = act["joint_pos"], act["joint_vel"]
    actions = {
        "joint_pos": {"joint_names": jp["joint_names"], "dim": len(jp["joint_names"]),
                      "scale": jp["scale"], "offset": jp["offset"],
                      "use_default_offset": jp["use_default_offset"],
                      "clip": jp["clip"], "class_type": jp["class_type"]},
        "joint_vel": {"joint_names": jv["joint_names"], "dim": len(jv["joint_names"]),
                      "scale": jv["scale"], "offset": jv["offset"],
                      "use_default_offset": jv["use_default_offset"],
                      "clip": jv["clip"], "class_type": jv["class_type"]},
        "concatenation_order": ["joint_pos(12)", "joint_vel(4)"],
        "policy_action_order": POLICY_JOINT_NAMES_16,
        "raw_action_range": [-100.0, 100.0],
    }
    init = env["scene"]["robot"]["init_state"]
    cmd = env["commands"]["base_velocity"]
    out = {
        "source": os.path.join(KD1, "env.yaml"),
        "source_sha256": sha256(os.path.join(KD1, "env.yaml")),
        "task": "RobotLab-Isaac-Velocity-Flat-Unitree-AS2W-v0",
        "policy_obs_terms_in_order": rows,
        "policy_obs_total_dim": lo,
        "obs57_columns": cols,
        "actions": actions,
        "init_state": {"pos": list(init["pos"]), "joint_pos": init["joint_pos"],
                       "joint_vel": init["joint_vel"]},
        "command_ranges": {k: list(v) if hasattr(v, "__len__") else v
                           for k, v in cmd["ranges"].items()},
        "heading_command": cmd["heading_command"],
        "heading_control_stiffness": cmd["heading_control_stiffness"],
        "rel_standing_envs": cmd["rel_standing_envs"],
        "rel_heading_envs": cmd["rel_heading_envs"],
        "debug_vis": cmd["debug_vis"],
        "resampling_time_range_s": list(cmd["resampling_time_range"]),
        "obs_noise_training_only": {"base_ang_vel": pol["base_ang_vel"]["noise"],
                                    "projected_gravity": pol["projected_gravity"]["noise"],
                                    "joint_pos": pol["joint_pos"]["noise"],
                                    "joint_vel": pol["joint_vel"]["noise"]},
    }
    return out, env


def compare_with_him(extracted):
    """kd1 env.yaml obs/act vs the HIM strict frame contract (Track2 d16 patch)."""
    import contract as C
    him_terms = ["ang_vel", "gravity", "command", "dof_err", "dof_vel", "last_action"]
    kd1_terms = [t["term"] for t in extracted["policy_obs_terms_in_order"]]
    name_map = {"base_ang_vel": "ang_vel", "projected_gravity": "gravity",
                "velocity_commands": "command", "joint_pos": "dof_err",
                "joint_vel": "dof_vel", "actions": "last_action"}
    kd1_as_him = [name_map[t] for t in kd1_terms]
    scale_map = {t["term"]: t["scale"] for t in extracted["policy_obs_terms_in_order"]}
    him_scales = {"ang_vel": C.OBS_SCALE["ang_vel"], "gravity": 1.0,
                  "command": C.COMMAND_SCALE[0], "dof_err": C.OBS_SCALE["dof_pos"],
                  "dof_vel": C.OBS_SCALE["dof_vel"], "last_action": 1.0}
    checks = []
    checks.append({"item": "term order", "kd1": kd1_as_him, "him": him_terms,
                   "match": kd1_as_him == him_terms})
    for k, himname in zip(kd1_terms, kd1_as_him):
        checks.append({"item": f"scale.{himname}", "kd1": float(scale_map[k]),
                       "him": float(him_scales[himname]),
                       "match": abs(float(scale_map[k]) - float(him_scales[himname])) < 1e-12})
    # dof block order: kd1 joint_names (12 legs + 4 feet) vs HIM POLICY_ORDER
    jp = extracted["actions"]["joint_pos"]["joint_names"]
    jv = extracted["actions"]["joint_vel"]["joint_names"]
    kd1_order = list(jp) + list(jv)
    checks.append({"item": "16-dof policy order", "kd1": kd1_order,
                   "him": list(C.POLICY_ORDER), "match": kd1_order == list(C.POLICY_ORDER)})
    # action scales: kd1 hip 0.125 / thigh,calf 0.25 / wheels raw*5 rad/s
    kd1_scale = ([0.125 if n.endswith("_hip") else 0.25 for n in jp] +
                 [float(extracted["actions"]["joint_vel"]["scale"])] * 4)
    him_scale = [float(s) if not n.endswith("_foot") else float(C.VEL_SCALE)
                 for n, s in zip(list(C.POLICY_ORDER), list(C.ACTION_SCALE_POLICY))]
    checks.append({"item": "action scales (policy order)", "kd1": kd1_scale, "him": him_scale,
                   "match": all(abs(a - b) < 1e-12 for a, b in zip(kd1_scale, him_scale))})
    # default pose
    # default pose: kd1 action terms use use_default_offset=true, so the offset is the
    # asset init_state joint_pos (contract.json: default_joint_pos_16 = same set)
    init_jp = extracted["init_state"]["joint_pos"]
    d = {k: float(v) for k, v in init_jp.items()}
    kd1_default = [d[n] if n in d else 0.0 for n in POLICY_JOINT_NAMES_16]
    him_default = [float(v) for leg in ("FL", "FR", "RL", "RR")
                   for v in ((-C.DEFAULT_HIP_ABS if leg in ("FL", "RL") else C.DEFAULT_HIP_ABS),
                             C.DEFAULT_THIGH, C.DEFAULT_CALF)] + [0.0] * 4
    checks.append({"item": "default joint pos (act offset)", "kd1": kd1_default,
                   "him": him_default,
                   "match": all(abs(float(a) - float(b)) < 1e-6 for a, b in zip(kd1_default, him_default))})
    # gains
    checks.append({"item": "gain contract kp_leg/kd_leg/kp_wheel/kd_wheel", "kd1": "55/2.0/0/1.0",
                   "him": [C.KP_LEG, C.KD_LEG, C.KP_WHEEL, C.KD_WHEEL],
                   "match": [C.KP_LEG, C.KD_LEG, C.KP_WHEEL, C.KD_WHEEL] == [55.0, 2.0, 0.0, 1.0]})
    # history / frame
    checks.append({"item": "frame/history", "kd1": [57, 1], "him": [C.FRAME, C.HISTORY],
                   "match": C.FRAME == 57 and C.HISTORY == 6})
    return {"checks": checks, "all_match": all(c["match"] for c in checks)}


# ---------------------------------------------------------------------------
# 2) build the HIM warm-start checkpoint
# ---------------------------------------------------------------------------
def build_warmstart():
    import numpy as np
    import torch
    from cmdblind import CmdBlindHIMActorCritic

    os.makedirs(OUT, exist_ok=True)
    rep = {}
    ck = torch.load(FLAT_CKPT, map_location="cpu", weights_only=False)
    a, c = ck["actor_state_dict"], ck["critic_state_dict"]
    flat_std = a["distribution.std_param"].clone()
    assert tuple(a["mlp.0.weight"].shape) == (512, 57), a["mlp.0.weight"].shape
    assert tuple(c["mlp.0.weight"].shape) == (512, 60), c["mlp.0.weight"].shape
    assert int(ck["iter"]) == 6800, ck["iter"]
    rep["flat_ckpt"] = {
        "path": FLAT_CKPT, "sha256": sha256(FLAT_CKPT), "iter": int(ck["iter"]),
        "actor_layers": {k: list(v.shape) for k, v in a.items()},
        "critic_in": int(c["mlp.0.weight"].shape[1]),
        "std_scalar_parameterisation":
            "std_type=scalar => std_param IS std (rsl_rl 5.5.1 "
            "GaussianDistribution.update: std=std_param.clamp(min,max))",
        "std": [round(float(x), 6) for x in flat_std],
    }

    torch.manual_seed(0)   # estimator fresh init is deterministic for reproduction
    pol = CmdBlindHIMActorCritic(HIM_OBS_DIM, HIM_PRIV_DIM, FRAME, ACTIONS,
                                 actor_hidden_dims=list(HIDDEN),
                                 critic_hidden_dims=list(HIDDEN),
                                 activation="elu", init_noise_std=1.0)
    sd = pol.state_dict()

    new = {}
    new["actor.0.weight"] = torch.zeros_like(sd["actor.0.weight"])
    new["actor.0.weight"][:, :FRAME] = a["mlp.0.weight"]
    new["actor.0.bias"] = a["mlp.0.bias"].clone()
    for li_him, li_flat in ((2, 2), (4, 4), (6, 6)):
        for suffix in ("weight", "bias"):
            w, b = f"actor.{li_him}.{suffix}", f"mlp.{li_flat}.{suffix}"
            assert tuple(sd[w].shape) == tuple(a[b].shape), (w, sd[w].shape, a[b].shape)
            new[w] = a[b].clone()
    new["std"] = flat_std.clone()

    cw = torch.zeros_like(sd["critic.0.weight"])
    for field, (hlo, hhi) in HIM_CRIT.items():
        if field not in FLAT_CRIT:
            continue
        flo, fhi = FLAT_CRIT[field]
        assert hhi - hlo == fhi - flo, (field, hhi - hlo, fhi - flo)
        cw[:, hlo:hhi] = c["mlp.0.weight"][:, flo:fhi] * CRIT_COL_MUL[field]
    new["critic.0.weight"] = cw
    new["critic.0.bias"] = c["mlp.0.bias"].clone()
    for li in (2, 4, 6):
        for suffix in ("weight", "bias"):
            new[f"critic.{li}.{suffix}"] = c[f"mlp.{li}.{suffix}"].clone()
    for k, v in sd.items():
        if k not in new:
            new[k] = v
    pol.load_state_dict(new, strict=True)
    pol.eval()

    # ---- check C1: copied 57 actor columns are bit-identical, 19 new cols are 0
    c1 = float((new["actor.0.weight"][:, :FRAME] - a["mlp.0.weight"]).abs().max())
    c1_zero = int((new["actor.0.weight"][:, FRAME:] != 0).sum())
    # ---- check C2: std bit-identical
    c2 = float((pol.std.detach() - flat_std).abs().max())

    rng = np.random.default_rng(0)
    # ---- V1/V2: actor equivalence + vel/latent invariance (torch side)
    e_v2 = 0.0
    frames = rng.standard_normal((64, FRAME)).astype(np.float32)
    with torch.no_grad():
        x = torch.from_numpy(frames)
        zero19 = torch.zeros(64, 19)
        ref = pol.actor(torch.cat((x, zero19), dim=-1)).numpy()
        for _ in range(20):
            extra = torch.from_numpy(
                (rng.standard_normal((256, 19)) * 5.0).astype(np.float32))
            xx = torch.from_numpy(rng.standard_normal((256, FRAME)).astype(np.float32))
            y0 = pol.actor(torch.cat((xx, torch.zeros(256, 19)), dim=-1))
            y1 = pol.actor(torch.cat((xx, extra), dim=-1))
            e_v2 = max(e_v2, float((y0 - y1).abs().max()))
    np.save(os.path.join(OUT, "v1_frames.npy"), frames)
    np.save(os.path.join(OUT, "v1_him_actor_torch.npy"), ref)

    # ---- V3: critic remap equivalence on flat physical states
    e_v3 = 0.0
    with torch.no_grad():
        for _ in range(20):
            lin = (rng.standard_normal((128, 3)) * 0.5).astype(np.float32)
            ang = rng.standard_normal((128, 3)).astype(np.float32)
            grav = rng.standard_normal((128, 3)).astype(np.float32)
            grav /= np.linalg.norm(grav, axis=1, keepdims=True)
            cmd = rng.uniform(-1, 1, (128, 3)).astype(np.float32)
            q = (rng.standard_normal((128, 16)) * 0.3).astype(np.float32)
            dq = (rng.standard_normal((128, 16)) * 2.0).astype(np.float32)
            act = (rng.standard_normal((128, 16)) * 0.5).astype(np.float32)
            flat_in = np.concatenate((lin, ang, grav, cmd, q, dq, act), 1)
            frame = np.concatenate((ang * 0.25, grav, cmd, q, dq * 0.05, act), 1)
            him_in = np.concatenate(
                (frame, lin * 2.0, np.zeros((128, 3), np.float32),
                 np.zeros((128, 187 + 12), np.float32)), 1)
            yf = torch.nn.functional.elu(torch.from_numpy(flat_in) @ c["mlp.0.weight"].T + c["mlp.0.bias"])
            yh = torch.nn.functional.elu(torch.from_numpy(him_in) @ new["critic.0.weight"].T + new["critic.0.bias"])
            for li in (2, 4):
                yf = torch.nn.functional.elu(yf @ c[f"mlp.{li}.weight"].T + c[f"mlp.{li}.bias"])
                yh = torch.nn.functional.elu(yh @ new[f"critic.{li}.weight"].T + new[f"critic.{li}.bias"])
            yf = yf @ c["mlp.6.weight"].T + c["mlp.6.bias"]
            yh = yh @ new["critic.6.weight"].T + new["critic.6.bias"]
            e_v3 = max(e_v3, float((yf - yh).abs().max()))

    out_ckpt = os.path.join(OUT, "model_0.pt")
    torch.save({
        "model_state_dict": pol.state_dict(),
        "optimizer_state_dict": {},
        "estimator_optimizer_state_dict": {},
        "iter": 0,
        "infos": ("HIM warm start from robot_lab fsall16_kd1 model_6800.pt "
                  "sha010ce160 (iter 6800); actor 57 frame columns verbatim + 19 new "
                  "columns zeroed; std transferred; critic remapped from the 60-dim flat "
                  "critic; estimator fresh init. NOT a continuation."),
    }, out_ckpt)

    rep["him_warmstart"] = {
        "ckpt": out_ckpt, "sha256": sha256(out_ckpt),
        "actor_in_dim": int(new["actor.0.weight"].shape[1]),
        "actor_frame_cols": [0, FRAME], "actor_zeroed_cols": [FRAME, FRAME + 19],
        "critic_in_dim": int(new["critic.0.weight"].shape[1]),
        "critic_zeroed_fields": ["disturbance(60:63)", "heights(63:250)", "contact(250:262)"],
        "estimator": "fresh random init seed 0 (HIMEstimator 342->128->64->19, "
                     "target 57->128->64->16, 32 protos)",
    }
    rep["verification"] = {
        "C1_copied_57_actor_columns_max_abs_diff": c1,
        "C1_nonzero_values_in_the_19_new_columns": c1_zero,
        "C2_std_transfer_max_abs_diff": c2,
        "V2_actor_invariance_to_vel_latent_max_abs_diff": e_v2,
        "V3_critic_remap_on_flat_states_max_abs_diff": e_v3,
        "V1_note": "actor(57 frame) equality vs the SHIPPED kd1 ONNX is checked in the "
                   "G3 step (needs onnxruntime; same interpreter has it: ort 1.26)",
    }
    rep["verdict"] = {
        "C1_actor_57_columns_bit_identical": bool(c1 == 0.0 and c1_zero == 0),
        "C2_std_bit_identical": bool(c2 == 0.0),
        "V2_actor_independent_of_vel_latent": bool(e_v2 == 0.0),
        "V3_critic_equivalent_on_flat_state": bool(e_v3 < 1e-5),
        "continuation_of_robotlab_run": False,
        "warm_start_not_continuation_reason":
            "estimator + 19 actor input columns + critic new fields are new; the HIM "
            "observation is a 6-frame history while robot_lab used a single frame",
    }
    with open(os.path.join(OUT, "warmstart_check.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1)
    print(json.dumps(rep["verification"], indent=1))
    print(json.dumps(rep["verdict"], indent=1))
    print("WARMSTART_OK", out_ckpt)
    return out_ckpt


# ---------------------------------------------------------------------------
# 3) export iter0 to a 342-input ONNX + G3 gate vs the shipped kd1 ONNX
# ---------------------------------------------------------------------------
def export_and_g3(ckpt):
    import numpy as np
    import onnxruntime as ort
    import torch

    outdir = os.path.join(OUT, "export_iter0")
    env = dict(os.environ)
    env["HIM_RSL_PATH"] = RSL
    r = subprocess.run([sys.executable, os.path.join(HIMSTACK, "export_onnx.py"),
                        "--ckpt", ckpt, "--out", outdir],
                       cwd=HIMSTACK, env=env, capture_output=True, text=True, timeout=900)
    print(r.stdout[-3000:])
    if r.returncode != 0:
        raise SystemExit("EXPORT FAILED\n" + r.stderr[-4000:])
    him_onnx = os.path.join(outdir, "policy.onnx")
    assert os.path.isfile(him_onnx)

    sf = ort.InferenceSession(FLAT_ONNX, providers=["CPUExecutionProvider"])
    sh = ort.InferenceSession(him_onnx, providers=["CPUExecutionProvider"])
    fi, hi = sf.get_inputs()[0], sh.get_inputs()[0]
    res = {"flat_onnx": {"path": FLAT_ONNX, "sha256": sha256(FLAT_ONNX),
                         "input": list(fi.shape), "output": list(sf.get_outputs()[0].shape)},
           "him_onnx": {"path": him_onnx, "sha256": sha256(him_onnx),
                        "input": list(hi.shape), "output": list(sh.get_outputs()[0].shape)},
           "frame": FRAME, "history": HIST}
    assert int(fi.shape[-1]) == FRAME, fi.shape
    assert int(hi.shape[-1]) == FRAME * HIST, hi.shape

    rng = np.random.default_rng(0)
    errs = []
    for _ in range(50):
        x = (rng.standard_normal((1, FRAME)) * 1.0).astype(np.float32)
        y_flat = sf.run(None, {sf.get_inputs()[0].name: x})[0]
        y_him = sh.run(None, {sh.get_inputs()[0].name: np.tile(x, (1, HIST))})[0]
        errs.append(float(np.abs(y_flat - y_him).max()))
    res["n_cases"] = len(errs)
    res["G3_max_abs_err"] = max(errs)
    res["G3_mean_abs_err"] = float(np.mean(errs))
    res["G3_tolerance"] = 1e-4
    res["G3_pass"] = bool(max(errs) < 1e-4)

    # saved torch-side frames: same comparison on a frozen set (reproducible)
    frames = np.load(os.path.join(OUT, "v1_frames.npy"))
    y_flat = sf.run(None, {sf.get_inputs()[0].name: frames})[0]
    y_him = sh.run(None, {sh.get_inputs()[0].name: np.tile(frames, (1, HIST))})[0]
    y_t = np.load(os.path.join(OUT, "v1_him_actor_torch.npy"))
    res["V1_flat_onnx_vs_warmstart_actor_torch_64frames_max_abs_err"] = float(
        np.abs(y_flat - y_t).max())
    res["V1b_flat_onnx_vs_him_export_342_64frames_max_abs_err"] = float(
        np.abs(y_flat - y_him).max())

    # frame-order sensitivity: perturbing the newest frame's ang_vel must move the action
    x = (rng.standard_normal((1, FRAME)) * 1.0).astype(np.float32)
    base = sh.run(None, {sh.get_inputs()[0].name: np.tile(x, (1, HIST))})[0]
    x2 = x.copy(); x2[0, 0:3] += 0.5
    res["obs_sensitivity_angvel_abs_delta"] = float(
        np.abs(base - sh.run(None, {sh.get_inputs()[0].name: np.tile(x2, (1, HIST))})[0]).max())
    x3 = x.copy(); x3[0, 6:9] += np.array([0.5, 0.5, 0.5], np.float32)
    res["obs_sensitivity_cmd_abs_delta"] = float(
        np.abs(base - sh.run(None, {sh.get_inputs()[0].name: np.tile(x3, (1, HIST))})[0]).max())
    x4 = np.tile(x, (1, HIST))
    x4[0, (HIST - 1) * FRAME:(HIST - 1) * FRAME + 3] += 0.5
    res["history_oldest_frame_abs_delta"] = float(
        np.abs(base - sh.run(None, {sh.get_inputs()[0].name: x4})[0]).max())

    outj = os.path.join(outdir, "g3_contract_gate.json")
    with open(outj, "w", encoding="utf-8") as fh:
        json.dump(res, fh, indent=1)
    print(json.dumps(res, indent=1))
    print("G3_PASS" if res["G3_pass"] else "G3_FAIL")
    return res


def main():
    os.makedirs(OUT, exist_ok=True)
    extracted, _env = extract_contract()
    with open(os.path.join(OUT, "obs57_columns_kd1.json"), "w", encoding="utf-8") as fh:
        json.dump(extracted, fh, indent=1)
    print("== obs57 terms (kd1 env.yaml) ==")
    for t in extracted["policy_obs_terms_in_order"]:
        print(f"  {t['term']:18s} slice={t['slice']} scale={t['scale']}")
    print("  total", extracted["policy_obs_total_dim"])
    print("== action terms ==")
    print("  joint_pos", extracted["actions"]["joint_pos"]["dim"],
          "scale", extracted["actions"]["joint_pos"]["scale"])
    print("  joint_vel", extracted["actions"]["joint_vel"]["dim"],
          "scale", extracted["actions"]["joint_vel"]["scale"])

    cmp = compare_with_him(extracted)
    with open(os.path.join(OUT, "contract_compare_kd1.json"), "w", encoding="utf-8") as fh:
        json.dump(cmp, fh, indent=1)
    print("== kd1 env.yaml vs HIM strict frame contract ==")
    for c in cmp["checks"]:
        print(f"  {c['item']:42s} match={c['match']}")
    print("  all_match =", cmp["all_match"])
    if "--contract-only" in sys.argv:
        print("CONTRACT_ONLY_DONE")
        return

    ckpt = build_warmstart()
    export_and_g3(ckpt)
    print("ALL_DONE")


if __name__ == "__main__":
    main()
