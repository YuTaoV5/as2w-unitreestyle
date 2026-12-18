// Offline tape parity for the FLATSTEP C++ port (CHECKLIST §3.3).
//
// Input is a CSV exported from the delivered sensor tape
// (01_策略/parity/sensor_tape.json) by 部署参考/1126_踏步/_work/export_tape_csv.py:
//
//   scen,q0..q15,dq0..dq15,gx,gy,gz,qw,qx,qy,qz,vx,vy,wz,
//   ref_obs0..ref_obs56,ref_action0..ref_action15,clean_action0..clean_action15
//
// `ref_action` is the action the TRAINING side recorded (produced from the
// NOISY observation); `clean_action` is ONNX(obs57_clean), i.e. what the
// deployment path must reproduce. The action/target checks use the latter.
//
// 16 + 16 + 3 + 4 + 3 + 57 + 16 fields after the scenario id. Joint columns are
// in CONTRACT (policy) order, i.e. exactly the order SensorState expects.
//
// Exit code 0 only when every checked quantity is inside its threshold:
//   obs    max|d| < 1e-5
//   action max|d| < 1e-5   (same ONNX, so typically <1e-6)
//   target max|d| < 1e-5   (leg q + wheel dq; the reference is recomputed in
//                           float64 from the CSV action while this
//                           implementation is float32 end to end, so the
//                           residual is float32 rounding, ~1e-5 relative to a
//                           0.25 rad action scale)
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "fsall16_kd1_controller.hpp"

namespace fs = as2w_fsall16_kd1_deploy;

namespace {
std::vector<std::string> split(const std::string& line, char delim) {
    std::vector<std::string> out;
    std::string cell;
    std::istringstream ss(line);
    while (std::getline(ss, cell, delim)) out.push_back(cell);
    return out;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "usage: " << argv[0] << " <deploy.yaml> <r152_measured.map> <tape.csv>\n";
        return 2;
    }
    // The map is not used (SensorState is already in contract order and the
    // target side is checked before the DDS remap), but the argument keeps the
    // invocation identical to the field binary so an operator cannot forget it.
    (void)argv[2];

    const auto config = fs::load_config(argv[1]);
    fs::Controller controller(config);
    controller.arm();
    controller.replay_ignore_envelope();  // parity must cover the tape's range
    controller.replay_ignore_ramp();      // the tape command is already shaped

    std::ifstream in(argv[3]);
    if (!in) {
        std::cerr << "cannot open tape " << argv[3] << "\n";
        return 2;
    }
    std::string line;
    if (!std::getline(in, line)) return 2;  // header

    const std::size_t expected = 1 + 16 + 16 + 3 + 4 + 3 + 57 + 16 + 16;
    double obs_err = 0, act_err = 0, tgt_err = 0, tape_act_err = 0;
    long frames = 0, skipped = 0;
    std::string scen, prev_scen;
    double worst_obs_frame = 0, worst_act_frame = 0;

    while (std::getline(in, line)) {
        if (line.empty()) continue;
        const auto f = split(line, ',');
        if (f.size() != expected) {
            std::cerr << "bad row width " << f.size() << " (want " << expected << ")\n";
            return 2;
        }
        scen = f[0];
        if (scen != prev_scen) {  // scenario boundary: the tape resets history
            controller.stop();
            controller.arm();
            prev_scen = scen;
        }
        std::size_t k = 1;
        fs::SensorState s;
        // The CSV carries the tape's POLICY-order joint vectors; SensorState is
        // configuration order (that is what the shared publisher fills), so map
        // it here and let the controller convert back with Pol2Cfg.
        for (std::size_t i = 0; i < fs::MotorCount; ++i)
            s.position[fs::Pol2Cfg[i]] = std::stof(f[k++]);
        for (std::size_t i = 0; i < fs::MotorCount; ++i)
            s.velocity[fs::Pol2Cfg[i]] = std::stof(f[k++]);
        for (std::size_t i = 0; i < 3; ++i) s.gyro[i] = std::stof(f[k++]);
        for (std::size_t i = 0; i < 4; ++i) s.body_to_world_wxyz[i] = std::stof(f[k++]);
        fs::Vector3 cmd{std::stof(f[k++]), std::stof(f[k++]), std::stof(f[k++])};
        std::array<float, fs::ObsDim> ref_obs{};
        for (std::size_t i = 0; i < fs::ObsDim; ++i) ref_obs[i] = std::stof(f[k++]);
        std::array<float, fs::ActionDim> ref_act{};
        for (std::size_t i = 0; i < fs::ActionDim; ++i) ref_act[i] = std::stof(f[k++]);
        std::array<float, fs::ActionDim> clean_act{};
        for (std::size_t i = 0; i < fs::ActionDim; ++i) clean_act[i] = std::stof(f[k++]);

        // Inject the action the training side actually fed back on this frame
        // (the tape's obs[41:57] IS that history), so the wrapper is compared
        // on identical inputs rather than through our own recurrence.
        fs::Motors hist{};
        for (std::size_t i = 0; i < fs::MotorCount; ++i) hist[i] = ref_obs[41 + i];
        controller.replay_set_last_action(hist);
        auto targets = controller.step(s, cmd, .002f);
        if (!targets.active) {
            ++skipped;
            continue;
        }
        const auto& obs = controller.last_observation();
        const auto& act = controller.last_raw_action();
        for (std::size_t i = 0; i < 57; ++i) {
            // The history slot is now injected, so every dimension is checked.

            const double d = std::abs(static_cast<double>(obs[i]) - ref_obs[i]);
            if (d > obs_err) { obs_err = d; worst_obs_frame = static_cast<double>(frames); }
        }
        for (std::size_t i = 0; i < fs::ActionDim; ++i) {
            // clean_act = python ONNX(obs57_clean), the deployment reference.
            const double d = std::abs(static_cast<double>(act[i]) - clean_act[i]);
            if (d > act_err) { act_err = d; worst_act_frame = static_cast<double>(frames); }
            // The training-side action is kept as a traceability number only.
            tape_act_err = std::max(tape_act_err,
                                    std::abs(static_cast<double>(ref_act[i]) - clean_act[i]));
        }
        // Targets: the delivered wrapper is q = default + a*scale (legs) and
        // dq = a*5 (wheels); recomputed here from the DELIVERED action so the
        // check is independent of our action path.
        for (std::size_t i = 0; i < fs::LegJointCount; ++i) {
            const double want = fs::Defaults[i] + clean_act[i] * fs::LegScalePolicy[i];
            const double got = targets.motors[fs::Pol2Cfg[i]].q;
            tgt_err = std::max(tgt_err, std::abs(got - want));
        }
        for (std::size_t i = 0; i < 4; ++i) {
            const double want = clean_act[12 + i] * fs::WheelScale;
            const double got = targets.motors[fs::Pol2Cfg[12 + i]].dq;
            tgt_err = std::max(tgt_err, std::abs(got - want));
        }
        ++frames;
    }

    std::printf("FSALL16_KD1_TAPE_PARITY frames=%ld skipped=%ld\n", frames, skipped);
    std::printf("  (tape raw_action16 vs ONNX(clean) = %.3e -- the tape action was"
                " produced from the NOISY obs; informational)\n", tape_act_err);
    std::printf("  obs    max|d| = %.3e  (threshold 1e-5)  worst frame %.0f\n", obs_err, worst_obs_frame);
    std::printf("  action max|d| = %.3e  (threshold 1e-5)  worst frame %.0f\n", act_err, worst_act_frame);
    std::printf("  target max|d| = %.3e  (threshold 1e-5, float32 rounding)\n", tgt_err);
    const bool ok = frames > 0 && obs_err < 1e-5 && act_err < 1e-5 && tgt_err < 1e-5;
    std::printf("FSALL16_KD1_TAPE_PARITY %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
