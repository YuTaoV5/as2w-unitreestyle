#include "hs6100_controller.hpp"

#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

// Offline fixture replay for the HS6100 controller (build with
// AS2W_HS6100_REPLAY_TESTING; the field binary never defines it).
//
// The HS6100 chain is stateless outside the control layer: the layer's state is
// (mode, k_leg, k_wheel, vx_ref/vy_ref/vy_int, stance_alpha, rate-limit
// previous targets) and `last_action` (observation slot 41..56), all of which
// follow deterministically from the sensor/command stream. The replay therefore
// runs the REAL step() path over the delivered 550-frame tape
// (replay/tape_10s.csv, rendered to a whitespace CSV by
// tools/hs6100_cpp_parity.py) with NO state injection.
//
// The ONE test-only difference from the field path is the measured body speed:
// the tape records the simulator's true vx/vy (make_tape.py), while the field
// build can only use wheel odometry. step_with_meas() injects the tape's values
// so the delivered chain (obs -> raw -> layer -> targets) is compared
// frame-for-frame, exactly like the package's own replay/verify_replay.py.
// tools/hs6100_cpp_parity.py additionally reports the wheel-odometry variant
// (field meas path) as a separate, documented delta.
//
// Fixture rows (whitespace CSV, one row per tape frame):
//   reset(1) quat_wxyz(4) gyro(3) vx(1) vy(1) wz(1) cmd(3) q16(16) dq16(16)
//   expected_obs(57) expected_raw(16) leg_target(12) wheel_dq(4)
// reset=1 on the FIRST row only (one episode; the tape's hold -> +1.5 m/s ->
// brake -> hold sequence runs through a single reset, as in the package).
//
// Output: per-channel max abs errors and HS6100_REPLAY_PASS / FAIL; exit 0 only
// when every channel is inside its threshold.

namespace {

// Thresholds follow the established cross-arch parity standard (stair20 /
// himstrict, 2026-11-27/30): 1e-5 for obs/raw, 1e-4 for leg targets, 1e-3 for
// wheel dq. The ONNX actor itself differs from the delivered TorchScript by
// 3.6e-6 on this tape (model/parity_onnx.json), which is exactly the observed
// raw/obs residual; the targets inherit it through the 0.125-0.25 / 5.0 scales.
constexpr double kTolObs = 1e-5;
constexpr double kTolRaw = 1e-5;
constexpr double kTolLegQ = 1e-4;
constexpr double kTolWheelDq = 1e-3;

std::vector<double> read_row(std::ifstream& in, std::size_t n) {
    std::vector<double> v(n);
    for (std::size_t i = 0; i < n; ++i)
        if (!(in >> v[i])) throw std::runtime_error("fixture row truncated");
    return v;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || argc > 3) {
        std::cerr << "usage: hs6100_replay <fixture.csv> [--field-meas]\n";
        return 2;
    }
    // --field-meas: run the DEPLOYMENT measurement path (wheel odometry, vy 0)
    // instead of injecting the tape's true vx/vy. The comparison against the
    // tape then quantifies what the field estimate costs; it is reported, not
    // gated (the gate is the contract parity run).
    const bool field_meas = argc == 3 && std::string(argv[2]) == "--field-meas";
    std::ifstream in(argv[1]);
    if (!in) {
        std::cerr << "cannot open fixture " << argv[1] << "\n";
        return 2;
    }
    using namespace as2w_hs6100_deploy;
    const char* yaml_env = std::getenv("HS6100_DEPLOY_YAML");
    if (!yaml_env) {
        std::cerr << "HS6100_DEPLOY_YAML not set\n";
        return 2;
    }
    Controller controller(load_config(std::filesystem::path(yaml_env)));
    controller.arm();

    double max_obs = 0, max_raw = 0, max_leg_q = 0, max_wheel_dq = 0;
    unsigned frames = 0;
    try {
        for (;;) {
            const auto reset = read_row(in, 1);
            const auto quat = read_row(in, 4);
            const auto gyro = read_row(in, 3);
            const auto meas_v = read_row(in, 3);
            const auto cmd = read_row(in, 3);
            const auto q16 = read_row(in, 16);
            const auto dq16 = read_row(in, 16);
            const auto obs = read_row(in, ObsDim);
            const auto raw = read_row(in, ActionDim);
            const auto leg_q = read_row(in, LegJointCount);
            const auto wheel_dq = read_row(in, 4);

            SensorState s{};
            for (std::size_t i = 0; i < 4; ++i) s.body_to_world_wxyz[i] = static_cast<float>(quat[i]);
            for (std::size_t i = 0; i < 3; ++i) s.gyro[i] = static_cast<float>(gyro[i]);
            for (std::size_t i = 0; i < MotorCount; ++i) {
                s.position[i] = static_cast<float>(q16[i]);
                s.velocity[i] = static_cast<float>(dq16[i]);
            }
            if (reset[0] > 0.5) controller.arm();
            const Vector3 cmd_v{static_cast<float>(cmd[0]), static_cast<float>(cmd[1]),
                                static_cast<float>(cmd[2])};
            const Targets t = field_meas
                ? controller.step(s, cmd_v, 0.f)
                : controller.step_with_meas(s, cmd_v, 0.f,
                                            static_cast<float>(meas_v[0]),
                                            static_cast<float>(meas_v[1]));
            if (!t.active) {
                std::cerr << "controller disarmed at frame " << frames << "\n";
                return 1;
            }
            const auto& got_obs = controller.last_observation();
            for (std::size_t i = 0; i < ObsDim; ++i)
                max_obs = std::max(max_obs,
                    std::abs(static_cast<double>(got_obs[i]) - obs[i]));
            const auto& got_raw = controller.last_raw_action();
            for (std::size_t i = 0; i < ActionDim; ++i)
                max_raw = std::max(max_raw,
                    std::abs(static_cast<double>(got_raw[i]) - raw[i]));
            for (std::size_t i = 0; i < LegJointCount; ++i) {
                if (std::abs(t.motors[i].kp - LegKp) > 1e-6f ||
                    std::abs(t.motors[i].kd - LegKd) > 1e-6f ||
                    t.motors[i].dq != 0.f)
                    throw std::runtime_error("leg target contract mismatch in replay");
                max_leg_q = std::max(max_leg_q,
                    std::abs(static_cast<double>(t.motors[i].q) - leg_q[i]));
            }
            for (std::size_t i = 0; i < 4; ++i) {
                if (t.motors[LegJointCount + i].kp != WheelKp ||
                    std::abs(t.motors[LegJointCount + i].kd - WheelKd) > 1e-6f ||
                    t.motors[LegJointCount + i].q != 0.f)
                    throw std::runtime_error("wheel target contract mismatch in replay");
                max_wheel_dq = std::max(max_wheel_dq,
                    std::abs(static_cast<double>(t.motors[LegJointCount + i].dq) - wheel_dq[i]));
            }
            ++frames;
        }
    } catch (const std::runtime_error& e) {
        if (std::string(e.what()) != "fixture row truncated" || frames == 0) {
            std::cerr << "replay error after " << frames << " frames: " << e.what() << "\n";
            return 1;
        }
    }

    std::cout << "HS6100_REPLAY frames=" << frames
              << " max|obs|=" << max_obs
              << " max|raw|=" << max_raw
              << " max|leg_q|=" << max_leg_q
              << " max|wheel_dq|=" << max_wheel_dq << '\n';
    const bool pass = frames > 0 && max_obs <= kTolObs && max_raw <= kTolRaw &&
        max_leg_q <= kTolLegQ && max_wheel_dq <= kTolWheelDq;
    std::cout << (pass ? "HS6100_REPLAY_PASS" : "HS6100_REPLAY_FAIL") << '\n';
    return pass ? 0 : 1;
}
