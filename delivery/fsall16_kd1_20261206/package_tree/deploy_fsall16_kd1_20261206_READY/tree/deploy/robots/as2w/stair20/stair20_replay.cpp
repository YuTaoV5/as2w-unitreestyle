#include "stair20_controller.hpp"

#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

// Offline fixture replay for the STAIR20 controller (build with
// AS2W_STAIR20_REPLAY_TESTING; the field binary never defines it).
//
// The STAIR20 controller carries NO hidden filter state (no low-pass, no
// integrator): its only state is the 6-frame history and last_action, both of
// which follow deterministically from the sensor stream itself. The replay
// therefore runs the REAL step() path over the delivered 180-frame tape
// (replay/tape_contract.json, rendered to a whitespace CSV by
// tools/stair20_cpp_parity.py) with no state injection at all.
//
// Fixture rows (whitespace CSV, one row per tape frame):
//   reset(1) quat_wxyz(4) gyro_body(3) cmd(3) q16(16) dq16(16)
//   expected_obs(342) expected_raw(16) leg_target(12) wheel_dq(4)
// reset=1 on the FIRST row only: the delivered tape is ONE episode whose
// history starts at row 0 and continues across the settle -> climb command
// step (verify_offline.py pushes history without a reset at the segment
// boundary). The replay re-arms the controller on reset rows.
//
// Output: per-run max abs errors and STAIR20_REPLAY_PASS / FAIL; exit 0 only
// when every channel is inside its threshold.

namespace {

// Thresholds follow the established cross-arch parity standard (himstrict,
// 2026-11-27): 1e-5 for obs/raw, 1e-4 for leg targets, 1e-3 for wheel dq
// (10x the raw magnitude). The package's own verify_offline.py reaches
// frame 5.9e-8 / obs 6.0e-8 / raw 8.9e-7 / target 8.9e-6 on the same tape.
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
    if (argc != 2) {
        std::cerr << "usage: stair20_replay <fixture.csv>\n";
        return 2;
    }
    std::ifstream in(argv[1]);
    if (!in) {
        std::cerr << "cannot open fixture " << argv[1] << "\n";
        return 2;
    }

    using namespace as2w_stair20_deploy;
    // The fixture generator pins the deploy.yaml path via the environment so
    // the replay loads the same contract the field binary loads.
    const char* yaml_env = std::getenv("STAIR20_DEPLOY_YAML");
    if (!yaml_env) {
        std::cerr << "STAIR20_DEPLOY_YAML not set\n";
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
            if (reset[0] > 0.5) controller.arm();  // episode start (row 0 only)
            const Targets t = controller.step(
                s, Vector3{static_cast<float>(cmd[0]), static_cast<float>(cmd[1]),
                           static_cast<float>(cmd[2])},
                0.f);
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
                    std::abs(t.motors[i].kd - LegKd) > 1e-6f)
                    throw std::runtime_error("leg gain contract mismatch in replay");
                max_leg_q = std::max(max_leg_q,
                    std::abs(static_cast<double>(t.motors[i].q) - leg_q[i]));
            }
            for (std::size_t i = 0; i < 4; ++i) {
                if (t.motors[LegJointCount + i].kp != WheelKp ||
                    std::abs(t.motors[LegJointCount + i].kd - WheelKd) > 1e-6f)
                    throw std::runtime_error("wheel gain contract mismatch in replay");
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

    std::cout << "STAIR20_REPLAY frames=" << frames
              << " max|obs|=" << max_obs
              << " max|raw|=" << max_raw
              << " max|leg_q|=" << max_leg_q
              << " max|wheel_dq|=" << max_wheel_dq << '\n';
    const bool pass = frames > 0 && max_obs <= kTolObs && max_raw <= kTolRaw &&
        max_leg_q <= kTolLegQ && max_wheel_dq <= kTolWheelDq;
    std::cout << (pass ? "STAIR20_REPLAY_PASS" : "STAIR20_REPLAY_FAIL") << '\n';
    return pass ? 0 : 1;
}
