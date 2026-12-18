#include "armd_controller.hpp"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

// Offline parity replay for the armD controller.
//
// Fixture rows (whitespace separated, one policy frame per row):
//   elapsed quat_w quat_x quat_y quat_z gyro_x gyro_y gyro_z
//   q0..q15 (policy order) dq0..dq15 vx_cmd vy_cmd wz_cmd
//
// gyro must be the BODY-FRAME angular velocity (training/IMU semantics).
// Each fixture file is one continuous segment: the controller is armed fresh
// (previous action zero, clock tick 0), matching how the reference tape
// records settle -> case runs. Every step prints:
//   ARMD_OBS,<elapsed>,<obs 0..64>
//   ARMD_TARGET,<elapsed>,<wrapped action 0..15>,<leg q 0..11>,<wheel dispatch 12..15>,<ff_mag>

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: as2w_armd_replay deploy.yaml fixture.txt\n";
        return 2;
    }
    try {
        as2w_armd_deploy::Controller c(as2w_armd_deploy::load_config(argv[1]));
        std::ifstream input(argv[2]);
        if (!input) throw std::runtime_error("Cannot open fixture");
        c.arm();
        int n = 0;
        float elapsed;
        while (input >> elapsed) {
            as2w_armd_deploy::SensorState s;
            for (auto& v : s.body_to_world_wxyz) if (!(input >> v)) throw std::runtime_error("quat");
            for (auto& v : s.gyro) if (!(input >> v)) throw std::runtime_error("gyro");
            for (auto& v : s.position) if (!(input >> v)) throw std::runtime_error("position");
            for (auto& v : s.velocity) if (!(input >> v)) throw std::runtime_error("velocity");
            as2w_armd_deploy::Vector3 command{};
            for (auto& v : command) if (!(input >> v)) throw std::runtime_error("command");
            const auto target = c.step(s, command, .02f);
            if (!target.active) throw std::runtime_error("Controller disarmed");
            std::cout << std::setprecision(9) << "ARMD_OBS," << elapsed;
            for (auto v : c.last_observation()) std::cout << ',' << v;
            std::cout << '\n';
            std::cout << std::setprecision(9) << "ARMD_TARGET," << elapsed;
            for (auto v : target.action) std::cout << ',' << v;
            for (std::size_t i = 0; i < 12; ++i) std::cout << ',' << target.motors[i].q;
            for (std::size_t i = 12; i < 16; ++i) std::cout << ',' << target.motors[i].dq;
            std::cout << ',' << c.last_gyro_ff_magnitude() << '\n';
            ++n;
        }
        if (!n) throw std::runtime_error("Empty fixture");
        std::cerr << "ARMD_REPLAY_FRAMES=" << n << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "armD replay failed: " << e.what() << '\n';
        return 1;
    }
}
