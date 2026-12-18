#include "t15_controller.hpp"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

// Sensor-level fixture replay for offline parity. Each row:
//   elapsed quat[4] gyro[3] position[16] velocity[16] command[3]
// A blank line re-arms the controller (case boundary in the tape).
// The quat only feeds the projected-gravity term; the fixture generator
// synthesizes a quat whose R^T[0,0,-1] equals the recorded gravity, so
// the C++ gravity path is exercised by the comparison too.
int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: as2w_t15_replay deploy.yaml sensor_fixture.txt\n";
        return 2;
    }
    try {
        as2w_t15_deploy::Controller c(as2w_t15_deploy::load_config(argv[1]));
        std::ifstream input(argv[2]);
        if (!input) throw std::runtime_error("Cannot open fixture");
        c.arm();
        int n = 0;
        float elapsed;
        std::string line;
        while (std::getline(input, line)) {
            if (line.empty()) { c.arm(); continue; }
            std::istringstream row(line);
            if (!(row >> elapsed)) throw std::runtime_error("elapsed");
            as2w_t15_deploy::SensorState s;
            for (auto& v : s.body_to_world_wxyz) if (!(row >> v)) throw std::runtime_error("quat");
            for (auto& v : s.gyro) if (!(row >> v)) throw std::runtime_error("gyro");
            for (auto& v : s.position) if (!(row >> v)) throw std::runtime_error("position");
            for (auto& v : s.velocity) if (!(row >> v)) throw std::runtime_error("velocity");
            as2w_t15_deploy::Vector3 command{};
            for (auto& v : command) if (!(row >> v)) throw std::runtime_error("command");
            const auto target = c.step(s, command, .02f);
            if (!target.active) throw std::runtime_error("Controller disarmed");
            std::cout << std::setprecision(9) << "T15_OBS," << elapsed;
            for (auto v : c.last_observation()) std::cout << ',' << v;
            std::cout << '\n';
            std::cout << std::setprecision(9) << "T15_TARGET," << elapsed;
            for (std::size_t i = 0; i < 12; ++i) std::cout << ',' << target.motors[i].q;
            for (std::size_t i = 12; i < 16; ++i) std::cout << ',' << target.motors[i].dq;
            std::cout << ',' << c.last_u_common() << ',' << c.last_u_yaw()
                      << ',' << c.last_vx_served()
                      << ',' << (c.last_watchdog_expired() ? 1 : 0)
                      << ',' << (c.last_zero_command() ? 1 : 0) << '\n';
            ++n;
        }
        if (!n) throw std::runtime_error("Empty fixture");
        std::cerr << "T15_REPLAY_FRAMES=" << n << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "T15 replay failed: " << e.what() << '\n';
        return 1;
    }
}
