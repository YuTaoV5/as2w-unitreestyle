// LAND offline sensor-tape replay (parity only; never part of the field
// binary). Reads one CSV row per 50 Hz frame and prints the observation the
// controller actually fed the actor, the post-wrapper action and the published
// targets, so tools/land_cpp_parity.py can compare them against the delivered
// replay/sensor_tape.npz frame by frame.
//
// Row format (no header, '#' comments allowed):
//   t,qw,qx,qy,qz,gx,gy,gz,
//   q0..q15 (CONFIG order, model frame),
//   dq0..dq15 (CONFIG order),
//   h0..h15 (history_in, POLICY order, delivered),
//   landed (0/1)
// = 1 + 4 + 3 + 16 + 16 + 16 + 1 = 57 columns.
//
// Usage: as2w_land_replay models/land/deploy.yaml tape.csv [max_rows]
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "land_controller.hpp"

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: " << argv[0]
                  << " models/land/deploy.yaml tape.csv [max_rows]\n";
        return 2;
    }
    const std::size_t max_rows = argc > 3
        ? static_cast<std::size_t>(std::atoi(argv[3])) : 0;
    auto config = as2w_land_deploy::load_config(argv[1]);
    as2w_land_deploy::Controller controller(config);
    controller.arm();

    std::ifstream in(argv[2]);
    if (!in) {
        std::cerr << "cannot open " << argv[2] << '\n';
        return 2;
    }
    std::cout << std::setprecision(9);
    std::string line;
    std::size_t rows = 0;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::vector<float> cells;
        std::istringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) cells.push_back(std::stof(cell));
        if (cells.size() != 57) {
            std::cerr << "row " << rows << " has " << cells.size()
                      << " columns, expected 57\n";
            return 3;
        }
        as2w_land_deploy::SensorState s{};
        const float gx = cells[5], gy = cells[6], gz = cells[7];
        s.gyro = {gx, gy, gz};
        s.body_to_world_wxyz = {cells[1], cells[2], cells[3], cells[4]};
        for (std::size_t i = 0; i < as2w_land_deploy::MotorCount; ++i) {
            s.position[i] = cells[8 + i];
            s.velocity[i] = cells[24 + i];
        }
        as2w_land_deploy::Motors history{};
        for (std::size_t i = 0; i < as2w_land_deploy::MotorCount; ++i)
            history[i] = cells[40 + i];
        controller.replay_set_history(history);
        controller.replay_set_landed(cells[56] > .5f);

        const auto targets = controller.step(s, 0.f);
        if (!targets.active) {
            std::cout << "LAND_INACTIVE row=" << rows << '\n';
            return 4;
        }
        std::cout << "LAND_OBS";
        for (auto v : controller.last_observation()) std::cout << ' ' << v;
        std::cout << "\nLAND_MODEL_RAW";
        for (auto v : controller.last_model_action()) std::cout << ' ' << v;
        std::cout << "\nLAND_RAW";
        for (auto v : controller.last_raw_action()) std::cout << ' ' << v;
        std::cout << "\nLAND_TARGET";
        for (const auto& m : targets.motors) std::cout << ' ' << m.q;
        std::cout << "\nLAND_WHEEL_DQ";
        for (std::size_t i = as2w_land_deploy::LegJointCount;
             i < as2w_land_deploy::MotorCount; ++i)
            std::cout << ' ' << targets.motors[i].dq;
        std::cout << "\nLAND_GAIN";
        for (const auto& m : targets.motors)
            std::cout << ' ' << m.kp << ' ' << m.kd;
        std::cout << "\nLAND_LANDED " << (targets.landed ? 1 : 0) << '\n';
        ++rows;
        if (max_rows && rows >= max_rows) break;
    }
    std::cout << "LAND_REPLAY_ROWS " << rows << '\n';
    return 0;
}
