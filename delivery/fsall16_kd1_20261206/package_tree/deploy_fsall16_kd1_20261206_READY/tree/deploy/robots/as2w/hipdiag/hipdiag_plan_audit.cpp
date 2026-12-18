// Standalone hipdiag sweep-plan re-audit (read-only, no DDS).
//
// Runs the exact publisher-side plan auditor (Controller::load_plan)
// against a plan CSV so a session can preflight the actual sweep file
// before the publisher starts. Exit 0 = plan accepted (prints the same
// HIPDIAG_PLAN summary the publisher prints); nonzero = rejected (the
// publisher would refuse to start with this plan).
//
// Usage: as2w_hipdiag_plan_audit <deploy.yaml> <plan.csv>

#include "hipdiag_controller.hpp"

#include <exception>
#include <iostream>

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: as2w_hipdiag_plan_audit <deploy.yaml> <plan.csv>\n";
        return 2;
    }
    try {
        const auto config = as2w_hipdiag_deploy::load_config(argv[1]);
        as2w_hipdiag_deploy::Controller controller(config);
        controller.load_plan(argv[2]);
        std::cout << "HIPDIAG_PLAN_AUDIT PASS " << argv[2] << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "HIPDIAG_PLAN_AUDIT FAIL " << argv[2] << ": " << e.what()
                  << '\n';
        return 1;
    }
}
