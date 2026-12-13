#include "ur10/kinematics.hpp"

#include <cassert>
#include <iostream>

int main() {
    using namespace ur10;
    const Vec3 p0 = {0.55, -0.35, 0.45};
    const Vec3 p1 = {0.55,  0.40, 0.75};
    const auto wps = UR10Kinematics::interpolate_linear(p0, p1, 20);
    assert(wps.size() == 21);

    JointAngles q = {0.0, -1.2, 1.4, -1.5, -1.57, 0.0};
    double max_err = 0.0;
    for (const auto& wp : wps) {
        const auto res = UR10Kinematics::solve_position_ik_dls(wp, q, 250, 1e-5, 0.05);
        assert(res.converged);
        if (res.position_error_m > max_err) max_err = res.position_error_m;
        q = res.joints;
    }
    std::cout << "[PASS] 21-waypoint UR10 linear trajectory converged, max_err = "
              << max_err * 1000.0 << " mm\n";
    assert(max_err < 1e-4);
    return 0;
}
