#include "ur10/kinematics.hpp"

#include <iomanip>
#include <iostream>

int main() {
    using namespace ur10;
    const Vec3 p0 = {0.55, -0.35, 0.45};
    const Vec3 p1 = {0.55,  0.40, 0.75};
    const auto waypoints = UR10Kinematics::interpolate_linear(p0, p1, 40);

    JointAngles q = {0.0, -1.2, 1.4, -1.5, -1.57, 0.0};
    std::cout << "idx,tx,ty,tz,ax,ay,az,err_mm,q1,q2,q3,q4,q5,q6\n";
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        const auto res = UR10Kinematics::solve_position_ik_dls(waypoints[i], q, 250, 1e-6, 0.05);
        q = res.joints;
        std::cout << i << "," << std::fixed << std::setprecision(5)
                  << waypoints[i][0] << "," << waypoints[i][1] << "," << waypoints[i][2] << ","
                  << res.achieved_pos[0] << "," << res.achieved_pos[1] << "," << res.achieved_pos[2] << ","
                  << res.position_error_m * 1000.0;
        for (double a : q) std::cout << "," << a;
        std::cout << "\n";
    }
    return 0;
}
