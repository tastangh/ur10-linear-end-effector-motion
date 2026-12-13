#ifndef UR10_KINEMATICS_HPP
#define UR10_KINEMATICS_HPP

#include <array>
#include <cstddef>
#include <vector>

namespace ur10 {

using JointAngles = std::array<double, 6>;
using Vec3 = std::array<double, 3>;
using Mat4 = std::array<std::array<double, 4>, 4>;

struct IKResult {
    JointAngles joints{};
    Vec3 achieved_pos{};
    double position_error_m = 0.0;
    int iterations = 0;
    bool converged = false;
};

class UR10Kinematics {
public:
    static Mat4 dh_transform(double a, double alpha, double d, double theta);
    static Mat4 mat4_mul(const Mat4& a, const Mat4& b);
    static Mat4 forward_kinematics(const JointAngles& q);
    static Vec3 end_effector_position(const JointAngles& q);

    static std::vector<Vec3> interpolate_linear(const Vec3& p0, const Vec3& p1, std::size_t segments);
    static IKResult solve_position_ik_dls(const Vec3& target,
                                          const JointAngles& q_init,
                                          int max_iters = 200,
                                          double tol_m = 1e-5,
                                          double damping = 0.05);
};

}  // namespace ur10

#endif  // UR10_KINEMATICS_HPP
