#include "ur10/kinematics.hpp"

#include <cmath>

namespace ur10 {

namespace {
constexpr double kPi = 3.14159265358979323846;

// Universal Robots UR10 Standard DH Parameters (meters, radians)
constexpr std::array<double, 6> kA = {0.0, -0.612, -0.5723, 0.0, 0.0, 0.0};
constexpr std::array<double, 6> kD = {0.1273, 0.0, 0.0, 0.163941, 0.1157, 0.0922};
constexpr std::array<double, 6> kAlpha = {kPi / 2.0, 0.0, 0.0, kPi / 2.0, -kPi / 2.0, 0.0};

bool solve_3x3(const double A[3][3], const double b[3], double x[3]) {
    double M[3][4];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) M[i][j] = A[i][j];
        M[i][3] = b[i];
    }
    for (int col = 0; col < 3; ++col) {
        int piv = col;
        for (int r = col + 1; r < 3; ++r)
            if (std::fabs(M[r][col]) > std::fabs(M[piv][col])) piv = r;
        if (std::fabs(M[piv][col]) < 1e-12) return false;
        if (piv != col) {
            for (int c = col; c < 4; ++c) std::swap(M[col][c], M[piv][c]);
        }
        const double inv = 1.0 / M[col][col];
        for (int c = col; c < 4; ++c) M[col][c] *= inv;
        for (int r = 0; r < 3; ++r) {
            if (r == col) continue;
            const double f = M[r][col];
            for (int c = col; c < 4; ++c) M[r][c] -= f * M[col][c];
        }
    }
    for (int i = 0; i < 3; ++i) x[i] = M[i][3];
    return true;
}
}  // namespace

Mat4 UR10Kinematics::dh_transform(double a, double alpha, double d, double theta) {
    const double ct = std::cos(theta), st = std::sin(theta);
    const double ca = std::cos(alpha), sa = std::sin(alpha);
    return {{
        {ct, -st * ca,  st * sa, a * ct},
        {st,  ct * ca, -ct * sa, a * st},
        {0.0,      sa,       ca,      d},
        {0.0,     0.0,      0.0,    1.0},
    }};
}

Mat4 UR10Kinematics::mat4_mul(const Mat4& a, const Mat4& b) {
    Mat4 out{};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) s += a[i][k] * b[k][j];
            out[i][j] = s;
        }
    return out;
}

Mat4 UR10Kinematics::forward_kinematics(const JointAngles& q) {
    Mat4 T = {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};
    for (std::size_t i = 0; i < 6; ++i) {
        T = mat4_mul(T, dh_transform(kA[i], kAlpha[i], kD[i], q[i]));
    }
    return T;
}

Vec3 UR10Kinematics::end_effector_position(const JointAngles& q) {
    const Mat4 T = forward_kinematics(q);
    return {T[0][3], T[1][3], T[2][3]};
}

std::vector<Vec3> UR10Kinematics::interpolate_linear(const Vec3& p0, const Vec3& p1, std::size_t segments) {
    std::vector<Vec3> pts;
    pts.reserve(segments + 1);
    for (std::size_t i = 0; i <= segments; ++i) {
        const double s = static_cast<double>(i) / static_cast<double>(segments);
        pts.push_back({
            p0[0] + s * (p1[0] - p0[0]),
            p0[1] + s * (p1[1] - p0[1]),
            p0[2] + s * (p1[2] - p0[2]),
        });
    }
    return pts;
}

IKResult UR10Kinematics::solve_position_ik_dls(const Vec3& target,
                                               const JointAngles& q_init,
                                               int max_iters,
                                               double tol_m,
                                               double damping) {
    JointAngles q = q_init;
    const double eps = 1e-6;
    const double lam2 = damping * damping;

    for (int iter = 0; iter < max_iters; ++iter) {
        const Vec3 p = end_effector_position(q);
        const double e[3] = {target[0] - p[0], target[1] - p[1], target[2] - p[2]};
        const double err = std::sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
        if (err < tol_m) {
            return {q, p, err, iter, true};
        }

        // Numerical 3x6 positional Jacobian
        double J[3][6];
        for (std::size_t j = 0; j < 6; ++j) {
            JointAngles qp = q;
            qp[j] += eps;
            const Vec3 pp = end_effector_position(qp);
            J[0][j] = (pp[0] - p[0]) / eps;
            J[1][j] = (pp[1] - p[1]) / eps;
            J[2][j] = (pp[2] - p[2]) / eps;
        }

        // Solve (J J^T + lambda^2 I) y = e, then dq = J^T y
        double A[3][3] = {};
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                double s = (r == c) ? lam2 : 0.0;
                for (int k = 0; k < 6; ++k) s += J[r][k] * J[c][k];
                A[r][c] = s;
            }
        }
        double y[3] = {};
        if (!solve_3x3(A, e, y)) break;
        for (std::size_t j = 0; j < 6; ++j) {
            const double dq = J[0][j] * y[0] + J[1][j] * y[1] + J[2][j] * y[2];
            q[j] += 0.6 * dq;
        }
    }

    const Vec3 p_end = end_effector_position(q);
    const double err = std::sqrt(std::pow(target[0] - p_end[0], 2) +
                                 std::pow(target[1] - p_end[1], 2) +
                                 std::pow(target[2] - p_end[2], 2));
    return {q, p_end, err, max_iters, err < tol_m};
}

}  // namespace ur10
