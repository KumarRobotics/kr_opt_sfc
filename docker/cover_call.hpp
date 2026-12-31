// Shared by cover_bench.cpp (the authors' headers) and cover_fixed.cpp (a copy with switches).
#ifndef COVER_CALL_HPP
#define COVER_CALL_HPP
#include <vector>
#include <Eigen/Eigen>

struct Config { int iters; double l, alpha; bool debug; int fix; }; // fix: -1 = the authors' headers

struct CoverOut
{
    std::vector<Eigen::MatrixX4d> polys;
    std::vector<Eigen::Vector3d> wps;
    double traj_cost = -1;
    std::vector<int> lbfgs;                 // return code of every waypoint step (copy only)
    std::vector<int> lbfgs_ellipsoid;        // the same for the ellipsoid step, in any order
    std::vector<Eigen::Vector2d> grad_error; // relative error of the gradient, cost (copy, probe only)
};

// parameters of opt_sfc/config/sfc.yaml, set without a ROS master
template <class Cover>
void setParameters(Cover &o, const Config &c)
{
    o.max_iter = c.iters, o.max_inner_iter = 1, o.max_time = 1.0, o.parallel = true;
    o.MaxVelBox = o.MaxAccBox = 3.0, o.smooth_mu = 1e-2, o.epsilon = 1e-5, o.rho = 1e5;
    o.progress = c.alpha, o.damping = 0.95, o.obj_type = 0, o.debug = c.debug, o.traj_cost = -1;
    o.bd.setZero();
    for (int i = 0; i < 6; i++) o.bd(i, i / 2) = i % 2 ? -1.0 : 1.0;
}

void coverFixed(const Eigen::MatrixXd &ini, const Eigen::MatrixXd &fin, const std::vector<Eigen::Vector3d> &pc,
                const Eigen::Vector3d &lo, const Eigen::Vector3d &hi, const Config &c, bool probe,
                const std::vector<Eigen::Vector3d> &route, CoverOut &out);
#endif
