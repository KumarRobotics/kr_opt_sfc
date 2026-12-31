// The same optimizer from a copy of sfc_utils_opt.hpp with switches (docker/cover_switches.patch),
// to measure the effect of single lines. The namespaces are renamed in bench.cmake, so both versions fit in one program.
#include <mutex>
#include <ros/ros.h>
#include "cover_call.hpp"
#define private public
#include "sfc/sfc_cover_opt.hpp"
#undef private

namespace cover_switch
{
    int bits = 0;
    static bool probing = false;
    static CoverOut *rec = nullptr;
    static std::mutex lock;
    void result(int res) { rec->lbfgs.push_back(res); }
    void resultEllipsoid(int res)
    {
        std::lock_guard<std::mutex> g(lock);
        rec->lbfgs_ellipsoid.push_back(res);
    }

    // analytic gradient against central differences at the starting point of L-BFGS
    void probe(double (*f)(void *, const Eigen::VectorXd &, Eigen::VectorXd &), void *data, const Eigen::VectorXd &xi)
    {
        if (!probing) return;
        Eigen::VectorXd g(xi.size()), fd(xi.size()), tmp(xi.size()), x = xi;
        const double h = 1e-6, cost = f(data, xi, g);
        for (int i = 0; i < xi.size(); i++)
        {
            x(i) = xi(i) + h;
            const double up = f(data, x, tmp);
            x(i) = xi(i) - h;
            fd(i) = (up - f(data, x, tmp)) / (2 * h);
            x(i) = xi(i);
        }
        rec->grad_error.emplace_back((g - fd).norm() / std::max(fd.norm(), 1e-9), cost);
    }
}

void coverFixed(const Eigen::MatrixXd &ini, const Eigen::MatrixXd &fin, const std::vector<Eigen::Vector3d> &pc,
                const Eigen::Vector3d &lo, const Eigen::Vector3d &hi, const Config &c, bool probe,
                const std::vector<Eigen::Vector3d> &route, CoverOut &out)
{
    cover_switch::bits = c.fix, cover_switch::probing = probe, cover_switch::rec = &out;
    sco::OptConvexCover o;
    setParameters(o, c);
    sfc_vis vis;
    o.setVisualizer(vis);
    o.convexCover(ini, fin, pc, lo, hi, c.l, route, out.polys);
    out.wps = vis.rec->wps, out.traj_cost = o.traj_cost;
}
