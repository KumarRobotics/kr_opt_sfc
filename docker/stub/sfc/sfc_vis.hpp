// Stand-in for opt_sfc/include/sfc/sfc_vis.hpp: records what the optimizer would draw,
// so that the authors' optimizer headers run unchanged without a ROS master.
#ifndef SFC_VIS_HPP
#define SFC_VIS_HPP
#include <memory>
#include <vector>
#include <ros/ros.h>
#include "gcopter/trajectory.hpp"
#include "gcopter/quickhull.hpp"
#include "sfc/sfc_utils.hpp"

struct VisRecord
{
    std::vector<Eigen::Vector3d> wps;
};

class sfc_vis
{
public:
    std::shared_ptr<VisRecord> rec = std::make_shared<VisRecord>();
    template <int D>
    void visualize(const Trajectory<D> &, const std::vector<Eigen::Vector3d> &w) { rec->wps = w; }
    void visualizePolytope(const std::vector<Eigen::MatrixX4d> &) {}
    void visualizeEllipsoids(const std::vector<Eigen::Matrix3d> &, const std::vector<Eigen::Vector3d> &,
                             const std::vector<Eigen::Vector3d> &) {}
};
#endif
