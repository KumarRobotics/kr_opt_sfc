// RILS baseline (Liu et al. 2017) through the public DecompUtil library. Map limits are added here,
// because add_global_bbox() in ellipsoid_decomp.h:115 uses the upper y limit for the lower one.
#include <decomp_util/ellipsoid_decomp.h>
#include <vector>

std::vector<Eigen::MatrixX4d> rilsCorridor(const std::vector<Eigen::Vector3d> &route,
                                           const std::vector<Eigen::Vector3d> &pc,
                                           const Eigen::Vector3d &lo, const Eigen::Vector3d &hi, double l)
{
    vec_Vec3f path(route.begin(), route.end()), obs(pc.begin(), pc.end());
    EllipsoidDecomp3D dec;
    dec.set_obs(obs);
    dec.set_local_bbox(Vec3f(l, l, l));
    dec.dilate(path);
    std::vector<Eigen::MatrixX4d> out;
    for (const auto &poly : dec.get_polyhedrons())
    {
        const auto hs = poly.hyperplanes();
        Eigen::MatrixX4d h(hs.size() + 6, 4);
        for (size_t i = 0; i < hs.size(); i++)
            h.row(i) << hs[i].n_.transpose(), -hs[i].n_.dot(hs[i].p_);
        for (int a = 0; a < 3; a++)
        {
            Eigen::RowVector4d up = Eigen::RowVector4d::Zero(), dn = up;
            up(a) = 1.0, up(3) = -hi(a);
            dn(a) = -1.0, dn(3) = lo(a);
            h.row(hs.size() + 2 * a) = up;
            h.row(hs.size() + 2 * a + 1) = dn;
        }
        out.push_back(h);
    }
    return out;
}
