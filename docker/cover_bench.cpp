// Headless benchmark around the authors' optimizer (opt_sfc headers unchanged).
// cover_bench <obstacle|clouds> <trials> <seed> <out.jsonl> <mapdir> <zsize> <rils 0|1> <iters,l,alpha,debug[,fix]>... [-- cloud.bin...]
//   fix: switches of cover_switches.patch on a copy of the headers; 64 more = also test the gradient
// cover_bench genmap <seed> <zsize> <out.bin>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <string>
#include <map_utils/struct_map_gen.hpp>
#include <ompl/util/RandomNumbers.h>
#include "gcopter/voxel_map.hpp"
#include "gcopter/flatness.hpp"
#include "gcopter/gcopter.hpp"
#define private public // read traj_cost / eval_data and set the parameters without a ROS master
#include "sfc/sfc_cover_opt.hpp"
#undef private
#include "cover_call.hpp"
#include "sfc/plan_path.hpp"

using Vec3 = Eigen::Vector3d;
using Polys = std::vector<Eigen::MatrixX4d>;
using Clock = std::chrono::steady_clock;
std::vector<Eigen::MatrixX4d> rilsCorridor(const std::vector<Vec3> &, const std::vector<Vec3> &,
                                           const Vec3 &, const Vec3 &, double);

struct Cloud { Vec3 origin, size; std::vector<float> xyz; };

static double ms(Clock::time_point a) { return std::chrono::duration<double, std::milli>(Clock::now() - a).count(); }

static Cloud obstacleMap(double seed, double zsize)
{
    param_env::BasicMapParams b;
    b.map_size_ << 20, 20, zsize;
    b.map_origin_ << -10, -10, 0;
    param_env::GridMapParams g;
    g.basic_mp_ = b;
    g.resolution_ = 0.1;
    param_env::MapGenParams p; // ratios of opt_sfc/launch/sfc.launch
    p.cylinder_ratio_ = 0.05, p.circle_ratio_ = 0.01, p.gate_ratio_ = 0.012, p.ellip_ratio_ = 0.05, p.poly_ratio_ = 0.05;
    p.w1_ = 0.1, p.w2_ = 0.7, p.w3_ = 1.8;
    p.add_noise_ = false;
    param_env::StructMapGenerator gen;
    gen.initParams(g);
    gen.randomUniMapGen(p, seed, false);
    pcl::PointCloud<pcl::PointXYZ> pc;
    gen.getPC(pc);
    Cloud c{b.map_origin_, b.map_size_, {}};
    for (const auto &q : pc.points) c.xyz.insert(c.xyz.end(), {q.x, q.y, q.z});
    return c;
}

static Cloud readCloud(const std::string &f) // 6 doubles (origin, size), then float32 xyz
{
    std::ifstream in(f, std::ios::binary | std::ios::ate);
    if (!in) throw std::runtime_error("cannot open " + f);
    const size_t n = (size_t(in.tellg()) - 48) / 4;
    in.seekg(0);
    Cloud c;
    in.read((char *)c.origin.data(), 24), in.read((char *)c.size.data(), 24);
    c.xyz.resize(n);
    in.read((char *)c.xyz.data(), n * 4);
    return c;
}

static void writeCloud(const std::string &f, const Cloud &c)
{
    std::ofstream o(f, std::ios::binary);
    o.write((const char *)c.origin.data(), 24), o.write((const char *)c.size.data(), 24);
    o.write((const char *)c.xyz.data(), c.xyz.size() * 4);
}

// same steps as SFCServer::mapCallBack (opt_sfc/src/sfc.cpp)
static voxel_map::VoxelMap voxelize(const Cloud &c)
{
    const Vec3 hi = c.origin + c.size;
    const Eigen::Vector3i n((hi(0) - c.origin(0)) / 0.1, (hi(1) - c.origin(1)) / 0.1, (hi(2) - c.origin(2)) / 0.1);
    voxel_map::VoxelMap m(n, c.origin, 0.1);
    for (size_t i = 0; i + 2 < c.xyz.size(); i += 3)
        if (std::isfinite(c.xyz[i]) && std::isfinite(c.xyz[i + 1]) && std::isfinite(c.xyz[i + 2]))
            m.setOccupied(Vec3(c.xyz[i], c.xyz[i + 1], c.xyz[i + 2]));
    m.dilate(std::ceil(0.2 / m.getScale()));
    return m;
}

template <class M> static void jmat(FILE *f, const char *key, const M &m)
{
    fprintf(f, ",\"%s\":[", key);
    for (int i = 0; i < m.rows(); i++)
    {
        fprintf(f, "%s[", i ? "," : "");
        for (int j = 0; j < m.cols(); j++) fprintf(f, "%s%.12g", j ? "," : "", double(m(i, j)));
        fprintf(f, "]");
    }
    fprintf(f, "]");
}

static Eigen::MatrixXd rowsOf(const std::vector<Vec3> &v)
{
    Eigen::MatrixXd m(v.size(), 3);
    for (size_t i = 0; i < v.size(); i++) m.row(i) = v[i].transpose();
    return m;
}

// trajectory with GCOPTER and the parameters of opt_sfc/config/sfc.yaml; writes corridor and trajectory
static bool report(FILE *f, const Polys &P, const Vec3 &s, const Vec3 &g, double t, const std::vector<Vec3> &wps, double j1)
{
    Eigen::VectorXd ev(4);
    std::vector<Vec3> inner;
    const bool valid = !P.empty() && sfc_utils::evaluatehPolys(P, s, g, ev, inner);
    fprintf(f, "\"valid\":%d,\"ms\":%.4f,\"j1\":%.8g,\"M\":%zu", valid, t, j1, P.size());
    jmat(f, "wps", rowsOf(wps));
    fprintf(f, ",\"polys\":[");
    for (size_t i = 0; i < P.size(); i++)
    {
        fprintf(f, "%s{\"i\":%zu", i ? "," : "", i);
        jmat(f, "h", P[i]);
        fprintf(f, "}");
    }
    fprintf(f, "]");
    if (!valid) return false;
    fprintf(f, ",\"volP\":%.10g,\"volO\":%.10g,\"centre_dist\":%.8g", ev(1), ev(2), ev(3));
    Eigen::Matrix3d a = Eigen::Matrix3d::Zero(), b = a;
    a.col(0) = s, b.col(0) = g;
    Eigen::VectorXd mag(5), pen(5), phy(6);
    mag << 3.0, 2.1, 1.05, 2.0, 12.0;
    pen << 1e4, 1e4, 1e4, 1e4, 1e5;
    phy << 0.61, 9.8, 0.70, 0.80, 0.01, 0.0001;
    gcopter::GCOPTER_PolytopeSFC opt;
    Trajectory<5> traj;
    const auto t0 = Clock::now();
    const bool ok = opt.setup(20.0, a, b, P, INFINITY, 1e-2, 16, mag, pen, phy) &&
                    std::isfinite(opt.optimize(traj, 1e-5)) && traj.getPieceNum() > 0;
    fprintf(f, ",\"traj_ok\":%d,\"traj_ms\":%.3f", ok, ms(t0));
    if (!ok) return true;
    fprintf(f, ",\"T\":[");
    for (int i = 0; i < traj.getPieceNum(); i++) fprintf(f, "%s%.12g", i ? "," : "", traj[i].getDuration());
    fprintf(f, "],\"coef\":[");
    for (int i = 0; i < traj.getPieceNum(); i++)
    {
        fprintf(f, "%s{\"i\":%d", i ? "," : "", i);
        jmat(f, "c", traj[i].getCoeffMat());
        fprintf(f, "}");
    }
    flatness::FlatnessMap fm;
    fm.reset(phy(0), phy(1), phy(2), phy(3), phy(4), phy(5));
    double thr, tmin = 1e9, tmax = 0, w = 0, tilt = 0;
    Eigen::Vector4d q;
    Vec3 om;
    for (double x = 0; x < traj.getTotalDuration(); x += 0.01)
    {
        fm.forward(traj.getVel(x), traj.getAcc(x), traj.getJer(x), 0.0, 0.0, thr, q, om);
        tmin = std::min(tmin, thr), tmax = std::max(tmax, thr), w = std::max(w, om.norm());
        tilt = std::max(tilt, std::acos(std::min(1.0, 1.0 - 2.0 * (q(1) * q(1) + q(2) * q(2)))));
    }
    fprintf(f, "],\"thr\":[%.5g,%.5g],\"rate\":%.5g,\"tilt\":%.5g", tmin, tmax, w, tilt);
    return true;
}

int main(int argc, char **argv)
{
    if (argc == 5 && std::string(argv[1]) == "genmap")
    {
        writeCloud(argv[4], obstacleMap(std::stod(argv[2]), std::stod(argv[3])));
        return 0;
    }
    if (argc < 9) return fprintf(stderr, "see the header of cover_bench.cpp\n"), 2;
    const std::string mode = argv[1], mapdir = argv[5];
    const int trials = std::stoi(argv[2]), seed = std::stoi(argv[3]);
    const double zsize = std::stod(argv[6]);
    const bool rils = std::stoi(argv[7]);
    std::vector<Config> cfg;
    std::vector<std::string> clouds;
    for (int i = 8, tail = 0; i < argc; i++)
    {
        int d;
        Config c;
        if (std::string(argv[i]) == "--") tail = 1;
        else if (tail) clouds.push_back(argv[i]);
        else if (sscanf(argv[i], "%d,%lf,%lf,%d,%d", &c.iters, &c.l, &c.alpha, &d, &(c.fix = -1)) >= 4) c.debug = d, cfg.push_back(c);
    }
    FILE *out = fopen(argv[4], "w");
    if (!out) return perror(argv[4]), 2;
    ros::Time::init();
    ompl::RNG::setSeed(seed);
    ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);
    std::default_random_engine eng(seed);
    int done = 0, attempts = 0, nopath = 0, invalid = 0;
    std::string cur;
    voxel_map::VoxelMap vm;
    Vec3 lo, hi;
    std::vector<Vec3> pc;
    for (int fails = 0; done < trials && fails < 200;)
    {
        // a new random map per accepted trial, or the clouds in turn
        const int id = mode == "obstacle" ? seed * 100000 + done : done % (int)clouds.size();
        const std::string name = mode == "obstacle" ? mapdir + "/map_" + std::to_string(id) + ".bin" : clouds[id];
        if (name != cur)
        {
            const Cloud c = mode == "obstacle" ? obstacleMap(id, zsize) : readCloud(name);
            if (mode == "obstacle") writeCloud(name, c);
            vm = voxelize(c);
            lo = vm.getOrigin(), hi = vm.getCorner();
            pc.clear();
            vm.getSurf(pc);
            cur = name, fails = 0;
        }
        attempts++, fails++;
        std::vector<Vec3> sg;
        std::uniform_real_distribution<double> rx(lo(0), hi(0)), ry(lo(1), hi(1)), rz(lo(2), hi(2));
        for (int a = 0; a < 50 && sg.size() < 2; a++)
        {
            const double x = rx(eng), y = ry(eng), z = rz(eng);
            const Vec3 p(x, y, z);
            if (vm.query(p) || (!sg.empty() && (p - sg[0]).norm() < 10.0)) continue;
            sg.push_back(p);
        }
        if (sg.size() < 2) { nopath++; continue; }
        std::vector<Vec3> route;
        plan_path::planPath<voxel_map::VoxelMap>(sg[0], sg[1], lo, hi, &vm, 0.2, 0.2, route);
        if (route.size() <= 2) { nopath++; continue; } // same rule as sfc.cpp
        Eigen::MatrixXd ini = Eigen::MatrixXd::Zero(3, 3), fin = ini;
        ini.col(0) = sg[0], fin.col(0) = sg[1];
        char *buf = nullptr;
        size_t len = 0;
        FILE *f = open_memstream(&buf, &len);
        fprintf(f, "{\"trial\":%d,\"map\":\"%s\",\"nocc\":%zu", done, name.c_str(), pc.size());
        jmat(f, "route", rowsOf(route));
        fprintf(f, ",\"runs\":[");
        bool allok = true;
        for (size_t k = 0; k < cfg.size(); k++)
        {
            const bool copy = cfg[k].fix >= 0, probe = copy && cfg[k].fix >= 64;
            Config c = cfg[k];
            if (probe) c.fix -= 64;
            sco::OptConvexCover o;
            CoverOut res;
            sfc_vis vis;
            setParameters(o, c);
            o.setVisualizer(vis);
            const auto t0 = Clock::now();
            if (copy) coverFixed(ini, fin, pc, lo, hi, c, probe, route, res);
            else o.convexCover(ini, fin, pc, lo, hi, c.l, route, res.polys);
            const double t = ms(t0);
            if (!copy) res.wps = vis.rec->wps, res.traj_cost = o.traj_cost;
            const std::string name = copy ? "fix" + std::to_string(c.fix) + (probe ? "p" : "") : "ours";
            fprintf(f, "%s{\"method\":\"%s\",\"iters\":%d,\"l\":%g,\"alpha\":%g,", k ? "," : "", name.c_str(), c.iters, c.l, c.alpha);
            const bool good = report(f, res.polys, sg[0], sg[1], t, res.wps, res.traj_cost);
            allok = allok && (good || copy); // a failure of a switched copy is recorded, it does not repeat the trial
            if (copy) jmat(f, "lbfgs", Eigen::Map<Eigen::VectorXi>(res.lbfgs.data(), res.lbfgs.size()));
            if (copy) jmat(f, "lbfgs_ellipsoid", Eigen::Map<Eigen::VectorXi>(res.lbfgs_ellipsoid.data(), res.lbfgs_ellipsoid.size()));
            if (probe && !res.grad_error.empty()) jmat(f, "grad_error", Eigen::Map<Eigen::Matrix2Xd>(res.grad_error[0].data(), 2, res.grad_error.size()).transpose());
            if (c.debug) jmat(f, "iter_eval", o.eval_data); // M, volP, overlap, centre distance, volE, J1
            fprintf(f, "}");
        }
        if (rils)
        {
            const auto t0 = Clock::now();
            const Polys P = rilsCorridor(route, pc, lo, hi, 2.0);
            const double t = ms(t0);
            fprintf(f, ",{\"method\":\"rils\",");
            double len0 = 0;
            for (size_t i = 1; i < route.size(); i++) len0 += (route[i] - route[i - 1]).norm();
            report(f, P, sg[0], sg[1], t, route, len0);
            fprintf(f, "}");
        }
        fprintf(f, "]}\n");
        fclose(f);
        if (allok) fwrite(buf, 1, len, out), fflush(out), done++;
        else invalid++;
        free(buf);
    }
    fprintf(out, "{\"summary\":1,\"done\":%d,\"attempts\":%d,\"nopath\":%d,\"invalid\":%d}\n", done, attempts, nopath, invalid);
    fclose(out);
    return done == trials ? 0 : 1;
}
