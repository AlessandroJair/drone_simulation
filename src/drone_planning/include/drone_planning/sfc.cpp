#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Dense>

namespace sfc{
    using Vec3 = Eigen::Vector3d;
    using Vec3s = std::vector<Vec3>;

    struct Ellipsoid{
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        Vec3 axes = Vec3::Ones();
        Vec3 d = Vec3::Zero();

        Eigen::Matrix3d Einv() const{ return R * axes.cwiseInverse().asDiagonal() * R.transpose(); }
    };

    struct Halfspace{
        Vec3 n;
        double b;
        bool fixed;
    };
    struct Polyhedron{
        std::vector<Halfspace> halfspaces;
        bool inside_halfspace (const Vec3& p, double eps = 1e-6)const{
            for (const auto& s : halfspaces) if (s.n.dot(p) > s.b + eps) return false;
            return true;
        }
    };

    inline Eigen::Matrix3d frameFromDir(const Vec3& dir) {
        const Vec3 x = dir.normalized();
        const Vec3 tmp = std::abs(x.z()) > 0.9 ? Vec3::UnitZ() : Vec3::UnitX();
        const Vec3 y = x.cross(tmp).normalized();
        const Vec3 z = x.cross(y);
        Eigen::Matrix3d R;
        R.col(0) = x;
        R.col(1) = y;
        R.col(2) = z;
        return R;
    }
    inline Ellipsoid findEllipsoid(const Vec3& p1, const Vec3& p2, const Vec3s& obs)
    {
        Ellipsoid e;
        const double a = 0.5*(p1 - p2).norm();
        e.d = 0.5*(p1 + p2);
        e.R = frameFromDir(p2 - p1);
        e.axes = Vec3(a,a,a);

        auto inside = [&](const Vec3s& pts){
            Vec3s in;
            const Eigen::Matrix3d Ei = e.Einv();
            for(const auto& p: pts){
                if((Ei * (p - e.d)).norm() <= 1.0 - 1e-6) in.push_back(p);
            }
            return in;
        };

        auto closest = [&](const Vec3s& pts){
            const Eigen::Matrix3d Ei = e.Einv();
            return *std::min_element(pts.begin(), pts.end(), [&](const Vec3& A, const Vec3& B) {
                return (Ei * (A - e.d)).norm() < (Ei * (B - e.d)).norm();
            });
        };

        Vec3s in = inside(obs);
        while(!in.empty()){
            const Vec3 p = closest(in);
            Vec3 pl = e.R.transpose() * (p - e.d);
            e.R = e.R * Eigen::AngleAxisd(std::atan2(pl.z(), pl.y()), Vec3::UnitX()).toRotationMatrix();
            pl = e.R.transpose() * (p - e.d); // Obtain a 2D projection of the point in the rotated frame
            const double den = 1.0 - std::pow(pl.x() / a, 2);
            const double b = den > 1e-9 ? std::abs(pl.y()) / std::sqrt(den) : 1e-3;
            e.axes(1) = e.axes(2) = std::max(e.axes(1), b);
            in = inside(in); // Recompute the points inside the ellipsoid
        }

        const double b = e.axes(1);
        e.axes(2) = a;
        in = inside(obs);
        while(!in.empty()){
            const Vec3 p = closest(in);
            Vec3 pl = e.R.transpose() * (p - e.d);
            const double den = 1.0 - std::pow(pl.x() / a, 2) - std::pow(pl.y() / b, 2);
            if (den > 1e-9) e.axes(2) = std::max(std::abs(pl.z()) / std::sqrt(den), 1e-3);
            in.erase(std::remove(in.begin(), in.end(), p), in.end());
        }
        return e;
    }

    inline Polyhedron findPolyhedron(const Ellipsoid& e, Vec3s obs, const std::vector<Halfspace>& bounds)
    {
        Polyhedron poly;
        poly.halfspaces = bounds; //Copy map limits

        const Eigen::Matrix3d  Ei = e.Einv();
        const Eigen::Matrix3d  Ei2 = Ei * Ei.transpose();
        while(!obs.empty()){
            auto min_dist_point = *std::min_element(obs.begin(), obs.end(), [&](const Vec3& A, const Vec3& B) {
                return (Ei * (A - e.d)).squaredNorm() < (Ei * (B - e.d)).squaredNorm();
            });
            const Vec3 pc = min_dist_point;
            const Vec3 n = (Ei2 * (pc - e.d)).normalized(); //aⱼ = 2E⁻¹E⁻ᵀ(pc − d). For normalization 2 doesn't matter
            const double b = n.dot(pc); // bⱼ = aⱼᵀ pc
            poly.halfspaces.push_back({n, b, false});
            obs.erase(std::remove_if(obs.begin(), obs.end(),
                [&](const Vec3& p) { return n.dot(p) >= b - 1e-9; }), obs.end());
        };

    }

    inline void shrink(Polyhedron& p, const Vec3& p1, const Vec3&p2, double rr){
        for(auto& s:p.halfspaces){
            if(s.fixed) continue; //Avoid to modify borders
            const double need = std::max(s.n.dot(p1), s.n.dot(p2)) + 1e-3;
            s.b = std::max(s.b - rr, need);
        }
    }
}