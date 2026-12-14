#include <Eigen/Dense>
#include <vector>
#include <cmath>

using Vec3 = Eigen::Vector3d;
using Vec3s = std::vector<Vec3>;
using Vec3i = Eigen::Vector3i;

class GridMap
{
    public:

        Vec3i toIdx(const Vec3& p) const { return ((p - lo_) / res_).array().floor().cast<int>().matrix(); }
        bool inBounds(const Vec3i& c) const { return (c.array() >= 0).all() && (c.array() < dim_.array()).all(); }
        int lin(const Vec3i& c) const { return c.x() + dim_.x() * (c.y() + dim_.y() * c.z()); }

        void build(const Vec3s& obs, const Vec3& lo, const Vec3& hi, double res, double inflation_radius)
        {
            lo_ = lo;
            hi_ = hi;
            res_ = res;

            dim_ = ((hi_ - lo_) / res_).array().ceil().cast<int>().max(1).matrix();

            occ_.assign(dim_.prod(), 0);

            const int r = static_cast<int>(std::ceil(inflation_radius / res_));

            for(auto p: obs){
                Vec3i c = toIdx(p);
                for (int dx = -r; dx <= r; ++dx)
                    for (int dy = -r; dy <= r; ++dy)
                        for (int dz = -r; dz <= r; ++dz){
                            if(dx*dx + dy*dy + dz*dz > r*r) continue;
                            const Vec3i n = c + Vec3i(dx, dy, dz);
                            if(inBounds(n)) occ_[lin(n)] = 1;
                        }
            }
        }

        bool lineFree(const Vec3& p0, const Vec3& p1) const
        {

        }

    private:
        Vec3 lo_, hi_;
        Vec3i dim_;
        double res_;
        std::vector<int> occ_;
};
