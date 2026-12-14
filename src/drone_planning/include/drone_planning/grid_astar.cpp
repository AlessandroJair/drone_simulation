#include <Eigen/Dense>
#include <vector>
#include <cmath>
#include <optional>
#include <queue>

using Vec3 = Eigen::Vector3d;
using Vec3s = std::vector<Vec3>;
using Vec3i = Eigen::Vector3i;

namespace sfc{
class GridMap
{
    public:
        size_t size() const { return static_cast<size_t>(dim_.prod()); }
        Vec3i toIdx(const Vec3& p) const { return ((p - lo_) / res_).array().floor().cast<int>().matrix(); }
        bool inBounds(const Vec3i& c) const { return (c.array() >= 0).all() && (c.array() < dim_.array()).all(); }
        int lin(const Vec3i& c) const { return c.x() + dim_.x() * (c.y() + dim_.y() * c.z()); }
        bool occupied(const Vec3i& c) const { return !inBounds(c) || occ_[lin(c)]; }
        Vec3i unlin(int i) const { return Vec3i(i % dim_.x(), (i / dim_.x()) % dim_.y(), i / (dim_.x() * dim_.y())); }
        Vec3 toPos(const Vec3i& c) const { return lo_ + (c.cast<double>().array() + 0.5).matrix() * res_; }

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

        bool s(const Vec3& p0, const Vec3& p1) const
        {
            const int n = std::max(1, static_cast<int>((p1 - p0).norm() / 0.5*res_));
            for(int i = 0; i <= n; ++i){
                const Vec3 p = p0 + (p1 - p0) * (static_cast<double>(i) / n);
                if(occupied(toIdx(p))) return false;
            }
            return true;
        }

    private:
        Vec3 lo_, hi_;
        Vec3i dim_;
        double res_;
        std::vector<int> occ_;
};

inline std::optional<Vec3s> astar(const GridMap& map, const Vec3& start, const Vec3& goal)
{
    const Vec3i s = map.toIdx(start);
    const Vec3i g = map.toIdx(goal);

    if(!map.inBounds(s) || !map.inBounds(g) || map.occupied(s) || map.occupied(g))
        return std::nullopt;

    const int start_idx = map.lin(s);
    const int goal_idx = map.lin(g);

    std::vector<float> cost(map.size(), std::numeric_limits<float>::infinity());
    std::vector<int> parent(map.size(), -1);
    std::vector<bool> visited(map.size(), false);

    using PQElement = std::pair<float, int>;
    std::priority_queue<PQElement, std::vector<PQElement>, std::greater<PQElement>> pq;
    auto heuristic = [&](const Vec3i& c) { return (c - g).cast<float>().norm(); };

    cost[start_idx] = 0.0f;
    pq.push({heuristic(s), start_idx});

    while(!pq.empty()){
        const int current_idx = pq.top().second;
        pq.pop();

        if(visited[current_idx]) continue;
        visited[current_idx] = true;

        if(current_idx == goal_idx) break;

        const Vec3i current_cell = map.unlin(current_idx);

        for(int dx = -1; dx <= 1; ++dx)
            for(int dy = -1; dy <= 1; ++dy)
                for(int dz = -1; dz <= 1; ++dz){
                    if(!dx && !dy && !dz) continue;
                    const Vec3i neighbor_cell = current_cell + Vec3i(dx, dy, dz);
                    if(map.occupied(neighbor_cell)) continue;
                    const int neighbor_idx = map.lin(neighbor_cell);
                    if(visited[neighbor_idx]) continue;

                    const float tentative_cost = cost[current_idx] + (neighbor_cell - current_cell).cast<float>().norm();
                    if(tentative_cost < cost[neighbor_idx]){
                        cost[neighbor_idx] = tentative_cost;
                        parent[neighbor_idx] = current_idx;
                        pq.push({tentative_cost + heuristic(neighbor_cell), neighbor_idx});
                    }
                }
    }

    if(!visited[goal_idx]) return std::nullopt;

    Vec3s path;
    for(int idx = goal_idx; idx != -1; idx = parent[idx]){
        path.push_back(map.toPos(map.unlin(idx)));
    }
    std::reverse(path.begin(), path.end());
    path.front() = start;
    path.back() = goal;
    return path;

}

inline Vec3s simplify(const GridMap& map, const Vec3s& path)
{
    Vec3s simplified{path.front()};
    size_t i = 0;

    while(i+1 < path.size()){
        size_t j = path.size() - 1;
        while(j > i+1 && !map.s(path[i], path[j])) --j;
        simplified.push_back(path[j]);
        i = j;
    }
    return simplified;
}

};