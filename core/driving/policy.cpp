#include "policy.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>

namespace vd::driving {
namespace {
struct Stats {
    std::array<int, COUNT> hist{};
    int n = 0;
    double sum = 0, sq = 0;
    void add(Decision y) {
        ++n;
        ++hist[y.mode];
        sum += y.speed;
        sq += y.speed * y.speed;
    }
    // Minimize speed SSE plus 9 times sample-weighted Gini impurity.
    double loss() const {
        if (!n)
            return 0;
        double gini = n;
        for (double k : hist)
            gini -= k * k / n;
        return sq - sum * sum / n + 9 * gini;
    }
};
bool valid(const Features &x) {
    return std::all_of(x.begin(), x.end(), [](float v) { return std::isfinite(v); });
}
} // namespace
void Forest::fit(const std::vector<Sample> &rows, std::uint32_t seed) {
    if (rows.empty())
        throw std::invalid_argument("no demonstrations");
    for (auto &r : rows)
        if (!valid(r.x) || r.expert.mode < 0 || r.expert.mode >= COUNT ||
            !std::isfinite(r.expert.speed) || r.expert.speed < 0 || r.expert.speed > 50)
            throw std::invalid_argument("invalid demonstration");
    std::mt19937 rng(seed);
    trees.clear();
    for (int tree = 0; tree < 13; ++tree) {
        auto &nodes = trees.emplace_back();
        std::vector<size_t> bag(std::min<size_t>(rows.size(), 18000));
        for (auto &i : bag)
            i = rng() % rows.size();
        auto grow = [&](auto &&self, auto begin, auto end, int depth) -> int {
            Stats stats;
            for (auto p = begin; p != end; ++p)
                stats.add(rows[*p].expert);
            int id = static_cast<int>(nodes.size());
            Node node;
            node.mode = static_cast<int>(std::max_element(stats.hist.begin(), stats.hist.end()) -
                                         stats.hist.begin());
            node.speed = static_cast<float>(stats.sum / stats.n);
            nodes.push_back(node);
            double best = stats.loss();
            if (depth >= 12 || stats.n < 10 || best < .002 * stats.n)
                return id;
            std::array<int, attributes.size()> cols;
            std::iota(cols.begin(), cols.end(), 0);
            std::shuffle(cols.begin(), cols.end(), rng);
            for (int k = 0, used = 0; k < int(cols.size()) && used < 10; ++k) {
                int col = cols[k];
                float lo = rows[*begin].x[col], hi = lo;
                for (auto p = begin; p != end; ++p) {
                    float v = rows[*p].x[col];
                    lo = std::min(lo, v);
                    hi = std::max(hi, v);
                }
                if (hi - lo < 1e-5)
                    continue;
                ++used;
                for (int j = 0; j < 4; ++j) {
                    float split = j == 0 ? std::midpoint(lo, hi)
                                         : lo + (hi - lo) * std::generate_canonical<float, 24>(rng);
                    Stats a, b;
                    for (auto p = begin; p != end; ++p) {
                        auto &r = rows[*p];
                        (r.x[col] < split ? a : b).add(r.expert);
                    }
                    if (a.n < 3 || b.n < 3)
                        continue;
                    double loss = a.loss() + b.loss();
                    if (loss + 1e-6 < best) {
                        best = loss;
                        node.column = col;
                        node.split = split;
                    }
                }
            }
            if (node.column >= 0) {
                auto mid = std::partition(begin, end,
                                          [&](size_t i) { return rows[i].x[node.column] < node.split; });
                node.left = self(self, begin, mid, depth + 1);
                node.right = self(self, mid, end, depth + 1);
                nodes[id] = node;
            }
            return id;
        };
        grow(grow, bag.begin(), bag.end(), 0);
    }
}
Decision Forest::predict(const Features &x) const {
    std::array<int, COUNT> votes{};
    std::array<int, attributes.size()> winningSplits{};
    return predict(x, votes, winningSplits);
}
Decision Forest::predict(const Features &x, std::array<int, COUNT> &votes,
                         std::array<int, attributes.size()> &winningSplits) const {
    votes = {};
    winningSplits = {};
    if (empty() || !valid(x))
        throw std::invalid_argument("missing model or invalid features");
    using Counts = std::array<int, attributes.size()>;
    std::array<Counts, COUNT> splits{};
    std::array<double, COUNT> speed{};
    for (auto &nodes : trees) {
        Counts path{};
        const Node *n = &nodes.front();
        while (n->column >= 0) {
            ++path[n->column];
            n = &nodes[x[n->column] < n->split ? n->left : n->right];
        }
        for (size_t j = 0; j < path.size(); ++j)
            splits[n->mode][j] += path[j];
        ++votes[n->mode];
        speed[n->mode] += n->speed;
    }
    auto i = std::max_element(votes.begin(), votes.end()) - votes.begin();
    winningSplits = splits[i];
    return {static_cast<Mode>(i), speed[i] / votes[i], double(votes[i]) / trees.size()};
}
void Forest::save(const std::string &filename) const {
    if (empty())
        throw std::logic_error("untrained policy");
    std::ofstream out(filename);
    out << std::setprecision(std::numeric_limits<float>::max_digits10);
    out << "VD_FOREST_1 " << trees.size() << '\n';
    for (auto s : attributes)
        out << s << ' ';
    out << '\n';
    for (auto &nodes : trees) {
        out << nodes.size() << '\n';
        for (auto &n : nodes)
            out << n.column << ' ' << n.split << ' ' << n.left << ' ' << n.right << ' ' << n.mode << ' '
                << n.speed << '\n';
    }
    out.close();
    if (!out)
        throw std::runtime_error("policy write failed: " + filename);
}
void Forest::load(const std::string &filename) {
    std::ifstream in(filename);
    auto check = [&](bool ok) {
        if (!ok)
            throw std::runtime_error("missing or invalid policy: " + filename);
    };
    std::string word;
    int count = 0;
    check((in >> word >> count) && word == "VD_FOREST_1" && count > 0 && count <= 64);
    for (auto s : attributes)
        check((in >> word) && word == s);
    Forest loaded;
    for (int j = 0; j < count; ++j) {
        int n = 0;
        check((in >> n) && n > 0 && n < 16384);
        auto &nodes = loaded.trees.emplace_back(n);
        for (int i = 0; i < n; ++i) {
            auto &v = nodes[i];
            check((in >> v.column >> v.split >> v.left >> v.right >> v.mode >> v.speed) &&
                  v.column >= -1 && v.column < int(attributes.size()) && v.mode >= 0 && v.mode < COUNT &&
                  std::isfinite(v.split) && std::isfinite(v.speed) && v.speed >= 0 && v.speed <= 50 &&
                  (v.column < 0 || (v.left > i && v.left < n && v.right > i && v.right < n)));
        }
    }
    check(!(in >> word));
    trees.swap(loaded.trees);
}
} // namespace vd::driving
