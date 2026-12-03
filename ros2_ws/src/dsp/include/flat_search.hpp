// One-to-many shortest paths on a snapshot of DSP's cost grid, used for path-cost queries.
//
// Same graph as DSL's search: 26 neighbours, edge cost (1 + (cost_a + cost_b) / 2) * length, so the
// costs are identical. The differences: it works on flat arrays instead of heap-allocated vertices
// and edges, one search answers every goal, only known free space is traversed, and searches may
// run in parallel (DSL numbers its vertices and edges with unsynchronised static counters, so two
// DSL searches at once corrupt each other).

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace dsp
{
namespace flat
{

// Immutable once filled; shared by all searches of a request.
struct CostGrid
{
    static constexpr float BLOCKED = -1.0f;   // padded, outside the height band or unknown
    static constexpr float OCCUPIED = -2.0f;  // occupied in the map

    int nx = 0, ny = 0, nz = 0;  // including a border of blocked cells on every side
    std::vector<float> cost;     // >= 0: traversable

    int index(int x, int y, int z) const { return (z * ny + y) * nx + x; }
};

struct Leg
{
    double cost = -1.0;      // -1: no route
    double length = 0.0;     // [voxels]
    std::vector<int> cells;  // from the first traversable cell to the goal
};

// Legs to be found by one search: from one node to several others.
struct Search
{
    size_t from = 0;
    std::vector<size_t> to;
    std::vector<Leg> legs;  // one per `to`
};

// Splits wanted legs into searches. One search finds every leg of the node it starts from, and legs
// are symmetric, so the node with the most of them always comes next. `first` comes before all
// others: a blocked start (a drone inside padding) can only be searched from.
// wanted[i]: the nodes i needs a leg to; every leg is listed at both of its ends.
inline std::vector<Search> planSearches(std::vector<std::vector<size_t>> wanted, std::optional<size_t> first = std::nullopt)
{
    std::vector<Search> searches;
    if (wanted.empty()) {
        return searches;
    }
    const auto busiest = [&wanted]() {
        return static_cast<size_t>(std::max_element(wanted.begin(), wanted.end(),
            [](const auto &a, const auto &b) { return a.size() < b.size(); }) - wanted.begin());
    };
    size_t from = first && !wanted[*first].empty() ? *first : busiest();
    for (; !wanted[from].empty(); from = busiest()) {
        for (const size_t to : wanted[from]) {
            std::vector<size_t> &back = wanted[to];
            back.erase(std::find(back.begin(), back.end(), from));
        }
        Search search;
        search.from = from;
        search.to.swap(wanted[from]);
        searches.push_back(std::move(search));
    }
    return searches;
}

// A cell to start from and the cost it starts with.
using Seed = std::pair<int, double>;

// Where a search from `start` begins: the cell itself if it is traversable. Otherwise (a drone inside
// padding or in an unknown voxel) every traversable cell that can be reached through non-occupied
// cells within `radius` voxels; the way out costs 2 per voxel, the cheapest a step can be.
inline std::vector<Seed> seedsFrom(const CostGrid &grid, int start, double radius)
{
    if (grid.cost[start] >= 0.0f) {
        return {{start, 0.0}};
    }
    const int reach = static_cast<int>(std::ceil(radius));
    const int side = 2 * reach + 1;
    const int sx = start % grid.nx, sy = (start / grid.nx) % grid.ny, sz = start / (grid.nx * grid.ny);
    std::vector<uint8_t> seen(static_cast<size_t>(side) * side * side, 0);
    const auto local = [&](int dx, int dy, int dz) { return ((dz + reach) * side + dy + reach) * side + dx + reach; };
    std::vector<std::array<int, 3>> queue{{0, 0, 0}};
    seen[local(0, 0, 0)] = 1;
    std::vector<Seed> seeds;
    for (size_t head = 0; head < queue.size(); ++head) {
        const std::array<int, 3> at = queue[head];
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const int x = at[0] + dx, y = at[1] + dy, z = at[2] + dz;
                    const double distance = std::sqrt(static_cast<double>(x * x + y * y + z * z));
                    if (distance > radius || seen[local(x, y, z)]
                        || sx + x < 0 || sy + y < 0 || sz + z < 0
                        || sx + x >= grid.nx || sy + y >= grid.ny || sz + z >= grid.nz) {
                        continue;
                    }
                    seen[local(x, y, z)] = 1;
                    const int cell = grid.index(sx + x, sy + y, sz + z);
                    if (grid.cost[cell] >= 0.0f) {
                        seeds.emplace_back(cell, 2.0 * distance);
                    } else if (grid.cost[cell] != CostGrid::OCCUPIED) {
                        queue.push_back({x, y, z});
                    }
                }
            }
        }
    }
    return seeds;
}

// Dijkstra from the seeds until every goal is reached. Keeps its buffers between runs; use one
// object per thread.
class OneToMany
{
public:
    void run(const CostGrid &grid, const std::vector<Seed> &seeds, const std::vector<int> &goals, std::vector<Leg> &legs)
    {
        prepare(grid);
        legs.assign(goals.size(), Leg{});
        size_t remaining = 0;
        for (const int goal : goals) {
            Node &node = touch(goal);
            if (grid.cost[goal] >= 0.0f && !(node.flags & GOAL)) {
                node.flags |= GOAL;
                ++remaining;
            }
        }
        heap_.clear();
        for (const Seed &seed : seeds) {
            Node &node = touch(seed.first);
            if (seed.second < node.g) {
                node.g = seed.second;
                node.from = -1;
                push(seed.second, seed.first);
            }
        }
        while (remaining > 0 && !heap_.empty()) {
            const auto [g, cell] = heap_.front();
            std::pop_heap(heap_.begin(), heap_.end(), std::greater<>());
            heap_.pop_back();
            Node &node = nodes_[cell];
            if (node.flags & SETTLED) {
                continue;
            }
            node.flags |= SETTLED;
            if (node.flags & GOAL) {
                --remaining;
            }
            const double here = grid.cost[cell];
            for (int k = 0; k < NEIGHBOURS; ++k) {
                const int next = cell + offset_[k];
                const double there = grid.cost[next];
                if (there < 0.0) {
                    continue;
                }
                const double candidate = g + (1.0 + 0.5 * (here + there)) * length_[k];
                Node &neighbour = touch(next);
                if (candidate < neighbour.g) {
                    neighbour.g = candidate;
                    neighbour.from = static_cast<int8_t>(k);
                    push(candidate, next);
                }
            }
        }
        for (size_t i = 0; i < goals.size(); ++i) {
            trace(goals[i], legs[i]);
        }
    }

private:
    static constexpr int NEIGHBOURS = 26;
    static constexpr uint8_t GOAL = 1, SETTLED = 2;

    struct Node
    {
        double g = 0.0;
        uint32_t epoch = 0;  // the other fields are only valid if this is the current run
        int8_t from = -1;    // neighbour direction this cell was reached by, -1 for a seed
        uint8_t flags = 0;
    };

    void prepare(const CostGrid &grid)
    {
        if (nodes_.size() != grid.cost.size()) {
            nodes_.assign(grid.cost.size(), Node{});
            epoch_ = 0;
        }
        if (++epoch_ == 0) {  // wrapped around: forget everything once
            nodes_.assign(grid.cost.size(), Node{});
            epoch_ = 1;
        }
        int k = 0;
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx != 0 || dy != 0 || dz != 0) {
                        offset_[k] = grid.index(dx, dy, dz);
                        length_[k] = std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz));
                        ++k;
                    }
                }
            }
        }
    }

    Node &touch(int cell)
    {
        Node &node = nodes_[cell];
        if (node.epoch != epoch_) {
            node.g = std::numeric_limits<double>::infinity();
            node.epoch = epoch_;
            node.from = -1;
            node.flags = 0;
        }
        return node;
    }

    void push(double g, int cell)
    {
        heap_.emplace_back(g, cell);
        std::push_heap(heap_.begin(), heap_.end(), std::greater<>());
    }

    void trace(int goal, Leg &leg)
    {
        const Node &end = touch(goal);
        if (!(end.flags & SETTLED)) {
            return;
        }
        leg.cost = end.g;
        int cell = goal;
        leg.cells.push_back(cell);
        while (nodes_[cell].from >= 0) {
            const int k = nodes_[cell].from;
            leg.length += length_[k];
            cell -= offset_[k];
            leg.cells.push_back(cell);
        }
        leg.length += 0.5 * nodes_[cell].g;  // the way out of a blocked start (2 per voxel)
        std::reverse(leg.cells.begin(), leg.cells.end());
    }

    std::vector<Node> nodes_;
    std::vector<std::pair<double, int>> heap_;
    uint32_t epoch_ = 0;
    std::array<int, NEIGHBOURS> offset_{};
    std::array<double, NEIGHBOURS> length_{};
};

}  // namespace flat
}  // namespace dsp
