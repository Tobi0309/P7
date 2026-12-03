// Which viewpoint to fly to next: shortlist and route search. No ROS.
//
// reward(v) is what a viewpoint is worth, a leg costs distance_weight * distance + cost_weight * cost.
// The route with the best sum of discount^k * (reward - leg) over its stops is searched; only its
// first stop is flown.

#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace frontier_viewpoint_selection {

struct RouteWeights {
    double distance_weight{10.0};
    double cost_weight{0.03};
    double discount{0.95};
};

// A DSP leg. cost < 0: no route.
struct RouteLeg {
    double cost{-1.0};
    double distance{0.0};
    bool exists() const { return cost >= 0.0; }
    double price(const RouteWeights &w) const { return w.distance_weight * distance + w.cost_weight * cost; }
};

// Picks at most `limit` viewpoints for the route search, as indices.
//   * Half of them: the best single stops, with DSP's exact leg from the start.
//   * The rest, one by one: the viewpoint worth most on its own or in combination with one already
//     picked - as a stop on the way to it, or as the next stop after it. DSP legs between viewpoints
//     are not known yet, so straight lines stand in for them.
// Viewpoints without a route are never picked.
inline std::vector<std::size_t> shortlist(const std::vector<Eigen::Vector3d> &positions, const std::vector<double> &rewards,
                                          const std::vector<RouteLeg> &from_start, const RouteWeights &weights, std::size_t limit) {
    std::vector<std::size_t> reachable;
    std::vector<double> utility(positions.size(), 0.0);
    for (std::size_t i = 0; i < positions.size(); ++i) {
        if (from_start[i].exists()) {
            utility[i] = rewards[i] - from_start[i].price(weights);
            reachable.push_back(i);
        }
    }
    std::sort(reachable.begin(), reachable.end(), [&](std::size_t a, std::size_t b) { return utility[a] != utility[b] ? utility[a] > utility[b] : a < b; });
    if (reachable.size() <= limit) {
        return reachable;
    }
    const std::size_t singles = (limit + 1) / 2;
    std::vector<std::size_t> picked(reachable.begin(), reachable.begin() + static_cast<std::ptrdiff_t>(singles));
    std::vector<std::size_t> rest(reachable.begin() + static_cast<std::ptrdiff_t>(singles), reachable.end());
    const auto combined = [&](std::size_t candidate, std::size_t partner) {
        const double apart = (positions[candidate] - positions[partner]).norm();
        const double after = weights.discount * (rewards[candidate] - weights.distance_weight * apart);
        const double detour = std::max(0.0, from_start[candidate].distance + apart - from_start[partner].distance);
        const double on_the_way = rewards[candidate] - weights.distance_weight * detour;
        return std::max(after, on_the_way);
    };
    std::vector<double> merit;
    for (const std::size_t candidate : rest) {
        merit.push_back(utility[candidate]);
    }
    const auto consider = [&](std::size_t partner) {
        for (std::size_t k = 0; k < rest.size(); ++k) {
            merit[k] = std::max(merit[k], combined(rest[k], partner));
        }
    };
    for (const std::size_t partner : picked) {
        consider(partner);
    }
    while (picked.size() < limit) {
        const std::size_t best = static_cast<std::size_t>(std::max_element(merit.begin(), merit.end()) - merit.begin());
        const std::size_t chosen = rest[best];
        picked.push_back(chosen);
        rest.erase(rest.begin() + static_cast<std::ptrdiff_t>(best));
        merit.erase(merit.begin() + static_cast<std::ptrdiff_t>(best));
        consider(chosen);
    }
    return picked;
}

struct Route {
    std::vector<std::size_t> stops;  // in visiting order
    double utility{-std::numeric_limits<double>::infinity()};
};

// Exact: dynamic programming over every subset and order of the (at most ~12) viewpoints.
// between[i * n + j]: leg from i to j.
inline Route bestRoute(const std::vector<double> &rewards, const std::vector<RouteLeg> &from_start, const std::vector<RouteLeg> &between, const RouteWeights &weights) {
    Route route;
    const std::size_t n = rewards.size();
    if (n == 0) {
        return route;
    }
    const std::size_t masks = std::size_t{1} << n;
    const double none = -std::numeric_limits<double>::infinity();
    std::vector<double> best(masks * n, none);
    std::vector<int> previous(masks * n, -1);
    for (std::size_t i = 0; i < n; ++i) {
        if (from_start[i].exists()) {
            best[(std::size_t{1} << i) * n + i] = rewards[i] - from_start[i].price(weights);
        }
    }
    std::vector<double> gain(n * n, none);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = 0; j < n; ++j) {
            if (i != j && between[i * n + j].exists()) {
                gain[i * n + j] = rewards[j] - between[i * n + j].price(weights);
            }
        }
    }
    std::size_t end_mask = 0, end_stop = 0;
    for (std::size_t mask = 1; mask < masks; ++mask) {
        std::size_t stops = 0;
        for (std::size_t m = mask; m != 0; m &= m - 1) {
            ++stops;
        }
        const double discount = std::pow(weights.discount, static_cast<double>(stops));
        for (std::size_t last = 0; last < n; ++last) {
            const double value = best[mask * n + last];
            if (value == none) {
                continue;
            }
            if (value > route.utility) {
                route.utility = value;
                end_mask = mask;
                end_stop = last;
            }
            for (std::size_t next = 0; next < n; ++next) {
                if ((mask >> next & 1) != 0 || gain[last * n + next] == none) {
                    continue;
                }
                const std::size_t target = (mask | (std::size_t{1} << next)) * n + next;
                const double candidate = value + discount * gain[last * n + next];
                if (candidate > best[target]) {
                    best[target] = candidate;
                    previous[target] = static_cast<int>(last);
                }
            }
        }
    }
    if (end_mask == 0) {
        return route;
    }
    while (true) {
        route.stops.push_back(end_stop);
        const int before = previous[end_mask * n + end_stop];
        if (before < 0) {
            break;
        }
        end_mask &= ~(std::size_t{1} << end_stop);
        end_stop = static_cast<std::size_t>(before);
    }
    std::reverse(route.stops.begin(), route.stops.end());
    return route;
}

}  // namespace frontier_viewpoint_selection
