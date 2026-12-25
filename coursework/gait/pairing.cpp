#include "pairing.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>
#include <stdexcept>

namespace gait
{
namespace
{
struct Chain
{
    Pair pair{};
    size_t previous = 0, length = 0;
    double cost = 0;
};

// Ordered one-to-one matching. Among solutions with the most pairs, minimize total absolute skew.
std::vector<Pair> match(const std::vector<size_t> &colors, const std::vector<size_t> &depths,
                        const Recording &recording, double tolerance)
{
    std::vector<Chain> nodes(1);
    std::vector<size_t> best_prefix(depths.size() + 1);
    auto better = [&](size_t a, size_t b) {
        if (nodes[a].length != nodes[b].length)
            return nodes[a].length > nodes[b].length;
        if (nodes[a].cost != nodes[b].cost)
            return nodes[a].cost < nodes[b].cost;
        return a < b;
    };
    auto best_before = [&](size_t count) {
        size_t best = 0;
        for (; count; count -= count & -count)
            if (better(best_prefix[count], best))
                best = best_prefix[count];
        return best;
    };

    size_t low = 0;
    for (size_t c : colors)
    {
        const double t = recording.frames[color][c].ms;
        auto depth_ms = [&](size_t index) { return recording.frames[depth][depths[index]].ms; };
        while (low < depths.size() && depth_ms(low) < t - tolerance)
            ++low;
        const size_t first_node = nodes.size();
        for (size_t j = low; j < depths.size() && depth_ms(j) <= t + tolerance; ++j)
        {
            const size_t prev = best_before(j);
            nodes.push_back({{c, depths[j], t, depth_ms(j)}, prev, nodes[prev].length + 1,
                             nodes[prev].cost + std::abs(t - depth_ms(j))});
        }
        // Delay updates for this color frame so it cannot appear twice in the same chain.
        for (size_t n = first_node; n < nodes.size(); ++n)
            for (size_t j = low + 1 + n - first_node; j < best_prefix.size(); j += j & -j)
                if (better(n, best_prefix[j]))
                    best_prefix[j] = n;
    }

    std::vector<Pair> pairs;
    for (size_t n = best_before(depths.size()); n; n = nodes[n].previous)
        pairs.push_back(nodes[n].pair);
    std::reverse(pairs.begin(), pairs.end());
    return pairs;
}
}

Pairing pair_frames(const Recording &recording, double start_s, std::optional<double> end_s)
{
    Pairing result;
    std::array<std::vector<size_t>, 2> ordered;
    std::set<rs2_timestamp_domain> domains;
    for (int stream : {color, depth})
    {
        const auto &frames = recording.frames[stream];
        std::set<uint64_t> seen_numbers;
        std::set<double> seen_times;
        std::optional<uint64_t> previous;
        for (size_t i = 0; i < frames.size(); ++i)
        {
            const auto &stamp = frames[i];
            if (!stamp.valid)
            {
                ++result.invalid[stream];
                continue;
            }
            if (seen_numbers.count(stamp.number) || seen_times.count(stamp.ms))
            {
                ++result.duplicates[stream];
                continue;
            }
            if (previous && stamp.number > *previous)
                result.missing_numbers[stream] += stamp.number - *previous - 1;
            previous = stamp.number;
            seen_numbers.insert(stamp.number);
            seen_times.insert(stamp.ms);
            domains.insert(stamp.domain);
            ordered[stream].push_back(i);
        }
        std::stable_sort(ordered[stream].begin(), ordered[stream].end(),
                         [&](size_t a, size_t b) { return frames[a].ms < frames[b].ms; });
    }
    if (ordered[color].empty() || ordered[depth].empty() || domains.size() != 1)
        return result;
    const auto clock = *domains.begin();
    if (clock != RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME && clock != RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME)
        return result;

    result.clock = clock;
    const auto cs = [&](size_t index) { return recording.frames[color][index].ms; };
    const auto ds = [&](size_t index) { return recording.frames[depth][index].ms; };
    result.first_ms = std::min(cs(ordered[color].front()), ds(ordered[depth].front()));
    const double extent = (std::max(cs(ordered[color].back()), ds(ordered[depth].back())) - result.first_ms) / 1000;
    result.start_s = start_s;
    result.end_s = end_s.value_or(extent);
    if (!std::isfinite(start_s) || !std::isfinite(result.end_s) || start_s < 0 ||
        result.end_s <= start_s || result.end_s > extent + 0.001)
        throw std::runtime_error("Проверьте границы интервала в секундах от первой метки RGB-D");

    const int fps = std::min(recording.fps[color], recording.fps[depth]);
    if (fps <= 0)
        throw std::runtime_error("Invalid frame rate");
    result.tolerance_ms = 1000. / fps;
    result.expected = static_cast<size_t>(std::floor((result.end_s - start_s) * fps + 1e-6)) + 1;
    for (int stream : {color, depth})
    {
        auto &indices = ordered[stream];
        indices.erase(std::remove_if(indices.begin(), indices.end(), [&](size_t i) {
            const double seconds = (recording.frames[stream][i].ms - result.first_ms) / 1000;
            return seconds < result.start_s || seconds > result.end_s;
        }), indices.end());
        result.in_interval[stream] = indices.size();
    }
    result.pairs = match(ordered[color], ordered[depth], recording, result.tolerance_ms);
    for (int stream : {color, depth})
        result.unmatched[stream] = result.in_interval[stream] - result.pairs.size();
    return result;
}
}
