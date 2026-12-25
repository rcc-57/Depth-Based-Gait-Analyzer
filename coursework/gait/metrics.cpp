#include "metrics.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace gait
{
namespace
{
constexpr double max_gap_s = 0.12;
constexpr double lift_m = 0.07;
constexpr double support_m = 0.035;

double median(double a, double b, double c)
{
    return a + b + c - std::min({a,b,c}) - std::max({a,b,c});
}

std::optional<double> average(const std::vector<double> &values)
{
    if (values.empty())
        return {};
    return std::accumulate(values.begin(), values.end(), 0.) / values.size();
}

std::optional<double> asymmetry(const std::array<std::vector<double>, 2> &sides)
{
    const auto left = average(sides[0]), right = average(sides[1]);
    if (sides[0].size() < 2 || sides[1].size() < 2 || !left || !right || *left + *right <= 0)
        return {};
    return 200 * std::abs(*right - *left) / (*right + *left);
}

std::optional<double> combined(const std::array<std::vector<double>, 2> &sides)
{
    const size_t count = sides[0].size() + sides[1].size();
    if (!count)
        return {};
    return (std::accumulate(sides[0].begin(), sides[0].end(), 0.) +
            std::accumulate(sides[1].begin(), sides[1].end(), 0.)) / count;
}

bool alternating(const std::vector<Contact> &contacts)
{
    if (contacts.size() < 3)
        return false;
    double shortest = 2., longest = 0.;
    for (size_t i = 0; i < contacts.size(); ++i)
    {
        const auto &contact = contacts[i];
        if (!std::isfinite(contact.time_s) || contact.side < 0 || contact.side > 1)
            return false;
        if (i == 0)
            continue;
        const double dt = contact.time_s - contacts[i-1].time_s;
        if (contact.side == contacts[i-1].side || dt < 0.20 || dt > 2.0)
            return false;
        shortest = std::min(shortest, dt);
        longest = std::max(longest, dt);
    }
    return longest <= 2.2 * shortest;
}

std::optional<Vec3> foot(const PoseSample &sample, int side, const Floor &floor)
{
    const auto &heel = sample.points[6 + side];
    const auto &toe = sample.points[8 + side];
    if (!heel || !toe)
        return {};
    const auto a = floor.coordinates(*heel), b = floor.coordinates(*toe);
    return a.z <= b.z ? a : b;
}

std::optional<Vec3> pelvis(const PoseSample &sample, const Floor &floor)
{
    if (!sample.points[0] || !sample.points[1])
        return {};
    return floor.coordinates((*sample.points[0] + *sample.points[1]) * 0.5);
}

bool straight_pass(const std::vector<PoseSample> &track, const Floor &floor, std::optional<double> &speed)
{
    if (track.size() < 15)
        return false;
    std::vector<std::pair<double, Vec3>> center;
    for (const auto &sample : track)
        if (const auto point = pelvis(sample, floor))
            center.emplace_back(sample.time_s, *point);
    if (center.size() < track.size() * 0.9 ||
        center.front().first - track.front().time_s > max_gap_s ||
        track.back().time_s - center.back().first > max_gap_s)
        return false;

    const auto [started, origin] = center.front();
    const auto [ended, destination] = center.back();
    const double displacement = destination.x - origin.x;
    const double elapsed = ended - started;
    if (elapsed < 0.5 || displacement < 0.35 || displacement/elapsed < 0.2)
        return false;

    size_t window = 0;
    for (size_t i = 1; i < center.size(); ++i)
    {
        const auto [time, point] = center[i];
        if (time - center[i-1].first > max_gap_s ||
            std::abs(point.y-origin.y) > std::max(0.25, displacement * 0.25))
            return false;
        if (time - center[window].first >= 0.50)
        {
            // Gate each half-second window against stationary segments and reversals.
            if (point.x - center[window].second.x < 0.045)
                return false;
            window = i;
        }
    }
    speed = displacement / elapsed;
    return true;
}
}

std::vector<PoseSample> smooth(const std::vector<PoseSample> &input)
{
    auto filtered = input;
    for (size_t i = 1; i+1 < input.size(); ++i)
    {
        if (input[i].time_s - input[i-1].time_s > 0.05 ||
            input[i+1].time_s - input[i].time_s > 0.05)
            continue;
        for (size_t k = 0; k < joint_count; ++k)
        {
            const auto &a = input[i-1].points[k], &b = input[i].points[k], &c = input[i+1].points[k];
            if (a && b && c)
                filtered[i].points[k] = Vec3{median(a->x,b->x,c->x), median(a->y,b->y,c->y),
                                             median(a->z,b->z,c->z)};
        }
    }
    return filtered;
}

std::vector<Contact> detect_contacts(const std::vector<PoseSample> &track, const Floor &floor,
                                     std::string &reason, std::optional<double> &speed,
                                     const WalkingProtocol &protocol)
{
    speed.reset();
    reason.clear();
    if (!protocol.treadmill && !straight_pass(track, floor, speed))
    {
        reason = "Движение таза не подтверждает непрерывный прямолинейный проход";
        return {};
    }

    std::vector<Contact> contacts;
    for (int side : {0, 1})
    {
        bool lifted = false;
        std::optional<double> previous, last_contact;
        std::optional<Contact> candidate;
        size_t valid = 0;
        bool has_gap = false;
        for (const auto &sample : track)
        {
            const auto point = foot(sample, side, floor);
            if (!point || point->z < -0.07)
            {
                candidate.reset();
                continue;
            }
            if ((previous && sample.time_s - *previous > max_gap_s) ||
                (!previous && sample.time_s - track.front().time_s > max_gap_s))
            {
                lifted = false;
                candidate.reset();
                has_gap = true;
            }
            previous = sample.time_s;
            ++valid;
            if (point->z >= lift_m)
            {
                lifted = true;
                candidate.reset();
            }
            else if (lifted && point->z <= support_m && (!last_contact || sample.time_s - *last_contact >= 0.36))
            {
                if (candidate && sample.time_s - candidate->time_s <= 0.065)
                {
                    contacts.push_back(*candidate);
                    last_contact = candidate->time_s;
                    candidate.reset();
                    lifted = false;
                }
                else
                    candidate = Contact{sample.time_s, sample.frame, side, point->x};
            }
            else
                candidate.reset();
        }
        if (has_gap || !previous || track.back().time_s - *previous > max_gap_s ||
            valid < track.size() * 0.9)
        {
            reason = "Недостаточно непрерывных измерений пятки и носка";
            return {};
        }
    }
    std::stable_sort(contacts.begin(), contacts.end(),
                     [](const auto &a, const auto &b) { return a.time_s < b.time_s; });
    if (!alternating(contacts))
        reason = "Недостаточно последовательных чередующихся контактов";
    if (protocol.treadmill)
    {
        // The belt moves opposite to the forward axis. Transform contact
        // locations into belt coordinates before taking spatial differences.
        for (auto &contact : contacts)
        {
            if (protocol.belt_m_s && contact.along_m)
                *contact.along_m += *protocol.belt_m_s * (contact.time_s - track.front().time_s);
            else
                contact.along_m.reset();
        }
    }
    return contacts;
}

Metrics measure(const std::vector<Contact> &contacts, std::optional<double> speed)
{
    Metrics out;
    out.speed = speed;
    if (!alternating(contacts))
        return out;

    out.cadence = 60. * (contacts.size()-1) / (contacts.back().time_s-contacts.front().time_s);
    for (size_t i = 1; i < contacts.size(); ++i)
    {
        const auto &now = contacts[i], &prior = contacts[i-1];
        out.step_times[now.side].push_back(now.time_s-prior.time_s);
        if (now.along_m && prior.along_m && *now.along_m > *prior.along_m)
            out.step_lengths[now.side].push_back(*now.along_m-*prior.along_m);
        if (i >= 2)
        {
            const auto &same = contacts[i-2];
            out.stride_times.push_back(now.time_s-same.time_s);
            if (now.along_m && same.along_m && *now.along_m > *same.along_m)
                out.stride_lengths.push_back(*now.along_m-*same.along_m);
        }
    }
    out.step_time = combined(out.step_times);
    out.stride_time = average(out.stride_times);
    if (out.step_lengths[0].size() + out.step_lengths[1].size() == contacts.size()-1)
    {
        out.step_length = combined(out.step_lengths);
        out.length_asymmetry = asymmetry(out.step_lengths);
    }
    if (out.stride_lengths.size() == contacts.size()-2)
        out.stride_length = average(out.stride_lengths);
    out.time_asymmetry = asymmetry(out.step_times);
    return out;
}

Agreement compare_contacts(const std::vector<Contact> &reference, const std::vector<Contact> &predicted)
{
    struct Match { size_t count = 0; double error = 0; char action = 0; };
    const size_t width = predicted.size()+1;
    std::vector<Match> table((reference.size()+1)*width);
    auto at = [&](size_t i, size_t j) -> Match & { return table[i * width + j]; };
    auto better = [](const Match &a, const Match &b) {
        return a.count > b.count || (a.count == b.count && a.error < b.error);
    };
    for (size_t i = 1; i <= reference.size(); ++i)
        for (size_t j = 1; j <= predicted.size(); ++j)
        {
            Match skip_reference = at(i-1,j), skip_prediction = at(i,j-1);
            skip_reference.action = 'r';
            skip_prediction.action = 'p';
            auto &best = at(i,j);
            best = better(skip_prediction, skip_reference) ? skip_prediction : skip_reference;
            const double error = std::abs(reference[i-1].time_s - predicted[j-1].time_s);
            if (reference[i-1].side == predicted[j-1].side && error <= 0.15 + 1e-9)
            {
                const auto previous = at(i-1,j-1);
                const Match match{previous.count+1, previous.error+error, 'm'};
                if (better(match, best))
                    best = match;
            }
        }

    Agreement out;
    out.reference = reference.size();
    out.predicted = predicted.size();
    const auto &solution = at(out.reference,out.predicted);
    out.matched = solution.count;
    if (!predicted.empty())
        out.precision = static_cast<double>(solution.count)/predicted.size();
    if (!reference.empty())
        out.recall = static_cast<double>(solution.count)/reference.size();
    if (solution.count)
        out.timing_mae_s = solution.error / solution.count;
    const auto manual = measure(reference), automatic = measure(predicted);
    if (manual.cadence && automatic.cadence)
        out.cadence_error = std::abs(*manual.cadence - *automatic.cadence);

    std::vector<std::pair<size_t,size_t>> sequence;
    size_t i = out.reference, j = out.predicted;
    while (i && j)
    {
        const auto action = at(i,j).action;
        if (action == 'm')
            sequence.emplace_back(--i,--j);
        else if (action == 'r')
            --i;
        else
            --j;
    }
    std::reverse(sequence.begin(),sequence.end());
    std::vector<double> step_errors, stride_errors;
    for (size_t k = 1; k < sequence.size(); ++k)
    {
        const auto r = sequence[k].first, p = sequence[k].second;
        const auto [r0,p0] = sequence[k-1];
        auto elapsed_error = [&](size_t left, size_t right) {
            return std::abs((reference[r].time_s-reference[left].time_s) -
                            (predicted[p].time_s-predicted[right].time_s));
        };
        if (r == r0+1 && p == p0+1 && reference[r].side != reference[r0].side)
            step_errors.push_back(elapsed_error(r0,p0));
        if (k >= 2)
        {
            const auto [r1,p1] = sequence[k-2];
            if (r == r1+2 && p == p1+2 && r0 == r1+1 && p0 == p1+1 &&
                reference[r].side == reference[r1].side && reference[r].side != reference[r0].side)
                stride_errors.push_back(elapsed_error(r1,p1));
        }
    }
    out.step_time_mae_s = average(step_errors);
    out.stride_time_mae_s = average(stride_errors);
    return out;
}
}
