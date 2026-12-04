#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

namespace chase_prediction {

using Position = std::array<double, 2>;

inline std::optional<Position> leadTarget(
    const Position &ball, const std::vector<Position> &trajectory, double ageMs,
    double stepMs, double ballRange, double approachSpeed, const Position &fieldHalfSize)
{
    constexpr double maxAgeMs = 250.0;
    constexpr double minChaseRange = 1.2;
    constexpr double fieldMargin = 0.2;
    constexpr double minLead = 0.04;
    constexpr double maxLead = 0.6;

    if (trajectory.size() < 2 || !(ageMs >= 0.0 && ageMs <= maxAgeMs) ||
        !std::isfinite(stepMs) || stepMs <= 0.0 ||
        !std::isfinite(ballRange) || ballRange <= minChaseRange ||
        !std::isfinite(approachSpeed) || approachSpeed <= 0.0) {
        return std::nullopt;
    }

    // Use a fraction of the estimated walk time, capped to a short look-ahead.
    const double lookAheadMs = std::clamp(250.0 * ballRange / approachSpeed, 200.0, 600.0);
    const double sample = std::min((ageMs + lookAheadMs) / std::max(stepMs, 1.0),
                                   static_cast<double>(trajectory.size() - 1));
    const auto &future = trajectory[static_cast<std::size_t>(sample)];
    const double dx = future[0] - trajectory.front()[0];
    const double dy = future[1] - trajectory.front()[1];
    const double leadDistance = std::hypot(dx, dy);
    if (!std::isfinite(leadDistance) || leadDistance < minLead) {
        return std::nullopt;
    }

    // Anchor the lead on the current observation and use only the predicted displacement.
    const double scale = std::min(1.0, maxLead / leadDistance);
    const Position target{ball[0] + scale * dx, ball[1] + scale * dy};
    const auto insideField = [&](const Position &position) {
        return std::abs(position[0]) < fieldHalfSize[0] - fieldMargin &&
               std::abs(position[1]) < fieldHalfSize[1] - fieldMargin;
    };
    if (!insideField(ball) || !insideField(future) || !insideField(target)) {
        return std::nullopt;
    }
    return target;
}

} // namespace chase_prediction
