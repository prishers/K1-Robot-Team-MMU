#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace ball_search {

struct FieldPose {
    double x;
    double y;
    double yaw;
};

class OpponentHalfScan {
public:
    // A missing command hands control back to the regular search.
    std::optional<double> turnSpeed(double elapsedMs, const FieldPose &pose,
                                    double fieldLength, double speedLimit)
    {
        constexpr double maxTurnMs = 6000.0;
        // Allow the existing camera scan to reach a head-up position.
        constexpr double scanHoldMs = 3000.0;
        constexpr double headingTolerance = 0.20;
        constexpr double twoPi = 6.283185307179586;

        if (!std::isfinite(elapsedMs) || elapsedMs < 0.0 ||
            !std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw) ||
            !std::isfinite(fieldLength) || fieldLength <= 0.0 || pose.x > 0.0 ||
            !std::isfinite(speedLimit) || speedLimit <= 0.0) {
            return std::nullopt;
        }
        if (facingSinceMs) {
            const double holdMs = elapsedMs - *facingSinceMs;
            if (holdMs >= 0.0 && holdMs < scanHoldMs) return 0.0;
            return std::nullopt;
        }
        if (elapsedMs >= maxTurnMs) return std::nullopt;

        const double opponentHalfHeading = std::atan2(-pose.y, fieldLength / 4.0 - pose.x);
        const double headingError = std::remainder(opponentHalfHeading - pose.yaw, twoPi);
        if (std::abs(headingError) <= headingTolerance) {
            facingSinceMs = elapsedMs;
            return 0.0;
        }
        return std::clamp(1.5 * headingError, -speedLimit, speedLimit);
    }

private:
    std::optional<double> facingSinceMs;
};

} // namespace ball_search
