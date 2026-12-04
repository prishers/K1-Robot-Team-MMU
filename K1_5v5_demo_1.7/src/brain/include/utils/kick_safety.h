#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace kick_safety {

inline constexpr double twoPi = 6.283185307179586;

struct Position {
    double x;
    double y;
};

struct Field {
    double halfLength;
    double halfWidth;
    double halfGoalWidth;
};

inline bool insideField(Position position, Field field)
{
    return std::isfinite(field.halfLength) && field.halfLength > 0.0 &&
        std::isfinite(field.halfWidth) && field.halfWidth > 0.0 &&
        std::abs(position.x) <= field.halfLength && std::abs(position.y) <= field.halfWidth;
}

inline double angleError(double angle, double target)
{
    return std::abs(std::remainder(angle - target, twoPi));
}

inline bool directionSafe(Position ball, double heading, Field field)
{
    constexpr double postMargin = 0.25;
    constexpr double headingMargin = 0.2617993877991494; // 15 degrees
    const double toGoalLine = -field.halfLength - ball.x;
    if (!insideField(ball, field) || !std::isfinite(heading) || toGoalLine >= -1e-6 ||
        !std::isfinite(field.halfGoalWidth) ||
        field.halfGoalWidth <= 0.0 || field.halfGoalWidth >= field.halfWidth) {
        return false;
    }

    const double left = std::atan2(field.halfGoalWidth + postMargin - ball.y, toGoalLine);
    const double right = std::atan2(-field.halfGoalWidth - postMargin - ball.y, toGoalLine);
    const double halfCone = std::remainder(right - left, twoPi) / 2.0;
    return angleError(heading, left + halfCone) > halfCone + headingMargin;
}

// Try both tangent directions in order of how much they improve upfield alignment.
// Each step is perpendicular to the ball bearing, so it does not drive into the ball.
inline std::array<Position, 2> sidestepDirections(Position robot, Position ball, Field field)
{
    std::array<Position, 2> directions{};
    const double dx = ball.x - robot.x;
    const double dy = ball.y - robot.y;
    const double distance = std::hypot(dx, dy);
    if (!insideField(robot, field) || !insideField(ball, field) || distance < 0.05) {
        return directions;
    }

    directions = {{{-dy / distance, dx / distance}, {dy / distance, -dx / distance}}};
    const auto nextPosition = [&](Position direction) {
        constexpr double stepDistance = 0.22;
        return Position{robot.x + stepDistance * direction.x, robot.y + stepDistance * direction.y};
    };
    const double upfield = std::atan2(-ball.y, field.halfLength - ball.x);
    const auto alignmentError = [&](Position direction) {
        const auto next = nextPosition(direction);
        return angleError(std::atan2(ball.y - next.y, ball.x - next.x), upfield);
    };
    if (alignmentError(directions[1]) < alignmentError(directions[0])) {
        std::swap(directions[0], directions[1]);
    }
    for (auto &direction : directions) {
        if (!insideField(nextPosition(direction), field)) direction = {};
    }
    return directions;
}

} // namespace kick_safety
