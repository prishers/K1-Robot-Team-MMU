#include "utils/kick_safety.h"

#include <iostream>
#include <limits>

namespace
{
bool check(const char *name, bool condition)
{
    if (!condition) std::cerr << name << " failed\n";
    return condition;
}
}

int main()
{
    using namespace kick_safety;
    constexpr Field field{4.5, 3.0, 0.75};
    constexpr double pi = twoPi / 2.0;
    const double invalid = std::numeric_limits<double>::quiet_NaN();

    bool ok = true;
    ok &= check("upfield shot", directionSafe({0, 0}, 0, field));
    ok &= check("direct own goal", !directionSafe({-2, 0}, pi, field));
    ok &= check("heading wraps at pi", !directionSafe({-2, 0}, -pi, field));
    ok &= check("post uncertainty", !directionSafe({-2, 0}, std::atan2(1.05, -2.5), field));
    ok &= check("symmetric post uncertainty", !directionSafe({-2, 0}, std::atan2(-1.05, -2.5), field));
    ok &= check("wide clearance", directionSafe({-4, 0}, pi / 2, field));
    ok &= check("goalkeeper clearance upfield", directionSafe({-4, 0}, 0, field));
    ok &= check("off-center own-goal kick",
                !directionSafe({-4.4, 0.7}, std::atan2(-0.7, -0.1), field));
    ok &= check("off-center upfield clearance near the goal line", directionSafe({-4.4, 0.7}, 0, field));
    ok &= check("ball on our goal line", !directionSafe({-4.5, 0}, 0, field));
    ok &= check("ball outside the field", !directionSafe({-4.6, 0}, 0, field));
    ok &= check("invalid goal dimensions", !directionSafe({-4, 0}, 0, {4.5, 3.0, invalid}));
    ok &= check("invalid heading", !directionSafe({-4, 0}, invalid, field));

    const Position ball{-3.0, 0.0};
    Position robot{-2.25, 0.0};
    bool recovered = false;
    for (int tick = 0; tick < 16; ++tick) {
        const double dx = ball.x - robot.x;
        const double dy = ball.y - robot.y;
        if (directionSafe(ball, std::atan2(dy, dx), field)) {
            recovered = true;
            break;
        }
        const auto step = sidestepDirections(robot, ball, field)[0];
        ok &= check("sidestep makes progress", std::hypot(step.x, step.y) > 0.9);
        ok &= check("sidestep avoids driving into the ball", std::abs(step.x * dx + step.y * dy) < 1e-9);
        robot.x += 0.10 * step.x;
        robot.y += 0.10 * step.y;
        ok &= check("sidestep stays in bounds", insideField(robot, field));
    }
    ok &= check("sidesteps produce a safe contact direction", recovered);

    const Position bySideline{-3.0, 2.95};
    const auto boundary = sidestepDirections(bySideline, {-3.5, 2.95}, field);
    ok &= check("sideline keeps an inward route", boundary[0].y < 0 || boundary[1].y < 0);
    ok &= check("sideline rejects an outward step", boundary[0].y <= 0 && boundary[1].y <= 0);
    const auto overlap = sidestepDirections(ball, ball, field);
    ok &= check("overlap does not guess a movement direction",
                std::hypot(overlap[0].x, overlap[0].y) == 0.0);

    return ok ? 0 : 1;
}
