#include "utils/chase_prediction.h"

#include <cmath>
#include <iostream>
#include <limits>

namespace
{
using chase_prediction::Position;

bool expectTarget(const char *name, const std::optional<Position> &actual,
                  const std::optional<Position> &expected)
{
    if (!actual && !expected) return true;
    if (actual && expected &&
        std::hypot((*actual)[0] - (*expected)[0], (*actual)[1] - (*expected)[1]) < 1e-9) {
        return true;
    }
    std::cerr << name << ": unexpected chase target\n";
    return false;
}
} // namespace

int main()
{
    using chase_prediction::leadTarget;

    const Position halfField{11.0, 7.0};
    const Position ball{2.0, 0.2};
    const std::vector<Position> rolling{
        {2.0, 0.00}, {2.0, 0.08}, {2.0, 0.16}, {2.0, 0.24}, {2.0, 0.32},
        {2.0, 0.40}, {2.0, 0.48}, {2.0, 0.56}, {2.0, 0.64}
    };

    bool ok = true;
    ok &= expectTarget("rolling ball", leadTarget(ball, rolling, 0, 100, 2, 1.6, halfField),
                       Position{2.0, 0.44});
    ok &= expectTarget("exposure age", leadTarget(ball, rolling, 100, 100, 2, 1.6, halfField),
                       Position{2.0, 0.52});
    ok &= expectTarget("minimum look-ahead", leadTarget(ball, rolling, 0, 100, 2, 4, halfField),
                       Position{2.0, 0.36});
    ok &= expectTarget("maximum look-ahead", leadTarget(ball, rolling, 0, 100, 8, 1.6, halfField),
                       Position{2.0, 0.68});
    ok &= expectTarget("60 cm cap", leadTarget(ball, {{2, 0}, {3, 0}}, 0, 100, 2, 1.6, halfField),
                       Position{2.6, 0.2});

    const double nan = std::numeric_limits<double>::quiet_NaN();
    ok &= expectTarget("stationary ball", leadTarget(ball, {ball, ball}, 0, 100, 2, 1.6, halfField),
                       std::nullopt);
    ok &= expectTarget("stale observation", leadTarget(ball, rolling, 251, 100, 2, 1.6, halfField),
                       std::nullopt);
    ok &= expectTarget("future observation", leadTarget(ball, rolling, -1, 100, 2, 1.6, halfField),
                       std::nullopt);
    ok &= expectTarget("close ball", leadTarget(ball, rolling, 0, 100, 1.2, 1.6, halfField),
                       std::nullopt);
    ok &= expectTarget("missing prediction", leadTarget(ball, {}, 0, 100, 2, 1.6, halfField),
                       std::nullopt);
    ok &= expectTarget("ball near boundary",
                       leadTarget({2, 6.9}, rolling, 0, 100, 2, 1.6, halfField), std::nullopt);
    ok &= expectTarget("prediction near boundary",
                       leadTarget(ball, {{2, 6.5}, {2, 7}}, 0, 100, 2, 1.6, halfField),
                       std::nullopt);
    ok &= expectTarget("target near boundary",
                       leadTarget({2, 6.7}, rolling, 0, 100, 2, 1.6, halfField), std::nullopt);
    ok &= expectTarget("invalid sample interval",
                       leadTarget(ball, rolling, 0, nan, 2, 1.6, halfField), std::nullopt);
    return ok ? 0 : 1;
}
