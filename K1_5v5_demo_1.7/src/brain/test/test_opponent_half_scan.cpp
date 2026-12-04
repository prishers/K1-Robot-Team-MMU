#include "utils/opponent_half_scan.h"

#include <cmath>
#include <iostream>
#include <limits>

namespace
{
bool expectCommand(const char *name, std::optional<double> actual, std::optional<double> expected)
{
    if (!actual && !expected) return true;
    if (actual && expected && std::abs(*actual - *expected) < 1e-9) return true;
    std::cerr << name << ": unexpected turn command\n";
    return false;
}
} // namespace

int main()
{
    constexpr double fieldLength = 22.0;
    constexpr double speedLimit = 0.8;
    ball_search::OpponentHalfScan turn;

    bool ok = true;
    ok &= expectCommand("turn from our own goal", turn.turnSpeed(0, {-4, 0, 3.0}, fieldLength, speedLimit),
                        -speedLimit);
    ok &= expectCommand("turn from the other direction",
                        turn.turnSpeed(500, {-4, 0, -3.0}, fieldLength, speedLimit), speedLimit);
    ok &= expectCommand("stop turning when facing the far half",
                        turn.turnSpeed(3500, {-4, 0, 0.1}, fieldLength, speedLimit), 0.0);
    ok &= expectCommand("hold position for the camera scan",
                        turn.turnSpeed(6499, {-4, 0, 0.1}, fieldLength, speedLimit), 0.0);
    ok &= expectCommand("resume the regular sweep after scanning",
                        turn.turnSpeed(6500, {-4, 0, 0.1}, fieldLength, speedLimit), std::nullopt);

    ball_search::OpponentHalfScan sideline;
    const double heading = std::atan2(-4.0, fieldLength / 4.0 + 4.0);
    ok &= expectCommand("aim across the field from the sideline",
                        sideline.turnSpeed(0, {-4, 4, 0}, fieldLength, speedLimit), 1.5 * heading);

    ball_search::OpponentHalfScan timedOut;
    ok &= expectCommand("return to the regular sweep if the turn stalls",
                        timedOut.turnSpeed(6000, {-4, 0, 3.0}, fieldLength, speedLimit), std::nullopt);
    ok &= expectCommand("skip when already in the opponent's half",
                        timedOut.turnSpeed(0, {4, 0, 3.0}, fieldLength, speedLimit), std::nullopt);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    ok &= expectCommand("skip when pose is invalid",
                        timedOut.turnSpeed(0, {-4, 0, nan}, fieldLength, speedLimit), std::nullopt);
    return ok ? 0 : 1;
}
