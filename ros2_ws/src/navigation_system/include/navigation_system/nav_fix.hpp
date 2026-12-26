#pragma once

#include <cmath>

namespace nav_fix
{

/**
 * True when (latitude, longitude), in degrees, can be a real position: both finite, |latitude| <= 90,
 * |longitude| <= 180, and not (0, 0), which is what an unset GNSS fix or an empty UI field gives.
 * ResetHome used to accept anything here, and one NaN or out-of-range home made every stored route NaN.
 */
inline bool isUsablePosition(double latitude, double longitude)
{
    if (!std::isfinite(latitude) || !std::isfinite(longitude)) return false;
    if (std::abs(latitude) > 90.0 || std::abs(longitude) > 180.0) return false;
    return !(std::abs(latitude) < 1e-4 && std::abs(longitude) < 1e-4);
}

/**
 * Course over ground from a stream of local (x east, y north) positions.
 *
 * The heading is measured from an anchor that only moves once the rover is `minDistance` metres away
 * from it. Comparing consecutive fixes instead froze the heading whenever the rover moved less than the
 * threshold between two fixes (below 0.5 m/s at 10 Hz), and let GPS jitter swing it while stopped.
 */
struct HeadingTracker
{
    double minDistance = 0.5;   // metres travelled before the heading is updated
    bool haveAnchor = false;
    double anchorX = 0.0;
    double anchorY = 0.0;

    void reset() { haveAnchor = false; }

    /** Feed one position. Returns true and writes `heading` (rad clockwise from north, in [0, 2*pi)) when it changed. */
    bool update(double x, double y, double& heading)
    {
        if (!haveAnchor) {
            anchorX = x;
            anchorY = y;
            haveAnchor = true;
            return false;
        }
        const double dx = x - anchorX;
        const double dy = y - anchorY;
        if (std::hypot(dx, dy) < minDistance) return false;
        double h = std::atan2(dx, dy);
        if (h < 0.0) h += 2.0 * 3.14159265358979323846;   // not M_PI: that is a POSIX extension
        heading = h;
        anchorX = x;
        anchorY = y;
        return true;
    }
};

}  // namespace nav_fix
