#include <gtest/gtest.h>
#include <cmath>
#include <cstdio>
#include <string>
#include "nav_nmea.hpp"
#include "nav_detour.hpp"
#include "nav_fix.hpp"
#include "ListOfWaypoints.hpp"
#include "Obstacle.hpp"
#include "Waypoint.hpp"

namespace
{

std::string makeNmeaSentence(const std::string& body)
{
    uint8_t sum = 0;
    for (char c : body) {
        sum ^= static_cast<uint8_t>(c);
    }
    char hex[4];
    std::snprintf(hex, sizeof(hex), "%02X", static_cast<unsigned>(sum));
    return "$" + body + "*" + hex + "\r\n";
}

}  // namespace

TEST(NavNmeaTest, ChecksumValidationRejectsCorruptedAndMissingFrames)
{
    const std::string rmc_body = "GNRMC,123519.00,A,5127.60000,N,11242.00000,W,010.0,090.0,091126,,,A";
    const std::string valid = makeNmeaSentence(rmc_body);
    EXPECT_TRUE(nav_nmea::verifyNmeaChecksum(valid));

    const std::string bad_hex = "$" + rmc_body + "*00\r\n";
    EXPECT_FALSE(nav_nmea::verifyNmeaChecksum(bad_hex));
    EXPECT_FALSE(nav_nmea::verifyNmeaChecksum("$" + rmc_body + "\r\n"));
    EXPECT_FALSE(nav_nmea::verifyNmeaChecksum("no_dollar*00"));

    // Only valid sentence is returned even when followed by a corrupted sentence in buffer
    const std::string buf = valid + "$" + rmc_body + "*FF\r\n";
    auto fields = nav_nmea::nmeaFields(buf, "RMC", true);
    ASSERT_FALSE(fields.empty());
    EXPECT_EQ(fields[2], "A");

    auto only_bad = nav_nmea::nmeaFields(bad_hex, "RMC", true);
    EXPECT_TRUE(only_bad.empty());
}

TEST(NavNmeaTest, GgaQualityFiltersDeadReckoningAndNoFix)
{
    EXPECT_FALSE(nav_nmea::isAcceptableGgaQuality(0));  // invalid / no fix
    EXPECT_TRUE(nav_nmea::isAcceptableGgaQuality(1));   // GPS
    EXPECT_TRUE(nav_nmea::isAcceptableGgaQuality(2));   // DGPS
    EXPECT_TRUE(nav_nmea::isAcceptableGgaQuality(4));   // RTK fixed
    EXPECT_TRUE(nav_nmea::isAcceptableGgaQuality(5));   // RTK float
    EXPECT_FALSE(nav_nmea::isAcceptableGgaQuality(6));  // dead reckoning
    EXPECT_FALSE(nav_nmea::isAcceptableGgaQuality(8));  // simulated
}

TEST(NavNmeaTest, ResetHomeRebasesLocalCoordinatesCleanly)
{
    constexpr int kHomePassword = 741021;
    Waypoint home1(-112.70, 51.46, 0.0, true);
    ASSERT_TRUE(home1.setHome(&home1, kHomePassword));

    Obstacle obs(10.0, 20.0, 5);
    EXPECT_NEAR(obs.getX(), 10.0, 1e-3);
    EXPECT_NEAR(obs.getY(), 20.0, 1e-3);

    // Move home to roughly obs's geodetic location and rebase
    auto obs_geo = Waypoint::local_To_GeodeticApprox(10.0, 20.0);
    Waypoint home2(obs_geo[1], obs_geo[0], 0.0, true);
    ASSERT_TRUE(home2.setHome(&home2, kHomePassword));
    obs.rebaseToHome();
    EXPECT_NEAR(obs.getX(), 0.0, 0.1);
    EXPECT_NEAR(obs.getY(), 0.0, 0.1);
}

TEST(NavDetourTest, CandidatesAreMeasuredFromTheObstacleCentre)
{
    // Obstacle r = 2 m at (10, 0); the track runs along y = 1.5, so the point of interest is (10, 1.5),
    // 1.5 m from the centre. Anchoring on the point of interest put the far-side "1 m past the apex"
    // waypoint 3 - 1.5 = 1.5 m from the centre, i.e. inside the obstacle.
    const double cx = 10.0, cy = 0.0, r = 2.0;
    const auto u = nav_detour::detourDirection(cx, cy, 10.0, 1.5, 1.0, 0.0);
    EXPECT_NEAR(u[0], 0.0, 1e-12);
    EXPECT_NEAR(u[1], -1.0, 1e-12);

    const auto nearSide = nav_detour::detourPoint(cx, cy, u, r + 1.0, -1);
    const auto farSide = nav_detour::detourPoint(cx, cy, u, r + 1.0, +1);
    EXPECT_NEAR(std::hypot(nearSide[0] - cx, nearSide[1] - cy), r + 1.0, 1e-12);
    EXPECT_NEAR(std::hypot(farSide[0] - cx, farSide[1] - cy), r + 1.0, 1e-12);
    EXPECT_GT(nearSide[1], cy);  // near side is the side the track passes on
    EXPECT_LT(farSide[1], cy);
}

TEST(NavDetourTest, TrackThroughTheCentreUsesTheTrackNormal)
{
    // POI coincides with the centre: the old code returned without adding any detour
    const auto u = nav_detour::detourDirection(5.0, 5.0, 5.0, 5.0, 3.0, 0.0);
    EXPECT_NEAR(u[0], 0.0, 1e-12);
    EXPECT_NEAR(u[1], 1.0, 1e-12);
    const auto none = nav_detour::detourDirection(5.0, 5.0, 5.0, 5.0, 0.0, 0.0);
    EXPECT_EQ(none[0], 0.0);
    EXPECT_EQ(none[1], 0.0);
}

TEST(NavFixTest, ResetHomeRejectsNonFiniteOutOfRangeAndNullPositions)
{
    EXPECT_TRUE(nav_fix::isUsablePosition(51.46, -112.70));
    EXPECT_TRUE(nav_fix::isUsablePosition(-90.0, 180.0));
    EXPECT_FALSE(nav_fix::isUsablePosition(std::nan(""), -112.70));
    EXPECT_FALSE(nav_fix::isUsablePosition(51.46, INFINITY));
    EXPECT_FALSE(nav_fix::isUsablePosition(95.0, -112.70));
    EXPECT_FALSE(nav_fix::isUsablePosition(51.46, -200.0));
    EXPECT_FALSE(nav_fix::isUsablePosition(0.0, 0.0));
}

TEST(NavFixTest, HeadingUpdatesWhenDrivingSlowly)
{
    // 0.2 m/s at 10 Hz is 2 cm per fix: under the old 5 cm per-fix threshold the heading never changed
    nav_fix::HeadingTracker tracker;
    double heading = 0.0;
    double x = 0.0, y = 0.0;
    for (int i = 0; i < 30; ++i) { y += 0.02; tracker.update(x, y, heading); }   // north
    EXPECT_NEAR(heading, 0.0, 1e-9);
    for (int i = 0; i < 30; ++i) { x += 0.02; tracker.update(x, y, heading); }   // then east
    EXPECT_NEAR(heading, M_PI / 2.0, 0.2);
}

TEST(NavFixTest, HeadingHoldsThroughJitterWhileStopped)
{
    nav_fix::HeadingTracker tracker;
    double heading = 1.0;
    const double jitter[][2] = {{0.0, 0.0}, {0.15, -0.1}, {-0.2, 0.1}, {0.1, 0.2}, {-0.1, -0.2}};
    for (const auto& p : jitter) EXPECT_FALSE(tracker.update(p[0], p[1], heading));
    EXPECT_DOUBLE_EQ(heading, 1.0);
}

TEST(NavWaypointListTest, RemoveMatchesNearestWaypointWithinOneMetre)
{
    constexpr int kHomePassword = 741021;
    Waypoint home(-112.70, 51.46, 0.0, true);
    ASSERT_TRUE(home.setHome(&home, kHomePassword));

    ListOfWaypoints route;
    route.add(new Waypoint(static_cast<double>(0.1f), static_cast<double>(30.3f)));   // as stored from a float32 add
    route.add(new Waypoint(0.6, 30.3));
    route.add(new Waypoint(50.0, 50.0));

    EXPECT_FALSE(route.removePoint(5.0, 5.0));          // nothing within 1 m: list unchanged
    EXPECT_TRUE(route.removePoint(0.1, 30.3));          // float64 request, used to miss the float32-stored point
    ASSERT_NE(route.getHead(), nullptr);
    EXPECT_NEAR(route.getHead()->point->getX(), 0.6, 1e-9);   // the nearer of the two candidates was removed

    auto geo = Waypoint::local_To_GeodeticApprox(50.0, 50.0);  // {latitude, longitude}
    EXPECT_TRUE(route.removeGeodeticPoint(geo[0], geo[1]));
    EXPECT_EQ(route.getHead(), route.getTail());        // only (0.6, 30.3) left
}
