#include <gtest/gtest.h>
#include "racing_path_planner/pure_pursuit.hpp"

using namespace racing;

class PurePursuitTest : public ::testing::Test {
protected:
    PurePursuit pp{0.26, 0.5, 0.4, 0.45};
};

TEST_F(PurePursuitTest, EmptyPathReturnsNullopt)
{
    VehicleState s;
    EXPECT_FALSE(pp.compute(s).has_value());
}

TEST_F(PurePursuitTest, StraightPathGivesZeroSteering)
{
    pp.setPath({{1,0},{2,0},{3,0},{4,0}});
    VehicleState s; // at origin, yaw 0
    auto cmd = pp.compute(s);
    ASSERT_TRUE(cmd.has_value());
    EXPECT_NEAR(cmd->steering_angle, 0.0, 1e-9);
}

TEST_F(PurePursuitTest, LeftTargetSteersLeft)
{
    pp.setPath({{1.0, 1.0}});
    VehicleState s;
    auto cmd = pp.compute(s);
    ASSERT_TRUE(cmd.has_value());
    EXPECT_GT(cmd->steering_angle, 0.0);
}

TEST_F(PurePursuitTest, SteeringClampedToMax)
{
    pp.setPath({{0.1, 5.0}});
    VehicleState s;
    auto cmd = pp.compute(s);
    ASSERT_TRUE(cmd.has_value());
    EXPECT_LE(std::abs(cmd->steering_angle), 0.45 + 1e-9);
}

TEST_F(PurePursuitTest, LookaheadGrowsWithSpeed)
{
    EXPECT_DOUBLE_EQ(pp.lookaheadDistance(0.0), 0.5);
    EXPECT_DOUBLE_EQ(pp.lookaheadDistance(10.0), 4.0);
}

TEST_F(PurePursuitTest, TightCurveReducesTargetSpeed)
{
    pp.setPath({{0.2, 3.0}});
    VehicleState s;
    auto tight = pp.compute(s);
    pp.setPath({{5.0, 0.1}});
    auto straight = pp.compute(s);
    ASSERT_TRUE(tight && straight);
    EXPECT_LT(tight->target_speed, straight->target_speed);
}

TEST_F(PurePursuitTest, PointBehindVehicleIsIgnored)
{
    pp.setPath({{-3.0, 0.0}});
    VehicleState s;
    EXPECT_FALSE(pp.compute(s).has_value());
}
