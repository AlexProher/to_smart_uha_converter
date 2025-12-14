#include <gtest/gtest.h>
#include "to_smart_uha_converter/ackermann_utils.hpp"
#include <cmath>

using namespace to_smart_uha_converter::utils;

// TEST(AckermannUtils, FrontWheelsAngles)
// {
//     auto m = calc_front_wheels_angles(0.2, 1.0, 0.5);
//     ASSERT_NE(m.find("fL"), m.end());
//     ASSERT_NE(m.find("fR"), m.end());
//     EXPECT_TRUE(std::isfinite(m.at("fL")));
//     EXPECT_TRUE(std::isfinite(m.at("fR")));
//     // for a non-zero ack angle the left/right angles should differ
//     EXPECT_NE(m.at("fL"), m.at("fR"));
// }

TEST(AckermannUtils, FourWheelsAnglesAndRearNegation)
{
    auto m = calc_four_wheels_angles(0.3, 1.0, 0.6);
    ASSERT_NE(m.find("fL"), m.end());
    ASSERT_NE(m.find("fR"), m.end());
    ASSERT_NE(m.find("rL"), m.end());
    ASSERT_NE(m.find("rR"), m.end());
    EXPECT_NEAR(m.at("rL"), -m.at("fL"), 1e-9);
    EXPECT_NEAR(m.at("rR"), -m.at("fR"), 1e-9);
}

TEST(AckermannUtils, FourWheelsSpeedFallback)
{
    // target_steering == 0 -> denom zero -> fallback to equal speeds
    auto steering = calc_four_wheels_angles(0.0, 1.0, 0.5);
    auto speeds = calc_four_wheels_speed(steering, 0.0, 2.5);
    EXPECT_DOUBLE_EQ(speeds.at("fL"), 2.5);
    EXPECT_DOUBLE_EQ(speeds.at("fR"), 2.5);
    EXPECT_DOUBLE_EQ(speeds.at("rL"), 2.5);
    EXPECT_DOUBLE_EQ(speeds.at("rR"), 2.5);
}

// TEST(AckermannUtils, AckBasedAverages)
// {
//     auto steer = calc_four_wheels_angles(0.25, 1.0, 0.4);
//     double a2 = ack_based_two_wheels({{"fL", steer.at("fL")}, {"fR", steer.at("fR")}}, 1.0, 0.4);
//     double a4 = ack_based_four_wheels(steer, 1.0, 0.4);
//     EXPECT_TRUE(std::isfinite(a2));
//     EXPECT_TRUE(std::isfinite(a4));
// }

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
