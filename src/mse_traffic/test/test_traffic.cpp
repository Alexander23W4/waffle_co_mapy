#include "traffic.hpp"
#include <gtest/gtest.h>

using namespace mse_traffic;

TEST(Traffic, HeadOnAndBoundedYield)
{
  Traffic t(2);
  const std::vector<Motion> head_on{{{0, 0}, {0.25, 0}}, {{1, 0}, {-0.25, 0}}};
  EXPECT_EQ(t.limits(head_on, 1.0), (std::vector<double>{1, 0}));
  EXPECT_EQ(t.limits(head_on, 3.4), (std::vector<double>{1, 0}));
  EXPECT_EQ(t.limits(head_on, 3.6), (std::vector<double>{1, 1}));
  EXPECT_EQ(t.limits(head_on, 5.6), (std::vector<double>{1, 0}));
}

TEST(Traffic, CrossingAndEarlyRelease)
{
  Traffic t(2);
  std::vector<Motion> crossing{{{-0.6, 0}, {0.25, 0}}, {{0, -0.6}, {0, 0.25}}};
  EXPECT_EQ(t.limits(crossing, 10), (std::vector<double>{1, 0}));
  crossing[1].velocity.y = -0.25;
  EXPECT_EQ(t.limits(crossing, 10.1), (std::vector<double>{1, 1}));
}

TEST(Traffic, PassingInParallel)
{
  Traffic t(2);
  EXPECT_EQ(t.limits({{{0, 0}, {0.25, 0}}, {{0, 0.6}, {0.25, 0}}}, 0),
    (std::vector<double>{1, 1}));
  EXPECT_EQ(t.limits({{{0, 0}, {0.25, 0}}, {{1, 0.8}, {-0.25, 0}}}, 1),
    (std::vector<double>{1, 1}));
}

TEST(Traffic, StationaryPeerAndReverse)
{
  Traffic t(2);
  std::vector<Motion> backing{{{0, 0}, {0, 0}}, {{0.66, 0}, {-0.25, 0}}};
  EXPECT_NEAR(t.limits(backing, 2)[1], 0.5, 1e-9);
  backing[1].position.x = 0.54;
  EXPECT_DOUBLE_EQ(t.limits(backing, 3)[1], 0);
  backing[1].velocity.x = 0.25;
  EXPECT_DOUBLE_EQ(t.limits(backing, 4)[1], 1);
}

TEST(Traffic, PriorityNeverOverridesSafety)
{
  Traffic t(3);
  const std::vector<Motion> fleet{
    {{0, 0}, {0.25, 0}}, {{0.52, 0}, {-0.25, 0}}, {{4, 0}, {-0.25, 0}}};
  EXPECT_EQ(t.limits(fleet, 1), (std::vector<double>{0, 0, 1}));
  EXPECT_EQ(t.limits(fleet, 4), (std::vector<double>{0, 0, 1}));
}

TEST(Traffic, MostRestrictivePeerWins)
{
  Traffic t(3);
  EXPECT_EQ(t.limits({{{0, 0}, {0.25, 0}}, {{1.2, 0}, {-0.25, 0}}, {{0.5, 0}, {0, 0}}}, 1),
    (std::vector<double>{0, 0, 1}));
  EXPECT_EQ(t.limits({{{0, 0}, {0.25, 0}}, {{0, 0}, {0.25, 0}}, {{2, 0}, {0, 0}}}, 6),
    (std::vector<double>{0, 0, 1}));
}

TEST(Traffic, PersistentConflictingCommands)
{
  Traffic t(2);
  std::vector<Motion> cars{{{0, 0}, {0.25, 0}}, {{2, 0}, {-0.25, 0}}};
  for (int i = 0; i < 200; ++i) {
    const auto v = t.limits(cars, i * 0.05);
    for (int k = 0; k < 2; ++k) {
      cars[k].position.x += 0.05 * v[k] * cars[k].velocity.x;
    }
    EXPECT_GE(cars[1].position.x - cars[0].position.x, stop_distance - 1e-9);
  }
  EXPECT_NEAR(cars[1].position.x - cars[0].position.x, stop_distance, 0.005);
}
