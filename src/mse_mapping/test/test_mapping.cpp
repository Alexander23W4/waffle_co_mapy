#include <gtest/gtest.h>
#include "mapping.hpp"

using namespace mse;

TEST(Filter, OnlyPeerEndpoints)
{
  Scan scan;
  scan.range_min = 0.12;
  scan.range_max = 30.0;
  scan.angle_increment = 0.01;
  scan.ranges = {0.25, 0.85, 1.05, 1.5, INFINITY, NAN, 0.1};
  filter(scan, {{1, 0}}, 0.24);
  EXPECT_FLOAT_EQ(scan.ranges[0], 0.25);
  EXPECT_TRUE(std::isnan(scan.ranges[1]));
  EXPECT_TRUE(std::isnan(scan.ranges[2]));
  EXPECT_FLOAT_EQ(scan.ranges[3], 1.5);
  EXPECT_TRUE(std::isinf(scan.ranges[4]));
  EXPECT_TRUE(std::isnan(scan.ranges[5]));
  EXPECT_FLOAT_EQ(scan.ranges[6], 0.1);
}

TEST(Filter, BothEndsOfScanAndMultiplePeers)
{
  Scan scan;
  scan.range_max = 4;
  scan.angle_min = -M_PI;
  scan.angle_increment = M_PI / 2;
  scan.ranges = {1, 1, 1, 1, 1};
  filter(scan, {{-1, 0}, {0, 1}}, 0.2);
  EXPECT_TRUE(std::isnan(scan.ranges[0]));
  EXPECT_TRUE(std::isnan(scan.ranges[3]));
  EXPECT_TRUE(std::isnan(scan.ranges[4]));
  EXPECT_EQ(scan.ranges[1], 1);
  EXPECT_EQ(scan.ranges[2], 1);
}

Grid::SharedPtr row(std::vector<int8_t> cells)
{
  auto g = std::make_shared<Grid>();
  g->info.resolution = 1;
  g->info.width = cells.size();
  g->info.height = 1;
  g->data = cells;
  return g;
}

TEST(Merge, NegativeOriginConflictAndReplacement)
{
  auto a = row({0, 100, -1});
  a->info.origin.position.x = -2;
  auto b = row({0, 0, 100});
  const std::vector<Layer> layers{{a, {1, 0}}, {b, {}}};
  auto result = merge(layers);
  EXPECT_EQ(result.info.origin.position.x, -1);
  EXPECT_EQ(result.data, (std::vector<int8_t>{0, 100, 0, 100}));
  a->data[1] = 0;
  EXPECT_EQ(merge(layers).data[1], 0);
}

TEST(Merge, RotatedGridAndUnknownSpace)
{
  auto a = row({100, 0});
  auto b = row({0});
  auto result = merge({{a, {1, 0, M_PI / 2}}, {b, {2, 0}}});
  EXPECT_EQ(result.info.width, 3u);
  EXPECT_EQ(result.info.height, 2u);
  EXPECT_EQ(result.data, (std::vector<int8_t>{100, -1, 0, 0, -1, -1}));
  a->info.origin.orientation.z = std::sin(M_PI / 4);
  a->info.origin.orientation.w = std::cos(M_PI / 4);
  EXPECT_EQ(merge({{a, {1, 0}}, {b, {2, 0}}}).data, result.data);
}

TEST(Merge, InvalidInput)
{
  auto a = row({0});
  auto b = row({0, 100});
  EXPECT_THROW(merge({}), std::invalid_argument);
  EXPECT_THROW(merge({{a, {}}, {b, {1e7, 1e7}}}), std::invalid_argument);
  b->info.resolution = 0.5;
  EXPECT_THROW(merge({{a, {}}, {b, {}}}), std::invalid_argument);
  b->info.width = 8;
  EXPECT_THROW(merge({{b, {}}}), std::invalid_argument);
}
