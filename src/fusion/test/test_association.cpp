#include <gtest/gtest.h>

#include <limits>

#include "association.hpp"

using radar_fusion::assign;

TEST(Association, Empty)
{
  EXPECT_TRUE(assign({}).empty());
  EXPECT_EQ(assign({{}, {}}), (std::vector<int>{-1, -1}));
}

TEST(Association, CardinalityBeforeLocalCost)
{
  const auto bad = std::numeric_limits<double>::infinity();
  EXPECT_EQ(assign({{0.01, 0.8}, {0.7, bad}}), (std::vector<int>{1, 0}));
}

TEST(Association, InvalidAndRectangular)
{
  const auto bad = std::numeric_limits<double>::infinity();
  EXPECT_EQ(assign({{bad}, {0.1}, {0.2}}), (std::vector<int>{-1, 0, -1}));
  EXPECT_EQ(assign({{bad, 1.0, -1.0}}), (std::vector<int>{-1}));
  EXPECT_THROW(assign({{0.1}, {0.1, 0.2}}), std::invalid_argument);
}
