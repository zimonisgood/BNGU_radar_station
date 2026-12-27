#include <gtest/gtest.h>

#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include "association.hpp"

using radar_fusion::assign;

TEST(Association, Empty) {
  EXPECT_TRUE(assign({}).empty());
  EXPECT_EQ(assign({{}, {}}), (std::vector<int>{-1, -1}));
}

TEST(Association, CardinalityBeforeLocalCost) {
  const auto bad = std::numeric_limits<double>::infinity();
  EXPECT_EQ(assign({{0.01, 0.8}, {0.7, bad}}), (std::vector<int>{1, 0}));
}

TEST(Association, InvalidAndRectangular) {
  const auto bad = std::numeric_limits<double>::infinity();
  EXPECT_EQ(assign({{bad}, {0.1}, {0.2}}), (std::vector<int>{-1, 0, -1}));
  EXPECT_EQ(assign({{bad, 1.0, -1.0}}), (std::vector<int>{-1}));
  EXPECT_THROW(assign({{0.1}, {0.1, 0.2}}), std::invalid_argument);
}

// Python and C++ share the inputs. C++ maximizes cardinality first, whereas
// tracking charges a fixed unmatched cost, so each policy has its own oracle.
TEST(Association, SharedTrackingCases) {
  std::ifstream input(ASSIGNMENT_FIXTURE);
  ASSERT_TRUE(input) << ASSIGNMENT_FIXTURE;
  std::string line;
  ASSERT_TRUE(std::getline(input, line));
  ASSERT_EQ(line, "name,rows,cols,costs,expected_cpp,expected_python");

  int cases = 0;
  while (std::getline(input, line)) {
    SCOPED_TRACE(line);
    std::istringstream fields(line);
    std::string name, rows, cols, costs, expected;
    ASSERT_TRUE(std::getline(fields, name, ',') && std::getline(fields, rows, ',') &&
                std::getline(fields, cols, ',') && std::getline(fields, costs, ',') &&
                std::getline(fields, expected, ','));
    std::vector<std::vector<double>> matrix(std::stoul(rows),
                                            std::vector<double>(std::stoul(cols)));
    std::istringstream values(costs), indices(expected);
    std::string token;
    for (auto& row : matrix) {
      for (auto& edge : row) {
        ASSERT_TRUE(values >> token);
        edge = std::stod(token);  // Include nan and signed infinities.
      }
    }
    ASSERT_FALSE(values >> token);
    std::vector<int> result(matrix.size());
    for (auto& index : result) {
      ASSERT_TRUE(indices >> index);
    }
    ASSERT_FALSE(indices >> token);
    EXPECT_EQ(assign(matrix), result);
    ++cases;
  }
  EXPECT_GT(cases, 0);
}
