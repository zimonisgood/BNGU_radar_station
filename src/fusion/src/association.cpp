#include "association.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace radar_fusion
{
std::vector<int> assign(const std::vector<std::vector<double>> & costs)
{
  const std::size_t rows = costs.size();
  if (rows == 0) {
    return {};
  }
  const std::size_t detections = costs.front().size();
  for (const auto & row : costs) {
    if (row.size() != detections) {
      throw std::invalid_argument("Association matrix must be rectangular");
    }
  }

  // One dummy column per track guarantees an unmatched option. Its cost
  // prioritizes valid cardinality before minimizing the sum of valid edges.
  const std::size_t columns = detections + rows;
  const double unmatched = static_cast<double>(rows) + 1.0;
  const auto weight = [&](std::size_t i, std::size_t j) {
      if (j >= detections) {
        return unmatched;
      }
      const double edge = costs[i][j];
      return std::isfinite(edge) && edge >= 0.0 && edge < 1.0 ? edge : 2.0 * unmatched;
    };
  std::vector<double> row_potential(rows + 1), column_potential(columns + 1);
  std::vector<std::size_t> owner(columns + 1), previous(columns + 1);

  for (std::size_t row = 1; row <= rows; ++row) {
    owner[0] = row;
    std::size_t column = 0;
    std::vector<double> slack(columns + 1, std::numeric_limits<double>::infinity());
    std::vector<bool> visited(columns + 1, false);
    do {
      visited[column] = true;
      const auto active = owner[column];
      double delta = std::numeric_limits<double>::infinity();
      std::size_t next = 0;
      for (std::size_t j = 1; j <= columns; ++j) {
        if (visited[j]) {
          continue;
        }
        const auto reduced = weight(active - 1, j - 1) -
          row_potential[active] - column_potential[j];
        if (reduced < slack[j]) {
          slack[j] = reduced;
          previous[j] = column;
        }
        if (slack[j] < delta) {
          delta = slack[j];
          next = j;
        }
      }
      for (std::size_t j = 0; j <= columns; ++j) {
        if (visited[j]) {
          row_potential[owner[j]] += delta;
          column_potential[j] -= delta;
        } else {
          slack[j] -= delta;
        }
      }
      column = next;
    } while (owner[column] != 0);

    do {
      const auto predecessor = previous[column];
      owner[column] = owner[predecessor];
      column = predecessor;
    } while (column != 0);
  }

  std::vector<int> result(rows, -1);
  for (std::size_t j = 1; j <= detections; ++j) {
    if (owner[j] != 0 && weight(owner[j] - 1, j - 1) < 1.0) {
      result[owner[j] - 1] = static_cast<int>(j - 1);
    }
  }
  return result;
}
}  // namespace radar_fusion
