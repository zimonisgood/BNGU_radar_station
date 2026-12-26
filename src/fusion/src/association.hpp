#pragma once

#include <vector>

namespace radar_fusion
{
// Returns a detection index per track, or -1 when no edge is selected.
// Costs are normalized to [0, 1). Nonfinite and out-of-range edges are forbidden.
std::vector<int> assign(const std::vector<std::vector<double>> & costs);
}  // namespace radar_fusion
