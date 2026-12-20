// SPDX-License-Identifier: MulanPSL-2.0
#include "sparse_chains.h"
#include <karto_sdk/Mapper.h>
#include <iterator>
#include <set>
#include <stdexcept>
#include <vector>

namespace mapping_slam {
const char *sparse_chain_policy() { return "sparse-state-chains-v1"; }
}

namespace karto {
// Karto 2.6.10 bounds the forward StateId walk by the number of remaining
// scans. After retirement those numbers differ. Walk actual ordered vertices
// instead, keeping the same candidate discovery, distance and exclusion rules.
// Loaded only by this package's SLAM processes, not sensor adapters or RTAB-Map.
std::vector<LocalizedRangeScanVector> MapperGraph::FindNearChains(LocalizedRangeScan *input) {
  const bool barycenter = m_pMapper->getParamUseScanBarycenter();
  const auto origin = input->GetReferencePose(barycenter);
  const double radius = m_pMapper->getParamLinkScanMaximumDistance();
  const double limit = radius * radius + KT_TOLERANCE;
  const auto candidates = FindNearLinkedScans(input, radius);
  std::set<LocalizedRangeScan *> visited;
  std::vector<LocalizedRangeScanVector> result;

  for (auto *reference : candidates) {
    if (!reference || reference == input || !visited.insert(reference).second) {
      continue;
    }
    const auto &index = GetVertices().at(reference->GetSensorName());
    const auto center = index.find(reference->GetStateId());
    if (center == index.end()) {
      throw std::runtime_error("historical scan is missing from its sensor's graph index");
    }
    LocalizedRangeScanVector before, after;
    bool contains_input = false;
    auto append = [&](const auto &entry, LocalizedRangeScanVector &part) {
      auto *scan = entry.second ? entry.second->GetObject() : nullptr;
      if (scan == input) contains_input = true;
      if (!scan) return true;
      if (!(origin.SquaredDistance(scan->GetReferencePose(barycenter)) < limit)) return false;
      part.push_back(scan);
      visited.insert(scan);
      return true;
    };
    for (auto it = center; it != index.begin();) {
      if (!append(*--it, before)) break;
    }
    for (auto it = std::next(center); it != index.end(); ++it) {
      if (!append(*it, after)) break;
    }
    if (!contains_input) {
      LocalizedRangeScanVector chain(before.rbegin(), before.rend());
      chain.push_back(reference);
      chain.insert(chain.end(), after.begin(), after.end());
      result.push_back(std::move(chain));
    }
  }
  return result;
}
}  // namespace karto
