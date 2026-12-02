// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Offline replay only; native-truth subsets below never alter production.
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "nlohmann/json.hpp"
#include "search/localization_quality.hpp"

using Json = nlohmann::json;
using Hits = std::vector<search_localization::Hit>;

Json metrics(const search_localization::DistanceField & field, const Hits & hits)
{
  const auto result = field.evaluate(hits);
  return {{"median", result.median_m}, {"p90", result.p90_m},
    {"finite", result.finite_hits}, {"known", result.known_hits},
    {"support", result.support}, {"clipped", result.clipped_distances},
    {"sufficient", result.sufficient}};
}

int main(int argc, char ** argv)
{
  try {
    if (argc != 4) {
      throw std::invalid_argument(
        "Usage: scan-motion-quality BAG_GRID.json PAIRED_GEOMETRY.json NEW_OUTPUT.json");
    }
    if (std::ifstream(argv[3]).good()) {throw std::runtime_error("Output already exists");}
    Json map, paired;
    std::ifstream(argv[1]) >> map;
    std::ifstream(argv[2]) >> paired;
    search_localization::Grid grid;
    grid.width = map.at("width");
    grid.height = map.at("height");
    grid.resolution = map.at("resolution");
    grid.origin_x = map.at("origin_xyz").at(0);
    grid.origin_y = map.at("origin_xyz").at(1);
    const auto q = map.at("origin_q").get<std::vector<double>>();
    if (q.size() != 4) {throw std::runtime_error("Malformed map quaternion");}
    grid.origin_yaw = std::atan2(2 * (q[3] * q[2] + q[0] * q[1]),
      1 - 2 * (q[1] * q[1] + q[2] * q[2]));
    grid.data = map.at("data").get<std::vector<int8_t>>();
    const search_localization::DistanceField field(grid);
    Json output = Json::array();
    for (const auto & record : paired.at("records")) {
      Json row = {{"source_ns", record.at("source_ns")},
        {"pitch_deg", record.at("pitch_deg")},
        {"horizontal_error_m", record.at("map_base_horizontal_error_m")},
        {"yaw_error_rad", record.at("map_base_yaw_error_rad")}};
      for (const auto * key : {"virtual", "native_planar", "native_physical"}) {
        Hits hits;
        for (const auto & point : record.at("hits").at(key)) {
          hits.push_back({point.at(0), point.at(1)});
        }
        row[key] = metrics(field, hits);
      }
      // Exploratory, post-hoc, native-truth sensitivity checks. These are not
      // acceptance criteria, a proposed production filter or a detector test.
      for (double cutoff : {0.02, 0.03, 0.05, 0.10}) {
        Hits hits;
        for (const auto & endpoint : record.at("endpoints")) {
          const auto & point = endpoint.at("physical_xyz");
          if (point.at(2).get<double>() > cutoff) {hits.push_back({point.at(0), point.at(1)});}
        }
        row["native_physical_above_" + std::to_string(cutoff)] = metrics(field, hits);
      }
      output.push_back(row);
    }
    std::ofstream file(argv[3]);
    file << output.dump(2) << '\n';
    if (!file) {throw std::runtime_error("Could not write output");}
    std::cout << "Replayed " << output.size() << " scans; no acceptance claim\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
