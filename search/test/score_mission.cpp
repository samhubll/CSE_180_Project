// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Independent offline validation only. Production never reads person truth.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"

namespace
{
using Json = nlohmann::json;

Json read_json(const std::string & path)
{
  std::ifstream input(path);
  if (!input) {throw std::runtime_error("Cannot read " + path);}
  Json value;
  input >> value;
  return value;
}

bool finite_number(const Json & object, const std::string & key)
{
  return object.contains(key) && object[key].is_number() &&
         std::isfinite(object[key].get<double>());
}

// Successive shortest augmenting paths maximize cardinality FIRST, then
// minimize total horizontal error. Reverse edges permit reassignment; greedy
// nearest-neighbor scoring can otherwise hide a valid second-person match.
struct Edge
{
  int to;
  int reverse;
  int capacity;
  double cost;
};

void add_edge(std::vector<std::vector<Edge>> & graph, int a, int b, double cost)
{
  graph[a].push_back({b, static_cast<int>(graph[b].size()), 1, cost});
  graph[b].push_back({a, static_cast<int>(graph[a].size()) - 1, 0, -cost});
}

Json associate(const Json & estimates, const Json & truth, double tolerance, int minimum_images)
{
  if (!estimates.is_array() || !truth.is_array() || estimates.size() > 256 ||
    truth.size() > 256 || !std::isfinite(tolerance) || tolerance <= 0 || minimum_images < 2)
  {
    throw std::runtime_error("Invalid scoring arrays/size/tolerances: estimates=" +
        std::string(estimates.type_name()) + ", truth=" + truth.type_name());
  }
  const int ne = static_cast<int>(estimates.size());
  const int nt = static_cast<int>(truth.size());
  const int source = ne + nt;
  const int sink = source + 1;
  const int size = sink + 1;
  std::vector<std::vector<Edge>> graph(size);
  Json invalid = Json::array();
  std::set<std::string> ids;
  for (int i = 0; i < ne; ++i) {
    const auto & estimate = estimates[i];
    const std::string id = estimate.contains("id") ? estimate["id"].dump() : "missing";
    const bool valid = estimate.contains("id") && ids.insert(id).second &&
      finite_number(estimate, "x") && finite_number(estimate, "y") &&
      estimate.contains("observations") && estimate["observations"].is_number_integer() &&
      estimate["observations"].get<int64_t>() >= minimum_images;
    if (!valid) {
      invalid.push_back({{"estimate_index", i}, {"estimate", estimate},
          {"reason", "nonfinite_point_duplicate_id_or_insufficient_distinct_images"}});
      continue;
    }
    add_edge(graph, source, i, 0);
    for (int j = 0; j < nt; ++j) {
      if (!finite_number(truth[j], "x") || !finite_number(truth[j], "y")) {
        throw std::runtime_error("Nonfinite/missing validation truth coordinate");
      }
      const double error = std::hypot(estimate["x"].get<double>() - truth[j]["x"].get<double>(),
          estimate["y"].get<double>() - truth[j]["y"].get<double>());
      if (error <= tolerance) {add_edge(graph, i, ne + j, error);}
    }
  }
  for (int j = 0; j < nt; ++j) {
    add_edge(graph, ne + j, sink, 0);
  }
  while (true) {
    std::vector<double> distance(size, std::numeric_limits<double>::infinity());
    std::vector<int> previous(size, -1), previous_edge(size, -1);
    distance[source] = 0;
    for (int pass = 0; pass < size - 1; ++pass) {
      bool changed = false;
      for (int a = 0; a < size; ++a) {
        if (!std::isfinite(distance[a])) {continue;}
        for (size_t e = 0; e < graph[a].size(); ++e) {
          const auto & edge = graph[a][e];
          if (edge.capacity > 0 && distance[a] + edge.cost < distance[edge.to] - 1e-12) {
            distance[edge.to] = distance[a] + edge.cost;
            previous[edge.to] = a;
            previous_edge[edge.to] = static_cast<int>(e);
            changed = true;
          }
        }
      }
      if (!changed) {break;}
    }
    if (previous[sink] < 0) {break;}
    for (int b = sink; b != source; b = previous[b]) {
      auto & edge = graph[previous[b]][previous_edge[b]];
      --edge.capacity;
      ++graph[b][edge.reverse].capacity;
    }
  }
  Json matches = Json::array(), missed = Json::array(), extra = Json::array();
  std::set<int> matched_estimates, matched_truth;
  for (int i = 0; i < ne; ++i) {
    for (const auto & edge : graph[i]) {
      if (edge.to >= ne && edge.to < ne + nt && edge.capacity == 0) {
        const int j = edge.to - ne;
        matched_estimates.insert(i);
        matched_truth.insert(j);
        matches.push_back({{"estimate_index", i}, {"estimate", estimates[i]},
            {"truth_index", j}, {"truth", truth[j]}, {"horizontal_error_m", edge.cost}});
      }
    }
  }
  for (int i = 0; i < ne; ++i) {
    if (!matched_estimates.count(i)) {extra.push_back(estimates[i]);}
  }
  for (int j = 0; j < nt; ++j) {
    if (!matched_truth.count(j)) {missed.push_back(truth[j]);}
  }
  return {{"matches", matches}, {"misses", missed}, {"extra_confirmed_tracks", extra},
    {"invalid_estimates", invalid}, {"matched_count", matches.size()},
    {"truth_count", truth.size()}, {"estimate_count", estimates.size()},
    {"person_scoring_pass", missed.empty() && extra.empty() && invalid.empty()}};
}

Json scenario_by_id(const Json & catalog, const std::string & id, std::set<std::string> & visited)
{
  if (!visited.insert(id).second) {throw std::runtime_error("Scenario inheritance cycle");}
  for (const auto & scenario : catalog.at("scenarios")) {
    if (scenario.at("id") != id) {continue;}
    Json result = scenario;
    Json truth = scenario.value("truth", Json::array());
    if (scenario.contains("inherits")) {
      const auto parent = scenario_by_id(catalog, scenario["inherits"].get<std::string>(), visited);
      auto all = parent.at("truth");
      for (const auto & person : truth) {
        all.push_back(person);
      }
      truth = all;
    }
    result["truth"] = truth;
    return result;
  }
  throw std::runtime_error("Unknown scenario: " + id);
}

void self_test()
{
  auto person = [](int id, double x, int observations = 2) {
      return Json{{"id", id}, {"x", x}, {"y", 0.0}, {"observations", observations}};
    };
  auto truth = [](double x) {return Json{{"x", x}, {"y", 0.0}};};
  const auto reassigned = associate(Json::array({person(1, 0.1), person(2, -0.4)}),
      Json::array({truth(0), truth(0.5)}), 0.5, 2);
  if (reassigned["matched_count"] != 2) {throw std::runtime_error("Non-greedy matching test");}
  const auto duplicate = associate(Json::array({person(1, 0), person(2, 0.1)}),
      Json::array({truth(0)}), 0.5, 2);
  if (duplicate["person_scoring_pass"].get<bool>() ||
    duplicate["extra_confirmed_tracks"].size() != 1)
  {
    throw std::runtime_error("Duplicate-track test");
  }
  if (!associate(Json::array({person(1, 0.5)}), Json::array({truth(0)}), 0.5,
      2)["person_scoring_pass"].get<bool>())
  {
    throw std::runtime_error("Inclusive boundary test");
  }
  if (associate(Json::array({person(1, 0.500001)}), Json::array({truth(0)}), 0.5,
      2)["person_scoring_pass"].get<bool>() ||
    associate(Json::array({person(1, 0, 1)}), Json::array({truth(0)}), 0.5,
      2)["person_scoring_pass"].get<bool>() ||
    associate(Json::array({person(1, 0), person(1, 0.4)}), Json::array({truth(0), truth(0.4)}), 0.5,
      2)
    ["person_scoring_pass"].get<bool>())
  {
    throw std::runtime_error("Invalid-input/scoring tolerance test");
  }
  if (!associate(Json::array(), Json::array(), 0.5, 2)["person_scoring_pass"].get<bool>()) {
    throw std::runtime_error("Empty-world test");
  }
  std::cout << "Seven independent one-to-one scoring checks passed\n";
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc == 2 && std::string(argv[1]) == "--self-test") {self_test(); return 0;}
    if (argc != 5) {
      throw std::runtime_error(
        "Usage: score_mission MISSION.json SCENARIOS.json SCENARIO_ID OUTPUT.json");
    }
    const auto mission = read_json(argv[1]);
    const auto catalog = read_json(argv[2]);
    std::set<std::string> visited;
    const auto scenario = scenario_by_id(catalog, argv[3], visited);
    const auto criteria = catalog.at("criteria");
    const double error_limit = criteria.at("max_horizontal_error_m");
    const int minimum_images = criteria.at("minimum_distinct_images");
    if (error_limit > 0.5 || minimum_images < 2) {
      throw std::runtime_error("Scoring criteria may not loosen assignment requirements");
    }
    auto result = associate(mission.at("people"), scenario.at("truth"), error_limit,
      minimum_images);
    result["scenario_id"] = argv[3];
    result["scenario_kind"] = scenario.at("kind");
    result["mission_path"] = argv[1];
    result["horizontal_tolerance_m"] = error_limit;
    result["minimum_distinct_images"] = minimum_images;
    result["source_identity"] = mission.value("source_identity", "unrecorded");
    result["mission_status"] = mission.value("status", "missing");
    const auto returned = mission.value("return", Json::object());
    const bool action_success = returned.value("action_result", std::string{}) == "success" ||
      returned.value("action_result", std::string{}) == "SUCCEEDED";
    const bool return_pass = finite_number(returned, "xy_error") &&
      finite_number(returned, "yaw_error") &&
      returned["xy_error"].get<double>() <= criteria.at("home_xy_tolerance_m").get<double>() &&
      std::abs(returned["yaw_error"].get<double>()) <=
      criteria.at("home_yaw_tolerance_rad").get<double>() && action_success;
    const bool route_pass = mission.value("mode", "missing") == "full" &&
      mission.value("views_required", 0) > 0 &&
      mission.value("views_required", 0) == mission.value("views_completed", -1) &&
      mission.value("missed_views", Json::array()).empty();
    result["mission_completion_pass"] = mission.value("status", "missing") == "completed" &&
      mission.value("stopped", false) && route_pass && return_pass;
    result["pass"] = result["person_scoring_pass"].get<bool>() &&
      result["mission_completion_pass"].get<bool>() &&
      scenario.at("kind") == "required_success";
    result["diagnostic_only"] = scenario.at("kind") == "diagnostic";
    std::ofstream output(argv[4]);
    if (!output) {throw std::runtime_error("Cannot create output score");}
    output << result.dump(2) << '\n';
    std::cout << result.dump(2) << '\n';
    return result["pass"].get<bool>() ? 0 : 1;
  } catch (const std::exception & error) {
    std::cerr << "Scoring failed: " << error.what() << '\n';
    return 2;
  }
}
