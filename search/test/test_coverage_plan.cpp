// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#include <cstdio>
#include <fstream>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "search/coverage_plan.hpp"

// Exercise the same offline ray/clearance implementation used for the artifact.
// This compilation unit excludes the tool's command-line entry point.
#define SEARCH_COVERAGE_MAP_NO_MAIN
#include "coverage_map.cpp"  // NOLINT(build/include)

namespace
{
class SyntheticMap : public ::testing::Test
{
protected:
  void SetUp() override
  {
    pixels.assign(31 * 31, 254);
    for (int i = 0; i < 31; ++i) {
      pixels[i] = pixels[30 * 31 + i] = pixels[i * 31] = pixels[i * 31 + 30] = 0;
    }
  }
  void TearDown() override {std::remove(path.c_str());}
  Grid save()
  {
    std::ofstream out(path, std::ios::binary);
    out << "P5\n# synthetic geometry; no simulation or person data\n31 31\n255\n";
    out.write(reinterpret_cast<const char *>(pixels.data()), pixels.size());
    out.close();
    return Grid(path);
  }
  const std::string path = "/tmp/cse180-search-coverage-unit-map.pgm";
  std::vector<uint8_t> pixels;
};

Json executed_view(Point p)
{
  return {{"waypoint", 1}, {"heading", 0},
    {"target", {{"x", p.x}, {"y", p.y}, {"yaw", 0.0}, {"position_tolerance_m", 0.25}}},
    {"stationary_since_ns", 1000000000LL}, {"settled_after_ns", 1500000000LL},
    {"completed_ns", 3500000000LL}, {"stationary_through_ns", 3500000000LL},
    {"source_stamps", {1600000000LL, 2100000000LL}},
    {"image_poses", {{{"source_ns", 1600000000LL}, {"x", p.x}, {"y", p.y},
        {"yaw", 0.0}, {"linear_speed", 0.0}, {"angular_speed", 0.0}},
        {{"source_ns", 2100000000LL}, {"x", p.x}, {"y", p.y},
          {"yaw", 0.0}, {"linear_speed", 0.0}, {"angular_speed", 0.0}}}}};
}

Json execution_mission(const Json & view)
{
  return {{"mode", "smoke"}, {"status", "completed"}, {"waypoints_required", 1},
    {"views_required", 8}, {"views_completed", 1}, {"views", Json::array({view})}};
}
}  // namespace

TEST(CoveragePlan, EightViewsHaveNoAngularBlindSector)
{
  // Include both sides of the -pi/pi seam and an arbitrary arrival yaw.
  for (double yaw : {-3.12, -0.7, 0.0, 1.83, 3.12}) {
    for (int degree = -180; degree <= 180; ++degree) {
      const double bearing = degree * sc::kPi / 180.0;
      bool visible = false;
      for (double offset : sc::kScanOffsetsRad) {
        visible = visible || sc::in_view(bearing, yaw + offset);
      }
      EXPECT_TRUE(visible) << "yaw=" << yaw << " bearing=" << degree;
    }
  }
  EXPECT_TRUE(sc::in_view(-sc::kPi + 0.05, sc::kPi - 0.05));
  EXPECT_FALSE(sc::in_view(sc::kPi, 0));
  // Alternating opposite errors create the largest adjacent-heading gaps.
  for (double error_sign : {-1.0, 1.0}) {
    for (int degree = -180; degree <= 180; ++degree) {
      bool visible = false;
      for (std::size_t h = 0; h < sc::kScanOffsetsRad.size(); ++h) {
        const double error = (h % 2 ? error_sign : -error_sign) * sc::kMaximumHeadingErrorRad;
        visible = visible || sc::in_view(degree * sc::kPi / 180.0, sc::kScanOffsetsRad[h] + error);
      }
      EXPECT_TRUE(visible) << "bounded heading errors leave bearing=" << degree;
    }
  }
}

TEST(CoveragePlan, RouteHasDistinctFiniteStopsAndRequiresTwoImages)
{
  std::set<std::pair<double, double>> positions;
  ASSERT_GT(sc::warehouse_waypoints().size(), 1U);
  for (const auto & w : sc::warehouse_waypoints()) {
    EXPECT_TRUE(std::isfinite(w.x) && std::isfinite(w.y) && std::isfinite(w.yaw));
    EXPECT_TRUE(std::isfinite(w.position_tolerance_m) && w.position_tolerance_m > 0.0 &&
      w.position_tolerance_m < sc::kPlanningClearanceM);
    EXPECT_TRUE(positions.emplace(w.x, w.y).second);
  }
  EXPECT_GE(sc::kRequiredImagesPerHeading, 2U);
}

TEST_F(SyntheticMap, RangeAndShelfOcclusionAreBothRequired)
{
  Grid open = save();
  const Point a = open.point(15 * 31 + 5), b = open.point(15 * 31 + 25);
  EXPECT_TRUE(open.visible(a, b, 0.61));
  EXPECT_FALSE(open.visible(a, b, 0.59));
  for (int y = 1; y < 30; ++y) {
    pixels[y * 31 + 15] = 0;
  }
  Grid wall = save();
  EXPECT_FALSE(wall.visible(a, b, 1.0));
  // A connected floor around an occluder does not imply line of sight.
  pixels[2 * 31 + 15] = 254;
  Grid doorway = save();
  auto component = doorway.connected(a, 0.001);
  EXPECT_TRUE(component[doorway.index(b)]);
  EXPECT_FALSE(doorway.visible(a, b, 1.0));
}

TEST_F(SyntheticMap, UnknownCellsOccludeAndCornerTouchIsConservative)
{
  Grid open = save();
  const Point a = open.point(10 * 31 + 10), b = open.point(20 * 31 + 20);
  pixels[15 * 31 + 15] = 205;
  EXPECT_FALSE(save().visible(a, b, 1.0));
  pixels[15 * 31 + 15] = 254;
  pixels[14 * 31 + 15] = 0;
  EXPECT_FALSE(save().visible(a, b, 1.0));
}

TEST_F(SyntheticMap, ClearanceErosionRejectsNarrowPassages)
{
  for (int y = 1; y < 30; ++y) {
    pixels[y * 31 + 15] = 0;
  }
  pixels[15 * 31 + 15] = 254;
  Grid grid = save();
  const Point a = grid.point(15 * 31 + 8), b = grid.point(15 * 31 + 22);
  EXPECT_TRUE(grid.connected(a, 0.001)[grid.index(b)]);
  EXPECT_FALSE(grid.connected(a, 0.04)[grid.index(b)]);
  // Exact center distance minus the blocked-cell half diagonal is conservative.
  EXPECT_NEAR(grid.clearances[10 * 31 + 8], 0.21 - 0.03 / std::sqrt(2.0), 1e-10);
  EXPECT_NEAR(grid.exact_point_clearance(grid.point(10 * 31 + 8)), 0.195, 1e-10);
}

TEST_F(SyntheticMap, RayAlongCellBoundaryChecksBothSides)
{
  Grid grid = save();
  const double boundary_x = grid.origin_x + 10 * grid.resolution;
  const Point a{boundary_x, grid.point(5 * 31 + 10).y};
  const Point b{boundary_x, grid.point(25 * 31 + 10).y};
  EXPECT_TRUE(grid.visible(a, b, 1.0));
  pixels[15 * 31 + 9] = 0;
  EXPECT_FALSE(save().visible(a, b, 1.0));
  pixels[15 * 31 + 9] = 254;
  pixels[15 * 31 + 10] = 205;
  EXPECT_FALSE(save().visible(a, b, 1.0));
}

TEST_F(SyntheticMap, PersonRangeAnnulusIsSeparateFromDepthClip)
{
  const int side = 2 * static_cast<int>(std::ceil((sc::kUsableRangeM + 2) / 0.03)) + 1;
  std::vector<uint8_t> open_pixels(side * side, 254);
  std::ofstream out(path, std::ios::binary);
  out << "P5\n" << side << " " << side << "\n255\n";
  out.write(reinterpret_cast<const char *>(open_pixels.data()), open_pixels.size());
  out.close();
  Grid grid(path);
  const Point stop = grid.point((side / 2) * side + side / 2);
  const Point too_near{stop.x + sc::kMinimumUsableRangeM - 0.2, stop.y};
  const Point usable{stop.x + (sc::kMinimumUsableRangeM + sc::kUsableRangeM) / 2, stop.y};
  const Point too_far{stop.x + sc::kUsableRangeM + 0.2, stop.y};
  EXPECT_TRUE(grid.visible(stop, too_near, sc::kUsableRangeM));
  EXPECT_FALSE(view_visible(grid, stop, 0.0, too_near, sc::kUsableRangeM));
  EXPECT_TRUE(view_visible(grid, stop, 0.0, usable, sc::kUsableRangeM));
  EXPECT_FALSE(view_visible(grid, stop, 0.0, too_far, sc::kUsableRangeM));

  // Near on-axis trials do not establish the same radial range near a FOV
  // edge. Preserve the independent measured optical-depth floor, rather than
  // substituting the sensor's 0.3 m clipping distance.
  const Point near_axis{stop.x + 2.74, stop.y};
  const Point near_between_headings{stop.x + 2.74 * std::cos(sc::kPi / 8),
    stop.y + 2.74 * std::sin(sc::kPi / 8)};
  EXPECT_TRUE(view_visible(grid, stop, 0.0, near_axis, 8.0, 2.7));
  EXPECT_TRUE(view_visible(grid, stop, 0.0, near_between_headings, 8.0, 2.7, 0.3));
  EXPECT_FALSE(view_visible(grid, stop, 0.0, near_between_headings, 8.0, 2.7));
}

TEST_F(SyntheticMap, CandidateAuditKeepsNearLimitedFloorUncovered)
{
  // Every clear camera pose in this small open room is closer than the
  // measured 3.2 m usable range. Geometric line of sight alone must not turn
  // this target into a covered sample during the feasibility audit.
  constexpr int side = 121;
  std::vector<uint8_t> room(side * side, 254);
  for (int i = 0; i < side; ++i) {
    room[i] = room[(side - 1) * side + i] = room[i * side] = room[i * side + side - 1] = 0;
  }
  std::ofstream out(path, std::ios::binary);
  out << "P5\n" << side << ' ' << side << "\n255\n";
  out.write(reinterpret_cast<const char *>(room.data()), room.size());
  out.close();
  Grid grid(path);
  const int i = (side / 2) * side + side / 2;
  const Point target = grid.point(i);
  const auto component = grid.connected(target, sc::kPlanningClearanceM);
  const std::string audit_path = path + ".csv";
  audit_gaps(audit_path, grid, component, {{target, i, true}}, {false}, 8.0, 5, 4);
  std::ifstream audit(audit_path);
  std::string line, field;
  std::getline(audit, line);
  ASSERT_NE(line.find("visible_positions_ignoring_near_cutoff"), std::string::npos);
  std::getline(audit, line);
  std::istringstream record(line);
  std::vector<std::string> values;
  while (std::getline(record, field, ',')) {values.push_back(field);}
  ASSERT_GE(values.size(), 9U);
  EXPECT_EQ(std::stoul(values[6]), 0U);
  EXPECT_GT(std::stoul(values[7]), 0U);
  EXPECT_LT(std::stod(values[8]), sc::kMinimumUsableRangeM);
  std::remove(audit_path.c_str());

  // Moving the target near a corner creates valid far-side witnesses. The
  // optional tolerance probes must actually examine those candidates.
  const int corner_i = 20 * side + 20;
  audit_gaps(audit_path, grid, component,
    {{grid.point(corner_i), corner_i, true}}, {false}, 8.0, 5, 1, true);
  std::ifstream witnessed_audit(audit_path);
  std::getline(witnessed_audit, line);
  std::getline(witnessed_audit, line);
  std::istringstream witnessed_record(line);
  values.clear();
  while (std::getline(witnessed_record, field, ',')) {values.push_back(field);}
  ASSERT_EQ(values.size(), 16U);
  EXPECT_GT(std::stoul(values[6]), 0U);
  EXPECT_GT(std::stoul(values[12]), 0U);
  EXPECT_GT(std::stoul(values[13]), 0U);
  EXPECT_EQ(std::stoi(values[14]), 27);
  std::remove(audit_path.c_str());
}

TEST_F(SyntheticMap, ExecutedEvidenceCreditsOnlyTheCapturedCameraSector)
{
  constexpr int side = 401;
  std::vector<uint8_t> room(side * side, 254);
  std::ofstream out(path, std::ios::binary);
  out << "P5\n" << side << ' ' << side << "\n255\n";
  out.write(reinterpret_cast<const char *>(room.data()), room.size());
  out.close();
  Grid grid(path);
  const int center = (side / 2) * side + side / 2;
  const Point stop = grid.point(center);
  const auto evidence = executed_evidence(execution_mission(executed_view(stop)), grid);
  ASSERT_EQ(evidence.achieved_views, 1U);
  ASSERT_EQ(evidence.images.size(), 2U);
  EXPECT_EQ(evidence.requested_views, 8U);
  EXPECT_EQ(evidence.achieved_waypoints, 0U);
  EXPECT_FALSE(evidence.full_route_requested);
  const std::vector<FloorPoint> targets = {
    {grid.point(center + 167), center + 167, true},
    {grid.point(center - 167), center - 167, true}};
  const auto visible = executed_floor_visibility(grid, targets, evidence.images);
  EXPECT_TRUE(visible[0]);
  EXPECT_FALSE(visible[1]);
  // The nominal eight-heading planner can see behind the same pose. Calling
  // it during executed replay would falsely turn one recorded view into eight.
  EXPECT_TRUE(view_visible(grid, stop, 0.0, targets[1].p, 8.0));
}

TEST_F(SyntheticMap, ExecutedEvidenceRejectsTransitStaleOrIncompleteProof)
{
  Grid grid = save();
  const Json valid = executed_view(grid.point(15 * 31 + 15));
  std::vector<std::pair<Json, std::string>> cases;
  Json bad = valid;
  bad["source_stamps"][1] = 1600000000LL;
  cases.emplace_back(bad, "duplicate_source_stamp");
  bad = valid;
  bad["image_poses"].erase(1);
  cases.emplace_back(bad, "source_image_pose_missing");
  bad = valid;
  bad["source_stamps"][0] = 1490000000LL;
  bad["image_poses"][0]["source_ns"] = 1490000000LL;
  cases.emplace_back(bad, "source_stamp_outside_settled_view");
  bad = valid;
  bad["settled_after_ns"] = 1490000000LL;
  cases.emplace_back(bad, "insufficient_stationary_settle");
  bad = valid;
  bad["completed_ns"] = 3400000000LL;
  cases.emplace_back(bad, "insufficient_stationary_dwell");
  bad = valid;
  bad["stationary_through_ns"] = 3499999999LL;
  cases.emplace_back(bad, "stationary_through_ns_outside_dwell_interval");
  bad = valid;
  bad["stationary_through_ns"] = 3500000001LL;
  cases.emplace_back(bad, "stationary_through_ns_outside_dwell_interval");
  bad = valid;
  bad.erase("stationary_through_ns");
  cases.emplace_back(bad, "stationary_through_ns_missing");
  bad = valid;
  bad["stationary_through_ns"] = 3500000000.0;
  cases.emplace_back(bad, "expected integer");
  bad = valid;
  bad["image_poses"][0]["angular_speed"] = 0.031;
  cases.emplace_back(bad, "source_image_robot_not_stationary");
  bad = valid;
  bad["image_poses"][0]["x"] = bad["target"]["x"].get<double>() + 0.26;
  cases.emplace_back(bad, "source_image_outside_pose_gate");
  bad = valid;
  bad["image_poses"][0]["yaw"] = 0.18;
  cases.emplace_back(bad, "source_image_outside_pose_gate");
  for (const auto & item : cases) {
    const auto evidence = executed_evidence(execution_mission(item.first), grid);
    EXPECT_EQ(evidence.achieved_views, 0U) << item.second;
    EXPECT_TRUE(evidence.images.empty()) << item.second;
    ASSERT_EQ(evidence.views.size(), 1U);
    EXPECT_EQ(evidence.views[0].reason, item.second);
  }
}

TEST_F(SyntheticMap, ExecutedEvidenceRejectsReusedProofAndWrongFullRoute)
{
  Grid grid = save();
  const Json view = executed_view(grid.point(15 * 31 + 15));
  Json mission = execution_mission(view);
  mission["views"].push_back(view);
  mission["views_completed"] = 2;
  auto evidence = executed_evidence(mission, grid);
  EXPECT_EQ(evidence.achieved_views, 0U);
  EXPECT_EQ(evidence.views[0].reason, "duplicate_waypoint_heading_record");
  EXPECT_EQ(evidence.views[1].reason, "duplicate_waypoint_heading_record");

  mission["waypoints_required"] = 2;
  mission["views_required"] = 16;
  mission["views"][1]["waypoint"] = 2;
  evidence = executed_evidence(mission, grid);
  EXPECT_EQ(evidence.achieved_views, 0U);
  EXPECT_EQ(evidence.views[0].reason, "source_reused_across_views");

  mission = execution_mission(view);
  mission["mode"] = "full";
  mission["waypoints_required"] = sc::warehouse_waypoints().size();
  mission["views_required"] = sc::warehouse_waypoints().size() * 8;
  evidence = executed_evidence(mission, grid);
  EXPECT_TRUE(evidence.full_route_requested);
  EXPECT_EQ(evidence.achieved_views, 0U);
  EXPECT_EQ(evidence.views[0].reason, "target_differs_from_current_full_route");
}

TEST(CoverageEvidence, MissionFileDigestUsesStandardSha256)
{
  EXPECT_EQ(sha256(""),
    "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(sha256("abc"),
    "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
}
