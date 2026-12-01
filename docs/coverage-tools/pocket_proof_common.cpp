// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Shared implementation included by the two standalone proof generators.
// It is intentionally not a separate executable or a ROS component.
#ifndef CSE180_COVERAGE_PROOF_COMMON_CPP_
#define CSE180_COVERAGE_PROOF_COMMON_CPP_

#define SEARCH_COVERAGE_MAP_NO_MAIN
#include "../../search/test/coverage_map.cpp"  // NOLINT(build/include)

namespace
{
namespace coverage_proof
{
using Document = nlohmann::ordered_json;
constexpr double kCameraOffsetM = 0.0596;
constexpr std::size_t kPolygonSides = 128;

struct Arguments
{
  std::string map;
  std::filesystem::path output;
};

Arguments arguments(int argc, char ** argv)
{
  if (argc > 3) {throw std::runtime_error("usage: GENERATOR [MAP.pgm] [OUTPUT_DIRECTORY]");}
  Arguments result{argc > 1 ? argv[1] :
    "/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm",
    argc > 2 ? argv[2] : "/tmp/cse180-coverage-proofs"};
  std::filesystem::create_directories(result.output);
  return result;
}

void write_json(const std::filesystem::path & path, const Document & document)
{
  std::ofstream out(path);
  if (!out) {throw std::runtime_error("cannot write " + path.string());}
  out << document.dump(2) << '\n';
  out.flush();
  if (!out) {throw std::runtime_error("failed writing " + path.string());}
}

Document map_document(const Arguments & args, const Grid & grid)
{
  std::ifstream in(args.map, std::ios::binary);
  std::ostringstream bytes;
  bytes << in.rdbuf();
  if (!in || in.bad()) {throw std::runtime_error("cannot read map for digest");}
  return {{"path", args.map}, {"sha256", sha256(bytes.str())},
    {"resolution_m", grid.resolution}, {"origin_x_m", grid.origin_x},
    {"origin_y_m", grid.origin_y}, {"width", grid.width}, {"height", grid.height}};
}

struct View
{
  Point p;
  double first_heading, intended_heading, tolerance;
};

struct ProbeResult
{
  std::size_t passed = 0, total = 0;
  std::vector<std::size_t> failures;
  double min_range = std::numeric_limits<double>::infinity();
  double min_optical = std::numeric_limits<double>::infinity();
  double min_exact_clearance = std::numeric_limits<double>::infinity();
  double min_conservative_estimator = std::numeric_limits<double>::infinity();
};

ProbeResult probes(
  const Grid & grid, const View & view, const std::vector<Point> & targets,
  const std::filesystem::path & path, bool dense, bool west_columns = false)
{
  std::ofstream out;
  if (!path.empty()) {
    out.open(path);
    if (!out) {throw std::runtime_error("cannot write probe CSV");}
    out << "target_x_m,target_y_m,viewpoint_x_m,viewpoint_y_m,intended_heading_rad,"
      "position_probe,actual_x_m,actual_y_m,yaw_error_rad,"
        << (west_columns ? "camera_range_m,optical_depth_m," :
      "actual_camera_range_m,actual_optical_depth_m,") << "exact_base_clearance_m,"
        << (west_columns ? "" : "conservative_estimator_m,") << "visible\n"
        << std::setprecision(17);
  }
  const int directions = dense ? 360 : 8, yaw_steps = dense ? 40 : 2;
  struct Position {Point p; double exact, conservative;};
  std::vector<Position> positions;
  ProbeResult result;
  result.failures.assign(targets.size(), 0);
  for (int pos = 0; pos <= directions; ++pos) {
    Point p = view.p;
    if (pos) {
      const double angle = (pos - 1) * 2 * sc::kPi / directions;
      p.x += view.tolerance * std::cos(angle);
      p.y += view.tolerance * std::sin(angle);
    }
    const double exact = grid.exact_point_clearance(p), conservative = grid.point_clearance(p);
    positions.push_back({p, exact, conservative});
    result.min_exact_clearance = std::min(result.min_exact_clearance, exact);
    result.min_conservative_estimator = std::min(result.min_conservative_estimator, conservative);
  }
  const auto record = [&](std::size_t target_index, int pos, int yaw_step) {
      const Point target = targets[target_index], p = positions[pos].p;
      const double error = (-10 + 20.0 * yaw_step / yaw_steps) * sc::kPi / 180;
      const double heading = view.intended_heading + error;
      const Point camera{p.x - kCameraOffsetM * std::cos(heading),
        p.y - kCameraOffsetM * std::sin(heading)};
      const double range = dist(camera, target);
      const double optical = (target.x - camera.x) * std::cos(heading) +
        (target.y - camera.y) * std::sin(heading);
      const bool visible = single_view_visible(grid, p, heading, target, sc::kUsableRangeM);
      ++result.total;
      result.passed += visible;
      result.failures[target_index] += !visible;
      result.min_range = std::min(result.min_range, range);
      result.min_optical = std::min(result.min_optical, optical);
      if (out.is_open()) {
        out << target.x << ',' << target.y << ',' << view.p.x << ',' << view.p.y << ','
            << view.intended_heading << ',' << pos << ',' << p.x << ',' << p.y << ','
            << error << ',' << range << ',' << optical << ',' << positions[pos].exact << ',';
        if (!west_columns) {out << positions[pos].conservative << ',';}
        out << visible << '\n';
      }
    };
  if (west_columns) {
    for (std::size_t t = 0; t < targets.size(); ++t) {
      for (int p = 0; p <= directions; ++p) {
        for (int e = 0; e <= yaw_steps; ++e) {record(t, p, e);}
      }
    }
  } else {
    for (int p = 0; p <= directions; ++p) {
      for (int e = 0; e <= yaw_steps; ++e) {
        for (std::size_t t = 0; t < targets.size(); ++t) {record(t, p, e);}
      }
    }
  }
  if (out.is_open()) {
    out.flush();
    if (!out) {throw std::runtime_error("failed writing probe CSV");}
  }
  return result;
}

double minimum_sinusoid(double a, double b, double low, double high)
{
  double result = std::min(a * std::cos(low) + b * std::sin(low),
      a * std::cos(high) + b * std::sin(high));
  const double minimum_angle = std::atan2(b, a) + sc::kPi;
  const double k = std::ceil((low - minimum_angle) / (2 * sc::kPi));
  if (minimum_angle + k * 2 * sc::kPi <= high) {result = -std::hypot(a, b);}
  return result;
}

Document target_bound(const View & view, Point target)
{
  const double dx = target.x - view.p.x, dy = target.y - view.p.y;
  const double d = std::hypot(dx, dy), bearing = std::atan2(dy, dx);
  const double h = view.intended_heading, error = sc::kMaximumHeadingErrorRad;
  double radial = 1e30, optical = 1e30;
  for (double e : {-error, error}) {
    const Point camera{view.p.x - kCameraOffsetM * std::cos(h + e),
      view.p.y - kCameraOffsetM * std::sin(h + e)};
    radial = std::min(radial, dist(camera, target) - view.tolerance);
    optical = std::min(optical, (target.x - camera.x) * std::cos(h + e) +
        (target.y - camera.y) * std::sin(h + e) - view.tolerance);
  }
  // Include a possible interior cosine minimum, rather than assuming that
  // endpoint minima apply to an arbitrary target/heading interval.
  const double angle = bearing + sc::kPi;
  const double k = std::ceil((h - error - angle) / (2 * sc::kPi));
  if (angle + k * 2 * sc::kPi <= h + error) {
    radial = std::min(radial, std::abs(d - kCameraOffsetM) - view.tolerance);
    optical = std::min(optical, -d + kCameraOffsetM - view.tolerance);
  }
  if (d <= kCameraOffsetM + view.tolerance) {
    throw std::runtime_error("target too close for the angular bound");
  }
  const double fov_bound = std::abs(sc::wrap_angle(bearing - h)) + error +
    std::asin((kCameraOffsetM + view.tolerance) / d);
  const double half = sc::kHorizontalFovRad / 2;
  double plane = 1e30;
  for (double sign : {-1.0, 1.0}) {
    const double a = std::sin(half) * dx + sign * std::cos(half) * dy;
    const double b = std::sin(half) * dy - sign * std::cos(half) * dx;
    plane = std::min(plane, minimum_sinusoid(a, b, h - error, h + error) +
        kCameraOffsetM * std::sin(half) - view.tolerance);
  }
  return {{"target_x_m", target.x}, {"target_y_m", target.y},
    {"bearing_from_goal_rad", bearing},
    {"base_bearing_minus_intended_rad", sc::wrap_angle(bearing - h)},
    {"minimum_radial_range_m", radial},
    {"maximum_radial_range_upper_bound_m", d + kCameraOffsetM + view.tolerance},
    {"minimum_optical_depth_m", optical},
    {"fov_maximum_absolute_angle_bound_rad", fov_bound}, {"fov_half_angle_rad", half},
    {"fov_margin_rad", half - fov_bound}, {"fov_halfplane_minimum_margin_m", plane}};
}

double cross(Point a, Point b, Point c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

std::vector<Point> convex_hull(std::vector<Point> points)
{
  std::sort(points.begin(), points.end(), [](Point a, Point b) {
      return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
  std::vector<Point> hull;
  for (Point p : points) {
    while (hull.size() > 1 && cross(hull[hull.size() - 2], hull.back(), p) <= 0) {hull.pop_back();}
    hull.push_back(p);
  }
  const std::size_t lower = hull.size();
  for (int i = static_cast<int>(points.size()) - 2; i >= 0; --i) {
    while (hull.size() > lower && cross(hull[hull.size() - 2], hull.back(), points[i]) <= 0) {
      hull.pop_back();
    }
    hull.push_back(points[i]);
  }
  hull.pop_back();
  return hull;
}

bool intersects_rectangle(const std::vector<Point> & polygon, Point center, double half)
{
  std::vector<Point> axes{{1, 0}, {0, 1}};
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const Point a = polygon[i], b = polygon[(i + 1) % polygon.size()];
    axes.push_back({a.y - b.y, b.x - a.x});
  }
  for (Point axis : axes) {
    double low = 1e30, high = -1e30;
    for (Point p : polygon) {
      const double value = p.x * axis.x + p.y * axis.y;
      low = std::min(low, value); high = std::max(high, value);
    }
    const double mid = center.x * axis.x + center.y * axis.y;
    const double radius = half * (std::abs(axis.x) + std::abs(axis.y));
    if (high < mid - radius - 1e-12 || mid + radius < low - 1e-12) {return false;}
  }
  return true;
}

Document los_envelope(
  const Grid & grid, const View & view, const std::vector<Point> & targets,
  const std::filesystem::path & csv_path)
{
  const double radius = view.tolerance + 2 * kCameraOffsetM *
    std::sin(sc::kMaximumHeadingErrorRad / 2);
  const double outer = std::nextafter(radius / std::cos(sc::kPi / kPolygonSides),
      std::numeric_limits<double>::infinity());
  const Point camera{view.p.x - kCameraOffsetM * std::cos(view.intended_heading),
    view.p.y - kCameraOffsetM * std::sin(view.intended_heading)};
  std::ofstream csv(csv_path);
  if (!csv) {throw std::runtime_error("cannot write LOS envelope CSV");}
  csv << "target_x_m,target_y_m,camera_origin_envelope_radius_m,circumscribed_polygon_sides,"
    "hull_vertices,blocked_rectangle_intersections,map_boundary_intersection\n"
      << std::setprecision(17);
  Document counts = Document::array(), boundaries = Document::array();
  for (Point target : targets) {
    std::vector<Point> points{target};
    for (std::size_t i = 0; i < kPolygonSides; ++i) {
      const double angle = 2 * sc::kPi * i / kPolygonSides;
      points.push_back({camera.x + outer * std::cos(angle), camera.y + outer * std::sin(angle)});
    }
    const auto polygon = convex_hull(points);
    double xmin = 1e30, xmax = -1e30, ymin = 1e30, ymax = -1e30;
    for (Point p : polygon) {
      xmin = std::min(xmin, p.x); xmax = std::max(xmax, p.x);
      ymin = std::min(ymin, p.y); ymax = std::max(ymax, p.y);
    }
    const bool boundary = xmin <= grid.origin_x || ymin <= grid.origin_y ||
      xmax >= grid.origin_x + grid.width * grid.resolution ||
      ymax >= grid.origin_y + grid.height * grid.resolution;
    std::size_t blocked = 0;
    const double half = grid.resolution / 2;
    for (int y = 0; y < grid.height; ++y) {
      for (int x = 0; x < grid.width; ++x) {
        if (grid.free(x, y)) {continue;}
        const Point p = grid.point(y * grid.width + x);
        if (p.x + half < xmin || p.x - half > xmax ||
          p.y + half < ymin || p.y - half > ymax) {continue;}
        blocked += intersects_rectangle(polygon, p, half);
      }
    }
    counts.push_back(blocked); boundaries.push_back(boundary);
    csv << target.x << ',' << target.y << ',' << radius << ',' << kPolygonSides << ','
        << polygon.size() << ',' << blocked << ',' << boundary << '\n';
  }
  return {{"camera_origin_disk_radius_m", radius},
    {"circumscribed_polygon_sides", kPolygonSides},
    {"blocked_rectangle_intersections", counts}, {"map_boundary_intersections", boundaries}};
}

Document sensor_document()
{
  return {{"radial_minimum_m", sc::kMinimumUsableRangeM},
    {"radial_maximum_m", sc::kUsableRangeM},
    {"usable_optical_depth_minimum_m", sc::kMinimumUsableOpticalDepthM},
    {"horizontal_fov_rad", sc::kHorizontalFovRad}, {"camera_rear_offset_m", kCameraOffsetM}};
}

Document clearance_document(const Grid & grid, const View & view)
{
  const double exact = grid.exact_point_clearance(view.p), conservative = grid.point_clearance(view.p);
  return {{"nominal_exact_m", exact}, {"nominal_conservative_lower_bound_m", conservative},
    {"whole_disk_true_clearance_lower_bound_from_exact_m", exact - view.tolerance},
    {"whole_disk_true_clearance_lower_bound_from_conservative_m", conservative - view.tolerance}};
}

Document proof_notes()
{
  return Document::array({
      "Exact distance to blocked cell rectangles/map boundary is 1-Lipschitz. "
      "The conservative nominal value is a lower bound on that exact distance; "
      "nominal_bound minus tolerance therefore bounds true clearance throughout the disk. "
      "This does not imply the independently recomputed per-cell conservative estimator "
      "stays above that bound.",
      "Radial and optical minima over the position disk are norm(v) minus tolerance and "
      "dot(v,u) minus tolerance. The generator checks yaw endpoints and any interior cosine minimum.",
      "Camera displacement from nominal base is at most offset plus tolerance; "
      "the target-bearing deviation is at most asin((offset+tolerance)/base_target_distance). "
      "Add the nominal bearing error and yaw-error bound for a conservative FOV bound.",
      "Every possible camera origin is inside a disk of radius position_tolerance plus "
      "2*offset*sin(yaw_tolerance/2). A circumscribed 128-gon encloses that disk. "
      "Separating-axis tests check its convex hull with the target against every relevant "
      "occupied/unknown closed cell rectangle and the map boundary.",
      "These numerical certificates concern 2D raster point visibility under declared assumptions. "
      "They do not prove physical execution, calibration accuracy, whole-body visibility or recognition."});
}

std::vector<Point> read_targets(const std::string & path, std::size_t expected)
{
  std::ifstream in(path);
  if (!in) {throw std::runtime_error("cannot read target fixture " + path);}
  std::string line;
  std::getline(in, line);
  std::vector<Point> targets;
  while (std::getline(in, line)) {
    if (line.empty()) {continue;}
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    Point p{};
    if (!(row >> p.x >> p.y) || !std::isfinite(p.x) || !std::isfinite(p.y)) {
      throw std::runtime_error("invalid target fixture row");
    }
    targets.push_back(p);
  }
  if (targets.size() != expected) {throw std::runtime_error("unexpected target fixture count");}
  return targets;
}

Document probe_document(const ProbeResult & result)
{
  return {{"passed", result.passed}, {"total", result.total},
    {"per_target_failures", result.failures}, {"minimum_camera_range_m", result.min_range},
    {"minimum_optical_depth_m", result.min_optical},
    {"minimum_exact_base_clearance_m", result.min_exact_clearance},
    {"minimum_local_conservative_estimator_m", result.min_conservative_estimator}};
}

bool certificate_passes(
  const Document & bounds, const Document & clearance, const Document & los,
  const ProbeResult & finite, const ProbeResult & dense)
{
  if (finite.passed != finite.total || dense.passed != dense.total ||
    clearance.at("nominal_conservative_lower_bound_m").get<double>() < sc::kPlanningClearanceM ||
    clearance.at("whole_disk_true_clearance_lower_bound_from_exact_m").get<double>() <
    sc::kPlanningClearanceM) {return false;}
  for (const auto & target : bounds) {
    if (target.at("minimum_radial_range_m").get<double>() < sc::kMinimumUsableRangeM ||
      target.at("maximum_radial_range_upper_bound_m").get<double>() > sc::kUsableRangeM ||
      target.at("minimum_optical_depth_m").get<double>() < sc::kMinimumUsableOpticalDepthM ||
      target.at("fov_maximum_absolute_angle_bound_rad").get<double>() > sc::kHorizontalFovRad / 2)
    {
      return false;
    }
  }
  for (const auto & count : los.at("blocked_rectangle_intersections")) {
    if (count.get<std::size_t>() != 0) {return false;}
  }
  for (const auto & boundary : los.at("map_boundary_intersections")) {
    if (boundary.get<bool>()) {return false;}
  }
  return true;
}
}  // namespace coverage_proof
}  // namespace

#endif  // CSE180_COVERAGE_PROOF_COMMON_CPP_
