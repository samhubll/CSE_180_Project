// Source-time perception and an optional, supervised autonomous warehouse mission.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <atomic>
#include <csignal>
#include <deque>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <set>
#include <thread>

#include "search/mission_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "search/perception.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace perception = search_perception;

class Search : public rclcpp::Node
{
public:
  Search()
  : Node("search"), depth_history_(160, 8000000000LL), tracks_(0.6, 2)
  {
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("Run search with --ros-args -p use_sim_time:=true");
    }
    const auto depth_topic = declare_parameter<std::string>(
      "depth_topic", "/rgbd_camera/depth_image");
    const auto camera_topic = declare_parameter<std::string>(
      "camera_info_topic", "/rgbd_camera/camera_info");
    const auto detections_topic = declare_parameter<std::string>(
      "detections_topic", "/people/detections");
    // These defaults describe the verified single Gazebo RGB-D sensor. Recheck
    // registration before remapping topics; dimensions alone are insufficient.
    optical_frame_ = declare_parameter<std::string>(
      "optical_frame", "oakd_rgb_camera_optical_frame");
    match_tolerance_ = declare_parameter<double>("depth_tolerance_sec", 0.02);
    max_age_ = declare_parameter<double>("max_detection_age_sec", 5.0);
    min_confidence_ = declare_parameter<double>("min_confidence", 0.5);
    log_measurements_ = declare_parameter<bool>("log_measurements", false);
    depth_options_.min_depth_m = declare_parameter<double>("min_depth_m", 0.3);
    // The sensor reaches 100 m, but far background can dominate a cropped
    // person's ROI. Keep a margin around the planned 8 m observation range.
    depth_options_.max_depth_m = declare_parameter<double>("max_depth_m", 10.0);
    // The map's warehouse floor is z=0. Reject background samples above a
    // plausible standing person's body, with a small margin below the floor.
    min_person_height_m_ = declare_parameter<double>("min_person_height_m", -0.25);
    max_person_height_m_ = declare_parameter<double>("max_person_height_m", 2.5);
    if (optical_frame_.empty() || !std::isfinite(match_tolerance_) ||
      match_tolerance_ < 0 || match_tolerance_ > 0.1 ||
      !std::isfinite(max_age_) || max_age_ <= 0 || max_age_ > 7 ||
      !std::isfinite(min_confidence_) || min_confidence_ < 0 || min_confidence_ > 1 ||
      !std::isfinite(depth_options_.min_depth_m) || depth_options_.min_depth_m <= 0 ||
      !std::isfinite(depth_options_.max_depth_m) ||
      depth_options_.max_depth_m <= depth_options_.min_depth_m ||
      !perception::valid_person_height_bounds(min_person_height_m_, max_person_height_m_))
    {
      throw std::runtime_error("Invalid localization parameters (age must be <=7 s)");
    }
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    // One executor owns all perception callbacks, including /tf. Lookups below
    // never block it: unavailable image-time TF is retried by the timer.
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    depth_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      depth_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr image) {
        const auto current = now().nanoseconds();
        const auto source = perception::stamp_ns(image->header.stamp);
        const double age = (current - source) * 1e-9;
        if (image->header.frame_id == optical_frame_ &&
        current > 0 && source > 0 && age >= -0.1 && age <= 8.0 &&
        perception::valid_depth_layout(*image))
        {
          depth_history_.push(image);
          health_.depth_ns = source;
        } else {
          reject("depth_header_or_age");
        }
      });
    camera_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) {
        const auto source = perception::stamp_ns(info->header.stamp);
        const auto current = now().nanoseconds();
        const double age = (current - source) * 1e-9;
        sensor_msgs::msg::Image geometry;
        geometry.width = info->width;
        geometry.height = info->height;
        geometry.header = info->header;
        if (info->header.frame_id != optical_frame_ || current <= 0 || source <= 0 ||
        source < newest_camera_source_ || age < -0.1 || age > 8.0 ||
        !perception::valid_calibration(*info, geometry))
        {
          reject("invalid_stale_or_reordered_camera_info");
          return;
        }
        if (camera_ && (info->width != camera_->width || info->height != camera_->height ||
        info->k != camera_->k || info->d != camera_->d || info->r != camera_->r ||
        info->p != camera_->p || info->distortion_model != camera_->distortion_model ||
        info->binning_x != camera_->binning_x || info->binning_y != camera_->binning_y ||
        info->roi != camera_->roi))
        {
          reset("camera calibration changed");
          calibration_epoch_ = source;
        }
        if (!camera_) {
          RCLCPP_INFO(get_logger(), "Camera %ux%u %s fx=%.6f fy=%.6f cx=%.3f cy=%.3f",
            info->width, info->height, info->header.frame_id.c_str(),
            info->k[0], info->k[4], info->k[2], info->k[5]);
        }
        camera_ = info;
        newest_camera_source_ = source;
        health_.camera_ns = source;
      });
    rgb_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      "/rgbd_camera/image", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Image & image) {
        const auto source = perception::stamp_ns(image.header.stamp);
        const auto current = now().nanoseconds();
        if (source > 0 && image.header.frame_id == optical_frame_ &&
        current > 0 && current - source >= -100000000LL &&
        current - source <= 5000000000LL &&
        image.encoding == "rgb8" && image.width == 320 && image.height == 240 &&
        image.step >= static_cast<uint64_t>(image.width) * 3 &&
        image.data.size() >= static_cast<uint64_t>(image.step) * image.height)
        {
          health_.rgb_ns = source;
          rgb_sources_.insert(source);
          while (rgb_sources_.size() > 160) {rgb_sources_.erase(rgb_sources_.begin());}
        }
      });
    detections_subscription_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      detections_topic, rclcpp::SensorDataQoS(),
      [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr detections) {
        const auto stamp = perception::stamp_ns(detections->header.stamp);
        if (detections->header.frame_id != optical_frame_ || stamp <= 0 ||
        stamp < calibration_epoch_)
        {
          reject("source_header");
          log_rejection(detections->header, "source_header");
          return;
        }
        const auto current = now().nanoseconds();
        const double age = (current - stamp) * 1e-9;
        if (current <= 0 || age > max_age_ || age < -0.1) {
          reject("stale_future_or_clock_not_ready");
          log_rejection(detections->header, "stale_future_or_clock_not_ready");
          return;
        }
        // Enforce chronological source images. A replay or repeated array must
        // not count as new evidence, even when it contains duplicate boxes.
        if (stamp <= newest_source_) {
          reject("duplicate_or_out_of_order_image");
          log_rejection(detections->header, "duplicate_or_out_of_order_image");
          return;
        }
        newest_source_ = stamp;
        health_.detector_ns = stamp;
        ++images_;
        if (!detections->detections.empty()) {
          if (pending_.size() >= 32) {
            pending_.pop_front();
            reject("pending_overflow");
          }
          pending_.push_back(detections);
        }
        // Scan evidence has its own bounded queue, including empty arrays.
        // An unmatched empty view cannot block baseline person localization.
        if (mission_ && mission_->enabled()) {
          if (view_pending_.size() >= 32) {
            view_pending_.pop_front();
            reject("view_pending_overflow");
          }
          view_pending_.push_back(detections);
        }
      });
    marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/people/markers", rclcpp::QoS(1).reliable().transient_local());
    // Clear retained markers from an earlier search process on startup.
    clear_markers();
    mission_ = std::make_unique<search_mission::Controller>(
      *this, *tf_buffer_, [this]() {return sensor_health();}, [this]() {return people();},
      [this]() {reset("localization epoch invalidated");});
    process_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {process();});
    status_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {status();});
    RCLCPP_INFO(get_logger(),
      "Perception ready; mission_mode selects perception/full/smoke. depth tolerance=%.3fs, max age=%.1fs; "
      "depth history <=160 frames/8s; usable depth=%.1f..%.1fm; "
      "map person height=%.2f..%.2fm (floor z=0); "
      "merge=0.6m, confirm=2 distinct images",
      match_tolerance_, max_age_, depth_options_.min_depth_m, depth_options_.max_depth_m,
      min_person_height_m_, max_person_height_m_);
  }

  bool finished() const {return mission_ && mission_->finished();}
  ~Search() override {mission_.reset();}
  int result() const {return mission_ ? mission_->exit_code() : 0;}
  void cancel() {if (mission_) {mission_->cancel("SIGINT_or_SIGTERM");}}

private:
  search_mission::SensorHealth sensor_health() const
  {
    auto health = health_;
    const auto depth = depth_history_.match(health.depth_ns, 0, optical_frame_);
    health.camera_depth_contract = camera_ && depth &&
      perception::valid_depth_layout(*depth) && perception::valid_calibration(*camera_, *depth);
    return health;
  }

  nlohmann::json people() const
  {
    nlohmann::json output = nlohmann::json::array();
    for (const auto & track : tracks_.tracks()) {
      if (track.confirmed) {
        output.push_back({{"id", track.id}, {"x", track.position.x},
            {"y", track.position.y}, {"z", track.position.z},
            {"observations", track.observations}, {"last_source_ns", track.last_source_ns}});
      }
    }
    return output;
  }
  void log_rejection(const std_msgs::msg::Header & header, const std::string & reason)
  {
    if (log_measurements_) {
      RCLCPP_INFO(get_logger(), "Localization rejection source=%d.%09u reason=%s",
        header.stamp.sec, header.stamp.nanosec, reason.c_str());
    }
  }

  void reject(const std::string & reason)
  {
    ++rejections_[reason];
  }

  void clear_markers()
  {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = "map";
    clear.header.stamp = now();
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    marker_publisher_->publish(markers);
  }

  void reset(const char * reason)
  {
    if (mission_) {mission_->epoch_invalidated(reason);}
    RCLCPP_WARN(get_logger(), "Perception reset archive: %s", people().dump().c_str());
    RCLCPP_WARN(get_logger(), "Clearing perception: %s", reason);
    depth_history_.clear();
    pending_.clear();
    view_pending_.clear();
    tracks_.clear();
    camera_.reset();
    newest_source_ = 0;
    newest_camera_source_ = 0;
    calibration_epoch_ = 0;
    rgb_sources_.clear();
    clear_markers();
  }

  void process()
  {
    if (mission_ && !mission_->epoch_consistent()) {
      if (camera_ || !tracks_.tracks().empty()) {reset("incompatible localization epoch");}
      return;
    }
    const auto current = now().nanoseconds();
    if (last_now_ > current) {
      reset("simulation clock moved backwards");
    }
    last_now_ = current;
    process_views(current);
    for (auto it = pending_.begin(); it != pending_.end(); ) {
      const auto & detections = **it;
      const auto source = perception::stamp_ns(detections.header.stamp);
      if (mission_ && mission_->enabled() &&
        (mission_->observation_start_ns() <= 0 || source < mission_->observation_start_ns()))
      {
        // Mission tracks begin only after legitimate readiness/home recording.
        // Delayed startup images cannot blend a prior localization epoch into
        // the result. Perception-only behavior remains independent of a mission.
        reject("before_mission_observation_epoch");
        log_rejection(detections.header, "before_mission_observation_epoch");
        it = pending_.erase(it);
        continue;
      }
      if (mission_ && mission_->enabled() && !mission_->accepts_observation(source)) {
        // Check before depth/TF waits so uncertain delayed frames cannot
        // survive recovery and enter the preserved pre-loss tracks.
        reject("outside_localization_observation_fence");
        log_rejection(detections.header, "outside_localization_observation_fence");
        it = pending_.erase(it);
        continue;
      }
      const double age = (current - source) * 1e-9;
      if (age > max_age_ || age < -0.1) {
        reject(age > max_age_ ? "stale_image" : "future_image");
        std::string waiting_for = "stale_image";
        if (!camera_) {
          waiting_for = "missing_calibration";
        } else if (!depth_history_.match(
            source, static_cast<int64_t>(match_tolerance_ * 1e9), optical_frame_))
        {
          waiting_for = "unmatched_depth";
        } else if (!tf_buffer_->canTransform(
            "map", optical_frame_, rclcpp::Time(detections.header.stamp)))
        {
          waiting_for = "unavailable_image_time_tf";
        }
        log_rejection(detections.header, age < -0.1 ? "future_image" : waiting_for);
        it = pending_.erase(it);
        continue;
      }
      if (!camera_) {
        break;
      }
      auto depth = depth_history_.match(
        source, static_cast<int64_t>(match_tolerance_ * 1e9), optical_frame_);
      if (!depth) {
        // Depth and detector callbacks can arrive in either order. Retry until
        // max_detection_age_sec, without substituting a newer depth frame.
        break;
      }
      geometry_msgs::msg::TransformStamped transform;
      try {
        transform = tf_buffer_->lookupTransform(
          "map", optical_frame_, rclcpp::Time(detections.header.stamp));
      } catch (const tf2::TransformException &) {
        break;
      }
      if (mission_ && mission_->frozen()) {
        it = pending_.erase(it);
        continue;
      }
      for (const auto & detection : detections.detections) {
        if (detection.header != detections.header) {
          reject("box_header");
          log_rejection(detections.header, "box_header");
          continue;
        }
        const bool person = std::any_of(
          detection.results.begin(), detection.results.end(), [this](const auto & result) {
            return result.hypothesis.class_id == "person" &&
                   std::isfinite(result.hypothesis.score) &&
                   result.hypothesis.score >= min_confidence_ && result.hypothesis.score <= 1;
          });
        if (!person) {
          reject("class_or_confidence");
          log_rejection(detections.header, "class_or_confidence");
          continue;
        }
        std::string reason;
        auto estimate = perception::sample_depth(*depth, detection.bbox, depth_options_, &reason);
        if (!estimate) {
          reject("depth_" + reason);
          log_rejection(detections.header, "depth_" + reason);
          continue;
        }
        auto point = perception::project(*estimate, *camera_, *depth, &reason);
        if (!point) {
          reject("projection_" + reason);
          log_rejection(detections.header, "projection_" + reason);
          continue;
        }
        geometry_msgs::msg::PointStamped optical_point;
        optical_point.header = detections.header;
        optical_point.point = *point;
        geometry_msgs::msg::PointStamped map_point;
        tf2::doTransform(optical_point, map_point, transform);
        if (!perception::plausible_person_height(
            map_point.point, min_person_height_m_, max_person_height_m_))
        {
          reject("implausible_person_height");
          log_rejection(detections.header, "implausible_person_height");
          continue;
        }
        auto track = tracks_.observe(map_point.point, source);
        if (!track) {
          reject("duplicate_box_or_invalid_track");
          log_rejection(detections.header, "duplicate_box_or_invalid_track");
          continue;
        }
        ++observations_;
        markers_dirty_ = true;
        RCLCPP_INFO(get_logger(),
          "Observation source=%d.%09u depth_dt_ms=%.3f age=%.3fs support=%zu/%zu "
          "map=(%.3f,%.3f,%.3f) id=%d images=%zu confirmed=%s",
          detections.header.stamp.sec, detections.header.stamp.nanosec,
          (perception::stamp_ns(depth->header.stamp) - source) * 1e-6, age,
          estimate->valid_pixels, estimate->total_pixels,
          map_point.point.x, map_point.point.y, map_point.point.z,
          static_cast<int>(track->id), static_cast<size_t>(track->observations),
          track->confirmed ? "yes" : "no");
      }
      it = pending_.erase(it);
    }
    if (markers_dirty_) {
      publish_markers();
      markers_dirty_ = false;
    }
  }

  void process_views(int64_t current)
  {
    for (auto it = view_pending_.begin(); it != view_pending_.end(); ) {
      const auto & detections = **it;
      const auto source = perception::stamp_ns(detections.header.stamp);
      if (mission_ && !mission_->accepts_observation(source)) {
        reject("view_outside_localization_observation_fence");
        log_rejection(detections.header, "view_outside_localization_observation_fence");
        it = view_pending_.erase(it);
        continue;
      }
      const double age = (current - source) * 1e-9;
      if (age > max_age_ || age < -0.1) {
        reject("view_stale_or_future");
        log_rejection(detections.header, "view_stale_or_future");
        it = view_pending_.erase(it);
        continue;
      }
      if (!camera_) {break;}
      const auto depth = depth_history_.match(
        source, static_cast<int64_t>(match_tolerance_ * 1e9), optical_frame_);
      if (!depth || !rgb_sources_.count(source) || !tf_buffer_->canTransform(
          "map", optical_frame_, rclcpp::Time(detections.header.stamp)))
      {
        break;
      }
      const bool headers_valid = std::all_of(
        detections.detections.begin(), detections.detections.end(),
        [&detections](const auto & detection) {return detection.header == detections.header;});
      if (!headers_valid || !perception::valid_depth_layout(*depth) ||
        !perception::valid_calibration(*camera_, *depth))
      {
        reject("view_invalid_header_calibration_or_depth_layout");
        log_rejection(detections.header, "view_invalid_header_calibration_or_depth_layout");
      } else if (mission_) {
        mission_->processed_image(source);
      }
      it = view_pending_.erase(it);
    }
  }

  void publish_markers()
  {
    visualization_msgs::msg::MarkerArray markers;
    // Every retained message is a complete snapshot, including deletions. A
    // reconnecting RViz can recover even if it missed a reset publication.
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = "map";
    clear.header.stamp = now();
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    for (const auto & track : tracks_.tracks()) {
      if (!track.confirmed) {
        continue;
      }
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "map";
      marker.header.stamp = now();
      marker.ns = "confirmed_people";
      marker.id = static_cast<int>(track.id);
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.position = track.position;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = marker.scale.y = marker.scale.z = 0.35;
      marker.color.r = 0.15f;
      marker.color.g = 0.9f;
      marker.color.b = 0.3f;
      marker.color.a = 1.0f;
      marker.text = "person " + std::to_string(track.id) + " (" +
        std::to_string(track.observations) + " images)";
      markers.markers.push_back(marker);
    }
    marker_publisher_->publish(markers);
  }

  void status()
  {
    publish_markers();
    const auto confirmed = std::count_if(
      tracks_.tracks().begin(), tracks_.tracks().end(), [](const auto & t) {return t.confirmed;});
    RCLCPP_INFO(get_logger(),
      "Perception: images=%zu observations=%zu confirmed=%zu pending=%zu depth_buffer=%zu",
      images_, observations_, static_cast<size_t>(confirmed), pending_.size(),
      depth_history_.size());
    for (const auto & entry : rejections_) {
      RCLCPP_INFO(get_logger(), "Rejected %s: %zu", entry.first.c_str(), entry.second);
    }
    if (!pending_.empty()) {
      RCLCPP_INFO(get_logger(), "Waiting for calibration, matching depth or source-time map TF");
    }
  }

  std::string optical_frame_;
  double match_tolerance_, max_age_, min_confidence_;
  double min_person_height_m_, max_person_height_m_;
  int64_t newest_source_{0}, newest_camera_source_{0}, calibration_epoch_{0}, last_now_{0};
  size_t images_{0}, observations_{0};
  bool markers_dirty_{false};
  bool log_measurements_{false};
  search_mission::SensorHealth health_;
  std::set<int64_t> rgb_sources_;
  std::unique_ptr<search_mission::Controller> mission_;
  perception::DepthOptions depth_options_;
  perception::DepthHistory depth_history_;
  perception::TrackStore tracks_;
  std::map<std::string, size_t> rejections_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_;
  std::deque<vision_msgs::msg::Detection2DArray::ConstSharedPtr> pending_;
  std::deque<vision_msgs::msg::Detection2DArray::ConstSharedPtr> view_pending_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_subscription_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_subscription_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::TimerBase::SharedPtr process_timer_, status_timer_;
};

namespace
{
volatile std::sig_atomic_t interrupted = 0;
void interrupt_handler(int) {interrupted = 1;}
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, interrupt_handler);
  std::signal(SIGTERM, interrupt_handler);
  int result = 0;
  std::shared_ptr<Search> node;
  rclcpp::executors::SingleThreadedExecutor executor;
  bool attached = false;
  try {
    node = std::make_shared<Search>();
    executor.add_node(node);
    attached = true;
    bool cancelled = false;
    while (rclcpp::ok()) {
      executor.spin_some();
      if (interrupted && !cancelled) {node->cancel(); cancelled = true;}
      if (node->finished()) {result = node->result(); break;}
      if (cancelled && node->get_parameter("mission_mode").as_string() == "perception") {break;}
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("search"), "%s", error.what());
    result = 1;
    if (node) {
      // Even an evidence I/O exception must not bypass Nav2 cancellation.
      // Keep servicing ROS for a fixed wall window; persistent write failures
      // remain failures and never create an acceptance result.
      try {
        node->cancel();
      } catch (const std::exception &) {
      }
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        try {
          executor.spin_some();
        } catch (const std::exception &) {
        }
        if (node->finished()) {break;}
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
  }
  if (attached) {executor.remove_node(node);}
  node.reset();
  rclcpp::shutdown();
  return result;
}
