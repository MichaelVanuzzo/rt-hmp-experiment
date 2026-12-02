// ROS dependencies
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// Custom external packages dependencies
#include "skeletons/utils.h"

// Internal dependencies
#include "rt_hmp_experiment/Controller.h"

#define BASH_MSG_RESET "\033[0m"
#define BASH_MSG_GREEN "\033[32m"

ral::Controller::Controller() : Node("rt_hmp_experiment")
{
  start();
}

ral::Controller::~Controller()
{
  stop();
}

void ral::Controller::start()
{
  configure();

  RCLCPP_INFO_STREAM(get_logger(), BASH_MSG_GREEN << "Running" << BASH_MSG_RESET);
}

void ral::Controller::stop() const
{
  RCLCPP_INFO_STREAM(get_logger(), BASH_MSG_GREEN << "Stopped" << BASH_MSG_RESET);

  rclcpp::shutdown();
}

void ral::Controller::configure()
{
  getParams();
  setupRos();
  parseBoxesConfig();
  setupBuffer();
}

void ral::Controller::getParams()
{
  getParam("input_topic", params_.input_topic);
  getParam("output_topic", params_.output_topic);
  getParam("trigger_topic", params_.trigger_topic, std::string{ "/trigger_task" });
  getParam("marker_id", params_.marker_ids);

  getParam("buffer_max_dt", params_.buffer_max_dt);
  getParam("buffer_min_elements", params_.buffer_min_elements);
  getParam("max_std", params_.max_std);

  getParam("boxes_frame_id", params_.boxes_frame_id);
  getParam("boxes", params_.boxes);

  getParam("reset_trigger_time", params_.reset_trigger_time);
}

void ral::Controller::parseBoxesConfig()
{
  for (const auto& box : params_.boxes)
  {
    Box b{};
    double x{}, y{}, z{};

    getParam(box + ".id", b.id);

    getParam(box + ".bottom_left_corner.x", x);
    getParam(box + ".bottom_left_corner.y", y);
    getParam(box + ".bottom_left_corner.z", z);
    b.bottom_left_corner = { x, y, z };

    getParam(box + ".top_right_corner.x", x);
    getParam(box + ".top_right_corner.y", y);
    getParam(box + ".top_right_corner.z", z);
    b.top_right_corner = { x, y, z };

    getParam(box + ".frame_id", b.frame_id, std::string{});
    if (!b.frame_id.empty())
    {
      RCLCPP_INFO_STREAM(get_logger(), "Box " << box << " frame_id: " << b.frame_id);

      if (!tf_buffer_->canTransform(params_.boxes_frame_id, b.frame_id, tf2::TimePointZero))
      {
        RCLCPP_WARN_STREAM(get_logger(), "Transform not available from " << b.frame_id << " to "
                                                                         << params_.boxes_frame_id << " for box " << box
                                                                         << ". Retrying...");
        int retries = 1000;
        while (rclcpp::ok() && retries-- > 0 &&
               !tf_buffer_->canTransform(params_.boxes_frame_id, b.frame_id, tf2::TimePointZero))
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        if (!tf_buffer_->canTransform(params_.boxes_frame_id, b.frame_id, tf2::TimePointZero))
        {
          RCLCPP_ERROR_STREAM(get_logger(), "Cannot transform from " << b.frame_id << " to " << params_.boxes_frame_id
                                                                     << " for box " << box << " after retries.");
          throw std::runtime_error("Failed to transform box frame");
        }
      }

      geometry_msgs::msg::PoseStamped ps{};
      ps.header.frame_id = b.frame_id;
      ps.pose.position.x = b.bottom_left_corner.x();
      ps.pose.position.y = b.bottom_left_corner.y();
      ps.pose.position.z = b.bottom_left_corner.z();
      ps.pose.orientation.w = 1.0;

      auto transformed_pose = tf_buffer_->transform(ps, params_.boxes_frame_id).pose;
      b.bottom_left_corner =
          tf2::Vector3(transformed_pose.position.x, transformed_pose.position.y, transformed_pose.position.z);

      ps.pose.position.x = b.top_right_corner.x();
      ps.pose.position.y = b.top_right_corner.y();
      ps.pose.position.z = b.top_right_corner.z();
      transformed_pose = tf_buffer_->transform(ps, params_.boxes_frame_id).pose;
      b.top_right_corner =
          tf2::Vector3(transformed_pose.position.x, transformed_pose.position.y, transformed_pose.position.z);

      b.frame_id = params_.boxes_frame_id;
      RCLCPP_INFO_STREAM(get_logger(), "Box " << box << " transformed to frame: " << params_.boxes_frame_id);
    }
    else
    {
      RCLCPP_WARN_STREAM(get_logger(), "Box " << box << " has no frame_id, using default: " << params_.boxes_frame_id);
      b.frame_id = params_.boxes_frame_id;
    }

    boxes_.push_back(b);
    reach_boxes_called_[b.id] = std::make_pair(false, rclcpp::Time(0, 0, RCL_ROS_TIME));
  }
}

void ral::Controller::setupBuffer()
{
  for (const auto& m : params_.marker_ids)
  {
    markers_buffer_[m] = std::make_shared<Buffer>(params_.buffer_max_dt,
                                                  static_cast<unsigned int>(params_.buffer_min_elements), get_clock());
  }
}

void ral::Controller::setupRos()
{
  commands_pub_ = create_publisher<std_msgs::msg::String>(params_.trigger_topic, 10);

  sub_ = create_subscription<hiros_skeleton_msgs::msg::StampedSkeleton>(
      params_.input_topic, 10, std::bind(&Controller::callback, this, std::placeholders::_1));
  RCLCPP_INFO_STREAM(get_logger(), "Subscribed to topic: " << params_.input_topic);
  pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(params_.output_topic, 10);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  timer_ = create_wall_timer(std::chrono::milliseconds(1000), std::bind(&Controller::update_boxes, this));
}

void ral::Controller::update_boxes()
{
  publishBoxes();
}

void ral::Controller::toBoxesReferenceFrame(hiros::skeletons::types::Skeleton& s) const
{
  for (auto& m : s.markers)
  {
    toBoxesReferenceFrame(m.center, s.frame);
  }

  for (auto& l : s.links)
  {
    toBoxesReferenceFrame(l.center, s.frame);
  }

  s.frame = params_.boxes_frame_id;
}

bool ral::Controller::toBoxesReferenceFrame(hiros::skeletons::types::KinematicState& ks, const std::string& frame) const
{
  if (!tf_buffer_->canTransform(params_.boxes_frame_id, frame, tf2::TimePointZero))
  {
    return false;
  }

  geometry_msgs::msg::PoseStamped ps{};
  ps.header.frame_id = frame;
  ps.pose = hiros::skeletons::utils::toMsg(ks.pose);

  ks.pose = hiros::skeletons::utils::toStruct(tf_buffer_->transform(ps, params_.boxes_frame_id).pose);
  return true;
}

void ral::Controller::publishBoxes(const std::vector<tf2::Vector3>& positions,
                                   const std::vector<long int>& marker_ids) const
{
  visualization_msgs::msg::MarkerArray ma{};
  for (const auto& box : boxes_)
  {
    bool contains{ false };
    for (const auto& pos : positions)
    {
      if (std::isnan(pos.x()) || std::isnan(pos.y()) || std::isnan(pos.z()))
      {
        continue;
      }
      contains = box.contains(pos) || contains;
    }

    bool is_trigger{ box.id >= 100 };  // IDs >= 100 are trigger boxes
    if (box.id < 0)
    {
      box.addToMarkerArray(ma, false);
    }
    else
    {
      box.addToMarkerArray(ma, contains, is_trigger, reach_boxes_called_.at(box.id).first);
    }
  }

  if (!ma.markers.empty() && !positions.empty())
  {
    addMarkers(ma, positions, marker_ids);
  }

  pub_->publish(ma);
}

void ral::Controller::addMarkers(visualization_msgs::msg::MarkerArray& msg, const std::vector<tf2::Vector3>& position,
                                 const std::vector<long int>& id) const
{
  visualization_msgs::msg::Marker marker_template{};
  marker_template.header.frame_id = params_.boxes_frame_id;
  marker_template.header.stamp = now();
  marker_template.ns = "keypoints";
  marker_template.type = visualization_msgs::msg::Marker::SPHERE;
  marker_template.action = visualization_msgs::msg::Marker::ADD;
  marker_template.pose.orientation.w = 1.0;
  marker_template.scale.x = 0.1;
  marker_template.scale.y = 0.1;
  marker_template.scale.z = 0.1;
  marker_template.color.a = 1.0;
  marker_template.color.r = 1.0;
  marker_template.color.g = 0.0;
  marker_template.color.b = 0.0;

  for (size_t i = 0; i < position.size(); ++i)
  {
    if (std::isnan(position[i].x()) || std::isnan(position[i].y()) || std::isnan(position[i].z()))
    {
      continue;
    }

    visualization_msgs::msg::Marker marker = marker_template;
    marker.id = id[i];
    marker.pose.position.x = position[i].x();
    marker.pose.position.y = position[i].y();
    marker.pose.position.z = position[i].z();
    msg.markers.push_back(marker);
  }
}

void ral::Controller::callReachBoxSrv(const uint8_t& id)
{
  std_msgs::msg::String cmd_msg;
  switch (id)
  {
    case 100:
      first_trigger_ = true;
      cmd_msg.data = "first";
      break;
    case 101:
      if (!first_trigger_)
      {
        return;
      }
      else
      {
        cmd_msg.data = "bar";
        first_trigger_ = false;
      }
      break;
    case 102:
      cmd_msg.data = "screwdriver";
      break;
    default:
      cmd_msg.data = "tape";
      break;
  }

  reach_boxes_called_[id] = std::make_pair(true, now());
  commands_pub_->publish(cmd_msg);
}

void ral::Controller::callServices(const tf2::Vector3& position, const double& std)
{
  if (std::isnan(std) || std >= params_.max_std)
  {
    RCLCPP_WARN_STREAM(get_logger(), "Standard deviation higher than threshold (" << params_.max_std
                                                                                  << "), current std: " << std
                                                                                  << ", skipping service calls.");
    return;
  }

  for (const auto& box : boxes_)
  {
    if (box.id < 100)
    {
      continue;
    }

    if (reach_boxes_called_[box.id].first &&
        (now() - reach_boxes_called_[box.id].second).seconds() > params_.reset_trigger_time)
    {
      reach_boxes_called_[box.id].first = false;  // Reset trigger flag after reset_trigger_time
    }

    auto contains{ box.contains(position) };

    if (contains && !reach_boxes_called_[box.id].first)
    {
      callReachBoxSrv(static_cast<uint8_t>(box.id));
    }
  }
}

void ral::Controller::callback(const hiros_skeleton_msgs::msg::StampedSkeleton& msg)
{
  std::vector<tf2::Vector3> avg_markers{};

  if (!rclcpp::ok())
  {
    stop();
    exit(EXIT_FAILURE);
  }

  if (msg.markers.empty() || msg.links.empty())
  {
    RCLCPP_WARN_STREAM(get_logger(), "Received empty skeleton, skipping.");
    return publishBoxes();
  }

  hiros::skeletons::types::Skeleton skeleton = hiros::skeletons::utils::toStruct(msg);
  toBoxesReferenceFrame(skeleton);

  for (auto& m : params_.marker_ids)
  {
    if (!skeleton.hasMarker(m))
    {
      RCLCPP_WARN_STREAM(get_logger(), "Marker with ID " << m << " not found in skeleton, skipping.");
      return publishBoxes();
    }

    timer_->reset();

    const auto& marker{ skeleton.getMarker(m).center.pose.position };
    markers_buffer_[m]->push_back(std::make_pair(skeleton.time, marker));
    auto avg_marker{ markers_buffer_[m]->get_avg() };
    auto std{ markers_buffer_[m]->get_std() };

    callServices(avg_marker, std);
    if (!std::isnan(std) && std < params_.max_std)
    {
      avg_markers.push_back(avg_marker);
    }
    else
    {
      avg_markers.emplace_back(std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::quiet_NaN());
    }
  }

  publishBoxes(avg_markers, params_.marker_ids);
}
