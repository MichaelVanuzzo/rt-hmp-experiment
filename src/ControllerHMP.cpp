// ROS dependencies
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// Custom external packages dependencies
#include "skeletons/utils.h"

// Internal dependencies
#include "rt_hmp_experiment/ControllerHMP.h"

#define BASH_MSG_RESET "\033[0m"
#define BASH_MSG_GREEN "\033[32m"

ral::ControllerHMP::ControllerHMP() : Node("rt_hmp_experiment")
{
  start();
}

ral::ControllerHMP::~ControllerHMP()
{
  stop();
}

void ral::ControllerHMP::start()
{
  configure();

  RCLCPP_INFO_STREAM(get_logger(), BASH_MSG_GREEN << "Running" << BASH_MSG_RESET);
}

void ral::ControllerHMP::stop() const
{
  RCLCPP_INFO_STREAM(get_logger(), BASH_MSG_GREEN << "Stopped" << BASH_MSG_RESET);

  rclcpp::shutdown();
}

void ral::ControllerHMP::configure()
{
  getParams();
  setupRos();
  parseBoxesConfig();
  setupBuffer();
}

void ral::ControllerHMP::getParams()
{
  getParam("hmp_processing_framerate", params_.hmp_processing_framerate);
  getParam("predicted_frames", params_.predicted_frames);
  getParam("prediction_horizon", params_.prediction_horizon);
  getParam("max_dt", params_.max_dt);
  getParam("input_topic", params_.input_topic);
  getParam("output_topic", params_.output_topic);
  getParam("marker_id", params_.marker_ids);

  getParam("max_std", params_.max_std);

  getParam("boxes_frame_id", params_.boxes_frame_id);
  getParam("boxes", params_.boxes);

  getParam("reset_trigger_time", params_.reset_trigger_time);
}

void ral::ControllerHMP::parseBoxesConfig()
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

    // Declare frame_id with a default value (empty string)
    getParam(box + ".frame_id", b.frame_id, std::string{});
    if (!b.frame_id.empty())
    {
      RCLCPP_INFO_STREAM(get_logger(), "Box " << box << " frame_id: " << b.frame_id);

      if (!tf_buffer_->canTransform(params_.boxes_frame_id, b.frame_id, tf2::TimePointZero))
      {
        RCLCPP_WARN_STREAM(get_logger(), "Transform not available from " << b.frame_id << " to "
                                                                         << params_.boxes_frame_id << " for box " << box
                                                                         << ". Retrying...");
        int retries = 100;  // Number of retries
        while (retries-- > 0 && !tf_buffer_->canTransform(params_.boxes_frame_id, b.frame_id, tf2::TimePointZero))
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(500));  // Wait for 500ms before retrying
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
      ps.pose.orientation.w = 1.0;  // Default orientation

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

void ral::ControllerHMP::setupBuffer()
{
  for (const auto& m : params_.marker_ids)
  {
    markers_buffer_[m] = std::make_shared<BufferHMP>(params_.predicted_frames, params_.hmp_processing_framerate,
                                                     params_.prediction_horizon, params_.max_dt, get_clock());
  }
}

void ral::ControllerHMP::setupRos()
{
  // TODO: crea interfaccie giuste
  // reach_box_client_ = create_client<rt_hmp_experiment::srv::ReachBox>("reach_box");
  // reach_hand_client_ = create_client<rt_hmp_experiment::srv::ReachHand>("reach_hand");

  commands_pub_ = create_publisher<std_msgs::msg::String>("/trigger_task", 10);

  sub_ = create_subscription<hiros_skeleton_msgs::msg::SkeletonGroup>(
      params_.input_topic, 10, std::bind(&ControllerHMP::callback, this, std::placeholders::_1));
  RCLCPP_INFO_STREAM(get_logger(), "Subscribed to topic: " << params_.input_topic);
  pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(params_.output_topic, 10);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  timer_ = create_wall_timer(std::chrono::milliseconds(1000), std::bind(&ControllerHMP::update_boxes, this));
}

void ral::ControllerHMP::update_boxes()
{
  publishBoxes();
}

void ral::ControllerHMP::toBoxesReferenceFrame(hiros::skeletons::types::SkeletonGroup& sg) const
{
  for (auto& s : sg.skeletons)
  {
    toBoxesReferenceFrame(s);
  }

  sg.frame = params_.boxes_frame_id;
}

void ral::ControllerHMP::toBoxesReferenceFrame(hiros::skeletons::types::Skeleton& s) const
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

bool ral::ControllerHMP::toBoxesReferenceFrame(hiros::skeletons::types::KinematicState& ks,
                                               const std::string& frame) const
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

void ral::ControllerHMP::publishBoxes(const std::vector<tf2::Vector3>& positions,
                                      const std::vector<long int>& marker_ids,
                                      const std::vector<tf2::Vector3>& current_positions) const
{
  visualization_msgs::msg::MarkerArray ma{};
  for (const auto& box : boxes_)
  {
    bool contains{ false };
    for (size_t idx = 0; idx < positions.size(); ++idx)
    {
      const auto& pos = positions[idx];
      const auto& current_pos = current_positions[idx];

      if (std::isnan(pos.x()) || std::isnan(pos.y()) || std::isnan(pos.z()) || std::isnan(current_pos.x()) ||
          std::isnan(current_pos.y()) || std::isnan(current_pos.z()))
      {
        RCLCPP_WARN_STREAM(get_logger(), "Skipping due to NaN positions");
        continue;  // Skip NaN positions
      }

      contains = (box.contains(pos) && box.contains(current_pos)) || contains;
    }

    bool is_trigger{ box.id >= 100 };  // Assuming IDs >= 100 are trigger boxes
    if (box.id < 0)
    {
      box.addToMarkerArray(ma, false);
    }
    else
    {
      box.addToMarkerArray(ma, contains, is_trigger, reach_boxes_called_.at(box.id).first);
    }
  }

  if (!positions.empty())
  {
    addMarkers(ma, positions, marker_ids);
  }

  std::vector<long int> current_ids{};
  for (size_t idx = 0; idx < current_positions.size(); ++idx)
  {
    current_ids.push_back(marker_ids[idx] - 1024);
  }

  if (!current_positions.empty())
  {
    addMarkers(ma, current_positions, current_ids);
  }

  pub_->publish(ma);
}

void ral::ControllerHMP::addMarkers(visualization_msgs::msg::MarkerArray& msg,
                                    const std::vector<tf2::Vector3>& position, std::vector<long int> id) const
{
  visualization_msgs::msg::Marker marker_template{};
  marker_template.header.frame_id = params_.boxes_frame_id;
  marker_template.header.stamp = now();
  marker_template.ns = "keypoints";
  marker_template.type = visualization_msgs::msg::Marker::SPHERE;
  marker_template.action = visualization_msgs::msg::Marker::ADD;
  marker_template.pose.orientation.w = 1.0;
  marker_template.scale.x = 0.1;  // Marker size
  marker_template.scale.y = 0.1;
  marker_template.scale.z = 0.1;
  marker_template.color.a = 1.0;  // Fully opaque
  marker_template.color.r = 1.0;  // Red color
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

    if (id[i] < 0)
    {
      marker.color.r = 0.5;
      marker.scale.x /= 2.0;  // Reduce size for negative IDs
      marker.scale.y /= 2.0;
      marker.scale.z /= 2.0;
    }

    msg.markers.push_back(marker);
  }
}

void ral::ControllerHMP::callReachBoxSrv(const uint8_t& id)
{
  std_msgs::msg::String cmd_msg;
  switch (id)
  {
    case 100:
      first_trigger_ = true;  // Special case for the first trigger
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
        first_trigger_ = false;  // Reset the first trigger flag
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

  // auto current_time = get_clock()->now();
  // double seconds = current_time.seconds();
  // double milliseconds = (current_time.nanoseconds() % 1000000000) / 1000000.0;
  // RCLCPP_INFO_STREAM(get_logger(), "Calling reach box service with command: "
  //                                      << cmd_msg.data << " with prediction_horizon " << params_.prediction_horizon
  //                                      << " and max_dt " << params_.max_dt << " At time: " <<
  //                                      static_cast<int>(seconds)
  //                                      << "s " << std::fixed << std::setprecision(2) << milliseconds << "ms");

  commands_pub_->publish(cmd_msg);
}

// void ral::ControllerHMP::callReachHandSrv(const tf2::Vector3& position)
// {
//   if (reach_hand_called_)
//   {
//     return;
//   }

//   auto request{ std::make_shared<rt_hmp_experiment::srv::ReachHand::Request>() };
//   request->position.header.stamp = now();
//   request->position.header.frame_id = params_.boxes_frame_id;
//   request->position.point = hiros::skeletons::utils::toPointMsg(position);

//   if (!reach_hand_client_->wait_for_service(std::chrono::seconds(1)))
//   {
//     RCLCPP_INFO_STREAM(get_logger(), "Service not available, discarding.");
//   }

//   auto result{ reach_hand_client_->async_send_request(request) };
// }

void ral::ControllerHMP::callServices(const tf2::Vector3& avg_pred_position, const double& std,
                                      const tf2::Vector3& current_pos)
{
  if (std::isnan(std) || !(std < params_.max_std))
  {
    RCLCPP_WARN_STREAM(get_logger(), "Standard deviation higher than threshold (" << params_.max_std
                                                                                  << "), current std: " << std
                                                                                  << ", skipping service calls.");
    return;  // Skip service calls if the standard deviation is too high or NaN
  }

  for (const auto& box : boxes_)
  {
    if (box.id < 100)
    {
      continue;  // Skip boxes with IDs less than 100, assuming they are not relevant for the service calls
    }

    if (reach_boxes_called_[box.id].first &&
        (now() - reach_boxes_called_[box.id].second).seconds() > params_.reset_trigger_time)
    {
      reach_boxes_called_[box.id].first = false;  // Reset the flag if more than 30 seconds have passed
    }

    auto contains{ box.contains(current_pos) && box.contains(avg_pred_position) };

    if (contains && !reach_boxes_called_[box.id].first)
    {
      callReachBoxSrv(static_cast<uint8_t>(box.id));
    }
  }
}

void ral::ControllerHMP::callback(const hiros_skeleton_msgs::msg::SkeletonGroup& msg)
{
  std::vector<tf2::Vector3> avg_markers{};
  std::vector<tf2::Vector3> current_markers{};

  if (!rclcpp::ok())
  {
    stop();
    exit(EXIT_FAILURE);
  }

  if (msg.skeletons.empty())
  {
    RCLCPP_WARN_STREAM(get_logger(), "Received empty SkeletonGroup, skipping processing.");
    return publishBoxes();
  }

  auto skeleton_group = hiros::skeletons::utils::toStruct(msg);
  toBoxesReferenceFrame(skeleton_group);

  bool start_with_current_position{ skeleton_group.skeletons.size() == (params_.predicted_frames + 1) };
  if (!start_with_current_position && skeleton_group.skeletons.size() != params_.predicted_frames)
  {
    RCLCPP_WARN_STREAM(get_logger(), "Received SkeletonGroup with "
                                         << skeleton_group.skeletons.size()
                                         << " skeletons, expected: " << (params_.predicted_frames + 1) << " or "
                                         << params_.predicted_frames << ", skipping processing.");
    return publishBoxes();
  }

  for (auto& m : params_.marker_ids)
  {
    tf2::Vector3 current_pos{};
    std::vector<tf2::Vector3> seq_positions{};
    for (auto skeleton_it = skeleton_group.skeletons.begin(); skeleton_it != skeleton_group.skeletons.end();
         ++skeleton_it)
    {
      auto& skeleton = *skeleton_it;

      // Check if marker exists in all skeletons
      if (!skeleton.hasMarker(m))
      {
        RCLCPP_WARN_STREAM(get_logger(), "Marker with ID " << m << " not found in skeleton, skipping.");
        return publishBoxes();
      }

      if (start_with_current_position && (skeleton_it == skeleton_group.skeletons.begin()))
      {
        current_pos = skeleton.getMarker(m).center.pose.position;
      }
      else
      {
        seq_positions.push_back(skeleton.getMarker(m).center.pose.position);
      }
    }

    timer_->reset();

    markers_buffer_[m]->insertData(skeleton_group.time, seq_positions);
    const auto& avg_pred_position = markers_buffer_[m]->get_avg();
    const auto& std_pred = markers_buffer_[m]->get_std();

    callServices(avg_pred_position, std_pred, current_pos);
    if (!std::isnan(std_pred) && std_pred < params_.max_std && !std::isnan(avg_pred_position.x()) &&
        !std::isnan(avg_pred_position.y()) && !std::isnan(avg_pred_position.z()))
    {
      avg_markers.push_back(avg_pred_position);
    }
    if (!std::isnan(current_pos.x()) && !std::isnan(current_pos.y()) && !std::isnan(current_pos.z()))
    {
      current_markers.push_back(current_pos);
    }
  }

  publishBoxes(avg_markers, params_.marker_ids, current_markers);
}
