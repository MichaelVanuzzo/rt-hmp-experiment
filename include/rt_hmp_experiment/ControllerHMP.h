#ifndef rt_hmp_experiment_ControllerHMP_h
#define rt_hmp_experiment_ControllerHMP_h

// ROS dependencies
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// Custom external packages dependencies
#include "hiros_skeleton_msgs/msg/skeleton_group.hpp"
#include "skeletons/types.h"

// Internal dependencies
#include "rt_hmp_experiment/Box.h"
#include "rt_hmp_experiment/Buffer.h"

namespace ral
{

class ControllerHMP : public rclcpp::Node
{
public:
  ControllerHMP();
  ~ControllerHMP();

private:
  struct Parameters
  {
    std::string input_topic{};
    std::string output_topic{};
    std::vector<long int> marker_ids{};

    double buffer_max_dt{};
    int buffer_min_elements{};
    double max_std{};

    std::string boxes_frame_id{};
    std::vector<std::string> boxes{};

    int reset_trigger_time{};  // Seconds

    bool overwrite_time{};
  };

  template <typename T>
  bool getParam(const std::string& name, T& parameter)
  {
    declare_parameter<T>(name);
    return get_parameter(name, parameter);
  }

  template <typename T>
  bool getParam(const std::string& name, T& parameter, const T& default_value)
  {
    declare_parameter<T>(name, default_value);
    return get_parameter(name, parameter);
  }

  void start();
  void stop() const;
  void configure();

  void getParams();
  void parseBoxesConfig();
  void setupBuffer();
  void setupRos();

  void toBoxesReferenceFrame(hiros::skeletons::types::SkeletonGroup& sg) const;
  void toBoxesReferenceFrame(hiros::skeletons::types::Skeleton& s) const;
  bool toBoxesReferenceFrame(hiros::skeletons::types::KinematicState& ks, const std::string& frame) const;

  void publishBoxes(const std::vector<tf2::Vector3>& positions = { tf2::Vector3(
                        std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                        std::numeric_limits<double>::quiet_NaN()) },
                    const std::vector<long int>& marker_ids = {}) const;

  void addMarkers(visualization_msgs::msg::MarkerArray& msg, const std::vector<tf2::Vector3>& positions,
                  std::vector<long int> marker_ids) const;

  void callReachBoxSrv(const uint8_t& id);
  // void callReachHandSrv(const tf2::Vector3& position);
  void callServices(const tf2::Vector3& position, const double& std);

  void callback(const hiros_skeleton_msgs::msg::SkeletonGroup& msg);

  void update_boxes();

  // rclcpp::Client<rt_hmp_experiment::srv::ReachBox>::SharedPtr reach_box_client_{};
  // rclcpp::Client<rt_hmp_experiment::srv::ReachHand>::SharedPtr reach_hand_client_{};

  rclcpp::Subscription<hiros_skeleton_msgs::msg::SkeletonGroup>::SharedPtr sub_{};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_{};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_{};
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr commands_pub_{};
  rclcpp::TimerBase::SharedPtr timer_{};

  Parameters params_{};
  std::map<rclcpp::Time, std::map<int, std::shared_ptr<Buffer>>> markers_buffers_map_{};
  std::vector<Box> boxes_{};
  std::map<int, std::pair<bool, rclcpp::Time>> reach_boxes_called_{};

  bool first_trigger_{ false };
};
;

}  // namespace ral

#endif
