#ifndef SOCIAL_BT_NODES__BT_NODES__PERCEPTION__IS_TARGET_STATIC_HPP_
#define SOCIAL_BT_NODES__BT_NODES__PERCEPTION__IS_TARGET_STATIC_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace social_bt_nodes
{

class IsTargetStatic : public BT::ConditionNode
{
public:
  IsTargetStatic(const std::string & name, const BT::NodeConfig & conf);

  BT::NodeStatus tick() override;

  static constexpr const char * node_description =
    "Checks whether a target frame has remained static for at least min_static_time_sec. "
    "Returns SUCCESS when static duration requirement is met and FAILURE otherwise.";

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("target_frame", "target", "Target TF frame to evaluate"),
      BT::InputPort<std::string>("base_frame", "odom",
        "Fixed TF frame in which the displacement is measured (odom or map)"),
      BT::InputPort<double>("min_static_time_sec", 5.0,
        "Required stillness duration in seconds (below the 30 s of TF history)"),
      BT::InputPort<double>("position_epsilon", 0.25, "Maximum displacement in metres consiodered static"),
      BT::InputPort<double>("timeout", 0.5, "Maximum TF wait/staleness threshold in seconds")
    };
  }

  // TF history kept by the node (s); min_static_time_sec must be below it
  static constexpr double kHistorySec = 30.0;

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__PERCEPTION__IS_TARGET_STATIC_HPP_
