#ifndef SOCIAL_BT_NODES__BT_NODES__PERCEPTION__IS_CLOSER_THAN_HPP_
#define SOCIAL_BT_NODES__BT_NODES__PERCEPTION__IS_CLOSER_THAN_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace social_bt_nodes
{

class IsCloserThan : public BT::ConditionNode
{
public:
  IsCloserThan(const std::string & name, const BT::NodeConfig & conf);

  BT::NodeStatus tick() override;

  static constexpr const char * node_description =
    "Checks whether the target is seen AND within distance_threshold metres of the robot: SUCCESS only when the target frame is fresh (seen in the last timeout seconds) and its distance (horizontal unless planar=false) is <= distance_threshold; FAILURE when it is farther, or not seen, or unknown.";

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("target_frame", "Target TF frame to check"),
      BT::InputPort<std::string>("base_frame", "base_link", "Base TF frame for reference"),
      BT::InputPort<double>("distance_threshold", 1.0, "Distance threshold in metres (SUCCESS if seen and the distance is <= this)"),
      BT::InputPort<bool>(
        "planar", true,
        "true: horizontal (x, y) distance in base_frame, as MoveTowards' goal_distance; "
        "false: 3-D distance (height included)"),
      BT::InputPort<double>("timeout", 0.5, "Maximum TF wait/staleness threshold in seconds")
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__PERCEPTION__IS_CLOSER_THAN_HPP_
