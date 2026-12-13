#ifndef SOCIAL_BT_NODES__BT_NODES__PERCEPTION__SET_PERCEPTION_TARGET_HPP_
#define SOCIAL_BT_NODES__BT_NODES__PERCEPTION__SET_PERCEPTION_TARGET_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "perception_system_interfaces/srv/start_detection.hpp"
#include "perception_system_interfaces/srv/start_target_frame.hpp"
#include "perception_system_interfaces/srv/stop_request.hpp"

namespace social_bt_nodes
{

/**
 * @brief BehaviorTree action node to set the perception target class
 *
 * Asks the perception system (perception_system, node /perception_system) to detect a class
 * and to publish a TF frame (default "target") at one tracked detection of that class, which
 * the TF-based perception nodes (IsDetected, IsAligned, GetBearing, MoveTowards...) read.
 *
 * It opens (or updates) two requests of its own on the perception system:
 *   - a detection request (StartDetection, name "social_bt_target") for the class, publishing
 *     2D and 3D detections;
 *   - a target frame request (StartTargetFrame, name "social_bt_target_frame", MODE_GROUP with
 *     n_detections = 1): the frame at the first tracked detection of the class, replaced by
 *     another detection of the class when it is missing for a few images.
 * The requests stay open after the node succeeds, so the frame keeps being published while
 * the class is seen. target="none" ends them (StopRequest).
 *
 * XML Usage:
 *   <SetPerceptionTarget target="person" frame_id="{target_frame}"/>
 *
 * Ports:
 *   Input:
 *     - service_name (string, default: "/perception_system/start_detection"): the
 *       StartDetection service of the perception system; start_target_frame and stop are
 *       taken from the same namespace
 *     - target_frame (string, default: "target"): TF frame to publish at the target
 *     - target (string): Target class to track (e.g., "person", "tv", "bottle"); "none" stops
 *   Output:
 *     - frame_id (string): TF frame associated with the selected target class
 */
class SetPerceptionTarget : public BT::StatefulActionNode
{
public:
  SetPerceptionTarget(
    const std::string & name,
    const BT::NodeConfig & conf);

  SetPerceptionTarget() = delete;

  ~SetPerceptionTarget() = default;

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

  static constexpr const char * node_description =
    "Sets the object class to be perceived; publishes 'perception_target' TF when detected.";

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("service_name", "/perception_system/start_detection",
        "StartDetection service of the perception system (start_target_frame and stop are "
        "in the same namespace)"),
      BT::InputPort<std::string>("target_frame", "target",
        "Target frame for TF broadcast"),
      BT::InputPort<std::string>("target", "Target class to track"),
      BT::OutputPort<std::string>("frame_id", "TF frame associated with the selected target")
    };
  }

  // Names of the requests this node opens on the perception system
  static constexpr const char * DETECTION_REQUEST = "social_bt_target";
  static constexpr const char * FRAME_REQUEST = "social_bt_target_frame";

private:
  using StartDetection = perception_system_interfaces::srv::StartDetection;
  using StartTargetFrame = perception_system_interfaces::srv::StartTargetFrame;
  using StopRequest = perception_system_interfaces::srv::StopRequest;

  enum class Phase { DETECTION, FRAME, STOP };

  void configure_clients(const std::string & service_name);
  BT::NodeStatus send_frame_request();
  BT::NodeStatus fail(const std::string & reason);
  bool timed_out() const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<StartDetection>::SharedPtr detection_client_;
  rclcpp::Client<StartTargetFrame>::SharedPtr frame_client_;
  rclcpp::Client<StopRequest>::SharedPtr stop_client_;
  std::shared_ptr<rclcpp::Client<StartDetection>::FutureAndRequestId> detection_future_;
  std::shared_ptr<rclcpp::Client<StartTargetFrame>::FutureAndRequestId> frame_future_;
  std::shared_ptr<rclcpp::Client<StopRequest>::FutureAndRequestId> stop_future_;

  Phase phase_;
  std::string service_name_;
  std::string target_class_;
  std::string target_frame_;
  std::chrono::steady_clock::time_point deadline_;
  int timeout_ms_;
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__PERCEPTION__SET_PERCEPTION_TARGET_HPP_
