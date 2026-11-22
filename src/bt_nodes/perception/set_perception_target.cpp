#include "social_bt_nodes/bt_nodes/perception/set_perception_target.hpp"
#include "social_bt_nodes/bt_failure.hpp"

namespace social_bt_nodes
{

namespace
{
constexpr const char * DEFAULT_SERVICE = "/perception_system/start_detection";

// The namespace of a service name: "/perception_system/start_detection" -> "/perception_system"
std::string service_namespace(const std::string & service_name)
{
  const auto slash = service_name.rfind('/');
  if (slash == std::string::npos || slash == 0) {
    return "";
  }
  return service_name.substr(0, slash);
}
}  // namespace

SetPerceptionTarget::SetPerceptionTarget(
  const std::string & name,
  const BT::NodeConfig & conf)
: BT::StatefulActionNode(name, conf),
  phase_(Phase::DETECTION),
  timeout_ms_(2000)
{
  // Get ROS node from blackboard
  auto node_any = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_any) {
    throw BT::RuntimeError("SetPerceptionTarget: 'node' not found in blackboard");
  }
  node_ = node_any;
}

void SetPerceptionTarget::configure_clients(const std::string & service_name)
{
  if (detection_client_ && service_name == service_name_) {
    return;
  }
  service_name_ = service_name;
  const std::string ns = service_namespace(service_name_);
  detection_client_ = node_->create_client<StartDetection>(service_name_);
  frame_client_ = node_->create_client<StartTargetFrame>(ns + "/start_target_frame");
  stop_client_ = node_->create_client<StopRequest>(ns + "/stop");
}

BT::NodeStatus SetPerceptionTarget::fail(const std::string & reason)
{
  RCLCPP_ERROR(node_->get_logger(), "SetPerceptionTarget: %s", reason.c_str());
  detection_future_.reset();
  frame_future_.reset();
  stop_future_.reset();
  return bt_failure(config(), registrationName(), reason);
}

bool SetPerceptionTarget::timed_out() const
{
  return std::chrono::steady_clock::now() > deadline_;
}

BT::NodeStatus SetPerceptionTarget::onStart()
{
  std::string service_name = DEFAULT_SERVICE;
  if (!getInput("service_name", service_name) || service_name.empty()) {
    service_name = DEFAULT_SERVICE;
  }

  if (!getInput("target", target_class_)) {
    RCLCPP_ERROR(node_->get_logger(),
      "SetPerceptionTarget: missing required input 'target'");
    return bt_failure(config(), registrationName(), "missing required input 'target'", "bt_config_error");
  }

  if (!getInput("target_frame", target_frame_) || target_frame_.empty()) {
    RCLCPP_ERROR(node_->get_logger(),
      "SetPerceptionTarget: missing required input 'target_frame'");
    return bt_failure(config(), registrationName(), "missing required input 'target_frame'", "bt_config_error");
  }

  configure_clients(service_name);
  detection_future_.reset();
  frame_future_.reset();
  stop_future_.reset();
  deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms_);

  // "none": stop tracking (end the detection request; its target frame ends with it)
  if (target_class_ == "none") {
    phase_ = Phase::STOP;
    if (!stop_client_->wait_for_service(std::chrono::milliseconds(timeout_ms_))) {
      return fail("service '" + std::string(stop_client_->get_service_name()) +
        "' not available");
    }
    auto request = std::make_shared<StopRequest::Request>();
    request->name = DETECTION_REQUEST;
    stop_future_ = std::make_shared<rclcpp::Client<StopRequest>::FutureAndRequestId>(
      stop_client_->async_send_request(request));
    return BT::NodeStatus::RUNNING;
  }

  RCLCPP_INFO(node_->get_logger(),
    "SetPerceptionTarget: Attempting to connect to service '%s'", service_name_.c_str());
  if (!detection_client_->wait_for_service(std::chrono::milliseconds(timeout_ms_))) {
    return fail("service '" + service_name_ + "' not available");
  }

  // Detection request: the class, with 2D and 3D detections (the frame needs the 3D ones).
  // The same name updates the open request (its class changes, its tracker goes on)
  phase_ = Phase::DETECTION;
  auto request = std::make_shared<StartDetection::Request>();
  request->name = DETECTION_REQUEST;
  request->class_name = target_class_;
  request->outputs = StartDetection::Request::OUTPUT_DETECTIONS_2D |
    StartDetection::Request::OUTPUT_DETECTIONS_3D;

  RCLCPP_INFO(node_->get_logger(),
    "SetPerceptionTarget: Setting target class to '%s'", target_class_.c_str());
  detection_future_ = std::make_shared<rclcpp::Client<StartDetection>::FutureAndRequestId>(
    detection_client_->async_send_request(request));
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SetPerceptionTarget::send_frame_request()
{
  if (!frame_client_->wait_for_service(std::chrono::milliseconds(0))) {
    if (timed_out()) {
      return fail("service '" + std::string(frame_client_->get_service_name()) +
        "' not available");
    }
    return BT::NodeStatus::RUNNING;
  }
  // The frame at one tracked detection of the class (a group of one: the first detection of
  // the class seen, replaced by another one of the class when it is missing)
  auto request = std::make_shared<StartTargetFrame::Request>();
  request->name = FRAME_REQUEST;
  request->detection_request = DETECTION_REQUEST;
  request->frame_id = target_frame_;
  request->mode = StartTargetFrame::Request::MODE_GROUP;
  request->class_name = target_class_;
  request->n_detections = 1;
  frame_future_ = std::make_shared<rclcpp::Client<StartTargetFrame>::FutureAndRequestId>(
    frame_client_->async_send_request(request));
  phase_ = Phase::FRAME;
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SetPerceptionTarget::onRunning()
{
  switch (phase_) {
    case Phase::DETECTION: {
        if (!detection_future_) {
          // Waiting for the target frame service to appear
          return send_frame_request();
        }
        if (detection_future_->wait_for(std::chrono::milliseconds(0)) !=
          std::future_status::ready)
        {
          return timed_out() ? fail("no answer from '" + service_name_ + "'") :
                 BT::NodeStatus::RUNNING;
        }
        auto result = detection_future_->get();
        detection_future_.reset();
        if (!result->success) {
          return fail("failed to set target class: " + result->message);
        }
        RCLCPP_INFO(node_->get_logger(),
          "SetPerceptionTarget: Detection request for '%s': %s",
          target_class_.c_str(), result->message.c_str());
        deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms_);
        return send_frame_request();
      }
    case Phase::FRAME: {
        if (!frame_future_) {
          return fail("no pending service future");
        }
        if (frame_future_->wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
          return timed_out() ? fail("no answer from '" +
                   std::string(frame_client_->get_service_name()) + "'") :
                 BT::NodeStatus::RUNNING;
        }
        auto result = frame_future_->get();
        frame_future_.reset();
        if (!result->success) {
          return fail("failed to publish frame '" + target_frame_ + "': " + result->message);
        }
        RCLCPP_INFO(node_->get_logger(),
          "SetPerceptionTarget: Successfully set target class to '%s': %s",
          target_class_.c_str(), result->message.c_str());
        setOutput("frame_id", target_frame_);
        return BT::NodeStatus::SUCCESS;
      }
    case Phase::STOP: {
        if (!stop_future_) {
          return fail("no pending service future");
        }
        if (stop_future_->wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
          return timed_out() ? fail("no answer from '" +
                   std::string(stop_client_->get_service_name()) + "'") :
                 BT::NodeStatus::RUNNING;
        }
        auto result = stop_future_->get();
        stop_future_.reset();
        // Nothing open is not an error: the target is already none
        RCLCPP_INFO(node_->get_logger(), "SetPerceptionTarget: target 'none': %s",
          result->message.c_str());
        setOutput("frame_id", target_frame_);
        return BT::NodeStatus::SUCCESS;
      }
  }
  return fail("unknown state");
}

void SetPerceptionTarget::onHalted()
{
  RCLCPP_WARN(node_->get_logger(), "SetPerceptionTarget: Halted");
  detection_future_.reset();
  frame_future_.reset();
  stop_future_.reset();
}

}  // namespace social_bt_nodes
