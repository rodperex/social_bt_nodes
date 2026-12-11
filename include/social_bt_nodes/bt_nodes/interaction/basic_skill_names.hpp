#ifndef SOCIAL_BT_NODES__BT_NODES__INTERACTION__BASIC_SKILL_NAMES_HPP_
#define SOCIAL_BT_NODES__BT_NODES__INTERACTION__BASIC_SKILL_NAMES_HPP_

#include <atomic>
#include <chrono>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"

namespace social_bt_nodes
{

/**
 * @brief The name of a basic skill (say, listen, yes/no, extract) to call.
 *
 * The interaction nodes default to the basic skills of the interaction system
 * (/interaction/say, /interaction/listen, /interaction/yesno, /interaction/extract).
 * Where no interaction system runs, simple_hri serves the same skills with the same types
 * under its own names (/tts_action, /stt_action, /yesno_service, /extract_service); the
 * nodes then use those, so that trees without explicit names work in both setups.
 */
struct BasicSkillName
{
  const char * simple_hri;
  bool action;
};

inline const std::map<std::string, BasicSkillName> & basic_skill_names()
{
  static const std::map<std::string, BasicSkillName> names = {
    {"/interaction/say", {"/tts_action", true}},
    {"/interaction/listen", {"/stt_action", true}},
    {"/interaction/yesno", {"/yesno_service", false}},
    {"/interaction/extract", {"/extract_service", false}},
  };
  return names;
}

/// Whether the ROS graph offers this service, or this action (its send_goal service).
inline bool basic_skill_offered(
  const rclcpp::Node::SharedPtr & node, const std::string & name, bool action)
{
  const auto services = node->get_service_names_and_types();
  return services.count(action ? name + "/_action/send_goal" : name) > 0;
}

/**
 * @brief `name`, or simple_hri's name when `name` is a basic skill of the interaction system
 * that the ROS graph does not offer while simple_hri's is offered.
 *
 * Any other name (one set in the tree) is returned unchanged. The graph is looked up at
 * every call, so the interaction system is used as soon as it runs. The first lookup of the
 * process waits up to `grace` for the interaction system, which may start with the tree;
 * when neither is offered, `name` is returned and the node waits for it as usual. The
 * fallback is logged once per name.
 */
inline std::string resolve_basic_skill(
  const rclcpp::Node::SharedPtr & node, const std::string & name,
  std::chrono::milliseconds grace = std::chrono::milliseconds(2000))
{
  const auto & names = basic_skill_names();
  const auto it = names.find(name);
  if (it == names.end() || !node) {
    return name;
  }
  const std::string fallback = it->second.simple_hri;
  const bool action = it->second.action;

  static std::atomic<bool> first_lookup{true};
  const auto deadline = std::chrono::steady_clock::now() +
    (first_lookup.exchange(false) ? grace : std::chrono::milliseconds(0));
  bool fallback_offered = false;
  while (true) {
    if (basic_skill_offered(node, name, action)) {
      return name;
    }
    fallback_offered = basic_skill_offered(node, fallback, action);
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (!fallback_offered) {
    return name;
  }
  static std::mutex mutex;
  static std::set<std::string> warned;
  std::lock_guard<std::mutex> lock(mutex);
  if (warned.insert(name).second) {
    RCLCPP_WARN(
      node->get_logger(),
      "'%s' is not offered (no interaction system running): using simple_hri's '%s'",
      name.c_str(), fallback.c_str());
  }
  return fallback;
}

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__INTERACTION__BASIC_SKILL_NAMES_HPP_
