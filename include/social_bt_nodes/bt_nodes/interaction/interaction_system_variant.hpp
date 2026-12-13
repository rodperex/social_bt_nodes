#ifndef SOCIAL_BT_NODES__BT_NODES__INTERACTION__INTERACTION_SYSTEM_VARIANT_HPP_
#define SOCIAL_BT_NODES__BT_NODES__INTERACTION__INTERACTION_SYSTEM_VARIANT_HPP_

#include <map>
#include <string>

#include "behaviortree_cpp/basic_types.h"

namespace social_bt_nodes
{

/**
 * @brief simple_hri's names of the basic skills and the interaction system's names of the same skills.
 *
 * The interaction nodes (Speak, Listen, AskOpenQuestion, AskYesNoQuestion, Extract, SpeakEnum,
 * SpeakReactive) call simple_hri: /tts_action, /stt_action, /yesno_service, /extract_service.
 * The interaction system serves the same skills, with the same types (simple_hri_interfaces),
 * as /interaction/say, /interaction/listen, /interaction/yesno and /interaction/extract.
 */
inline const std::map<std::string, std::string> & interaction_system_skill_names()
{
  static const std::map<std::string, std::string> names = {
    {"/tts_action", "/interaction/say"},
    {"/stt_action", "/interaction/listen"},
    {"/yesno_service", "/interaction/yesno"},
    {"/extract_service", "/interaction/extract"},
  };
  return names;
}

/**
 * @brief The same node as Base, calling the interaction system's skills instead of simple_hri's.
 *
 * Registered with the suffix IS (SpeakIS, ListenIS, AskOpenQuestionIS, AskYesNoQuestionIS,
 * ExtractIS, SpeakEnumIS, SpeakReactiveIS): the same ports, behaviour and outcomes as Base;
 * only the defaults of the ports that name a skill change (/tts_action -> /interaction/say,
 * ...). A name set in the tree is used as it is, as with Base. No fallback: a tree says which
 * one it talks to, and waits for that one.
 */
template<class Base>
class InteractionSystemVariant : public Base
{
public:
  using Base::Base;

  static BT::PortsList providedPorts()
  {
    BT::PortsList ports = Base::providedPorts();
    const auto & names = interaction_system_skill_names();
    for (auto & [port, info] : ports) {
      const auto it = names.find(info.defaultValueString());
      if (it != names.end()) {
        info.setDefaultValue(it->second);
      }
    }
    return ports;
  }

  static std::string description()
  {
    return std::string(Base::node_description) +
           " It calls the interaction system's skill (/interaction/...) instead of simple_hri's.";
  }
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__INTERACTION__INTERACTION_SYSTEM_VARIANT_HPP_
