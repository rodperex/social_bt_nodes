#ifndef SOCIAL_BT_NODES__BT_TEMPLATE_HPP_
#define SOCIAL_BT_NODES__BT_TEMPLATE_HPP_

#include <cctype>
#include <string>

#include "behaviortree_cpp/blackboard.h"

namespace social_bt_nodes
{

// {key} placeholders inside a text port (e.g. text="Nice to meet you, {person_name}."), shared by
// Speak, AskYesNoQuestion and AskOpenQuestion (moved here from speak.cpp). Each {key} is replaced
// by the key's string value. resolve_blackboard_template() returns false, and the caller keeps the
// text as written (braces included), when the text has no placeholder, a placeholder is malformed
// or a key cannot be read.


inline std::string trim_copy(const std::string & value)
{
  std::size_t start = 0;
  while (start < value.size() && std::isspace(static_cast<unsigned char>(value[start]))) {
    ++start;
  }
  std::size_t end = value.size();
  while (end > start && std::isspace(static_cast<unsigned char>(value[end - 1]))) {
    --end;
  }
  return value.substr(start, end - start);
}

inline bool resolve_blackboard_template(
  const std::string & raw,
  const BT::Blackboard::Ptr & blackboard,
  std::string & resolved,
  std::string & error)
{
  resolved.clear();
  bool saw_placeholder = false;
  std::size_t pos = 0;

  while (pos < raw.size()) {
    const std::size_t open = raw.find('{', pos);
    if (open == std::string::npos) {
      resolved += raw.substr(pos);
      break;
    }

    resolved += raw.substr(pos, open - pos);
    const std::size_t close = raw.find('}', open + 1);
    if (close == std::string::npos) {
      error = "unmatched '{' in text template: '" + raw + "'";
      return false;
    }

    const std::string key = trim_copy(raw.substr(open + 1, close - open - 1));
    if (key.empty()) {
      error = "empty blackboard key in text template: '" + raw + "'";
      return false;
    }

    try {
      resolved += blackboard->get<std::string>(key);
    } catch (const std::exception & e) {
      error = "blackboard key '" + key + "' unavailable in text template: " + e.what();
      return false;
    }

    saw_placeholder = true;
    pos = close + 1;
  }

  if (!saw_placeholder) {
    error = "template contains no blackboard placeholders";
    return false;
  }
  return true;
}


}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_TEMPLATE_HPP_
